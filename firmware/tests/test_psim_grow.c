/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Growing a running simulation (psim_extend, picospinn/experiment.h ps_exp_grows): a network loaded
 * into a running experiment, on nodes of its own, spikes as it would had it been there from the
 * start and quiet until then; one reached from a running population is reached from the step it
 * arrives; one reaching into a running population adds its projections to that running node, which
 * keeps all it had; and a blob that would change what is running otherwise is refused, the
 * simulation left as it was.
 *
 *   test_psim_grow [BLOB_DIR]      (studio/testdata/golden/blobs: a world that reads its DATA, grown)
 */
#include "check.h"
#include <stdlib.h>
#include <string.h>
#include "picospinn/experiment.h"
#include "picospinn/psim.h"

#define T_GROW 300u          /* the step the new network arrives at */
#define STEPS  1500u

enum { LINK_NONE, LINK_STATIC, LINK_PLASTIC };
typedef struct {
    uint32_t id;
    int grown;               /* with the new network C -> D on nodes (0,1) and (1,1) */
    int link;                /* and a link from the running A into it */
    int c_stim;              /* C struck from T_GROW + 10 on */
    int touch_a;             /* a second stimulus on A: changes a running node */
    int ext;                 /* an external population: changes what every node shares */
    int base_learns;         /* the running experiment has a projection that learns (A -> B) */
    int new_learns_first;    /* the new one's projection that learns, written before the running one's */
    int too_big;             /* C too big for its node's memory */
    int reach;               /* the new network reaching into the running one: REACH_* */
    int no_link_d;           /* without A -> D (LINK_PLASTIC's link), the rest as it is */
    int probe_reach;         /* a weight probe on REACH_PLASTIC's link, which is PLAST record number probe_reach - 1 */
    int extra_e;             /* another population, E, on C's node */
    int touch_c;             /* a second stimulus on C */
    int drop_first;          /* REACH_MANY without the first of its four */
    int n_many;              /* REACH_MANY with this many in place of four */
    int probe_many;          /* a weight probe on REACH_MANY's second (PLAST number 1, or 0 without the first) */
    int big_b;               /* B of 1024 neurons, A -> B all to all: too big for a ring of 256 in its node's memory */
} shape_t;
enum { REACH_NONE, REACH_STATIC, REACH_PLASTIC, REACH_LONG, REACH_MANY, REACH_TWO_LAST_BAD, REACH_TWO };

static const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.951229), 2 };

static uint32_t write(uint32_t *buf, shape_t s) {
    ps_exp_writer_t wr;
    const ps_coord_t a = { 0, 0 }, b = { 1, 0 }, c = { 0, 1 }, d = { 1, 1 };
    ps_exp_begin(&wr, buf, PS_EXP_MAX_WORDS, s.id ? s.id : 77, (ps_dims_t){ 2, 2 });
    ps_exp_pop(&wr, a, 1, 16, &lif);
    ps_exp_pop(&wr, b, 1, s.big_b ? 1024 : 16, &lif);
    if (s.grown) {
        ps_exp_pop(&wr, c, 1, s.too_big ? 4096 : 16, &lif);
        ps_exp_pop(&wr, d, 1, 8, &lif);
    }
    if (s.grown && s.new_learns_first) {
        ps_exp_proj(&wr, c, 1, d, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.2), 3);
        ps_exp_plast(&wr, d, 1, 0, 655, 688, 62259, 62259, 16384, 16384, 0xFFFFFFFFu, 0, 0, 0);
    }
    ps_exp_proj(&wr, a, 1, b, 1, s.big_b ? PS_CONN_ALL_TO_ALL : PS_CONN_ONE_TO_ONE, PS_Q16(1.2), 2);
    if (s.base_learns)
        ps_exp_plast(&wr, b, 1, 0, 655, 688, 62259, 62259, 16384, 16384, 0xFFFFFFFFu, 0, 0, 0);
    if (s.grown) {
        if (!s.new_learns_first) ps_exp_proj(&wr, c, 1, d, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.2), 3);
        if (s.too_big) ps_exp_proj(&wr, d, 1, c, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.1), 200);   /* a 256-step ring for 4096 */
        if (s.link == LINK_STATIC) ps_exp_proj_prob(&wr, a, 1, c, 1, 128, PS_Q16(0.6), 1, 0);
        if (s.link == LINK_PLASTIC && !s.no_link_d) {
            ps_exp_proj(&wr, a, 1, d, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.15), 1);
            ps_exp_plast(&wr, d, 1, 0, 655, 688, 62259, 62259, 0, 0, 0xFFFFFFFFu, 0, 0, 0);    /* silent at the start */
        }
    }
    if (s.grown) {                                                /* C, which arrives, into the running A and B */
        if (s.reach == REACH_STATIC) ps_exp_proj(&wr, c, 1, b, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.3), 2);
        if (s.reach == REACH_PLASTIC) {
            ps_exp_proj(&wr, c, 1, b, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.3), 1);
            ps_exp_plast(&wr, b, 1, 0, 655, 688, 62259, 62259, 16384, 16384, 0xFFFFFFFFu, 0, 0, 0);
        }
        if (s.reach == REACH_LONG) ps_exp_proj(&wr, c, 1, b, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.3), 200);   /* B's ring is 8 */
        if (s.reach == REACH_MANY)
            for (int k = s.drop_first ? 1 : 0; k < (s.n_many ? s.n_many : 4); k++) {   /* with an A -> B that learns, one more */
                /* each its own (weight, rates); the first silent and never learning, so that taking it away changes nothing */
                ps_exp_proj(&wr, c, 1, b, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.05 + 0.02 * k), 1);
                ps_exp_plast(&wr, b, 1, 0, k ? (uint16_t)(655 + 100 * k) : 0, k ? (uint16_t)(688 + 90 * k) : 0, 62259, 62259,
                             0, 0, 0xFFFFFFFFu, 0, 0, 0);
            }
        if (s.reach == REACH_TWO || s.reach == REACH_TWO_LAST_BAD) {   /* into A, whose ring (of 4: no input) grows to 8 */
            ps_exp_proj(&wr, c, 1, a, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.3), 3);
            ps_exp_proj(&wr, c, 1, a, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.2), 1);     /* and one that learns: memory taken */
            ps_exp_plast(&wr, a, 1, 0, 655, 688, 62259, 62259, 8192, 8192, 0xFFFFFFFFu, 0, 0, 0);
            ps_exp_proj(&wr, c, 1, b, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.3), 1);
        }
        if (s.reach == REACH_TWO_LAST_BAD)                         /* and one more that learn into B than a node takes */
            for (int k = 0; k < (int)PS_EXP_MAX_PLAST + 1; k++) {
                ps_exp_proj(&wr, c, 1, b, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.05), 1);
                ps_exp_plast(&wr, b, 1, 0, 655, 688, 62259, 62259, 0, 0, 0xFFFFFFFFu, 0, 0, 0);
            }
    }
    if (s.grown && s.probe_reach) ps_exp_wprobe(&wr, b, 1, (uint16_t)(s.probe_reach - 1), 0, 0, 10);
    if (s.grown && s.probe_many)                                  /* (after A -> D's PLAST, if it is there) */
        ps_exp_wprobe(&wr, b, 1, (uint16_t)((s.link == LINK_PLASTIC && !s.no_link_d ? 1 : 0) + (s.drop_first ? 0 : 1)), 0, 0, 10);
    if (s.grown && s.extra_e) ps_exp_pop(&wr, c, 2, 4, &lif);
    ps_exp_stim_poisson(&wr, a, 1, 0, 3277, PS_Q16(1.5));         /* A fires at random, about 5 % a step */
    if (s.touch_a) ps_exp_stim(&wr, a, 1, 400, 0, PS_Q16(2.0));
    if (s.grown && s.c_stim) ps_exp_stim(&wr, c, 1, T_GROW + 10, 37, PS_Q16(2.0));
    if (s.grown && s.touch_c) ps_exp_stim(&wr, c, 1, 1000, 0, PS_Q16(2.0));
    if (s.ext) ps_exp_extpop(&wr, d, 1, 4, 0, 1);
    return ps_exp_end(&wr);
}

typedef struct { psim_spike_t *sp; size_t n; psim_stats_t st; uint16_t g[256]; size_t ng; uint32_t nplastic; size_t nwsamples; } run_t;

static void drain(psim_t *s, run_t *r) {
    psim_spike_t tmp[4096]; size_t k;
    while ((k = psim_drain_spikes(s, tmp, 4096)) > 0) {
        r->sp = realloc(r->sp, (r->n + k) * sizeof *r->sp);
        memcpy(r->sp + r->n, tmp, k * sizeof *tmp);
        r->n += k;
    }
}

static void finish(psim_t *s, run_t *r) {
    drain(s, r);
    psim_stats(s, &r->st);
    r->nplastic = psim_plastic_count(s);
    r->ng = r->nplastic ? psim_weights(s, r->nplastic - 1, r->g, 256) : 0;
    psim_destroy(s);
}

/* Run `first` for STEPS, grown by `then` at T_GROW (unless then.id is ~0), in chunks of `chunk`. */
static run_t run(shape_t first, const shape_t *then, uint32_t chunk) {
    static uint32_t a[PS_EXP_MAX_WORDS], b[PS_EXP_MAX_WORDS];
    run_t r = { 0 };
    uint32_t na = write(a, first);
    psim_error_t err;
    psim_t *s = psim_create(a, na, PSIM_REC_SPIKES, 0, &err);
    CHECK(s != 0);
    if (!s) return r;
    for (uint32_t t = 0; t < STEPS; ) {
        if (then && t == T_GROW) {
            uint32_t nb = write(b, *then);
            CHECK_EQ(psim_extend(s, b, nb, &err), 0);
            CHECK_EQ(err.status, PSIM_OK);
        }
        uint32_t k = chunk;
        if (then && t < T_GROW && T_GROW - t < k) k = T_GROW - t;
        if (STEPS - t < k) k = STEPS - t;
        CHECK_EQ(psim_step(s, k), k);
        drain(s, &r);
        t += k;
    }
    finish(s, &r);
    return r;
}

/* Run `first` for STEPS, changed at each step of the plan by its shape (grown, or with shrinks set,
 * shrunk), in chunks of `chunk`; each change must be taken. */
typedef struct { uint32_t at; shape_t to; int shrinks; } change_t;
static run_t run_plan(shape_t first, const change_t *plan, unsigned n, uint32_t chunk) {
    static uint32_t a[PS_EXP_MAX_WORDS], b[PS_EXP_MAX_WORDS];
    run_t r = { 0 };
    uint32_t na = write(a, first);
    psim_error_t err;
    psim_t *s = psim_create(a, na, PSIM_REC_SPIKES | PSIM_REC_WEIGHTS, 0, &err);
    CHECK(s != 0);
    if (!s) return r;
    unsigned next = 0;
    for (uint32_t t = 0; t < STEPS; ) {
        while (next < n && plan[next].at == t) {
            uint32_t nb = write(b, plan[next].to);
            int ok = (plan[next].shrinks ? psim_shrink : psim_extend)(s, b, nb, &err);
            if (ok) fprintf(stderr, "  at %u: %s\n", t, err.message);
            CHECK_EQ(ok, 0);
            next++;
        }
        uint32_t k = chunk;
        if (next < n && plan[next].at - t < k) k = plan[next].at - t;
        if (STEPS - t < k) k = STEPS - t;
        CHECK_EQ(psim_step(s, k), k);
        drain(s, &r);
        psim_weight_t wt[256]; size_t nw;
        while ((nw = psim_drain_weights(s, wt, 256)) > 0) r.nwsamples += nw;
        t += k;
    }
    finish(s, &r);
    return r;
}

/* r's spikes at node (x, y) in [from, to) are q's */
static int same_at(const run_t *r, const run_t *q, uint8_t x, uint8_t y, uint32_t from, uint32_t to) {
    size_t i = 0, j = 0;
    for (;;) {
        while (i < r->n && !(r->sp[i].x == x && r->sp[i].y == y && r->sp[i].step >= from && r->sp[i].step < to)) i++;
        while (j < q->n && !(q->sp[j].x == x && q->sp[j].y == y && q->sp[j].step >= from && q->sp[j].step < to)) j++;
        if (i == r->n || j == q->n) return i == r->n && j == q->n;
        if (memcmp(&r->sp[i], &q->sp[j], sizeof r->sp[i])) return 0;
        i++; j++;
    }
}

static int same_spikes(const run_t *x, const run_t *y) {
    return x->n == y->n && (x->n == 0 || !memcmp(x->sp, y->sp, x->n * sizeof *x->sp));
}

static size_t count(const run_t *r, uint8_t x, uint8_t y, uint32_t from, uint32_t to) {
    size_t n = 0;
    for (size_t i = 0; i < r->n; i++)
        n += r->sp[i].x == x && r->sp[i].y == y && r->sp[i].step >= from && r->sp[i].step < to;
    return n;
}

/* Offer `bad` to a run of `base` at T_GROW: refused with `want`, and the run goes on as if it had not been. */
static void refused(shape_t base, shape_t bad, psim_status_t want, const char *says) {
    static uint32_t a[PS_EXP_MAX_WORDS], b[PS_EXP_MAX_WORDS];
    uint32_t na = write(a, base), nb = write(b, bad);
    psim_error_t err;
    psim_t *s = psim_create(a, na, PSIM_REC_SPIKES, 0, &err);
    CHECK(s != 0);
    if (!s) return;
    CHECK_EQ(psim_step(s, T_GROW), T_GROW);
    CHECK_EQ(psim_extend(s, b, nb, &err), -1);
    CHECK_EQ(err.status, want);
    if (!strstr(err.message, says)) { fprintf(stderr, "  said: %s\n", err.message); CHECK(0); }
    CHECK_EQ(psim_step(s, STEPS - T_GROW), STEPS - T_GROW);
    run_t r = { 0 };
    finish(s, &r);
    run_t plain = run(base, 0, 100);
    CHECK(same_spikes(&r, &plain));
    CHECK_EQ(r.st.spikes, plain.st.spikes);
    free(r.sp); free(plain.sp);
}

/* A golden blob, grown by one population on a node it leaves empty: the same run on its own nodes.
 * The digits experiment's world shows pictures from the blob's DATA, read as it goes. */
static void grow_a_world(const char *dir) {
    static uint32_t a[PS_EXP_MAX_WORDS], b[PS_EXP_MAX_WORDS];
    static uint8_t bytes[4 * PS_EXP_MAX_WORDS];
    char path[1024];
    snprintf(path, sizeof path, "%s/notebook__book3__07-digits__digits.bin", dir);
    FILE *f = fopen(path, "rb");
    CHECK(f != 0);
    if (!f) return;
    size_t nb = fread(bytes, 1, sizeof bytes, f); fclose(f);
    uint32_t na = (uint32_t)(nb / 4);
    for (uint32_t i = 0; i < na; i++) a[i] = bytes[4 * i] | bytes[4 * i + 1] << 8 | bytes[4 * i + 2] << 16 | (uint32_t)bytes[4 * i + 3] << 24;
    CHECK_EQ(ps_exp_check(a, na), PS_EXP_OK);
    CHECK(ps_exp_world(a, 0) != 0);
    const ps_dims_t d = ps_exp_dims(a);
    uint64_t sig[64] = { 0 };
    CHECK((uint32_t)d.w * d.h <= 64);
    ps_exp_node_sigs(a, sig);
    int empty = -1;
    for (int i = 0; i < d.w * d.h && empty < 0; i++) if (!sig[i]) empty = i;
    CHECK(empty >= 0);
    if (empty < 0) return;
    /* the same blob and one more POP record, on the empty node */
    memcpy(b, a, na * sizeof *a);
    const uint32_t x = (uint32_t)empty % d.w, y = (uint32_t)empty / d.w;
    const uint32_t rec[7] = { (PS_REC_POP << 24) | (6u << 16), x | y << 8 | 1u << 16 | 8u << 24,
                              0, 0, (uint32_t)PS_Q16(1.0), (uint32_t)PS_Q16(0.951229), 2 };
    memcpy(b + na, rec, sizeof rec);
    uint32_t nbw = na + 7;
    b[1] = nbw;
    b[3] = (b[3] & 0xFFFFu) | ((b[3] >> 16) + 1u) << 16;
    b[4] = 0;
    b[4] = ps_crc32(b, nbw * 4u);
    CHECK_EQ(ps_exp_check(b, nbw), PS_EXP_OK);
    run_t plain = { 0 }, grown = { 0 };
    psim_error_t err;
    for (int pass = 0; pass < 2; pass++) {
        psim_t *s = psim_create(a, na, PSIM_REC_SPIKES, 0, &err);
        CHECK(s != 0);
        if (!s) return;
        run_t *r = pass ? &grown : &plain;
        CHECK_EQ(psim_step(s, 200), 200);
        drain(s, r);
        if (pass) CHECK_EQ(psim_extend(s, b, nbw, &err), 0);       /* the old blob is freed here */
        CHECK_EQ(psim_step(s, 3000), 3000);                        /* the world reads its pictures on */
        finish(s, r);
    }
    CHECK(plain.n > 0);
    CHECK(same_spikes(&plain, &grown));
    CHECK_EQ(grown.st.pops, plain.st.pops + 1);
    free(plain.sp); free(grown.sp);
}

/* A ring grown, seen from inside the node: the population's ring and the ring of sources due of the
 * learning A -> B with it, both 256 long, and what they held for the steps to come where those steps
 * fall now. (psim never takes a spike in early, so a run alone would not show the second.) */
static void rings_from_inside(void) {
    static uint32_t a[PS_EXP_MAX_WORDS], b[PS_EXP_MAX_WORDS];
    static ps_net_t net;
    static ps_pop_t pops[PS_EXP_MAX_POPS_PER_NODE];
    static uint8_t mem[PS_EXP_NEURON_BYTES] __attribute__((aligned(4)));
    static ps_exp_local_t loc;
    const ps_coord_t here = { 1, 0 };
    const uint32_t now = 100;
    write(a, (shape_t){ .base_learns = 1 });
    write(b, (shape_t){ .base_learns = 1, .grown = 1, .c_stim = 1, .reach = REACH_LONG });
    loc.pops = pops; loc.mem = mem; loc.mem_bytes = sizeof mem;
    ps_net_init(&net, here, 0, 0);
    CHECK_EQ(ps_exp_build_net(a, here, &net, &loc), PS_EXP_OK);
    CHECK_EQ(loc.pops[0].slots, 8);
    CHECK_EQ(loc.plast[0].slots, 8);
    ps_pop_input(&loc.pops[0], now, 5, PS_Q16(0.25), 3);              /* due at step now + 3 */
    ps_plast_pre(&loc.plast[0], now + 6, 2);                          /* source 2 due at now + 6 */
    loc.pops[0].v[7] = PS_Q16(0.5);
    CHECK_EQ(ps_exp_extend_net(a, b, here, &net, &loc, now), PS_EXP_OK);
    CHECK_EQ(loc.pops[0].slots, 256);
    CHECK_EQ(loc.plast[0].slots, 256);
    CHECK_EQ(ps_pop_row(&loc.pops[0], now + 3)[5], PS_Q16(0.25));
    CHECK((loc.plast[0].ring[((now + 6) & 255u) * loc.plast[0].row] >> 2) & 1u);
    CHECK_EQ(loc.pops[0].v[7], PS_Q16(0.5));
    CHECK_EQ(net.nproj, 2);                                           /* A -> B, and C -> B added */
}

/* A run saved after its rings were lengthened by a live load (8 to 256 slots, REACH_LONG) and shrunk again (they
 * stay at 256), restored into a simulation built from the same experiment in one go (rings of 8): the state is
 * written by step, not by slot, so it goes on exactly as the run that never stopped (picospinn/state.h). */
static void saved_across_ring_lengths(void) {
    static uint32_t a[PS_EXP_MAX_WORDS], b[PS_EXP_MAX_WORDS], a2[PS_EXP_MAX_WORDS];
    const shape_t base = { .base_learns = 1 }, big = { .base_learns = 1, .grown = 1, .c_stim = 1, .reach = REACH_LONG };
    uint32_t na = write(a, base), nb = write(b, big), na2 = write(a2, base);
    psim_error_t err;
    psim_t *s = psim_create(a, na, PSIM_REC_SPIKES, 0, &err);
    CHECK_EQ(psim_step(s, T_GROW), T_GROW);
    CHECK_EQ(psim_extend(s, b, nb, &err), 0);
    CHECK_EQ(psim_step(s, 200), 200);
    CHECK_EQ(psim_shrink(s, a2, na2, &err), 0);
    CHECK_EQ(psim_step(s, 300), 300);                       /* (long past the long reach's last input) */
    run_t whole = { 0 }, back = { 0 };
    drain(s, &whole);
    free(whole.sp); whole.sp = 0; whole.n = 0;
    uint32_t need = psim_save(s, 0, 0);
    uint32_t *saved = malloc((size_t)need * sizeof *saved);
    CHECK_EQ(psim_save(s, saved, need), need);
    CHECK_EQ(psim_step(s, 400), 400);
    finish(s, &whole);
    psim_t *f = psim_create(a2, na2, PSIM_REC_SPIKES, 0, &err);    /* the final experiment, built in one go */
    int bad = psim_restore(f, saved, need, &err);
    if (bad) fprintf(stderr, "restore across ring lengths: %s\n", err.message);
    CHECK_EQ(bad, 0);
    CHECK_EQ(psim_step(f, 400), 400);
    finish(f, &back);
    CHECK(whole.n > 0);
    CHECK(same_spikes(&whole, &back));
    CHECK(whole.ng == back.ng && !memcmp(whole.g, back.g, whole.ng * sizeof *whole.g));
    CHECK(whole.st.fano == back.st.fano);
    free(saved); free(whole.sp); free(back.sp);
}

int main(int argc, char **argv) {
    const shape_t base = { 0 };
    saved_across_ring_lengths();
    /* an isolated network loaded at T_GROW spikes as it does there from the start and quiet until then */
    shape_t iso = { .grown = 1, .c_stim = 1 };
    run_t at_once = run(iso, 0, 100), grown = run(base, &iso, 100), grown7 = run(base, &iso, 7);
    CHECK(count(&at_once, 0, 1, T_GROW, STEPS) > 0);                  /* C does fire */
    CHECK(count(&at_once, 1, 1, T_GROW, STEPS) > 0);                  /* and D, from C */
    CHECK(same_spikes(&grown, &at_once));
    CHECK(same_spikes(&grown7, &at_once));                            /* however the steps are cut */
    CHECK_EQ(grown.st.spikes, at_once.st.spikes);
    CHECK(grown.st.fano == at_once.st.fano);
    CHECK_EQ(grown.st.pops, 4);

    /* reached from a running population: from the step it arrives, not before */
    shape_t lk = { .grown = 1, .link = LINK_STATIC };
    run_t lk_once = run(lk, 0, 100), lk_grown = run(base, &lk, 100), alone = run(base, 0, 100);
    CHECK(count(&lk_once, 0, 1, 0, T_GROW) > 0);                      /* there from the start, C hears A at once */
    CHECK_EQ(count(&lk_grown, 0, 1, 0, T_GROW), 0);
    CHECK(count(&lk_grown, 0, 1, T_GROW, STEPS) > 0);                 /* loaded, from then on */
    CHECK_EQ(count(&lk_grown, 0, 0, 0, STEPS), count(&alone, 0, 0, 0, STEPS));   /* A itself unchanged */
    CHECK_EQ(count(&lk_grown, 1, 0, 0, STEPS), count(&alone, 1, 0, 0, STEPS));

    /* a link that learns, built at T_GROW: there afterwards, silent at first, grown by A's spikes before D's */
    shape_t pl = { .grown = 1, .link = LINK_PLASTIC, .c_stim = 1 };
    run_t pl_a = run(base, &pl, 100), pl_b = run(base, &pl, 13);
    CHECK_EQ(alone.nplastic, 0);
    CHECK_EQ(pl_a.nplastic, 1);
    CHECK(same_spikes(&pl_a, &pl_b));
    CHECK(pl_a.ng == pl_b.ng && !memcmp(pl_a.g, pl_b.g, pl_a.ng * sizeof *pl_a.g));
    uint32_t moved = 0;
    for (size_t i = 0; i < pl_a.ng; i++) moved += pl_a.g[i] != 0;
    CHECK(moved > 0);

    /* grown twice: C -> D first, then nothing more (the same blob again changes nothing it has) */
    {
        static uint32_t a[PS_EXP_MAX_WORDS], b[PS_EXP_MAX_WORDS];
        uint32_t na = write(a, base), nb = write(b, iso);
        psim_error_t err;
        psim_t *s = psim_create(a, na, PSIM_REC_SPIKES, 0, &err);
        CHECK_EQ(psim_step(s, T_GROW), T_GROW);
        CHECK_EQ(psim_extend(s, b, nb, &err), 0);
        CHECK_EQ(psim_step(s, 200), 200);
        CHECK_EQ(psim_extend(s, b, nb, &err), 0);                     /* every node already has what it gives */
        CHECK_EQ(psim_step(s, STEPS - T_GROW - 200), STEPS - T_GROW - 200);
        run_t r = { 0 };
        finish(s, &r);
        CHECK(same_spikes(&r, &at_once));
        free(r.sp);
    }

    /* reaching into a running network: a static link from C into the running B. C is quiet until it
     * arrives, so this is the run with everything there from the start, to the step */
    shape_t rs = { .grown = 1, .c_stim = 1, .reach = REACH_STATIC };
    run_t rs_once = run(rs, 0, 100), rs_grown = run(base, &rs, 100), rs_grown7 = run(base, &rs, 7);
    CHECK(same_spikes(&rs_grown, &rs_once));
    CHECK(same_spikes(&rs_grown7, &rs_once));
    CHECK(count(&rs_grown, 1, 0, T_GROW, STEPS) > count(&grown, 1, 0, T_GROW, STEPS));   /* B hears C */
    CHECK_EQ(count(&rs_grown, 1, 0, 0, T_GROW), count(&alone, 1, 0, 0, T_GROW));        /* not before */
    CHECK_EQ(count(&rs_grown, 0, 0, 0, STEPS), count(&alone, 0, 0, 0, STEPS));          /* A as it was */

    /* a link that learns, into the running B: built on B's node, which keeps all it had */
    shape_t rp = { .grown = 1, .c_stim = 1, .reach = REACH_PLASTIC };
    run_t rp_a = run(base, &rp, 100), rp_b = run(base, &rp, 13);
    CHECK(same_spikes(&rp_a, &rp_b));
    CHECK_EQ(rp_a.nplastic, 1);
    CHECK(rp_a.ng == rp_b.ng && !memcmp(rp_a.g, rp_b.g, rp_a.ng * sizeof *rp_a.g));
    moved = 0;
    for (size_t i = 0; i < rp_a.ng; i++) moved += rp_a.g[i] != 16384;
    CHECK(moved > 0);
    {   /* with a learning projection there already: the new one comes after it */
        shape_t lb = { .base_learns = 1 }, lr = { .base_learns = 1, .grown = 1, .c_stim = 1, .reach = REACH_PLASTIC };
        run_t r1 = run(lb, &lr, 100), r2 = run(lb, &lr, 29);
        CHECK_EQ(r1.nplastic, 2);
        CHECK(same_spikes(&r1, &r2));
        free(r1.sp); free(r2.sp);
    }

    /* a link longer than its running target's ring: the ring grows (8 to 256), what it held moved; the same run
     * as with that ring from the start */
    {
        shape_t lg = { .grown = 1, .c_stim = 1, .reach = REACH_LONG };
        run_t lg_once = run(lg, 0, 100), lg_grown = run(base, &lg, 100), lg_grown7 = run(base, &lg, 7);
        CHECK(same_spikes(&lg_grown, &lg_once));
        CHECK(same_spikes(&lg_grown7, &lg_once));
        CHECK(count(&lg_grown, 1, 0, T_GROW + 200, STEPS) > count(&grown, 1, 0, T_GROW + 200, STEPS));   /* B hears C, late */
        CHECK(same_at(&lg_grown, &grown, 1, 0, 0, T_GROW + 201));     /* not before C's first spike has come all that way */
        /* and with a link that learns into B there already: its ring of sources due grows too */
        shape_t lb = { .base_learns = 1 }, lgl = lg;
        lgl.base_learns = 1;
        run_t a1 = run(lgl, 0, 100), a2 = run(lb, &lgl, 100), a3 = run(lb, &lgl, 11);
        CHECK(same_spikes(&a2, &a1));
        CHECK(same_spikes(&a3, &a1));
        CHECK(a1.ng == a2.ng && !memcmp(a1.g, a2.g, a1.ng * sizeof *a1.g));
        free(lg_once.sp); free(lg_grown.sp); free(lg_grown7.sp); free(a1.sp); free(a2.sp); free(a3.sp);
    }

    /* what must be refused, leaving the run as it was */
    refused((shape_t){ .big_b = 1 }, (shape_t){ .big_b = 1, .grown = 1, .reach = REACH_LONG }, PSIM_ERR_BUILD, "memory");
    refused((shape_t){ .base_learns = 1 }, (shape_t){ .base_learns = 1, .grown = 1, .reach = REACH_MANY, .n_many = PS_EXP_MAX_PLAST },
            PSIM_ERR_BUILD, "too many");                                   /* with A -> B, one more that learns than a node takes */
    refused(base, (shape_t){ .grown = 1, .reach = REACH_TWO_LAST_BAD }, PSIM_ERR_BUILD, "node (1,0)");   /* A's taken back too, ring and all */
    {   /* refused, then offered what fits at the same step: as if the refused one had never come. A node
         * left part-grown would not match the old blob any more, and this would be refused too */
        static uint32_t a[PS_EXP_MAX_WORDS], bad[PS_EXP_MAX_WORDS], good[PS_EXP_MAX_WORDS];
        shape_t two = { .grown = 1, .c_stim = 1, .reach = REACH_TWO }, worse = two;
        worse.reach = REACH_TWO_LAST_BAD;
        uint32_t na = write(a, base), nbad = write(bad, worse), ngood = write(good, two);
        psim_error_t err;
        psim_t *s = psim_create(a, na, PSIM_REC_SPIKES, 0, &err);
        run_t r = { 0 };
        CHECK_EQ(psim_step(s, T_GROW), T_GROW);
        CHECK_EQ(psim_extend(s, bad, nbad, &err), -1);
        CHECK_EQ(psim_extend(s, good, ngood, &err), 0);
        if (err.message[0]) fprintf(stderr, "  said: %s\n", err.message);
        CHECK_EQ(psim_step(s, STEPS - T_GROW), STEPS - T_GROW);
        finish(s, &r);
        run_t clean = run(base, &two, 100);                 /* grown so, with no refusal before it */
        CHECK(count(&clean, 0, 0, T_GROW, STEPS) > count(&alone, 0, 0, T_GROW, STEPS));   /* A hears C */
        CHECK(same_spikes(&r, &clean));
        CHECK(r.ng == clean.ng && !memcmp(r.g, clean.g, r.ng * sizeof *r.g));   /* (the learning link into A) */
        free(r.sp); free(clean.sp);
    }
    refused(base, (shape_t){ .id = 78, .grown = 1 }, PSIM_ERR_GROW, "another experiment");
    refused(base, (shape_t){ .grown = 1, .touch_a = 1 }, PSIM_ERR_GROW, "node (0,0)");
    refused(base, (shape_t){ .grown = 1, .ext = 1 }, PSIM_ERR_GROW, "external populations");
    refused((shape_t){ .base_learns = 1 }, (shape_t){ .grown = 1, .base_learns = 1, .new_learns_first = 1 },
            PSIM_ERR_GROW, "learn");
    refused(base, (shape_t){ .grown = 1, .too_big = 1 }, PSIM_ERR_BUILD, "node (0,1)");
    {
        static uint32_t a[PS_EXP_MAX_WORDS], b[PS_EXP_MAX_WORDS];
        uint32_t na = write(a, base), nb = write(b, iso);
        b[nb - 1] ^= 1u;                                             /* the CRC no longer matches */
        psim_error_t err;
        psim_t *s = psim_create(a, na, 0, 0, &err);
        CHECK_EQ(psim_extend(s, b, nb, &err), -1);
        CHECK_EQ(err.status, PSIM_ERR_BLOB);
        psim_destroy(s);
    }
    /* the learning ones in order, the running one first: taken */
    {
        shape_t lb = { .base_learns = 1 }, lg = { .grown = 1, .base_learns = 1, .link = LINK_PLASTIC, .c_stim = 1 };
        run_t r = run(lb, &lg, 100);
        CHECK_EQ(r.nplastic, 2);
        free(r.sp);
    }
    /* ---- shrinking ---- */
    enum { T_OUT = 900, T_BACK = 1200 };
    /* an isolated network taken out: the others as if it had never been; it, as it was until then */
    {
        change_t p[] = { { T_GROW, iso, 0 }, { T_OUT, base, 1 } };
        run_t r = run_plan(base, p, 2, 100), r7 = run_plan(base, p, 2, 7);
        CHECK(same_spikes(&r, &r7));
        CHECK(same_at(&r, &alone, 0, 0, 0, STEPS) && same_at(&r, &alone, 1, 0, 0, STEPS));
        CHECK(same_at(&r, &grown, 0, 1, 0, T_OUT) && same_at(&r, &grown, 1, 1, 0, T_OUT));
        CHECK(count(&grown, 0, 1, T_OUT, STEPS) > 0);
        CHECK_EQ(count(&r, 0, 1, T_OUT, STEPS) + count(&r, 1, 1, T_OUT, STEPS), 0);
        CHECK_EQ(r.st.pops, 2);
        free(r.sp); free(r7.sp);
    }
    /* taken out and put back: as new as at its first arrival */
    {
        change_t p[] = { { T_GROW, iso, 0 }, { T_OUT, base, 1 }, { T_BACK, iso, 0 } }, q[] = { { T_BACK, iso, 0 } };
        run_t r = run_plan(base, p, 3, 100), fresh = run_plan(base, q, 1, 100);
        CHECK(same_at(&r, &fresh, 0, 1, T_BACK, STEPS) && same_at(&r, &fresh, 1, 1, T_BACK, STEPS));
        CHECK(count(&r, 0, 1, T_BACK, STEPS) > 0);
        CHECK(same_at(&r, &alone, 0, 0, 0, STEPS) && same_at(&r, &alone, 1, 0, 0, STEPS));
        free(r.sp); free(fresh.sp);
    }
    /* a link into the running B taken away, the networks it joined staying */
    {
        change_t p[] = { { T_GROW, rs, 0 }, { T_OUT, iso, 1 } };
        run_t r = run_plan(base, p, 2, 100), r7 = run_plan(base, p, 2, 7);
        CHECK(same_spikes(&r, &r7));
        CHECK(same_at(&r, &alone, 0, 0, 0, STEPS));                                     /* A never heard C */
        CHECK(same_at(&r, &grown, 0, 1, 0, STEPS) && same_at(&r, &grown, 1, 1, 0, STEPS));   /* C, D as unlinked */
        CHECK(same_at(&r, &rs_grown, 1, 0, 0, T_OUT + 2));          /* B as linked, until what was on its way had come */
        /* C's spikes go to B no more (the routes made anew): only those on their way at T_OUT find nothing there */
        CHECK(count(&r, 0, 1, T_OUT, STEPS) > 100);
        CHECK(r.st.unmatched <= 16);
        free(r.sp); free(r7.sp);
    }
    /* a link that learns taken from B, which has one of its own that stays (A -> B): the one that stays
     * keeps learning, its block moved down; and the numbers of those that learn are worked out again */
    {
        shape_t lb = { .base_learns = 1 };
        shape_t full = { .base_learns = 1, .grown = 1, .c_stim = 1, .link = LINK_PLASTIC, .reach = REACH_PLASTIC };
        shape_t less = full;                                  /* A -> D (PLAST number 1) out: C -> B goes from 2 to 1 */
        less.no_link_d = 1;
        shape_t probed = less;                                /* then a weight probe on C -> B, by its new number */
        probed.probe_reach = 2;
        change_t p[] = { { T_GROW, full, 0 }, { T_OUT, less, 1 }, { T_BACK, probed, 0 } };
        run_t r = run_plan(lb, p, 3, 100), r13 = run_plan(lb, p, 3, 13);
        CHECK(same_spikes(&r, &r13));
        CHECK_EQ(r.nplastic, 2);
        CHECK(r.ng == r13.ng && !memcmp(r.g, r13.g, r.ng * sizeof *r.g));
        CHECK(r.nwsamples > 0);                               /* the probe found it */
        /* and taking C -> B away from B, whose A -> B is first: the block that stays is the first */
        shape_t nolearn = full;
        nolearn.reach = REACH_NONE;
        change_t q[] = { { T_GROW, full, 0 }, { T_OUT, nolearn, 1 } };
        run_t u = run_plan(lb, q, 2, 100), u9 = run_plan(lb, q, 2, 9);
        CHECK(same_spikes(&u, &u9));
        CHECK_EQ(u.nplastic, 2);                              /* A -> B and A -> D */
        free(r.sp); free(r13.sp); free(u.sp); free(u9.sp);
    }
    /* four learning links into B, the first taken away (and A -> D, which learns and is numbered before them):
     * the other three move down, their weights as they were, and are numbered two lower */
    {
        static uint32_t a[PS_EXP_MAX_WORDS], b[PS_EXP_MAX_WORDS], c[PS_EXP_MAX_WORDS];
        shape_t many = { .grown = 1, .c_stim = 1, .reach = REACH_MANY, .probe_many = 1, .link = LINK_PLASTIC }, fewer = many;
        fewer.drop_first = 1;
        fewer.no_link_d = 1;
        uint32_t na = write(a, base), nb = write(b, many), nc = write(c, fewer);
        psim_error_t err;
        psim_t *sm = psim_create(a, na, PSIM_REC_SPIKES | PSIM_REC_WEIGHTS, 0, &err);
        CHECK_EQ(psim_step(sm, T_GROW), T_GROW);
        CHECK_EQ(psim_extend(sm, b, nb, &err), 0);
        CHECK_EQ(psim_step(sm, T_OUT - T_GROW), T_OUT - T_GROW);
        CHECK_EQ(psim_plastic_count(sm), 5);                  /* B's four, then D's */
        static uint16_t before[4][256], after[3][256];
        size_t nbef[4], naft[3];
        /* numbered in the blob's order: A -> D is 0, B's four 1 to 4; after, B's three 0 to 2 */
        for (unsigned k = 0; k < 4; k++) nbef[k] = psim_weights(sm, k + 1, before[k], 256);
        CHECK_EQ(psim_shrink(sm, c, nc, &err), 0);
        CHECK_EQ(psim_plastic_count(sm), 3);
        for (unsigned k = 0; k < 3; k++) {
            naft[k] = psim_weights(sm, k, after[k], 256);
            CHECK(naft[k] == nbef[k + 1] && !memcmp(after[k], before[k + 1], naft[k] * sizeof after[k][0]));
        }
        uint32_t moved = 0;
        for (unsigned k = 1; k < 4; k++) for (size_t i = 0; i < nbef[k]; i++) moved += before[k][i] != 0;
        CHECK(moved > 0);                                     /* (they had learnt something worth keeping) */
        psim_weight_t ws[256];
        while (psim_drain_weights(sm, ws, 256) > 0) {}
        CHECK_EQ(psim_step(sm, STEPS - T_OUT), STEPS - T_OUT);   /* and go on learning */
        size_t nws = psim_drain_weights(sm, ws, 256);           /* the probe on the second, by its new number */
        CHECK(nws > 0 && ws[0].proj == 0);
        /* as they would have with the silent one there all along: it carried nothing and learnt nothing */
        psim_t *sk = psim_create(a, na, PSIM_REC_SPIKES, 0, &err);
        CHECK_EQ(psim_step(sk, T_GROW), T_GROW);
        CHECK_EQ(psim_extend(sk, b, nb, &err), 0);
        CHECK_EQ(psim_step(sk, STEPS - T_GROW), STEPS - T_GROW);
        for (unsigned k = 0; k < 3; k++) {
            static uint16_t gs[256], gk[256];
            size_t ns = psim_weights(sm, k, gs, 256), nk = psim_weights(sk, k + 2, gk, 256);
            CHECK(ns == nk && !memcmp(gs, gk, ns * sizeof gs[0]));
        }
        run_t rm = { 0 }, rk = { 0 };
        finish(sm, &rm); finish(sk, &rk);
        CHECK(same_at(&rm, &rk, 0, 0, 0, STEPS) && same_at(&rm, &rk, 1, 0, 0, STEPS) && same_at(&rm, &rk, 0, 1, 0, STEPS));
        /* (D's are not the same: A -> D, taken away, had learnt to carry something) */
        free(rm.sp); free(rk.sp);
    }

    /* what a shrink must refuse, leaving the run as it was */
    {
        static uint32_t a[PS_EXP_MAX_WORDS], b[PS_EXP_MAX_WORDS];
        struct { shape_t now, to; const char *says; } bad[] = {
            { base, iso, "adds to a node" },
            { iso, (shape_t){ .grown = 1, .c_stim = 1, .touch_c = 1 }, "taking projections" },
            { iso, (shape_t){ .id = 78 }, "another experiment" },
            { (shape_t){ .grown = 1, .c_stim = 1, .extra_e = 1 }, iso, "taking projections" },     /* E out of C's node */
            { iso, rs, "taking projections" },                                                  /* a projection added */
            { (shape_t){ .grown = 1, .c_stim = 1, .reach = REACH_PLASTIC },                       /* a weight probe added */
              (shape_t){ .grown = 1, .c_stim = 1, .reach = REACH_PLASTIC, .probe_reach = 1 }, "taking projections" },
        };
        for (unsigned k = 0; k < sizeof bad / sizeof bad[0]; k++) {
            uint32_t na = write(a, bad[k].now), nb = write(b, bad[k].to);
            psim_error_t err;
            psim_t *sa = psim_create(a, na, PSIM_REC_SPIKES, 0, &err), *sb = psim_create(a, na, PSIM_REC_SPIKES, 0, &err);
            CHECK_EQ(psim_step(sa, 400), 400);
            CHECK_EQ(psim_shrink(sa, b, nb, &err), -1);
            CHECK_EQ(err.status, PSIM_ERR_GROW);
            if (!strstr(err.message, bad[k].says)) { fprintf(stderr, "  said: %s\n", err.message); CHECK(0); }
            CHECK_EQ(psim_step(sa, STEPS - 400), STEPS - 400);
            CHECK_EQ(psim_step(sb, STEPS), STEPS);
            run_t ra = { 0 }, rb = { 0 };
            finish(sa, &ra); finish(sb, &rb);
            CHECK(same_spikes(&ra, &rb));
            free(ra.sp); free(rb.sp);
        }
    }

    rings_from_inside();
    if (argc > 1) grow_a_world(argv[1]);
    free(at_once.sp); free(grown.sp); free(grown7.sp); free(lk_once.sp); free(lk_grown.sp); free(alone.sp);
    free(pl_a.sp); free(pl_b.sp); free(rs_once.sp); free(rs_grown.sp); free(rs_grown7.sp); free(rp_a.sp); free(rp_b.sp);
    return CHECK_DONE();
}
