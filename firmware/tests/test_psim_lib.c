/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* The simulator library (picospinn/psim.h): a run stepped in pieces is the same run, two
 * simulations do not disturb each other, and the controller's code is one at a time.
 *
 *   test_psim_lib BLOB_DIR      (studio/testdata/golden/blobs)
 */
#include "check.h"
#include <stdlib.h>
#include <string.h>
#include "picospinn/experiment.h"
#include "picospinn/psim.h"

typedef struct {
    psim_spike_t *sp; size_t nsp;
    psim_volt_t *vo; size_t nvo;
    psim_cp_row_t *cp; size_t ncp;
    psim_stats_t st;
} result_t;

static uint32_t blob[PS_EXP_MAX_WORDS];

static uint32_t load(const char *dir, const char *name) {
    char path[1024]; snprintf(path, sizeof path, "%s/%s.bin", dir, name);
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(2); }
    static uint8_t b[4 * PS_EXP_MAX_WORDS];
    size_t nb = fread(b, 1, sizeof b, f); fclose(f);
    for (size_t i = 0; i < nb / 4; i++)
        blob[i] = (uint32_t)b[4 * i] | (uint32_t)b[4 * i + 1] << 8 | (uint32_t)b[4 * i + 2] << 16 | (uint32_t)b[4 * i + 3] << 24;
    return (uint32_t)(nb / 4);
}

static void collect(psim_t *s, result_t *r) {
    psim_spike_t sp[300]; psim_volt_t vo[300]; psim_cp_row_t cp[300]; size_t n;
    while ((n = psim_drain_spikes(s, sp, 300)) > 0) {
        r->sp = realloc(r->sp, (r->nsp + n) * sizeof *sp); memcpy(r->sp + r->nsp, sp, n * sizeof *sp); r->nsp += n;
    }
    while ((n = psim_drain_volts(s, vo, 300)) > 0) {
        r->vo = realloc(r->vo, (r->nvo + n) * sizeof *vo); memcpy(r->vo + r->nvo, vo, n * sizeof *vo); r->nvo += n;
    }
    while ((n = psim_drain_traj(s, cp, 300)) > 0) {
        r->cp = realloc(r->cp, (r->ncp + n) * sizeof *cp); memcpy(r->cp + r->ncp, cp, n * sizeof *cp); r->ncp += n;
    }
}

/* Run `steps` steps, `chunk` at a time (0: a varying size), draining after each piece. */
static result_t run(uint32_t nw, uint32_t flags, uint32_t steps, uint32_t chunk) {
    result_t r; memset(&r, 0, sizeof r);
    psim_error_t err;
    psim_t *s = psim_create(blob, nw, flags | PSIM_REC_SPIKES | PSIM_REC_VOLTS | PSIM_REC_TRAJ, steps, &err);
    CHECK(s != 0);
    if (!s) { fprintf(stderr, "%s\n", err.message); return r; }
    for (uint32_t left = steps; left > 0; ) {
        uint32_t want = chunk ? chunk : 1u + rnd() % 97u;
        if (want > left) want = left;
        uint32_t ran = psim_step(s, want);
        collect(s, &r);
        left -= ran;
        if (ran < want) break;
    }
    psim_finish(s);
    collect(s, &r);
    psim_stats(s, &r.st);
    psim_destroy(s);
    return r;
}

static void same(const result_t *a, const result_t *b) {
    CHECK_EQ(a->nsp, b->nsp); CHECK_EQ(a->nvo, b->nvo); CHECK_EQ(a->ncp, b->ncp);
    CHECK(a->nsp == b->nsp && (a->nsp == 0 || !memcmp(a->sp, b->sp, a->nsp * sizeof *a->sp)));
    CHECK(a->nvo == b->nvo && (a->nvo == 0 || !memcmp(a->vo, b->vo, a->nvo * sizeof *a->vo)));
    CHECK(a->ncp == b->ncp && (a->ncp == 0 || !memcmp(a->cp, b->cp, a->ncp * sizeof *a->cp)));
    CHECK_EQ(a->st.steps, b->st.steps); CHECK_EQ(a->st.spikes, b->st.spikes);
    CHECK(a->st.fano == b->st.fano);
    CHECK_EQ(a->st.busiest_packets, b->st.busiest_packets);
    CHECK_EQ(a->st.cp_steps, b->st.cp_steps); CHECK_EQ(a->st.cp_x, b->st.cp_x); CHECK_EQ(a->st.ctrl_rows, b->st.ctrl_rows);
}

static void release(result_t *r) { free(r->sp); free(r->vo); free(r->cp); }

/* A population that takes resets (PS_POP_RESETS, docs/23), in a whole network: IN (0,0) fires at step 20, and its
 * projection of PS_RESET_WEIGHT reaches OUT (1,0), which a pulse at step 10 had charged to 0.6 (and, `high`, a strong
 * one at that step makes fire, unless it comes with the reset). What OUT's probe shows at each step, and OUT's
 * spikes. */
static unsigned resets_run(bool takes, uint32_t high, int32_t *v, unsigned steps) {
    static uint32_t b[128];
    ps_exp_writer_t wr;
    const ps_lif_params_t lif = { 0, PS_Q16(-0.1), PS_Q16(1.0), PS_Q16(1.0), 0 };
    ps_coord_t in = { 0, 0 }, out = { 1, 0 };
    ps_exp_begin(&wr, b, 128, 44, (ps_dims_t){ 2, 2 });
    ps_exp_pop(&wr, in, 1, 1, &lif);
    ps_exp_pop(&wr, out, 1, 3, &lif);
    if (takes) ps_exp_pop_resets(&wr);
    ps_exp_proj(&wr, in, 1, out, 1, PS_CONN_ALL_TO_ALL, PS_RESET_WEIGHT, 1);
    ps_exp_stim(&wr, in, 1, 20, 0, PS_Q16(2.0));
    ps_exp_stim(&wr, out, 1, 10, 0, PS_Q16(0.6));
    if (high) ps_exp_stim(&wr, out, 1, high, 0, PS_Q16(5.0));
    ps_exp_stim(&wr, out, 1, 30, 0, PS_Q16(0.3));
    ps_exp_probe(&wr, out, 1, 2);
    uint32_t n = ps_exp_end(&wr);
    CHECK_EQ(ps_exp_check(b, n), PS_EXP_OK);
    psim_t *s = psim_create(b, n, PSIM_REC_VOLTS | PSIM_REC_SPIKES, steps, 0);
    CHECK(s != 0);
    if (!s) return 0;
    CHECK_EQ(psim_step(s, steps), steps);
    static psim_volt_t pv[64]; static psim_spike_t sp[64];
    size_t nv = psim_drain_volts(s, pv, 64), ns = psim_drain_spikes(s, sp, 64);
    psim_destroy(s);
    CHECK_EQ(nv, steps);
    for (size_t i = 0; i < nv && i < steps; i++) v[pv[i].step] = pv[i].v;
    unsigned out_spikes = 0;
    for (size_t i = 0; i < ns; i++) out_spikes += sp[i].x == 1;
    return out_spikes;
}

static void resets(void) {
    int32_t v[40];
    /* (IN's spike of step 20 is at another node: it arrives at step 22)
     * emptied at step 22: v_reset, not rest and not the sum; no spike; and it counts again from there */
    CHECK_EQ(resets_run(true, 0, v, 40), 0u);
    CHECK_EQ(v[21], PS_Q16(0.6)); CHECK_EQ(v[22], PS_Q16(-0.1)); CHECK_EQ(v[29], PS_Q16(-0.1)); CHECK_EQ(v[30], PS_Q16(-0.1) + PS_Q16(0.3));
    /* the step's other input goes with it: a pulse that makes the three fire a step earlier does nothing on that step */
    CHECK_EQ(resets_run(true, 21, v, 40), 3u);
    CHECK_EQ(resets_run(true, 22, v, 40), 0u);
    CHECK_EQ(v[22], PS_Q16(-0.1)); CHECK_EQ(v[30], PS_Q16(-0.1) + PS_Q16(0.3));
    /* a population that takes none: the same weight is a large negative input, and stays one */
    CHECK_EQ(resets_run(false, 0, v, 40), 0u);
    CHECK_EQ(v[22], PS_Q16(0.6) + PS_RESET_WEIGHT); CHECK_EQ(v[30], PS_Q16(0.6) + PS_RESET_WEIGHT + PS_Q16(0.3));
    /* what a blob may not say: a bit above it in the POP record's last word; resets for an Izhikevich population */
    static uint32_t b[64];
    ps_exp_writer_t wr;
    const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.9), 2 };
    ps_coord_t at = { 0, 0 };
    for (unsigned bad = 0; bad < 4; bad++) {
        ps_exp_begin(&wr, b, 64, 45, (ps_dims_t){ 2, 2 });
        ps_exp_pop(&wr, at, 1, 4, &lif);
        ps_exp_pop_resets(&wr);
        if (bad == 1) wr.w[wr.n - 1u] |= 1u << 17;
        const ps_q16_t izh[PS_MODEL_PARAMS] = { PS_Q16(0.02), PS_Q16(0.2), PS_Q16(-65.0), PS_Q16(8.0), 0, 0 };
        const ps_q16_t alif[PS_MODEL_PARAMS] = { PS_Q16(0.98), PS_Q16(0.1), 0, 0, 0, 0 };
        if (bad >= 2) ps_exp_model(&wr, at, 1, bad == 2 ? PS_MODEL_IZHIKEVICH : PS_MODEL_ALIF, bad == 2 ? izh : alif);
        uint32_t n = ps_exp_end(&wr);
        CHECK_EQ(ps_exp_check(b, n), bad == 1 ? PS_EXP_ERR_RECORD : PS_EXP_OK);
        psim_error_t e = { 0 };
        psim_t *s = psim_create(b, n, 0, 10, &e);
        CHECK_EQ(s != 0, bad == 0 || bad == 3);
        if (s) psim_destroy(s);
    }
    /* ps_exp_pop_resets anywhere but right after a population: the writer says so */
    ps_exp_begin(&wr, b, 64, 46, (ps_dims_t){ 2, 2 });
    ps_exp_pop_resets(&wr);
    CHECK(wr.overflow);
    ps_exp_begin(&wr, b, 64, 46, (ps_dims_t){ 2, 2 });
    ps_exp_pop(&wr, at, 1, 4, &lif);
    ps_exp_stim(&wr, at, 1, 3, 0, PS_Q16(2.0));
    ps_exp_pop_resets(&wr);
    CHECK(wr.overflow);
}

#if PS_EXP_VPROBE
/* A VPROBE (docs/19): every neuron of the population, on the steps that are multiples of `every`,
 * and the same values a point probe gives. */
static void vprobe_volts(void) {
    static uint32_t b[256];
    ps_exp_writer_t wr;
    const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.9), 2 };
    ps_exp_begin(&wr, b, 256, 31, (ps_dims_t){ 2, 2 });
    ps_exp_pop(&wr, (ps_coord_t){ 1, 0 }, 1, 10, &lif);
    ps_exp_stim(&wr, (ps_coord_t){ 1, 0 }, 1, 0, 2, PS_Q16(0.3));
    ps_exp_probe(&wr, (ps_coord_t){ 1, 0 }, 1, 2);
    ps_exp_vprobe(&wr, (ps_coord_t){ 1, 0 }, 1, 3);
    uint32_t n = ps_exp_end(&wr);
    CHECK_EQ(ps_exp_check(b, n), PS_EXP_OK);
    psim_t *s = psim_create(b, n, PSIM_REC_VOLTS, 30, 0);
    CHECK(s != 0);
    if (!s) return;
    CHECK_EQ(psim_step(s, 30), 30u);                        /* (no environment: it never ends by itself) */
    static psim_volt_t v[1000];
    size_t nv = psim_drain_volts(s, v, 1000);
    psim_destroy(s);
    CHECK_EQ(nv, 30u + 10u * 10u);                          /* the point probe every step; 10 neurons on 10 steps */
    unsigned whole = 0, agree = 0;
    for (size_t i = 0; i < nv; i++)
        for (size_t j = i + 1; j < nv && v[j].step == v[i].step; j++)
            if (v[i].neuron == 2 && v[j].neuron == 2) { agree += v[i].v == v[j].v; whole++; }
    CHECK_EQ(whole, 10u); CHECK_EQ(agree, 10u);              /* neuron 2 twice on those steps, the same both times */
}

#if PS_NET_PLASTIC
/* A WSNAP (docs/19, stage 4): a projection's 18 weights in pieces of 4, piece T % 10 on step T, and
 * the same values a weight probe of one of its synapses gives on the steps both record it. */
static void wsnap_weights(void) {
    static uint32_t b[256];
    ps_exp_writer_t wr;
    const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.9), 2 };
    ps_coord_t in = { 0, 0 }, out = { 1, 0 };
    ps_exp_begin(&wr, b, 256, 33, (ps_dims_t){ 2, 2 });
    ps_exp_pop(&wr, in, 1, 6, &lif);
    ps_exp_pop(&wr, out, 1, 3, &lif);
    ps_exp_proj(&wr, in, 1, out, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.5), 2);
    ps_exp_plast(&wr, out, 1, PS_PLAST_SOFT | PS_PLAST_ALL, 655, 688, 62340, 63387, 0, 0, 1500, 0, 0, 0);
    ps_exp_stim(&wr, in, 1, 3, 7, PS_Q16(2.0));
    ps_exp_wprobe(&wr, out, 1, 0, 1, 2, 1);                 /* synapse 1 -> 2 (number 5, in piece 1) every step */
    ps_exp_wsnap(&wr, out, 1, 0, 10, 4);
    uint32_t n = ps_exp_end(&wr);
    CHECK_EQ(ps_exp_check(b, n), PS_EXP_OK);
    psim_t *s = psim_create(b, n, PSIM_REC_WEIGHTS, 30, 0);
    CHECK(s != 0);
    if (!s) return;
    CHECK_EQ(psim_step(s, 30), 30u);
    static psim_weight_t g[200];
    size_t ng = psim_drain_weights(s, g, 200);
    psim_destroy(s);
    CHECK_EQ(ng, 30u + 3u * 18u);                           /* the probe every step; 18 weights on each of 3 snapshots */
    unsigned snap = 0, both = 0, agree = 0, wrong_piece = 0;
    for (size_t i = 0; i < ng; i++) {
        const unsigned syn = g[i].pre * 3u + g[i].post;
        bool probe_too = false;
        for (size_t j = 0; j < ng; j++)
            if (j != i && g[j].step == g[i].step && g[j].pre == g[i].pre && g[j].post == g[i].post) {
                probe_too = true; agree += g[j].g == g[i].g;
            }
        if (g[i].pre == 1 && g[i].post == 2 && !probe_too) continue;     /* the probe's own rows */
        if (probe_too) { both++; continue; }
        snap++;
        wrong_piece += g[i].step % 10u != syn / 4u;
    }
    CHECK_EQ(both, 6u); CHECK_EQ(agree, 6u);                 /* steps 1, 11, 21: each of the two rows sees the other */
    CHECK_EQ(snap, 51u); CHECK_EQ(wrong_piece, 0u);
}

/* A range (docs/22, PS_PLAST_RANGE): a synapse delivers w_min at g = 0, the projection's weight at g = 1, and
 * w_min + (weight - w_min) * g between. One source neuron fires once; the target's voltage is what arrived. */
static int32_t range_one(uint16_t g, bool rewire) {
    static uint32_t b[256];
    ps_exp_writer_t wr;
    const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.9), 2 };
    ps_coord_t in = { 0, 0 }, out = { 1, 0 };
    ps_exp_begin(&wr, b, 256, 41, (ps_dims_t){ 2, 2 });
    ps_exp_pop(&wr, in, 1, rewire ? 2 : 1, &lif);
    ps_exp_pop(&wr, out, 1, 1, &lif);
    ps_exp_proj(&wr, in, 1, out, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.4), 1);
    /* (no learning: a_plus and a_minus 0. Rewiring then only chooses, at the start: one of the two sources) */
    if (rewire) ps_exp_plast_rewire(&wr, out, 1, 0, 0, 0, 62340, 62340, g, g, 1500, 0, 1, 7, 0, g, 0);
    else ps_exp_plast(&wr, out, 1, 0, 0, 0, 62340, 62340, g, g, 1500, 0, 0, 0);
    ps_exp_plast_range(&wr, PS_Q16(-0.5));
    ps_exp_stim(&wr, in, 1, 3, 0, PS_Q16(2.0));              /* every source fires at step 3, once */
    ps_exp_probe(&wr, out, 1, 0);
    uint32_t n = ps_exp_end(&wr);
    CHECK_EQ(ps_exp_check(b, n), PS_EXP_OK);
    psim_t *s = psim_create(b, n, PSIM_REC_VOLTS, 12, 0);
    CHECK(s != 0);
    if (!s) return 0;
    CHECK_EQ(psim_step(s, 12), 12u);
    static psim_volt_t v[16];
    size_t nv = psim_drain_volts(s, v, 16);
    psim_destroy(s);
    for (size_t i = 0; i < nv; i++) if (v[i].v) return v[i].v;       /* the first step it is not at rest */
    return 0;
}

/* The same network written with a range, or as the pair it stands for: a projection that learns with the
 * weight (weight - w_min), and a fixed one of w_min beside it. The same spikes and the same g, learning or not. */
static size_t range_run(bool twin, ps_conn_t conn, uint8_t flags, uint32_t norm, psim_spike_t *sp, size_t cap, uint16_t *g, size_t *ng) {
    static uint32_t b[256];
    ps_exp_writer_t wr;
    const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.9), 2 };
    ps_coord_t in = { 0, 0 }, out = { 1, 0 };
    ps_exp_begin(&wr, b, 256, 42, (ps_dims_t){ 2, 2 });
    ps_exp_pop(&wr, in, 1, 6, &lif);
    ps_exp_pop(&wr, out, 1, 6, &lif);
    ps_exp_proj(&wr, in, 1, out, 1, conn, twin ? PS_Q16(0.9) - PS_Q16(-0.3) : PS_Q16(0.9), 2);
    ps_exp_plast(&wr, out, 1, flags, 655, 688, 62340, 63387, 8192, 24576, 400, (flags & PS_PLAST_REWARD) ? 65000 : 0, norm, norm ? 3 : 0);
    if (twin) ps_exp_proj(&wr, in, 1, out, 1, conn, PS_Q16(-0.3), 2);
    else ps_exp_plast_range(&wr, PS_Q16(-0.3));
    ps_exp_stim_poisson(&wr, in, 1, 0, 9000, PS_Q16(2.0));
    ps_exp_stim_poisson(&wr, out, 1, 0, 3000, PS_Q16(0.8));
    if (flags & PS_PLAST_REWARD) { ps_exp_stim(&wr, out, 1, 50, 60, PS_Q16(0.5)); wr.w[wr.n - 4] |= 3u << 24; }   /* (kind 3: a reward) */
    uint32_t n = ps_exp_end(&wr);
    CHECK_EQ(ps_exp_check(b, n), PS_EXP_OK);
    psim_t *s = psim_create(b, n, PSIM_REC_SPIKES, 600, 0);
    CHECK(s != 0);
    if (!s) return 0;
    CHECK_EQ(psim_step(s, 600), 600u);
    size_t ns = psim_drain_spikes(s, sp, cap);
    *ng = psim_weights(s, 0, g, 64);
    psim_destroy(s);
    return ns;
}

static void range(void) {
    /* the ends and the middle: -0.5 at g = 0, 0.4 at g = 1, w_min + 0.9 * g between (rounded down, as without a range) */
    CHECK_EQ(range_one(0, false), PS_Q16(-0.5));
    CHECK_EQ(range_one(32768, false), PS_Q16(0.4));
    CHECK_EQ(range_one(16384, false), PS_Q16(-0.5) + (int32_t)(((int64_t)16384 * (PS_Q16(0.4) - PS_Q16(-0.5))) >> 15));
    CHECK_EQ(range_one(8192, false), PS_Q16(-0.5) + (int32_t)(((int64_t)8192 * (PS_Q16(0.4) - PS_Q16(-0.5))) >> 15));
    /* rewiring, one synapse a target and two sources firing: the synapse that is not there delivers nothing */
    CHECK_EQ(range_one(16384, true), range_one(16384, false));
    static const struct { ps_conn_t conn; uint8_t flags; uint32_t norm; } cases[] = {
        { PS_CONN_ALL_TO_ALL, PS_PLAST_SOFT | PS_PLAST_ALL, 0 },                 /* lazy rows */
        { PS_CONN_ALL_TO_ALL, PS_PLAST_SOFT | PS_PLAST_ALL, 3u * 16384u },       /* a fixed total: at once */
        { PS_CONN_ALL_TO_ALL, PS_PLAST_REWARD, 0 },                              /* waiting for a reward */
        { PS_CONN_ONE_TO_ONE, 0, 0 },
    };
    for (unsigned k = 0; k < sizeof cases / sizeof cases[0]; k++) {
        static psim_spike_t a[8192], c[8192];
        uint16_t ga[64], gc[64];
        size_t nga = 0, ngc = 0;
        size_t na = range_run(false, cases[k].conn, cases[k].flags, cases[k].norm, a, 8192, ga, &nga);
        size_t nc = range_run(true, cases[k].conn, cases[k].flags, cases[k].norm, c, 8192, gc, &ngc);
        CHECK(na > 200u && na < 8192u);
        CHECK_EQ(na, nc); CHECK_EQ(nga, ngc); CHECK(nga > 0);
        if (na == nc) CHECK(memcmp(a, c, na * sizeof a[0]) == 0);
        if (nga == ngc) CHECK(memcmp(ga, gc, nga * sizeof ga[0]) == 0);
        bool moved = false;
        for (size_t i = 1; i < nga; i++) moved |= ga[i] != ga[0];
        CHECK(moved);
    }
    /* what a blob may not say: a w_min at or above the weight; a difference that is no Q16.16; a flag unknown */
    static uint32_t b[64];
    ps_exp_writer_t wr;
    const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.9), 2 };
    ps_coord_t at = { 0, 0 };
    for (unsigned bad = 0; bad < 5; bad++) {
        ps_exp_begin(&wr, b, 64, 43, (ps_dims_t){ 2, 2 });
        ps_exp_pop(&wr, at, 1, 4, &lif);
        ps_exp_pop(&wr, at, 2, 4, &lif);
        ps_exp_proj(&wr, at, 1, at, 2, PS_CONN_ALL_TO_ALL, bad == 3 ? PS_Q16(20000.0) : PS_Q16(0.5), 1);
        ps_exp_plast(&wr, at, 2, 0, 655, 688, 62340, 63387, 0, 0, 1500, 0, 0, 0);
        ps_exp_plast_range(&wr, bad == 1 ? PS_Q16(0.5) : bad == 2 ? PS_Q16(0.75) : bad == 3 ? PS_Q16(-20000.0) : PS_Q16(-0.5));
        if (bad == 4) wr.w[wr.plast_at + 1u] |= 32u << 24;
        uint32_t n = ps_exp_end(&wr);
        CHECK_EQ(ps_exp_check(b, n), bad ? PS_EXP_ERR_RECORD : PS_EXP_OK);
    }
}

/* Two learning projections: 0 onto (1,0), 1 onto (0,0) with a WSNAP; with or without projection 0. */
static uint32_t wsnap_pair(uint32_t *b, bool first) {
    ps_exp_writer_t wr;
    const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.9), 2 };
    ps_coord_t in = { 0, 0 }, out = { 1, 0 };
    ps_exp_begin(&wr, b, 256, 34, (ps_dims_t){ 2, 2 });
    ps_exp_pop(&wr, in, 1, 6, &lif);
    ps_exp_pop(&wr, out, 1, 3, &lif);
    if (first) {
        ps_exp_proj(&wr, in, 1, out, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.5), 2);
        ps_exp_plast(&wr, out, 1, PS_PLAST_SOFT | PS_PLAST_ALL, 655, 688, 62340, 63387, 0, 0, 1500, 0, 0, 0);
    }
    ps_exp_proj(&wr, out, 1, in, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.25), 1);
    ps_exp_plast(&wr, in, 1, 0, 328, 328, 62340, 62340, 8192, 24576, 1500, 0, 0, 0);
    ps_exp_stim(&wr, in, 1, 3, 7, PS_Q16(2.0));
    ps_exp_wsnap(&wr, in, 1, first ? 1 : 0, 10, 18);       /* the same projection, by its number then */
    return ps_exp_end(&wr);
}

/* A shrink that takes away an earlier projection that learns: the WSNAP of a later one is kept, and goes
 * on under the projection's new number (as a weight probe's does). */
static void wsnap_after_shrink(void) {
    static uint32_t big[256], small[256];
    uint32_t nb = wsnap_pair(big, true), ns = wsnap_pair(small, false);
    CHECK_EQ(ps_exp_check(big, nb), PS_EXP_OK); CHECK_EQ(ps_exp_check(small, ns), PS_EXP_OK);
    psim_t *s = psim_create(big, nb, PSIM_REC_WEIGHTS, 0, 0);
    CHECK(s != 0);
    if (!s) return;
    CHECK_EQ(psim_step(s, 20), 20u);
    psim_error_t err;
    CHECK_EQ(psim_shrink(s, small, ns, &err), 0);
    CHECK_EQ(psim_step(s, 20), 20u);
    static psim_weight_t g[200];
    size_t ng = psim_drain_weights(s, g, 200);
    psim_destroy(s);
    CHECK_EQ(ng, 4u * 18u);                                 /* steps 0, 10, 20, 30: all 18 at once */
    unsigned before = 0, after = 0;
    for (size_t i = 0; i < ng; i++) {
        if (g[i].step < 20) before += g[i].proj == 1; else after += g[i].proj == 0;
        CHECK_EQ(g[i].x, 0); CHECK_EQ(g[i].step % 10u, 0u);
    }
    CHECK_EQ(before, 36u); CHECK_EQ(after, 36u);
}
#endif
#endif


#if PS_NET_PLASTIC
/* The blob with learning and adaptation stopping at step S: every PLAST record's `until` and every
 * adaptive MODEL's p4 (PS_MODEL_UNTIL set) lowered to S, as a blob that started with them; CRC redone. */
static uint32_t until_at(const uint32_t *in, uint32_t nw, uint32_t S, uint32_t *out, unsigned what) {
    memcpy(out, in, nw * sizeof *out);
    for (uint32_t k = 5; k < nw; ) {
        const uint32_t type = out[k] >> 24, len = (out[k] >> 16) & 0xFFu;
        uint32_t *b = &out[k + 1];
        if (type == PS_REC_PLAST && (what & PS_STOP_LEARNING) && b[4] > S) b[4] = S;
        if (type == PS_REC_MODEL && (what & PS_STOP_ADAPT)) {
            const uint32_t model = (b[0] >> 24) & 0x0Fu;
            if (model == 2 || model == 3) {
                if (!(b[0] >> 24 & PS_MODEL_UNTIL)) { b[0] |= PS_MODEL_UNTIL << 24; b[5] = S; }
                else if (b[5] > S) b[5] = S;
            }
        }
        k += 1 + len;
    }
    out[4] = 0;
    out[4] = ps_crc32(out, nw * 4u);
    return nw;
}

typedef struct { result_t r; uint16_t *g; size_t ng; } stopped_t;

/* Run steps, stopping (psim_stop) at S when stop is set; spikes, voltages and every learning weight at the end. */
static stopped_t run_stop(const uint32_t *b, uint32_t nw, uint32_t steps, uint32_t S, unsigned what, bool stop) {
    stopped_t o; memset(&o, 0, sizeof o);
    psim_error_t err;
    psim_t *s = psim_create(b, nw, PSIM_REC_SPIKES | PSIM_REC_VOLTS, 0, &err);
    CHECK(s != 0);
    if (!s) { fprintf(stderr, "%s\n", err.message); return o; }
    uint32_t first = stop ? S : steps;
    CHECK_EQ(psim_step(s, first), first);
    collect(s, &o.r);
    if (stop) {
        CHECK_EQ(psim_stop(s, S - 1, what), -1);           /* a step that has run */
        CHECK_EQ(psim_stop(s, S, 4u), -1);                 /* no such thing to stop */
        CHECK_EQ(psim_stop(s, S, 0u), -1);
        CHECK_EQ(psim_stop(s, S, what), 0);
        CHECK_EQ(psim_stop(s, S + 50, what), 0);           /* later than it is now: never raised */
        CHECK_EQ(psim_step(s, steps - S), steps - S);
        collect(s, &o.r);
    }
    for (uint32_t k = 0; k < psim_plastic_count(s); k++) {
        psim_plastic_t pi; CHECK_EQ(psim_plastic_info(s, k, &pi), 0);
        o.g = realloc(o.g, (o.ng + pi.nsyn + 1) * sizeof *o.g);
        o.ng += psim_weights(s, k, o.g + o.ng, pi.nsyn);
    }
    psim_stats(s, &o.r.st);
    psim_destroy(s);
    return o;
}

/* psim_stop at S is the blob with its untils at S: spikes, voltages, statistics and weights, for learning
 * (pair STDP, eligibilities with rewards, fixed totals, rewiring), adaptation (ALIF, homeostatic), and
 * blobs with their own untils before and after S. */
static void stop_is_until(const char *dir) {
    static const struct { const char *name; uint32_t steps; } cases[] = {
        { "tools__loader__examples__stdp_pair", 3000 },
        { "tools__loader__examples__stdp_layer", 3000 },
        { "tools__loader__examples__stdp_competition", 3000 },
        { "tools__loader__examples__stdp_window", 3000 },
        { "tools__loader__examples__stdp_until", 3000 },
        { "tools__loader__examples__reward_pair", 3000 },
        { "notebook__book2__09-third-factor__reward", 3000 },
        { "tools__loader__examples__homeostasis", 3000 },
        { "notebook__book2__06-homeostasis__homeostasis", 3000 },
        { "notebook__book1__15-adaptive-threshold__alif", 2000 },
        { "tools__loader__examples__adapt_until", 3000 },
        { "tools__loader__examples__rewire_discovery", 3000 },
    };
    static uint32_t low[PS_EXP_MAX_WORDS];
    unsigned changed = 0;
    for (size_t c = 0; c < sizeof cases / sizeof cases[0]; c++) {
        uint32_t nw = load(dir, cases[c].name);
        unsigned changed_here = 0;
        for (unsigned what = 1; what <= 3; what++) {
            for (uint32_t S = 1; S < cases[c].steps; S += cases[c].steps / 2) {
                until_at(blob, nw, S, low, what);
                stopped_t a = run_stop(blob, nw, cases[c].steps, S, what, true);
                stopped_t b = run_stop(low, nw, cases[c].steps, S, what, false);
                same(&a.r, &b.r);
                CHECK_EQ(a.ng, b.ng);
                CHECK(a.ng == b.ng && (a.ng == 0 || !memcmp(a.g, b.g, a.ng * sizeof *a.g)));
                stopped_t free_run = run_stop(blob, nw, cases[c].steps, S, what, false);
                const bool differs = free_run.r.nsp != a.r.nsp || free_run.ng != a.ng ||
                                     (a.ng && memcmp(free_run.g, a.g, a.ng * sizeof *a.g)) ||
                                     (a.r.nsp && memcmp(free_run.r.sp, a.r.sp, a.r.nsp * sizeof *a.r.sp));
                changed += differs;
                changed_here += differs;
                release(&a.r); release(&b.r); release(&free_run.r); free(a.g); free(b.g); free(free_run.g);
            }
        }
        CHECK(changed_here > 0);                           /* each blob learns or adapts: stopping it shows */
        if (!changed_here) fprintf(stderr, "psim_stop changed nothing in %s\n", cases[c].name);
    }
    printf("psim_stop: %u of the stopped runs differ from the free run\n", changed);
}
#endif

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: test_psim_lib BLOB_DIR\n"); return 2; }
    const char *dir = argv[1];
    resets();
#if PS_EXP_VPROBE
    vprobe_volts();
#if PS_NET_PLASTIC
    wsnap_weights();
    range();
    wsnap_after_shrink();
#endif
#endif
#if PS_NET_PLASTIC
    stop_is_until(dir);
#endif
    static const struct { const char *name; uint32_t steps, flags; } cases[] = {
        { "notebook__book1__02-coincidence__coincidence", 600, 0 },
        { "notebook__book1__10-wta__wta", 600, 0 },
        { "notebook__book1__15-adaptive-threshold__alif", 700, 0 },
        { "tools__loader__examples__ei_balanced", 1500, 0 },
        { "tools__cartpole__cartpole_gauss", 3000, 0 },
        { "tools__cartpole__cartpole_signed", 3000, PSIM_CTRL_ENV },
    };
    for (size_t c = 0; c < sizeof cases / sizeof cases[0]; c++) {
        uint32_t nw = load(dir, cases[c].name);
        result_t whole = run(nw, cases[c].flags, cases[c].steps, cases[c].steps);
        result_t ones = run(nw, cases[c].flags, cases[c].steps, 1);
        result_t mixed = run(nw, cases[c].flags, cases[c].steps, 0);
        CHECK(whole.nsp > 0);
        same(&whole, &ones);
        same(&whole, &mixed);
        release(&whole); release(&ones); release(&mixed);
    }

    /* two simulations stepped in turn give what each gives alone */
    uint32_t nw = load(dir, "tools__loader__examples__ei_balanced");
    result_t alone = run(nw, 0, 800, 800);
    static uint32_t other[PS_EXP_MAX_WORDS];
    memcpy(other, blob, sizeof other);
    uint32_t nw2 = load(dir, "notebook__book1__10-wta__wta");
    psim_t *a = psim_create(other, nw, PSIM_REC_SPIKES | PSIM_REC_VOLTS, 0, 0);
    psim_t *b = psim_create(blob, nw2, PSIM_REC_SPIKES, 0, 0);
    CHECK(a && b);
    result_t ra; memset(&ra, 0, sizeof ra);
    for (unsigned k = 0; a && b && k < 80; k++) { psim_step(a, 10); psim_step(b, 13); collect(a, &ra); }
    if (a) { psim_finish(a); psim_stats(a, &ra.st); }
    same(&alone, &ra);
    release(&alone); release(&ra);
    psim_destroy(a); psim_destroy(b);

    /* an experiment's own memory, not the 4 x 220 KiB psim gives its nodes (PS_EXP_NEURON_BYTES), plus the per-population statistics */
    psim_stats_t st; psim_pop_stats_t ps;
    nw = load(dir, "notebook__book1__10-wta__wta");
    a = psim_create(blob, nw, 0, 0, 0);
    CHECK(a != 0);
    if (a) {
        CHECK_EQ(psim_step(a, 600), 600);
        CHECK_EQ(psim_drain_spikes(a, 0, 0), 0);         /* nothing kept unless asked for */
        psim_stats(a, &st);
        CHECK_EQ(st.steps, 600); CHECK(st.pops > 0); CHECK(st.spikes > 0);
        uint64_t sum = 0;
        for (uint32_t k = 0; k < st.pops; k++) { CHECK_EQ(psim_pop_stats(a, k, &ps), 0); sum += ps.spikes; }
        CHECK_EQ(sum, st.spikes);
        CHECK_EQ(psim_pop_stats(a, st.pops, &ps), -1);
        psim_destroy(a);
    }

    /* errors: a bad blob, and the controller's code already in use */
    psim_error_t err;
    blob[5] ^= 1u;
    CHECK(psim_create(blob, nw, 0, 0, &err) == 0);
    CHECK_EQ(err.status, PSIM_ERR_BLOB); CHECK(err.message[0] != 0);
    nw = load(dir, "notebook__book1__10-wta__wta");
    CHECK(psim_create(blob, nw, PSIM_CTRL_ENV, 100, &err) == 0);
    CHECK_EQ(err.status, PSIM_ERR_NO_ENV);
    nw = load(dir, "tools__cartpole__cartpole_gauss");
    a = psim_create(blob, nw, PSIM_CTRL_ENV, 100, &err);
    CHECK(a != 0);
    CHECK(psim_create(blob, nw, PSIM_CTRL_ENV, 100, &err) == 0);
    CHECK_EQ(err.status, PSIM_ERR_BUSY);
    psim_destroy(a);
    a = psim_create(blob, nw, PSIM_CTRL_ENV, 100, &err);  /* free again once the first is destroyed */
    CHECK(a != 0);
    psim_destroy(a);
    return CHECK_DONE();
}
