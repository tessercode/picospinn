/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* 64 projections into one node (PS_NET_MAX_PROJ 64: a 64-bit candidate mask, ps_projmask_t). Built with
 * -DPS_NET_MAX_PROJ=64u, so that projections 32..63 take the mask's upper half.
 *
 * 1. The net (ps_net): 64 projections into one population, each from its own source node, each with its
 *    own weight and delay. Spikes from all 64 sources, step by step: the population's input at every step
 *    must be the sum of what 64 nets of one projection each give for the same spikes, so every projection
 *    delivers exactly its own spikes, no more and no fewer. For one-to-one, all-to-all and fixed-probability
 *    projections (fixed probability compiled into synapse lists, and hashed in a net never compiled: the
 *    uncompiled path, whose candidates are every projection), declared in order and shuffled, taken in spike
 *    by spike (ps_net_on_spike_sent) and in batches (ps_net_on_spikes), with ps_net_prefetch as psim calls it.
 * 2. psim (psim_lib, experiment.c): an experiment on a 9 x 8 torus whose node (0, 0) takes 64 projections,
 *    from 64 source nodes that each fire once, at their own step. Each projection makes the target fire one
 *    step later, so the target's spikes say which projections delivered. Loaded whole, in order and
 *    shuffled; and grown and shrunk while it runs: 32 projections, then all 64 (psim_extend), then some of
 *    them taken away (psim_shrink: psim's keep[] and experiment.c's index scale with PS_NET_MAX_PROJ). */
#include "check.h"
#include <stdlib.h>
#include <string.h>
#include "picospinn/experiment.h"
#include "picospinn/keys.h"
#include "picospinn/net.h"
#include "picospinn/psim.h"

#if PS_NET_MAX_PROJ < 64
#error "test_net_proj64: build with -DPS_NET_MAX_PROJ=64u"
#endif

#define NPROJ  64u
#define TGT_N  64u
#define SRC_N  48u
#define SLOTS  32u
#define STEPS  400u

/* ---- 1. the net ---- */

enum { KIND_ONE, KIND_ALL, KIND_PROB, KIND_MIXED };
static ps_net_t *NET;
static ps_pop_t POP;
static uint32_t *MEM;
static ps_net_scratch_t *SCR;

static ps_proj_t proj_of(unsigned j, int kind) {
    ps_proj_t pr = { .key = ps_mc_key((uint8_t)(1u + j % 8u), (uint8_t)(j / 8u), 0, 1, 0), .mask = PS_MC_POP_KEYMASK,
                     .target = 0, .delay = (uint16_t)(j % 5u), .src_n = SRC_N,
                     .weight = (ps_q16_t)(1000 + 37 * (int)j) };                     /* each its own weight */
    if (j % 3u == 1u) pr.weight = -pr.weight;
    int k = kind == KIND_MIXED ? (int)(j % 3u) : kind;
    if (k == KIND_ONE) pr.conn = PS_CONN_ONE_TO_ONE;
    else if (k == KIND_ALL) pr.conn = PS_CONN_ALL_TO_ALL;
    else {
        pr.conn = PS_CONN_FIXED_PROB;
        pr.seed = 0x5EED0000u + j * 2654435761u;
        pr.threshold = (uint32_t)(40u + j) << 24;                                   /* p 40/256 .. 103/256 */
        pr.span = (uint8_t)(j % 4u);
    }
    return pr;
}

/* a net with the projections `which` (in that order, n of them) */
static void build_net(const unsigned *which, unsigned n, int kind, bool compile) {
    const ps_lif_params_t p = { .v_rest = 0, .v_reset = 0, .v_th = PS_Q16(1.0), .decay = PS_Q16(0.9), .refrac = 1 };
    ps_net_init(NET, (ps_coord_t){ 0, 0 }, 0, 0);
    memset(MEM, 0, PS_POP_BYTES(TGT_N, SLOTS));
    CHECK(ps_pop_init(&POP, 1, TGT_N, &p, SLOTS, MEM, PS_POP_BYTES(TGT_N, SLOTS)));
    CHECK_EQ(ps_net_add_pop(NET, &POP), 0);
    for (unsigned i = 0; i < n; i++) {
        ps_proj_t pr = proj_of(which[i], kind);
        CHECK(ps_net_add_proj(NET, &pr));
    }
    CHECK_EQ(NET->nproj, n);
    if (compile) ps_net_compile(NET);
}

/* the spikes of step T: from each source, now and then, a few of its neurons; and a few from nowhere */
static uint32_t spikes_of(uint32_t T, uint32_t *keys) {
    uint32_t n = 0;
    for (unsigned j = 0; j < NPROJ; j++)
        if ((T * 7u + j * 3u) % 11u == 0u || (T + j) % 29u == 0u)
            for (unsigned i = 0; i < 1u + (T + j) % 4u; i++)
                keys[n++] = ps_mc_key((uint8_t)(1u + j % 8u), (uint8_t)(j / 8u), 0, 1, (uint16_t)((T * 13u + j * 5u + i * 17u) % SRC_N));
    if (T % 5u == 0u) keys[n++] = ps_mc_key(9, 9, 0, 1, 3);                            /* no projection's */
    return n;
}

/* run the spikes through the net; rows[T * TGT_N + i] += its input at step T. how: 0 one by one, 1 in batches */
static void run(int64_t *rows, int how) {
    static uint32_t keys[NPROJ * 4u + 4u];
    for (uint32_t T = 1; T <= STEPS; T++) {
        uint32_t n = spikes_of(T, keys);
        if (how == 0) {
            for (uint32_t s = 0; s < n; s++) {
                ps_net_prefetch(NET, keys[s], 0);
                ps_net_prefetch(NET, keys[s], 1);
                ps_net_on_spike_sent(NET, keys[s], T - 1u, T);
            }
        } else {
            ps_net_on_spikes(NET, keys, n, T - 1u, T, SCR);
        }
        ps_q16_t *r = ps_pop_row(&POP, T);
        for (unsigned i = 0; i < TGT_N; i++) rows[(size_t)T * TGT_N + i] += r[i];
        memset(r, 0, TGT_N * sizeof *r);
        ps_net_step(NET, T);
    }
}

static void net_tests(void) {
    NET = calloc(1, sizeof *NET);
    SCR = calloc(1, sizeof *SCR);
    MEM = malloc(PS_POP_BYTES(TGT_N, SLOTS));
    const size_t nrow = (size_t)(STEPS + 1u) * TGT_N;
    int64_t *want = calloc(nrow, sizeof *want), *got = calloc(nrow, sizeof *got);
    CHECK(NET && SCR && MEM && want && got);
    unsigned order[NPROJ], shuffled[NPROJ];
    for (unsigned j = 0; j < NPROJ; j++) order[j] = shuffled[j] = j;
    for (unsigned j = NPROJ - 1u; j > 0; j--) { unsigned k = rnd() % (j + 1u), t = shuffled[j]; shuffled[j] = shuffled[k]; shuffled[k] = t; }

    for (int kind = KIND_ONE; kind <= KIND_MIXED; kind++) {
        /* what each projection alone gives: a net of that one projection, compiled */
        memset(want, 0, nrow * sizeof *want);
        int64_t per[NPROJ] = { 0 };
        for (unsigned j = 0; j < NPROJ; j++) {
            build_net(&j, 1, kind, true);
            run(want, 0);
            per[j] = (int64_t)NET->spikes_in - (int64_t)NET->spikes_unmatched;     /* the spikes from source j */
        }
        for (unsigned j = 0; j < NPROJ; j++) CHECK(per[j] > 0);                     /* every projection is reached */
        /* 64 at once: in order and shuffled; compiled (one by one and in batches) and not compiled */
        for (int shuf = 0; shuf < 2; shuf++)
            for (int way = 0; way < 3; way++) {
                const bool compile = way != 2;
                build_net(shuf ? shuffled : order, NPROJ, kind, compile);
                if (compile) {                                                        /* projections 32..63 in the index */
                    ps_projmask_t all = NET->wild;
                    for (unsigned b = 0; b < PS_NET_BUCKETS; b++) all |= NET->bucket[b];
                    CHECK(all == ~(ps_projmask_t)0);
                    CHECK((all >> 32) == 0xFFFFFFFFu);
                }
                if (way == 1) CHECK(NET->batchable);
                memset(got, 0, nrow * sizeof *got);
                run(got, way == 1 ? 1 : 0);
                bool same = memcmp(got, want, nrow * sizeof *got) == 0;
                if (!same) {
                    for (size_t i = 0; i < nrow; i++)
                        if (got[i] != want[i]) {
                            fprintf(stderr, "kind %d shuffled %d way %d: step %zu neuron %zu: %lld, want %lld\n", kind, shuf, way,
                                    i / TGT_N, i % TGT_N, (long long)got[i], (long long)want[i]);
                            break;
                        }
                }
                CHECK(same);
                int64_t sum = 0;
                for (unsigned j = 0; j < NPROJ; j++) sum += per[j];
                CHECK_EQ(NET->spikes_in - NET->spikes_unmatched, sum);                   /* each spike matched, once */
                CHECK_EQ(NET->spikes_unmatched, STEPS / 5u);                           /* only those from nowhere not */
            }
    }
    free(want); free(got); free(MEM); free(SCR); free(NET);
}

/* ---- 2. psim ---- */

#define W 9
#define H 8
#define FIRE(j) (20u + 3u * (j))          /* source j's pulse */
static const ps_lif_params_t LIF = { 0, 0, PS_Q16(1.0), PS_Q16(0.5), 1 };

static ps_coord_t src_at(unsigned j) { return (ps_coord_t){ (uint8_t)(1u + j % 8u), (uint8_t)(j / 8u) }; }

/* the experiment: every source node and its pulse; projections `which` (n of them, in that order) into (0, 0),
 * each all-to-all (weight 2: the target fires) or, with prob, fixed probability 255/256 (some target fires) */
static uint32_t write(uint32_t *buf, const unsigned *which, unsigned n, bool prob) {
    ps_exp_writer_t wr;
    ps_exp_begin(&wr, buf, PS_EXP_MAX_WORDS, 64, (ps_dims_t){ W, H });
    ps_exp_pop(&wr, (ps_coord_t){ 0, 0 }, 1, 8, &LIF);
    for (unsigned j = 0; j < NPROJ; j++) ps_exp_pop(&wr, src_at(j), 1, 4, &LIF);
    for (unsigned i = 0; i < n; i++) {
        unsigned j = which[i];
        if (prob) ps_exp_proj_prob(&wr, src_at(j), 1, (ps_coord_t){ 0, 0 }, 1, 255, PS_Q16(2.0), 0, 0);
        else ps_exp_proj(&wr, src_at(j), 1, (ps_coord_t){ 0, 0 }, 1, PS_CONN_ALL_TO_ALL, PS_Q16(2.0), 0);
    }
    for (unsigned j = 0; j < NPROJ; j++) ps_exp_stim(&wr, src_at(j), 1, FIRE(j), 0, PS_Q16(2.0));
    uint32_t nw = ps_exp_end(&wr);
    CHECK(nw > 0);
    return nw;
}

/* the steps at which (0, 0) fired, and how many of its neurons; and each source's step */
typedef struct { uint8_t count[512]; uint32_t src[NPROJ]; unsigned nsrc_seen; } seen_t;

static void drain(psim_t *s, seen_t *sn) {
    static psim_spike_t tmp[4096];
    size_t k;
    while ((k = psim_drain_spikes(s, tmp, 4096)) > 0)
        for (size_t i = 0; i < k; i++) {
            const psim_spike_t *p = &tmp[i];
            if (p->x == 0 && p->y == 0) { if (p->step < 512) sn->count[p->step]++; }
            else {
                unsigned j = (unsigned)(p->y * 8u + (p->x - 1u));
                if (j < NPROJ && !sn->src[j]) { sn->src[j] = p->step; sn->nsrc_seen++; }
            }
        }
}

/* the target fired at s + 1 for exactly the sources `on` (all 8 neurons, or with prob at least one), and never else */
static void expect(const seen_t *sn, const bool *on, bool prob, const char *what) {
    CHECK_EQ(sn->nsrc_seen, NPROJ);
    if (sn->nsrc_seen != NPROJ) return;     /* (a source that never fired has no step to want the target at) */
    unsigned bad = 0;
    bool want[512] = { false };
    for (unsigned j = 0; j < NPROJ; j++) if (on[j]) want[sn->src[j] + 1u] = true;
    for (unsigned t = 0; t < 512; t++) {
        bool ok = want[t] ? (prob ? sn->count[t] > 0 : sn->count[t] == 8) : sn->count[t] == 0;
        if (!ok && bad++ < 3) fprintf(stderr, "%s: step %u: (0,0) fired %u, want %s\n", what, t, sn->count[t], want[t] ? "it" : "none");
    }
    CHECK_EQ(bad, 0);
}

static void psim_tests(void) {
    static uint32_t a[PS_EXP_MAX_WORDS], b[PS_EXP_MAX_WORDS], c[PS_EXP_MAX_WORDS];
    unsigned order[NPROJ], shuffled[NPROJ], kept[NPROJ];
    bool on[NPROJ];
    for (unsigned j = 0; j < NPROJ; j++) order[j] = shuffled[j] = j;
    for (unsigned j = NPROJ - 1u; j > 0; j--) { unsigned k = rnd() % (j + 1u), t = shuffled[j]; shuffled[j] = shuffled[k]; shuffled[k] = t; }
    psim_error_t err;
    /* whole: all-to-all in order and shuffled, fixed probability in order and shuffled (the same synapses) */
    seen_t prob_runs[2];
    memset(prob_runs, 0, sizeof prob_runs);      /* (compared below even if a create failed) */
    for (int prob = 0; prob < 2; prob++)
        for (int shuf = 0; shuf < 2; shuf++) {
            uint32_t na = write(a, shuf ? shuffled : order, NPROJ, prob);
            psim_t *s = psim_create(a, na, PSIM_REC_SPIKES, 0, &err);
            CHECK(s != NULL);
            if (!s) { fprintf(stderr, "psim_create: %s\n", err.message); continue; }
            seen_t sn;
            memset(&sn, 0, sizeof sn);
            psim_step(s, 300);
            drain(s, &sn);
            for (unsigned j = 0; j < NPROJ; j++) on[j] = true;
            expect(&sn, on, prob, prob ? "fixed probability" : "all-to-all");
            if (prob) prob_runs[shuf] = sn;
            psim_destroy(s);
        }
    CHECK(memcmp(prob_runs[0].count, prob_runs[1].count, sizeof prob_runs[0].count) == 0);   /* order changes nothing */

    /* grown and shrunk: 32 projections (the even sources and those below 16, in a shuffled order), all 64 from
     * step 60 (the rest appended), then from step 140 only those not in the dropped set */
    unsigned first[NPROJ], nfirst = 0, rest[NPROJ], nrest = 0;
    for (unsigned i = 0; i < NPROJ; i++) {
        unsigned j = shuffled[i];
        if ((j % 2u == 0u || j < 16u) && nfirst < 32u) first[nfirst++] = j; else rest[nrest++] = j;
    }
    CHECK_EQ(nfirst, 32);
    unsigned grown[NPROJ];
    memcpy(grown, first, nfirst * sizeof *first);
    memcpy(grown + nfirst, rest, nrest * sizeof *rest);
    bool drop[NPROJ] = { false };
    unsigned nkept = 0;
    for (unsigned j = 0; j < NPROJ; j++) drop[j] = j == 33u || j == 63u || (j >= 40u && j < 48u) || j == 5u;
    for (unsigned i = 0; i < NPROJ; i++) if (!drop[grown[i]]) kept[nkept++] = grown[i];
    uint32_t na = write(a, first, nfirst, false), nb = write(b, grown, NPROJ, false), nc = write(c, kept, nkept, false);
    psim_t *s = psim_create(a, na, PSIM_REC_SPIKES, 0, &err);
    CHECK(s != NULL);
    if (!s) { fprintf(stderr, "psim_create: %s\n", err.message); return; }
    seen_t sn;
    memset(&sn, 0, sizeof sn);
    psim_step(s, 60);
    if (psim_extend(s, b, nb, &err) != 0) { CHECK(0); fprintf(stderr, "psim_extend: %s\n", err.message); }
    psim_step(s, 80);
    if (psim_shrink(s, c, nc, &err) != 0) { CHECK(0); fprintf(stderr, "psim_shrink: %s\n", err.message); }
    psim_step(s, 160);
    drain(s, &sn);
    /* who is heard: before 60 only the first 32; 60..139 all; from 140 those kept */
    bool in_first[NPROJ] = { false };
    for (unsigned i = 0; i < nfirst; i++) in_first[first[i]] = true;
    for (unsigned j = 0; j < NPROJ; j++) {
        uint32_t t = sn.src[j] + 1u;
        on[j] = t < 60u ? in_first[j] : t < 140u ? true : !drop[j];
    }
    unsigned high_after = 0;
    for (unsigned j = 0; j < NPROJ; j++) high_after += sn.src[j] + 1u >= 140u && on[j];
    CHECK(high_after > 10);
    expect(&sn, on, false, "grown and shrunk");
    psim_destroy(s);
}

int main(void) {
    net_tests();
    psim_tests();
    return CHECK_DONE();
}
