/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "check.h"
#include <math.h>
#include <string.h>
#include <pthread.h>
#include "picospinn/lif.h"
#include "picospinn/net.h"
#include "picospinn/keys.h"
#include "picospinn/spsc.h"

static ps_pop_t P;
static uint32_t MP[PS_POP_BYTES(8, PS_DELAY_SLOTS) / 4], MA[PS_POP_BYTES(8, PS_DELAY_SLOTS) / 4], MB[PS_POP_BYTES(8, PS_DELAY_SLOTS) / 4];
#define POP_INIT(P, id, n, p, mem) CHECK(ps_pop_init(&(P), id, n, p, PS_DELAY_SLOTS, mem, sizeof mem))
static uint32_t fired[2000]; static unsigned nfired;
static void rec(void *ctx, uint8_t id, uint16_t n) { (void)ctx; (void)id; if (n == 0 && nfired < 2000) fired[nfired++] = 0; }

/* SPSC across two real threads: every value arrives once, in order. */
static ps_spsc_t Q;
static void *producer(void *a) { (void)a; for (uint32_t i = 1; i <= 2000000; i++) while (!ps_spsc_push(&Q, i)) {} return 0; }

/* PS_MODEL_HOMEO: the threshold moves until the neuron fires at drift / up spikes a step. */
static void test_homeostasis(void) {
    static ps_pop_t H; static uint32_t MH[PS_POP_BYTES(2, 4) / 4];
    const ps_lif_params_t p = { .v_rest = 0, .v_reset = 0, .v_th = PS_Q16(1.0), .decay = PS_Q16(0.95), .refrac = 2 };
    CHECK(ps_pop_init(&H, 1, 2, &p, 4, MH, sizeof MH));
    /* up 0.05, target 20 Hz: drift = 0.05 * 20 / 1000 = 0.001 a step; threshold offset within [-0.5, 8] */
    const ps_q16_t prm[PS_MODEL_PARAMS] = { 16777, 838861, -8388608, 134217728, 0, 0 };
    ps_pop_set_model(&H, PS_MODEL_HOMEO, prm);
    CHECK_EQ(H.model, PS_MODEL_HOMEO);
    /* neuron 0: a weak current, then a strong one, then weak again; neuron 1: nothing at all */
    unsigned count[6] = { 0 };
    for (uint32_t t = 0; t < 60000; t++) {
        ps_pop_input(&H, t, 0, t >= 20000 && t < 40000 ? PS_Q16(0.3) : PS_Q16(0.08), 0);
        unsigned before = H.spikes;
        ps_pop_step(&H, t, 0, 0);
        count[t / 10000] += H.spikes - before;
    }
    /* by the second half of each stretch it fires 20 times a second, whatever the current */
    CHECK(count[1] >= 190 && count[1] <= 210);
    CHECK(count[3] >= 190 && count[3] <= 210);
    CHECK(count[5] >= 190 && count[5] <= 210);
    CHECK(count[2] > count[1]);                           /* the strong current: at first it fires much more */
    CHECK(count[4] < count[5]);                           /* back to the weak one: at first much less */
    /* the neuron left alone: its threshold sinks to the floor and stays there, and it never fires */
    CHECK_EQ(H.u[1], -8388608);
    /* without the model it would simply follow the current */
    static ps_pop_t L; static uint32_t ML[PS_POP_BYTES(1, 4) / 4];
    CHECK(ps_pop_init(&L, 1, 1, &p, 4, ML, sizeof ML));
    unsigned weak = 0, strong = 0;
    for (uint32_t t = 0; t < 10000; t++) { ps_pop_input(&L, t, 0, PS_Q16(0.08), 0); weak += ps_pop_step(&L, t, 0, 0); }
    for (uint32_t t = 10000; t < 20000; t++) { ps_pop_input(&L, t, 0, PS_Q16(0.3), 0); strong += ps_pop_step(&L, t, 0, 0); }
    CHECK(strong > 3 * weak && weak > 300);
    /* the ceiling: a current no threshold within [min, max] can hold back */
    const ps_q16_t tight[PS_MODEL_PARAMS] = { 16777, 838861, -8388608, 1677722, 0, 0 };     /* max 0.1 */
    ps_pop_set_model(&H, PS_MODEL_HOMEO, tight);
    for (uint32_t t = 0; t < 20000; t++) { ps_pop_input(&H, t, 0, PS_Q16(0.3), 0); ps_pop_step(&H, t, 0, 0); }
    CHECK(H.u[0] <= 1677722 && H.u[0] > 1677722 - 838861);
    CHECK(H.spikes > 2 * 400);
}

/* A population that takes resets (lif.h): against the rule written out here, neuron by neuron, for the plain LIF
 * (11 neurons: the four-at-a-time step and its tail), ALIF and the homeostatic model, with and without a
 * refractory time. A reset empties a neuron wherever it was and no spike comes of it; a population that does not
 * take resets treats the same input as the large negative sum it is. */
static unsigned reset_fired[64], reset_nfired;
static int32_t reset_sat(int32_t a, int32_t b) { int32_t r; return __builtin_add_overflow(a, b, &r) ? (b > 0 ? INT32_MAX : INT32_MIN) : r; }
static void reset_rec(void *ctx, uint8_t id, uint16_t n) { (void)ctx; (void)id; if (reset_nfired < 64) reset_fired[reset_nfired++] = n; }
static void test_resets(void) {
    enum { N = 11, STEPS = 4000 };
    static ps_pop_t R; static uint32_t MR[PS_POP_BYTES(N, 4) / 4];
    for (unsigned variant = 0; variant < 12; variant++) {
        const uint8_t model = variant % 3 == 0 ? PS_MODEL_LIF : variant % 3 == 1 ? PS_MODEL_ALIF : PS_MODEL_HOMEO;
        const bool takes = variant < 6 || variant >= 9;            /* (6..8: the same input, no resets taken) */
        const ps_lif_params_t p = { .v_rest = PS_Q16(0.1), .v_reset = PS_Q16(-0.2), .v_th = PS_Q16(1.0), .decay = PS_Q16(0.93),
                                    .refrac = (uint8_t)(variant >= 3 && variant < 6 ? 3 : 0) };
        CHECK(ps_pop_init(&R, 1, N, &p, 4, MR, sizeof MR));
        const ps_q16_t alif[PS_MODEL_PARAMS] = { PS_Q16(0.98), PS_Q16(0.3), 0, 0, 0, 0 };
        const ps_q16_t homeo[PS_MODEL_PARAMS] = { 16777, 838861, -8388608, 134217728, 0, 0 };
        if (model != PS_MODEL_LIF) ps_pop_set_model(&R, model, model == PS_MODEL_ALIF ? alif : homeo);
        R.resets = takes;
        int32_t v[N], refr[N]; int64_t u[N];
        for (unsigned i = 0; i < N; i++) { v[i] = p.v_rest; refr[i] = 0; u[i] = 0; }
        uint32_t x = 12345u + variant;
        unsigned resets = 0, emptied_high = 0, spikes = 0, with_other = 0;
        for (uint32_t t = 0; t < STEPS; t++) {
            int32_t in[N];
            for (unsigned i = 0; i < N; i++) {
                x = x * 1664525u + 1013904223u;
                in[i] = (int32_t)((x >> 8) % 20000u) - 2000;        /* -0.03 .. 0.27 */
                ps_pop_input(&R, t, (uint16_t)i, in[i], 0);
                x = x * 1664525u + 1013904223u;
                unsigned what = (x >> 10) % 40u;
                if (variant >= 9) what = what < 2 ? 3 : 9;           /* (9..11: a held-down neuron, see below) */
                if (what == 0) { ps_pop_input(&R, t, (uint16_t)i, PS_RESET_WEIGHT, 0); in[i] += PS_RESET_WEIGHT; }
                if (what == 1) {                                     /* two on one step, and a strong push with them */
                    ps_pop_input(&R, t, (uint16_t)i, PS_RESET_WEIGHT, 0); ps_pop_input(&R, t, (uint16_t)i, PS_RESET_WEIGHT, 0);
                    ps_pop_input(&R, t, (uint16_t)i, PS_Q16(8000.0), 0);
                    in[i] = reset_sat(reset_sat(reset_sat(in[i], PS_RESET_WEIGHT), PS_RESET_WEIGHT), PS_Q16(8000.0));   /* (sums saturate) */
                    with_other++;
                }
                if (what == 2) { ps_pop_input(&R, t, (uint16_t)i, PS_Q16(-8191.0), 0); in[i] += PS_Q16(-8191.0); }   /* not a reset: above the bound */
                if (what == 3) { ps_pop_input(&R, t, (uint16_t)i, PS_RESET_WEIGHT, 0); in[i] += PS_RESET_WEIGHT; }
            }
            /* the rule */
            unsigned want[N], nwant = 0;
            for (unsigned i = 0; i < N; i++) {
                int64_t ui = u[i];
                if (model == PS_MODEL_ALIF) ui = ((int64_t)(int32_t)ui * alif[0]) >> 16;
                if (model == PS_MODEL_HOMEO) ui -= homeo[0];
                if (refr[i]) { refr[i]--; v[i] = p.v_reset; }
                else if (takes && in[i] <= PS_RESET_AT) { resets++; emptied_high += v[i] > PS_Q16(0.5) || v[i] < PS_Q16(-100.0); v[i] = p.v_reset; }
                else {
                    int32_t nv = (int32_t)((uint32_t)p.v_rest + (uint32_t)(int32_t)(((int64_t)(int32_t)((uint32_t)v[i] - (uint32_t)p.v_rest) * p.decay) >> 16) + (uint32_t)in[i]);
                    if (model == PS_MODEL_HOMEO && ui < homeo[2]) ui = homeo[2];
                    const int32_t th = p.v_th + (model == PS_MODEL_ALIF ? (int32_t)ui : model == PS_MODEL_HOMEO ? (int32_t)(ui >> 8) : 0);
                    if (nv >= th) {
                        nv = p.v_reset; refr[i] = p.refrac; want[nwant++] = i;
                        ui += model == PS_MODEL_ALIF ? alif[1] : model == PS_MODEL_HOMEO ? homeo[1] : 0;
                    }
                    v[i] = nv;
                }
                if (model == PS_MODEL_HOMEO) ui = ui < homeo[2] ? homeo[2] : ui > homeo[3] ? homeo[3] : ui;
                u[i] = (int32_t)ui;
            }
            reset_nfired = 0;
            const unsigned got = ps_pop_step(&R, t, reset_rec, 0);
            spikes += got;
            CHECK_EQ(got, nwant);
            bool same = got == nwant && reset_nfired == nwant;
            for (unsigned k = 0; same && k < nwant; k++) same = reset_fired[k] == want[k];
            for (unsigned i = 0; same && i < N; i++) same = R.v[i] == v[i] && R.refr[i] == refr[i] && (model == PS_MODEL_LIF || R.u[i] == (int32_t)u[i]);
            if (!same) { CHECK(same); printf("  resets: variant %u differs at step %u\n", variant, (unsigned)t); break; }
        }
        CHECK(spikes > 200u);
        if (takes) { CHECK(resets > 500u); CHECK(emptied_high > 20u); }
        if (variant < 9) CHECK(with_other > 300u);
    }
    /* a neuron far below its threshold comes back to v_reset at once; without the reset it would take long */
    const ps_lif_params_t p = { .v_rest = 0, .v_reset = 0, .v_th = PS_Q16(1.0), .decay = PS_Q16(1.0), .refrac = 0 };
    CHECK(ps_pop_init(&R, 1, 4, &p, 4, MR, sizeof MR));
    R.resets = true;
    ps_pop_input(&R, 0, 0, PS_Q16(-8000.0), 0); ps_pop_input(&R, 0, 1, PS_Q16(-8000.0), 0);
    ps_pop_step(&R, 0, 0, 0);
    CHECK_EQ(R.v[0], PS_Q16(-8000.0));
    ps_pop_input(&R, 1, 0, PS_RESET_WEIGHT, 0);
    CHECK_EQ(ps_pop_step(&R, 1, 0, 0), 0u);
    CHECK_EQ(R.v[0], 0); CHECK_EQ(R.v[1], PS_Q16(-8000.0)); CHECK_EQ(R.refr[0], 0);
    ps_pop_input(&R, 2, 0, PS_Q16(1.0), 0);                     /* and it is not refractory after: it fires on the next step */
    CHECK_EQ(ps_pop_step(&R, 2, 0, 0), 1u);
    /* exactly at the bound, and one above */
    ps_pop_input(&R, 3, 2, PS_RESET_AT, 0); ps_pop_input(&R, 3, 3, PS_RESET_AT + 1, 0);
    R.v[2] = PS_Q16(0.5);
    ps_pop_step(&R, 3, 0, 0);
    CHECK_EQ(R.v[2], 0); CHECK_EQ(R.v[3], PS_RESET_AT + 1);
}

int main(void) {
    test_homeostasis();
    test_resets();
    ps_lif_params_t p = { .v_rest = 0, .v_reset = 0, .v_th = PS_Q16(1.0), .decay = PS_Q16(0.9), .refrac = 0 };
    POP_INIT(P, 3, 4, &p, MP);

    /* Constant input I per step: v converges to I / (1 - decay); with decay 0.9 and
     * I = 0.2 the fixed point is 2.0 > threshold. Analytic first crossing: v_k = 2(1 - 0.9^k)
     * >= 1 first at k = 7 (0.9^7 = 0.478). After reset the same again: period 7. */
    unsigned first = 0, second = 0;
    for (uint32_t t = 0; t < 30; t++) {
        ps_pop_input(&P, t, 0, PS_Q16(0.2), 0);
        unsigned s = ps_pop_step(&P, t, 0, 0);
        if (s) { if (!first) first = t + 1; else if (!second) second = t + 1; }
    }
    CHECK_EQ(first, 7); CHECK_EQ(second, 14);

    /* Sub-threshold input never fires: I = 0.05 -> fixed point 0.5. */
    POP_INIT(P, 3, 4, &p, MP);
    unsigned total = 0;
    for (uint32_t t = 0; t < 500; t++) { ps_pop_input(&P, t, 1, PS_Q16(0.05), 0); total += ps_pop_step(&P, t, 0, 0); }
    CHECK_EQ(total, 0);
    CHECK(P.v[1] > PS_Q16(0.49) && P.v[1] <= PS_Q16(0.5));

    /* Leak: with no input v decays geometrically, matching the float reference. */
    POP_INIT(P, 3, 4, &p, MP);
    P.v[2] = PS_Q16(0.8);
    double ref = 0.8;
    for (uint32_t t = 0; t < 40; t++) { ps_pop_step(&P, t, 0, 0); ref *= 0.9; }
    CHECK(fabs(P.v[2] / 65536.0 - ref) < 1e-3);

    /* Delays: input scheduled with delay d takes effect exactly at step now + d. */
    for (uint16_t d = 0; d < 255; d += 17) {
        POP_INIT(P, 3, 4, &p, MP);
        ps_pop_input(&P, 1000, 3, PS_Q16(1.5), d);
        uint32_t at = 0;
        for (uint32_t t = 1000; t < 1300; t++) if (ps_pop_step(&P, t, 0, 0)) { at = t; break; }
        CHECK_EQ(at, 1000u + d);
    }
    /* A slot is cleared when consumed: nothing fires again a ring-length later. */
    POP_INIT(P, 3, 4, &p, MP);
    ps_pop_input(&P, 0, 0, PS_Q16(2.0), 5);
    total = 0;
    for (uint32_t t = 0; t < 3 * PS_DELAY_SLOTS; t++) total += ps_pop_step(&P, t, 0, 0);
    CHECK_EQ(total, 1);

    /* Refractory period: strong constant drive fires every refrac + 1 steps. */
    p.refrac = 3;
    POP_INIT(P, 3, 4, &p, MP);
    nfired = 0; unsigned spikes = 0;
    for (uint32_t t = 0; t < 40; t++) { ps_pop_input(&P, t, 0, PS_Q16(5.0), 0); spikes += ps_pop_step(&P, t, rec, 0); }
    CHECK_EQ(spikes, 10);                     /* 40 steps / (3 + 1) */

    /* Net: projections by key, one-to-one and all-to-all, emitted keys */
    ps_net_t net; static ps_pop_t A, B;
    p.refrac = 0;
    ps_net_init(&net, (ps_coord_t){1, 0}, 0, 0);
    POP_INIT(A, 1, 8, &p, MA); POP_INIT(B, 2, 8, &p, MB);
    CHECK_EQ(ps_net_add_pop(&net, &A), 0); CHECK_EQ(ps_net_add_pop(&net, &B), 1);
    ps_proj_t o2o = { .key = ps_mc_key(0, 0, 0, 5, 0), .mask = PS_MC_POP_KEYMASK, .target = 0, .conn = PS_CONN_ONE_TO_ONE, .weight = PS_Q16(1.5), .delay = 2 };
    ps_proj_t a2a = { .key = ps_mc_key(0, 0, 0, 6, 0), .mask = PS_MC_POP_KEYMASK, .target = 1, .conn = PS_CONN_ALL_TO_ALL, .weight = PS_Q16(0.3), .delay = 0 };
    CHECK(ps_net_add_proj(&net, &o2o)); CHECK(ps_net_add_proj(&net, &a2a));
    ps_net_on_spike(&net, ps_mc_key(0, 0, 0, 5, 3), 10);           /* -> A[3] at step 12 */
    for (int k = 0; k < 4; k++) ps_net_on_spike(&net, ps_mc_key(0, 0, 0, 6, (uint16_t)k), 10);  /* 4 x 0.3 -> every B at step 10 */
    ps_net_on_spike(&net, ps_mc_key(3, 3, 0, 5, 0), 10);           /* no projection */
    CHECK_EQ(net.spikes_unmatched, 1);
    CHECK_EQ(ps_net_step(&net, 10), 8);                             /* all of B */
    CHECK_EQ(ps_net_step(&net, 11), 0);
    CHECK_EQ(ps_net_step(&net, 12), 1);                             /* A[3] */
    net.silenced = true;
    ps_net_on_spike(&net, ps_mc_key(0, 0, 0, 5, 1), 20);
    CHECK_EQ(ps_net_step(&net, 22), 0);

    /* SPSC between two threads */
    pthread_t th; pthread_create(&th, 0, producer, 0);
    uint32_t expect = 1, v;
    while (expect <= 2000000) if (ps_spsc_pop(&Q, &v)) { if (v != expect) { CHECK_EQ(v, expect); break; } expect++; }
    pthread_join(th, 0);
    CHECK_EQ(expect, 2000001u);
    CHECK_EQ(ps_spsc_len(&Q), 0);
    return CHECK_DONE();
}
