/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* ps_pop_step's four-at-a-time LIF step (lif.c, built here with SSE4.1) against the plain loop
 * (the same file once more, built with PS_LIF_SCALAR under other names): populations of every
 * size, ordinary and extreme parameters and inputs, refractory times, and after every step the
 * same voltages, refractory counters, cleared input row, spike count and spikes in the same order.
 * Half of the populations take resets (the rule itself is checked in test_lif.c, against the plain loop).
 * Built with -fwrapv: sums past 32 bits wrap in both. */
#include "check.h"
#include <stdlib.h>
#include <string.h>
#include "picospinn/lif.h"

/* the plain loop: lif.c again, under other names */
uint16_t ref_pop_slots_for(uint32_t max_delay);
bool ref_pop_init(ps_pop_t *pop, uint8_t id, uint16_t n, const ps_lif_params_t *p, uint16_t slots, void *mem, uint32_t bytes);
void ref_pop_clear(ps_pop_t *pop);
void ref_pop_set_model(ps_pop_t *pop, uint8_t model, const ps_q16_t params[PS_MODEL_PARAMS]);
void ref_pop_input(ps_pop_t *pop, uint32_t now, uint16_t neuron, ps_q16_t w, uint16_t delay);
unsigned ref_pop_step(ps_pop_t *pop, uint32_t t, ps_spike_fn emit, void *ctx);
#define PS_LIF_SCALAR
#define ps_pop_slots_for ref_pop_slots_for
#define ps_pop_init      ref_pop_init
#define ps_pop_clear     ref_pop_clear
#define ps_pop_set_model ref_pop_set_model
#define ps_pop_input     ref_pop_input
#define ps_pop_step      ref_pop_step
#include "../src/core/lif.c"
#undef ps_pop_slots_for
#undef ps_pop_init
#undef ps_pop_clear
#undef ps_pop_set_model
#undef ps_pop_input
#undef ps_pop_step

#define MAXN 300u
#define SLOTS 4u
static uint32_t MA[PS_POP_BYTES(MAXN, SLOTS) / 4u + 4u], MB[PS_POP_BYTES(MAXN, SLOTS) / 4u + 4u];
typedef struct { uint32_t n; uint32_t at[4 * MAXN]; } log_t;
static log_t LA, LB;
static void note(void *ctx, uint8_t pop, uint16_t neuron) {
    log_t *l = ctx;
    if (l->n < 4 * MAXN) l->at[l->n++] = (uint32_t)pop << 16 | neuron;
}

static ps_q16_t pick(int extreme) {
    const unsigned k = rnd() % (extreme ? 8u : 3u);
    switch (k) {
    case 0: return 0;
    case 1: return (ps_q16_t)(rnd() % 40000u);                     /* below a threshold of about 1.0 */
    case 2: return (ps_q16_t)(rnd() % 200000u) - 60000;
    case 3: return INT32_MAX;
    case 4: return INT32_MIN;
    case 5: return (ps_q16_t)rnd();
    case 6: return INT32_MAX - (ps_q16_t)(rnd() % 70000u);
    default: return INT32_MIN + (ps_q16_t)(rnd() % 70000u);
    }
}

int main(void) {
    unsigned total = 0, held = 0;
    for (unsigned round = 0; round < 400; round++) {
        const int extreme = round % 4 == 3;
        const uint16_t n = (uint16_t)(round < 80 ? round + 1u : 1u + rnd() % MAXN);
        ps_lif_params_t p = { .v_rest = extreme ? (ps_q16_t)rnd() : (ps_q16_t)(rnd() % 20000u) - 10000,
                              .v_reset = extreme ? (ps_q16_t)rnd() : (ps_q16_t)(rnd() % 20000u) - 10000,
                              .v_th = extreme ? (ps_q16_t)rnd() : PS_Q16(1.0) + (ps_q16_t)(rnd() % 1000u),
                              .decay = extreme ? (ps_q16_t)rnd() : (ps_q16_t)(rnd() % 65537u),
                              .refrac = (uint8_t)(round % 7 == 0 ? 255u : rnd() % 4u) };
        ps_pop_t a, b;
        const uint32_t bytes = PS_POP_BYTES(n, SLOTS);
        CHECK(ps_pop_init(&a, 3, n, &p, SLOTS, MA, bytes));
        CHECK(ref_pop_init(&b, 3, n, &p, SLOTS, MB, bytes));
        a.resets = b.resets = (round / 4u) % 2u == 1u;                /* (lif.h: takes resets, four rounds in eight: ordinary and extreme
                                                                       * inputs each run with and without) */
        for (uint32_t t = 0; t < 40; t++) {
            ps_q16_t *ra = &a.in[(t & (SLOTS - 1u)) * n], *rb = &b.in[(t & (SLOTS - 1u)) * n];
            for (unsigned i = 0; i < n; i++) ra[i] = rb[i] = pick(extreme);
            if (t == 7)                                               /* a voltage and a counter from nowhere */
                for (unsigned i = 0; i < n; i += 5) { a.v[i] = b.v[i] = pick(1); a.refr[i] = b.refr[i] = (uint8_t)rnd(); }
            LA.n = LB.n = 0;
            const unsigned sa = ps_pop_step(&a, t, round % 9 == 0 ? NULL : note, &LA);
            const unsigned sb = ref_pop_step(&b, t, round % 9 == 0 ? NULL : note, &LB);
            CHECK_EQ(sa, sb);
            CHECK_EQ(LA.n, LB.n);
            CHECK(memcmp(LA.at, LB.at, LA.n * sizeof LA.at[0]) == 0);
            CHECK(memcmp(MA, MB, bytes) == 0);                        /* every row, v, u and refr */
            CHECK_EQ(a.spikes, b.spikes);
            total += sb;
            for (unsigned i = 0; i < n; i++) held += b.refr[i] != 0;
        }
    }
    CHECK(total > 10000 && held > 10000);                             /* spikes and refractory neurons were in it */
#if defined(__SSE4_1__)
    printf("SSE4.1 step against the plain loop: %u spikes\n", total);
#else
    printf("no SSE4.1 here: the plain loop against itself (%u spikes)\n", total);
#endif
    return CHECK_DONE();
}
