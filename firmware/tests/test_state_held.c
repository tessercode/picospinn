/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* A held net (ps_net_hold: the large profile's synapses of later steps waiting, sorted, until their step) saved
 * while synapses wait and restored into a fresh net that holds again (picospinn/state.h): from the step it was
 * saved at on, every row it is given, every voltage and every counter is the uninterrupted net's. As the large host
 * runs a node (its held mode). Two ways: batches that add to few cells of a row (their synapses wait), and
 * weights near the cells' limit (additions saturate, and the order of additions shows). */
#include "check.h"
#include <stdlib.h>
#include <string.h>
#include "picospinn/net.h"
#include "picospinn/keys.h"
#include "picospinn/state.h"

#define NPOP 3
static const uint16_t POPN[NPOP] = { 300, 120, 40 };
#define SLOTS 32u
#define STEPS 300u
#define SAVE_AT 151u                 /* the next step to run when it is saved */
#define HELD_WORDS (SLOTS * 40000u)
#define MAXN 400u

typedef struct { ps_net_t net; ps_pop_t pop[NPOP]; uint32_t *mem[NPOP]; uint16_t *held; ps_net_scratch_t *sc; } node_t;

static ps_proj_t PR[14]; static unsigned NPR;
static uint32_t KEYS[STEPS + 1][MAXN], NK[STEPS + 1], SENT[STEPS + 1];

static void plan(int big) {
    NPR = 0;
    for (unsigned j = 0; j < 14; j++) {
        ps_proj_t pr = { .key = ps_mc_key(1, 0, 0, (uint8_t)(1 + j % 4), 0), .mask = PS_MC_POP_KEYMASK,
                         .target = (uint8_t)(rnd() % NPOP), .conn = PS_CONN_FIXED_PROB,
                         .delay = (uint16_t)(rnd() % 6), .seed = rnd(), .threshold = (rnd() % 3 ? 0x30000000u : 0x06000000u),
                         .span = (uint8_t)(j % 3 == 0 ? 0 : rnd() % 14), .src_n = 200 };
        pr.weight = (ps_q16_t)(big ? 300000000 + (int)(rnd() % 500000000) : 1000 + (int)(rnd() % 9000));
        if (rnd() & 1) pr.weight = -pr.weight;
        if (j == 12) { pr.conn = PS_CONN_ONE_TO_ONE; pr.span = 0; }
        PR[NPR++] = pr;
    }
    for (uint32_t T = 1; T <= STEPS; T++) {
        NK[T] = big ? rnd() % MAXN : rnd() % 12;              /* few spikes a step: their synapses wait */
        SENT[T] = T == 150 ? T - 3u : T % 43 == 0 ? T + 2u : T - 1u;
        for (uint32_t i = 0; i < NK[T]; i++)
            KEYS[T][i] = ps_mc_key(1, 0, 0, (uint8_t)(1 + rnd() % 5), (uint16_t)(rnd() % 210));
    }
}

static void build(node_t *n) {
    const ps_lif_params_t p = { .v_rest = 0, .v_reset = 0, .v_th = PS_Q16(1.0), .decay = PS_Q16(0.9), .refrac = 1 };
    ps_net_init(&n->net, (ps_coord_t){ 0, 0 }, 0, 0);
    for (unsigned k = 0; k < NPOP; k++) {
        const uint32_t bytes = PS_POP_BYTES(POPN[k], SLOTS);
        if (!n->mem[k]) n->mem[k] = malloc(bytes);
        memset(n->mem[k], 0, bytes);
        CHECK(ps_pop_init(&n->pop[k], (uint8_t)(k + 1), POPN[k], &p, SLOTS, n->mem[k], bytes));
        CHECK(ps_net_add_pop(&n->net, &n->pop[k]) == (int)k);
    }
    for (unsigned j = 0; j < NPR; j++) CHECK(ps_net_add_proj(&n->net, &PR[j]));
    ps_net_compile(&n->net);
    if (!n->held) n->held = malloc(HELD_WORDS * sizeof *n->held);
    if (!n->sc) n->sc = calloc(1, sizeof *n->sc);
    CHECK(ps_net_hold(&n->net, n->held, HELD_WORDS));
}

/* Step T as a node does: spikes in (batched), the step released, then stepped. */
static void step(node_t *n, uint32_t T) {
    ps_net_on_spikes(&n->net, KEYS[T], NK[T], SENT[T], T, n->sc);
    ps_net_release(&n->net, T);
    ps_net_step(&n->net, T);
}

static int same(node_t *a, node_t *b, uint32_t T) {
    int ok = a->net.spikes_in == b->net.spikes_in && a->net.spikes_late == b->net.spikes_late
          && a->net.spikes_early == b->net.spikes_early && a->net.spikes_out == b->net.spikes_out;
    (void)T;
    for (unsigned k = 0; k < NPOP; k++) {                   /* (a step's voltages are what its rows held: held synapses
                                                              * show there once their step is released) */
        ok &= !memcmp(a->pop[k].v, b->pop[k].v, POPN[k] * sizeof *a->pop[k].v);
        ok &= !memcmp(a->pop[k].refr, b->pop[k].refr, POPN[k]);
        ok &= a->pop[k].spikes == b->pop[k].spikes;
    }
    return ok;
}

int main(void) {
    static node_t R, S, F;
    static ps_exp_local_t loc;                               /* (no projections that learn) */
    static uint32_t saved[1u << 20];
    unsigned waited = 0, saturated = 0;
    for (int big = 0; big < 2; big++) {
        plan(big);
        build(&R); build(&S);
        for (uint32_t T = 1; T < SAVE_AT; T++) { step(&R, T); step(&S, T); }
        waited += S.net.held_chunks;
        ps_state_out_t out = { saved, sizeof saved / sizeof *saved, 0 };
        ps_state_save_node(&S.net, &loc, SAVE_AT, &out);
        CHECK(ps_state_fits(&out));
        build(&F);                                           /* fresh, holding */
        uint32_t used = 0;
        CHECK_EQ(ps_state_restore_node(&F.net, &loc, SAVE_AT, saved, out.n, &used), PS_STATE_OK);
        CHECK_EQ(used, out.n);
        CHECK(F.net.held == NULL);                           /* holding is off after a restore ... */
        CHECK(ps_net_hold(&F.net, F.held, HELD_WORDS));      /* ... until it holds again, as a node does */
        CHECK(ps_net_hold(&S.net, S.held, HELD_WORDS));      /* (the saved one too: it goes on, holding) */
        unsigned diff = 0;
        for (uint32_t T = SAVE_AT; T <= STEPS; T++) {
            step(&R, T); step(&S, T); step(&F, T);
            for (unsigned k = 0; k < NPOP; k++) {
                for (unsigned i = 0; i < POPN[k]; i++) saturated += R.pop[k].v[i] == INT32_MAX || R.pop[k].v[i] == INT32_MIN;
            }
            diff += !same(&R, &F, T) + !same(&R, &S, T);
        }
        if (diff) fprintf(stderr, "%s: %u steps differ after the restore\n", big ? "near the limit" : "waiting", diff);
        CHECK_EQ(diff, 0);
    }
    printf("held: %u batch rows waiting before the save; %u saturated voltages after it\n", waited, saturated);
    CHECK(waited > 100);                                     /* synapses did wait in holds when it was saved */
    return CHECK_DONE();
}
