/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* ps_net_on_spikes (the large profile's batched take-in) against ps_net_on_spike_sent, spike by
 * spike: nets built alike, the same spikes into each, and every ring cell and counter must
 * be the same after every step. A third net keeps the synapses of later steps waiting
 * (ps_net_hold): the row of each step must be the same once that step is released. Weights near the ring cells' limit make additions saturate, where
 * the order of additions shows; all-to-all and one-to-one projections, delay spans, spikes with
 * no projection, late spikes and batches of every size take the different ways through it. */
#include "check.h"
#include <stdlib.h>
#include <string.h>
#include "picospinn/net.h"
#include "picospinn/keys.h"

#define NPOP 3
static const uint16_t POPN[NPOP] = { 300, 120, 40 };
#define SLOTS 32u
static ps_net_t *A, *B, *C;
static ps_pop_t PA[NPOP], PB[NPOP], PC[NPOP];
static uint32_t *MA[NPOP], *MB[NPOP], *MC[NPOP];
static ps_net_scratch_t *SC, *SCC;
#define HELD_WORDS (SLOTS * 40000u)
static uint16_t *HELD;

static void build(int variant) {
    const ps_lif_params_t p = { .v_rest = 0, .v_reset = 0, .v_th = PS_Q16(1.0), .decay = PS_Q16(0.9), .refrac = 1 };
    ps_net_init(A, (ps_coord_t){ 0, 0 }, 0, 0);
    ps_net_init(B, (ps_coord_t){ 0, 0 }, 0, 0);
    ps_net_init(C, (ps_coord_t){ 0, 0 }, 0, 0);
    for (unsigned k = 0; k < NPOP; k++) {
        const uint32_t bytes = PS_POP_BYTES(POPN[k], SLOTS);
        memset(MA[k], 0, bytes); memset(MB[k], 0, bytes); memset(MC[k], 0, bytes);
        CHECK(ps_pop_init(&PA[k], (uint8_t)(k + 1), POPN[k], &p, SLOTS, MA[k], bytes));
        CHECK(ps_pop_init(&PB[k], (uint8_t)(k + 1), POPN[k], &p, SLOTS, MB[k], bytes));
        CHECK(ps_pop_init(&PC[k], (uint8_t)(k + 1), POPN[k], &p, SLOTS, MC[k], bytes));
        CHECK(ps_net_add_pop(A, &PA[k]) == (int)k && ps_net_add_pop(B, &PB[k]) == (int)k && ps_net_add_pop(C, &PC[k]) == (int)k);
    }
    /* sources: populations 1..4 of node (1, 0), 200 neurons each; variant 1: weights near the limit;
     * variant 2: an all-to-all and a ramp projection as well; variant 3: both; variants 4 and 5: as 0,
     * with batches that add to few cells of a row, so that their synapses wait (ps_net_hold): 4 with
     * some spikes at every step and little room to wait in, 5 with few spikes; variants 6 and 7: delays 1 and 10
     * into the same populations with no span, and one sparse span, so that most rows of a batch get nothing (each
     * skipped, not bounded): 7 with weights near the limit, so the rows that do get something take the strict way */
    const bool mixed = variant >= 6;
    const bool big = (variant < 4 && (variant & 1)) || variant == 7, all = variant < 4 && (variant & 2);
    for (unsigned j = 0; j < 14; j++) {
        ps_proj_t pr = { .key = ps_mc_key(1, 0, 0, (uint8_t)(1 + j % 4), 0), .mask = PS_MC_POP_KEYMASK,
                         .target = (uint8_t)(rnd() % NPOP), .conn = PS_CONN_FIXED_PROB,
                         .delay = (uint16_t)(rnd() % 6), .seed = rnd(), .threshold = (rnd() % 3 ? 0x30000000u : 0x06000000u),
                         .span = (uint8_t)(j % 3 == 0 ? 0 : rnd() % 14), .src_n = 200 };
        pr.weight = (ps_q16_t)(big ? 300000000 + (int)(rnd() % 500000000) : 1000 + (int)(rnd() % 9000));
        if (rnd() & 1) pr.weight = -pr.weight;
        if (mixed) { pr.delay = (uint16_t)(j % 2 ? 10 : 1); pr.span = (uint8_t)(j == 5 ? 13 : 0); }
        if (j == 12) { pr.conn = PS_CONN_ONE_TO_ONE; pr.span = 0; pr.slope = big ? 0 : mixed ? -3 : 5; }   /* (slope: its offset) */
        if (j == 13) { if (!all) continue; pr.conn = PS_CONN_ALL_TO_ALL; pr.span = 0; }
        if (j == 11 && all) { pr.conn = PS_CONN_RAMP; pr.span = 0; pr.slope = big ? 1000000 : 3; }
        CHECK(ps_net_add_proj(A, &pr) && ps_net_add_proj(B, &pr) && ps_net_add_proj(C, &pr));
    }
    ps_net_compile(A);
    ps_net_compile(B);
    ps_net_compile(C);
    /* variant 4: little room, so that steps fill up */
    CHECK(ps_net_hold(C, HELD, variant == 4 ? SLOTS * 1024u + 2048u : HELD_WORDS));
}

static void same(void) {
    for (unsigned k = 0; k < NPOP; k++)
        CHECK(memcmp(PA[k].in, PB[k].in, (size_t)SLOTS * POPN[k] * sizeof(ps_q16_t)) == 0);
    CHECK_EQ(A->spikes_in, B->spikes_in);
    CHECK_EQ(A->spikes_unmatched, B->spikes_unmatched);
    CHECK_EQ(A->spikes_late, B->spikes_late);
    CHECK_EQ(A->spikes_early, B->spikes_early);
}

int main(void) {
    A = calloc(1, sizeof *A); B = calloc(1, sizeof *B); C = calloc(1, sizeof *C);
    SC = calloc(1, sizeof *SC); SCC = calloc(1, sizeof *SCC);
    HELD = malloc(HELD_WORDS * sizeof *HELD);
    static uint32_t keys[4000];
    for (unsigned k = 0; k < NPOP; k++) {
        MA[k] = malloc(PS_POP_BYTES(POPN[k], SLOTS)); MB[k] = malloc(PS_POP_BYTES(POPN[k], SLOTS));
        MC[k] = malloc(PS_POP_BYTES(POPN[k], SLOTS));
    }
    CHECK(A && B && C && SC && SCC && HELD);
    unsigned saturated = 0, kept = 0, early = 0, full = 0, limit = 0, apart = 0;
    uint32_t skip0 = 0, held0 = 0;                                     /* (empty rows skipped before variants 6 and 7) */
    for (int variant = 0; variant < 8; variant++) {
        if (variant == 6) { skip0 = SC->empty_rows; held0 = SCC->empty_rows; }
        build(variant);
        for (uint32_t T = 1; T <= 300; T++) {
            /* a few spikes, some, or many (several batches); now and then all from one source, or sent late or early */
            const uint32_t n = variant == 4 ? 30u + rnd() % 25u : variant == 5 ? rnd() % 12 :
                               T % 7 == 0 ? rnd() % 4000 : T % 3 == 0 ? rnd() % 300 : rnd() % 12;
            /* (spikes taken in one by one, as late ones are, keep C from letting any wait for a ring's length:
             * variants 4 and 5 have them once) */
            const uint32_t sent = (variant < 4 ? T % 41 == 0 : T == 150) ? T - 3u : T % 43 == 0 ? T + 2u : T - 1u;
            for (uint32_t i = 0; i < n; i++)
                keys[i] = ps_mc_key(1, 0, 0, (uint8_t)(T % 11 == 0 ? 2 : 1 + rnd() % 5), (uint16_t)(rnd() % 210));
            for (uint32_t i = 0; i < n; i++) ps_net_on_spike_sent(A, keys[i], sent, T);
            ps_net_on_spikes(B, keys, n, sent, T, T % 13 == 0 ? 0 : SC);
            same();
            if (T % 17 == 0) ps_net_release(C, T);                      /* too soon: what comes for step T now is added at once */
            ps_net_on_spikes(C, keys, n, sent, T, variant < 4 && T % 91 == 0 ? 0 : SCC);
            ps_net_release(C, T);
            CHECK_EQ(A->spikes_in, C->spikes_in);
            CHECK_EQ(A->spikes_unmatched, C->spikes_unmatched);
            CHECK_EQ(A->spikes_late, C->spikes_late);
            CHECK_EQ(A->spikes_early, C->spikes_early);
            for (unsigned k = 0; k < NPOP; k++) {
                ps_q16_t *ra = &PA[k].in[(T & (SLOTS - 1u)) * POPN[k]], *rb = &PB[k].in[(T & (SLOTS - 1u)) * POPN[k]];
                ps_q16_t *rc = ps_pop_row(&PC[k], T);                   /* in C's ring, or the row of the step released */
                apart += rc != &PC[k].in[(T & (SLOTS - 1u)) * POPN[k]];
                CHECK(memcmp(ra, rc, POPN[k] * sizeof *ra) == 0);
                for (unsigned i = 0; i < POPN[k]; i++) saturated += ra[i] == INT32_MAX || ra[i] == INT32_MIN;
                if (T % 29 == 0) continue;                              /* a step that is not run: its rows stay, for a ring's length */
                memset(ra, 0, POPN[k] * sizeof *ra); memset(rb, 0, POPN[k] * sizeof *rb); memset(rc, 0, POPN[k] * sizeof *rc);
            }
            if (T % 29) ps_net_step(C, T);                              /* step T is consumed; C is told so by stepping it (on no input) */
        }
        kept += C->held_chunks; early += C->held_early; full += C->held_full; limit += C->held_limit;
    }
    CHECK(kept > 1000 && early > 10 && full > 10 && limit > 100 && apart > 100);   /* rows waited, steps had rows apart from the rings, and every way out of waiting was taken */
    printf("held: %u rows of batches kept, %u for a step already released, %u without room, %u near the limit; %u rows apart from the rings\n", kept, early, full, limit, apart);
    CHECK(saturated > 1000);                                            /* the limit was reached, often */
    CHECK(SC->sorted > 100 && SC->in_place > 100 && SC->strict_rows > 100);   /* and every way was taken */
    printf("%u batches sorted, %u in place, %u sorted rows near the limit; empty rows skipped: %u batched, %u held\n",
           SC->sorted, SC->in_place, SC->strict_rows, SC->empty_rows, SCC->empty_rows);
    CHECK(SC->empty_rows - skip0 > 100 && SCC->empty_rows - held0 > 100);   /* (rows nothing landed in skipped by variants 6
                                                                               and 7, mixed delays and a sparse span: batched and held) */
    return CHECK_DONE();
}
