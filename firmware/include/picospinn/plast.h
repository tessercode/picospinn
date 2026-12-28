/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Synapses that learn: spike-timing-dependent plasticity for one projection.
 *
 * A plastic projection keeps, on the node of its target population, one number per
 * synapse: g, the fraction (0 .. PS_PLAST_G1 = 1.0) of the projection's weight that the
 * synapse delivers. The projection's weight is thus the most a synapse can reach, and a
 * plastic projection with every g = 1 delivers exactly what a static one does.
 *
 * Each source neuron i has a trace x[i], each target neuron j a trace y[j]. A trace is
 * set (or raised) by a spike and decays by a fixed factor every step. Then
 *
 *   a source spike DUE at this step (sent + 1 + delay: the delay is in the axon)
 *       delivers g * weight to each of its targets, and weakens each synapse
 *       by a_minus * y[j]                        (the target fired before it)
 *   a target spike at this step
 *       strengthens each of its synapses by a_plus * x[i]   (the source came first)
 *
 * A source spike due on the very step its target fires counts as coming first: it was
 * part of what made the target fire.
 *
 * Everything happens at a spike's due step, never when its packet arrives, and sources
 * are taken in ascending order, so the weights do not depend on the order or the moment
 * packets arrive: the tile and the simulator get the same weights, to the last bit.
 *
 * Within step t, for one projection (ps_net_step_at does this):
 *   1. ps_plast_step:  decay x and y; then for each source due, ascending:
 *                      deliver, weaken, and last raise x[i]
 *   2. the target population steps (ps_pop_step); for each neuron that fires,
 *      ps_plast_post:  strengthen its synapses, ascending, then raise y[j]
 *
 * Reward (PS_PLAST_REWARD). The changes above then go to an eligibility e per synapse instead
 * of to g: e remembers, for a while, which way timing wanted the synapse to go. It is kept as
 * the value it had when it was last set and the step that was; what it is worth n steps later
 * is that value times d_e to the power n (worked out from d_e's powers 1, 2, 4, ..., each product
 * rounded down), and nothing at all after PS_PLAST_E_GONE steps. A pairing sets it to what it is
 * worth now plus the change. When a reward R arrives for the target population
 * (ps_plast_add_reward: a stimulus in the experiment, or the controller), every synapse moves by
 * what its e is worth times R, at the start of the next step. No reward, no change; a negative
 * reward undoes. Nothing has to be done to an eligibility on the steps in between.
 *
 * Normalisation (norm_total). Timing alone lets every input of a neuron grow, or none. With
 * a total set, one target neuron in turn has its incoming synapses scaled by one factor so
 * that their g add up to norm_total: what one input gains, the others pay for. Neuron j is
 * scaled at the start of every step r with r % norm_every == j, after any reward and before
 * anything is delivered; a neuron whose inputs are all 0 is left alone. Scaling rounds down
 * and stops at g = 1, so the sum can end a little under the total.
 *
 * Rewiring (PS_PLAST_REWIRE; an all-to-all projection). Its synapses are taken away and made as
 * the run goes, each target neuron keeping at most rw_k. At the start each target j has rw_k, from the
 * sources with the smallest ps_hash3(seed, i, j) (lowest i first where two are equal), the rest
 * absent (PS_PLAST_ABSENT). While learning, neuron j is rewired at every step with step % rw_every
 * == j, after its traces have faded for the step and before anything is delivered: each of its
 * synapses below rw_prune is taken away (its eligibility too); then, while it has fewer than rw_k, a
 * new one is made at rw_start, from among the absent sources (with PS_REWIRE_ACTIVE, only those whose
 * trace x is not 0: they fired lately), the m-th of them in source order with m = ps_hash3(seed ^ step,
 * j, how many it has now) % how many there are. None, and it stays short. It is the same in psim, in
 * the large profile and on the tile, to the last bit.
 *
 * Rewiring's store (docs/20). A rewiring projection may hold any of its src_n * tgt_n synapses, but
 * each target holds at most rw_k of them, so it keeps only those: for each target j, rs_cap slots in
 * source order (their sources, ps_plast_rw_src; g, e and te by the same slot number j * rs_cap + p),
 * how many are held (ps_plast_rw_n), and a bit for each pair, set where the synapse is held
 * (ps_plast_rw_bits, a row of tgt_n bits a source), which an arriving spike follows to its targets. Every operation on a target then costs
 * rw_k, not src_n. The numbers are those the dense store gives, to the last bit (tests/test_plast.c and
 * the both-layouts test build with PS_PLAST_REWIRE_DENSE=1 to compare). Outside, it looks dense: nsyn is
 * src_n * tgt_n, and ps_plast_read gives the dense array (PS_PLAST_ABSENT where none is held). So for
 * such a projection g is NOT the dense array: read it through ps_plast_read or ps_plast_get.
 *
 * Lazy rows (ps_plast_init_lazy; not with a fixed total, nor rewiring). A target's spike
 * should strengthen one synapse from every source: a whole column, all at once, and in PSRAM a
 * cache miss for each. Instead the spike is only noted, in a short history of which targets fired
 * on each step. A source's row is brought up to date when the row is next needed: when that
 * source's spike is due (its weights are about to be delivered), when a weight is read, and once
 * every src_n steps in any case, so the history need only reach back that far. Bringing a row up
 * to date replays what it missed, step by step, with the source's trace as it was on each step.
 * So every weight is, whenever anyone can see it, exactly what changing it at once would have
 * made it: the two ways give the same numbers, to the last bit (tests/test_plast.c). With reward
 * the row also replays the rewards it missed, in their place among the spikes.
 *
 * Fixed point. g is Q1.15 in 16 bits; an eligibility is in the same unit, signed. Traces are Q4.12 (PS_PLAST_ONE = 1.0). Decay
 * factors are /65536 per step (round(exp(-1/tau) * 65536), at most 65535). a_plus and
 * a_minus are Q1.15: the change in g for a trace of 1.0. Changes are rounded down.
 */
#ifndef PICOSPINN_PLAST_H
#define PICOSPINN_PLAST_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "picospinn/lif.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PS_PLAST_G1      32768u      /* g = 1.0: the synapse delivers the projection's whole weight */
#define PS_PLAST_ABSENT  0xFFFFu     /* no synapse here (fixed-probability projections) */
#define PS_PLAST_ONE     4096u       /* a trace of 1.0 */

#define PS_PLAST_SOFT    1u          /* soft bounds: a change is scaled by the distance left to the bound */
#define PS_PLAST_ALL     2u          /* every earlier spike counts (traces add up); else only the nearest */
#define PS_PLAST_REWARD  4u          /* changes wait in an eligibility for a reward */
#define PS_PLAST_REWIRE  8u          /* synapses are taken away and made as the run goes (see Rewiring) */
#define PS_PLAST_RANGE   16u         /* a weight at g = 0 too (w_min): the synapse delivers w_min + (weight - w_min) * g,
                                      * so that learning can cross zero (docs/22). Learning is on g, as ever. */

#ifndef PS_PLAST_MAX_SRC
#define PS_PLAST_MAX_SRC 1024u       /* source neurons of one plastic projection (the large profile: more, profile.h) */
#endif
#ifndef PS_PLAST_MAX_TGT
#define PS_PLAST_MAX_TGT 256u        /* target neurons (at most 65535: tgt_n, norm_every) */
#endif
#ifndef PS_PLAST_MAX_SYN
#define PS_PLAST_MAX_SYN 16384u      /* synapses: the tile family's most, a node with PSRAM (a bench test may build with more) */
#endif
#ifndef PS_PLAST_EAGER_MAX_SYN
#define PS_PLAST_EAGER_MAX_SYN 4096u /* ... of a projection that works on a whole column at once (a fixed total; rewiring
                                      * kept dense, PS_PLAST_REWIRE_DENSE): it walks them all, and these fit the cache in
                                      * front of the PSRAM (docs/17, 1b). A both-layouts test may build with more */
#endif
/* Rewiring keeps only the synapses held (docs/20): its limit is on those, at most PS_PLAST_MAX_SYN slots
 * (tgt_n * rs_cap), with src_n * tgt_n up to PS_PLAST_MAX_SRC * PS_PLAST_MAX_TGT. Built with
 * PS_PLAST_REWIRE_DENSE=1 it is stored dense as before (for the both-layouts test only). */
#ifndef PS_PLAST_REWIRE_DENSE
#define PS_PLAST_REWIRE_DENSE 0
#endif
#define PS_PLAST_NEVER   0xFFFFFFFFu /* `until`: learning does not stop */
#define PS_PLAST_FORGET_SPAN 16384u  /* an eligibility older than this many steps must be forgotten by then (plast.c e_forget) */

/* 32-bit words of state: the ring of sources due, then g, x and y (16 bits each). `dense` is
 * false for one-to-one, which keeps only min(src_n, tgt_n) synapses. */
#define PS_PLAST_NSYN(src_n, tgt_n, dense) ((dense) ? (uint32_t)(src_n) * (uint32_t)(tgt_n) : ((src_n) < (tgt_n) ? (uint32_t)(src_n) : (uint32_t)(tgt_n)))
#define PS_PLAST_WORDS(src_n, tgt_n, slots, dense) \
    ((uint32_t)(slots) * (((uint32_t)(src_n) + 31u) / 32u) + (PS_PLAST_NSYN(src_n, tgt_n, dense) + (uint32_t)(src_n) + (uint32_t)(tgt_n) + 1u) / 2u)
#define PS_PLAST_BYTES(src_n, tgt_n, slots, dense) (4u * PS_PLAST_WORDS(src_n, tgt_n, slots, dense))
/* with an eligibility (a word) for every synapse as well */
#define PS_PLAST_WORDS_R(src_n, tgt_n, slots, dense, reward) \
    (PS_PLAST_WORDS(src_n, tgt_n, slots, dense) + ((reward) ? PS_PLAST_NSYN(src_n, tgt_n, dense) : 0u))
#define PS_PLAST_BYTES_R(src_n, tgt_n, slots, dense, reward) (4u * PS_PLAST_WORDS_R(src_n, tgt_n, slots, dense, reward))

/* The same state in two blocks, for a node that keeps its weights somewhere else (PSRAM): what
 * every step touches (the ring and the two traces), and what belongs to the synapses (g, then
 * the eligibilities). */
#define PS_PLAST_HOT_WORDS(src_n, tgt_n, slots) \
    ((uint32_t)(slots) * (((uint32_t)(src_n) + 31u) / 32u) + ((uint32_t)(src_n) + (uint32_t)(tgt_n) + 1u) / 2u)
#define PS_PLAST_SYN_WORDS(src_n, tgt_n, dense, reward) \
    ((PS_PLAST_NSYN(src_n, tgt_n, dense) + 1u) / 2u + ((reward) ? PS_PLAST_NSYN(src_n, tgt_n, dense) : 0u))

#define PS_PLAST_RW_CAP   16u        /* rewards a lazy projection keeps waiting for its rows */
#define PS_PLAST_POW_N    512u       /* ... and the powers of d_e it keeps ready: for eligibilities up to this many steps old */
/* Lazy rows: steps of history kept (a power of two, at least src_n), and the words of the hot block:
 * the ring, x and y, then for each source how far its row is current, then the history, then (with
 * reward) the rewards still waiting and a table of d_e's powers. */
static inline uint32_t ps_plast_hist_steps(uint32_t src_n) { uint32_t h = 4u; while (h < src_n) h <<= 1; return h; }
static inline uint32_t ps_plast_lazy_hot_words(uint32_t src_n, uint32_t tgt_n, uint32_t slots, bool reward) {
    return PS_PLAST_HOT_WORDS(src_n, tgt_n, slots) + src_n + ps_plast_hist_steps(src_n) * ((tgt_n + 31u) / 32u) + (reward ? 2u * PS_PLAST_RW_CAP + PS_PLAST_POW_N / 2u : 0u);
}
/* Whether a projection keeps lazy rows: all-to-all or fixed-probability, and not `norm` (with a fixed
 * total, or rewiring: both work on a whole column at once, and need every row current). */
static inline bool ps_plast_is_lazy(bool dense, bool norm) { return dense && !norm; }
/* Rewiring's store: slots a target (min(rw_k, src_n)); the hot block (the ring, x and y, then how many each
 * target holds, then the bit for each pair); the syn block (each slot's source, then g, then with reward e
 * and te: a word a slot, two with reward). */
static inline uint32_t ps_plast_rw_cap(uint32_t src_n, uint32_t rw_k) { return rw_k < src_n ? rw_k : src_n; }
static inline uint32_t ps_plast_rw_hot_words(uint32_t src_n, uint32_t tgt_n, uint32_t slots) {
    return PS_PLAST_HOT_WORDS(src_n, tgt_n, slots) + (tgt_n + 1u) / 2u + src_n * ((tgt_n + 31u) / 32u);
}
static inline uint32_t ps_plast_rw_syn_words(uint32_t tgt_n, uint32_t cap, bool reward) { return tgt_n * cap * (reward ? 2u : 1u); }
static inline uint32_t ps_plast_rw_bytes(uint32_t src_n, uint32_t tgt_n, uint32_t slots, uint32_t cap, bool reward) {
    return 4u * (ps_plast_rw_hot_words(src_n, tgt_n, slots) + ps_plast_rw_syn_words(tgt_n, cap, reward));
}
/* Bytes of one block that holds everything: what a projection costs its node (rewiring: ps_plast_rw_bytes). */
static inline uint32_t ps_plast_block_bytes(uint32_t src_n, uint32_t tgt_n, uint32_t slots, bool dense, bool reward, bool norm) {
    if (ps_plast_is_lazy(dense, norm))
        return 4u * (ps_plast_lazy_hot_words(src_n, tgt_n, slots, reward) + PS_PLAST_SYN_WORDS(src_n, tgt_n, true, reward));
    return PS_PLAST_BYTES_R(src_n, tgt_n, slots, dense, reward);
}

#define PS_PLAST_E_GONE   49152u     /* an eligibility this many steps old is nothing (and can be forgotten) */
typedef struct { uint32_t step; int32_t r; } ps_plast_reward_t;

typedef struct {
    uint16_t src_n, tgt_n;
    uint16_t slots;               /* the target population's delay ring length */
    uint16_t row;                 /* words in one ring row: ceil(src_n / 32) */
    bool     dense;               /* g[i * tgt_n + j]; false: one-to-one, g[i] */
    uint8_t  flags;               /* PS_PLAST_SOFT | PS_PLAST_ALL */
    ps_q16_t w_min;               /* what a synapse delivers at g = 0 (PS_PLAST_RANGE; else 0): at g it delivers
                                   * w_min + (weight - w_min) * g, weight being the projection's, at g = 1 */
    uint16_t a_plus, a_minus;     /* Q1.15 */
    uint16_t d_plus, d_minus;     /* decay of x and of y per step, /65536 */
    uint32_t until;               /* weights change while the experiment's step is below this */
    bool     learning;            /* this step (set by ps_plast_step) */
    uint32_t nsyn;                /* entries in g */
    uint32_t *ring;               /* [slots][row]: bit i of row t & (slots - 1): source i is due at step t */
    uint16_t *g, *x, *y;
    int16_t  *e;                  /* PS_PLAST_REWARD: eligibility per synapse, in g's unit, as it was when last set; else 0 */
    uint16_t *te;                 /* ... and the learning step (its low 16 bits) at which it was set */
    uint16_t dpow[16];            /* d_e to the powers 1, 2, 4, ..., /65536 (made when d_e changes) */
    uint16_t dpow_of;
    uint32_t pow_n, pow_f;        /* the last power worked out: d_e to the pow_n is pow_f /65536 */
    uint16_t *ptab;               /* lazy with reward: d_e to the n, for n = 1 .. PS_PLAST_POW_N - 1, the same numbers ready */
    uint16_t d_e;                 /* its decay per step, /65536 */
    uint32_t norm_total;          /* the sum of g each target neuron's inputs are scaled to (1.0 = PS_PLAST_G1); 0: none */
    uint16_t norm_every;          /* neuron j is scaled when the experiment's step % norm_every == j */
    int32_t  reward;              /* reward waiting for the next step, Q16.16 */
    bool     lazy;                /* rows are brought up to date when needed (see above) */
    uint32_t k, nlearn;           /* lazy: the learning step in progress, and how many there have been */
    uint32_t *upto;               /* lazy: per source, the learning step its row is current to */
    uint32_t *hist;               /* lazy: [hmask + 1][hrow] bit j of row s & hmask: target j fired on learning step s */
    uint32_t hmask; uint16_t hrow;
    ps_plast_reward_t *rw;        /* lazy with reward: rewards not yet applied to every row, oldest first */
    uint8_t  rn;
    uint32_t lost;                /* a second spike of one source due on the same step: counted, not delivered */
    /* Rewiring (PS_PLAST_REWIRE; an all-to-all projection, not lazy): see above */
    uint16_t rw_k, rw_every;      /* at most rw_k synapses a target neuron; neuron j rewired at steps with step % rw_every == j */
    uint16_t rw_prune, rw_start;  /* a synapse below rw_prune (g) is taken away; a new one starts at rw_start */
    uint8_t  rw_choose;           /* PS_REWIRE_ANY: a new synapse from any source; PS_REWIRE_ACTIVE: from one whose trace is not 0 */
    uint16_t rs_cap;              /* rewiring's store (ps_plast_init_rewire; see above): slots a target; 0: the dense store.
                                   * (In what was padding: ps_plast_t keeps its size. Its arrays are found from x and g:
                                   * ps_plast_rw_src, ps_plast_rw_n, ps_plast_rw_bits.) */
    uint32_t rw_seed;
    uint32_t rw_made, rw_gone;    /* synapses made and taken away since the start (counted) */
} ps_plast_t;
#define PS_REWIRE_ANY    0u
#define PS_REWIRE_ACTIVE 1u

/* Rewiring's store (rs_cap != 0): [tgt_n][rs_cap] each held synapse's source, ascending within a target (just
 * before g); [tgt_n] how many each target holds, and [src_n][(tgt_n + 31) / 32] the bit for each pair, i -> j
 * held (both after x and y). */
static inline uint16_t *ps_plast_rw_src(const ps_plast_t *pl) { return pl->g - (uint32_t)pl->tgt_n * pl->rs_cap; }
/* (found from x, not the ring: a live load that lengthens the target's ring moves the ring alone, ps_exp_extend_net) */
static inline uint16_t *ps_plast_rw_n(const ps_plast_t *pl) {
    return (uint16_t *)((uint32_t *)(void *)pl->x + ((uint32_t)pl->src_n + pl->tgt_n + 1u) / 2u);
}
static inline uint32_t *ps_plast_rw_bits(const ps_plast_t *pl) { return (uint32_t *)(void *)ps_plast_rw_n(pl) + (pl->tgt_n + 1u) / 2u; }

/* Rewiring's start (after the starting weights are set): each target keeps rw_k synapses, the rest absent. */
void ps_plast_rewire_init(ps_plast_t *pl);
/* Set up the state for src_n (1..PS_PLAST_MAX_SRC) sources onto tgt_n (1..PS_PLAST_MAX_TGT)
 * targets whose population has a delay ring of `slots` steps, in mem (PS_PLAST_BYTES bytes,
 * 4-byte aligned). Every synapse starts at g = 1, traces at 0, no learning (a_plus = a_minus
 * = 0), no end. Returns false, leaving pl unusable, if the arguments do not fit. */
bool ps_plast_init(ps_plast_t *pl, uint16_t src_n, uint16_t tgt_n, uint16_t slots, bool dense, void *mem, uint32_t bytes);
/* The same with an eligibility per synapse (PS_PLAST_BYTES_R(..., true) bytes): sets PS_PLAST_REWARD. */
bool ps_plast_init_reward(ps_plast_t *pl, uint16_t src_n, uint16_t tgt_n, uint16_t slots, bool dense, void *mem, uint32_t bytes);
/* The same in two blocks: hot (4 * PS_PLAST_HOT_WORDS bytes) and syn (4 * PS_PLAST_SYN_WORDS bytes), both
 * 4-byte aligned. It behaves exactly as one block does. */
bool ps_plast_init_split(ps_plast_t *pl, uint16_t src_n, uint16_t tgt_n, uint16_t slots, bool dense, bool reward,
                         void *hot, uint32_t hot_bytes, void *syn, uint32_t syn_bytes);
/* Rewiring's store (an all-to-all projection with PS_PLAST_REWIRE): at most rw_k (1..src_n) synapses a target,
 * tgt_n * ps_plast_rw_cap(src_n, rw_k) <= PS_PLAST_MAX_SYN. hot: 4 * ps_plast_rw_hot_words bytes; syn: 4 *
 * ps_plast_rw_syn_words bytes, or 0 to put them after the rest in hot. Sets PS_PLAST_REWIRE (and PS_PLAST_REWARD)
 * and rw_k; nothing is held until ps_plast_rewire_init. */
bool ps_plast_init_rewire(ps_plast_t *pl, uint16_t src_n, uint16_t tgt_n, uint16_t slots, bool reward, uint16_t rw_k,
                          void *hot, uint32_t hot_bytes, void *syn, uint32_t syn_bytes);
/* Lazy rows, all-to-all (remove synapses with ps_plast_sparse), with or without reward; not with a fixed
 * total. hot: 4 * ps_plast_lazy_hot_words bytes; syn: where g and the eligibilities go (4 * PS_PLAST_SYN_WORDS
 * bytes), or 0 to put them after the rest in hot. */
bool ps_plast_init_lazy(ps_plast_t *pl, uint16_t src_n, uint16_t tgt_n, uint16_t slots, bool reward,
                        void *hot, uint32_t hot_bytes, void *syn, uint32_t syn_bytes);
/* Bring every weight up to date (lazy rows; otherwise nothing to do): before reading pl->g itself (never for
 * rewiring's store, whose g is by slot: use ps_plast_read). */
void ps_plast_sync(ps_plast_t *pl);
/* Entries [first, first + n) of the projection's dense array (source * tgt_n + target, or the source for
 * one-to-one; PS_PLAST_ABSENT where there is no synapse), as they are now (a lazy row is brought up to date
 * first). Returns how many were written: n, or fewer at the end of nsyn. Cheap from any `first`. */
size_t ps_plast_read(ps_plast_t *pl, uint32_t first, uint16_t *out, size_t n);
/* A rewiring projection (either store): set synapse i -> j to g (0..PS_PLAST_G1), making it if it is not held;
 * or with PS_PLAST_ABSENT take it away. False if j holds as many as it may already, min(rw_k, src_n) (and i is
 * not one of them). */
bool ps_plast_rw_put(ps_plast_t *pl, uint16_t i, uint16_t j, uint16_t g);
/* Once d_e is set and before the first step: works out the powers of d_e an eligibility needs. (A step does it
 * if it was not done, but that takes a step's worth of time.) */
void ps_plast_prepare(ps_plast_t *pl);
/* A reward R (Q16.16; 1.0 moves each synapse by its whole eligibility) for the next step. Several add up. */
void ps_plast_add_reward(ps_plast_t *pl, int32_t r);
/* Remove the synapses a fixed-probability projection does not have: i -> j is absent
 * unless ps_hash3(seed, i, j) < threshold (the test ps_net uses). Dense only. */
void ps_plast_sparse(ps_plast_t *pl, uint32_t seed, uint32_t threshold);
/* Set every synapse that exists to g (0..PS_PLAST_G1). */
void ps_plast_fill(ps_plast_t *pl, uint16_t g);
/* Forget traces and sources still due; the weights stay. */
void ps_plast_clear(ps_plast_t *pl);
/* One synapse's g, or PS_PLAST_ABSENT. For one-to-one, only i == j exists. */
uint16_t ps_plast_get(ps_plast_t *pl, uint16_t i, uint16_t j);
void ps_plast_set(ps_plast_t *pl, uint16_t i, uint16_t j, uint16_t g);

/* Source neuron i is due at step `due` (already placed within the ring: see ps_net). */
void ps_plast_pre(ps_plast_t *pl, uint32_t due, uint16_t i);
/* Step t, before the target population steps; r is the experiment's own step count. */
void ps_plast_step(ps_plast_t *pl, ps_pop_t *target, ps_q16_t weight, uint32_t t, uint32_t r);
/* Target neuron j fired in the step ps_plast_step last prepared. */
void ps_plast_post(ps_plast_t *pl, uint16_t j);

#ifdef __cplusplus
}
#endif
#endif
