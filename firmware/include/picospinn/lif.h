/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Leaky integrate-and-fire neurons, fixed point (Q16.16), one population at a
 * time. Fixed point keeps the host tests and the node bit-identical, and works
 * the same on the Hazard3 RISC-V cores (no FPU) as on the Cortex-M33.
 *
 * Per timestep t, for each neuron:
 *   if refractory:  count down, v = v_reset
 *   else:           v = v_rest + (v - v_rest) * decay + I[t]
 *                   if v >= v_th: spike, v = v_reset, refractory = refrac
 * I[t] is the sum of synaptic inputs scheduled for step t (delta synapses).
 * A population that takes resets (pop->resets; not PS_MODEL_IZHIKEVICH): a neuron whose I[t] is PS_RESET_AT or
 * below takes v = v_reset on that step and does not fire; the rest of the step's input goes with it. So an
 * ordinary projection whose weight is PS_RESET_WEIGHT empties the neurons it reaches, wherever their v was, and
 * no spike of theirs goes anywhere. A neuron's refractory count and its threshold (ALIF, homeostatic) go on as
 * if the step had brought nothing. With the step's other input within -8192.0 and 8192.0 a reset resets, however
 * many arrive; beyond that it is the sum that decides (docs/23, section 3).
 * Inputs are scheduled into a delay ring of `slots` steps (a power of two, at most
 * PS_DELAY_SLOTS), sized for the longest delay into the population.
 *
 * Memory. A population's state lives in memory the caller provides (ps_pop_init):
 * PS_POP_BYTES(n, slots) bytes, 4-byte aligned. Per neuron that is 9 bytes of state
 * plus 4 bytes per delay slot: a population whose inputs arrive within 4 steps costs
 * 25 bytes a neuron, one with 256 slots 1033.
 *
 * Other neuron models (ps_pop_set_model), same fixed point, same input ring:
 *   PS_MODEL_IZHIKEVICH  Izhikevich (2003), v in mV, 1 ms steps taken as two 0.5 ms halves:
 *                        v += 0.5 (0.04 v^2 + 5 v + 140 - u + I), twice; u += a (b v - u);
 *                        if v >= 30: spike, v = c, u += d.   params: a, b, c, d
 *                        (I is the step's summed input: a weight of w acts as w for 1 ms)
 *   PS_MODEL_ALIF        LIF whose threshold rises by da at every spike and relaxes back:
 *                        theta = v_th + u; u *= decay_a each step; on a spike u += da.
 *                        params: decay_a, da (the LIF parameters as for PS_MODEL_LIF)
 *   PS_MODEL_HOMEO       LIF that keeps its own firing rate: its threshold offset u falls by
 *                        `drift` every step and rises by `up` at every spike, kept within
 *                        [min, max]: theta = v_th + u. Driven hard it fires, theta climbs and it
 *                        slows; left quiet theta sinks until it fires again. It settles where
 *                        rises and falls balance: drift / up spikes a step.
 *                        params: drift, up, min, max, all Q8.24 (u is kept in Q8.24 too: a slow
 *                        drift needs the finer steps)
 *   Either adaptive model's u may stop changing at a step (adapt_until, for a test after training:
 *   the thresholds learnt stay as they are): from then on no decay or drift, and no rise at a spike.
 */
#ifndef PICOSPINN_LIF_H
#define PICOSPINN_LIF_H

#include <stdbool.h>
#include <stdint.h>
#include "picospinn/profile.h"

#ifndef PS_POP_ROW_APART
#define PS_POP_ROW_APART 0             /* 1 (the large profile): see ps_pop_row */
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef int32_t ps_q16_t;
#define PS_Q16(x) ((ps_q16_t)((x) * 65536.0 + ((x) >= 0 ? 0.5 : -0.5)))
static inline ps_q16_t ps_q16_mul(ps_q16_t a, ps_q16_t b) { return (ps_q16_t)(((int64_t)a * b) >> 16); }

#ifndef PS_POP_MAX
#define PS_POP_MAX     4096u         /* neurons in one population (spike keys allow 32768) */
#endif
#define PS_RESET_AT     ((ps_q16_t)-0x20000000)   /* -8192.0: a step's input at or below this resets (pop->resets) */
#define PS_RESET_WEIGHT ((ps_q16_t)-0x40000000)   /* -16384.0: the weight of a projection that resets */
#define PS_DELAY_SLOTS 256u           /* largest delay ring; maximum delay is PS_DELAY_SLOTS - 1 */
/* bytes of state for n neurons with a ring of `slots` steps: in[slots][n], v[n], u[n], refr[n] */
#define PS_POP_BYTES(n, slots) (4u * ((uint32_t)(slots) * (uint32_t)(n) + 2u * (uint32_t)(n)) + (((uint32_t)(n) + 3u) & ~3u))

typedef struct {
    ps_q16_t v_rest, v_reset, v_th;
    ps_q16_t decay;                   /* fraction of (v - v_rest) kept per step, e.g. exp(-1/tau) */
    uint8_t  refrac;                  /* steps */
} ps_lif_params_t;

enum { PS_MODEL_LIF = 0, PS_MODEL_IZHIKEVICH = 1, PS_MODEL_ALIF = 2, PS_MODEL_HOMEO = 3 };
#define PS_MODEL_PARAMS 6
#define PS_ADAPT_NEVER 0xFFFFFFFFu        /* adapt_until: u changes for good */

typedef struct {
    uint8_t  id;                      /* population number, used in spike keys */
    uint16_t n;
    ps_lif_params_t p;
    uint8_t  model;                   /* PS_MODEL_* */
    ps_q16_t mp[PS_MODEL_PARAMS];     /* model parameters (see above) */
    uint16_t slots;                   /* delay ring length, a power of two */
    ps_q16_t *u;                      /* [n] Izhikevich recovery u, or ALIF / homeostatic threshold offset */
    ps_q16_t *v;                      /* [n] */
    uint8_t  *refr;                   /* [n] */
    ps_q16_t *in;                     /* [slots][n]: input due at step t is row t & (slots - 1) */
#if PS_POP_ROW_APART
    ps_q16_t *cur;                    /* if not NULL: the row of step cur_t, in place of the ring's (ps_net_hold) */
    uint32_t cur_t;
#endif
    uint32_t spikes;                  /* total emitted */
    uint32_t adapt_until;             /* ALIF / homeostatic: u changes while the experiment's step is below this
                                       * (PS_ADAPT_NEVER) */
    bool     resets;                  /* a step's input of PS_RESET_AT or below: v = v_reset, no spike (not Izhikevich) */
    bool     adapt_off;               /* ... set for the step at hand by its caller (ps_net_step_at): u stays as it is */
} ps_pop_t;

typedef void (*ps_spike_fn)(void *ctx, uint8_t pop_id, uint16_t neuron);

/* The row of input due at step t: n cells. Everything that adds to a row or reads one finds it here. */
static inline ps_q16_t *ps_pop_row(const ps_pop_t *pop, uint32_t t) {
#if PS_POP_ROW_APART
    if (pop->cur && pop->cur_t == t) return pop->cur;
#endif
    return &pop->in[(t & (pop->slots - 1u)) * (uint32_t)pop->n];
}

/* Smallest ring (a power of two, 4..PS_DELAY_SLOTS) for inputs up to max_delay steps
 * ahead, with room for spikes taken in early or a step or two out of alignment. */
uint16_t ps_pop_slots_for(uint32_t max_delay);
/* Set up a population of n neurons (1..PS_POP_MAX) with a ring of `slots` (a power of
 * two, 1..PS_DELAY_SLOTS) in mem (PS_POP_BYTES(n, slots) bytes, 4-byte aligned).
 * Returns false, leaving the population empty, if the arguments do not fit. */
bool ps_pop_init(ps_pop_t *pop, uint8_t id, uint16_t n, const ps_lif_params_t *p,
                 uint16_t slots, void *mem, uint32_t bytes);
/* Clear membrane state, refractory counters and all scheduled input. */
void ps_pop_clear(ps_pop_t *pop);
/* Switch the population to another model (and clear it). Unknown models stay LIF. */
void ps_pop_set_model(ps_pop_t *pop, uint8_t model, const ps_q16_t params[PS_MODEL_PARAMS]);
/* Schedule input w for `neuron` at step now + delay (delay 0 = the step about to run);
 * a delay past the ring lands on its last slot. */
void ps_pop_input(ps_pop_t *pop, uint32_t now, uint16_t neuron, ps_q16_t w, uint16_t delay);
/* Advance to step t; calls emit for every spike. Returns the number of spikes. */
unsigned ps_pop_step(ps_pop_t *pop, uint32_t t, ps_spike_fn emit, void *ctx);

#ifdef __cplusplus
}
#endif
#endif
