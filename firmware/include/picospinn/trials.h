/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * A second environment (ENV record, env 2): trials with a reward.
 *
 * Every `period` steps, from step `offset`, a cue is given: every neuron of each external
 * population on channel 0 fires once. For `window` steps from the cue the environment watches
 * two output populations, A and B (the ENV record's two outputs; the same one twice for a
 * single arm). The first of them to fire is the network's choice (both on the same step: the
 * one with more spikes; equal: no choice yet). When the window closes the trial is decided:
 *
 *   chose A: reward with probability p_a, else `miss`
 *   chose B: reward with probability p_b, else `miss`
 *   no choice: nothing
 *
 * (the draw is a hash of the seed, the trial and the choice: the same on the tile controller
 * and in the simulator). The value goes, as a reward, to every projection on the tile that
 * waits for one (picospinn/plast.h), at a fixed step after the window closes.
 *
 * One arm with p_a = 1 is conditioning: respond to the cue, be rewarded. Two arms with
 * different probabilities is a two-armed bandit.
 *
 * ENV body: 0 | 2<<24 ; lat_out<<16 | window<<24 ; A: x | y<<8 | pop<<16 ; B (the same) ;
 *           period | offset<<16 ; p_a | p_b<<8 | reward<<16 | miss<<24 ; seed
 *           p_a, p_b in 1/255; reward and miss signed, in 1/16 (so -8 .. 7.94).
 *
 * The same code runs on the tile controller (src/controller/env.c) and in psim.
 */
#ifndef PICOSPINN_TRIALS_H
#define PICOSPINN_TRIALS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PS_ENV_TRIALS 2u
/* Steps from the one whose output counts close a window to the one its reward is applied at,
 * beyond lat_out: the controller handles a step's counts two steps on and sends for the next. */
#define PS_TRIALS_REWARD_AFTER 3u

typedef struct {
    uint32_t period, offset, window, seed;
    uint8_t  lat_out, p_a, p_b;
    bool     one_arm;
    int32_t  reward, miss;          /* Q16.16 */
    /* the trial in progress */
    uint32_t trial, cue;
    bool     open;
    uint8_t  choice;                /* 0 none yet, 1 A, 2 B */
} ps_trials_t;

/* How one trial ended. step: when its value (0: none) is applied as a reward. */
typedef struct { uint32_t trial, cue, step; int32_t value; uint8_t choice; } ps_trial_t;

void ps_trials_init(ps_trials_t *t, const uint32_t *env, uint32_t salt);   /* salt: ps_exp_salt */
/* Whether the cue is given at step T (counted from the start of the run). */
bool ps_trials_cue(const ps_trials_t *t, uint32_t T);
/* The spikes of A and of B at step r; call for every step in order, from 0. Returns true when a
 * trial is decided at this step, and says how in *out. */
bool ps_trials_outputs(ps_trials_t *t, uint32_t r, uint32_t a, uint32_t b, ps_trial_t *out);

#ifdef __cplusplus
}
#endif
#endif
