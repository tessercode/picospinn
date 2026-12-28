/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * A world: what the network lives in when the tile controller closes a loop around it
 * (docs/08-tile-controller.md §6-§7). The cart-pole (picospinn/cartpole.h) and trials with a
 * reward (picospinn/trials.h) are worlds; so is anything added later.
 *
 * Whatever the world, the loop is the same, and this is the one place that says how:
 *
 *   in      at step T the world may make neurons of the external populations fire
 *           (ps_world_fires). What it shows of itself is as it was lat_in steps before.
 *   out     the nodes count the spikes of the world's output populations at every step.
 *   step    step T of the world is given the counts of step T - lat_out (ps_world_step). It
 *           may then say something: a row for the record, a reward for a later step, "failed".
 *
 * The tile controller (src/controller/env.c) and the simulator (src/sim/psim_lib.c) both drive
 * a world through these functions and nothing else, in step order, so that the two give the
 * same run to the bit. Everything is integer arithmetic and hashed chance.
 */
#ifndef PICOSPINN_WORLD_H
#define PICOSPINN_WORLD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "picospinn/cartpole.h"
#include "picospinn/experiment.h"
#include "picospinn/trials.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PS_WORLD_CARTPOLE 1u
#define PS_WORLD_TRIALS   PS_ENV_TRIALS
#define PS_WORLD_ARENA    3u            /* a bug that steers by two eyes (worlds.c) */
#define PS_WORLD_PADDLE   4u            /* a paddle under a falling ball */
#define PS_WORLD_PATTERNS 5u            /* pictures shown one after another, with a teacher */
#define PS_WORLD_SCRIPT   6u            /* a world whose rules come with the experiment (picospinn/wscript.h) */
#define PS_WORLD_LIVE     7u            /* a real world: inputs from the NIB, outputs to its actuators (docs/24) */
#define PS_WORLD_EPISODE  255u          /* (a row's type: an episode ended) */
#define PS_WORLD_MAX_OUT  PS_EXP_WORLD_OUT
#define PS_WORLD_LAT_IN_MIN 2u          /* spikes for step T leave the controller at the edge of step T - 1 */
#define PS_WORLD_HIST     8u            /* states a world remembers, so lat_in is at most 7 */
#define PS_WORLD_STATE    8u            /* numbers in a world's state */
#define PS_WORLD_REWARD_AFTER PS_TRIALS_REWARD_AFTER    /* steps from the one an episode ends at to its reward */

/* How an episode ended. */
enum { PS_EP_GOOD = 1, PS_EP_BAD = 2, PS_EP_TIME = 3 };

/* What a world shows of itself at one step: its state, or nothing (between episodes). */
typedef struct { int32_t s[PS_WORLD_STATE]; bool dark; } ps_world_snap_t;

typedef struct {
    uint8_t  type;                      /* PS_WORLD_* */
    uint8_t  lat_in, lat_out, nout;
    uint32_t out[PS_WORLD_MAX_OUT];     /* the output populations: x | y << 8 | pop << 16 */
    uint32_t steps;                     /* steps of the world done */
    bool     failed;                    /* it has ended by itself (the pole fell, with no episodes) */
    const uint32_t *blob;               /* the experiment (for a world that reads its DATA) */
    uint32_t seed, enc_seed;
    /* episodes (a WORLD record): the one in hand, the step it began at, the step the next begins at */
    bool     episodes;
    uint32_t episode, ep_start, rest_until, pause, cap;
    int32_t  good, bad;                 /* rewards, Q16.16 */
    uint32_t n_good, n_bad;
    /* a reward for each side: every side_every steps, side_gain x how much more output 1 should do */
    uint32_t side_every; int32_t side_gain;
    /* the state now, and as it was before each of the last steps */
    int32_t  st[PS_WORLD_STATE];
    ps_world_snap_t hist[PS_WORLD_HIST];
    ps_cp_decoder_t dec;                /* the outputs' spikes, smoothed */
    uint32_t p[8];                      /* the kind's own numbers */
    /* the cart-pole */
    uint8_t  scheme;
    uint32_t rate;
    int32_t  fmax;
    /* trials */
    ps_trials_t tr;
    /* pictures: the one a showing has, kept so that it is found once and not once for each pixel */
    struct { bool known; uint32_t showing, picture, label, bits[8]; } pic;
} ps_world_t;

/* A row a world gives for the record. What v holds depends on the world:
 *   cart-pole  step = T; v = x, x-dot, theta, theta-dot (Q8.24), force (Q8.24)       "@cp T x xd th thd F"
 *   trials     step = the step its reward is applied at; v = trial, cue, choice (0 none, 1 A, 2 B),
 *              value (Q16.16)                                                        "@tr trial cue A|B|- value step"
 *   episode    step = T, its last step; v = number, length, how it ended (PS_EP_*)   "@ep n length how T"
 *   the others step = T; v = the kind's state (worlds.c)                             "@wd T kind v0 .. v6" */
typedef struct { uint8_t type; uint32_t step; int32_t v[7]; } ps_world_row_t;

/* What a world has to say after a step. */
typedef struct {
    bool has_row; ps_world_row_t row;
    bool has_episode; ps_world_row_t episode;
    bool has_reward; uint32_t reward_step; int32_t reward_value;     /* for every node, at that step (Q16.16) */
    bool has_side; uint32_t side_step; int32_t side_value[2];        /* for the node output 0 is on, and output 1 */
    bool ended;                                                      /* no more steps: it failed */
} ps_world_said_t;

/* The name of a kind of world ("cart-pole", "trials", ...), or 0 if this code does not know it. */
const char *ps_world_name(uint8_t type);
/* The word its lines begin with after '@': "cp", "tr", "wd" ("@w" is a node's weight samples). */
const char *ps_world_tag(uint8_t type);

/* Start the world of an experiment (its WORLD record, or else its ENV record). False if it has
 * none or its kind is not known. The experiment must stay where it is while the world runs. */
bool ps_world_init(ps_world_t *w, const uint32_t *blob);

/* Whether neuron i of external population x fires at step T. Steps of the world up to
 * T - lat_in must have been done. */
bool ps_world_fires(ps_world_t *w, uint32_t T, const ps_ext_pop_t *x, uint8_t i);

/* Step T of the world; call for every T in order, from 0. counts[k] is the number of spikes of
 * output population k at step T - lat_out (not looked at while T < lat_out). */
void ps_world_step(ps_world_t *w, uint32_t T, const uint32_t *counts, ps_world_said_t *said);

/* A row as its line of text, without the line end; and back. */
int  ps_world_print(const ps_world_row_t *r, char *buf, size_t n);
bool ps_world_parse(const char *line, ps_world_row_t *r);

/* ---- the kinds in worlds.c, as world.c calls them ---- */
/* Begin episode w->episode (after one that ended `how`, 0 for the first). */
void ps_kind_begin(ps_world_t *w, int how);
/* One step; counts as ps_world_step. Returns how the episode ended at this step, or 0. May fill a row. */
int  ps_kind_step(ps_world_t *w, uint32_t T, bool have, const uint32_t *counts, ps_world_said_t *said);
/* The firing probability (x 65536) of neuron i of external population x, seeing `seen`. */
uint32_t ps_kind_rate(ps_world_t *w, const ps_world_snap_t *seen, uint32_t T, const ps_ext_pop_t *x, uint8_t i);
/* Which side should be doing more, Q16.16 in -1 .. 1: above 0, output 1 (the bug's right motor
 * when the light is to its left, the paddle's "right" when the ball is to its right). */
int32_t ps_kind_lean(const ps_world_t *w);
/* (shared with the scripted worlds, picospinn/wscript.h) the sine and cosine of an angle (a whole turn: 2^32),
 * Q16.16; and the rate of a neuron tuned to a place: full there, none a spacing and a half away (neuron i of n
 * tuned to i / (n - 1) of the way along 0 .. 1) */
void ps_turn_sincos(uint32_t a, int32_t *sn, int32_t *cs);
uint32_t ps_tuned(uint32_t rate, int32_t v, uint8_t i, uint8_t n);
/* A scripted world (picospinn/wscript.h) keeps, in the words a kind has for its own numbers: p[0..2] its WORLD
 * record's kind words, p[3] where its first SCRIPT record is in the experiment (words from its start); and in
 * fmax the lean its last step said. Found again from the experiment by ps_world_init. */

#ifdef __cplusplus
}
#endif
#endif
