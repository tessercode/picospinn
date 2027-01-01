/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * psim as a library: run an experiment blob on the host, exactly as the torus runs it.
 *
 * Every node is simulated with the same portable code the firmware runs (see
 * tests/psim.c for the command-line program built on this). A simulation is stepped a
 * chunk at a time, and what it produced is drained after each chunk, so a caller can
 * plot a run while it is going.
 *
 *   psim_t *s = psim_create(blob, nwords, PSIM_REC_SPIKES, 0, &err);
 *   while (psim_step(s, 100)) { n = psim_drain_spikes(s, buf, cap); ... }
 *   psim_finish(s); psim_stats(s, &st); psim_destroy(s);
 *
 * Simulations are independent of each other, except that only one at a time may use
 * PSIM_CTRL_ENV (the controller's env.c keeps its state in file-scope variables).
 */
#ifndef PICOSPINN_PSIM_H
#define PICOSPINN_PSIM_H
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct psim psim_t;

/* flags for psim_create */
#define PSIM_REC_SPIKES 1u      /* keep spikes for psim_drain_spikes */
#define PSIM_REC_VOLTS  2u      /* keep probe voltages for psim_drain_volts */
#define PSIM_REC_TRAJ   4u      /* keep the cart-pole state for psim_drain_traj */
#define PSIM_CTRL_ENV   8u      /* run the environment with the tile controller's own code */
#define PSIM_REC_WEIGHTS 16u    /* keep the weight probes' samples for psim_drain_weights */
#define PSIM_REC_TRIALS 32u      /* keep how each trial ended (a trials environment) for psim_drain_trials */
#define PSIM_REC_WORLD  128u     /* keep what a world says of itself (its rows, and each episode's end) for psim_drain_world */
#define PSIM_SYN_POOL   64u      /* every node keeps its learning weights out of its neuron memory, as a node with PSRAM does (a first place
                                  * of a tile node's size, then a pool for what does not fit):
                                  * the results must not differ */

typedef enum {
    PSIM_OK = 0,
    PSIM_ERR_BLOB,              /* ps_exp_check refused the blob */
    PSIM_ERR_TOO_LARGE,         /* more nodes than the simulator handles */
    PSIM_ERR_MEMORY,
    PSIM_ERR_BUILD,             /* a node could not build its part of the network */
    PSIM_ERR_ROUTES,            /* a node's routing table is full */
    PSIM_ERR_NO_ENV,            /* PSIM_CTRL_ENV without an ENV record */
    PSIM_ERR_ENV_LOAD,          /* the controller's code refused the blob */
    PSIM_ERR_BUSY,              /* another simulation is using PSIM_CTRL_ENV */
    PSIM_ERR_GROW               /* psim_extend: the larger blob does more than add */
} psim_status_t;

typedef struct {
    psim_status_t status;
    char message[96];           /* what a person should read, without a newline */
} psim_error_t;

/* One spike: pop has bit 7 set for an external population, as in the CSV files. */
typedef struct { uint32_t step; uint8_t x, y, pop, pad; uint16_t neuron; uint16_t pad2; } psim_spike_t;
/* One probed membrane voltage after a step, Q16.16. */
typedef struct { uint32_t step; uint8_t x, y, pop, pad; uint16_t neuron; uint16_t pad2; int32_t v; } psim_volt_t;
/* One weight probe's sample after a step: synapse pre -> post of the blob's proj-th projection
 * that learns (counted from 0), whose target is population pop at (x, y). g: 0 .. 32768 = the
 * projection's whole weight. */
typedef struct { uint32_t step; uint8_t x, y, pop, pad; uint16_t proj, pre, post, g; } psim_weight_t;
/* A projection that learns. Its weights are g[source * tgt_n + target], or for one-to-one
 * (dense 0) g[source]; 65535 where there is no synapse. */
typedef struct { uint8_t x, y, pop, dense; uint16_t src_n, tgt_n; uint32_t nsyn; } psim_plastic_t;
/* How one trial of a trials environment ended (picospinn/trials.h): its number, the step of its cue,
 * the choice (0 none, 1 A, 2 B), the reward given (Q16.16; 0: none) and the step it is applied at. */
typedef struct { uint32_t trial, cue, step; int32_t value; uint8_t choice, pad[3]; } psim_trial_t;
/* The cart-pole state before a step and the force applied in it, all Q8.24. */
typedef struct { uint32_t step; int32_t x, x_dot, theta, theta_dot, force; } psim_cp_row_t;
/* A row of a world other than the cart-pole or trials (picospinn/world.h): its kind, or 255 for
 * the end of an episode (v = number, length, how it ended: 1 well, 2 badly, 3 out of time; reward). */
typedef struct { uint32_t type, step; int32_t v[7]; } psim_world_row_t;

typedef struct {
    uint32_t exp_id;
    uint8_t  w, h;
    uint32_t steps;             /* steps run; fewer than asked for if the environment ended */
    uint32_t pops;              /* populations in the whole network, for psim_pop_stats */
    uint64_t spikes;            /* from local populations */
    double   fano;              /* variance over mean of the network's spike count per 5 steps */
    uint8_t  busiest_x, busiest_y, busiest_port;    /* port: 0 N, 1 S, 2 E, 3 W */
    uint64_t busiest_packets;
    uint32_t late, unmatched;
    uint8_t  has_env;           /* the built-in cart-pole loop ran */
    uint8_t  cp_failed;
    uint32_t cp_steps;
    int32_t  cp_x, cp_theta;    /* final state, Q8.24 */
    uint8_t  ctrl_env;          /* PSIM_CTRL_ENV was used */
    uint8_t  ctrl_ended;        /* the controller's code ended the run */
    uint32_t ctrl_rows;         /* trajectory rows the controller's code produced */
} psim_stats_t;

typedef struct {
    uint8_t  x, y, pop_id;
    uint16_t n;                 /* neurons */
    uint64_t spikes;
    uint32_t cv_n;              /* neurons with at least three intervals */
    double   cv;                /* mean coefficient of variation of their intervals; 0 if cv_n is 0 */
} psim_pop_stats_t;

/* blob: the experiment as nwords words (copied). env_steps: with PSIM_CTRL_ENV, the run length
 * given to the controller's code (its "!env start 0 STEPS"); otherwise unused.
 * Returns NULL and fills *err (if not NULL) on failure. */
psim_t *psim_create(const uint32_t *blob, uint32_t nwords, uint32_t flags, uint32_t env_steps, psim_error_t *err);
void    psim_destroy(psim_t *s);

/* Grow the simulation, before its next step, by what a larger blob adds: populations, with what
 * reaches them, on nodes the running experiment leaves empty; and projections (with their learning
 * and weight probes) into populations running already (picospinn/experiment.h, ps_exp_grows and
 * ps_exp_node_grows). New nodes are built from it as psim_create builds a node; nodes in use get
 * the projections added (ps_exp_extend_net); every node's routes are made anew from it, and from
 * then on it is the simulation's blob. Nothing that is running changes: a node in use keeps all it
 * had, and its state. A projection carries from the next step: the spikes of the step before were
 * routed already, by the old routes, so they reach a new projection on a node only if an old one
 * there takes the same source. A projection that learns, added to a running population, learns from
 * its arrival: its traces start empty, whatever its target did before. One longer than its running
 * target's ring makes the ring longer (ps_exp_extend_net). Refused with PSIM_ERR_GROW (more than
 * adding) or PSIM_ERR_BUILD (a node that cannot take what is added: memory, a longer ring included,
 * or how many). Not with PSIM_CTRL_ENV. Returns 0, or -1
 * with *err filled (the simulation is then as it was). */
int psim_extend(psim_t *s, const uint32_t *blob, uint32_t nwords, psim_error_t *err);

/* Shrink the simulation, before its next step, by what a smaller blob takes away: whole nodes (the
 * node emptied: it holds nothing, and takes in nothing of what was on its way to it), and
 * projections into running populations, with their learning and weight probes (picospinn/
 * experiment.h, ps_exp_shrinks and ps_exp_node_shrinks). What stays keeps its state. What a static
 * projection taken away had on its way (in its target's ring) still lands; what one that learns had
 * (in its own ring) goes with it. An emptied node's counts (late, unmatched, ...) stay in the totals. Routes are made anew from it,
 * and from then on it is the simulation's blob. Every node is checked before any is changed, so a
 * refusal (PSIM_ERR_GROW: more than taking away; PSIM_ERR_ROUTES) leaves the simulation as it was.
 * Not with PSIM_CTRL_ENV. Returns 0, or -1 with *err filled. */
int psim_shrink(psim_t *s, const uint32_t *blob, uint32_t nwords, psim_error_t *err);

/* Spikes to put into the network: rows as in the CSV (pop | 128 for an external population).
 * Rows outside the torus are dropped. Replaces any earlier list. Returns 0, or -1 if out of memory. */
int psim_set_inject(psim_t *s, const psim_spike_t *rows, size_t n);

/* Stop learning and/or adaptation (what: PSIM_STOP_LEARNING 1, PSIM_STOP_ADAPT 2, the same bits as
 * net.h's PS_STOP_*) on every node from step `step` on, which must be no earlier than the next step to
 * run (the steps run so far learned as they did). What is loaded now then runs as the same blob with
 * every later `until` (a learning projection's, an adaptive population's adapt_until) lowered to
 * `step` would: a later psim_extend adds what its blob says, its own untils included (a stop is not
 * kept for what comes after; a host that wants it there lowers the grown blob's untils, or calls
 * psim_stop again). Returns 0, or -1 for a step already run or an unknown bit in what (nothing changed). */
#define PSIM_STOP_LEARNING 1u
#define PSIM_STOP_ADAPT    2u
int psim_stop(psim_t *s, uint32_t step, uint32_t what);

/* Run up to nsteps more steps. Returns how many ran: fewer once the environment has ended
 * (the pole fell, or the controller's code finished), and 0 from then on. */
uint32_t psim_step(psim_t *s, uint32_t nsteps);

/* The run saved between two steps, exactly (picospinn/state.h): every node's state, the world's, and what the
 * simulation keeps of the run (spikes on their way to the next step, rewards still due, the world's view of its
 * outputs, the statistics). Writes at most cap words to w and returns how many it needs (call with cap 0 to
 * size it); 0 if it cannot be saved (the controller's code is attached). The input table (psim_set_inject) and
 * the record queues are the caller's, not saved. Its size is the network's state plus a word for every step run
 * so far (the statistics' spikes per step, which psim_stats reads back): a long run's save is larger. */
uint32_t psim_save(psim_t *s, uint32_t *w, uint32_t cap);
/* Into a simulation of the same experiment (psim_create from the same blob, grown or shrunk the same way, or
 * built from the final blob in one go), stepped or not: it then goes on from the saved step as the saved one
 * would have. Everything is checked first (and the room it needs made: only its buffers may have grown); on -1
 * (err says why) nothing of the run changed. */
int psim_restore(psim_t *s, const uint32_t *w, uint32_t n, psim_error_t *err);
/* After the last psim_step: lets the controller's code take its last plant steps. Call once. */
void psim_finish(psim_t *s);
int  psim_ended(const psim_t *s);

/* Copy out and remove up to cap records, oldest first. Returns how many. */
size_t psim_drain_spikes(psim_t *s, psim_spike_t *out, size_t cap);
size_t psim_drain_volts(psim_t *s, psim_volt_t *out, size_t cap);
size_t psim_drain_traj(psim_t *s, psim_cp_row_t *out, size_t cap);
size_t psim_drain_weights(psim_t *s, psim_weight_t *out, size_t cap);
size_t psim_drain_trials(psim_t *s, psim_trial_t *out, size_t cap);
size_t psim_drain_world(psim_t *s, psim_world_row_t *out, size_t cap);
/* How many projections learn; and the index-th (in the blob's order). Returns 0, or -1. */
uint32_t psim_plastic_count(const psim_t *s);
int  psim_plastic_info(const psim_t *s, uint32_t index, psim_plastic_t *out);
/* Its weights as they are now (after the last step run): up to cap values. Returns how many. */
size_t psim_weights(const psim_t *s, uint32_t index, uint16_t *out, size_t cap);

void psim_stats(const psim_t *s, psim_stats_t *out);
/* Population index 0..pops-1, in node order and then the node's own order. Returns 0, or -1. */
int  psim_pop_stats(const psim_t *s, uint32_t index, psim_pop_stats_t *out);
/* Population index's (as psim_pop_stats counts them) threshold offsets u, one a neuron, as the raw words its
 * model keeps (ALIF Q16.16, homeostatic Q8.24): at most cap of them, returning how many; 0 for a population
 * whose model does not adapt; -1 for no such index. What a THETA record (experiment.h) starts a copy at; psload's
 * "u0" takes them in the model's units (raw / 65536, or raw / 2^24). */
int psim_thresholds(const psim_t *s, uint32_t index, int32_t *out, size_t cap);
/* With PSIM_CTRL_ENV: every line the controller's code prints (no line ending), e.g. a live
 * world's `@ev`, `@out` and `@outn` lines (docs/24 §7, docs/25). */
typedef void (*psim_log_fn)(const char *line, void *ctx);
void psim_set_ctrl_log(psim_t *s, psim_log_fn fn, void *ctx);
/* With PSIM_CTRL_ENV and a live world: one NIB event arriving now, between psim_step
 * calls (after step T has run, so it goes in at step T + 2). Returns 0, or -1. */
int  psim_nib_event(psim_t *s, uint8_t channel, uint16_t neuron);
/* With PSIM_CTRL_ENV: the controller's link to a NIB, as messages (docs/25 §4: a type and a payload). fn is given
 * each one the controller sends (OUT every step of a live world, WELCOME, RUN, ...); psim_nib_message hands the
 * controller one from the NIB, between psim_step calls (HELLO, EV, FAULT, STATE). Returns 0, or -1. */
typedef void (*psim_nib_fn)(uint8_t type, const uint8_t *payload, size_t n, void *ctx);
void psim_set_nib(psim_t *s, psim_nib_fn fn, void *ctx);
int  psim_nib_message(psim_t *s, uint8_t type, const uint8_t *payload, size_t n);
/* With PSIM_CTRL_ENV: the controller's `!env` status lines, to the log (psim_set_ctrl_log). */
void psim_ctrl_status(psim_t *s);
/* The controller's "cp end ..." line with PSIM_CTRL_ENV, once it has ended; otherwise "". */
const char *psim_ctrl_message(const psim_t *s);

#ifdef __cplusplus
}
#endif
#endif
