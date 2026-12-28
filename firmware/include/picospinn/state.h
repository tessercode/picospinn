/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * A node's run state, saved and restored exactly (a large host: a torus saved when its processor shuts down and
 * restored when it is back, so that the run goes on as if it had never stopped).
 *
 * What a node built from an experiment holds of a run is what this writes: for each population its
 * voltages, u, refractory counters, the input its ring holds for the steps to come, its spike count and
 * adapt_until (a stop moves it); for each projection that learns its weights, traces, eligibilities, the
 * sources due in its ring, its lazy rows' history and its rewiring store, and the numbers that go with
 * them (until, a reward waiting, the learning step); and the net's counters. Nothing else in a node
 * changes as it runs: its spikes and connectivity are hashes of their coordinates (no generator to save).
 *
 * The state is written array by array, in a fixed order, not as the node's memory: rings are written by
 * step (the rows of steps now .. now + slots - 1), so a node whose rings a live load lengthened restores
 * into one built from the same experiment in one go, and the other way round, as long as the rings it
 * restores into are long enough for what is due. A node is saved between two steps: `now` is the next
 * step to run. Grouped held synapses (ps_net_hold) are settled into the rings first (so a node saved runs
 * without its holds' speed until its caller holds again); a net restored into holds none (the caller holds
 * again, ps_net_hold, if it will). Every count and index read back is checked against the node (and a world's
 * fixed fields against the world it goes into), so a damaged state is refused, not trusted.
 *
 * Words: [PS_STATE_MAGIC] [PS_STATE_VERSION] [x | y << 8] [now] [npops | nplast << 8 | silenced << 16] [the
 * net's counters, 6] then each population, then each projection that learns, as state.c writes them. A
 * restore checks every size against the node it restores into and changes nothing if one differs.
 *
 * Steps: `now` is the ring step t (the next ps_net_step_at t); a projection's until and a population's
 * adapt_until are compared with the experiment's step r. They are the same in psim and the large profile; a node that
 * steps with t != r (the tile's exp_main.c) saves and restores at its t, its untils as they are in r.
 *
 * A world is saved as its struct's bytes (but for its experiment pointer): a state restores into the same build
 * of the code (a native psim into a native psim, a large host into a large host), not across builds whose struct layout
 * differs (wasm, a 32-bit node): one of another size is refused.
 */
#ifndef PICOSPINN_STATE_H
#define PICOSPINN_STATE_H

#include <stdbool.h>
#include <stdint.h>
#include "picospinn/net.h"
#include "picospinn/experiment.h"
#include "picospinn/world.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PS_STATE_MAGIC   0x54535350u    /* "PSST" */
#define PS_STATE_VERSION 1u
#define PS_STATE_WORLD   0x44575350u    /* "PSWD": a world's state */

/* Where words are written: w[0 .. cap); n counts them all, so a writer too small says how many it needed. */
typedef struct { uint32_t *w; uint32_t cap, n; } ps_state_out_t;
static inline bool ps_state_fits(const ps_state_out_t *o) { return o->n <= o->cap; }

typedef enum {
    PS_STATE_OK = 0,
    PS_STATE_ERR_SHORT,        /* the words end too soon */
    PS_STATE_ERR_FORMAT,       /* not a node state, or another version */
    PS_STATE_ERR_NODE,         /* saved for another node, or another step */
    PS_STATE_ERR_SHAPE,        /* its populations or projections are not this node's (another experiment) */
    PS_STATE_ERR_RING,         /* input is due later than this node's rings reach */
} ps_state_status_t;
const char *ps_state_status_str(ps_state_status_t s);

/* Write node `net` / `local` at the start of step now (between steps). Settles held synapses first
 * (ps_net_settle: the same values, in the rings); lazy rows are written as they are, with their history,
 * so what the node computes from here on is unchanged. */
void ps_state_save_node(ps_net_t *net, ps_exp_local_t *local, uint32_t now, ps_state_out_t *out);
/* Read a node's state (n words from w; *used: how many it took) into net / local, built from the same
 * experiment (and its stages, if it grew) and not yet stepped, or stepped: everything it holds of a run is
 * replaced. Changes nothing unless it returns PS_STATE_OK. */
ps_state_status_t ps_state_restore_node(ps_net_t *net, ps_exp_local_t *local, uint32_t now,
                                        const uint32_t *w, uint32_t n, uint32_t *used);

/* The same checks alone, writing nothing (a caller restoring many nodes checks them all first). */
ps_state_status_t ps_state_check_node(ps_net_t *net, ps_exp_local_t *local, uint32_t now,
                                      const uint32_t *w, uint32_t n, uint32_t *used);

/* A world's state (the built-in environment the experiment's controller runs: cart-pole, trials, ...),
 * between steps. Its experiment pointer is the restoring side's. */
void ps_state_save_world(const ps_world_t *wd, ps_state_out_t *out);
ps_state_status_t ps_state_restore_world(ps_world_t *wd, const uint32_t *w, uint32_t n, uint32_t *used);

#ifdef __cplusplus
}
#endif
#endif
