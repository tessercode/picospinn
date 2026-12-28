/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Synfire ring (Phase 1 test network 1). Each node holds one population of n
 * LIF neurons. Population k projects all-to-all onto population k+1 around a
 * ring through every node, with a synaptic delay. A single stimulus starts a
 * volley that circulates forever; each hop takes delay + 1 steps (one step to
 * arrive, then the delay).
 *
 * Ring order is a snake through the torus: row 0 left to right, row 1 right to
 * left, ... On a 2x2: (0,0) -> (1,0) -> (1,1) -> (0,1) -> (0,0).
 * Routing entries are built on every node: each population's spikes are routed
 * only to the next node in the ring.
 *
 * Arrival spread: a volley is n packets on one link. At ~14.6 k packets/s, 32
 * spikes take ~2.2 ms, so they arrive over ~3 steps. The first step's share
 * (>= 10 spikes) fires the whole population; later arrivals land while it is
 * refractory or are too few to fire it again. tests/test_neuro.c checks spreads
 * of up to 6 steps (with fewer than 10 spikes in the first step a hop takes a
 * step longer, but the volley survives with a constant lap). The 5-step
 * refractory period is margin; the tests also pass with 2.
 */
#ifndef PICOSPINN_SYNFIRE_H
#define PICOSPINN_SYNFIRE_H

#include <stdint.h>
#include "picospinn/net.h"
#include "picospinn/router.h"
#include "picospinn/coords.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t n;          /* neurons per population */
    ps_q16_t weight;     /* per synapse */
    uint16_t delay;      /* steps */
    uint8_t  pop_id;     /* key population field */
} ps_synfire_cfg_t;

/* Defaults: 32 neurons, weight 0.1 (threshold 1.0, so >= 10 coincident inputs
 * are needed), 125-step delay: a 4-node lap of 4 x 126 = 504 ms. */
ps_synfire_cfg_t ps_synfire_defaults(void);
ps_lif_params_t ps_synfire_lif(void);

/* Ring position of a node, and the node at a ring position. */
unsigned   ps_synfire_pos(ps_coord_t c, ps_dims_t d);
ps_coord_t ps_synfire_at(unsigned pos, ps_dims_t d);

/* Neural side (the neural core): initialise `pop` and add it, plus the
 * projection from the previous node's population, to `net`. */
/* pop's state goes in mem: PS_SYNFIRE_BYTES(cfg->n) bytes, 4-byte aligned, is always enough. */
#define PS_SYNFIRE_BYTES(n) PS_POP_BYTES(n, PS_DELAY_SLOTS)
bool ps_synfire_build_net(ps_net_t *net, ps_pop_t *pop, void *mem, uint32_t bytes,
                          ps_coord_t here, ps_dims_t d, const ps_synfire_cfg_t *cfg);
/* Routing side (the router core): add this node's entries for every source in
 * the ring. Returns the number added; call ps_rt_compile() afterwards. */
unsigned ps_synfire_build_routes(ps_router_t *rt, ps_coord_t here, ps_dims_t d, const ps_synfire_cfg_t *cfg);
/* Make every neuron of `pop` fire at step `now`. */
void ps_synfire_stimulus(ps_pop_t *pop, uint32_t now);

#ifdef __cplusplus
}
#endif
#endif
