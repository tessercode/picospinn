/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * What a node tells the tile controller about itself, in a PS_FR_STATS frame on the side
 * channel: about once a second, at once when its state changes, and one last time with what
 * a run came to when the run ends (PS_NS_FINAL). The controller supervises a standalone run
 * with these and keeps its summary from them (src/controller/standalone.c).
 *
 * On the wire (integers little-endian): version (1), state, session, npops, exp_id (u32),
 * steps (u32), overruns (u16), busy_max (u16), late (u16), 0 (u16), then for each population
 * its number (u8), neurons (u16) and spikes so far (u32). The 16-bit counts stop at 65535.
 */
#ifndef PICOSPINN_NODESTATS_H
#define PICOSPINN_NODESTATS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PS_NS_VERSION 1u
#define PS_NS_MAX_POPS 3u                      /* a node's first 3 populations: it may hold more (PS_EXP_MAX_POPS_PER_NODE),
                                                * but its SRAM has no room for a longer report, so the controller's
                                                * spike counts (display, standalone summary) leave the rest out */
#define PS_NS_MAX_BYTES (20u + 7u * PS_NS_MAX_POPS)

enum {
    PS_NS_IDLE = 0,       /* no experiment loaded (or the built-in one) */
    PS_NS_LOADED = 1,     /* the experiment of `session` is loaded and not running */
    PS_NS_ARMED = 2,      /* waiting for its start step */
    PS_NS_RUNNING = 3,
    PS_NS_FINAL = 4,      /* the run has just ended: steps and spikes are what it came to */
};

typedef struct {
    uint8_t state, session, npops;
    uint32_t exp_id;
    uint32_t steps;                            /* steps run so far */
    uint32_t overruns, busy_max, late;         /* steps begun late; longest step, us; spikes that arrived late */
    struct { uint8_t id; uint16_t n; uint32_t spikes; } pop[PS_NS_MAX_POPS];
} ps_node_stats_t;

/* Encode into out (PS_NS_MAX_BYTES); returns the bytes written. */
size_t ps_node_stats_encode(const ps_node_stats_t *s, uint8_t *out);
/* Decode a frame's payload; false if it is not one this code understands. */
bool ps_node_stats_decode(const uint8_t *p, size_t n, ps_node_stats_t *out);

#ifdef __cplusplus
}
#endif
#endif
