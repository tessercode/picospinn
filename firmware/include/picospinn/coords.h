/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Torus coordinates, ports, XY routing and coordinate discovery.
 * Portable C; unit-tested on the host.
 */
#ifndef PICOSPINN_COORDS_H
#define PICOSPINN_COORDS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { PS_N = 0, PS_S = 1, PS_E = 2, PS_W = 3, PS_H = 4 } ps_port_t;
#define PS_NUM_MESH_PORTS 4
#define PS_PORT_LOCAL 0xFFu   /* "deliver here" result of XY routing */

/* Output-vector bits (SPEC.md §4.3). */
#define PS_OUT_N       (1u << PS_N)
#define PS_OUT_S       (1u << PS_S)
#define PS_OUT_E       (1u << PS_E)
#define PS_OUT_W       (1u << PS_W)
#define PS_OUT_H       (1u << PS_H)
#define PS_OUT_NEURAL  (1u << 5)  /* core 0: neural model      */
#define PS_OUT_MONITOR (1u << 6)  /* core 1: router / monitor  */

typedef struct { uint8_t x, y; } ps_coord_t;
typedef struct { uint8_t w, h; } ps_dims_t;   /* 1..64 each */

static inline ps_port_t ps_opposite(ps_port_t p) {
    switch (p) {
    case PS_N: return PS_S;
    case PS_S: return PS_N;
    case PS_E: return PS_W;
    case PS_W: return PS_E;
    default:   return p;
    }
}

static inline bool ps_coord_eq(ps_coord_t a, ps_coord_t b) { return a.x == b.x && a.y == b.y; }

/* Neighbour across a mesh port, with torus wrap. */
ps_coord_t ps_neighbor(ps_coord_t c, ps_port_t port, ps_dims_t d);

/* Dimension-order (X then Y) routing on a torus.
 * Returns the output port, or PS_PORT_LOCAL when c == dst.
 * Shortest direction with wrap; on an even ring a tie (distance exactly
 * w/2) always goes + (East / North), so routes are deterministic. */
uint8_t ps_xy_next_port(ps_coord_t here, ps_coord_t dst, ps_dims_t d);
/* The same, with the tie broken the other way (West / South) when minus is set.
 * A path that starts a tie one way stays shortest that way at every later node. */
uint8_t ps_xy_next_port_tie(ps_coord_t here, ps_coord_t dst, ps_dims_t d, bool minus);
/* The same, through working links only (`up`: bit p set when port p is up). The XY choice when its port is
 * up; otherwise the other way round an even ring at a tie, then a step in the other dimension. Every
 * candidate is on a shortest path, so a packet only ever gets closer to its destination and cannot circle.
 * When no shortest-path port is up, the XY choice (whoever sends on it drops the packet). */
uint8_t ps_xy_next_port_up(ps_coord_t here, ps_coord_t dst, ps_dims_t d, uint8_t up);

/* Minimal hop count between two nodes on the torus. */
unsigned ps_torus_distance(ps_coord_t a, ps_coord_t b, ps_dims_t d);

/* Coordinate discovery (docs/02 §4.1): a node that hears its neighbour's
 * coordinate on local port `arrived` is at that neighbour's opposite side. */
static inline ps_coord_t ps_coord_from_neighbor(ps_coord_t neighbor, ps_port_t arrived, ps_dims_t d) {
    return ps_neighbor(neighbor, ps_opposite(arrived), d);
}

#ifdef __cplusplus
}
#endif
#endif
