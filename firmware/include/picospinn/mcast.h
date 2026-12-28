/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Multicast routing tables computed on every node, with no host involved.
 *
 * Each source node's spikes reach a set of destination nodes over X-then-Y
 * shortest paths (the same paths as P2P routing). The union of those
 * paths is a tree rooted at the source: in the source row, nodes reached
 * going East and going West are disjoint, and every other node is reached
 * only down its own column. Each node therefore needs one key/mask entry
 * per source, whose output vector is the set of next hops it must copy to,
 * plus local delivery if it is a destination itself. Every node computes
 * its own entries from (source, its coordinate, dims, destination set),
 * so all tables agree without being distributed.
 *
 * Destination sets are bitmaps over node index i = x + y*w (up to 64 nodes).
 */
#ifndef PICOSPINN_MCAST_H
#define PICOSPINN_MCAST_H

#include <stdbool.h>
#include <stdint.h>
#include "picospinn/coords.h"
#include "picospinn/router.h"
#include "picospinn/profile.h"

#ifdef __cplusplus
extern "C" {
#endif

static inline unsigned ps_node_index(ps_coord_t c, ps_dims_t d) { return (unsigned)c.x + (unsigned)c.y * d.w; }
static inline ps_coord_t ps_node_coord(unsigned i, ps_dims_t d) {
    return (ps_coord_t){ (uint8_t)(i % d.w), (uint8_t)(i / d.w) };
}
/* A set of nodes, by index: up to PS_MAX_NODES (picospinn/profile.h). */
#define PS_NODESET_WORDS ((PS_MAX_NODES + 63u) / 64u)
typedef struct { uint64_t w[PS_NODESET_WORDS]; } ps_nodeset_t;
static inline void ps_nodeset_add(ps_nodeset_t *s, unsigned i) { s->w[i / 64u] |= 1ull << (i % 64u); }
static inline bool ps_nodeset_has(const ps_nodeset_t *s, unsigned i) { return (s->w[i / 64u] >> (i % 64u)) & 1u; }

static inline uint64_t ps_all_nodes(ps_dims_t d) {
    unsigned n = (unsigned)d.w * d.h;
    return n >= 64 ? ~0ull : ((1ull << n) - 1u);
}

/* If `here` lies on the XY path from src to dst, set *port to the next hop
 * from here (PS_PORT_LOCAL if here == dst) and return true. */
bool ps_xy_path_through(ps_coord_t src, ps_coord_t dst, ps_coord_t here, ps_dims_t d, uint8_t *port);

/* Output vector at `here` for spikes from `src` to the destinations in `dests`
 * (PS_OUT_* bits; PS_OUT_NEURAL if here is a destination). 0 if not on the tree. */
uint8_t ps_mcast_route(ps_coord_t src, ps_coord_t here, ps_dims_t d, uint64_t dests);
/* The same trees with ring ties broken the other way (ps_xy_next_port_tie). On a
 * torus with an even side, a destination exactly halfway round can be reached
 * either way; using both trees (even neurons one way, odd the other) spreads the
 * load over both links. On a 2x2 every neighbour is joined by two links. */
bool ps_xy_path_through_tie(ps_coord_t src, ps_coord_t dst, ps_coord_t here, ps_dims_t d, bool minus, uint8_t *port);
uint8_t ps_mcast_route_tie(ps_coord_t src, ps_coord_t here, ps_dims_t d, uint64_t dests, bool minus);
/* The same for any set of destinations (the 64-bit forms above see only nodes 0..63). */
uint8_t ps_mcast_route_set(ps_coord_t src, ps_coord_t here, ps_dims_t d, const ps_nodeset_t *dests, bool minus);

/* (Nodes 0..63 only: the router bench's helper.) Add this node's entries for every source in `sources`, each spiking to
 * `dests` from population `pop` on core 0 (key = ps_mc_key(src, 0, pop, *),
 * mask = PS_MC_POP_KEYMASK). Returns the number of entries added. Call
 * ps_rt_compile() afterwards. */
unsigned ps_mcast_build(ps_router_t *r, ps_coord_t here, ps_dims_t d,
                        uint64_t sources, uint64_t dests, uint8_t pop);

#ifdef __cplusplus
}
#endif
#endif
