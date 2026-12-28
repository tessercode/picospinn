/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Router: multicast key/mask table, route cache, default routing,
 * computed P2P routing (SPEC.md §4.3, docs/02 §5.2–5.4).
 *
 * Multicast semantics are SpiNNaker's: an entry matches when
 * (key ^ entry.key) & entry.mask == 0; the LOWEST-INDEX match wins.
 *
 * Fast path:
 *   1. direct-mapped route cache (hit ~ a handful of cycles)
 *   2. on a miss, a bucketed table: entries whose mask covers the full
 *      x/y field live in a bucket chosen by those bits; entries with any
 *      don't-care in x/y live on a wildcard list. A lookup scans one
 *      bucket and the wildcard list and keeps the lowest original index,
 *      so results are identical to a linear first-match scan.
 *
 * All storage is caller-provided and static; no malloc. Portable C.
 */
#ifndef PICOSPINN_ROUTER_H
#define PICOSPINN_ROUTER_H

#include <stdbool.h>
#include <stdint.h>
#include "picospinn/coords.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Entries a node's table holds. A node needs at most two for each population of the torus that has a
 * projection (ps_exp_build_routes: two where a route ties, as it does at distance 2 across a side of 4). The
 * tile's firmware sets 512 (firmware/CMakeLists.txt): a 4 x 4 torus can ask 320 at most (16 nodes x 9
 * populations x 2, and 16 external x 2), and no torus of up to 26 nodes can ask more than 512. That saves a
 * node 8 KiB; a node that an experiment asks more of refuses it (PS_EXP_ERR_TOO_MANY). */
#ifndef PS_RT_MAX_ENTRIES
#define PS_RT_MAX_ENTRIES 1024u
#endif
#define PS_RT_BUCKET_BITS 6u                       /* 64 buckets */
#define PS_RT_NUM_BUCKETS (1u << PS_RT_BUCKET_BITS)
#define PS_RT_CACHE_BITS  10u                      /* 1024 slots */
#define PS_RT_CACHE_SLOTS (1u << PS_RT_CACHE_BITS)

typedef struct {
    uint32_t key;
    uint32_t mask;
    uint8_t  route;   /* output vector, PS_OUT_* bits */
} ps_rt_entry_t;

typedef struct {
    uint32_t key;
    uint8_t  route;
    uint8_t  flags;   /* PS_RTC_VALID | PS_RTC_NOMATCH */
} ps_rt_cache_slot_t;
#define PS_RTC_VALID   0x1u
#define PS_RTC_NOMATCH 0x2u

typedef struct {
    ps_rt_entry_t entries[PS_RT_MAX_ENTRIES];
    uint16_t      n_entries;
    /* bucketed index, built by ps_rt_compile() */
    uint16_t      order[PS_RT_MAX_ENTRIES];        /* entry indices grouped by bucket, ascending */
    uint16_t      bucket_start[PS_RT_NUM_BUCKETS + 1];
    uint16_t      wild[PS_RT_MAX_ENTRIES];         /* wildcard entry indices, ascending */
    uint16_t      n_wild;
    ps_rt_cache_slot_t cache[PS_RT_CACHE_SLOTS];
    /* statistics */
    uint32_t      cache_hits, cache_misses;
} ps_router_t;

typedef struct {
    ps_coord_t here;
    ps_dims_t  dims;
} ps_node_t;

/* Reset to an empty table and empty cache. */
void ps_rt_init(ps_router_t *r);
/* Append an entry; returns false when full. Call ps_rt_compile() afterwards. */
bool ps_rt_add(ps_router_t *r, uint32_t key, uint32_t mask, uint8_t route);
/* Build the bucket index and invalidate the cache. */
void ps_rt_compile(ps_router_t *r);
void ps_rt_cache_invalidate(ps_router_t *r);

/* Reference semantics: linear first-match. Returns true and sets *route on a match. */
bool ps_rt_lookup_linear(const ps_router_t *r, uint32_t key, uint8_t *route);
/* Bucketed lookup (no cache). Same result as ps_rt_lookup_linear. */
bool ps_rt_lookup_bucketed(const ps_router_t *r, uint32_t key, uint8_t *route);
/* Cache miss path: bucketed table lookup, then fill the cache slot. */
bool ps_rt_lookup_miss(ps_router_t *r, uint32_t key, uint8_t *route);

static inline unsigned ps_rt_cache_slot(uint32_t key) {
    return (unsigned)((key * 2654435761u) >> (32u - PS_RT_CACHE_BITS));
}

/* Cached lookup: an inlined cache probe, falling back to ps_rt_lookup_miss().
 * Define PS_RT_NO_STATS to drop the hit/miss counters from the hot path. */
static inline bool ps_rt_lookup(ps_router_t *r, uint32_t key, uint8_t *route) {
    const ps_rt_cache_slot_t *s = &r->cache[ps_rt_cache_slot(key)];
    if (s->key == key && (s->flags & PS_RTC_VALID)) {
#ifndef PS_RT_NO_STATS
        r->cache_hits++;
#endif
        *route = s->route;
        return (s->flags & PS_RTC_NOMATCH) == 0;
    }
    return ps_rt_lookup_miss(r, key, route);
}

/* Full multicast routing decision for one packet.
 *   arrived: port the packet came in on, or PS_PORT_LOCAL if this node sourced it.
 * Returns the output vector. Unmatched packets are default-routed straight
 * through (out the port opposite `arrived`). Unmatched locally-sourced
 * packets may not be default-routed: they return 0 and the caller counts
 * them as dropped. */
uint8_t ps_route_mc(ps_router_t *r, uint32_t key, uint8_t arrived);

/* P2P: computed XY routing on the destination coordinate in the key.
 * Local delivery goes to the monitor core. */
uint8_t ps_route_p2p(const ps_node_t *n, uint32_t key);
/* The same, through working links only (bit p of `up` set when port p is up): ps_xy_next_port_up. */
uint8_t ps_route_p2p_up(const ps_node_t *n, uint32_t key, uint8_t up);

/* NN: always to the local monitor core (the link it arrived on is the context). */
static inline uint8_t ps_route_nn(void) { return PS_OUT_MONITOR; }

#ifdef __cplusplus
}
#endif
#endif
