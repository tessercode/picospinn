/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "picospinn/cold.h"
#include <string.h>
#include "picospinn/router.h"
#include "picospinn/keys.h"

static inline unsigned bucket_of_key(uint32_t key) {
    /* Fold the 12 coordinate bits (x:6, y:6) into PS_RT_BUCKET_BITS. */
    uint32_t xy = key >> PS_KEY_Y_SHIFT;                 /* 12 bits */
    return (unsigned)((xy ^ (xy >> PS_RT_BUCKET_BITS)) & (PS_RT_NUM_BUCKETS - 1u));
}

void ps_rt_cache_invalidate(ps_router_t *r) {
    memset(r->cache, 0, sizeof r->cache);
}

PS_COLD void ps_rt_init(ps_router_t *r) {
    r->n_entries = 0;
    r->n_wild = 0;
    memset(r->bucket_start, 0, sizeof r->bucket_start);
    ps_rt_cache_invalidate(r);
    r->cache_hits = r->cache_misses = 0;
}

PS_COLD bool ps_rt_add(ps_router_t *r, uint32_t key, uint32_t mask, uint8_t route) {
    if (r->n_entries >= PS_RT_MAX_ENTRIES) return false;
    ps_rt_entry_t *e = &r->entries[r->n_entries++];
    e->key = key & mask;   /* canonical: bits outside the mask are irrelevant */
    e->mask = mask;
    e->route = route;
    return true;
}

static inline bool is_bucketable(const ps_rt_entry_t *e) {
    return (e->mask & PS_KEY_COORD_MASK) == PS_KEY_COORD_MASK;
}

PS_COLD void ps_rt_compile(ps_router_t *r) {
    uint16_t count[PS_RT_NUM_BUCKETS];
    memset(count, 0, sizeof count);
    r->n_wild = 0;
    for (uint16_t i = 0; i < r->n_entries; i++) {
        const ps_rt_entry_t *e = &r->entries[i];
        if (is_bucketable(e)) count[bucket_of_key(e->key)]++;
        else r->wild[r->n_wild++] = i;           /* ascending by construction */
    }
    uint16_t pos = 0;
    for (unsigned b = 0; b < PS_RT_NUM_BUCKETS; b++) {
        r->bucket_start[b] = pos;
        pos = (uint16_t)(pos + count[b]);
    }
    r->bucket_start[PS_RT_NUM_BUCKETS] = pos;
    uint16_t fill[PS_RT_NUM_BUCKETS];
    memcpy(fill, r->bucket_start, sizeof fill);
    for (uint16_t i = 0; i < r->n_entries; i++) {   /* ascending -> each bucket sorted */
        const ps_rt_entry_t *e = &r->entries[i];
        if (is_bucketable(e)) r->order[fill[bucket_of_key(e->key)]++] = i;
    }
    ps_rt_cache_invalidate(r);
}

static inline bool entry_matches(const ps_rt_entry_t *e, uint32_t key) {
    return ((key ^ e->key) & e->mask) == 0;
}

bool ps_rt_lookup_linear(const ps_router_t *r, uint32_t key, uint8_t *route) {
    for (uint16_t i = 0; i < r->n_entries; i++) {
        if (entry_matches(&r->entries[i], key)) { *route = r->entries[i].route; return true; }
    }
    return false;
}

bool ps_rt_lookup_bucketed(const ps_router_t *r, uint32_t key, uint8_t *route) {
    unsigned b = bucket_of_key(key);
    uint32_t best = UINT32_MAX;
    for (uint16_t j = r->bucket_start[b]; j < r->bucket_start[b + 1]; j++) {
        uint16_t i = r->order[j];
        if (entry_matches(&r->entries[i], key)) { best = i; break; }   /* bucket is ascending */
    }
    for (uint16_t j = 0; j < r->n_wild; j++) {
        uint16_t i = r->wild[j];
        if (i >= best) break;                                           /* cannot beat the bucket hit */
        if (entry_matches(&r->entries[i], key)) { best = i; break; }
    }
    if (best == UINT32_MAX) return false;
    *route = r->entries[best].route;
    return true;
}

bool ps_rt_lookup_miss(ps_router_t *r, uint32_t key, uint8_t *route) {
#ifndef PS_RT_NO_STATS
    r->cache_misses++;
#endif
    ps_rt_cache_slot_t *s = &r->cache[ps_rt_cache_slot(key)];
    uint8_t rt = 0;
    bool hit = ps_rt_lookup_bucketed(r, key, &rt);
    s->key = key;
    s->route = rt;
    s->flags = (uint8_t)(PS_RTC_VALID | (hit ? 0u : PS_RTC_NOMATCH));
    *route = rt;
    return hit;
}

uint8_t ps_route_mc(ps_router_t *r, uint32_t key, uint8_t arrived) {
    uint8_t rt;
    if (ps_rt_lookup(r, key, &rt)) return rt;
    if (arrived == PS_PORT_LOCAL || arrived >= PS_NUM_MESH_PORTS) return 0;  /* no default route */
    return (uint8_t)(1u << ps_opposite((ps_port_t)arrived));
}

uint8_t ps_route_p2p(const ps_node_t *n, uint32_t key) {
    return ps_route_p2p_up(n, key, 0x0Fu);
}

uint8_t ps_route_p2p_up(const ps_node_t *n, uint32_t key, uint8_t up) {
    ps_coord_t dst = { ps_key_x(key), ps_key_y(key) };
    uint8_t p = ps_xy_next_port_up(n->here, dst, n->dims, up);
    return (p == PS_PORT_LOCAL) ? PS_OUT_MONITOR : (uint8_t)(1u << p);
}
