/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "picospinn/cold.h"
#include "picospinn/mcast.h"
#include "picospinn/keys.h"

PS_COLD bool ps_xy_path_through(ps_coord_t src, ps_coord_t dst, ps_coord_t here, ps_dims_t d, uint8_t *port) {
    return ps_xy_path_through_tie(src, dst, here, d, false, port);
}

PS_COLD bool ps_xy_path_through_tie(ps_coord_t src, ps_coord_t dst, ps_coord_t here, ps_dims_t d, bool minus, uint8_t *port) {
    ps_coord_t c = src;
    for (unsigned i = 0; i <= (unsigned)d.w + d.h; i++) {
        uint8_t p = ps_xy_next_port_tie(c, dst, d, minus);
        if (ps_coord_eq(c, here)) { *port = p; return true; }
        if (p == PS_PORT_LOCAL) return false;
        c = ps_neighbor(c, (ps_port_t)p, d);
    }
    return false;
}

PS_COLD uint8_t ps_mcast_route(ps_coord_t src, ps_coord_t here, ps_dims_t d, uint64_t dests) {
    return ps_mcast_route_tie(src, here, d, dests, false);
}

PS_COLD uint8_t ps_mcast_route_tie(ps_coord_t src, ps_coord_t here, ps_dims_t d, uint64_t dests, bool minus) {
    ps_nodeset_t set = { { 0 } };
    set.w[0] = dests;
    return ps_mcast_route_set(src, here, d, &set, minus);
}

PS_COLD uint8_t ps_mcast_route_set(ps_coord_t src, ps_coord_t here, ps_dims_t d, const ps_nodeset_t *dests, bool minus) {
    uint8_t out = 0;
    unsigned n = (unsigned)d.w * d.h;
    for (unsigned i = 0; i < n && i < PS_MAX_NODES; i++) {
        if (!ps_nodeset_has(dests, i)) continue;
        uint8_t p;
        if (!ps_xy_path_through_tie(src, ps_node_coord(i, d), here, d, minus, &p)) continue;
        out |= (p == PS_PORT_LOCAL) ? PS_OUT_NEURAL : (uint8_t)(1u << p);
    }
    return out;
}

PS_COLD unsigned ps_mcast_build(ps_router_t *r, ps_coord_t here, ps_dims_t d,
                        uint64_t sources, uint64_t dests, uint8_t pop) {
    unsigned added = 0, n = (unsigned)d.w * d.h;
    for (unsigned i = 0; i < n && i < 64; i++) {
        if (!((sources >> i) & 1u)) continue;
        ps_coord_t s = ps_node_coord(i, d);
        uint8_t route = ps_mcast_route(s, here, d, dests);
        if (route == 0) continue;                       /* this node is not on that tree */
        if (ps_rt_add(r, ps_mc_key(s.x, s.y, 0, pop, 0), PS_MC_POP_KEYMASK, route)) added++;
    }
    return added;
}
