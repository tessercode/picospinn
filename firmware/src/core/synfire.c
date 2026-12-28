/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "picospinn/cold.h"
#include "picospinn/synfire.h"
#include "picospinn/mcast.h"
#include "picospinn/keys.h"

PS_COLD ps_synfire_cfg_t ps_synfire_defaults(void) {
    return (ps_synfire_cfg_t){ .n = 32, .weight = PS_Q16(0.1), .delay = 125, .pop_id = 1 };
}

PS_COLD ps_lif_params_t ps_synfire_lif(void) {
    return (ps_lif_params_t){ .v_rest = 0, .v_reset = 0, .v_th = PS_Q16(1.0),
                              .decay = PS_Q16(0.951229), /* exp(-1/20): tau = 20 steps */
                              .refrac = 5 };    /* margin against a volley's arrival spread (synfire.h) */
}

PS_COLD unsigned ps_synfire_pos(ps_coord_t c, ps_dims_t d) {
    return (unsigned)c.y * d.w + ((c.y & 1u) ? (unsigned)(d.w - 1u - c.x) : c.x);
}

PS_COLD ps_coord_t ps_synfire_at(unsigned pos, ps_dims_t d) {
    unsigned y = pos / d.w, i = pos % d.w;
    return (ps_coord_t){ (uint8_t)((y & 1u) ? d.w - 1u - i : i), (uint8_t)y };
}

PS_COLD bool ps_synfire_build_net(ps_net_t *net, ps_pop_t *pop, void *mem, uint32_t bytes,
                          ps_coord_t here, ps_dims_t d, const ps_synfire_cfg_t *cfg) {
    ps_lif_params_t lif = ps_synfire_lif();
    if (!ps_pop_init(pop, cfg->pop_id, cfg->n, &lif, ps_pop_slots_for(cfg->delay), mem, bytes)) return false;
    int idx = ps_net_add_pop(net, pop);
    if (idx < 0) return false;
    unsigned n = (unsigned)d.w * d.h;
    ps_coord_t prev = ps_synfire_at((ps_synfire_pos(here, d) + n - 1u) % n, d);
    ps_proj_t pr = { .key = ps_mc_key(prev.x, prev.y, 0, cfg->pop_id, 0), .mask = PS_MC_POP_KEYMASK,
                     .target = (uint8_t)idx, .conn = PS_CONN_ALL_TO_ALL, .weight = cfg->weight, .delay = cfg->delay };
    return ps_net_add_proj(net, &pr);
}

PS_COLD unsigned ps_synfire_build_routes(ps_router_t *rt, ps_coord_t here, ps_dims_t d, const ps_synfire_cfg_t *cfg) {
    unsigned n = (unsigned)d.w * d.h, added = 0;
    for (unsigned pos = 0; pos < n; pos++) {
        ps_coord_t src = ps_synfire_at(pos, d), dst = ps_synfire_at((pos + 1u) % n, d);
        ps_nodeset_t one = { { 0 } };
        ps_nodeset_add(&one, ps_node_index(dst, d));
        uint8_t route = ps_mcast_route_set(src, here, d, &one, false);
        if (route && ps_rt_add(rt, ps_mc_key(src.x, src.y, 0, cfg->pop_id, 0), PS_MC_POP_KEYMASK, route)) added++;
    }
    return added;
}

void ps_synfire_stimulus(ps_pop_t *pop, uint32_t now) {
    for (uint16_t i = 0; i < pop->n; i++) ps_pop_input(pop, now, i, pop->p.v_th * 2, 0);
}
