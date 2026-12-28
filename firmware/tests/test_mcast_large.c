/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Multicast trees on tori larger than 64 nodes, which only the large build profile allows
 * (picospinn/profile.h): built with PS_PROFILE_LARGE=1. As test_mcast.c, every destination gets
 * exactly one copy over a minimal path and no node sees a spike twice, now with destinations past
 * node 63; and an experiment's routes (ps_exp_build_routes) reach a target node past 63. */
#include "check.h"
#include <string.h>
#include "picospinn/experiment.h"
#include "picospinn/mcast.h"
#include "picospinn/keys.h"

#if PS_MAX_NODES <= 64
#error "build with PS_PROFILE_LARGE=1"
#endif
#define MAXN PS_MAX_NODES
static ps_router_t RT[MAXN];

typedef struct { uint16_t node; uint8_t arrived, hops; } hop_t;

static void check_tree(ps_dims_t d, unsigned src_i, uint8_t pop, const ps_nodeset_t *dests) {
    unsigned n = (unsigned)d.w * d.h;
    ps_coord_t src = ps_node_coord(src_i, d);
    uint32_t key = ps_mc_key(src.x, src.y, 0, pop, (uint16_t)(rnd() & 0x7FFF));
    static int delivered[MAXN], visits[MAXN], hops_at[MAXN];
    static hop_t q[4 * MAXN];
    memset(delivered, 0, sizeof delivered);
    memset(visits, 0, sizeof visits);
    unsigned head = 0, tail = 0;
    q[tail++] = (hop_t){ (uint16_t)src_i, PS_PORT_LOCAL, 0 };
    while (head < tail && tail < 4 * MAXN) {
        hop_t h = q[head++];
        visits[h.node]++;
        uint8_t out = ps_route_mc(&RT[h.node], key, h.arrived);
        if (out & PS_OUT_NEURAL) { delivered[h.node]++; hops_at[h.node] = h.hops; }
        for (int p = 0; p < 4; p++) if (out & (1u << p)) {
            ps_coord_t nb = ps_neighbor(ps_node_coord(h.node, d), (ps_port_t)p, d);
            q[tail++] = (hop_t){ (uint16_t)ps_node_index(nb, d), ps_opposite((ps_port_t)p), (uint8_t)(h.hops + 1) };
        }
    }
    CHECK(tail < 4 * MAXN);
    for (unsigned i = 0; i < n; i++) {
        bool want = ps_nodeset_has(dests, i);
        CHECK_EQ(delivered[i], want ? 1 : 0);
        CHECK(visits[i] <= 1);
        if (want) CHECK_EQ(hops_at[i], ps_torus_distance(src, ps_node_coord(i, d), d));
    }
}

static void build_all(ps_dims_t d, const ps_nodeset_t *dests) {
    unsigned n = (unsigned)d.w * d.h;
    for (unsigned i = 0; i < n; i++) {
        ps_coord_t here = ps_node_coord(i, d);
        ps_rt_init(&RT[i]);
        for (unsigned s = 0; s < n; s++) {
            ps_coord_t sc = ps_node_coord(s, d);
            uint8_t route = ps_mcast_route_set(sc, here, d, dests, false);
            if (route) CHECK(ps_rt_add(&RT[i], ps_mc_key(sc.x, sc.y, 0, 0, 0), PS_MC_POP_KEYMASK, route));
        }
        ps_rt_compile(&RT[i]);
    }
}

int main(void) {
    const ps_dims_t dims[] = { {9, 9}, {16, 16}, {12, 10} };
    for (unsigned k = 0; k < sizeof dims / sizeof dims[0]; k++) {
        ps_dims_t d = dims[k];
        unsigned n = (unsigned)d.w * d.h;
        for (int t = 0; t < 3; t++) {
            ps_nodeset_t dests = { { 0 } };
            for (unsigned i = 0; i < n; i++)
                if (rnd() % 5 == 0 || i >= 64 + (unsigned)t) ps_nodeset_add(&dests, i);
            build_all(d, &dests);
            for (unsigned s = 0; s < n; s += 7) check_tree(d, s, 0, &dests);
        }
    }

    /* an experiment on a 16x16 torus: (0,0) projects to (15,12), node 207 */
    static uint32_t buf[1024];
    ps_exp_writer_t wr;
    ps_dims_t d = { 16, 16 };
    ps_lif_params_t p = { 0, 0, PS_Q16(1.0), PS_Q16(0.9), 2 };
    ps_exp_begin(&wr, buf, 1024, 7, d);
    ps_exp_pop(&wr, (ps_coord_t){ 0, 0 }, 1, 8, &p);
    ps_exp_pop(&wr, (ps_coord_t){ 15, 12 }, 2, 8, &p);
    ps_exp_proj(&wr, (ps_coord_t){ 0, 0 }, 1, (ps_coord_t){ 15, 12 }, 2, PS_CONN_ALL_TO_ALL, PS_Q16(0.5), 1);
    CHECK(ps_exp_end(&wr) > 0);
    for (unsigned i = 0; i < 256; i++) {
        ps_rt_init(&RT[i]);
        CHECK(ps_exp_build_routes(buf, ps_node_coord(i, d), &RT[i]) >= 0);
        ps_rt_compile(&RT[i]);
    }
    ps_nodeset_t want = { { 0 } };
    ps_nodeset_add(&want, ps_node_index((ps_coord_t){ 15, 12 }, d));
    CHECK_EQ(ps_node_index((ps_coord_t){ 15, 12 }, d), 207);
    for (int t = 0; t < 8; t++) check_tree(d, 0, 1, &want);     /* even and odd neurons: both tie trees */
    return CHECK_DONE();
}
