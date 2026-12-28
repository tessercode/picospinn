/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Multicast trees: every destination gets exactly one copy, nothing else
 * gets one, every copy takes a minimal path, and no node sees a spike twice.
 * Propagation goes through the real router (ps_route_mc on tables built by
 * ps_mcast_build), exhaustively for small tori and randomly for an 8x8. */
#include "check.h"
#include <string.h>
#include "picospinn/mcast.h"
#include "picospinn/keys.h"

#define MAXN 64
static ps_router_t RT[MAXN];

typedef struct { uint8_t node, arrived, hops; } hop_t;

static void check_tree(ps_dims_t d, unsigned src_i, uint64_t dests) {
    unsigned n = (unsigned)d.w * d.h;
    ps_coord_t src = ps_node_coord(src_i, d);
    uint32_t key = ps_mc_key(src.x, src.y, 0, 0, (uint16_t)(rnd() & 0x7FFF));
    int delivered[MAXN] = {0}, visits[MAXN] = {0}, hops_at[MAXN];
    hop_t q[4 * MAXN]; unsigned head = 0, tail = 0;
    q[tail++] = (hop_t){ (uint8_t)src_i, PS_PORT_LOCAL, 0 };
    while (head < tail && tail < 4 * MAXN) {
        hop_t h = q[head++];
        visits[h.node]++;
        uint8_t out = ps_route_mc(&RT[h.node], key, h.arrived);
        if (out & PS_OUT_NEURAL) { delivered[h.node]++; hops_at[h.node] = h.hops; }
        for (int p = 0; p < 4; p++) if (out & (1u << p)) {
            ps_coord_t nb = ps_neighbor(ps_node_coord(h.node, d), (ps_port_t)p, d);
            q[tail++] = (hop_t){ (uint8_t)ps_node_index(nb, d), ps_opposite((ps_port_t)p), (uint8_t)(h.hops + 1) };
        }
    }
    CHECK(tail < 4 * MAXN);                                    /* no runaway loop */
    for (unsigned i = 0; i < n; i++) {
        bool want = (dests >> i) & 1u;
        CHECK_EQ(delivered[i], want ? 1 : 0);
        CHECK(visits[i] <= 1);                                 /* a tree: each node at most once */
        if (want) CHECK_EQ(hops_at[i], ps_torus_distance(src, ps_node_coord(i, d), d));
    }
}

static void build_all(ps_dims_t d, uint64_t dests) {
    unsigned n = (unsigned)d.w * d.h;
    for (unsigned i = 0; i < n; i++) {
        ps_rt_init(&RT[i]);
        ps_mcast_build(&RT[i], ps_node_coord(i, d), d, ps_all_nodes(d), dests, 0);
        ps_rt_compile(&RT[i]);
    }
}

int main(void) {
    const ps_dims_t dims[] = { {2,2}, {4,4}, {3,5}, {4,2}, {1,4}, {8,8} };
    for (unsigned k = 0; k < sizeof dims / sizeof dims[0]; k++) {
        ps_dims_t d = dims[k];
        unsigned n = (unsigned)d.w * d.h;
        /* broadcast to everyone, including the source itself */
        build_all(d, ps_all_nodes(d));
        for (unsigned s = 0; s < n; s++) check_tree(d, s, ps_all_nodes(d));
        /* random destination sets */
        for (int t = 0; t < (n > 16 ? 6 : 20); t++) {
            uint64_t dests = ((uint64_t)rnd() << 32 | rnd()) & ps_all_nodes(d);
            build_all(d, dests);
            for (unsigned s = 0; s < n; s++) check_tree(d, s, dests);
        }
    }
    /* table size: one entry per source whose tree passes through the node */
    ps_dims_t d22 = {2, 2};
    build_all(d22, ps_all_nodes(d22));
    for (unsigned i = 0; i < 4; i++) CHECK_EQ(RT[i].n_entries, 4);
    /* 2x2 broadcast from (0,0): local + E + N at the source; (1,0) local + N; (0,1) and (1,1) local only */
    CHECK_EQ(ps_mcast_route((ps_coord_t){0,0}, (ps_coord_t){0,0}, d22, 0xF), PS_OUT_NEURAL | PS_OUT_E | PS_OUT_N);
    CHECK_EQ(ps_mcast_route((ps_coord_t){0,0}, (ps_coord_t){1,0}, d22, 0xF), PS_OUT_NEURAL | PS_OUT_N);
    CHECK_EQ(ps_mcast_route((ps_coord_t){0,0}, (ps_coord_t){0,1}, d22, 0xF), PS_OUT_NEURAL);
    CHECK_EQ(ps_mcast_route((ps_coord_t){0,0}, (ps_coord_t){1,1}, d22, 0xF), PS_OUT_NEURAL);
    /* a node off the tree gets no entry: 4x4, source (0,0) to (1,0) only */
    ps_dims_t d44 = {4, 4};
    CHECK_EQ(ps_mcast_route((ps_coord_t){0,0}, (ps_coord_t){2,2}, d44, 1u << 1), 0);
    return CHECK_DONE();
}
