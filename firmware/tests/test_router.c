/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "check.h"
#include <string.h>
#include "picospinn/router.h"
#include "picospinn/keys.h"

static ps_router_t R;   /* large; keep off the stack */

static uint32_t random_mask(void) {
    switch (rnd() % 6) {
    case 0: return 0xFFFFFFFFu;                         /* exact key */
    case 1: return PS_MC_POP_KEYMASK;                   /* one population */
    case 2: return PS_MC_TILE_KEYMASK;                  /* one remote tile (wildcard in x/y) */
    case 3: return PS_KEY_COORD_MASK;                   /* one source node */
    case 4: return rnd() | PS_KEY_COORD_MASK;           /* random, bucketable */
    default: return rnd();                              /* random, usually wildcard */
    }
}

int main(void) {
    /* first-match semantics */
    ps_rt_init(&R);
    CHECK(ps_rt_add(&R, ps_mc_key(1, 0, 0, 2, 7), 0xFFFFFFFFu, PS_OUT_NEURAL));
    CHECK(ps_rt_add(&R, ps_mc_key(1, 0, 0, 2, 0), PS_MC_POP_KEYMASK, PS_OUT_E | PS_OUT_N));
    CHECK(ps_rt_add(&R, 0, 0, PS_OUT_MONITOR));        /* catch-all */
    ps_rt_compile(&R);
    uint8_t rt;
    CHECK(ps_rt_lookup(&R, ps_mc_key(1, 0, 0, 2, 7), &rt)); CHECK_EQ(rt, PS_OUT_NEURAL);
    CHECK(ps_rt_lookup(&R, ps_mc_key(1, 0, 0, 2, 9), &rt)); CHECK_EQ(rt, PS_OUT_E | PS_OUT_N);
    CHECK(ps_rt_lookup(&R, ps_mc_key(3, 3, 1, 0, 0), &rt)); CHECK_EQ(rt, PS_OUT_MONITOR);

    /* default routing: no match passes straight through; local no-match drops */
    ps_rt_init(&R);
    CHECK(ps_rt_add(&R, ps_mc_key(0, 0, 0, 0, 0), PS_MC_POP_KEYMASK, PS_OUT_NEURAL));
    ps_rt_compile(&R);
    uint32_t other = ps_mc_key(5, 5, 0, 1, 3);
    CHECK_EQ(ps_route_mc(&R, other, PS_W), PS_OUT_E);
    CHECK_EQ(ps_route_mc(&R, other, PS_E), PS_OUT_W);
    CHECK_EQ(ps_route_mc(&R, other, PS_N), PS_OUT_S);
    CHECK_EQ(ps_route_mc(&R, other, PS_S), PS_OUT_N);
    CHECK_EQ(ps_route_mc(&R, other, PS_PORT_LOCAL), 0);
    CHECK_EQ(ps_route_mc(&R, other, PS_H), 0);
    CHECK_EQ(ps_route_mc(&R, ps_mc_key(0, 0, 0, 0, 99), PS_W), PS_OUT_NEURAL);

    /* capacity */
    ps_rt_init(&R);
    for (unsigned i = 0; i < PS_RT_MAX_ENTRIES; i++) CHECK(ps_rt_add(&R, i, 0xFFFFFFFFu, 1));
    CHECK(!ps_rt_add(&R, 0, 0, 1));

    /* property: bucketed and cached lookups equal linear first-match */
    for (int trial = 0; trial < 40; trial++) {
        ps_rt_init(&R);
        unsigned n = 1 + rnd() % PS_RT_MAX_ENTRIES;
        uint32_t keys[64];
        for (int k = 0; k < 64; k++) keys[k] = rnd();
        for (unsigned i = 0; i < n; i++) {
            uint32_t base = (rnd() & 1) ? keys[rnd() % 64] : rnd();  /* clustered keys create overlaps */
            ps_rt_add(&R, base, random_mask(), (uint8_t)(rnd() & 0x7F));
        }
        ps_rt_compile(&R);
        for (int q = 0; q < 3000; q++) {
            uint32_t key = (q & 1) ? keys[rnd() % 64] ^ (rnd() & 0x7FFF) : rnd();
            uint8_t a = 0, b = 0, c = 0;
            bool ha = ps_rt_lookup_linear(&R, key, &a);
            bool hb = ps_rt_lookup_bucketed(&R, key, &b);
            bool hc = ps_rt_lookup(&R, key, &c);
            CHECK_EQ(ha, hb); CHECK_EQ(ha, hc);
            if (ha) { CHECK_EQ(a, b); CHECK_EQ(a, c); }
            bool hd = ps_rt_lookup(&R, key, &c);                         /* now a cache hit */
            CHECK_EQ(ha, hd); if (ha) CHECK_EQ(a, c);
        }
    }

    /* cache: hits are counted, and recompiling invalidates stale routes */
    ps_rt_init(&R);
    ps_rt_add(&R, 0x11110000u, 0xFFFF0000u, PS_OUT_E);
    ps_rt_compile(&R);
    CHECK(ps_rt_lookup(&R, 0x11112222u, &rt)); CHECK_EQ(rt, PS_OUT_E);
    uint32_t h0 = R.cache_hits;
    CHECK(ps_rt_lookup(&R, 0x11112222u, &rt)); CHECK_EQ(R.cache_hits, h0 + 1);
    R.entries[0].route = PS_OUT_W; ps_rt_compile(&R);
    CHECK(ps_rt_lookup(&R, 0x11112222u, &rt)); CHECK_EQ(rt, PS_OUT_W);
    CHECK(!ps_rt_lookup(&R, 0x22220000u, &rt));          /* cached no-match */
    CHECK(!ps_rt_lookup(&R, 0x22220000u, &rt));

    /* P2P: computed XY routing; local delivery to the monitor */
    ps_node_t node = { { 1, 0 }, { 2, 2 } };
    CHECK_EQ(ps_route_p2p(&node, ps_p2p_key(1, 0, PS_SVC_SCP, 5)), PS_OUT_MONITOR);
    CHECK_EQ(ps_route_p2p(&node, ps_p2p_key(0, 0, PS_SVC_SCP, 5)), PS_OUT_E);   /* tie on w=2 -> + */
    CHECK_EQ(ps_route_p2p(&node, ps_p2p_key(1, 1, PS_SVC_SCP, 5)), PS_OUT_N);
    CHECK_EQ(ps_route_p2p(&node, ps_p2p_key(0, 1, PS_SVC_SCP, 5)), PS_OUT_E);   /* X before Y */
    CHECK_EQ(ps_route_nn(), PS_OUT_MONITOR);
    return CHECK_DONE();
}
