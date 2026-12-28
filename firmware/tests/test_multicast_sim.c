/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* End-to-end: one source neuron on a 2x2 torus fans out to all four nodes.
 * Tables send the spike East then North-ward with replication in routers,
 * relying on default routing where possible. Checks each node receives the
 * spike exactly once and counts link traversals (one packet per tree edge). */
#include "check.h"
#include <string.h>
#include "picospinn/router.h"
#include "picospinn/keys.h"

static ps_router_t RT[2][2];

typedef struct { uint8_t x, y, arrived; } hop_t;

int main(void) {
    ps_dims_t d = { 2, 2 };
    uint32_t key = ps_mc_key(0, 0, 0, 3, 42);           /* source (0,0), population 3 */
    for (int x = 0; x < 2; x++) for (int y = 0; y < 2; y++) ps_rt_init(&RT[x][y]);
    /* (0,0): deliver locally, send E and N   */
    ps_rt_add(&RT[0][0], key, PS_MC_POP_KEYMASK, PS_OUT_NEURAL | PS_OUT_E | PS_OUT_N);
    /* (1,0): deliver locally, send N         */
    ps_rt_add(&RT[1][0], key, PS_MC_POP_KEYMASK, PS_OUT_NEURAL | PS_OUT_N);
    /* (0,1): deliver locally only            */
    ps_rt_add(&RT[0][1], key, PS_MC_POP_KEYMASK, PS_OUT_NEURAL);
    /* (1,1): deliver locally only            */
    ps_rt_add(&RT[1][1], key, PS_MC_POP_KEYMASK, PS_OUT_NEURAL);
    for (int x = 0; x < 2; x++) for (int y = 0; y < 2; y++) ps_rt_compile(&RT[x][y]);

    int delivered[2][2] = {{0}}, links = 0;
    hop_t q[64]; int head = 0, tail = 0;
    q[tail++] = (hop_t){ 0, 0, PS_PORT_LOCAL };
    while (head < tail && tail < 60) {
        hop_t h = q[head++];
        uint8_t out = ps_route_mc(&RT[h.x][h.y], key, h.arrived);
        if (out & PS_OUT_NEURAL) delivered[h.x][h.y]++;
        for (int p = 0; p < 4; p++) if (out & (1u << p)) {
            ps_coord_t n = ps_neighbor((ps_coord_t){ h.x, h.y }, (ps_port_t)p, d);
            q[tail++] = (hop_t){ n.x, n.y, ps_opposite((ps_port_t)p) };
            links++;
        }
    }
    for (int x = 0; x < 2; x++) for (int y = 0; y < 2; y++) CHECK_EQ(delivered[x][y], 1);
    CHECK_EQ(links, 3);                                  /* a spanning tree on 4 nodes */

    /* Same fan-out with destination addressing would need 3 separate packets
     * from the source; source addressing sent exactly one. */
    return CHECK_DONE();
}
