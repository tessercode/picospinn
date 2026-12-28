/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Synfire ring end to end: per-node networks and routing tables built exactly
 * as on the nodes, spikes routed hop by hop through each node's real table
 * (ps_sw_route), delivered to the destination's inbox, and taken in at the
 * destination's next step (the SpiNNaker timing model: a spike emitted at
 * step t arrives during step t and is processed at step t + 1).
 */
#include "check.h"
#include <string.h>
#include "picospinn/synfire.h"
#include "picospinn/switch.h"
#include "picospinn/mcast.h"
#include "picospinn/keys.h"

#define MAXN 16
typedef struct {
    ps_coord_t c;
    ps_router_t rt;
    ps_switch_t sw;
    ps_net_t net;
    ps_pop_t pop;
    uint32_t pop_mem[PS_SYNFIRE_BYTES(64) / 4];
    uint32_t inbox[4096], due[4096]; unsigned nin;
    uint32_t fire_steps[64]; unsigned nfire;      /* steps on which the population spiked */
    unsigned fire_sizes[64];
    uint32_t spikes;
} node_t;

static node_t N[MAXN];
static int nn; static ps_dims_t D;
static uint32_t T;
static int cur;                                  /* emitting node, for the emit callback */
static unsigned per_step = 0;                    /* 0: everything arrives next step; else link
                                                    serialisation: spikes per step per source */
static unsigned burst[MAXN];                     /* spikes this source has emitted this step */

static void route_spike(int src, uint32_t key) {
    ps_packet_t pk = ps_packet_make(PS_PKT_MC, 0, key);
    int node = src; uint8_t arrived = PS_PORT_LOCAL;
    /* a multicast tree: walk it with an explicit stack */
    struct { int node; uint8_t arrived; } st[64]; int sp = 0;
    st[sp].node = node; st[sp].arrived = arrived; sp++;
    int guard = 0;
    while (sp > 0 && guard++ < 256) {
        sp--; node = st[sp].node; arrived = st[sp].arrived;
        uint8_t v = ps_sw_route(&N[node].sw, &pk, arrived);
        if (v & PS_OUT_NEURAL) {
            unsigned lag = per_step ? burst[src] / per_step : 0;
            N[node].due[N[node].nin] = T + 1u + lag;
            N[node].inbox[N[node].nin++] = key;
        }
        for (int p = 0; p < 4; p++) if (v & (1u << p)) {
            ps_coord_t nb = ps_neighbor(N[node].c, (ps_port_t)p, D);
            st[sp].node = (int)ps_node_index(nb, D); st[sp].arrived = ps_opposite((ps_port_t)p); sp++;
        }
    }
    CHECK(guard < 256);
}

static uint32_t outbox[MAXN][256]; static unsigned nout[MAXN];
static void emit(void *ctx, uint32_t key) { (void)ctx; outbox[cur][nout[cur]++] = key; }

static void setup(ps_dims_t d, const ps_synfire_cfg_t *cfg) {
    memset(N, 0, sizeof N); D = d; nn = d.w * d.h; T = 0;
    for (int i = 0; i < nn; i++) {
        node_t *nd = &N[i];
        nd->c = ps_node_coord((unsigned)i, d);
        ps_rt_init(&nd->rt);
        ps_synfire_build_routes(&nd->rt, nd->c, d, cfg);
        ps_rt_compile(&nd->rt);
        ps_sw_init(&nd->sw, &nd->rt, 0, 0);
        ps_sw_set_node(&nd->sw, nd->c, d);
        ps_net_init(&nd->net, nd->c, emit, 0);
        CHECK(ps_synfire_build_net(&nd->net, &nd->pop, nd->pop_mem, sizeof nd->pop_mem, nd->c, d, cfg));
    }
}

static void tick(void) {
    for (int i = 0; i < nn; i++) {                         /* take in what has arrived by now */
        node_t *nd = &N[i];
        unsigned keep = 0;
        for (unsigned k = 0; k < nd->nin; k++) {
            if (nd->due[k] <= T) ps_net_on_spike(&nd->net, nd->inbox[k], T);
            else { nd->inbox[keep] = nd->inbox[k]; nd->due[keep] = nd->due[k]; keep++; }
        }
        nd->nin = keep;
    }
    for (int i = 0; i < nn; i++) {
        node_t *nd = &N[i];
        cur = i; nout[i] = 0;
        unsigned s = ps_net_step(&nd->net, T);
        if (s && nd->nfire < 64) { nd->fire_steps[nd->nfire] = T; nd->fire_sizes[nd->nfire] = s; nd->nfire++; }
        nd->spikes += s;
    }
    for (int i = 0; i < nn; i++) { burst[i] = 0; for (unsigned k = 0; k < nout[i]; k++) { route_spike(i, outbox[i][k]); burst[i]++; } }
    T++;
}

/* ---- the race between nodes (M7 hardware finding) ----
 * Nodes process each step at slightly different moments, and a spike can arrive
 * before the receiver has processed the step it was sent in (taken in a step
 * early), or a step or two late. Here every step processes the nodes in a random
 * order and routes each node's spikes immediately, so a receiver later in the
 * order takes them in during the same step; each spike also gets a random extra
 * lateness of 0..max_late steps. Each node numbers steps from its own power-up
 * (local = global + offset). With the time phase (the sender stamps its global
 * step mod 4; the receiver schedules for sent + 1 + delay) timing is exact; the
 * plain take-in-when-it-arrives rule is not. */
static uint32_t sentg[MAXN][4096]; static uint8_t sphase[MAXN][4096];
static uint32_t offs[MAXN];
static int race_phase;                         /* 1: ps_net_on_spike_sent with the phase; 0: take in on arrival */
static unsigned max_late;                      /* at most 2: a phase cannot tell 3 late from 1 early */

static void race_route(int src, uint32_t key, uint32_t g) {
    uint8_t ph = ps_tphase_of_step(g);
    ps_packet_t pk = ps_packet_make(PS_PKT_MC, ph, key);
    struct { int node; uint8_t arrived; } st[64]; int sp = 0;
    st[sp].node = src; st[sp].arrived = PS_PORT_LOCAL; sp++;
    while (sp > 0) {
        sp--; int node = st[sp].node; uint8_t arrived = st[sp].arrived;
        uint8_t v = ps_sw_route(&N[node].sw, &pk, arrived);
        if (v & PS_OUT_NEURAL) {
            node_t *nd = &N[node];
            nd->due[nd->nin] = g + (max_late ? rnd() % (max_late + 1u) : 0u);
            sentg[node][nd->nin] = g; sphase[node][nd->nin] = ps_pkt_tphase(&pk);
            nd->inbox[nd->nin++] = key;
        }
        for (int p = 0; p < 4; p++) if (v & (1u << p)) {
            ps_coord_t nb = ps_neighbor(N[node].c, (ps_port_t)p, D);
            st[sp].node = (int)ps_node_index(nb, D); st[sp].arrived = ps_opposite((ps_port_t)p); sp++;
        }
    }
}

static void tick_race(void) {
    int order[MAXN];
    for (int i = 0; i < nn; i++) order[i] = i;
    for (int i = nn - 1; i > 0; i--) { int j = (int)(rnd() % (unsigned)(i + 1)); int x = order[i]; order[i] = order[j]; order[j] = x; }
    for (int oi = 0; oi < nn; oi++) {
        int i = order[oi];
        node_t *nd = &N[i];
        uint32_t local = T + offs[i];
        unsigned keep = 0;
        for (unsigned k = 0; k < nd->nin; k++) {
            if (nd->due[k] <= T) {
                if (race_phase) {
                    int32_t off = ps_tphase_sent_offset(T, sphase[i][k]);   /* global step, as on the nodes */
                    CHECK_EQ((int64_t)T + off, sentg[i][k]);                  /* the phase recovers the send step */
                    ps_net_on_spike_sent(&nd->net, nd->inbox[k], local + (uint32_t)off, local);
                } else ps_net_on_spike(&nd->net, nd->inbox[k], local);
            } else { nd->inbox[keep] = nd->inbox[k]; nd->due[keep] = nd->due[k];
                     sentg[i][keep] = sentg[i][k]; sphase[i][keep] = sphase[i][k]; keep++; }
        }
        nd->nin = keep;
        cur = i; nout[i] = 0;
        unsigned s = ps_net_step(&nd->net, local);
        if (s && nd->nfire < 64) { nd->fire_steps[nd->nfire] = T; nd->fire_sizes[nd->nfire] = s; nd->nfire++; }
        nd->spikes += s;
        for (unsigned k = 0; k < nout[i]; k++) race_route(i, outbox[i][k], T);
    }
    T++;
}

/* Returns the number of fire times that differ from the exact prediction. */
static unsigned race_ring(ps_dims_t d, uint16_t delay, unsigned laps, int phase, unsigned late) {
    ps_synfire_cfg_t cfg = ps_synfire_defaults();
    cfg.delay = delay;
    setup(d, &cfg);
    race_phase = phase; max_late = late;
    for (int i = 0; i < nn; i++) offs[i] = rnd();                 /* arbitrary power-up times */
    unsigned hop = delay + 1u, lap = hop * (unsigned)nn, wrong = 0;
    const uint32_t T0 = 5;
    for (uint32_t t = 0; t < T0; t++) tick_race();
    ps_synfire_stimulus(&N[0].pop, T + offs[0]);
    for (uint32_t t = 0; t < lap * laps + 2; t++) tick_race();
    for (int i = 0; i < nn; i++) {
        node_t *nd = &N[i];
        unsigned pos = ps_synfire_pos(nd->c, d);
        if (nd->nfire < laps) wrong += laps - nd->nfire;
        for (unsigned f = 0; f < nd->nfire; f++)
            if (nd->fire_steps[f] != T0 + pos * hop + f * lap) wrong++;
        if (phase) {
            for (unsigned f = 0; f < nd->nfire; f++) CHECK_EQ(nd->fire_sizes[f], cfg.n);
            CHECK_EQ(nd->spikes, nd->nfire * cfg.n);
            CHECK_EQ(nd->net.spikes_late, 0);
        }
    }
    return wrong;
}

static void ring_test(ps_dims_t d, uint16_t delay, unsigned laps) {
    /* exact timing only if the first step's share of a volley crosses threshold alone */
    bool exact = per_step == 0 || per_step * 0.1 >= 1.0;
    ps_synfire_cfg_t cfg = ps_synfire_defaults();
    cfg.delay = delay;
    setup(d, &cfg);
    unsigned hop = delay + 1u, lap = hop * (unsigned)nn;
    const uint32_t T0 = 5;
    for (uint32_t t = 0; t < T0; t++) tick();
    ps_synfire_stimulus(&N[0].pop, T);                     /* root = ring position 0 = (0,0) */
    for (uint32_t t = 0; t < lap * laps + 2; t++) tick();
    for (int i = 0; i < nn; i++) {
        node_t *nd = &N[i];
        unsigned pos = ps_synfire_pos(nd->c, d);
        unsigned expect_fires = laps + (pos == 0 ? 1u : 0u);     /* root also fires on the lap boundary */
        if (exact) {
            CHECK(nd->nfire >= laps && nd->nfire <= expect_fires);
            for (unsigned f = 0; f < nd->nfire; f++)
                CHECK_EQ(nd->fire_steps[f], T0 + pos * hop + f * lap);   /* exact timing, every lap */
        } else {
            /* each hop may take a step or two longer, but the volley must survive,
             * fire once per lap, and keep a constant lap period */
            CHECK(nd->nfire >= laps - 1u);
            for (unsigned f = 2; f < nd->nfire; f++)
                CHECK_EQ(nd->fire_steps[f] - nd->fire_steps[f - 1], nd->fire_steps[1] - nd->fire_steps[0]);
        }
        for (unsigned f = 0; f < nd->nfire; f++) CHECK_EQ(nd->fire_sizes[f], cfg.n);  /* whole population, one step */
        CHECK_EQ(nd->spikes, nd->nfire * cfg.n);                     /* nothing else ever fires */
        CHECK_EQ(nd->net.spikes_unmatched, 0);
    }
}

int main(void) {
    ps_dims_t d22 = {2, 2}, d44 = {4, 4};
    /* ring order */
    CHECK_EQ(ps_synfire_pos((ps_coord_t){0,0}, d22), 0); CHECK_EQ(ps_synfire_pos((ps_coord_t){1,0}, d22), 1);
    CHECK_EQ(ps_synfire_pos((ps_coord_t){1,1}, d22), 2); CHECK_EQ(ps_synfire_pos((ps_coord_t){0,1}, d22), 3);
    for (unsigned p = 0; p < 16; p++) CHECK_EQ(ps_synfire_pos(ps_synfire_at(p, d44), d44), p);

    ring_test(d22, 1, 6);          /* fast: hop 2 steps */
    ring_test(d22, 125, 4);        /* the node default: 126-step hops, 504-step laps */
    ring_test(d44, 3, 5);          /* 16 nodes, multi-hop routes (XY paths of up to 4 hops) */
    /* Link serialisation: a volley arrives spread over several steps. 14 per step is
     * the measured ~14.6 k packets/s (spread 3 steps); 6 per step spreads it over 6
     * steps, the most a 5-step refractory period can absorb. */
    per_step = 14; ring_test(d22, 125, 4); ring_test(d44, 3, 5);
    per_step = 11; ring_test(d22, 10, 6);
    per_step = 6;  ring_test(d22, 10, 6);
    per_step = 0;

    /* The race: with the time phase every fire time is exact, however the nodes'
     * steps interleave and however late (up to 2 steps, within the delay) a spike is. */
    for (int trial = 0; trial < 20; trial++) {
        CHECK_EQ(race_ring(d22, 125, 3, 1, 2), 0u);
        CHECK_EQ(race_ring(d44, 5, 3, 1, 2), 0u);
        CHECK_EQ(race_ring(d22, 2, 10, 1, 2), 0u);
    }
    /* without it, the same races put fire times off (the hardware symptom) */
    unsigned off_early = 0, off_late = 0;
    for (int trial = 0; trial < 5; trial++) { off_early += race_ring(d22, 125, 3, 0, 0); off_late += race_ring(d22, 20, 6, 0, 2); }
    CHECK(off_early > 0); CHECK(off_late > 0);
    printf("race without time phase: %u early-intake and %u late fire times off; with it: 0\n", off_early, off_late);
    /* late beyond the delay: applied at once and counted */
    {
        ps_net_t net; static ps_pop_t pop; static uint32_t mem[PS_POP_BYTES(4, 8) / 4]; ps_lif_params_t lif = ps_synfire_lif();
        ps_net_init(&net, (ps_coord_t){0, 0}, 0, 0);
        CHECK(ps_pop_init(&pop, 1, 4, &lif, 8, mem, sizeof mem)); ps_net_add_pop(&net, &pop);
        ps_proj_t pr = { .key = ps_mc_key(1, 0, 0, 1, 0), .mask = PS_MC_POP_KEYMASK, .target = 0, .conn = PS_CONN_ALL_TO_ALL, .weight = PS_Q16(2.0), .delay = 1 };
        ps_net_add_proj(&net, &pr);
        ps_net_on_spike_sent(&net, ps_mc_key(1, 0, 0, 1, 0), 100, 103);       /* due at 102, now 103 */
        CHECK_EQ(net.spikes_late, 1u);
        CHECK_EQ(ps_net_step(&net, 103), 4u);                                  /* applied at 103 */
        for (uint32_t t = 104; t < 200; t++) CHECK_EQ(ps_net_step(&net, t), 0u);   /* out of refractory */
        ps_net_on_spike_sent(&net, ps_mc_key(1, 0, 0, 1, 0), 200, 200);       /* early: due at 202 */
        CHECK_EQ(ps_net_step(&net, 200), 0u); CHECK_EQ(ps_net_step(&net, 201), 0u);
        CHECK_EQ(ps_net_step(&net, 202), 4u);
        CHECK_EQ(net.spikes_late, 1u);
    }
    /* phase helpers: Gray sequence, age across the 32-bit wrap */
    for (uint32_t g = 0xFFFFFFF0u; g != 0x10u; g++) {
        CHECK_EQ(ps_tphase_of_step(g + 1u), ps_tphase_next(ps_tphase_of_step(g)));
        for (uint32_t a = 0; a < 4; a++) CHECK_EQ(ps_tphase_age(g + a, ps_tphase_of_step(g)), a);
        CHECK_EQ(ps_tphase_sent_offset(g, ps_tphase_of_step(g + 1u)), 1);       /* a receiver a step behind */
        CHECK_EQ(ps_tphase_sent_offset(g, ps_tphase_of_step(g)), 0);
        CHECK_EQ(ps_tphase_sent_offset(g, ps_tphase_of_step(g - 2u)), -2);
    }
    /* a receiver a step behind: a spike sent at its step + 1 still lands at sent + 1 + delay */
    {
        ps_net_t net; static ps_pop_t pop; static uint32_t mem[PS_POP_BYTES(4, 8) / 4]; ps_lif_params_t lif = ps_synfire_lif();
        ps_net_init(&net, (ps_coord_t){0, 0}, 0, 0);
        CHECK(ps_pop_init(&pop, 1, 4, &lif, 8, mem, sizeof mem)); ps_net_add_pop(&net, &pop);
        ps_proj_t pr = { .key = ps_mc_key(1, 0, 0, 1, 0), .mask = PS_MC_POP_KEYMASK, .target = 0, .conn = PS_CONN_ALL_TO_ALL, .weight = PS_Q16(2.0), .delay = 2 };
        ps_net_add_proj(&net, &pr);
        ps_net_on_spike_sent(&net, ps_mc_key(1, 0, 0, 1, 0), 51, 50);
        CHECK_EQ(net.spikes_early, 0u);                       /* one step ahead: allowed */
        for (uint32_t t = 50; t < 54; t++) CHECK_EQ(ps_net_step(&net, t), 0u);
        CHECK_EQ(ps_net_step(&net, 54), 4u);
        /* stamped two or more steps ahead: impossible while every node keeps up; counted */
        ps_net_on_spike_sent(&net, ps_mc_key(1, 0, 0, 1, 0), 102, 100);
        ps_net_on_spike_sent(&net, ps_mc_key(1, 0, 0, 1, 0), 101, 100);
        CHECK_EQ(net.spikes_early, 1u);
    }

    /* Tables: on a 2x2 each node routes its own population to the next node only. */
    ps_synfire_cfg_t cfg = ps_synfire_defaults();
    setup(d22, &cfg);
    for (int i = 0; i < 4; i++) CHECK(N[i].rt.n_entries >= 1 && N[i].rt.n_entries <= 4);

    /* Too-weak synapses: 32 x 0.03 = 0.96 < 1.0, the volley dies after the first hop. */
    cfg.weight = PS_Q16(0.03); cfg.delay = 1;
    setup(d22, &cfg);
    for (int t = 0; t < 5; t++) tick();
    ps_synfire_stimulus(&N[0].pop, T);
    for (int t = 0; t < 40; t++) tick();
    CHECK_EQ(N[0].spikes, cfg.n);
    CHECK_EQ(N[1].spikes + N[2].spikes + N[3].spikes, 0);
    return CHECK_DONE();
}
