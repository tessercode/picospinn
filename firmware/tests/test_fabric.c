/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * End-to-end M5 simulation: whole nodes with the link protocol, coordinate
 * discovery, locally built multicast tables, the switch, and routed test
 * traffic (MC spikes broadcast to every node, P2P packets to every other
 * node), over simulated links: 100 us steps, 2 packets per step per
 * direction (~20 packets/ms, about 1 Mbit/s), one step of latency.
 */
#include "check.h"
#include <string.h>
#include "picospinn/linkproto.h"
#include "picospinn/disc.h"
#include "picospinn/router.h"
#include "picospinn/mcast.h"
#include "picospinn/switch.h"
#include "picospinn/spiketest.h"

#define MAXN 16
#define QMAX 2048
#define SLOTS 48

typedef struct { uint32_t at; ps_packet_t p; } item_t;
typedef struct { bool wired; int dn, dp; item_t q[QMAX]; unsigned head, tail; } chan_t;

typedef struct {
    int id;
    uint32_t nonce;
    ps_linkproto_t lp[4];
    bool coord_due[4];
    ps_disc_t disc;
    bool built;
    ps_switch_t sw;
    double mc_rate, p2p_rate, mc_acc, p2p_acc;   /* packets per ms */
    uint32_t mc_seq, p2p_seq[MAXN], p2p_next;
    ps_seqchk_t mc_chk[MAXN], p2p_chk[MAXN];
    uint32_t bad, inj_blocked, mc_rx, p2p_rx;
} node_t;

static node_t N[MAXN];
static ps_router_t RT[MAXN];
static chan_t C[MAXN][4];
static int nn;
static ps_dims_t D;
static uint32_t tick, now;
static bool link_state_to_switch = true;   /* as exp_main does; false: the switch thinks every link is up (as before) */

static void deliver(void *ctx, const ps_packet_t *p, uint8_t arrived, uint8_t bits) {
    (void)arrived;
    node_t *nd = ctx;
    ps_coord_t src; uint32_t seq;
    if (bits & PS_OUT_NEURAL) {
        if (ps_st_parse_mc(p, &src, &seq)) { ps_seqchk(&nd->mc_chk[ps_node_index(src, D)], seq, 32); nd->mc_rx++; }
        else nd->bad++;
    }
    if (bits & PS_OUT_MONITOR) {
        if (ps_st_parse_p2p(p, nd->disc.c, &src, &seq)) { ps_seqchk(&nd->p2p_chk[ps_node_index(src, D)], seq, 20); nd->p2p_rx++; }
        else nd->bad++;
    }
}

static void wire(int a, int pa, int b, int pb) {
    C[a][pa] = (chan_t){ .wired = true, .dn = b, .dp = pb };
    C[b][pb] = (chan_t){ .wired = true, .dn = a, .dp = pa };
}

/* Cut the wire on node a's port pa, both directions (what is already on it still arrives). */
static void cut(int a, int pa) {
    chan_t *c = &C[a][pa];
    C[c->dn][c->dp].wired = false;
    c->wired = false;
}

static void setup_torus(ps_dims_t d, double mc_rate, double p2p_rate) {
    memset(N, 0, sizeof N); memset(C, 0, sizeof C);
    D = d; nn = d.w * d.h; tick = 10000; now = tick / 10;
    for (int i = 0; i < nn; i++) {
        node_t *nd = &N[i];
        nd->id = i; nd->nonce = 0x5000u + (uint32_t)i * 0x01030507u;
        for (uint8_t p = 0; p < 4; p++) ps_lp_init(&nd->lp[p], nd->nonce, p, SLOTS, now);
        ps_disc_init(&nd->disc);
        ps_sw_init(&nd->sw, &RT[i], deliver, nd);
        nd->mc_rate = mc_rate; nd->p2p_rate = p2p_rate;
    }
    ps_disc_set_root(&N[0].disc, d);
    for (int i = 0; i < nn; i++) {
        ps_coord_t c = ps_node_coord((unsigned)i, d);
        ps_coord_t e = ps_neighbor(c, PS_E, d), n = ps_neighbor(c, PS_N, d);
        if (d.w > 1) wire(i, PS_E, (int)ps_node_index(e, d), PS_W);
        if (d.h > 1) wire(i, PS_N, (int)ps_node_index(n, d), PS_S);
    }
}

static void build(node_t *nd) {
    ps_rt_init(&RT[nd->id]);
    ps_mcast_build(&RT[nd->id], nd->disc.c, D, ps_all_nodes(D), ps_all_nodes(D), 0);
    ps_rt_compile(&RT[nd->id]);
    ps_sw_set_node(&nd->sw, nd->disc.c, D);
    nd->built = true;
}

static void send(int n, int p, const ps_packet_t *pk) {
    chan_t *ch = &C[n][p];
    if (!ch->wired) return;
    CHECK(ch->tail - ch->head < QMAX);
    ch->q[ch->tail % QMAX] = (item_t){ tick + 1, *pk };
    ch->tail++;
}

static void on_rx(int n, int p, const ps_packet_t *pk) {
    node_t *nd = &N[n];
    ps_linkproto_t *lp = &nd->lp[p];
    uint32_t ups = lp->ups;
    ps_lp_event_t ev = ps_lp_rx(lp, pk, now);
    if (lp->ups != ups && nd->disc.known) nd->coord_due[p] = true;
    if (ev == PS_LP_RX_COORD) {
        if (ps_disc_on_coord(&nd->disc, (uint8_t)p, pk)) {
            build(nd);
            for (int q = 0; q < 4; q++) nd->coord_due[q] = true;
        }
    } else if (ev == PS_LP_RX_DATA) {
        CHECK(ps_sw_input(&nd->sw, (uint8_t)p, pk));       /* credits guarantee room */
    }
}

static void step(void) {
    for (int n = 0; n < nn; n++) {
        node_t *nd = &N[n];
        if (nd->disc.known && !nd->built) build(nd);        /* the root */
        for (int p = 0; p < 4; p++) {
            ps_linkproto_t *lp = &nd->lp[p];
            ps_lp_tick(lp, now);
            int b = 2;
            ps_packet_t pk;
            while (b > 0 && ps_lp_ctrl_next(lp, now, &pk)) { send(n, p, &pk); ps_lp_ctrl_sent(lp, now); b--; }
            if (b > 0 && nd->coord_due[p] && nd->disc.known && lp->state == PS_LS_UP) {
                pk = ps_disc_packet(&nd->disc, (uint8_t)p); send(n, p, &pk); nd->coord_due[p] = false; b--;
            }
            const ps_packet_t *op;
            while (b > 0 && ps_lp_can_send(lp) && (op = ps_sw_out_peek(&nd->sw, (uint8_t)p))) {
                send(n, p, op); ps_sw_out_pop(&nd->sw, (uint8_t)p); ps_lp_data_sent(lp, now); b--;
            }
        }
    }
    for (int n = 0; n < nn; n++) for (int p = 0; p < 4; p++) {
        chan_t *ch = &C[n][p];
        while (ch->head != ch->tail && ch->q[ch->head % QMAX].at <= tick) {
            ps_packet_t pk = ch->q[ch->head % QMAX].p; ch->head++;
            on_rx(ch->dn, ch->dp, &pk);
        }
    }
    for (int n = 0; n < nn; n++) {
        node_t *nd = &N[n];
        if (nd->built) {
            nd->mc_acc += nd->mc_rate / 10.0;
            while (nd->mc_acc >= 1.0) {
                ps_packet_t pk = ps_st_mc(nd->disc.c, nd->mc_seq);
                if (!ps_sw_inject(&nd->sw, &pk)) { nd->inj_blocked++; nd->mc_acc = 0; break; }
                nd->mc_seq++; nd->mc_acc -= 1.0;
            }
            nd->p2p_acc += nd->p2p_rate / 10.0;
            while (nd->p2p_acc >= 1.0 && nn > 1) {
                unsigned dst = nd->p2p_next % (unsigned)nn;
                if (dst == (unsigned)n) { nd->p2p_next++; continue; }
                ps_packet_t pk = ps_st_p2p(nd->disc.c, ps_node_coord(dst, D), nd->p2p_seq[dst]);
                if (!ps_sw_inject(&nd->sw, &pk)) { nd->inj_blocked++; nd->p2p_acc = 0; break; }
                nd->p2p_seq[dst]++; nd->p2p_next++; nd->p2p_acc -= 1.0;
            }
        }
        uint8_t freed[4] = {0, 0, 0, 0}, up = 0;
        for (int p = 0; p < 4; p++) if (nd->lp[p].state == PS_LS_UP) up |= (uint8_t)(1u << p);
        ps_sw_set_up(&nd->sw, link_state_to_switch ? up : 0x0F);
        ps_sw_step(&nd->sw, now, freed);
        for (int p = 0; p < 4; p++) if (ps_sw_outq_len(&nd->sw.out[p]) > PS_SW_OUTQ) { CHECK(0); break; }
        for (int p = 0; p < 4; p++) while (freed[p]--) ps_lp_rx_freed(&nd->lp[p]);
    }
    tick++; now = tick / 10;
}
static void run(unsigned ms) { for (unsigned i = 0; i < ms * 10u; i++) step(); }

static void expect_clean_delivery(uint32_t min_mc, uint32_t min_p2p) {
    for (int d = 0; d < nn; d++) {
        node_t *nd = &N[d];
        CHECK(nd->built);
        CHECK_EQ(nd->bad, 0);
        CHECK_EQ(nd->sw.drop_blocked, 0); CHECK_EQ(nd->sw.drop_noroute, 0); CHECK_EQ(nd->sw.drop_host, 0);
        CHECK_EQ(nd->sw.drop_down, 0); CHECK_EQ(nd->sw.rerouted, 0); CHECK_EQ(nd->sw.swapped, 0);
        for (int s = 0; s < nn; s++) {
            CHECK_EQ(nd->mc_chk[s].lost, 0); CHECK_EQ(nd->mc_chk[s].dup, 0);
            CHECK(nd->mc_chk[s].ok >= min_mc);                  /* spikes from every source, incl. itself */
            if (s != d) { CHECK_EQ(nd->p2p_chk[s].lost, 0); CHECK_EQ(nd->p2p_chk[s].dup, 0); CHECK(nd->p2p_chk[s].ok >= min_p2p); }
            else CHECK_EQ(nd->p2p_chk[s].ok, 0);
        }
        for (int p = 0; p < 4; p++) { CHECK_EQ(nd->lp[p].rx_overflow, 0); CHECK_EQ(nd->lp[p].downs, 0); }
    }
}

int main(void) {
    /* 1. 2x2 torus: each node broadcasts 1 spike/ms and sends 1 P2P packet/ms. */
    setup_torus((ps_dims_t){2, 2}, 1.0, 1.0);
    run(3000);
    expect_clean_delivery(2800, 900);
    for (int i = 0; i < 4; i++) CHECK_EQ(RT[i].n_entries, 4);
    /* P2P to the diagonal node is forwarded by an intermediate router (X then Y):
     * (0,0) -> (1,1) goes E to (1,0), which forwards N. */
    CHECK(N[1].sw.fwd[PS_N] > 0);
    /* Link load: each broadcast spike takes 3 link hops, each P2P packet on average
     * (1 + 1 + 2) / 3 hops. Nothing may circulate: total forwards must match. */
    {
        double spikes = 0, p2p = 0, fwd = 0;
        for (int i = 0; i < 4; i++) {
            spikes += N[i].mc_seq;
            for (int k = 0; k < 4; k++) { p2p += N[i].p2p_seq[k]; fwd += N[i].sw.fwd[k]; }
        }
        double expect = 3.0 * spikes + (4.0 / 3.0) * p2p;
        CHECK(fwd <= expect * 1.02 && fwd >= expect * 0.98);
    }

    /* 1b. Stray MC packets (keys in no table, e.g. left over from older firmware):
     *     with default routing off they are dropped at the first router and counted;
     *     with it on, on a 2-wide torus, they would circulate forever. */
    for (int mode = 0; mode < 2; mode++) {
        setup_torus((ps_dims_t){2, 2}, 1.0, 1.0);
        run(500);
        for (int i = 0; i < 4; i++) N[i].sw.default_route = (mode == 1);
        uint32_t stray = ps_mc_key(9, 9, 0, 3, 0);              /* no node sources this */
        ps_rt_add(&RT[0], stray, PS_MC_POP_KEYMASK, PS_OUT_E);  /* only (0,0) sends it, East */
        ps_rt_compile(&RT[0]);
        for (int k = 0; k < 20; k++) { ps_packet_t pk = ps_packet_make_payload(PS_PKT_MC, 0, stray | (uint32_t)k, 0); CHECK(ps_sw_inject(&N[0].sw, &pk)); }
        uint32_t f0 = 0, f1 = 0;
        for (int i = 0; i < 4; i++) for (int k = 0; k < 4; k++) f0 += N[i].sw.fwd[k];
        run(1000);
        for (int i = 0; i < 4; i++) for (int k = 0; k < 4; k++) f1 += N[i].sw.fwd[k];
        uint32_t normal = (uint32_t)(1000 * 4 * (3.0 + 4.0 / 3.0));     /* this second's legitimate forwards */
        if (mode == 0) {
            CHECK_EQ(N[1].sw.drop_noroute, 20);                 /* (1,0) drops all 20 */
            CHECK(f1 - f0 < normal * 1.02 + 20);                /* no extra load */
            N[1].sw.drop_noroute = 0;                           /* expected; the rest must be clean */
            expect_clean_delivery(900, 200);
        } else {
            CHECK(f1 - f0 > normal + 1000);                     /* the loop: line-rate circulation */
            printf("default routing on a 2x2 with 20 stray packets: %u forwards in 1 s (legitimate ~%u)\n", f1 - f0, normal);
        }
    }

    /* 2. 4x4 torus, 16 nodes: 0.5 spike/ms broadcast and 0.5 P2P/ms per node. */
    setup_torus((ps_dims_t){4, 4}, 0.5, 0.5);
    run(3000);
    expect_clean_delivery(1300, 80);
    unsigned max_entries = 0;
    for (int i = 0; i < 16; i++) if (RT[i].n_entries > max_entries) max_entries = RT[i].n_entries;
    CHECK(max_entries <= 16);

    /* 3. Overload: 2x2 at 15 spikes/ms per node. Some links need ~30/ms against a
     *    ~20/ms capacity. Backpressure must throttle the sources; any drop is a
     *    counted SpiNNaker-style timeout drop; the fabric must keep moving. */
    setup_torus((ps_dims_t){2, 2}, 15.0, 1.0);
    run(3000);
    uint32_t inj = 0, dropped = 0, bad = 0;
    for (int i = 0; i < 4; i++) { inj += N[i].inj_blocked; dropped += N[i].sw.drop_blocked; bad += N[i].bad; }
    CHECK(inj > 0);                                         /* backpressure reached the sources */
    CHECK_EQ(bad, 0);
    uint32_t rx0 = N[3].mc_rx;
    run(500);
    CHECK(N[3].mc_rx - rx0 > 500 * 8);                      /* no deadlock: still delivering */
    for (int i = 0; i < 4; i++) for (int p = 0; p < 4; p++) CHECK_EQ(N[i].lp[p].rx_overflow, 0);
    /* back to a sustainable rate: from now on, zero new losses */
    for (int i = 0; i < 4; i++) { N[i].mc_rate = 1.0; }
    run(500);                                               /* drain */
    uint32_t lost_before = 0, lost_after = 0;
    for (int d = 0; d < 4; d++) for (int s = 0; s < 4; s++) lost_before += N[d].mc_chk[s].lost + N[d].p2p_chk[s].lost;
    run(2000);
    for (int d = 0; d < 4; d++) for (int s = 0; s < 4; s++) lost_after += N[d].mc_chk[s].lost + N[d].p2p_chk[s].lost;
    CHECK_EQ(lost_after, lost_before);
    printf("overload 2x2: injection throttled %u times, %u timeout drops (all counted)\n", inj, dropped);

    /* 4. Overload on a 4x4: longer multicast paths, more chances for cyclic
     *    head-of-line waits. The fabric must keep delivering and recover. */
    setup_torus((ps_dims_t){4, 4}, 6.0, 1.0);
    run(2000);
    inj = dropped = bad = 0;
    for (int i = 0; i < 16; i++) { inj += N[i].inj_blocked; dropped += N[i].sw.drop_blocked; bad += N[i].bad; }
    CHECK(inj > 0); CHECK_EQ(bad, 0);
    uint32_t rx5 = N[5].mc_rx;
    run(500);
    CHECK(N[5].mc_rx - rx5 > 500 * 2);
    for (int i = 0; i < 16; i++) N[i].mc_rate = 0.3;
    run(500);
    lost_before = 0;
    for (int d = 0; d < 16; d++) for (int s = 0; s < 16; s++) lost_before += N[d].mc_chk[s].lost + N[d].p2p_chk[s].lost;
    run(2000);
    lost_after = 0;
    for (int d = 0; d < 16; d++) for (int s = 0; s < 16; s++) lost_after += N[d].mc_chk[s].lost + N[d].p2p_chk[s].lost;
    CHECK_EQ(lost_after, lost_before);
    for (int i = 0; i < 16; i++) for (int p = 0; p < 4; p++) CHECK_EQ(N[i].lp[p].rx_overflow, 0);
    printf("overload 4x4: injection throttled %u times, %u timeout drops (all counted)\n", inj, dropped);

    /* 5. A 2x2 with one wrap link missing (a ribbon not fitted): (1,0) E to (0,0) W, cut before power-up.
     *    Every P2P pair still has a shortest path, so P2P must lose nothing. (1,0)'s broadcast tree leaves
     *    East; on a ring two wide, West reaches the same node over the other wire, so it goes West and every
     *    spike still arrives everywhere. Run twice: as before (the switch believes the link is up), then
     *    with link state. */
    for (int mode = 0; mode < 2; mode++) {
        link_state_to_switch = (mode == 1);
        setup_torus((ps_dims_t){2, 2}, 1.0, 1.0);
        cut(1, PS_E);
        run(3000);
        uint32_t p2p_lost = 0, p2p_ok = 0, blocked = 0, inj_b = 0;
        for (int d = 0; d < 4; d++) {
            CHECK(N[d].built); CHECK_EQ(N[d].bad, 0);
            blocked += N[d].sw.drop_blocked; inj_b += N[d].inj_blocked;
            for (int s = 0; s < 4; s++) if (s != d) { p2p_lost += N[d].p2p_chk[s].lost; p2p_ok += N[d].p2p_chk[s].ok; }
        }
        if (mode == 0) {
            CHECK(p2p_lost > 0 || p2p_ok < 12 * 900);         /* P2P into the dead port: lost */
            CHECK(blocked > 0);                               /* ... after waiting PS_SW_BLOCK_MS each */
            printf("2x2 without one wrap link, as before: %u P2P received, %u lost, %u timeout drops, injection throttled %u times\n",
                   p2p_ok, p2p_lost, blocked, inj_b);
            continue;
        }
        for (int d = 0; d < 4; d++) {
            CHECK_EQ(N[d].sw.drop_blocked, 0); CHECK_EQ(N[d].sw.drop_noroute, 0); CHECK_EQ(N[d].inj_blocked, 0);
            for (int s = 0; s < 4; s++) {
                CHECK_EQ(N[d].mc_chk[s].lost, 0); CHECK_EQ(N[d].mc_chk[s].dup, 0);
                CHECK(N[d].mc_chk[s].ok >= 2800);                             /* behind the cut too */
                if (s != d) { CHECK_EQ(N[d].p2p_chk[s].lost, 0); CHECK_EQ(N[d].p2p_chk[s].dup, 0); CHECK(N[d].p2p_chk[s].ok >= 900); }
            }
        }
        CHECK_EQ(N[1].sw.swapped, N[1].mc_seq);              /* every one of (1,0)'s spikes, over the other wire */
        CHECK(N[1].sw.rerouted > 0);                          /* (1,0) to (0,0) and (0,1): West instead */
        for (int d = 0; d < 4; d++) CHECK_EQ(N[d].sw.drop_down, 0);
        CHECK(N[0].sw.swapped == 0 && N[2].sw.swapped == 0 && N[3].sw.swapped == 0);
        printf("2x2 without one wrap link, with link state: %u P2P received, 0 lost, 0 timeout drops; (1,0) rerouted %u P2P and sent %u spikes over the other wire, 0 lost\n",
               p2p_ok, N[1].sw.rerouted, N[1].sw.swapped);
    }

    /* 6. The same link cut while running: once the link protocol has called it down (PS_LP_TIMEOUT_MS),
     *    no further P2P is lost and nothing waits on it. */
    setup_torus((ps_dims_t){2, 2}, 1.0, 1.0);
    run(500);
    expect_clean_delivery(400, 100);
    cut(1, PS_E);
    run(500);                                                 /* detect it; what was in flight is lost */
    CHECK(N[1].lp[PS_E].state != PS_LS_UP); CHECK(N[0].lp[PS_W].state != PS_LS_UP);
    uint32_t p2p0 = 0, p2p1 = 0, blk0 = 0, blk1 = 0, ok0 = 0, ok1 = 0, mcl0 = 0, mcl1 = 0, mok0[16], dn0 = 0, dn1 = 0;
    for (int d = 0; d < 4; d++) {
        blk0 += N[d].sw.drop_blocked; dn0 += N[d].sw.drop_down;
        for (int s = 0; s < 4; s++) { p2p0 += N[d].p2p_chk[s].lost; ok0 += N[d].p2p_chk[s].ok; mcl0 += N[d].mc_chk[s].lost; mok0[d * 4 + s] = N[d].mc_chk[s].ok; }
    }
    run(2000);
    for (int d = 0; d < 4; d++) {
        blk1 += N[d].sw.drop_blocked; dn1 += N[d].sw.drop_down;
        for (int s = 0; s < 4; s++) {
            p2p1 += N[d].p2p_chk[s].lost; ok1 += N[d].p2p_chk[s].ok; mcl1 += N[d].mc_chk[s].lost;
            CHECK(N[d].mc_chk[s].ok - mok0[d * 4 + s] >= 1990);  /* every spike, every pair, the whole 2 s */
        }
    }
    CHECK_EQ(p2p1, p2p0); CHECK_EQ(blk1, blk0); CHECK_EQ(mcl1, mcl0); CHECK_EQ(dn1, dn0);
    CHECK(ok1 - ok0 >= 4 * 1990);                             /* 1 P2P/ms from each node, the whole 2 s */
    printf("2x2, wrap link cut while running: %u P2P and %u spikes lost while it was detected, none after\n", p2p0, mcl0);

    /* 7. 4x4, one link cut: (1,1) E to (2,1) W. Some pairs have no shortest path around it (a step of one
     *    with that link as its only way), and a packet that started round one way can reach such a step.
     *    Each node takes the first working shortest-path port, so walk that choice here: the pairs it
     *    delivers must lose nothing, the others get nothing, every drop is counted at once, and nothing waits. */
    setup_torus((ps_dims_t){4, 4}, 0.5, 0.5);
    cut(5, PS_E);
    run(3000);
    unsigned undeliverable = 0;
    for (int s = 0; s < 16; s++) for (int d = 0; d < 16; d++) {
        if (s == d) continue;
        ps_coord_t c = ps_node_coord((unsigned)s, D), t = ps_node_coord((unsigned)d, D);
        bool reach = true;
        for (int hop = 0; hop < 8 && !ps_coord_eq(c, t); hop++) {
            int i = (int)ps_node_index(c, D);
            uint8_t up = (i == 5) ? (uint8_t)(0x0F & ~(1u << PS_E)) : (i == 6) ? (uint8_t)(0x0F & ~(1u << PS_W)) : 0x0F;
            uint8_t p = ps_xy_next_port_up(c, t, D, up);
            if (!(up & (1u << p))) { reach = false; break; }
            c = ps_neighbor(c, (ps_port_t)p, D);
        }
        CHECK_EQ(N[d].p2p_chk[s].lost, 0); CHECK_EQ(N[d].p2p_chk[s].dup, 0);
        if (reach) CHECK(N[d].p2p_chk[s].ok >= 80);
        else { CHECK_EQ(N[d].p2p_chk[s].ok, 0); undeliverable++; }
    }
    uint32_t down4 = 0;
    for (int i = 0; i < 16; i++) {
        CHECK_EQ(N[i].sw.drop_blocked, 0); CHECK_EQ(N[i].bad, 0); down4 += N[i].sw.drop_down;
        CHECK_EQ(N[i].sw.swapped, 0);                         /* no ring here is two wide */
    }
    CHECK(down4 > 0);
    printf("4x4 without one link: %u of 240 P2P pairs have no working shortest path; %u outputs dropped at once, 0 timeout drops\n",
           undeliverable, down4);

    /* 8. 2x2 with both ribbons out: every wrap link cut, E-W and N-S. Each pair of neighbours keeps one
     *    wire; everything, P2P and spikes, must arrive, with nothing dropped. */
    setup_torus((ps_dims_t){2, 2}, 1.0, 1.0);
    cut(1, PS_E); cut(3, PS_E); cut(2, PS_N); cut(3, PS_N);
    run(3000);
    uint32_t sw8 = 0;
    for (int d = 0; d < 4; d++) {
        CHECK(N[d].built); CHECK_EQ(N[d].bad, 0);
        CHECK_EQ(N[d].sw.drop_blocked, 0); CHECK_EQ(N[d].sw.drop_down, 0); CHECK_EQ(N[d].sw.drop_noroute, 0);
        CHECK_EQ(N[d].inj_blocked, 0);
        sw8 += N[d].sw.swapped;
        for (int s = 0; s < 4; s++) {
            CHECK_EQ(N[d].mc_chk[s].lost, 0); CHECK_EQ(N[d].mc_chk[s].dup, 0); CHECK(N[d].mc_chk[s].ok >= 2800);
            if (s != d) { CHECK_EQ(N[d].p2p_chk[s].lost, 0); CHECK_EQ(N[d].p2p_chk[s].dup, 0); CHECK(N[d].p2p_chk[s].ok >= 900); }
        }
    }
    CHECK(sw8 > 0);
    printf("2x2 with both ribbons out: everything delivered, 0 lost; %u outputs over the other wire\n", sw8);

    /* 9. 4x2 (4 wide, 2 high): the 2-high ring swaps, the 4-wide ring cannot. Cut (1,0) N to (1,1) S: every
     *    spike still arrives. Then also cut (1,0) E to (2,0) W: spikes needing it are dropped and counted. */
    for (int mode = 0; mode < 2; mode++) {
        setup_torus((ps_dims_t){4, 2}, 0.5, 0.5);
        cut(1, PS_N);
        if (mode == 1) cut(1, PS_E);
        run(3000);
        uint32_t swp = 0, dn = 0, blk = 0, mlost = 0, mmissing = 0;
        for (int d = 0; d < 8; d++) {
            CHECK_EQ(N[d].bad, 0); swp += N[d].sw.swapped; dn += N[d].sw.drop_down; blk += N[d].sw.drop_blocked;
            for (int s = 0; s < 8; s++) { mlost += N[d].mc_chk[s].lost; CHECK_EQ(N[d].mc_chk[s].dup, 0); if (N[d].mc_chk[s].ok < 1300) mmissing++; }
        }
        CHECK(swp > 0); CHECK_EQ(blk, 0); CHECK_EQ(mlost, 0);
        if (mode == 0) { CHECK_EQ(dn, 0); CHECK_EQ(mmissing, 0); }
        else { CHECK(dn > 0); CHECK(mmissing > 0); }
        printf("4x2, %s: %u outputs over the other wire, %u dropped at once, %u of 64 source-destination pairs without spikes\n",
               mode ? "N-S and E-W links cut" : "an N-S link cut", swp, dn, mmissing);
    }
    return CHECK_DONE();
}
