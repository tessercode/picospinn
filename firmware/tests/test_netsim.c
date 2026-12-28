/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Network simulation of the link protocol, coordinate discovery and test
 * traffic: whole nodes with four ports, links with latency and limited
 * bandwidth, a configurable consumer, and fault injection. 100 us time
 * steps, 2 packets per step per direction (~20 packets/ms, about a 1 Mbit/s
 * link), one step of latency per hop.
 * The same scenarios are then run on the breadboard (M3, M4).
 */
#include "check.h"
#include <string.h>
#include "picospinn/linkproto.h"
#include "picospinn/disc.h"
#include "picospinn/traffic.h"

#define MAXN 4
#define QMAX 4096
#define SLOTS 48                            /* what the firmware advertises */

typedef struct { uint32_t at; ps_packet_t p; } item_t;
typedef struct {
    bool wired; int dn, dp;                 /* destination node/port */
    item_t q[QMAX]; unsigned head, tail;
} chan_t;

typedef struct {
    uint32_t nonce;
    ps_linkproto_t lp[4];
    ps_tt_gen_t gen[4];
    ps_tt_chk_t chk[4];
    uint32_t pending[4], seen_ups[4], max_occ[4], dropped[4], data_rx[4];
    bool coord_due[4];
    ps_disc_t disc;
    int consume;                            /* packets per ms per port; <0 = unlimited */
    bool traffic;
} node_t;

static node_t N[MAXN];
static chan_t C[MAXN][4];
static int nn;
static uint32_t tick;                       /* 100 us steps */
static uint32_t now;                        /* ms, = tick / 10, what the protocol sees */
static int budget = 2;                      /* packets per step per direction */
static unsigned latency = 1;                /* steps */
static unsigned drop_ctrl_pct, drop_any_permille;

static void wire(int a, int pa, int b, int pb) {
    C[a][pa].wired = true; C[a][pa].dn = b; C[a][pa].dp = pb;
    C[b][pb].wired = true; C[b][pb].dn = a; C[b][pb].dp = pa;
}

static void setup(int n) {
    memset(N, 0, sizeof N); memset(C, 0, sizeof C);
    nn = n; tick = 10000; now = tick / 10; budget = 2; latency = 1; drop_ctrl_pct = 0; drop_any_permille = 0;
    for (int i = 0; i < n; i++) {
        N[i].nonce = 0x1000u + (uint32_t)i * 0x01010101u;
        for (uint8_t p = 0; p < 4; p++) {
            ps_lp_init(&N[i].lp[p], N[i].nonce, p, SLOTS, now);
            ps_tt_gen_init(&N[i].gen[p], ps_tt_stream_nonce(N[i].nonce, p));
        }
        ps_disc_init(&N[i].disc);
        N[i].consume = -1; N[i].traffic = true;
    }
    ps_disc_set_root(&N[0].disc, (ps_dims_t){2, 2});
}

static void send(int n, int p, const ps_packet_t *pk) {
    chan_t *ch = &C[n][p];
    if (!ch->wired) return;
    if (drop_any_permille && rnd() % 1000 < drop_any_permille) return;
    if (drop_ctrl_pct && ps_lp_is_link_ctrl(pk) && rnd() % 100 < drop_ctrl_pct) return;
    ch->q[ch->tail % QMAX] = (item_t){ tick + latency, *pk };
    ch->tail++;
}

static void on_rx(int n, int p, const ps_packet_t *pk) {
    node_t *nd = &N[n];
    ps_linkproto_t *lp = &nd->lp[p];
    uint32_t ups = lp->ups;
    ps_lp_event_t ev = ps_lp_rx(lp, pk, now);
    if (lp->ups != ups) {                    /* link (re)started */
        nd->pending[p] = 0;
        ps_tt_chk_init(&nd->chk[p], ps_tt_stream_nonce(lp->peer_nonce, lp->peer_port));
        if (nd->disc.known) nd->coord_due[p] = true;
    }
    switch (ev) {
    case PS_LP_RX_COORD:
        if (ps_disc_on_coord(&nd->disc, (uint8_t)p, pk))
            for (int q = 0; q < 4; q++) if (nd->lp[q].state == PS_LS_UP) nd->coord_due[q] = true;
        break;
    case PS_LP_RX_DATA:
        ps_tt_check(&nd->chk[p], pk);
        nd->pending[p]++; nd->data_rx[p]++;
        if (lp->rx_occupied > nd->max_occ[p]) nd->max_occ[p] = lp->rx_occupied;
        break;
    case PS_LP_RX_DROPPED: nd->dropped[p]++; break;
    default: break;
    }
}

static void step(void) {
    for (int n = 0; n < nn; n++) for (int p = 0; p < 4; p++) {
        node_t *nd = &N[n]; ps_linkproto_t *lp = &nd->lp[p];
        ps_lp_tick(lp, now);
        int b = budget;
        ps_packet_t pk;
        while (b > 0 && ps_lp_ctrl_next(lp, now, &pk)) { send(n, p, &pk); ps_lp_ctrl_sent(lp, now); b--; }
        if (b > 0 && nd->coord_due[p] && lp->state == PS_LS_UP) {
            pk = ps_disc_packet(&nd->disc, (uint8_t)p); send(n, p, &pk); nd->coord_due[p] = false; b--;
        }
        while (b > 0 && nd->traffic && ps_lp_can_send(lp)) {
            pk = ps_tt_peek(&nd->gen[p]); ps_tt_commit(&nd->gen[p]);
            send(n, p, &pk); ps_lp_data_sent(lp, now); b--;
        }
    }
    for (int n = 0; n < nn; n++) for (int p = 0; p < 4; p++) {
        chan_t *ch = &C[n][p];
        while (ch->head != ch->tail && ch->q[ch->head % QMAX].at <= tick) {
            ps_packet_t pk = ch->q[ch->head % QMAX].p; ch->head++;
            on_rx(ch->dn, ch->dp, &pk);
        }
    }
    bool ms_edge = (tick % 10) == 9;
    for (int n = 0; n < nn; n++) for (int p = 0; p < 4; p++) {
        node_t *nd = &N[n];
        int k = nd->consume < 0 ? (int)nd->pending[p] : (ms_edge ? nd->consume : 0);  /* consume: per ms */
        while (k-- > 0 && nd->pending[p]) { nd->pending[p]--; ps_lp_rx_freed(&nd->lp[p]); }
    }
    tick++;
    now = tick / 10;
}

static void run(unsigned ms) { for (unsigned i = 0; i < ms * 10u; i++) step(); }

static uint32_t sum_ok(int n, int p) { return N[n].chk[p].ok; }

static void expect_clean(int n, int p) {
    CHECK_EQ(N[n].chk[p].lost, 0); CHECK_EQ(N[n].chk[p].bad, 0); CHECK_EQ(N[n].chk[p].dup, 0);
    CHECK_EQ(N[n].lp[p].rx_overflow, 0); CHECK_EQ(N[n].dropped[p], 0);
    CHECK(N[n].max_occ[p] <= SLOTS);
}

int main(void) {
    /* 1. Two nodes, one link: (0,0).E <-> (1,0).W  (wires 1-4 of docs/04) */
    setup(2);
    wire(0, PS_E, 1, PS_W);
    run(200);
    CHECK_EQ(N[0].lp[PS_E].state, PS_LS_UP); CHECK_EQ(N[1].lp[PS_W].state, PS_LS_UP);
    CHECK_EQ(N[0].lp[PS_N].state, PS_LS_TRAIN);                 /* unwired ports stay down */
    CHECK_EQ(N[0].lp[PS_E].peer_port, PS_W); CHECK_EQ(N[1].lp[PS_W].peer_port, PS_E);
    CHECK(!N[0].lp[PS_E].looped);
    CHECK(N[1].disc.known); CHECK_EQ(N[1].disc.c.x, 1); CHECK_EQ(N[1].disc.c.y, 0);
    uint32_t a0 = sum_ok(1, PS_W);
    run(2000);
    uint32_t got = sum_ok(1, PS_W) - a0;
    CHECK(got > 2000 * 17);                                      /* near the 20/ms budget */
    expect_clean(1, PS_W); expect_clean(0, PS_E);
    CHECK_EQ(N[0].lp[PS_E].downs, 0); CHECK_EQ(N[0].lp[PS_E].ups, 1);

    /* 2. Slow consumer: 2 packets/ms. Credits must throttle the sender: no overflow, no loss. */
    setup(2); wire(0, PS_E, 1, PS_W);
    N[1].consume = 2;
    run(3000);
    expect_clean(1, PS_W);
    CHECK(N[1].max_occ[PS_W] <= SLOTS);
    CHECK(N[1].chk[PS_W].ok > 2 * 2700 && N[1].chk[PS_W].ok <= 2 * 3000 + SLOTS);
    CHECK_EQ(N[0].lp[PS_E].downs, 0);                            /* slow is not stalled */

    /* 3. Lost CREDIT/HELLO messages (20 %): cumulative counters heal; no loss, no overflow. */
    setup(2); wire(0, PS_E, 1, PS_W);
    drop_ctrl_pct = 20; N[1].consume = 4;
    run(4000);
    expect_clean(1, PS_W);
    CHECK(N[1].chk[PS_W].ok > 4 * 3000);

    /* 4. Random loss of any packet (0.1 %, like parity failures): the link keeps going,
     *    data losses are detected, and credit leaks are recovered by retraining. */
    setup(2); wire(0, PS_E, 1, PS_W);
    drop_any_permille = 1;
    run(6000);
    uint32_t before = sum_ok(1, PS_W);
    run(1000);
    CHECK(sum_ok(1, PS_W) - before > 1000 * 17);                 /* full speed at the end: no credit leak */
    CHECK(N[1].chk[PS_W].lost > 0);                              /* losses were noticed... */
    CHECK(N[1].lp[PS_W].lost_in_transit > 0);                    /* ...and their credits recovered */
    CHECK_EQ(N[1].chk[PS_W].bad, 0);
    CHECK_EQ(N[1].lp[PS_W].rx_overflow, 0);
    CHECK(N[0].lp[PS_E].downs <= 2);                             /* no stall-and-retrain cycle */

    /* 5. Peer restart: node 1 reboots; both sides retrain and traffic resumes. */
    setup(2); wire(0, PS_E, 1, PS_W);
    run(500);
    for (uint8_t p = 0; p < 4; p++) ps_lp_init(&N[1].lp[p], N[1].nonce, p, SLOTS, now);
    ps_disc_init(&N[1].disc);
    run(500);
    CHECK_EQ(N[0].lp[PS_E].state, PS_LS_UP); CHECK_EQ(N[1].lp[PS_W].state, PS_LS_UP);
    CHECK(N[0].lp[PS_E].downs >= 1);
    CHECK(N[1].disc.known); CHECK_EQ(N[1].disc.c.x, 1);
    before = sum_ok(1, PS_W); run(500);
    CHECK(sum_ok(1, PS_W) - before > 500 * 17);
    CHECK_EQ(N[1].lp[PS_W].rx_overflow, 0); CHECK_EQ(N[1].chk[PS_W].bad, 0);

    /* 6. Loopback (the M2 wiring): N wired to S on one node. */
    setup(1); wire(0, PS_N, 0, PS_S);
    run(300);
    CHECK_EQ(N[0].lp[PS_N].state, PS_LS_UP); CHECK(N[0].lp[PS_N].looped);
    expect_clean(0, PS_N); expect_clean(0, PS_S);
    CHECK(N[0].chk[PS_S].ok > 200 * 17);

    /* 7. Full 2x2 torus, the 8 links of docs/04-phase1-wiring.md.
     *    Nodes: 0=(0,0) root, 1=(1,0), 2=(0,1), 3=(1,1). */
    setup(4);
    wire(0, PS_E, 1, PS_W);  /* L1 */  wire(1, PS_E, 0, PS_W);  /* L2 */
    wire(2, PS_E, 3, PS_W);  /* L3 */  wire(3, PS_E, 2, PS_W);  /* L4 */
    wire(0, PS_N, 2, PS_S);  /* L5 */  wire(2, PS_N, 0, PS_S);  /* L6 */
    wire(1, PS_N, 3, PS_S);  /* L7 */  wire(3, PS_N, 1, PS_S);  /* L8 */
    run(300);
    const uint8_t want[4][2] = { {0,0}, {1,0}, {0,1}, {1,1} };
    for (int n = 0; n < 4; n++) {
        CHECK(N[n].disc.known);
        CHECK_EQ(N[n].disc.c.x, want[n][0]); CHECK_EQ(N[n].disc.c.y, want[n][1]);
        CHECK_EQ(N[n].disc.conflicts, 0);
        for (int p = 0; p < 4; p++) {
            CHECK_EQ(N[n].lp[p].state, PS_LS_UP);
            CHECK_EQ(N[n].lp[p].peer_port, ps_opposite((ps_port_t)p));   /* wiring check */
        }
    }
    run(2000);
    for (int n = 0; n < 4; n++) for (int p = 0; p < 4; p++) { expect_clean(n, p); CHECK(N[n].chk[p].ok > 2000 * 17); }

    /* 8. A crossed wiring (E wired to E) is visible as a peer-port mismatch. */
    setup(2); wire(0, PS_E, 1, PS_E);
    run(200);
    CHECK_EQ(N[0].lp[PS_E].state, PS_LS_UP);
    CHECK(N[0].lp[PS_E].peer_port != ps_opposite(PS_E));
    CHECK(N[1].disc.known && N[1].disc.c.x == 1);                /* E-E: (0,0)'s east is (1,0)... */
    /* ...but node 1 heard it on its E port, so it concludes it is west of (0,0): x = w-1 = 1 on
     * a 2-wide torus; on wider tori this would be wrong, which is why the port check matters. */
    return CHECK_DONE();
}
