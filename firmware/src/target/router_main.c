/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * PicoSpinn router firmware, milestone M5.
 *
 * Link layer as in picospinn_node (training, credits, discovery). Every data
 * packet now goes through the switch (picospinn/switch.h): MC spikes through
 * the key/mask table, P2P by XY on the destination. Each node builds its own
 * multicast table once it knows its coordinate (picospinn/mcast.h).
 *
 * Test traffic from every node:
 *   MC  spikes broadcast to all nodes, itself included (default 1000/s)
 *   P2P packets to every other node, round robin (default 1000/s)
 * Every node checks every source's sequence for exactly-once, in-order delivery.
 *
 * Console (USB): report every 2 s.
 *   m / p   MC / P2P sources on or off on this node
 *   + / -   double / halve this node's MC spike rate
 *   r       reset counters      d   rediscover and rebuild the table
 * NeoPixel: slot colour; flashes magenta when an error counter rises.
 *
 * Default routing is off (picospinn/switch.h): an MC packet that matches no
 * entry is dropped and counted as "noroute" instead of passing straight
 * through. On a 2x2 straight through would circulate it forever.
 */
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/unique_id.h"
#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "ws2812.pio.h"
#include "link.h"
#include "slot.h"

#include "picospinn/packet.h"
#include "picospinn/linkproto.h"
#include "picospinn/disc.h"
#include "picospinn/router.h"
#include "picospinn/mcast.h"
#include "picospinn/switch.h"
#include "picospinn/spiketest.h"
#include "picospinn/traffic.h"
#include PICOSPINN_BOARD_HEADER
#include "../../boards/inventory.h"

#define RX_SLOTS 48u
#define MAXN 16u

typedef struct {
    ps_link_tx_t tx;
    ps_link_rx_t rx;
    ps_linkproto_t lp;
    bool coord_due;
    uint32_t tx_pkts, rx_pkts, parity, framing, dropped, inq_full;
} port_t;

static uint32_t rings[PS_NUM_MESH_PORTS][PS_LINK_RING_WORDS] __attribute__((aligned(PS_LINK_RING_WORDS * 4)));
static port_t ports[PS_NUM_MESH_PORTS];
static ps_disc_t disc;
static ps_router_t router;
static ps_switch_t sw;
static bool table_built;
static uint32_t node_nonce, bitrate = 1000000;
static int expect_x = -1, expect_y = -1;
static char serial[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
static ps_slot_t g_slot;                 /* where this node sits: carrier straps, else inventory */
static const char PORT_CH[] = "NSEW";

/* traffic */
static bool mc_on = true, p2p_on = true;
static uint32_t mc_rate = 1000, p2p_rate = 1000;       /* per second */
static uint64_t mc_next_us, p2p_next_us;
static uint32_t mc_seq, p2p_seq[MAXN], p2p_rr, mc_sent, p2p_sent, inj_late;
static ps_seqchk_t mc_chk[MAXN], p2p_chk[MAXN];
static uint32_t bad_rx;

static PIO np_pio = pio2; static uint np_sm = 0;
static void neopixel(uint8_t r, uint8_t g, uint8_t b) {
    pio_sm_put(np_pio, np_sm, (((uint32_t)g << 16) | ((uint32_t)r << 8) | b) << 8u);
}
static void show_slot(void) {
    if (!disc.known) { neopixel(4, 4, 4); return; }
    static const uint8_t col[4][3] = { {24,0,0}, {0,24,0}, {0,0,24}, {16,12,0} };
    unsigned i = (unsigned)(disc.c.x & 1u) + 2u * (unsigned)(disc.c.y & 1u);
    neopixel(col[i][0], col[i][1], col[i][2]);
}

static uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

static unsigned n_nodes(void) { return disc.known ? (unsigned)disc.d.w * disc.d.h : 0; }

static void deliver(void *ctx, const ps_packet_t *p, uint8_t arrived, uint8_t bits) {
    (void)ctx; (void)arrived;
    ps_coord_t src; uint32_t seq;
    if (bits & PS_OUT_NEURAL) {
        if (ps_st_parse_mc(p, &src, &seq) && ps_node_index(src, disc.d) < MAXN) ps_seqchk(&mc_chk[ps_node_index(src, disc.d)], seq, 32);
        else bad_rx++;
    }
    if (bits & PS_OUT_MONITOR) {
        if (ps_st_parse_p2p(p, disc.c, &src, &seq) && ps_node_index(src, disc.d) < MAXN) ps_seqchk(&p2p_chk[ps_node_index(src, disc.d)], seq, 20);
        else bad_rx++;
    }
}

static void build_table(void) {
    ps_rt_init(&router);
    unsigned added = ps_mcast_build(&router, disc.c, disc.d, ps_all_nodes(disc.d), ps_all_nodes(disc.d), 0);
    ps_rt_compile(&router);
    ps_sw_set_node(&sw, disc.c, disc.d);
    table_built = true;
    uint64_t t = time_us_64();
    mc_next_us = p2p_next_us = t + 200000;              /* let the neighbours build theirs */
    printf("\n[router] table built at (%u,%u) on a %ux%u torus: %u entries\n",
           disc.c.x, disc.c.y, disc.d.w, disc.d.h, added);
}

static void start_ports(void) {
    uint32_t now = now_ms();
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
        const ps_port_pins_t *pp = &PS_PORT_PINS[p];
        ps_link_tx_init(&ports[p].tx, (uint)p, pp->dout, pp->cout, bitrate);
        ps_link_tx_enable(&ports[p].tx, true);
    }
    sleep_ms(2);
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
        port_t *pt = &ports[p];
        const ps_port_pins_t *pp = &PS_PORT_PINS[p];
        ps_link_rx_init(&pt->rx, (uint)p, pp->din, pp->cin, bitrate, rings[p], PS_PORT_RX_PULLDOWN[p]);
        ps_link_rx_enable(&pt->rx, true);
        ps_lp_init(&pt->lp, node_nonce, (uint8_t)p, RX_SLOTS, now);
    }
}

static void start_discovery(void) {
    ps_disc_init(&disc);
    table_built = false;
    sw.node_known = false;
    if (expect_x == 0 && expect_y == 0) ps_disc_set_root(&disc, (ps_dims_t){ PS_INVENTORY_DIM_W, PS_INVENTORY_DIM_H });
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) ports[p].coord_due = disc.known && ports[p].lp.state == PS_LS_UP;
    if (disc.known) build_table();
    show_slot();
}

static void reset_counters(void) {
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
        port_t *pt = &ports[p];
        pt->tx_pkts = pt->rx_pkts = pt->parity = pt->framing = pt->dropped = pt->inq_full = 0;
        pt->lp.ups = pt->lp.state == PS_LS_UP ? 1 : 0;
        pt->lp.downs = pt->lp.rx_overflow = pt->lp.lost_in_transit = 0;
        pt->rx.late = pt->rx.late_matched = 0;
    }
    memset(mc_chk, 0, sizeof mc_chk); memset(p2p_chk, 0, sizeof p2p_chk);
    bad_rx = mc_sent = p2p_sent = inj_late = 0;
    sw.routed = sw.to_neural = sw.to_monitor = 0;
    memset(sw.fwd, 0, sizeof sw.fwd);
    sw.drop_blocked = sw.drop_noroute = sw.drop_host = sw.drop_unknown = 0;
    router.cache_hits = router.cache_misses = 0;
}

static uint32_t error_total(void) {
    uint32_t e = bad_rx + sw.drop_blocked + sw.drop_noroute + sw.drop_host;
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++)
        e += ports[p].parity + ports[p].framing + ports[p].dropped + ports[p].inq_full + ports[p].lp.rx_overflow;
    for (unsigned i = 0; i < MAXN; i++) e += mc_chk[i].lost + mc_chk[i].dup + p2p_chk[i].lost + p2p_chk[i].dup;
    return e + disc.conflicts;
}

static void service_port(int p, uint32_t now) {
    port_t *pt = &ports[p];
    ps_linkproto_t *lp = &pt->lp;
    ps_lp_tick(lp, now);

    ps_packet_t pk;
    if (ps_lp_ctrl_next(lp, now, &pk) && ps_link_tx_try_send(&pt->tx, &pk)) ps_lp_ctrl_sent(lp, now);
    if (pt->coord_due && disc.known && lp->state == PS_LS_UP) {
        pk = ps_disc_packet(&disc, (uint8_t)p);
        if (ps_link_tx_try_send(&pt->tx, &pk)) pt->coord_due = false;
    }
    const ps_packet_t *op;
    while (ps_lp_can_send(lp) && (op = ps_sw_out_peek(&sw, (uint8_t)p)) != 0) {
        if (!ps_link_tx_try_send(&pt->tx, op)) break;
        ps_sw_out_pop(&sw, (uint8_t)p);
        ps_lp_data_sent(lp, now);
        pt->tx_pkts++;
    }

    for (;;) {
        unsigned nb;
        ps_rx_event_t ev = ps_link_rx_poll(&pt->rx, &pk, &nb);
        if (ev == PS_RX_NONE) break;
        if (ev == PS_RX_FRAMING) { pt->framing++; continue; }
        if (!ps_packet_parity_ok(&pk)) { pt->parity++; continue; }
        uint32_t ups = lp->ups;
        ps_lp_event_t le = ps_lp_rx(lp, &pk, now);
        if (lp->ups != ups) pt->coord_due = disc.known;
        switch (le) {
        case PS_LP_RX_COORD:
            if (ps_disc_on_coord(&disc, (uint8_t)p, &pk)) {
                build_table();
                for (int q = 0; q < PS_NUM_MESH_PORTS; q++) ports[q].coord_due = true;
                show_slot();
            }
            break;
        case PS_LP_RX_DATA:
            pt->rx_pkts++;
            if (!ps_sw_input(&sw, (uint8_t)p, &pk)) { pt->inq_full++; ps_lp_rx_freed(lp); }
            break;
        case PS_LP_RX_DROPPED: pt->dropped++; break;
        default: break;
        }
    }
}

static void inject(void) {
    if (!table_built) return;
    uint64_t t = time_us_64();
    unsigned n = n_nodes();
    if (mc_on && mc_rate) {
        uint64_t iv = 1000000u / mc_rate;
        while (t >= mc_next_us) {
            ps_packet_t pk = ps_st_mc(disc.c, mc_seq);
            if (!ps_sw_inject(&sw, &pk)) break;
            mc_seq++; mc_sent++; mc_next_us += iv;
        }
        if (t > mc_next_us + 10000) { inj_late++; mc_next_us = t; }   /* fell >10 ms behind: backpressure */
    }
    if (p2p_on && p2p_rate && n > 1) {
        uint64_t iv = 1000000u / p2p_rate;
        while (t >= p2p_next_us) {
            unsigned dst = p2p_rr % n;
            if (dst == ps_node_index(disc.c, disc.d)) { p2p_rr++; continue; }
            ps_packet_t pk = ps_st_p2p(disc.c, ps_node_coord(dst, disc.d), p2p_seq[dst]);
            if (!ps_sw_inject(&sw, &pk)) break;
            p2p_seq[dst]++; p2p_rr++; p2p_sent++; p2p_next_us += iv;
        }
        if (t > p2p_next_us + 10000) { inj_late++; p2p_next_us = t; }
    }
}

static void report(double secs) {
    printf("\nrouter %s | ", serial);
    if (disc.known) printf("coord (%u,%u)%s", disc.c.x, disc.c.y, disc.root ? " ROOT" : "");
    else printf("coord unknown");
    if (expect_x >= 0) {
        bool match = disc.known && disc.c.x == expect_x && disc.c.y == expect_y;
        printf(" | slot %s", disc.known ? (match ? "match" : "MISMATCH") : "-");
    }
    printf(" | MC %s %lu/s | P2P %s %lu/s | %.0fs\n", mc_on ? "on" : "off", (unsigned long)mc_rate,
           p2p_on ? "on" : "off", (unsigned long)p2p_rate, secs);
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
        port_t *pt = &ports[p]; ps_linkproto_t *lp = &pt->lp;
        if (lp->state != PS_LS_UP && !lp->heard_peer) { printf("  %c --\n", PORT_CH[p]); continue; }
        printf("  %c %s %s | tx %lu rx %lu | parity %lu framing %lu ovf %lu | up %lu down %lu | ring late %lu/%lu\n",
               PORT_CH[p], lp->state == PS_LS_UP ? "UP   " : "TRAIN",
               lp->looped ? "LOOP" : lp->peer_port == ps_opposite((ps_port_t)p) ? "ok" : "CHECK",
               (unsigned long)pt->tx_pkts, (unsigned long)pt->rx_pkts, (unsigned long)pt->parity,
               (unsigned long)pt->framing, (unsigned long)lp->rx_overflow, (unsigned long)lp->ups, (unsigned long)lp->downs,
               (unsigned long)pt->rx.late, (unsigned long)pt->rx.late_matched);
    }
    printf("  switch: routed %lu | fwd N %lu S %lu E %lu W %lu | local MC %lu P2P %lu | drop blocked %lu noroute %lu"
           " | table %u entries, cache %lu/%lu | sent MC %lu P2P %lu, late %lu\n",
           (unsigned long)sw.routed, (unsigned long)sw.fwd[0], (unsigned long)sw.fwd[1], (unsigned long)sw.fwd[2],
           (unsigned long)sw.fwd[3], (unsigned long)sw.to_neural, (unsigned long)sw.to_monitor,
           (unsigned long)sw.drop_blocked, (unsigned long)sw.drop_noroute, router.n_entries,
           (unsigned long)router.cache_hits, (unsigned long)(router.cache_hits + router.cache_misses),
           (unsigned long)mc_sent, (unsigned long)p2p_sent, (unsigned long)inj_late);
    unsigned n = n_nodes();
    for (unsigned i = 0; i < n && i < MAXN; i++) {
        ps_coord_t s = ps_node_coord(i, disc.d);
        printf("  from (%u,%u): MC ok %lu lost %lu dup %lu", s.x, s.y, (unsigned long)mc_chk[i].ok,
               (unsigned long)mc_chk[i].lost, (unsigned long)mc_chk[i].dup);
        if (i == ps_node_index(disc.c, disc.d)) printf("   (self)\n");
        else printf(" | P2P ok %lu lost %lu dup %lu\n", (unsigned long)p2p_chk[i].ok,
                    (unsigned long)p2p_chk[i].lost, (unsigned long)p2p_chk[i].dup);
    }
    if (bad_rx) printf("  BAD test packets: %lu\n", (unsigned long)bad_rx);
}

int main(void) {
    stdio_init_all();
    ws2812_program_init(np_pio, np_sm, pio_add_program(np_pio, &ws2812_program), PS_PIN_NEOPIXEL, 800000.0f);
    neopixel(4, 4, 4);
    gpio_init(PS_PIN_LED); gpio_set_dir(PS_PIN_LED, GPIO_OUT);

    pico_get_unique_board_id_string(serial, sizeof serial);
    pico_unique_board_id_t uid; pico_get_unique_board_id(&uid);
    uint32_t lo, hi; memcpy(&lo, uid.id, 4); memcpy(&hi, uid.id + 4, 4);
    node_nonce = ps_tt_hash(lo ^ ps_tt_hash(hi));
    g_slot = ps_slot_find(serial);
    expect_x = g_slot.x; expect_y = g_slot.y;

    ps_sw_init(&sw, &router, deliver, 0);
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) ports[p].rx.dma = -1;
    ps_link_load_programs();
    start_ports();
    start_discovery();

    sleep_ms(1000);
    printf("\nPicoSpinn router | serial %s | keys: m MC, p P2P, +/- MC rate, r reset, d rediscover\n", serial);
    ps_slot_print(&g_slot);

    uint32_t t_start = now_ms(), next_report = t_start + 2000, last_err = 0, flash_until = 0;
    for (;;) {
        uint32_t now = now_ms();
        for (int p = 0; p < PS_NUM_MESH_PORTS; p++) service_port(p, now);
        inject();
        uint8_t freed[4] = {0, 0, 0, 0};
        ps_sw_step(&sw, now, freed);
        for (int p = 0; p < PS_NUM_MESH_PORTS; p++) while (freed[p]--) ps_lp_rx_freed(&ports[p].lp);

        int c = getchar_timeout_us(0);
        if (c == 'm') mc_on = !mc_on;
        else if (c == 'p') p2p_on = !p2p_on;
        else if (c == '+' && mc_rate < 64000) mc_rate *= 2;
        else if (c == '-' && mc_rate > 125) mc_rate /= 2;
        else if (c == 'r') { reset_counters(); t_start = now; last_err = 0; }
        else if (c == 'd') start_discovery();

        uint32_t e = error_total();
        if (e != last_err) { last_err = e; neopixel(24, 0, 24); flash_until = now + 300; }
        if (flash_until && (int32_t)(now - flash_until) >= 0) { flash_until = 0; show_slot(); }
        if ((int32_t)(now - next_report) >= 0) {
            next_report = now + 2000;
            report((now - t_start) / 1000.0);
            gpio_put(PS_PIN_LED, !gpio_get(PS_PIN_LED));
        }
    }
}
