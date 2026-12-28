/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * PicoSpinn node firmware, milestones M3 (two boards) and M4 (2x2 torus).
 *
 * Every port runs the link protocol (training, keepalive, credits;
 * picospinn/linkproto.h). Once a link is up it carries a sequence-checked
 * test stream in each direction, throttled by credits. Coordinate
 * discovery starts at the root, slot (0,0): from the carrier's slot straps, else boards/inventory.h.
 *
 * Console (USB serial): status every 2 s.
 *   s  slow consumer (1 packet/ms per port: exercises flow control)
 *   f  fast consumer (default)
 *   t  test traffic on/off     r  reset counters     d  rediscover
 * Commands are read from USB only; the console is USB only (the UART RX pin
 * is unconnected on the tile, and noise on it must never act as a keystroke).
 *   1-4  link rate 250k/500k/1M/2M on this node (set every node the same)
 * NeoPixel: slot colour once discovered ((0,0) red, (1,0) green, (0,1) blue,
 * (1,1) yellow), dim white before; flashes magenta when an error counter rises.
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
#include "picospinn/traffic.h"
#include PICOSPINN_BOARD_HEADER
#include "../../boards/inventory.h"

#define RX_SLOTS 48u

typedef struct {
    ps_link_tx_t tx;
    ps_link_rx_t rx;
    ps_linkproto_t lp;
    ps_tt_gen_t gen;
    ps_tt_chk_t chk;
    uint32_t pending;                 /* received, not yet consumed */
    bool coord_due;
    uint32_t data_tx, parity, framing, dropped;
    uint32_t last_consume_ms;
} port_t;

static uint32_t rings[PS_NUM_MESH_PORTS][PS_LINK_RING_WORDS] __attribute__((aligned(PS_LINK_RING_WORDS * 4)));
static port_t ports[PS_NUM_MESH_PORTS];
static ps_disc_t disc;
static uint32_t node_nonce, bitrate = 1000000;
static bool traffic = true, slow = false;
static int expect_x = -1, expect_y = -1;
static char serial[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
static ps_slot_t g_slot;                 /* where this node sits: carrier straps, else inventory */
static const char PORT_CH[] = "NSEW";
static const uint32_t RATES[] = { 250000, 500000, 1000000, 2000000 };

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

static void start_ports(uint32_t rate) {
    uint32_t now = now_ms();
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) { ps_link_tx_enable(&ports[p].tx, false); ps_link_rx_enable(&ports[p].rx, false); }
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
        const ps_port_pins_t *pp = &PS_PORT_PINS[p];
        ps_link_tx_init(&ports[p].tx, (uint)p, pp->dout, pp->cout, rate);
        ps_link_tx_enable(&ports[p].tx, true);
    }
    sleep_ms(2);
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
        port_t *pt = &ports[p];
        const ps_port_pins_t *pp = &PS_PORT_PINS[p];
        ps_link_rx_init(&pt->rx, (uint)p, pp->din, pp->cin, rate, rings[p], PS_PORT_RX_PULLDOWN[p]);
        ps_link_rx_enable(&pt->rx, true);
        ps_lp_init(&pt->lp, node_nonce, (uint8_t)p, RX_SLOTS, now);
        ps_tt_gen_init(&pt->gen, ps_tt_stream_nonce(node_nonce, (uint8_t)p));
        pt->pending = 0;
        pt->coord_due = false;
    }
    bitrate = rate;
}

static void reset_counters(void) {
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
        port_t *pt = &ports[p];
        pt->data_tx = pt->parity = pt->framing = pt->dropped = 0;
        pt->chk.ok = pt->chk.lost = pt->chk.bad = pt->chk.dup = pt->chk.skipped = 0;
        pt->lp.ups = pt->lp.state == PS_LS_UP ? 1 : 0;
        pt->lp.downs = pt->lp.rx_overflow = pt->lp.lost_in_transit = pt->lp.stale_credit = pt->lp.dropped_not_up = 0;
        pt->rx.max_backlog = pt->rx.late = pt->rx.late_matched = 0;
    }
}

static void start_discovery(void) {
    ps_disc_init(&disc);
    if (expect_x == 0 && expect_y == 0) ps_disc_set_root(&disc, (ps_dims_t){ PS_INVENTORY_DIM_W, PS_INVENTORY_DIM_H });
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) ports[p].coord_due = disc.known && ports[p].lp.state == PS_LS_UP;
    show_slot();
}

static uint32_t error_total(void) {
    uint32_t e = 0;
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
        const port_t *pt = &ports[p];
        e += pt->parity + pt->framing + pt->dropped + pt->chk.lost + pt->chk.bad + pt->chk.dup + pt->lp.rx_overflow;
    }
    return e + disc.conflicts;
}

static void service_port(int p, uint32_t now) {
    port_t *pt = &ports[p];
    ps_linkproto_t *lp = &pt->lp;
    ps_lp_tick(lp, now);

    /* TX: link control first, then discovery, then test data within credits */
    ps_packet_t pk;
    if (ps_lp_ctrl_next(lp, now, &pk) && ps_link_tx_try_send(&pt->tx, &pk)) ps_lp_ctrl_sent(lp, now);
    if (pt->coord_due && disc.known && lp->state == PS_LS_UP) {
        pk = ps_disc_packet(&disc, (uint8_t)p);
        if (ps_link_tx_try_send(&pt->tx, &pk)) pt->coord_due = false;
    }
    while (traffic && ps_lp_can_send(lp)) {
        pk = ps_tt_peek(&pt->gen);
        if (!ps_link_tx_try_send(&pt->tx, &pk)) break;
        ps_tt_commit(&pt->gen);
        ps_lp_data_sent(lp, now);
        pt->data_tx++;
    }

    /* RX */
    for (;;) {
        unsigned nb;
        ps_rx_event_t ev = ps_link_rx_poll(&pt->rx, &pk, &nb);
        if (ev == PS_RX_NONE) break;
        if (ev == PS_RX_FRAMING) { pt->framing++; continue; }
        if (!ps_packet_parity_ok(&pk)) { pt->parity++; continue; }
        uint32_t ups = lp->ups;
        ps_lp_event_t le = ps_lp_rx(lp, &pk, now);
        if (lp->ups != ups) {                                /* link (re)started */
            pt->pending = 0;
            uint32_t ok = pt->chk.ok, lost = pt->chk.lost, bad = pt->chk.bad, dup = pt->chk.dup;
            ps_tt_chk_init(&pt->chk, ps_tt_stream_nonce(lp->peer_nonce, lp->peer_port));
            pt->chk.ok = ok; pt->chk.lost = lost; pt->chk.bad = bad; pt->chk.dup = dup;   /* keep totals */
            pt->coord_due = disc.known;
        }
        switch (le) {
        case PS_LP_RX_COORD:
            if (ps_disc_on_coord(&disc, (uint8_t)p, &pk)) {
                for (int q = 0; q < PS_NUM_MESH_PORTS; q++) ports[q].coord_due = true;
                show_slot();
            }
            break;
        case PS_LP_RX_DATA:
            ps_tt_check(&pt->chk, &pk);
            pt->pending++;
            break;
        case PS_LP_RX_DROPPED: pt->dropped++; break;
        default: break;
        }
    }

    /* consumer: everything at once, or 1 packet per ms in slow mode */
    if (!slow) {
        while (pt->pending) { pt->pending--; ps_lp_rx_freed(lp); }
    } else if (pt->pending && now != pt->last_consume_ms) {
        pt->last_consume_ms = now;
        pt->pending--; ps_lp_rx_freed(lp);
    }
}

static void report(double secs) {
    printf("\nnode %s | ", serial);
    if (disc.known) printf("coord (%u,%u)%s", disc.c.x, disc.c.y, disc.root ? " ROOT" : "");
    else printf("coord unknown");
    if (expect_x >= 0) {
        bool match = disc.known && disc.c.x == expect_x && disc.c.y == expect_y;
        printf(" | slot (%d,%d) %s", expect_x, expect_y, disc.known ? (match ? "match" : "MISMATCH") : "-");
    }
    printf(" | %lu bit/s | traffic %s | consumer %s | %.0fs\n",
           (unsigned long)bitrate, traffic ? "on" : "off", slow ? "SLOW" : "fast", secs);
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
        port_t *pt = &ports[p];
        ps_linkproto_t *lp = &pt->lp;
        if (lp->state != PS_LS_UP && !lp->heard_peer && pt->framing == 0 && pt->parity == 0) {
            printf("  %c  --   no peer\n", PORT_CH[p]);
            continue;
        }
        const char *wiring = lp->looped ? "LOOPBACK"
                           : lp->peer_port == ps_opposite((ps_port_t)p) ? "ok" : "CHECK WIRING";
        printf("  %c  %s peer port %c (%s) | credits %2u | tx %lu  rx ok %lu  lost %lu  bad %lu  dup %lu"
               " | parity %lu framing %lu drop %lu ovf %lu | up %lu down %lu | ring late %lu/%lu\n",
               PORT_CH[p], lp->state == PS_LS_UP ? "UP   " : "TRAIN", PORT_CH[lp->peer_port & 3u], wiring,
               ps_lp_credits(lp), (unsigned long)pt->data_tx, (unsigned long)pt->chk.ok,
               (unsigned long)pt->chk.lost, (unsigned long)pt->chk.bad, (unsigned long)pt->chk.dup,
               (unsigned long)pt->parity, (unsigned long)pt->framing, (unsigned long)pt->dropped,
               (unsigned long)lp->rx_overflow, (unsigned long)lp->ups, (unsigned long)lp->downs,
               (unsigned long)pt->rx.late, (unsigned long)pt->rx.late_matched);
    }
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

    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) ports[p].rx.dma = -1;
    ps_link_load_programs();
    start_ports(bitrate);
    start_discovery();

    sleep_ms(1000);
    printf("\nPicoSpinn node | serial %s | nonce %08lx | keys: s slow, f fast, t traffic, r reset, d rediscover, 1-4 rate\n",
           serial, (unsigned long)node_nonce);
    ps_slot_print(&g_slot);

    uint32_t t_start = now_ms(), next_report = t_start + 2000, last_err = 0, flash_until = 0;
    for (;;) {
        uint32_t now = now_ms();
        for (int p = 0; p < PS_NUM_MESH_PORTS; p++) service_port(p, now);

        int c = getchar_timeout_us(0);
        if (c == 's') slow = true;
        else if (c == 'f') slow = false;
        else if (c == 't') traffic = !traffic;
        else if (c == 'r') { reset_counters(); t_start = now; last_err = 0; }
        else if (c == 'd') start_discovery();
        else if (c >= '1' && c <= '4') { start_ports(RATES[c - '1']); reset_counters(); t_start = now_ms(); }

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
