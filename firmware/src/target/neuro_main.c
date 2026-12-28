/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * PicoSpinn neural firmware, milestone M6.
 *
 *   core 1: links, discovery, routing table, switch      (the router core)
 *   core 0: SYNC timestep, LIF neurons, console, LEDs    (the neural core)
 *
 * SYNC: the root, slot (0,0), drives a 1 kHz pulse on D13 (GPIO 7) with a
 * hardware PWM, so the pulse is jitter-free. Every node counts the rising
 * edges, so all nodes step together. A node that sees no edges for 5 ms
 * falls back to its own 1 ms timer and says so ("SYNC LOCAL"). The red LED on
 * D13 glows faintly on every node while SYNC runs.
 *
 * Spikes cross between cores through lock-free queues (picospinn/spsc.h):
 *   core 0 -> core 1: keys this node's neurons emitted, injected into the switch
 *   core 1 -> core 0: keys the switch delivered locally, taken in at the next step
 *
 * The network is the synfire ring (picospinn/synfire.h). The root stimulates
 * its population 2 s after its network is built; a volley then circulates
 * (0,0) -> (1,0) -> (1,1) -> (0,1) -> ... with 126 ms per hop. Each NeoPixel
 * flashes when its population fires.
 *
 * Console keys: g stimulate this node's population, x silence/unsilence this node,
 *               r reset counters, d rediscover.
 */
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/unique_id.h"
#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"
#include "ws2812.pio.h"
#include "link.h"
#include "slot.h"

#include "picospinn/packet.h"
#include "picospinn/linkproto.h"
#include "picospinn/disc.h"
#include "picospinn/router.h"
#include "picospinn/mcast.h"
#include "picospinn/switch.h"
#include "picospinn/traffic.h"
#include "picospinn/lif.h"
#include "picospinn/net.h"
#include "picospinn/synfire.h"
#include "picospinn/spsc.h"
#include PICOSPINN_BOARD_HEADER
#include "../../boards/inventory.h"

#define RX_SLOTS 48u

/* ---------------------------------------------------------------- shared */
static ps_spsc_t q_out;                 /* core 0 -> core 1: spike keys to send */
static ps_spsc_t q_in;                  /* core 1 -> core 0: spike keys delivered here */
static volatile bool net_ready;         /* core 1: coordinate known and routing table built */
static volatile ps_coord_t g_here;
static volatile ps_dims_t g_dims;
static volatile bool g_root;
static volatile bool req_rediscover;    /* core 0 -> core 1 */
static int expect_x = -1, expect_y = -1;
static char serial[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
static ps_slot_t g_slot;                 /* where this node sits: carrier straps, else inventory */
static uint32_t node_nonce;
static const ps_synfire_cfg_t *g_cfg;
static ps_synfire_cfg_t cfg;

/* ---------------------------------------------------------------- core 1: router */
typedef struct {
    ps_link_tx_t tx; ps_link_rx_t rx; ps_linkproto_t lp;
    bool coord_due;
    uint32_t tx_pkts, rx_pkts, parity, framing, dropped, inq_full;
} port_t;

static uint32_t rings[PS_NUM_MESH_PORTS][PS_LINK_RING_WORDS] __attribute__((aligned(PS_LINK_RING_WORDS * 4)));
static port_t ports[PS_NUM_MESH_PORTS];
static ps_disc_t disc;
static ps_router_t router;
static ps_switch_t sw;
static uint32_t monitor_rx, inject_full;

static void deliver(void *ctx, const ps_packet_t *p, uint8_t arrived, uint8_t bits) {
    (void)ctx; (void)arrived;
    if (bits & PS_OUT_NEURAL) ps_spsc_push(&q_in, p->key);
    if (bits & PS_OUT_MONITOR) monitor_rx++;
}

static void build_routes(void) {
    ps_rt_init(&router);
    ps_synfire_build_routes(&router, disc.c, disc.d, g_cfg);
    ps_rt_compile(&router);
    ps_sw_set_node(&sw, disc.c, disc.d);
    g_here = disc.c; g_dims = disc.d; g_root = disc.root;
    __atomic_store_n(&net_ready, true, __ATOMIC_RELEASE);
}

static void start_discovery(void) {
    net_ready = false;
    sw.node_known = false;
    ps_disc_init(&disc);
    if (expect_x == 0 && expect_y == 0) ps_disc_set_root(&disc, (ps_dims_t){ PS_INVENTORY_DIM_W, PS_INVENTORY_DIM_H });
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) ports[p].coord_due = disc.known && ports[p].lp.state == PS_LS_UP;
    if (disc.known) build_routes();
}

static uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

static void service_port(int p, uint32_t now) {
    port_t *pt = &ports[p]; ps_linkproto_t *lp = &pt->lp;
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
        ps_sw_out_pop(&sw, (uint8_t)p); ps_lp_data_sent(lp, now); pt->tx_pkts++;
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
        if (le == PS_LP_RX_COORD) {
            if (ps_disc_on_coord(&disc, (uint8_t)p, &pk)) {
                build_routes();
                for (int q = 0; q < PS_NUM_MESH_PORTS; q++) ports[q].coord_due = true;
            }
        } else if (le == PS_LP_RX_DATA) {
            pt->rx_pkts++;
            if (!ps_sw_input(&sw, (uint8_t)p, &pk)) { pt->inq_full++; ps_lp_rx_freed(lp); }
        } else if (le == PS_LP_RX_DROPPED) pt->dropped++;
    }
}

static void core1_main(void) {
    ps_sw_init(&sw, &router, deliver, 0);
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) ports[p].rx.dma = -1;
    ps_link_load_programs();
    uint32_t now = now_ms();
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
        const ps_port_pins_t *pp = &PS_PORT_PINS[p];
        ps_link_tx_init(&ports[p].tx, (uint)p, pp->dout, pp->cout, 1000000);
        ps_link_tx_enable(&ports[p].tx, true);
    }
    sleep_ms(2);
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
        const ps_port_pins_t *pp = &PS_PORT_PINS[p];
        ps_link_rx_init(&ports[p].rx, (uint)p, pp->din, pp->cin, 1000000, rings[p], PS_PORT_RX_PULLDOWN[p]);
        ps_link_rx_enable(&ports[p].rx, true);
        ps_lp_init(&ports[p].lp, node_nonce, (uint8_t)p, RX_SLOTS, now);
    }
    start_discovery();
    for (;;) {
        now = now_ms();
        if (req_rediscover) { req_rediscover = false; start_discovery(); }
        for (int p = 0; p < PS_NUM_MESH_PORTS; p++) service_port(p, now);
        uint32_t key;                                         /* spikes from the neural core */
        while (sw.node_known && ps_spsc_peek(&q_out, &key)) {
            ps_packet_t pk = ps_packet_make(PS_PKT_MC, 0, key);  /* a real spike: 40-bit, no payload */
            if (!ps_sw_inject(&sw, &pk)) { inject_full++; break; }
            ps_spsc_drop(&q_out);
        }
        uint8_t freed[4] = {0, 0, 0, 0};
        ps_sw_step(&sw, now, freed);
        for (int p = 0; p < PS_NUM_MESH_PORTS; p++) while (freed[p]--) ps_lp_rx_freed(&ports[p].lp);
    }
}

/* ---------------------------------------------------------------- core 0: SYNC + neurons */
static volatile uint32_t tick_count;        /* advanced by SYNC edges, or the local timer */
static volatile uint64_t last_edge_us;
static volatile uint32_t edges;
static struct repeating_timer local_timer;
static bool sync_external(void) { return time_us_64() - last_edge_us < 5000; }

static void sync_isr(uint gpio, uint32_t events) {
    (void)gpio; (void)events;
    last_edge_us = time_us_64();
    edges++;
    tick_count++;
}
static bool local_tick(struct repeating_timer *t) {
    (void)t;
    if (!sync_external()) tick_count++;
    return true;
}

static void sync_setup(bool root) {
    if (root) {                                 /* 1 kHz, 10 % duty: rising edge = start of a step */
        gpio_set_function(PS_PIN_SYNC, GPIO_FUNC_PWM);
        uint slice = pwm_gpio_to_slice_num(PS_PIN_SYNC);
        pwm_config c = pwm_get_default_config();
        pwm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / 1000000.0f);   /* 1 MHz count */
        pwm_config_set_wrap(&c, 999);
        pwm_init(slice, &c, false);
        pwm_set_gpio_level(PS_PIN_SYNC, 100);
        pwm_set_enabled(slice, true);
    } else {
        gpio_init(PS_PIN_SYNC);
        gpio_set_dir(PS_PIN_SYNC, GPIO_IN);
        gpio_disable_pulls(PS_PIN_SYNC);
    }
    gpio_set_irq_enabled_with_callback(PS_PIN_SYNC, GPIO_IRQ_EDGE_RISE, true, sync_isr);
    add_repeating_timer_us(-1000, local_tick, 0, &local_timer);
}

static PIO np_pio = pio2; static uint np_sm = 0;
static void neopixel(uint8_t r, uint8_t g, uint8_t b) {
    pio_sm_put(np_pio, np_sm, (((uint32_t)g << 16) | ((uint32_t)r << 8) | b) << 8u);
}
static const uint8_t COL[4][3] = { {24,0,0}, {0,24,0}, {0,0,24}, {16,12,0} };
static unsigned slot_i(void) { return (unsigned)(g_here.x & 1u) + 2u * (unsigned)(g_here.y & 1u); }
static void show_dim(void) {
    if (!net_ready) { neopixel(3, 3, 3); return; }
    const uint8_t *c = COL[slot_i()]; neopixel(c[0] / 8, c[1] / 8, c[2] / 8);
}
static void show_flash(void) { const uint8_t *c = COL[slot_i()]; neopixel(c[0] * 4, c[1] * 4, c[2] * 4); }

static ps_net_t net;
static ps_pop_t pop;
static uint32_t pop_mem[PS_SYNFIRE_BYTES(64) / 4u];
static uint32_t out_dropped;
static void emit(void *ctx, uint32_t key) { (void)ctx; if (!ps_spsc_push(&q_out, key)) out_dropped++; }

int main(void) {
    stdio_init_all();
    ws2812_program_init(np_pio, np_sm, pio_add_program(np_pio, &ws2812_program), PS_PIN_NEOPIXEL, 800000.0f);
    neopixel(3, 3, 3);

    pico_get_unique_board_id_string(serial, sizeof serial);
    pico_unique_board_id_t uid; pico_get_unique_board_id(&uid);
    uint32_t lo, hi; memcpy(&lo, uid.id, 4); memcpy(&hi, uid.id + 4, 4);
    node_nonce = ps_tt_hash(lo ^ ps_tt_hash(hi));
    g_slot = ps_slot_find(serial);
    expect_x = g_slot.x; expect_y = g_slot.y;
    cfg = ps_synfire_defaults();
    g_cfg = &cfg;

    sync_setup(expect_x == 0 && expect_y == 0);
    multicore_launch_core1(core1_main);

    sleep_ms(1000);
    printf("\nPicoSpinn neuro | serial %s | %s | keys: g stimulate, x silence, r reset, d rediscover\n",
           serial, (expect_x == 0 && expect_y == 0) ? "ROOT, driving SYNC" : "SYNC input");
    ps_slot_print(&g_slot);

    bool built = false;
    uint32_t processed = tick_count, stim_at = 0, fires = 0, last_fire = 0, period = 0, last_size = 0, spread = 0;
    uint32_t prev_spikes_step = 0xFFFFFFFFu, overruns = 0, busy_max = 0, flash_until = 0, last_edges = 0;
    uint64_t busy_sum = 0, steps = 0, next_report = time_us_64() + 2000000;
    bool stim_pending = false;

    for (;;) {
        if (!built && __atomic_load_n(&net_ready, __ATOMIC_ACQUIRE)) {
            ps_net_init(&net, g_here, emit, 0);
            ps_synfire_build_net(&net, &pop, pop_mem, sizeof pop_mem, g_here, g_dims, &cfg);
            built = true;
            if (g_root) stim_at = tick_count + 2000;
            show_dim();
        }

        /* run every step that SYNC (or the local timer) has started */
        while (processed != tick_count) {
            uint64_t t0 = time_us_64();
            uint32_t t = processed;
            if (built) {
                uint32_t key;
                while (ps_spsc_pop(&q_in, &key)) ps_net_on_spike(&net, key, t);
                if (stim_pending || (stim_at && t == stim_at)) { ps_synfire_stimulus(&pop, t); stim_pending = false; stim_at = 0; }
                unsigned s = ps_net_step(&net, t);
                if (s) {
                    if (prev_spikes_step != t - 1u) {                 /* a new volley */
                        if (fires) period = t - last_fire;
                        last_fire = t; fires++; last_size = s; spread = 1;
                        show_flash(); flash_until = to_ms_since_boot(get_absolute_time()) + 60;
                    } else { last_size += s; spread++; }
                    prev_spikes_step = t;
                }
            }
            processed++;
            uint32_t busy = (uint32_t)(time_us_64() - t0);
            busy_sum += busy; steps++;
            if (busy > busy_max) busy_max = busy;
            if (tick_count - processed > 1) overruns++;              /* fell more than a step behind */
        }

        uint32_t nowms = to_ms_since_boot(get_absolute_time());
        if (flash_until && (int32_t)(nowms - flash_until) >= 0) { flash_until = 0; show_dim(); }

        int c = getchar_timeout_us(0);
        if (c == 'g') stim_pending = true;
        else if (c == 'x') net.silenced = !net.silenced;
        else if (c == 'r') { overruns = busy_max = 0; busy_sum = steps = 0; fires = 0; period = 0; }
        else if (c == 'd') { req_rediscover = true; built = false; net_ready = false; }

        if (time_us_64() >= next_report) {
            next_report += 2000000;
            uint32_t e = edges, rate = (e - last_edges) / 2; last_edges = e;
            printf("\nneuro %s (%u,%u)%s | SYNC %s %lu Hz | step %lu | busy avg %lu us max %lu us | overruns %lu\n",
                   serial, g_here.x, g_here.y, g_root ? " ROOT" : "", sync_external() ? "ext" : "LOCAL",
                   (unsigned long)rate, (unsigned long)processed,
                   (unsigned long)(steps ? busy_sum / steps : 0), (unsigned long)busy_max, (unsigned long)overruns);
            printf("  synfire: %s | fires %lu | last volley %lu/%u over %lu step(s) at step %lu | period %lu (expect %u)\n",
                   net.silenced ? "SILENCED" : built ? "on" : "waiting for discovery",
                   (unsigned long)fires, (unsigned long)last_size, cfg.n, (unsigned long)spread, (unsigned long)last_fire,
                   (unsigned long)period, (unsigned)(g_dims.w * g_dims.h) * (cfg.delay + 1u));
            printf("  spikes in %lu out %lu unmatched %lu | queue drops in %lu out %lu | routed %lu noroute %lu blocked %lu\n",
                   (unsigned long)net.spikes_in, (unsigned long)net.spikes_out, (unsigned long)net.spikes_unmatched,
                   (unsigned long)q_in.dropped, (unsigned long)(q_out.dropped + out_dropped),
                   (unsigned long)sw.routed, (unsigned long)sw.drop_noroute, (unsigned long)sw.drop_blocked);
            printf("  links:");
            for (int p = 0; p < PS_NUM_MESH_PORTS; p++)
                printf(" %c %s", "NSEW"[p], ports[p].lp.state == PS_LS_UP ? "UP" : "--");
            uint32_t le = 0;
            for (int p = 0; p < PS_NUM_MESH_PORTS; p++) le += ports[p].parity + ports[p].framing + ports[p].lp.rx_overflow;
            printf(" | link errors %lu\n", (unsigned long)le);
        }
    }
}
