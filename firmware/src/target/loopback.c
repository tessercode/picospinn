/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * PicoSpinn milestone M2: single-node link loopback.
 *
 * Wiring (docs/03-build-phases.md, M2): one Feather, N port to S port.
 *   A0  (N.DO) -> SCK  (S.DI)        D24 (S.DO) -> A2 (N.DI)
 *   A1  (N.CO) -> MOSI (S.CI)        D25 (S.CO) -> A3 (N.CI)
 *
 * Two independent directions run at once, N->S and S->N. Each sends a
 * pseudo-random mix of all packet types, 40- and 72-bit, back to back,
 * and checks every received packet against what was sent.
 *
 * Console (USB serial, 115200): stats every 2 s.
 *   1/2/3/4  bit rate 250 k / 500 k / 1 M / 2 Mbit/s     r  reset counters
 * NeoPixel: green = traffic and no errors, red = errors seen, blue = no traffic.
 */
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/unique_id.h"
#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "ws2812.pio.h"
#include "link.h"

#include "picospinn/packet.h"
#include "picospinn/keys.h"
#include "picospinn/router.h"
#include PICOSPINN_BOARD_HEADER

#define EXPECT_SLOTS 64u

typedef struct {
    const char *name;
    ps_link_tx_t tx;
    ps_link_rx_t rx;
    uint32_t rng;
    ps_packet_t expect[EXPECT_SLOTS];
    uint32_t head, tail;                       /* expected-packet queue */
    uint32_t sent, ok, parity, mismatch, framing, unexpected, lost;
    uint64_t rx_bits;
    uint8_t tphase;
} dir_t;

static uint32_t ring_ns[PS_LINK_RING_WORDS] __attribute__((aligned(PS_LINK_RING_WORDS * 4)));
static uint32_t ring_sn[PS_LINK_RING_WORDS] __attribute__((aligned(PS_LINK_RING_WORDS * 4)));
static dir_t dirs[2];
static ps_router_t router;
static const uint32_t RATES[] = { 250000, 500000, 1000000, 2000000 };
static uint32_t bitrate = 1000000;

static uint32_t xorshift(uint32_t *s) { *s ^= *s << 13; *s ^= *s >> 17; *s ^= *s << 5; return *s; }

static ps_packet_t next_packet(dir_t *d) {
    uint32_t r = xorshift(&d->rng);
    ps_pkt_type_t type = (ps_pkt_type_t)(r & 3u);
    d->tphase = ps_tphase_next(d->tphase);
    uint32_t key = xorshift(&d->rng);
    if ((r >> 2) % 3u == 0) return ps_packet_make_payload(type, d->tphase, key, xorshift(&d->rng));
    return ps_packet_make(type, d->tphase, key);
}

static void reset_stats(void) {
    for (int i = 0; i < 2; i++) {
        dir_t *d = &dirs[i];
        d->sent = d->ok = d->parity = d->mismatch = d->framing = d->unexpected = d->lost = 0;
        d->rx_bits = 0;
        d->rx.max_backlog = d->rx.late = d->rx.late_matched = 0;
    }
}

static void start_links(uint32_t rate) {
    const ps_port_pins_t *N = &PS_PORT_PINS[PS_N], *S = &PS_PORT_PINS[PS_S];
    for (int i = 0; i < 2; i++) { ps_link_tx_enable(&dirs[i].tx, false); ps_link_rx_enable(&dirs[i].rx, false); }
    /* TX first, so the receivers never see an undriven clock. */
    ps_link_tx_init(&dirs[0].tx, 0, N->dout, N->cout, rate);
    ps_link_tx_init(&dirs[1].tx, 1, S->dout, S->cout, rate);
    ps_link_tx_enable(&dirs[0].tx, true);
    ps_link_tx_enable(&dirs[1].tx, true);
    sleep_ms(2);
    ps_link_rx_init(&dirs[0].rx, 0, S->din, S->cin, rate, ring_ns, false);   /* N -> S arrives on S */
    ps_link_rx_init(&dirs[1].rx, 1, N->din, N->cin, rate, ring_sn, false);   /* S -> N arrives on N */
    for (int i = 0; i < 2; i++) {
        dirs[i].head = dirs[i].tail = 0;
        ps_link_rx_enable(&dirs[i].rx, true);
    }
    bitrate = rate;
    reset_stats();
}

static void service(dir_t *d) {
    /* keep the transmitter full */
    while (d->tail - d->head < EXPECT_SLOTS) {
        ps_packet_t p = next_packet(d);
        if (!ps_link_tx_try_send(&d->tx, &p)) break;   /* FIFO full; this packet is simply not sent */
        d->expect[d->tail % EXPECT_SLOTS] = p;
        d->tail++;
        d->sent++;
    }
    /* drain the receiver */
    for (;;) {
        ps_packet_t got; unsigned nb = 0;
        ps_rx_event_t ev = ps_link_rx_poll(&d->rx, &got, &nb);
        if (ev == PS_RX_NONE) break;
        if (d->head == d->tail) { d->unexpected++; continue; }
        if (ev == PS_RX_FRAMING) { d->framing++; d->head++; continue; }   /* damaged: consumes one */
        d->rx_bits += nb;
        if (!ps_packet_parity_ok(&got)) { d->parity++; d->head++; continue; }
        /* Normally the packet matches the head of the queue. If packets were lost,
         * find it further on, count the skipped ones as lost, and resynchronise. */
        bool found = false;
        for (uint32_t k = d->head; k != d->tail; k++) {
            const ps_packet_t *w = &d->expect[k % EXPECT_SLOTS];
            if (got.ctrl == w->ctrl && got.key == w->key &&
                (!ps_pkt_has_payload(&got) || got.payload == w->payload)) {
                d->lost += k - d->head;
                d->head = k + 1;
                found = true;
                break;
            }
        }
        if (found) d->ok++;
        else { d->mismatch++; d->head++; }      /* passed parity but is not a packet we sent */
    }
}

static uint32_t errors(const dir_t *d) { return d->parity + d->mismatch + d->framing + d->unexpected + d->lost; }

static void neopixel(PIO pio, uint sm, uint8_t r, uint8_t g, uint8_t b) {
    pio_sm_put(pio, sm, (((uint32_t)g << 16) | ((uint32_t)r << 8) | b) << 8u);
}

static void router_timing(void) {
    ps_rt_init(&router);
    for (uint16_t i = 0; i < 1000 && i < PS_RT_MAX_ENTRIES; i++)   /* (1000 when these figures were taken: a node holds 512 now) */
        ps_rt_add(&router, ps_mc_key((uint8_t)(i & 63), (uint8_t)((i >> 6) & 63), 0, 0, 0), PS_MC_POP_KEYMASK, PS_OUT_E);
    ps_rt_compile(&router);
    uint8_t rt; volatile uint8_t sink = 0;
    uint32_t key = ps_mc_key(5, 3, 0, 0, 17);
    uint64_t t0 = time_us_64();
    for (int i = 0; i < 100000; i++) { (void)ps_rt_lookup(&router, key ^ (uint32_t)(i & 7), &rt); sink ^= rt; }
    uint64_t t1 = time_us_64();
    printf("  router cache hit: %.1f cycles per lookup (inlined fast path)\n",
           (double)(t1 - t0) * clock_get_hz(clk_sys) / 1e6 / 100000.0);
}

int main(void) {
    stdio_init_all();
    PIO np = pio2; uint np_sm = 0;
    ws2812_program_init(np, np_sm, pio_add_program(np, &ws2812_program), PS_PIN_NEOPIXEL, 800000.0f);
    neopixel(np, np_sm, 0, 0, 16);
    gpio_init(PS_PIN_LED);
    gpio_set_dir(PS_PIN_LED, GPIO_OUT);
    sleep_ms(1500);

    char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
    pico_get_unique_board_id_string(id, sizeof id);
    printf("\nPicoSpinn M2 loopback | serial %s | N <-> S on one board\n", id);
    router_timing();

    memset(dirs, 0, sizeof dirs);
    dirs[0].name = "N->S"; dirs[0].rng = 0x1234567u; dirs[0].rx.dma = -1;
    dirs[1].name = "S->N"; dirs[1].rng = 0x89ABCDEu; dirs[1].rx.dma = -1;
    ps_link_load_programs();
    start_links(bitrate);
    printf("  link rate %lu bit/s. Keys: 1-4 rate (250k/500k/1M/2M), r reset\n", (unsigned long)bitrate);

    uint64_t next_report = time_us_64() + 2000000, t_start = time_us_64();
    uint32_t last_ok[2] = {0, 0};
    for (;;) {
        service(&dirs[0]);
        service(&dirs[1]);

        int c = getchar_timeout_us(0);
        if (c >= '1' && c <= '4') {
            start_links(RATES[c - '1']);
            printf("\n-- rate %lu bit/s, counters reset --\n", (unsigned long)bitrate);
            t_start = time_us_64(); last_ok[0] = last_ok[1] = 0;
        } else if (c == 'r') {
            reset_stats(); t_start = time_us_64(); last_ok[0] = last_ok[1] = 0;
            printf("\n-- counters reset --\n");
        }

        uint64_t now = time_us_64();
        if (now >= next_report) {
            next_report = now + 2000000;
            double secs = (double)(now - t_start) / 1e6;
            bool flowing = false, bad = false;
            for (int i = 0; i < 2; i++) {
                dir_t *d = &dirs[i];
                printf("%s %7.1fs  sent %9lu  ok %9lu  lost %lu  parity %lu  mismatch %lu  framing %lu  unexpected %lu"
                       "  payload %.0f bit/s  backlog %lu  ring late %lu/%lu\n",
                       d->name, secs, (unsigned long)d->sent, (unsigned long)d->ok, (unsigned long)d->lost,
                       (unsigned long)d->parity, (unsigned long)d->mismatch, (unsigned long)d->framing,
                       (unsigned long)d->unexpected,
                       secs > 0 ? (double)d->rx_bits / secs : 0.0, (unsigned long)d->rx.max_backlog,
                       (unsigned long)d->rx.late, (unsigned long)d->rx.late_matched);
                flowing |= d->ok != last_ok[i];
                bad |= errors(d) != 0;
                last_ok[i] = d->ok;
            }
            if (bad) neopixel(np, np_sm, 24, 0, 0);
            else if (flowing) neopixel(np, np_sm, 0, 24, 0);
            else neopixel(np, np_sm, 0, 0, 24);
            gpio_put(PS_PIN_LED, !gpio_get(PS_PIN_LED));
        }
    }
}
