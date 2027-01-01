/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * A NIB on the Pico SDK: the board library (nib/nib_core.c) with a small bench program round it (docs/25,
 * step P3), for an RP2350 or an RP2040. It is the first board on the wire, for bringing the link up and
 * measuring it; it reads no sensor and drives no motor.
 *
 * Boards (nib/pico/CMakeLists.txt, -DNIB_BOARD=...):
 *   feather_rp2350   Adafruit Feather RP2350: LED GPIO7, NeoPixel GPIO21, scope marks on A2 and A3 (GPIO28, 29)
 *   yd_rp2040        VCC-GND YD-RP2040: LED GPIO25, RGB LED GPIO23 (its "RGB" solder jumper closed), marks on GP2, GP3
 *   pico             a Raspberry Pi Pico or Pico 2: LED GPIO25, no RGB LED, marks on GP2, GP3
 *
 * Wiring (docs/25 §3): the board's UART0 TX (GPIO0 on all three) to the tile controller's A0, its RX (GPIO1) to
 * the controller's A1, GND to GND. 1,000,000 baud, 8N1, 3.3 V. Power from its own USB cable.
 *
 * It tells the controller it has 3 input channels (8, 4 and 300 neurons) and 4 outputs (8, 4, 300, 300), as the
 * examples in tools/nib use, and then does what its USB console says:
 *   !ev C N [C N ...]   events now, as a sensor would give them (tools/nib/fake.py --board sends a schedule this way)
 *   !rate R             R events a second by itself while a run is on, round channel 0's 8 neurons (0: none)
 *   !echo 0|1           send every output spike straight back in as an event on the same channel and neuron
 *                       (those of output channel 3, which has no input of its number, are not sent)
 *   !log 0|1            print each step's output spikes as the controller does, @out STEP channel neuron ..., and
 *                       @outd STEP DROPPED for a step that left some out (off: the totals only)
 *   !st                 @st ...: the library's counters, the link's, and what the endpoint said in WELCOME
 * The LED is on while a run is on; the RGB LED (if the board has one) flashes for an output spike, its colour the
 * channel. Both are its "actuators": the library's `safe` puts them out.
 * One mark pin pulses for 20 us when an event leaves and the other when a step's OUT with a spike arrives: for a
 * scope, to measure the loop (docs/24 §8).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "ws2812.pio.h"
#include "nib_core.h"

#define LINK uart0
#define PIN_TX 0
#define PIN_RX 1
#define BAUD 1000000u
#if defined(NIB_BOARD_FEATHER_RP2350)
#define PIN_LED 7
#define PIN_NEOPIXEL 21
#define PIN_MARK_EV 28
#define PIN_MARK_OUT 29
#define BOARD_KIND 1u                   /* (HELLO's board kind: the RP2350 reference) */
#elif defined(NIB_BOARD_YD_RP2040)
#define PIN_LED 25
#define PIN_NEOPIXEL 23
#define PIN_MARK_EV 2
#define PIN_MARK_OUT 3
#define BOARD_KIND 3u                   /* (an RP2040 on the Pico SDK: docs/25 §4.1) */
#else                                   /* a Pico or Pico 2 */
#define PIN_LED 25
#define PIN_MARK_EV 2
#define PIN_MARK_OUT 3
#ifdef PICO_RP2040
#define BOARD_KIND 3u
#else
#define BOARD_KIND 1u
#endif
#endif

/* bytes from the link: the UART's interrupt fills a ring, the loop empties it */
#define RXQ 2048u
static uint8_t rxq[RXQ];
static volatile uint32_t rx_head, rx_tail, rx_over;
static void on_uart(void) {
    while (uart_is_readable(LINK)) {
        const uint8_t b = (uint8_t)uart_get_hw(LINK)->dr;
        if (rx_head - rx_tail < RXQ) rxq[rx_head++ % RXQ] = b; else rx_over++;
    }
}

static nib_t nib;
/* what the board says it has: three input channels and four output channels, of these sizes */
static const nib_channel_t IN[3] = { { 8, 1 }, { 4, 1 }, { 300, 1 } }, OUT[4] = { { 8, 1 }, { 4, 1 }, { 300, 1 }, { 300, 1 } };
static bool echo, logging;
static uint32_t rate, next_ev_us, ev_count, pixel_until;
static const PIO np_pio = pio0;
#ifdef PIN_NEOPIXEL
static void neopixel(uint8_t r, uint8_t g, uint8_t b) { pio_sm_put_blocking(np_pio, 0, ((uint32_t)g << 24) | ((uint32_t)r << 16) | ((uint32_t)b << 8)); }
#else
static void neopixel(uint8_t r, uint8_t g, uint8_t b) { (void)r; (void)g; (void)b; }
#endif
static void mark(uint pin) { gpio_put(pin, 1); busy_wait_us_32(20); gpio_put(pin, 0); }

static void port_write(void *ctx, const uint8_t *b, size_t n) { (void)ctx; uart_write_blocking(LINK, b, n); }
static uint32_t port_micros(void *ctx) { (void)ctx; return time_us_32(); }
static void port_out(void *ctx, uint32_t step, unsigned dropped, const nib_event_t *ev, unsigned n) {
    (void)ctx;
    if (n) {
        mark(PIN_MARK_OUT);
        static const uint8_t COL[4][3] = { { 0, 24, 0 }, { 0, 0, 24 }, { 24, 12, 0 }, { 16, 0, 16 } };
        const uint8_t *c = COL[ev[0].channel & 3u];
        neopixel(c[0], c[1], c[2]); pixel_until = time_us_32() + 30000u;
    }
    if (echo) for (unsigned k = 0; k < n; k++)      /* (only what an input channel of that number can take) */
        if (ev[k].channel < 3u && ev[k].neuron < IN[ev[k].channel].neurons) nib_event(&nib, ev[k].channel, ev[k].neuron);
    if (logging && n) {                         /* (the controller's own line for the step: fake.py compares them) */
        printf("@out %lu", (unsigned long)step);
        for (unsigned k = 0; k < n; k++) printf(" %u %u", ev[k].channel, ev[k].neuron);
        printf("\n");
    }
    if (logging && dropped) printf("@outd %lu %u\n", (unsigned long)step, dropped);
}
static void port_counts(void *ctx, uint32_t step, const nib_count_t *c, unsigned n) {
    (void)ctx;
    if (!logging) return;
    printf("@outn %lu", (unsigned long)step);
    for (unsigned k = 0; k < n; k++) printf(" %u %u", c[k].channel, c[k].count);
    printf("\n");
}
static void port_run(void *ctx, bool on) { (void)ctx; gpio_put(PIN_LED, on); printf("@run %d\n", on); next_ev_us = time_us_32(); }
static void port_safe(void *ctx) { (void)ctx; gpio_put(PIN_LED, 0); neopixel(0, 0, 0); pixel_until = 0; printf("@safe\n"); }

static const nib_desc_t DESC = { .board_kind = BOARD_KIND, .firmware = 1, .level = 0, .in = IN, .n_in = 3, .out = OUT, .n_out = 4 };
static const nib_port_t PORT = { .write = port_write, .micros = port_micros, .on_out = port_out, .on_counts = port_counts,
                                 .on_run = port_run, .safe = port_safe };

static void status(void) {
    const nib_stats_t *s = &nib.stats;
    const nib_welcome_t *w = nib_welcome(&nib);
    printf("@st state %d | rx frames %lu bad %lu ring-over %lu | ev sent %lu refused %lu | out steps %lu spikes %lu dropped %lu gaps %lu back %lu | "
           "watchdogs %lu whos %lu", (int)nib.state, (unsigned long)s->rx_frames, (unsigned long)s->rx_bad, (unsigned long)rx_over,
           (unsigned long)s->ev_sent, (unsigned long)s->ev_refused, (unsigned long)s->out_steps, (unsigned long)s->out_spikes,
           (unsigned long)s->out_dropped, (unsigned long)s->out_gaps, (unsigned long)s->out_back, (unsigned long)s->watchdogs, (unsigned long)s->whos);
    if (w) printf(" | welcome version %u endpoint %u step_us %lu in %u out %u batch %u watchdog_ms %u", w->version, w->endpoint,
                  (unsigned long)w->step_us, w->max_in, w->max_out, w->batch, w->watchdog_ms);
    printf("\n");
}

static void command(char *line) {
    char *c = strtok(line, " ");
    if (!c) return;
    if (!strcmp(c, "!ev")) {
        char *a, *b = 0; unsigned sent = 0, refused = 0, bad = 0;
        while ((a = strtok(0, " "))) {
            char *ea, *eb = 0;
            b = strtok(0, " ");
            const unsigned long ch = strtoul(a, &ea, 0), nr = b ? strtoul(b, &eb, 0) : 0;
            if (!b || *ea || *eb || ea == a || eb == b || ch > 255u || nr > 65535u) { bad++; break; }
            if (nib_event(&nib, (uint8_t)ch, (uint16_t)nr)) sent++; else refused++;
        }
        if (sent) mark(PIN_MARK_EV);
        if (bad) printf("@err ev: channel (0..255) and neuron (0..65535) in pairs; the rest of the line was not sent\n");
        if (refused) printf("@err ev: %u refused (no run is on, or too many at once)\n", refused);
    } else if (!strcmp(c, "!rate")) { char *a = strtok(0, " "); rate = a ? (uint32_t)strtoul(a, 0, 0) : 0; next_ev_us = time_us_32(); printf("@rate %lu\n", (unsigned long)rate); }
    else if (!strcmp(c, "!echo")) { char *a = strtok(0, " "); echo = a && a[0] == '1'; printf("@echo %d\n", echo); }
    else if (!strcmp(c, "!log")) { char *a = strtok(0, " "); logging = a && a[0] == '1'; printf("@log %d\n", logging); }
    else if (!strcmp(c, "!st")) status();
    else printf("@err ?: !ev C N ... | !rate R | !echo 0|1 | !log 0|1 | !st\n");
}

int main(void) {
    stdio_init_all();
    gpio_init(PIN_LED); gpio_set_dir(PIN_LED, GPIO_OUT);
    gpio_init(PIN_MARK_EV); gpio_set_dir(PIN_MARK_EV, GPIO_OUT);
    gpio_init(PIN_MARK_OUT); gpio_set_dir(PIN_MARK_OUT, GPIO_OUT);
#ifdef PIN_NEOPIXEL
    ws2812_program_init(np_pio, 0, pio_add_program(np_pio, &ws2812_program), PIN_NEOPIXEL, 800000.0f);
#endif
    neopixel(0, 0, 0);
    /* the link: nothing is sent on it before the library's first HELLO */
    uart_init(LINK, BAUD);
    uart_set_format(LINK, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(LINK, true);
    gpio_set_function(PIN_TX, UART_FUNCSEL_NUM(LINK, PIN_TX));
    gpio_set_function(PIN_RX, UART_FUNCSEL_NUM(LINK, PIN_RX));
    gpio_pull_up(PIN_RX);                               /* (an input with a pull-up: erratum E9) */
    irq_set_exclusive_handler(UART0_IRQ, on_uart);
    irq_set_enabled(UART0_IRQ, true);
    uart_set_irqs_enabled(LINK, true, false);
    nib_init(&nib, &PORT, &DESC);

    static char line[1024]; size_t ll = 0;
    for (;;) {
        while (rx_tail != rx_head) { const uint8_t b = rxq[rx_tail % RXQ]; rx_tail++; nib_rx(&nib, &b, 1); }
        nib_poll(&nib);
        const uint32_t now = time_us_32();
        if (rate && nib_running(&nib) && (int32_t)(now - next_ev_us) >= 0) {
            next_ev_us += 1000000u / rate;
            if ((int32_t)(now - next_ev_us) > 100000) next_ev_us = now;      /* (far behind: start again from now) */
            if (nib_event(&nib, 0, (uint16_t)(ev_count++ & 7u))) mark(PIN_MARK_EV);
        }
        if (pixel_until && (int32_t)(now - pixel_until) >= 0) { neopixel(0, 0, 0); pixel_until = 0; }
        for (int ch; (ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT; ) {
            if (ch == '\r' || ch == '\n') { line[ll] = 0; if (ll) command(line); ll = 0; }
            else if (ll + 1 < sizeof line) line[ll++] = (char)ch;
        }
    }
}
