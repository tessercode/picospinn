/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "side_uart.h"
#include "pico/stdlib.h"
#include "pico/stdio/driver.h"
#include "hardware/uart.h"
#include "hardware/irq.h"
#include "hardware/gpio.h"
#include PICOSPINN_BOARD_HEADER
#include "picospinn/frame.h"

#define TXQ 16384u
#define RXQ 4096u                 /* 4.4 ms at 9.375 Mbaud */
static uint8_t txq[TXQ], rxq[RXQ];
static volatile uint32_t tx_head, tx_tail, rx_head, rx_tail;    /* head: written by producer */
static volatile uint32_t rx_overruns, tx_waits;
static uart_inst_t *const U = uart0;

static void side_irq(void) {
    while (uart_is_readable(U)) {
        uint8_t c = (uint8_t)uart_get_hw(U)->dr;
        if (rx_head - rx_tail < RXQ) { rxq[rx_head % RXQ] = c; rx_head++; }
        else rx_overruns++;
    }
    while (uart_is_writable(U) && tx_tail != tx_head) { uart_get_hw(U)->dr = txq[tx_tail % TXQ]; tx_tail++; }
    if (tx_tail == tx_head) uart_set_irqs_enabled(U, true, false);   /* nothing left: TX interrupt off */
}

static void put_raw(const uint8_t *b, size_t n) {
    for (size_t i = 0; i < n; i++) {
        while (tx_head - tx_tail >= TXQ) { tx_waits++; tight_loop_contents(); }
        txq[tx_head % TXQ] = b[i];
        tx_head++;
    }
    uart_set_irqs_enabled(U, true, true);
    irq_set_pending(UART0_IRQ);                     /* start draining now (the FIFO may be empty) */
}

/* one frame, whole (core 0 only, like printf); returns the bytes it puts on the wire */
size_t ps_side_send(uint8_t type, const void *payload, size_t n) {
    uint8_t enc[PS_FR_ENCODED_MAX];
    size_t m = ps_frame_encode(type, (const uint8_t *)payload, n, enc);
    if (m) put_raw(enc, m);
    return m;
}

size_t ps_side_tx_free(void) { return TXQ - (size_t)(tx_head - tx_tail); }

static uint32_t side_baud = PS_SIDE_BAUD;
uint32_t ps_side_baud(void) { return side_baud; }

/* finish sending everything queued, then change the bit rate; returns the rate the UART achieved */
uint32_t ps_side_set_baud(uint32_t baud) {
    while (tx_tail != tx_head) tight_loop_contents();
    uart_tx_wait_blocking(U);
    side_baud = uart_set_baudrate(U, baud);
    return side_baud;
}

/* console output: TEXT frames */
static void side_out(const char *buf, int len) {
    while (len > 0) {
        int k = len > (int)PS_FR_MAX ? (int)PS_FR_MAX : len;
        ps_side_send(PS_FR_TEXT, buf, (size_t)k);
        buf += k; len -= k;
    }
}

/* console input: the text of TEXT frames; other frames go to ps_side_on_frame */
static ps_deframer_t rx_deframer;
static uint8_t text[512];
static uint32_t text_head, text_tail;
__attribute__((weak)) void ps_side_on_frame(uint8_t type, const uint8_t *payload, size_t n) { (void)type; (void)payload; (void)n; }

void ps_side_poll(void) {
    while (rx_tail != rx_head) {
        uint8_t c = rxq[rx_tail % RXQ]; rx_tail++;
        uint8_t type; const uint8_t *p; size_t n;
        if (!ps_deframe_push(&rx_deframer, c, &type, &p, &n)) continue;
        if (type == PS_FR_TEXT) {
            for (size_t i = 0; i < n; i++) if (text_head - text_tail < sizeof text) text[text_head++ % sizeof text] = p[i];
        } else ps_side_on_frame(type, p, n);
    }
}

static int side_in(char *buf, int len) {
    ps_side_poll();
    int n = 0;
    while (n < len && text_tail != text_head) buf[n++] = (char)text[text_tail++ % sizeof text];
    return n ? n : PICO_ERROR_NO_DATA;
}

void ps_side_frame_stats(uint32_t *good, uint32_t *bad) { *good = rx_deframer.frames; *bad = rx_deframer.bad_crc + rx_deframer.bad_shape; }

static stdio_driver_t side_driver = { .out_chars = side_out, .in_chars = side_in, .crlf_enabled = false };

void ps_side_uart_init(void) {
    side_baud = uart_init(U, PS_SIDE_BAUD);
    uart_set_fifo_enabled(U, true);
    gpio_set_function(PS_PIN_UART_TX, UART_FUNCSEL_NUM(U, PS_PIN_UART_TX));
    gpio_set_function(PS_PIN_UART_RX, UART_FUNCSEL_NUM(U, PS_PIN_UART_RX));
    gpio_pull_up(PS_PIN_UART_RX);
    ps_deframer_init(&rx_deframer);
    irq_set_exclusive_handler(UART0_IRQ, side_irq);
    irq_set_enabled(UART0_IRQ, true);
    uart_set_irqs_enabled(U, true, false);
    stdio_set_driver_enabled(&side_driver, true);
}

uint32_t ps_side_uart_rx_overruns(void) { return rx_overruns; }
uint32_t ps_side_uart_tx_waits(void) { return tx_waits; }
