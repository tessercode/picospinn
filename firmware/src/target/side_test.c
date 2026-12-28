/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The node end of the side-channel bit-rate and throughput test (C8, docs/08 §9.1).
 * The tile controller drives it (!link baud / !link test, tools/loader/psload.py sidesweep):
 *
 *   SET_BAUD b   finish sending, switch to b, and fall back to the old rate unless a CONFIRM
 *                arrives at the new rate within 1.5 s (so a rate that does not work never
 *                strands the node: it comes back on its own)
 *   CONFIRM b    end the probation; answer ACK (requested, achieved)
 *   START ms size send   count DATA frames from the controller for ms (+0.3 s grace), and, if
 *                send, stream DATA frames of size payload bytes as fast as the wire takes them;
 *                then answer RESULT
 *
 * RESULT: u32 tx_frames, tx_payload_bytes, tx_line_bytes, rx_ok, rx_gaps, rx_pattern_errors,
 *         deframer good frames, deframer bad frames, UART RX overruns (all during the test), elapsed us.
 */
#include <string.h>
#include "pico/stdlib.h"
#include "side_uart.h"
#include "picospinn/frame.h"

static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static void wr32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

static uint32_t pending_baud, probation_req, probation_actual, old_baud;
static uint64_t probation_until;
static bool probation;

static bool running, sending;
static uint64_t t_start, t_end, t_report;
static uint16_t size;
static uint32_t seq, tx_frames, tx_payload, tx_line, rx_ok, rx_gaps, rx_pattern, rx_expect;
static bool rx_started;
static uint32_t good0, bad0, ovr0;

bool ps_side_test_busy(void) { return running || probation || pending_baud; }

static void send_ack(uint32_t req, uint32_t actual) {
    uint8_t f[9] = { PS_TEST_ACK };
    wr32(f + 1, req); wr32(f + 5, actual);
    ps_side_send(PS_FR_TEST, f, sizeof f);
}

void ps_side_test_on_frame(const uint8_t *p, size_t n) {
    if (!n) return;
    switch (p[0]) {
    case PS_TEST_SET_BAUD:
        if (n >= 5) pending_baud = rd32(p + 1);       /* acted on in ps_side_test_poll, outside the decoder */
        break;
    case PS_TEST_CONFIRM:
        if (n < 5) break;
        if (probation) { probation = false; send_ack(probation_req, probation_actual); }
        else send_ack(rd32(p + 1), ps_side_baud());   /* a ping at the current rate */
        break;
    case PS_TEST_START:
        if (n < 8 || running) break;
        size = (uint16_t)(p[5] | p[6] << 8);
        if (size < 5) size = 5;
        if (size > PS_FR_MAX) size = PS_FR_MAX;
        sending = p[7] != 0;
        t_start = time_us_64(); t_end = t_start + 1000ull * rd32(p + 1); t_report = t_end + 300000;
        seq = tx_frames = tx_payload = tx_line = rx_ok = rx_gaps = rx_pattern = 0;
        rx_started = false;
        ps_side_frame_stats(&good0, &bad0); ovr0 = ps_side_uart_rx_overruns();
        running = true;
        break;
    case PS_TEST_DATA: {
        if (!running || n < 5) break;
        uint32_t s = rd32(p + 1);
        bool ok = true;
        for (size_t j = 5; j < n; j++) if (p[j] != ps_test_pattern(s, (uint32_t)(j - 5))) { ok = false; break; }
        if (!ok) { rx_pattern++; break; }
        if (rx_started && s > rx_expect) rx_gaps += s - rx_expect;
        rx_started = true; rx_expect = s + 1;
        rx_ok++;
        break;
    }
    default: break;
    }
}

void ps_side_test_poll(void) {
    uint64_t now = time_us_64();
    if (pending_baud) {
        uint32_t want = pending_baud;
        pending_baud = 0;
        old_baud = ps_side_baud();
        probation_req = want;
        probation_actual = ps_side_set_baud(want);
        probation_until = time_us_64() + 1500000;
        probation = true;
    }
    if (probation && now >= probation_until) { probation = false; ps_side_set_baud(old_baud); }
    if (!running) return;
    if (sending && now < t_end) {
        uint8_t f[PS_FR_MAX];
        /* a few frames a call, so the main loop keeps decoding what arrives meanwhile */
        for (unsigned k = 0; k < 4u && ps_side_tx_free() >= PS_FR_ENCODED_MAX && time_us_64() < t_end; k++) {
            f[0] = PS_TEST_DATA; wr32(f + 1, seq);
            for (uint32_t j = 0; j + 5u < size; j++) f[5 + j] = ps_test_pattern(seq, j);
            tx_line += (uint32_t)ps_side_send(PS_FR_TEST, f, size);
            tx_frames++; tx_payload += size; seq++;
        }
    }
    if (now >= t_report) {
        running = false;
        uint32_t good, bad; ps_side_frame_stats(&good, &bad);
        uint32_t v[10] = { tx_frames, tx_payload, tx_line, rx_ok, rx_gaps, rx_pattern, good - good0, bad - bad0,
                           ps_side_uart_rx_overruns() - ovr0, (uint32_t)((sending ? t_end : now) - t_start) };
        uint8_t f[1 + sizeof v] = { PS_TEST_RESULT };
        for (unsigned k = 0; k < 10; k++) wr32(f + 1 + 4 * k, v[k]);
        ps_side_send(PS_FR_TEST, f, sizeof f);
    }
}
