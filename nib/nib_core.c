/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* nib_core: see nib_core.h and docs/25-nib-protocol.md. */
#include "nib_core.h"

#define HELLO_EVERY_US 1000000u

/* ---- the serial binding: type | payload | CRC-16/CCITT (little end), COBS, a zero before and after ---- */

uint16_t nib_crc16(const uint8_t *p, size_t n, uint16_t crc) {
    while (n--) {
        crc = (uint16_t)(crc ^ (uint16_t)((uint16_t)*p++ << 8));
        for (int k = 0; k < 8; k++) crc = (uint16_t)((crc & 0x8000u) ? ((unsigned)crc << 1) ^ 0x1021u : (unsigned)crc << 1);
    }
    return crc;
}

size_t nib_frame(uint8_t type, const uint8_t *payload, size_t n, uint8_t *out) {
    if (n > NIB_MSG_MAX) return 0;
    uint16_t crc = nib_crc16(&type, 1, 0xFFFFu);
    crc = nib_crc16(payload, n, crc);
    const uint8_t tail[2] = { (uint8_t)crc, (uint8_t)(crc >> 8) };
    out[0] = 0;
    size_t o = 2, code_at = 1;
    uint8_t code = 1;
    for (size_t i = 0; i < n + 3u; i++) {
        const uint8_t b = i == 0 ? type : i <= n ? payload[i - 1u] : tail[i - n - 1u];
        if (b == 0) { out[code_at] = code; code_at = o++; code = 1; continue; }
        out[o++] = b;
        if (++code == 0xFF) { out[code_at] = code; code_at = o++; code = 1; }
    }
    out[code_at] = code;
    out[o++] = 0;
    return o;
}

static void send(nib_t *nib, uint8_t type, const uint8_t *payload, size_t n) {
    uint8_t enc[NIB_ENC_MAX];
    const size_t m = nib_frame(type, payload, n, enc);
    if (m) nib->port.write(nib->port.ctx, enc, m);
}

static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

/* ---- messages out ---- */

static void say_hello(nib_t *nib) {
    uint8_t f[12u + 3u * NIB_CHANNELS_MAX];
    const nib_desc_t *d = &nib->desc;
    unsigned n_in = d->n_in, n_out = d->n_out;
    if (n_in > NIB_CHANNELS_MAX) n_in = NIB_CHANNELS_MAX;               /* (one HELLO's worth: docs/25 §4.1) */
    if (n_in + n_out > NIB_CHANNELS_MAX) n_out = NIB_CHANNELS_MAX - n_in;
    f[0] = NIB_VERSION; f[1] = d->level;
    put16(f + 2, d->board_kind); put16(f + 4, d->firmware); put16(f + 6, d->encoders); put16(f + 8, d->actuators);
    f[10] = (uint8_t)n_in; f[11] = (uint8_t)n_out;
    size_t n = 12;
    for (unsigned k = 0; k < n_in; k++, n += 3) { put16(f + n, d->in[k].neurons); f[n + 2] = d->in[k].kind; }
    for (unsigned k = 0; k < n_out; k++, n += 3) { put16(f + n, d->out[k].neurons); f[n + 2] = d->out[k].kind; }
    send(nib, NIB_HELLO, f, n);
    nib->hello_at = nib->port.micros(nib->port.ctx);
}

static void flush_events(nib_t *nib) {
    if (!nib->n_ev) return;
    nib->ev[0] = nib->seq++;
    send(nib, NIB_EV, nib->ev, 1u + 3u * nib->n_ev);
    nib->stats.ev_sent += nib->n_ev;
    nib->n_ev = 0;
}

void nib_fault(nib_t *nib, uint8_t code, uint8_t detail) {
    const uint8_t f[2] = { code, detail };
    send(nib, NIB_FAULT, f, 2);
}

void nib_state(nib_t *nib, const int32_t *values, unsigned n) {
    uint8_t f[24];
    if (n > 6) n = 6;
    for (unsigned k = 0; k < n; k++) {
        const uint32_t v = (uint32_t)values[k];
        f[4 * k] = (uint8_t)v; f[4 * k + 1] = (uint8_t)(v >> 8); f[4 * k + 2] = (uint8_t)(v >> 16); f[4 * k + 3] = (uint8_t)(v >> 24);
    }
    send(nib, NIB_STATE, f, 4u * n);
}

/* ---- the run ---- */

/* Out of a run, by whatever way: the actuators safe first, then the board told. */
static void stop(nib_t *nib, nib_state_t to) {
    const bool was = nib->state == NIB_ST_RUNNING;
    nib->state = to;
    nib->n_ev = 0;
    if (was && nib->port.safe) nib->port.safe(nib->port.ctx);
    if (was && nib->port.on_run) nib->port.on_run(nib->port.ctx, false);
}

static void on_message(nib_t *nib, uint8_t type, const uint8_t *p, size_t n) {
    switch (type) {
    case NIB_WELCOME:
        if (n < 14 || nib->state == NIB_ST_RUNNING) break;      /* (a repeat in a run changes nothing) */
        nib->welcome = (nib_welcome_t){ .version = p[0], .endpoint = p[1], .step_us = get32(p + 2), .max_in = get16(p + 6),
                                        .max_out = get16(p + 8), .batch = get16(p + 10), .watchdog_ms = get16(p + 12) };
        if (p[0] == 0 || p[0] > NIB_VERSION) {                  /* no version in common: say so once, then silence */
            if (p[0]) nib_fault(nib, NIB_FAULT_VERSION, p[0]);
            nib->state = NIB_ST_REFUSED;
        } else nib->state = NIB_ST_READY;
        break;
    case NIB_WHO:
        nib->stats.whos++;
        stop(nib, NIB_ST_HELLO);
        say_hello(nib);
        break;
    case NIB_RUN:
        if (n < 1) break;
        if (p[0] && nib->state == NIB_ST_READY) {
            nib->state = NIB_ST_RUNNING;
            nib->out_at = nib->port.micros(nib->port.ctx); nib->have_step = false; nib->n_ev = 0;
            if (nib->port.on_run) nib->port.on_run(nib->port.ctx, true);
        } else if (!p[0] && nib->state == NIB_ST_RUNNING) stop(nib, NIB_ST_READY);
        break;
    case NIB_OUT: {
        if (n < 5) break;
        if (nib->state == NIB_ST_READY) {                       /* a run is on, and its RUN never came: it is one */
            nib->state = NIB_ST_RUNNING; nib->have_step = false; nib->n_ev = 0;
            if (nib->port.on_run) nib->port.on_run(nib->port.ctx, true);
        }
        if (nib->state != NIB_ST_RUNNING) break;
        const uint32_t step = get32(p);
        nib_event_t ev[NIB_OUT_MAX];
        unsigned k = 0;
        for (size_t i = 5; i + 2 < n && k < NIB_OUT_MAX; i += 3, k++) ev[k] = (nib_event_t){ p[i], get16(p + i + 1) };
        if (nib->have_step && (int32_t)(step - nib->last_step) > 1) nib->stats.out_gaps += step - nib->last_step - 1u;
        else if (nib->have_step && (int32_t)(step - nib->last_step) < 1) nib->stats.out_back++;     /* a repeat, or a new run's */
        nib->last_step = step; nib->have_step = true;
        nib->out_at = nib->port.micros(nib->port.ctx);
        nib->stats.out_steps++; nib->stats.out_spikes += k; nib->stats.out_dropped += p[4];
        if (nib->port.on_out) nib->port.on_out(nib->port.ctx, step, p[4], ev, k);
        break;
    }
    case NIB_COUNTS: {
        if (n < 4 || nib->state != NIB_ST_RUNNING || !nib->port.on_counts) break;
        nib_count_t c[(NIB_MSG_MAX - 4u) / 3u];
        unsigned k = 0;
        for (size_t i = 4; i + 2 < n; i += 3, k++) c[k] = (nib_count_t){ p[i], get16(p + i + 1) };
        nib->port.on_counts(nib->port.ctx, get32(p), c, k);
        break;
    }
    default:
        if (nib->port.on_message) nib->port.on_message(nib->port.ctx, type, p, n);
    }
}

/* ---- bytes in ---- */

void nib_rx(nib_t *nib, const uint8_t *bytes, size_t n) {
    for (size_t i = 0; i < n; i++) {
        const uint8_t b = bytes[i];
        if (b == 0) {                                           /* the end of a frame */
            const bool any = nib->rx_started, ok = any && nib->rx_left == 0 && !nib->rx_overflow && nib->rx_n >= 3;
            const size_t len = nib->rx_n;
            nib->rx_n = 0; nib->rx_left = 0; nib->rx_code = 0; nib->rx_started = false; nib->rx_overflow = false;
            if (!any) continue;                                 /* (the zeros between frames) */
            if (!ok || nib_crc16(nib->rx, len - 2u, 0xFFFFu) != get16(nib->rx + len - 2u)) { nib->stats.rx_bad++; continue; }
            nib->stats.rx_frames++;
            on_message(nib, nib->rx[0], nib->rx + 1, len - 3u);
            continue;
        }
        if (nib->rx_left == 0) {                                /* a block's code */
            if (nib->rx_started && nib->rx_code != 0xFF) {      /* the zero the last block stood for */
                if (nib->rx_n < sizeof nib->rx) nib->rx[nib->rx_n++] = 0; else nib->rx_overflow = true;
            }
            nib->rx_started = true;
            nib->rx_code = b; nib->rx_left = (uint8_t)(b - 1u);
        } else {
            if (nib->rx_n < sizeof nib->rx) nib->rx[nib->rx_n++] = b; else nib->rx_overflow = true;
            nib->rx_left--;
        }
    }
}

/* ---- the board's calls ---- */

void nib_init(nib_t *nib, const nib_port_t *port, const nib_desc_t *desc) {
    *nib = (nib_t){ .port = *port, .desc = *desc, .state = NIB_ST_HELLO };
    say_hello(nib);
}

bool nib_event(nib_t *nib, uint8_t channel, uint16_t neuron) {
    if (nib->state != NIB_ST_RUNNING || nib->n_ev >= NIB_EV_MAX) { nib->stats.ev_refused++; return false; }
    uint8_t *e = nib->ev + 1u + 3u * nib->n_ev++;
    e[0] = channel; put16(e + 1, neuron);
    if (nib->n_ev == NIB_EV_MAX) flush_events(nib);              /* a message's worth: it goes now */
    return true;
}

void nib_poll(nib_t *nib) {
    const uint32_t now = nib->port.micros(nib->port.ctx);
    if (nib->state == NIB_ST_HELLO) {
        if (now - nib->hello_at >= HELLO_EVERY_US) say_hello(nib);
        return;
    }
    if (nib->state != NIB_ST_RUNNING) return;
    if (nib->welcome.watchdog_ms && now - nib->out_at > (uint32_t)nib->welcome.watchdog_ms * 1000u) {
        /* The endpoint has gone quiet: actuators safe, the endpoint told (if it hears), and HELLO again until it
         * answers, so that neither side has to be restarted for the other. */
        nib->stats.watchdogs++;
        stop(nib, NIB_ST_HELLO);
        nib_fault(nib, NIB_FAULT_WATCHDOG, 0);
        say_hello(nib);
        return;
    }
    flush_events(nib);
}
