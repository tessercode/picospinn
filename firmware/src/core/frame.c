/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "picospinn/frame.h"

/* CRC-16/CCITT (poly 0x1021), one table lookup a byte: the side channels run at up to
 * ~1 MB/s per node, and the bitwise loop cost ~40 cycles a byte. */
static uint16_t crc_table[256];
static bool crc_table_ready;
static void crc_table_init(void) {
    for (unsigned b = 0; b < 256; b++) {
        uint16_t c = (uint16_t)(b << 8);
        for (int k = 0; k < 8; k++) c = (uint16_t)((c & 0x8000u) ? ((unsigned)c << 1) ^ 0x1021u : (unsigned)c << 1);
        crc_table[b] = c;
    }
    crc_table_ready = true;
}

uint16_t ps_crc16(const uint8_t *p, size_t n, uint16_t crc) {
    if (!crc_table_ready) crc_table_init();
    while (n--) crc = (uint16_t)((unsigned)crc << 8) ^ crc_table[(uint8_t)(crc >> 8) ^ *p++];
    return crc;
}

size_t ps_frame_encode(uint8_t type, const uint8_t *payload, size_t n, uint8_t *out) {
    if (n > PS_FR_MAX) return 0;
    uint8_t raw[PS_FR_MAX + 3u];
    raw[0] = type;
    for (size_t i = 0; i < n; i++) raw[1 + i] = payload[i];
    uint16_t crc = ps_crc16(raw, n + 1u, 0xFFFFu);
    raw[n + 1u] = (uint8_t)crc; raw[n + 2u] = (uint8_t)(crc >> 8);
    out[0] = 0;                                        /* leading delimiter */
    size_t len = n + 3u, o = 2, code_at = 1;
    uint8_t code = 1;
    for (size_t i = 0; i < len; i++) {
        if (raw[i] == 0) { out[code_at] = code; code_at = o++; code = 1; continue; }
        out[o++] = raw[i];
        if (++code == 0xFF) { out[code_at] = code; code_at = o++; code = 1; }
    }
    out[code_at] = code;
    out[o++] = 0;
    return o;
}

void ps_deframer_init(ps_deframer_t *d) {
    d->n = 0; d->code = 0; d->left = 0; d->started = false; d->overflow = false;
    d->frames = d->bad_crc = d->bad_shape = 0;
}

static void put(ps_deframer_t *d, uint8_t b) {
    if (d->n < sizeof d->buf) d->buf[d->n++] = b; else d->overflow = true;
}

bool ps_deframe_push(ps_deframer_t *d, uint8_t byte, uint8_t *type, const uint8_t **payload, size_t *len) {
    if (byte == 0) {                                   /* end of a frame */
        bool ok = d->started && d->left == 0 && !d->overflow && d->n >= 3;
        size_t n = d->n;
        bool any = d->started;
        d->n = 0; d->code = 0; d->left = 0; d->started = false; d->overflow = false;
        if (!any) return false;                        /* idle zeros between frames */
        if (!ok) { d->bad_shape++; return false; }
        uint16_t crc = (uint16_t)(d->buf[n - 2] | d->buf[n - 1] << 8);
        if (ps_crc16(d->buf, n - 2, 0xFFFFu) != crc) { d->bad_crc++; return false; }
        d->frames++;
        *type = d->buf[0]; *payload = d->buf + 1; *len = n - 3;
        return true;
    }
    if (d->left == 0) {                                /* a block code */
        if (d->started && d->code != 0xFF) put(d, 0);  /* the zero the last block stood for */
        d->started = true;
        d->code = byte; d->left = (uint8_t)(byte - 1);
    } else {
        put(d, byte);
        d->left--;
    }
    return false;
}
