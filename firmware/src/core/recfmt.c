/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Spike records as text: see recfmt.h. No printf, so it costs little on the neural core. */
#include "picospinn/recfmt.h"

typedef struct { char b[128]; size_t n; ps_recfmt_out_fn out; void *ctx; } buf_t;

static void flush(buf_t *w) { if (w->n) { w->out(w->ctx, w->b, w->n); w->n = 0; } }
static void put(buf_t *w, char c) { if (w->n == sizeof w->b) flush(w); w->b[w->n++] = c; }
static void put_dec(buf_t *w, uint32_t v) {
    char t[10]; int k = 0;
    do { t[k++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (k) put(w, t[--k]);
}
static const char HEX[] = "0123456789abcdef";
static void put_hex(buf_t *w, uint64_t v, int digits) {
    for (int k = digits - 1; k >= 0; k--) put(w, HEX[(v >> (4 * k)) & 0xFu]);
}
static unsigned popcount64(uint64_t m) { unsigned c = 0; while (m) { m &= m - 1u; c++; } return c; }

static void head(buf_t *w, char kind, uint32_t step, uint8_t pop) {
    put(w, '@'); put(w, kind); put(w, ' '); put_dec(w, step); put(w, ' '); put_dec(w, pop); put(w, ' ');
}

void ps_recfmt_step(uint32_t step, uint8_t pop, const uint16_t *base, const uint64_t *mask, unsigned n,
                    ps_recfmt_out_fn out, void *ctx) {
    buf_t w = { .n = 0, .out = out, .ctx = ctx };
    unsigned sparse = 0;
    for (unsigned k = 0; k < n; k++) {
        if (!mask[k]) continue;
        if (popcount64(mask[k]) > PS_RECFMT_DENSE) {
            head(&w, 'r', step, pop);
            put_hex(&w, mask[k], 16);
            if (base[k]) { put(&w, ' '); put_dec(&w, base[k]); }
            put(&w, '\n');
        } else sparse++;
    }
    if (sparse) {
        head(&w, 's', step, pop);
        for (unsigned k = 0; k < n; k++) {
            if (!mask[k] || popcount64(mask[k]) > PS_RECFMT_DENSE) continue;
            for (uint64_t m = mask[k]; m; m &= m - 1u) {
                unsigned i = (unsigned)__builtin_ctzll(m);
                put_hex(&w, (uint64_t)(base[k] + i), 3);
            }
        }
        put(&w, '\n');
    }
    flush(&w);
}
