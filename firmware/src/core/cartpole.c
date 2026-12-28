/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "picospinn/cartpole.h"
#include "picospinn/net.h"

static inline int32_t mul(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> PS_CP_Q); }
static inline int32_t dvd(int32_t a, int32_t b) { return (int32_t)(((int64_t)a << PS_CP_Q) / b); }

#define G      PS_CP_Q24(9.8)
#define MCART  PS_CP_Q24(1.0)
#define MPOLE  PS_CP_Q24(0.1)
#define MTOT   PS_CP_Q24(1.1)
#define HALFL  PS_CP_Q24(0.5)
#define MPL    PS_CP_Q24(0.05)          /* pole mass x half-length */
#define FOUR3  PS_CP_Q24(4.0 / 3.0)
#define DT     PS_CP_Q24(0.001)
#define TH_MAX PS_CP_Q24(12.0 * 3.14159265358979 / 180.0)
#define X_MAX  PS_CP_Q24(2.4)

/* Taylor series to x^11 by Horner, in 64-bit Q24 */
int32_t ps_cp_sin(int32_t a) {
    int64_t x = a, x2 = (x * x) >> PS_CP_Q, t = PS_CP_ONE;
    static const int32_t div[5] = { 110, 72, 42, 20, 6 };     /* (2k)(2k+1) for k = 5..1 */
    for (int k = 0; k < 5; k++) t = PS_CP_ONE - ((t * x2) >> PS_CP_Q) / div[k];
    return (int32_t)((x * t) >> PS_CP_Q);
}
int32_t ps_cp_cos(int32_t a) {
    int64_t x = a, x2 = (x * x) >> PS_CP_Q, t = PS_CP_ONE;
    static const int32_t div[5] = { 90, 56, 30, 12, 2 };      /* (2k-1)(2k) for k = 5..1 */
    for (int k = 0; k < 5; k++) t = PS_CP_ONE - ((t * x2) >> PS_CP_Q) / div[k];
    return (int32_t)t;
}

void ps_cp_init(ps_cp_state_t *s, uint32_t seed) {
    const int32_t span = PS_CP_Q24(0.05);
    for (int i = 0; i < 4; i++)
        s->v[i] = (int32_t)(ps_hash3(seed, 0xCA27u, (uint32_t)i) % (uint32_t)(2 * span + 1)) - span;
}

void ps_cp_step(ps_cp_state_t *s, int32_t f) {
    int32_t th = s->v[PS_CP_TH], thd = s->v[PS_CP_THD];
    int32_t sn = ps_cp_sin(th), cs = ps_cp_cos(th);
    int32_t temp = dvd(f + mul(mul(MPL, mul(thd, thd)), sn), MTOT);
    int32_t thacc = dvd(mul(G, sn) - mul(cs, temp), mul(HALFL, FOUR3 - dvd(mul(MPOLE, mul(cs, cs)), MTOT)));
    int32_t xacc = temp - dvd(mul(mul(MPL, thacc), cs), MTOT);
    s->v[PS_CP_X]   += mul(DT, s->v[PS_CP_XD]);
    s->v[PS_CP_XD]  += mul(DT, xacc);
    s->v[PS_CP_TH]  += mul(DT, thd);
    s->v[PS_CP_THD] += mul(DT, thacc);
}

bool ps_cp_failed(const ps_cp_state_t *s) {
    int32_t th = s->v[PS_CP_TH], x = s->v[PS_CP_X];
    return th > TH_MAX || th < -TH_MAX || x > X_MAX || x < -X_MAX;
}

const int32_t ps_cp_range[4] = { PS_CP_Q24(0.21), PS_CP_Q24(2.0), PS_CP_Q24(2.4), PS_CP_Q24(2.0) };

uint32_t ps_cp_rate(const ps_cp_state_t *s, uint8_t scheme, uint8_t channel, uint8_t i, uint8_t n, uint32_t rmax) {
    if (scheme == PS_CP_SIGNED) {
        unsigned var = channel >> 1;
        if (var > 3) return 0;
        int32_t v = s->v[var], r = ps_cp_range[var];
        if (channel & 1u) v = -v;
        if (v <= 0) return 0;
        if (v >= r) return rmax;
        return (uint32_t)(((uint64_t)rmax * (uint32_t)v) / (uint32_t)r);
    }
    if (channel > 3 || n < 2) return 0;
    int32_t r = ps_cp_range[channel];
    int32_t sigma = (int32_t)((2 * (int64_t)r) / (n - 1));
    int32_t c = -r + (int32_t)i * sigma;
    int64_t d = (((int64_t)s->v[channel] - c) << 16) / sigma;          /* distance in widths, Q16 */
    if (d > (8 << 16) || d < -(8 << 16)) return 0;
    int64_t h = ((d * d) >> 16) / 4;                                    /* z / 2 with z = d^2 / 2, Q16 */
    int64_t h2 = (h * h) >> 16, h3 = (h2 * h) >> 16;
    int64_t a = 65536 + h + h2 / 2 + h3 / 6;                            /* ~ e^(z/2) */
    int64_t den = (a * a) >> 16;                                        /* ~ e^z */
    return (uint32_t)(((uint64_t)rmax << 16) / (uint64_t)den);
}

void ps_cp_decode(ps_cp_decoder_t *d, uint32_t n_left, uint32_t n_right) {
    d->a_left  += (((int32_t)n_left << 16) - d->a_left) >> d->shift;
    d->a_right += (((int32_t)n_right << 16) - d->a_right) >> d->shift;
}

int32_t ps_cp_force(const ps_cp_decoder_t *d, int32_t fmax_q16) {
    int64_t num = (int64_t)d->a_right - d->a_left, den = (int64_t)d->a_right + d->a_left + 65536;
    return (int32_t)(((int64_t)fmax_q16 * 256 * num) / den);
}
