/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The chat's language model (chat_model.h): a pre-norm transformer encoder, int8 weights, float math.
 * The same computation as tools/chat/model/train.py's Encoder with quantise_int8 applied.
 */
#include "chat_model.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

/* On the controller the inner loops run from RAM: weights stream through flash's 16 KiB cache, which would keep
 * evicting the loops' own code. On the host this is nothing. */
#if defined(__arm__)
#define CM_HOT __attribute__((section(".time_critical.chat_model"), noinline))
#else
#define CM_HOT
#endif

_Static_assert(sizeof(cm_header_t) == 60, "cm_header_t is the file's 60-byte header");
_Static_assert(offsetof(cm_header_t, t_change) == 28 && offsetof(cm_header_t, crc) == 56, "header layout");
_Static_assert(sizeof(cm_tensor_t) == 20, "cm_tensor_t is the file's 20-byte directory entry");

/* tensors, in the file's order */
enum { T_WORD, T_TRI, T_POS, T_LAYER0 };
enum { L_IN_W, L_IN_B, L_OUT_W, L_OUT_B, L_N1_W, L_N1_B, L_N2_W, L_N2_B, L_L1_W, L_L1_B, L_L2_W, L_L2_B, L_PARTS };
#define T_AFTER(m) ((unsigned)T_LAYER0 + (unsigned)(m)->h.layers * (unsigned)L_PARTS)   /* norm_w norm_b cls_w cls_b tag_w tag_b */

const char *chat_model_err_str(cm_err_t e) {
    switch (e) {
    case CM_OK: return "ok";
    case CM_ERR_SHORT: return "the file is shorter than it says";
    case CM_ERR_MAGIC: return "not a chat model file";
    case CM_ERR_VERSION: return "a model file of another version";
    case CM_ERR_CRC: return "the file is damaged (CRC)";
    case CM_ERR_REGISTRY: return "trained for another tool registry";
    case CM_ERR_SHAPE: return "a model shape this firmware cannot run";
    case CM_ERR_TOOLS: return "a class names a tool this firmware does not have";
    }
    return "?";
}

static uint32_t crc32(const uint8_t *p, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

static cm_tensor_t tensor(const chat_model_t *m, unsigned i) {
    cm_tensor_t t;
    memcpy(&t, m->blob + m->h.dir_off + 20u * i, sizeof t);
    return t;
}
static float fl(const uint8_t *p, uint32_t i) { float f; memcpy(&f, p + 4u * i, sizeof f); return f; }

static int tool_index(const char *name, size_t n) {
    for (unsigned i = 0; i < chat_ntools; i++)
        if (strlen(chat_tools[i].name) == n && !memcmp(chat_tools[i].name, name, n)) return (int)i;
    return -1;
}

static void class_name(const chat_model_t *m, int cls, const char **s, size_t *n) {
    const uint8_t *p = m->blob + m->class_off[cls];
    *n = p[0]; *s = (const char *)p + 1;
}

void chat_model_class(const chat_model_t *m, int cls, char *out, size_t cap) {
    const char *s; size_t n;
    class_name(m, cls, &s, &n);
    if (n >= cap) n = cap - 1;
    memcpy(out, s, n); out[n] = 0;
}

cm_err_t chat_model_open(chat_model_t *m, const void *blob, size_t len, uint32_t registry_hash) {
    memset(m, 0, sizeof *m);
    if (len < sizeof m->h) return CM_ERR_SHORT;
    m->blob = (const uint8_t *)blob;
    memcpy(&m->h, blob, sizeof m->h);
    const cm_header_t *h = &m->h;
    if (h->magic != CM_MAGIC) return CM_ERR_MAGIC;
    if (h->version != CM_VERSION || h->hdrsize != sizeof m->h) return CM_ERR_VERSION;
    if (h->total > len) return CM_ERR_SHORT;
    if (crc32(m->blob + sizeof m->h, h->total - sizeof m->h) != h->crc) return CM_ERR_CRC;
    if (h->registry_hash != registry_hash) return CM_ERR_REGISTRY;
    if (h->d > CM_MAXD || h->ff > CM_MAXFF || !h->heads || h->heads > CM_MAXHEADS || h->d % h->heads || h->d % 4u || h->ff % 4u ||
        h->nclasses > CM_MAXCLASS || h->ntags != CM_NTAGS || h->maxlen < 1 || h->ntensors != T_AFTER(m) + 6u)
        return CM_ERR_SHAPE;
    /* shapes of every tensor */
    const uint32_t d = h->d;
    struct { unsigned i; uint32_t rows, cols; } want[] = {
        { T_WORD, h->nwords, d }, { T_TRI, h->ntri, d }, { T_POS, h->maxlen, d },
    };
    for (unsigned k = 0; k < sizeof want / sizeof want[0]; k++) {
        cm_tensor_t t = tensor(m, want[k].i);
        if (t.kind != 1 || t.rows != want[k].rows || t.cols != want[k].cols) return CM_ERR_SHAPE;
    }
    for (unsigned l = 0; l < h->layers; l++) {
        static const uint32_t rows_of[L_PARTS] = { 3, 3, 1, 1, 1, 1, 1, 1, 0, 0, 1, 1 };   /* times d; 0: ff */
        for (unsigned p = 0; p < L_PARTS; p++) {
            cm_tensor_t t = tensor(m, T_LAYER0 + l * L_PARTS + p);
            uint32_t rows = rows_of[p] ? rows_of[p] * d : h->ff;
            bool mat = p == L_IN_W || p == L_OUT_W || p == L_L1_W || p == L_L2_W;
            uint32_t cols = mat ? (p == L_L2_W ? h->ff : d) : 1;
            if (t.kind != (mat ? 1u : 0u) || t.rows != rows || t.cols != cols) return CM_ERR_SHAPE;
        }
    }
    unsigned a = T_AFTER(m);
    cm_tensor_t cw = tensor(m, a + 2), tw = tensor(m, a + 4);
    if (cw.rows != h->nclasses || cw.cols != d || tw.rows != CM_NTAGS || tw.cols != d) return CM_ERR_SHAPE;
    /* vocabulary: offsets after the words, then the sorted ids */
    const uint8_t *p = m->blob + h->vocab_off;
    for (unsigned i = 0; i < h->nwords; i++) p += 1u + p[0];
    while ((size_t)(p - m->blob) % 4u) p++;
    m->woff = (const uint32_t *)(const void *)p;
    m->sorted = (const uint16_t *)(const void *)(p + 4u * h->nwords);
    /* classes, each a tool this firmware has (or "none") */
    p = m->blob + h->classes_off;
    for (unsigned i = 0; i < h->nclasses; i++) {
        m->class_off[i] = (uint32_t)(p - m->blob);
        const char *s = (const char *)p + 1; size_t n = p[0];
        const char *at = memchr(s, '@', n);
        size_t tn = at ? (size_t)(at - s) : n;
        if (!(tn == 4 && !memcmp(s, "none", 4)) && tool_index(s, tn) < 0) return CM_ERR_TOOLS;
        p += 1u + n;
    }
    return CM_OK;
}

/* ---------------------------------------------------------------- the pieces */
static int word_id(const chat_model_t *m, const char *w) {
    size_t n = strlen(w);
    int lo = 0, hi = (int)m->h.nwords - 1;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        uint16_t id = m->sorted[mid];
        const uint8_t *e = m->blob + m->woff[id];
        size_t en = e[0];
        int c = memcmp(e + 1, w, en < n ? en : n);
        if (!c) c = en < n ? -1 : en > n ? 1 : 0;
        if (!c) return id;
        if (c < 0) lo = mid + 1; else hi = mid - 1;
    }
    return 1;                                                   /* <unk> */
}

static int trigrams(const char *w, uint16_t *out) {
    size_t n = strlen(w);
    if (n >= 2 && w[0] == '<' && w[n - 1] == '>') return 0;     /* placeholders have none */
    char b[24];
    size_t bn = 0;
    b[bn++] = '#';
    for (size_t i = 0; i < n && bn < sizeof b - 1; i++) b[bn++] = w[i];
    b[bn++] = '#';
    int k = 0;
    for (size_t i = 0; i + 3 <= bn && k < (int)CM_TRI; i++) {
        uint32_t h = 2166136261u;
        for (size_t j = 0; j < 3; j++) { h ^= (uint8_t)b[i + j]; h *= 16777619u; }
        out[k++] = (uint16_t)(1u + h % 2047u);
    }
    return k;
}

/* For every token t: Y[t][r] = scale[r] * sum_k q[r][k] X[t][k] + bias[r], r = r0 .. r0+nr-1. Each weight row is
 * read once and applied to all tokens, so the weights stream past once per request. xs, ys: row strides. */
static CM_HOT void linear_f(const chat_model_t *m, int8_t *rowbuf, float *rowf, unsigned wi, unsigned bi, const float *X, size_t xs, float *Y,
                          size_t ys, uint32_t r0, uint32_t nr, uint32_t T) {
    cm_tensor_t w = tensor(m, wi), b = tensor(m, bi);
    const int8_t *q = (const int8_t *)(m->blob + w.data);
    const uint8_t *s = m->blob + w.scale, *bias = m->blob + b.data;
    const uint32_t n = w.cols, n4 = n & ~3u;
    for (uint32_t r = 0; r < nr; r++) {
        /* the row read from flash once, as floats, then used for every token */
        memcpy(rowbuf, q + (size_t)(r0 + r) * n, n);
        for (uint32_t k = 0; k < n; k++) rowf[k] = (float)rowbuf[k];
        const float sc = fl(s, r0 + r), bb = fl(bias, r0 + r);
        uint32_t t = 0;
        for (; t + 4 <= T; t += 4) {                            /* four tokens at a time: each weight loaded once for four */
            const float *x0 = X + t * xs, *x1 = x0 + xs, *x2 = x1 + xs, *x3 = x2 + xs;
            float a0 = 0.0f, a1 = 0.0f, a2 = 0.0f, a3 = 0.0f;
            for (uint32_t k = 0; k < n; k++) { const float wk = rowf[k]; a0 += wk * x0[k]; a1 += wk * x1[k]; a2 += wk * x2[k]; a3 += wk * x3[k]; }
            Y[t * ys + r] = a0 * sc + bb; Y[(t + 1) * ys + r] = a1 * sc + bb;
            Y[(t + 2) * ys + r] = a2 * sc + bb; Y[(t + 3) * ys + r] = a3 * sc + bb;
        }
        for (; t < T; t++) {                                    /* the rest: four sums, so the FPU overlaps them */
            const float *x = X + t * xs;
            float a0 = 0.0f, a1 = 0.0f, a2 = 0.0f, a3 = 0.0f;
            uint32_t k = 0;
            for (; k < n4; k += 4) { a0 += rowf[k] * x[k]; a1 += rowf[k + 1] * x[k + 1]; a2 += rowf[k + 2] * x[k + 2]; a3 += rowf[k + 3] * x[k + 3]; }
            for (; k < n; k++) a0 += rowf[k] * x[k];
            Y[t * ys + r] = ((a0 + a1) + (a2 + a3)) * sc + bb;
        }
    }
}

/* The integer product. SXTB16 sign-extends bytes 0 and 2 (or, rotated, 1 and 3) of a word into two int16 halves;
 * SMLAD multiplies the halves pairwise and adds both to an int32: four int8 products in four instructions. The
 * portable versions give the same integers, so the host and the controller sum exactly alike. */
#if defined(__ARM_FEATURE_DSP) && __ARM_FEATURE_DSP
#include <arm_acle.h>
#define SXTB16(x)     __sxtb16(x)
/* a rotate by 8 written out (as __ror(x, 8)): arm_acle.h's __ror is missing from some toolchains
 * (Ubuntu's arm-none-eabi-gcc 13.2), and GCC makes this one ROR all the same */
#define SXTB16_8(x)   __sxtb16((uint32_t)(x) >> 8 | (uint32_t)(x) << 24)
#define SMLAD(a, b, c) ((int32_t)__smlad((a), (b), (uint32_t)(c)))
#else
static inline uint32_t SXTB16(uint32_t x) { return (uint32_t)(uint16_t)(int16_t)(int8_t)x | (uint32_t)(int16_t)(int8_t)(x >> 16) << 16; }
static inline uint32_t SXTB16_8(uint32_t x) { return SXTB16(x >> 8 | x << 24); }
static inline int32_t SMLAD(uint32_t a, uint32_t b, int32_t c) {
    return c + (int32_t)(int16_t)a * (int16_t)b + (int32_t)(int16_t)(a >> 16) * (int16_t)(b >> 16);
}
#endif
static inline uint32_t ld32(const void *p) { uint32_t w; memcpy(&w, p, 4); return w; }
static inline void st32(void *p, uint32_t w) { memcpy(p, &w, 4); }

/* int8: a product's input X (T rows, n floats each, stride xs floats) quantised in place, x = q * ws->xs[t].
 * Each group of four values becomes two words of int16 halves, paired as SXTB16 pairs a weight word
 * (0 with 2, 1 with 3), so the inner loop needs only loads and SMLAD. They fill the first half of each row:
 * X's floats are gone, so this is done once its last float use is over (the products read only the words). */
static CM_HOT void quantise(chat_model_ws_t *ws, float *X, size_t xs, uint32_t n, uint32_t T) {
    for (uint32_t t = 0; t < T; t++) {
        float *x = X + t * xs;
        float mx = 0.0f;
        for (uint32_t k = 0; k < n; k++) { float a = fabsf(x[k]); if (a > mx) mx = a; }
        const float inv = mx > 0.0f ? 127.0f / mx : 0.0f;
        ws->xs[t] = mx / 127.0f;
        uint8_t *out = (uint8_t *)x;
        for (uint32_t j = 0; j < n / 4u; j++) {          /* writes bytes 8j..8j+7, after reading 16j..16j+15 */
            int32_t q[4];
            for (uint32_t i = 0; i < 4; i++) { float v = x[4u * j + i] * inv; q[i] = (int32_t)(v + (v >= 0.0f ? 0.5f : -0.5f)); }
            st32(out + 8u * j, (uint32_t)(uint16_t)q[0] | (uint32_t)(uint16_t)q[2] << 16);
            st32(out + 8u * j + 4u, (uint32_t)(uint16_t)q[1] | (uint32_t)(uint16_t)q[3] << 16);
        }
    }
}

/* Y[t][r] = scale[r] xs[t] sum_k q[r][k] xq[t][k] + bias[r], X quantised (quantise) */
static CM_HOT void linear_i8(const chat_model_t *m, chat_model_ws_t *ws, unsigned wi, unsigned bi, const float *X, size_t xs, float *Y,
                             size_t ys, uint32_t r0, uint32_t nr, uint32_t T) {
    cm_tensor_t w = tensor(m, wi), b = tensor(m, bi);
    const int8_t *q = (const int8_t *)(m->blob + w.data);
    const uint8_t *s = m->blob + w.scale, *bias = m->blob + b.data;
    const uint32_t n = w.cols, nw = n / 4u;
    const uint8_t *XB = (const uint8_t *)X;
    const size_t xb = 4u * xs;                           /* bytes per row */
    uint32_t *wp = ws->r.wp;
    for (uint32_t r = 0; r < nr; r++) {
        memcpy(ws->row, q + (size_t)(r0 + r) * n, n);
        for (uint32_t j = 0; j < nw; j++) { uint32_t v = ld32(ws->row + 4u * j); wp[2u * j] = SXTB16(v); wp[2u * j + 1u] = SXTB16_8(v); }
        const float sc = fl(s, r0 + r), bb = fl(bias, r0 + r);
        uint32_t t = 0;
        for (; t + 4 <= T; t += 4) {
            const uint8_t *x0 = XB + t * xb, *x1 = x0 + xb, *x2 = x1 + xb, *x3 = x2 + xb;
            int32_t a0 = 0, a1 = 0, a2 = 0, a3 = 0;
            for (uint32_t j = 0; j < nw; j++) {
                const uint32_t we = wp[2u * j], wo = wp[2u * j + 1u], o = 8u * j;
                a0 = SMLAD(we, ld32(x0 + o), a0); a0 = SMLAD(wo, ld32(x0 + o + 4u), a0);
                a1 = SMLAD(we, ld32(x1 + o), a1); a1 = SMLAD(wo, ld32(x1 + o + 4u), a1);
                a2 = SMLAD(we, ld32(x2 + o), a2); a2 = SMLAD(wo, ld32(x2 + o + 4u), a2);
                a3 = SMLAD(we, ld32(x3 + o), a3); a3 = SMLAD(wo, ld32(x3 + o + 4u), a3);
            }
            Y[t * ys + r] = (float)a0 * (sc * ws->xs[t]) + bb; Y[(t + 1) * ys + r] = (float)a1 * (sc * ws->xs[t + 1]) + bb;
            Y[(t + 2) * ys + r] = (float)a2 * (sc * ws->xs[t + 2]) + bb; Y[(t + 3) * ys + r] = (float)a3 * (sc * ws->xs[t + 3]) + bb;
        }
        for (; t < T; t++) {
            const uint8_t *x = XB + t * xb;
            int32_t a = 0;
            for (uint32_t j = 0; j < nw; j++) { a = SMLAD(wp[2u * j], ld32(x + 8u * j), a); a = SMLAD(wp[2u * j + 1u], ld32(x + 8u * j + 4u), a); }
            Y[t * ys + r] = (float)a * (sc * ws->xs[t]) + bb;
        }
    }
}

/* Before the products that read X: int8 quantises it in place (X is not read as floats after) */
static void prep(const chat_model_t *m, chat_model_ws_t *ws, float *X, size_t xs, uint32_t n, uint32_t T) {
    if (m->int8) quantise(ws, X, xs, n, T);
}
static void linear(const chat_model_t *m, chat_model_ws_t *ws, unsigned wi, unsigned bi, const float *X, size_t xs, float *Y,
                   size_t ys, uint32_t r0, uint32_t nr, uint32_t T) {
    if (m->int8) linear_i8(m, ws, wi, bi, X, xs, Y, ys, r0, nr, T);
    else linear_f(m, ws->row, ws->r.rowf, wi, bi, X, xs, Y, ys, r0, nr, T);
}

static CM_HOT void layer_norm(const chat_model_t *m, unsigned wi, unsigned bi, const float *x, float *y, uint32_t d) {
    float mean = 0.0f, var = 0.0f;
    for (uint32_t i = 0; i < d; i++) mean += x[i];
    mean /= (float)d;
    for (uint32_t i = 0; i < d; i++) { float t = x[i] - mean; var += t * t; }
    var /= (float)d;
    float inv = 1.0f / sqrtf(var + 1e-5f);
    const uint8_t *w = m->blob + tensor(m, wi).data, *b = m->blob + tensor(m, bi).data;
    for (uint32_t i = 0; i < d; i++) y[i] = (x[i] - mean) * inv * fl(w, i) + fl(b, i);
}

static CM_HOT void add_row(const chat_model_t *m, unsigned ti, uint32_t row, float *x, uint32_t d) {
    cm_tensor_t t = tensor(m, ti);
    const int8_t *q = (const int8_t *)(m->blob + t.data) + (size_t)row * d;
    float s = fl(m->blob + t.scale, row);
    for (uint32_t i = 0; i < d; i++) x[i] += (float)q[i] * s;
}

/* ---------------------------------------------------------------- the model */
CM_HOT void chat_model_run(const chat_model_t *m, const chat_lex_t *lx, chat_model_ws_t *ws, chat_model_out_t *out) {
    const uint32_t d = m->h.d, heads = m->h.heads, dh = d / heads;
    uint32_t T = (uint32_t)lx->ntok;
    if (T > m->h.maxlen) T = m->h.maxlen;
    if (T > CM_MAXT) T = CM_MAXT;
    if (m->maxt && T > m->maxt) T = m->maxt;
    memset(out, 0, sizeof *out);
    out->cls = 0; out->tool = -1; out->bval = -1;
    if (!T) return;                                             /* nothing typed: "none" */

    /* embeddings: word + its trigrams + position */
    for (uint32_t t = 0; t < T; t++) {
        float *x = ws->x[t];
        memset(x, 0, d * sizeof *x);
        add_row(m, T_WORD, (uint32_t)word_id(m, lx->tok[t]), x, d);
        uint16_t tri[CM_TRI];
        int nt = trigrams(lx->tok[t], tri);
        for (int k = 0; k < nt; k++) add_row(m, T_TRI, tri[k], x, d);
        add_row(m, T_POS, t, x, d);
    }

    const float inv_sqrt = 1.0f / sqrtf((float)dh);
    const size_t D = CM_MAXD, F = 2 * CM_MAXD;         /* F: the feed-forward rows' stride */
    for (uint32_t l = 0; l < m->h.layers; l++) {
        unsigned L = T_LAYER0 + l * L_PARTS;
        /* self-attention on norm1(x) */
        for (uint32_t t = 0; t < T; t++) layer_norm(m, L + L_N1_W, L + L_N1_B, ws->x[t], ws->h[t], d);
        prep(m, ws, &ws->h[0][0], D, d, T);
        linear(m, ws, L + L_IN_W, L + L_IN_B, &ws->h[0][0], D, &ws->q[0][0], D, 0, d, T);
        linear(m, ws, L + L_IN_W, L + L_IN_B, &ws->h[0][0], D, &ws->u.kv.k[0][0], D, d, d, T);
        linear(m, ws, L + L_IN_W, L + L_IN_B, &ws->h[0][0], D, &ws->u.kv.v[0][0], D, 2 * d, d, T);
        for (uint32_t t = 0; t < T; t++)                         /* the heads' outputs go into h (no longer needed) */
            for (uint32_t hd = 0; hd < heads; hd++) {
                const uint32_t o = hd * dh;
                float mx = -INFINITY;
                for (uint32_t s = 0; s < T; s++) {
                    float a = 0.0f;
                    for (uint32_t i = 0; i < dh; i++) a += ws->q[t][o + i] * ws->u.kv.k[s][o + i];
                    ws->att[s] = a * inv_sqrt;
                    if (ws->att[s] > mx) mx = ws->att[s];
                }
                float sum = 0.0f;
                for (uint32_t s = 0; s < T; s++) { ws->att[s] = expf(ws->att[s] - mx); sum += ws->att[s]; }
                for (uint32_t i = 0; i < dh; i++) {
                    float a = 0.0f;
                    for (uint32_t s = 0; s < T; s++) a += ws->att[s] * ws->u.kv.v[s][o + i];
                    ws->h[t][o + i] = a / sum;
                }
            }
        prep(m, ws, &ws->h[0][0], D, d, T);
        linear(m, ws, L + L_OUT_W, L + L_OUT_B, &ws->h[0][0], D, &ws->q[0][0], D, 0, d, T);
        for (uint32_t t = 0; t < T; t++) for (uint32_t i = 0; i < d; i++) ws->x[t][i] += ws->q[t][i];
        /* feed-forward on norm2(x) */
        for (uint32_t t = 0; t < T; t++) layer_norm(m, L + L_N2_W, L + L_N2_B, ws->x[t], ws->h[t], d);
        prep(m, ws, &ws->h[0][0], D, d, T);
        linear(m, ws, L + L_L1_W, L + L_L1_B, &ws->h[0][0], D, &ws->u.ff[0][0], F, 0, m->h.ff, T);
        for (uint32_t t = 0; t < T; t++) for (uint32_t i = 0; i < m->h.ff; i++) if (ws->u.ff[t][i] < 0.0f) ws->u.ff[t][i] = 0.0f;
        prep(m, ws, &ws->u.ff[0][0], F, m->h.ff, T);
        linear(m, ws, L + L_L2_W, L + L_L2_B, &ws->u.ff[0][0], F, &ws->q[0][0], D, 0, d, T);
        for (uint32_t t = 0; t < T; t++) for (uint32_t i = 0; i < d; i++) ws->x[t][i] += ws->q[t][i];
    }

    /* final norm; the class from the mean over tokens, a tag for each placeholder */
    const unsigned A = T_AFTER(m);
    memset(ws->pooled, 0, d * sizeof *ws->pooled);
    for (uint32_t t = 0; t < T; t++) {
        layer_norm(m, A + 0, A + 1, ws->x[t], ws->x[t], d);      /* in place: x is not needed raw again */
        for (uint32_t i = 0; i < d; i++) ws->pooled[i] += ws->x[t][i];
    }
    for (uint32_t i = 0; i < d; i++) ws->pooled[i] /= (float)T;
    const uint32_t nc = m->h.nclasses;
    prep(m, ws, ws->pooled, 0, d, 1);
    linear(m, ws, A + 2, A + 3, ws->pooled, 0, ws->logits, 0, 0, nc, 1);
    float mx = -INFINITY, sum = 0.0f;
    for (uint32_t c = 0; c < nc; c++) if (ws->logits[c] > mx) mx = ws->logits[c];
    for (uint32_t c = 0; c < nc; c++) sum += expf(ws->logits[c] - mx);
    int top[3] = { -1, -1, -1 };
    for (int k = 0; k < 3; k++)
        for (uint32_t c = 0; c < nc; c++) {
            if ((int)c == top[0] || (int)c == top[1]) continue;
            if (top[k] < 0 || ws->logits[c] > ws->logits[top[k]]) top[k] = (int)c;
        }
    out->cls = top[0];
    out->p = expf(ws->logits[top[0]] - mx) / sum;
    memcpy(out->top, top, sizeof top);
    for (int k = 0; k < 3; k++) {                               /* each likely class's tool */
        const char *cs; size_t cn;
        out->top_tool[k] = -1;
        if (top[k] < 0) continue;
        class_name(m, top[k], &cs, &cn);
        const char *ca = memchr(cs, '@', cn);
        size_t ctn = ca ? (size_t)(ca - cs) : cn;
        if (!(ctn == 4 && !memcmp(cs, "none", 4))) out->top_tool[k] = tool_index(cs, ctn);
    }

    /* the class's tool, and its 0-or-1 argument when the class carries one */
    const char *s; size_t n;
    class_name(m, out->cls, &s, &n);
    const char *at = memchr(s, '@', n);
    size_t tn = at ? (size_t)(at - s) : n;
    out->tool = (tn == 4 && !memcmp(s, "none", 4)) ? -1 : tool_index(s, tn);
    if (at && (size_t)(at - s) + 1 < n) out->bval = at[1] - '0';
    unsigned limit = 0;                                          /* tags only for arguments the tool has */
    if (out->tool >= 0) for (const char *a = chat_tools[out->tool].args; *a; a++) if (*a != '?') limit++;

    for (uint32_t t = 0; t < T && out->ntags < CHAT_LIT_MAX; t++) {
        if (!lx->lit[t]) continue;
        prep(m, ws, ws->x[t], 0, d, 1);
        linear(m, ws, A + 4, A + 5, ws->x[t], 0, ws->tl, 0, 0, CM_NTAGS, 1);
        unsigned best = 0;
        for (unsigned k = 1; k <= limit && k < CM_NTAGS; k++) if (ws->tl[k] > ws->tl[best]) best = k;
        out->tags[out->ntags++] = (uint8_t)best;
    }
}
