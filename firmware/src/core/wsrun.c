/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The scripted world's interpreter (picospinn/wscript.h; its checks: wscript.c). Integer arithmetic only, with the
 * world's hashed chance, so the tile controller, the simulator and the large host agree to the bit. Sums wrap as 32-bit
 * words do; a product or a quotient is worked out in 64 bits and cut to 32.
 */
#include <string.h>
#include "picospinn/wscript.h"
#include "picospinn/world.h"
#include "picospinn/experiment.h"
#include "picospinn/net.h"          /* ps_hash3 */
#include "picospinn/cartpole.h"     /* PS_CP_Q, PS_CP_ONE */

#define ONE 65536

/* On the tile the controller runs from flash; the interpreter, run for every input neuron at every step, is kept
 * in RAM there (as the chat model's hot code is). Elsewhere it means nothing. (PS_COLD_IN_FLASH: the firmware's
 * build of the core, firmware/CMakeLists.txt) */
#ifdef PS_COLD_IN_FLASH
/* (and its switch a tree of comparisons, not a jump table: a table would be read from flash at every op) */
#define WS_HOT __attribute__((section(".time_critical.ps_wscript"), noinline, optimize("no-jump-tables")))
#else
#define WS_HOT
#endif

/* sin and cos of an angle (a whole turn: 2^32), Q16.16: what ps_turn_sincos gives, to the bit, but only the one
 * asked for, and with the series' divisions in 32 bits (its terms fit: the angle within a quarter turn is under
 * pi/2), which the tile does in hardware where a 64-bit division is a library call. */
static inline int32_t quarter_sin(int32_t a) {           /* ps_cp_sin, for 0 <= a < pi/2 (Q8.24) */
    int64_t x = a;
    int32_t x2 = (int32_t)((x * x) >> PS_CP_Q), t = PS_CP_ONE;
    t = PS_CP_ONE - (int32_t)(((int64_t)t * x2) >> PS_CP_Q) / 110; t = PS_CP_ONE - (int32_t)(((int64_t)t * x2) >> PS_CP_Q) / 72;
    t = PS_CP_ONE - (int32_t)(((int64_t)t * x2) >> PS_CP_Q) / 42; t = PS_CP_ONE - (int32_t)(((int64_t)t * x2) >> PS_CP_Q) / 20;
    t = PS_CP_ONE - (int32_t)(((int64_t)t * x2) >> PS_CP_Q) / 6;
    return (int32_t)((x * t) >> PS_CP_Q);
}
static inline int32_t quarter_cos(int32_t a) {           /* ps_cp_cos, for 0 <= a < pi/2 (Q8.24) */
    int64_t x = a;
    int32_t x2 = (int32_t)((x * x) >> PS_CP_Q), t = PS_CP_ONE;
    t = PS_CP_ONE - (int32_t)(((int64_t)t * x2) >> PS_CP_Q) / 90; t = PS_CP_ONE - (int32_t)(((int64_t)t * x2) >> PS_CP_Q) / 56;
    t = PS_CP_ONE - (int32_t)(((int64_t)t * x2) >> PS_CP_Q) / 30; t = PS_CP_ONE - (int32_t)(((int64_t)t * x2) >> PS_CP_Q) / 12;
    t = PS_CP_ONE - (int32_t)(((int64_t)t * x2) >> PS_CP_Q) / 2;
    return t;
}
WS_HOT int32_t ps_wscript_sin(uint32_t a) {
    uint32_t q = a >> 30, f = (a >> 6) & 0xFFFFFFu;
    int32_t rad = (int32_t)(((uint64_t)f * 26353589u) >> 24);
    switch (q) {
    case 0: return quarter_sin(rad) >> 8;
    case 1: return quarter_cos(rad) >> 8;
    case 2: return -(quarter_sin(rad) >> 8);
    default: return -(quarter_cos(rad) >> 8);
    }
}
WS_HOT int32_t ps_wscript_cos(uint32_t a) {
    uint32_t q = a >> 30, f = (a >> 6) & 0xFFFFFFu;
    int32_t rad = (int32_t)(((uint64_t)f * 26353589u) >> 24);
    switch (q) {
    case 0: return quarter_cos(rad) >> 8;
    case 1: return -(quarter_sin(rad) >> 8);
    case 2: return -(quarter_cos(rad) >> 8);
    default: return quarter_sin(rad) >> 8;
    }
}

/* ps_tuned (worlds.c), word for word, here so that the interpreter does not leave RAM for it on the tile */
static inline uint32_t tuned(uint32_t rate, int32_t v, uint8_t i, uint8_t n) {
    if (n < 2) return rate;
    int32_t space = ONE / (n - 1), d = v - (int32_t)i * space;
    if (d < 0) d = -d;
    int32_t width = space + space / 2;
    return d >= width ? 0 : (uint32_t)(((uint64_t)rate * (uint32_t)(width - d)) / (uint32_t)width);
}

/* Where the code is read: a word at a time from a SCRIPT record, on to the next record's body at its end (the
 * records follow one another, each but the last 255 words): no division a word. */
typedef struct { const uint32_t *at; uint32_t left; } fetch_t;

static inline fetch_t fetch_from(const ps_wscript_t *s, uint32_t k) {
    fetch_t f = { s->first + (k / 255u) * 256u + 1u + k % 255u, 255u - k % 255u };
    return f;
}
static inline uint32_t next_word(fetch_t *f) {
    if (!f->left) { f->at++; f->left = 255u; }          /* (past the next record's header) */
    f->left--;
    return *f->at++;
}
static inline void skip_words(fetch_t *f, uint32_t n) {
    while (n > f->left) { n -= f->left; f->at += f->left + 1u; f->left = 255u; }
    f->at += n; f->left -= n;
}

/* ---------------------------------------------------------------- running */
static inline int32_t wrap_add(int32_t a, int32_t b) { return (int32_t)((uint32_t)a + (uint32_t)b); }
static inline int32_t wrap_sub(int32_t a, int32_t b) { return (int32_t)((uint32_t)a - (uint32_t)b); }
static inline int32_t mulq(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 16); }
static inline int32_t divq(int32_t a, int32_t b) { return b ? (int32_t)(((int64_t)a * ONE) / b) : 0; }
static inline int32_t clampi(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }
static inline int32_t whole(uint32_t v) { return (int32_t)(v << 16); }

static uint32_t isqrt64(uint64_t v) {
    uint64_t r = 0, bit = (uint64_t)1 << 62;
    while (bit > v) bit >>= 2;
    while (bit) { if (v >= r + bit) { v -= r + bit; r = (r >> 1) + bit; } else r >>= 1; bit >>= 2; }
    return (uint32_t)r;
}

WS_HOT void ps_wscript_run(const ps_wscript_t *s, int which, int32_t *st, const ps_wscript_in_t *in, ps_wscript_out_t *out) {
    int32_t stack[PS_WSCRIPT_STACK], loc[PS_WSCRIPT_LOCALS];
    for (uint32_t k = 0; k < s->nlocal; k++) loc[k] = 0;        /* (only those it has: a rate runs very often) */
    if (which == PS_WS_RATE) out->rate = 0;
    else memset(out, 0, sizeof *out);
    uint32_t sp = 0, len = s->len[which];
    uint32_t from = which == PS_WS_BEGIN ? 0u : which == PS_WS_STEP ? s->len[0] : (uint32_t)s->len[0] + s->len[1];
    if (!len) return;
    fetch_t f = fetch_from(s, from);
#define POP() (stack[--sp])
#define PUSH(v) (stack[sp++] = (v))
    for (uint32_t pc = 0; pc < len; ) {
        uint32_t ins = next_word(&f), op = ins & 0xFFu, arg = ins >> 8;
        pc++;
        int32_t a, b, c;
        switch (op) {
        case PS_WS_PUSH:   PUSH((int32_t)(arg << 8) >> 8); break;
        case PS_WS_PUSHW:  PUSH((int32_t)next_word(&f)); pc++; break;
        case PS_WS_LOADS:  PUSH(st[arg]); break;
        case PS_WS_STORES: st[arg] = POP(); break;
        case PS_WS_LOADL:  PUSH(loc[arg]); break;
        case PS_WS_STOREL: loc[arg] = POP(); break;
        case PS_WS_LOADB:
            switch (arg) {
            case PS_WSB_EPISODE: a = whole(in->episode > 32767u ? 32767u : in->episode); break;
            case PS_WSB_HOW:     a = whole((uint32_t)in->how); break;
            case PS_WSB_HAVE:    a = in->have ? ONE : 0; break;
            case PS_WSB_LEFT:    a = in->left; break;
            case PS_WSB_RIGHT:   a = in->right; break;
            case PS_WSB_WINS:    a = whole(in->wins > 32767u ? 32767u : in->wins); break;
            case PS_WSB_LOSSES:  a = whole(in->losses > 32767u ? 32767u : in->losses); break;
            case PS_WSB_T:       a = whole(in->t > 32767u ? 32767u : in->t); break;
            case PS_WSB_CHANNEL: a = whole(in->channel); break;
            case PS_WSB_I:       a = whole(in->i); break;
            default:             a = whole(in->n); break;
            }
            PUSH(a); break;
        case PS_WS_ADD:   b = POP(); a = POP(); PUSH(wrap_add(a, b)); break;
        case PS_WS_SUB:   b = POP(); a = POP(); PUSH(wrap_sub(a, b)); break;
        case PS_WS_MUL:   b = POP(); a = POP(); PUSH(mulq(a, b)); break;
        case PS_WS_DIV:   b = POP(); a = POP(); PUSH(divq(a, b)); break;
        case PS_WS_NEG:   a = POP(); PUSH(wrap_sub(0, a)); break;
        case PS_WS_ABS:   a = POP(); PUSH(a < 0 ? wrap_sub(0, a) : a); break;
        case PS_WS_MIN:   b = POP(); a = POP(); PUSH(a < b ? a : b); break;
        case PS_WS_MAX:   b = POP(); a = POP(); PUSH(a > b ? a : b); break;
        case PS_WS_CLAMP: c = POP(); b = POP(); a = POP(); PUSH(clampi(a, b, c)); break;
        case PS_WS_LT:    b = POP(); a = POP(); PUSH(a < b ? ONE : 0); break;
        case PS_WS_LE:    b = POP(); a = POP(); PUSH(a <= b ? ONE : 0); break;
        case PS_WS_GT:    b = POP(); a = POP(); PUSH(a > b ? ONE : 0); break;
        case PS_WS_GE:    b = POP(); a = POP(); PUSH(a >= b ? ONE : 0); break;
        case PS_WS_EQ:    b = POP(); a = POP(); PUSH(a == b ? ONE : 0); break;
        case PS_WS_NE:    b = POP(); a = POP(); PUSH(a != b ? ONE : 0); break;
        case PS_WS_AND:   b = POP(); a = POP(); PUSH(a && b ? ONE : 0); break;
        case PS_WS_OR:    b = POP(); a = POP(); PUSH(a || b ? ONE : 0); break;
        case PS_WS_NOT:   a = POP(); PUSH(a ? 0 : ONE); break;
        case PS_WS_SEL:   c = POP(); b = POP(); a = POP(); PUSH(a ? b : c); break;
        case PS_WS_JZ:    a = POP(); if (!a) { pc += arg; skip_words(&f, arg); } break;
        case PS_WS_JMP:   pc += arg; skip_words(&f, arg); break;
        case PS_WS_SIN:   a = POP(); PUSH(ps_wscript_sin((uint32_t)a << 16)); break;
        case PS_WS_COS:   a = POP(); PUSH(ps_wscript_cos((uint32_t)a << 16)); break;
        case PS_WS_SQRT:  a = POP(); PUSH(a <= 0 ? 0 : (int32_t)isqrt64((uint64_t)(uint32_t)a << 16)); break;
        case PS_WS_FLOOR: a = POP(); PUSH((int32_t)((uint32_t)a & 0xFFFF0000u)); break;
        case PS_WS_HASHMOD: case PS_WS_HASHMODN: {
            b = POP();
            uint32_t e = op == PS_WS_HASHMODN ? (uint32_t)(POP() >> 16) : in->episode;
            PUSH(b > 0 ? (int32_t)(ps_hash3(in->seed, e, arg) % (uint32_t)b) : 0); break;
        }
        case PS_WS_COIN:  PUSH((ps_hash3(in->seed, in->episode, arg) & 1u) ? ONE : 0); break;
        case PS_WS_TUNED:                         /* (the place kept to -2 .. 2: ps_tuned's sums stay in range) */
            b = POP(); a = POP();
            PUSH((int32_t)tuned(a < 0 ? 0u : (uint32_t)a, clampi(b, -2 * ONE, 2 * ONE), (uint8_t)in->i, (uint8_t)in->n)); break;
        case PS_WS_COUNT: PUSH(in->have && in->counts ? (int32_t)(in->counts[arg] << 16) : 0); break;
        case PS_WS_DATA:  a = POP(); PUSH(a < 0 || !in->blob ? 0 : (int32_t)ps_exp_data_at(in->blob, (uint32_t)a >> 16)); break;
        case PS_WS_END:   out->how = (int)arg; return;
        case PS_WS_ROW:
            out->has_row = true; out->nrow = (uint8_t)arg;
            for (uint32_t k = arg; k-- > 0;) out->row[k] = POP();
            break;
        case PS_WS_LEAN:  out->has_lean = true; out->lean = clampi(POP(), -ONE, ONE); break;
        case PS_WS_RET:   out->rate = clampi(POP(), 0, ONE); return;
        case PS_WS_HALT:  return;
        default:          sp--; break;           /* PS_WS_POP */
        }
    }
#undef POP
#undef PUSH
}
