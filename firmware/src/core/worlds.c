/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The kinds of world beyond the cart-pole and trials (picospinn/world.h): an arena, a paddle
 * and pictures. Integer arithmetic only, so the tile controller and the simulator agree.
 *
 * Lengths are Q16.16; an angle is a 32-bit number whose whole range is one turn, so it wraps
 * by itself. Each kind's numbers come from its WORLD record (w->p) and are listed with it.
 *
 * ARENA. A bug in the square -1..1 with two eyes, and two motors: output 0 the left, 1 the right.
 *   state   0 x, 1 y, 2 heading, 3 light x, 4 light y, 5 poison x, 6 poison y
 *   p       0 rate: an eye's firing probability per step at full brightness (x 65536)
 *           1 speed: how far one motor spike a step carries it, per step
 *           2 turn: how far one spike a step of difference turns it, per step (65536 = a full turn)
 *           3 reach: how near the light (or the poison) counts as there
 *           4 falloff: brightness is 1 / (1 + falloff x distance squared); 0: the same at any distance
 *           5 filter shift | eye angle << 8 (in 1/256 of a turn, each side of ahead) | flags << 24 (1: there is poison)
 *           6 shun: how much the side that turns it from the poison counts in the reward for each side,
 *             beside the side that turns it to the light (Q16.16; 0: the poison does not count)
 *           7 how near the poison has to be to count at all (it counts in full when the bug is on it);
 *             if given, the poison is also smelt only from that near, the stronger the nearer
 *   in      channel 0 the left eye on the light, 1 the right; 2 and 3 the same two eyes on the poison
 *   walls   it turns back from a wall as light does from a mirror
 *   ends    well at the light, which then moves; badly at the poison, which then moves; at the
 *           step limit the light moves and nothing is given
 *
 * PADDLE. A ball falls from 1 to 0 down a strip 0..1 wide; a paddle on the floor moves under it:
 * output 0 moves it left, 1 right.
 *   state   0 ball x, 1 ball height, 2 paddle x, 3 ball's sideways speed per step
 *   p       0 rate (x 65536)
 *           1 steps the ball takes to fall
 *           2 speed: how far one spike a step of difference moves the paddle, per step
 *           3 half the paddle's width
 *           4 drift: the ball's sideways speed per step (its direction is drawn for each ball)
 *           5 filter shift
 *   in      channel 0 where the ball is, across the strip: neuron i of n is tuned to i / (n - 1)
 *           channel 1 where the paddle is, the same way
 *           channel 2 the ball is to the right of the paddle, by how much; 3 to the left
 *           channel 4 where the ball is as the paddle sees it, an eye that moves with the paddle: neuron i
 *           of n is tuned to the ball being (i / (n - 1) - 1/2) of the strip to the paddle's right (the
 *           middle neurons to its being overhead, the end ones to half the strip away or more)
 *   ends    when the ball lands: well on the paddle, badly beside it
 *
 * PATTERNS. Pictures from the experiment's DATA, one after another, each for `show` steps with
 * `gap` dark steps after it. No outputs, no episodes.
 *   state   0 which showing, 1 which picture, 2 its label
 *   p       0 pixels | labels << 8 | pictures << 16
 *           1 show | gap << 16
 *           2 rate of a lit pixel (x 65536, 16 bits) | rate of the teacher << 16
 *           3 teach until this step: before it the teacher fires and pictures come from the first
 *             `train`; from it on there is no teacher and they come from the rest (all, if none are left)
 *           4 train
 *   data    for each picture: its pixels, 32 to a word from bit 0, then a word with its label
 *   in      channel 0 the pixels that are lit; channel 2 the pixels that are dark (what is not
 *           there says as much as what is); channel 1 the teacher: neuron = label
 */
#include <string.h>
#include "picospinn/world.h"
#include "picospinn/net.h"
#include "picospinn/wscript.h"

#define ONE 65536

static inline int32_t mulq(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 16); }
static inline int32_t clampi(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }

/* sine and cosine of an angle (whole range of 32 bits = one turn), Q16.16 */
void ps_turn_sincos(uint32_t a, int32_t *sn, int32_t *cs) {
    uint32_t q = a >> 30, f = (a >> 6) & 0xFFFFFFu;               /* quarter, and how far into it (Q24 of a quarter) */
    int32_t rad = (int32_t)(((uint64_t)f * 26353589u) >> 24);     /* x pi/2, Q8.24 */
    int32_t s = ps_cp_sin(rad) >> 8, c = ps_cp_cos(rad) >> 8;
    switch (q) {
    case 0: *sn = s; *cs = c; break;
    case 1: *sn = c; *cs = -s; break;
    case 2: *sn = -s; *cs = -c; break;
    default: *sn = -c; *cs = s; break;
    }
}

static uint32_t isqrt64(uint64_t v) {
    uint64_t r = 0, bit = (uint64_t)1 << 62;
    while (bit > v) bit >>= 2;
    while (bit) { if (v >= r + bit) { v -= r + bit; r = (r >> 1) + bit; } else r >>= 1; bit >>= 2; }
    return (uint32_t)r;
}

/* a place in the middle of the arena (-0.8 .. 0.8), drawn from the seed */
static int32_t place(const ps_world_t *w, uint32_t n, uint32_t which) {
    return (int32_t)(ps_hash3(w->seed, n, which) % 104858u) - 52429;
}

/* ---------------------------------------------------------------- arena */
enum { AX, AY, AH, ALX, ALY, APX, APY };

static void arena_begin(ps_world_t *w, int how) {
    if (!w->episode) {                                  /* the bug starts in the middle, facing somewhere */
        w->st[AX] = w->st[AY] = 0;
        w->st[AH] = (int32_t)ps_hash3(w->seed, 0, 0xA1u);
        w->st[APX] = place(w, 0, 0xA4u); w->st[APY] = place(w, 0, 0xA5u);
        ps_cp_decoder_init(&w->dec, (uint8_t)(w->p[5] & 0xFFu));
    }
    if (how == PS_EP_BAD) { w->st[APX] = place(w, w->episode, 0xA4u); w->st[APY] = place(w, w->episode, 0xA5u); }
    else { w->st[ALX] = place(w, w->episode, 0xA2u); w->st[ALY] = place(w, w->episode, 0xA3u); }
}

static int32_t near2(const ps_world_t *w, int at) {     /* whether the bug is within reach of a thing */
    int64_t dx = (int64_t)w->st[at] - w->st[AX], dy = (int64_t)w->st[at + 1] - w->st[AY], r = (int32_t)w->p[3];
    return dx * dx + dy * dy <= r * r;
}

static int arena_step(ps_world_t *w, uint32_t T, bool have, const uint32_t *counts, ps_world_said_t *said) {
    if (have) ps_cp_decode(&w->dec, counts[0], counts[1]);
    said->has_row = true;
    said->row = (ps_world_row_t){ PS_WORLD_ARENA, T, { w->st[AX], w->st[AY], w->st[AH], w->st[ALX], w->st[ALY], w->st[APX], w->st[APY] } };
    int32_t sn, cs;
    ps_turn_sincos((uint32_t)w->st[AH], &sn, &cs);
    int32_t go = mulq(w->dec.a_left + w->dec.a_right, (int32_t)w->p[1]);
    /* it turns back from a wall as light does from a mirror */
    int32_t nx = w->st[AX] + mulq(go, cs), ny = w->st[AY] + mulq(go, sn);
    if (nx < -ONE || nx > ONE) { w->st[AH] = (int32_t)(0x80000000u - (uint32_t)w->st[AH]); nx = clampi(nx, -ONE, ONE); }
    if (ny < -ONE || ny > ONE) { w->st[AH] = (int32_t)(0u - (uint32_t)w->st[AH]); ny = clampi(ny, -ONE, ONE); }
    w->st[AX] = nx; w->st[AY] = ny;
    /* the right motor ahead of the left turns it to the left (anticlockwise) */
    w->st[AH] = (int32_t)((uint32_t)w->st[AH] + (uint32_t)(((int64_t)(w->dec.a_right - w->dec.a_left) * (int32_t)w->p[2]) >> 0));
    if (((w->p[5] >> 24) & 1u) && near2(w, APX)) return PS_EP_BAD;
    return near2(w, ALX) ? PS_EP_GOOD : 0;
}

/* how bright a thing at (tx, ty) is to an eye looking `off` from ahead, 0..65536 */
static uint32_t eye(const ps_world_t *w, const int32_t *s, int32_t tx, int32_t ty, int32_t off) {
    int32_t sn, cs;
    ps_turn_sincos((uint32_t)s[AH] + (uint32_t)off, &sn, &cs);
    int64_t dx = (int64_t)tx - s[AX], dy = (int64_t)ty - s[AY];
    uint64_t d2 = (uint64_t)(dx * dx + dy * dy);        /* Q32.32 */
    uint32_t d = isqrt64(d2);                           /* Q16.16 */
    if (!d) return ONE;
    int64_t along = (dx * cs + dy * sn) / (int64_t)d;   /* the cosine of the angle to it, Q16.16 */
    if (along <= 0) return 0;
    if (tx == s[APX] && ty == s[APY] && w->p[7]) {      /* a smell reaches only so far: full on the poison, none at its range */
        if (d >= w->p[7]) return 0;
        return (uint32_t)((along * (ONE - (int64_t)(((uint64_t)d << 16) / w->p[7]))) >> 16);
    }
    uint64_t dim = (uint64_t)ONE + (((d2 >> 16) * w->p[4]) >> 16);
    return (uint32_t)(((uint64_t)along << 16) / dim);
}

static uint32_t arena_rate(const ps_world_t *w, const ps_world_snap_t *seen, const ps_ext_pop_t *x) {
    if (x->channel > 3 || (x->channel > 1 && !((w->p[5] >> 24) & 1u))) return 0;
    int32_t off = (int32_t)(((w->p[5] >> 8) & 0xFFu) << 24);
    if (x->channel & 1u) off = -off;                    /* the right eye looks to the right of ahead */
    int at = x->channel > 1 ? APX : ALX;
    return (uint32_t)(((uint64_t)w->p[0] * eye(w, seen->s, seen->s[at], seen->s[at + 1], off)) >> 16);
}

/* ---------------------------------------------------------------- paddle */
enum { BX, BH, PX, BV };

static void paddle_begin(ps_world_t *w, int how) {
    (void)how;
    if (!w->episode) { w->st[PX] = ONE / 2; ps_cp_decoder_init(&w->dec, (uint8_t)(w->p[5] & 0xFFu)); }
    w->st[BX] = 6554 + (int32_t)(ps_hash3(w->seed, w->episode, 0xB1u) % 52429u);          /* 0.1 .. 0.9 */
    w->st[BH] = ONE;
    w->st[BV] = (ps_hash3(w->seed, w->episode, 0xB2u) & 1u) ? (int32_t)w->p[4] : -(int32_t)w->p[4];
}

static int paddle_step(ps_world_t *w, uint32_t T, bool have, const uint32_t *counts, ps_world_said_t *said) {
    if (have) ps_cp_decode(&w->dec, counts[0], counts[1]);
    said->has_row = true;
    said->row = (ps_world_row_t){ PS_WORLD_PADDLE, T, { w->st[BX], w->st[BH], w->st[PX], (int32_t)w->n_good, (int32_t)w->n_bad, 0, 0 } };
    w->st[PX] = clampi(w->st[PX] + mulq(w->dec.a_right - w->dec.a_left, (int32_t)w->p[2]), 0, ONE);
    w->st[BX] += w->st[BV];
    if (w->st[BX] < 0) { w->st[BX] = -w->st[BX]; w->st[BV] = -w->st[BV]; }                 /* it bounces off the sides */
    if (w->st[BX] > ONE) { w->st[BX] = 2 * ONE - w->st[BX]; w->st[BV] = -w->st[BV]; }
    w->st[BH] -= (int32_t)(ONE / (w->p[1] ? w->p[1] : 1u));
    if (w->st[BH] > 0) return 0;
    int32_t off = w->st[BX] - w->st[PX];
    return (off < 0 ? -off : off) <= (int32_t)w->p[3] ? PS_EP_GOOD : PS_EP_BAD;
}

/* a neuron tuned to a place: full rate there, none a spacing and a half away */
uint32_t ps_tuned(uint32_t rate, int32_t v, uint8_t i, uint8_t n) {
    if (n < 2) return rate;
    int32_t space = ONE / (n - 1), d = v - (int32_t)i * space;
    if (d < 0) d = -d;
    int32_t width = space + space / 2;
    return d >= width ? 0 : (uint32_t)(((uint64_t)rate * (uint32_t)(width - d)) / (uint32_t)width);
}

static uint32_t paddle_rate(const ps_world_t *w, const ps_world_snap_t *seen, const ps_ext_pop_t *x, uint8_t i) {
    const int32_t *s = seen->s;
    switch (x->channel) {
    case 0: return ps_tuned(w->p[0], s[BX], i, ps_ext_n8(x));
    case 1: return ps_tuned(w->p[0], s[PX], i, ps_ext_n8(x));
    case 4: return ps_tuned(w->p[0], clampi(s[BX] - s[PX] + ONE / 2, 0, ONE), i, ps_ext_n8(x));
    case 2: case 3: {
        int32_t off = x->channel == 2 ? s[BX] - s[PX] : s[PX] - s[BX];      /* full rate a quarter of the strip away */
        return off <= 0 ? 0 : off >= ONE / 4 ? w->p[0] : (uint32_t)(((uint64_t)w->p[0] * (uint32_t)off) / (ONE / 4));
    }
    default: return 0;
    }
}

/* ---------------------------------------------------------------- patterns */
typedef struct { uint32_t showing, picture, label; bool lit, teaching; } shown_t;

/* What is on show at step T: a function of T alone. The picture a showing has is looked up in
 * the experiment once and kept (w->pic): the controller asks this for every pixel at every step,
 * and has a millisecond for all of them. */
static shown_t shown(ps_world_t *w, uint32_t T) {
    uint32_t pixels = w->p[0] & 0xFFu, pictures = w->p[0] >> 16, show = w->p[1] & 0xFFFFu, gap = w->p[1] >> 16, train = w->p[4];
    uint32_t period = show + gap ? show + gap : 1u, per = (pixels + 31u) / 32u + 1u;
    shown_t s = { T / period, 0, 0, T % period < show, T < w->p[3] };
    if (!pictures) { s.lit = false; return s; }
    if (!w->pic.known || w->pic.showing != s.showing) {
        if (train > pictures) train = pictures;
        uint32_t from = s.teaching || train == pictures ? 0 : train;
        uint32_t among = s.teaching && train ? train : pictures - from;
        w->pic.showing = s.showing;
        w->pic.picture = from + ps_hash3(w->seed, s.showing, 0xC1u) % among;
        for (uint32_t k = 0; k + 1u < per && k < 8u; k++) w->pic.bits[k] = ps_exp_data_at(w->blob, w->pic.picture * per + k);
        w->pic.label = ps_exp_data_at(w->blob, w->pic.picture * per + per - 1u);
        w->pic.known = true;
    }
    s.picture = w->pic.picture; s.label = w->pic.label;
    return s;
}

static int patterns_step(ps_world_t *w, uint32_t T, ps_world_said_t *said) {
    shown_t s = shown(w, T);
    uint32_t period = (w->p[1] & 0xFFFFu) + (w->p[1] >> 16);
    w->st[0] = (int32_t)s.showing; w->st[1] = (int32_t)s.picture; w->st[2] = (int32_t)s.label;
    if (T % (period ? period : 1u) == 0) {              /* a row as each picture comes up */
        said->has_row = true;
        said->row = (ps_world_row_t){ PS_WORLD_PATTERNS, T, { (int32_t)s.showing, (int32_t)s.picture, (int32_t)s.label, s.teaching, 0, 0, 0 } };
    }
    return 0;
}

static uint32_t patterns_rate(ps_world_t *w, uint32_t T, const ps_ext_pop_t *x, uint8_t i) {
    shown_t s = shown(w, T);
    if (!s.lit) return 0;
    uint32_t pixels = w->p[0] & 0xFFu;
    if (x->channel == 1) return s.teaching && i == s.label ? w->p[2] >> 16 : 0;
    if ((x->channel != 0 && x->channel != 2) || i >= pixels) return 0;
    bool lit = (w->pic.bits[i / 32u] >> (i % 32u)) & 1u;
    return lit == (x->channel == 0) ? w->p[2] & 0xFFFFu : 0;
}

/* ---------------------------------------------------------------- a scripted world (picospinn/wscript.h) */
static void script_of(const ps_world_t *w, ps_wscript_t *s) {
    s->first = w->blob + w->p[3];
    s->nstate = (uint8_t)(w->p[0] & 0xFFu); s->nlocal = (uint8_t)((w->p[0] >> 8) & 0xFFu);
    s->stack = (uint8_t)((w->p[0] >> 16) & 0xFFu); s->shift = (uint8_t)(w->p[0] >> 24);
    s->len[0] = (uint16_t)(w->p[1] & 0xFFFFu); s->len[1] = (uint16_t)(w->p[1] >> 16); s->len[2] = (uint16_t)w->p[2];
}

static void script_in(const ps_world_t *w, ps_wscript_in_t *in) {
    memset(in, 0, sizeof *in);
    in->seed = w->seed; in->episode = w->episode; in->wins = w->n_good; in->losses = w->n_bad;
    in->left = w->dec.a_left; in->right = w->dec.a_right; in->nout = w->nout; in->blob = w->blob;
}

static void script_begin(ps_world_t *w, int how) {
    ps_wscript_t s; ps_wscript_in_t in; ps_wscript_out_t out;
    script_of(w, &s);
    if (!w->episode) ps_cp_decoder_init(&w->dec, s.shift);
    script_in(w, &in);
    in.how = how;
    ps_wscript_run(&s, PS_WS_BEGIN, w->st, &in, &out);
}

static int script_step(ps_world_t *w, uint32_t T, bool have, const uint32_t *counts, ps_world_said_t *said) {
    ps_wscript_t s; ps_wscript_in_t in; ps_wscript_out_t out;
    script_of(w, &s);
    if (have && w->nout >= 2) ps_cp_decode(&w->dec, counts[0], counts[1]);
    script_in(w, &in);
    in.have = have; in.counts = counts; in.t = T - w->ep_start;
    ps_wscript_run(&s, PS_WS_STEP, w->st, &in, &out);
    if (out.has_row) {
        said->has_row = true;
        said->row = (ps_world_row_t){ PS_WORLD_SCRIPT, T, { 0, 0, 0, 0, 0, 0, 0 } };
        for (unsigned k = 0; k < out.nrow; k++) said->row.v[k] = out.row[k];
    }
    w->fmax = out.has_lean ? out.lean : 0;              /* (what lean() says of it, after this step) */
    return out.how;
}

static uint32_t script_rate(ps_world_t *w, const ps_world_snap_t *seen, const ps_ext_pop_t *x, uint8_t i) {
    /* (run for every input neuron at every step: only what a rate reads is set, and the state seen is read in
     * place, which a rate program cannot change: ps_wscript_find) */
    ps_wscript_t s; ps_wscript_in_t in; ps_wscript_out_t out;
    script_of(w, &s);
    in.seed = w->seed; in.channel = x->channel; in.i = i; in.n = ps_ext_n8(x);
    ps_wscript_run(&s, PS_WS_RATE, (int32_t *)(uintptr_t)seen->s, &in, &out);
    return (uint32_t)out.rate;
}

/* ---------------------------------------------------------------- as world.c calls them */
int32_t ps_kind_lean(const ps_world_t *w) {
    if (w->type == PS_WORLD_ARENA) {                    /* the light to its left: the right motor should do more */
        int32_t sn, cs;
        ps_turn_sincos((uint32_t)w->st[AH], &sn, &cs);
        int64_t dx = (int64_t)w->st[ALX] - w->st[AX], dy = (int64_t)w->st[ALY] - w->st[AY];
        uint32_t d = isqrt64((uint64_t)(dx * dx + dy * dy));
        int64_t lean = d ? (dy * cs - dx * sn) / (int64_t)d : 0;
        if (((w->p[5] >> 24) & 1u) && w->p[6] && w->p[7]) {      /* and away from the poison, the more the nearer it is */
            int64_t px = (int64_t)w->st[APX] - w->st[AX], py = (int64_t)w->st[APY] - w->st[AY];
            uint32_t pd = isqrt64((uint64_t)(px * px + py * py));
            if (pd && pd < w->p[7]) {
                int64_t side = (py * cs - px * sn) / (int64_t)pd, near = ONE - ((int64_t)pd << 16) / (int64_t)w->p[7];
                lean -= (((side * near) >> 16) * (int32_t)w->p[6]) >> 16;
            }
        }
        return clampi((int32_t)lean, -ONE, ONE);
    }
    if (w->type == PS_WORLD_SCRIPT) return w->fmax;    /* (what its step said) */
    if (w->type == PS_WORLD_PADDLE)                     /* the ball to its right, by a quarter of the strip or more: all the way */
        return clampi((w->st[BX] - w->st[PX]) * 4, -ONE, ONE);
    return 0;
}

void ps_kind_begin(ps_world_t *w, int how) {
    if (w->type == PS_WORLD_ARENA) arena_begin(w, how);
    else if (w->type == PS_WORLD_PADDLE) paddle_begin(w, how);
    else if (w->type == PS_WORLD_SCRIPT) script_begin(w, how);
}

int ps_kind_step(ps_world_t *w, uint32_t T, bool have, const uint32_t *counts, ps_world_said_t *said) {
    switch (w->type) {
    case PS_WORLD_ARENA:    return arena_step(w, T, have, counts, said);
    case PS_WORLD_PADDLE:   return paddle_step(w, T, have, counts, said);
    case PS_WORLD_PATTERNS: return patterns_step(w, T, said);
    case PS_WORLD_SCRIPT:   return script_step(w, T, have, counts, said);
    default: return 0;
    }
}

uint32_t ps_kind_rate(ps_world_t *w, const ps_world_snap_t *seen, uint32_t T, const ps_ext_pop_t *x, uint8_t i) {
    switch (w->type) {
    case PS_WORLD_ARENA:    return arena_rate(w, seen, x);
    case PS_WORLD_PADDLE:   return paddle_rate(w, seen, x, i);
    case PS_WORLD_PATTERNS: return patterns_rate(w, T, x, i);
    case PS_WORLD_SCRIPT:   return script_rate(w, seen, x, i);
    default: return 0;
    }
}
