/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * A scripted world (PS_WORLD_SCRIPT, experiment level 7): a world whose rules come with the experiment, as
 * bytecode for one small interpreter that the tile controller, the simulator and the large host's processors all run, so a
 * scripted world gives the same run everywhere, as the built-in kinds do. tools/loader/psworld.py compiles a
 * world's script (docs: tools/loader/README.md, "Scripted worlds") into it.
 *
 * Its WORLD record's kind words (after the outputs):
 *   0  nstate | nlocal << 8 | stack << 16 | filter shift << 24     (nstate <= 8, nlocal <= 16, stack <= 32)
 *   1  begin's length | step's length << 16                          (words)
 *   2  rate's length
 * Its code, begin then step then rate, is in SCRIPT records (each at most 255 words), one after another with
 * nothing between them, every one but the last full.
 *
 * The three programs:
 *   begin  at the start of each episode: may set the state. Reads `episode`, and `how` the last one ended.
 *   step   every step of an episode: may set the state, say a row (up to 7 numbers), end the episode (well,
 *          badly, out of time) and say which side should do more (`lean`, -1 .. 1). Reads the outputs' spikes:
 *          count(k), and `left`, `right` (the first two outputs' spikes, smoothed with the filter shift).
 *   rate   for each input neuron at each step: its firing probability (0 .. 1), from the state the world showed
 *          lat_in steps before, `channel`, `i` (the neuron) and `n` (its population's size), and nothing else: the
 *          tile controller and psim ask for a step's inputs at different points of the world's own steps, so a
 *          rate that read the world as it is now (its episode, its wins, a draw of this episode's) could differ.
 *
 * Numbers are Q16.16 (an int32: 65536 is 1). An instruction is op | arg << 8 (arg: 24 bits, signed where it is
 * an immediate). Jumps go forward only, so a program runs at most its length in instructions. Everything is
 * integer arithmetic and hashed chance (ps_hash3 of the world's seed), the same on every machine.
 */
#ifndef PICOSPINN_WSCRIPT_H
#define PICOSPINN_WSCRIPT_H
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define PS_WSCRIPT_STATE   8u           /* state numbers (PS_WORLD_STATE) */
#define PS_WSCRIPT_LOCALS  16u
#define PS_WSCRIPT_STACK   32u
#define PS_WSCRIPT_MAX_BEGIN 1024u      /* words of each program, at most */
#define PS_WSCRIPT_MAX_STEP  1024u
#define PS_WSCRIPT_MAX_RATE  256u       /* (run for every input neuron at every step) */
#define PS_WSCRIPT_JUMPS   64u          /* jumps waiting for their target while a program is checked, at most */

enum {
    PS_WS_PUSH = 1,     /* arg: a signed 24-bit number */
    PS_WS_PUSHW,        /* the next word */
    PS_WS_LOADS,        /* state[arg] (rate: as the world showed it) */
    PS_WS_STORES,       /* state[arg] = pop (not in rate) */
    PS_WS_LOADL,        /* local[arg] */
    PS_WS_STOREL,       /* local[arg] = pop */
    PS_WS_LOADB,        /* a builtin (PS_WSB_*) */
    PS_WS_ADD, PS_WS_SUB, PS_WS_MUL, PS_WS_DIV,     /* Q16.16; a / 0 is 0 */
    PS_WS_NEG, PS_WS_ABS, PS_WS_MIN, PS_WS_MAX,
    PS_WS_CLAMP,        /* x lo hi */
    PS_WS_LT, PS_WS_LE, PS_WS_GT, PS_WS_GE, PS_WS_EQ, PS_WS_NE,     /* 1 or 0 */
    PS_WS_AND, PS_WS_OR, PS_WS_NOT,                 /* on whether a number is 0 */
    PS_WS_SEL,          /* c a b: a if c else b */
    PS_WS_JZ,           /* pop; if 0, on arg words from the next */
    PS_WS_JMP,          /* on arg words from the next */
    PS_WS_SIN, PS_WS_COS,                           /* of a part of a turn (1: a whole turn) */
    PS_WS_SQRT,
    PS_WS_FLOOR,
    PS_WS_HASHMOD,      /* m: ps_hash3(seed, episode, arg) % m (as words: m > 0, else 0) (not in rate) */
    PS_WS_HASHMODN,     /* e m: the same, of episode e (a whole number) */
    PS_WS_COIN,         /* 1 or 0, from ps_hash3(seed, episode, arg) (not in rate) */
    PS_WS_TUNED,        /* r v: rate r for a neuron tuned to v (rate only; picospinn/world.h ps_tuned) */
    PS_WS_COUNT,        /* output arg's spikes at the step the world sees (step only) */
    PS_WS_DATA,         /* i: the experiment's DATA word i (not in rate: a walk of the experiment's records) */
    PS_WS_END,          /* the episode ends: arg PS_EP_GOOD, PS_EP_BAD or PS_EP_TIME (step only) */
    PS_WS_ROW,          /* pop arg numbers (1 .. 7): the step's row, first pushed first (step only) */
    PS_WS_LEAN,         /* pop: which side should do more (step only) */
    PS_WS_RET,          /* pop: the firing probability (rate only) */
    PS_WS_POP,
    PS_WS_HALT,         /* the program ends here (rate: probability 0) */
    PS_WS_OPS
};

enum {                  /* LOADB: what a program may read besides its state */
    PS_WSB_EPISODE = 0, /* begin, step: the episode (a whole number; at most 32767) */
    PS_WSB_HOW,         /* begin: how the last one ended (0 at the first) */
    PS_WSB_HAVE,        /* step: whether the outputs' counts are of a step yet (1 or 0) */
    PS_WSB_LEFT,        /* step: the first output's spikes, smoothed (spikes a step) */
    PS_WSB_RIGHT,       /* step: the second's */
    PS_WSB_WINS,        /* begin, step: episodes that ended well so far (at most 32767) */
    PS_WSB_LOSSES,      /* ... badly */
    PS_WSB_T,           /* step: steps into this episode (from 0; at most 32767) */
    PS_WSB_CHANNEL,     /* rate: the input population's channel */
    PS_WSB_I,           /* rate: the neuron */
    PS_WSB_N,           /* rate: its population's size */
    PS_WSB_COUNT
};

/* The programs, as a world's WORLD record and SCRIPT records give them. */
typedef struct {
    const uint32_t *first;              /* the first SCRIPT record's header in the blob */
    uint8_t  nstate, nlocal, stack, shift;
    uint16_t len[3];                    /* begin, step, rate */
} ps_wscript_t;

enum { PS_WS_BEGIN = 0, PS_WS_STEP = 1, PS_WS_RATE = 2 };

/* Word k of the code: the SCRIPT records follow one another, every one but the last holding 255 words. */
static inline uint32_t ps_wscript_word(const ps_wscript_t *s, uint32_t k) {
    return s->first[(k / 255u) * 256u + 1u + k % 255u];
}

/* Find a scripted world's programs in a blob (kind words k: the WORLD record's words after its outputs, nk of
 * them; nout its outputs) and check them: every instruction known and allowed where it is, its arguments in
 * range, every jump forward and inside its program, the stack never under 0 nor over the record's `stack`, the
 * same depth wherever paths meet. False if not (the blob is refused: ps_exp_check). */
bool ps_wscript_find(const uint32_t *blob, const uint32_t *k, uint32_t nk, uint32_t nout, ps_wscript_t *s);

/* What a program says when it runs. */
typedef struct {
    int how;                            /* step: how the episode ended (PS_EP_*), or 0 */
    bool has_row; uint8_t nrow; int32_t row[7];
    bool has_lean; int32_t lean;
    int32_t rate;                       /* rate: the probability, x 65536 (0 .. 65536) */
} ps_wscript_out_t;

/* What a program reads (builtins; counts: the outputs' spikes, or 0). */
typedef struct {
    uint32_t seed, episode, wins, losses, t;
    int32_t how, have, left, right;
    uint32_t channel, i, n, nout;
    const uint32_t *counts;
    const uint32_t *blob;               /* (DATA) */
} ps_wscript_in_t;

/* The sine and cosine of an angle (a whole turn: 2^32), Q16.16: ps_turn_sincos's, to the bit, one at a time. */
int32_t ps_wscript_sin(uint32_t a);
int32_t ps_wscript_cos(uint32_t a);

/* Run program `which` (checked by ps_wscript_find) on state st (rate: the state seen, not changed). */
void ps_wscript_run(const ps_wscript_t *s, int which, int32_t *st, const ps_wscript_in_t *in, ps_wscript_out_t *out);

#ifdef __cplusplus
}
#endif
#endif
