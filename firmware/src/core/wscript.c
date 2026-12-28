/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * A scripted world's checks (picospinn/wscript.h): what ps_exp_check runs on a blob before anything reads it, so a
 * bad program is a bad record, never a fault. The interpreter is wsrun.c (kept apart: a node checks blobs, but
 * only the world's machine runs one).
 */
#include <string.h>
#include "picospinn/wscript.h"
#include "picospinn/world.h"
#include "picospinn/experiment.h"
#include "picospinn/cold.h"

/* (all of it runs only when a blob is checked: on the tile it stays in flash, its tables too) */
#ifdef PS_COLD_IN_FLASH
#define COLD_TABLE __attribute__((section(".flashdata.ps_cold_tab")))
#else
#define COLD_TABLE
#endif


/* ---------------------------------------------------------------- checks */
/* what each op takes off the stack and puts on it */
static const uint8_t POPS[PS_WS_OPS] COLD_TABLE = {
    [PS_WS_PUSH] = 0, [PS_WS_PUSHW] = 0, [PS_WS_LOADS] = 0, [PS_WS_STORES] = 1, [PS_WS_LOADL] = 0, [PS_WS_STOREL] = 1,
    [PS_WS_LOADB] = 0, [PS_WS_ADD] = 2, [PS_WS_SUB] = 2, [PS_WS_MUL] = 2, [PS_WS_DIV] = 2, [PS_WS_NEG] = 1,
    [PS_WS_ABS] = 1, [PS_WS_MIN] = 2, [PS_WS_MAX] = 2, [PS_WS_CLAMP] = 3, [PS_WS_LT] = 2, [PS_WS_LE] = 2,
    [PS_WS_GT] = 2, [PS_WS_GE] = 2, [PS_WS_EQ] = 2, [PS_WS_NE] = 2, [PS_WS_AND] = 2, [PS_WS_OR] = 2, [PS_WS_NOT] = 1,
    [PS_WS_SEL] = 3, [PS_WS_JZ] = 1, [PS_WS_JMP] = 0, [PS_WS_SIN] = 1, [PS_WS_COS] = 1, [PS_WS_SQRT] = 1,
    [PS_WS_FLOOR] = 1, [PS_WS_HASHMOD] = 1, [PS_WS_HASHMODN] = 2, [PS_WS_COIN] = 0, [PS_WS_TUNED] = 2,
    [PS_WS_COUNT] = 0, [PS_WS_DATA] = 1, [PS_WS_END] = 0, [PS_WS_ROW] = 0 /* (its arg) */, [PS_WS_LEAN] = 1,
    [PS_WS_RET] = 1, [PS_WS_POP] = 1, [PS_WS_HALT] = 0,
};
static const uint8_t PUSHES[PS_WS_OPS] COLD_TABLE = {
    [PS_WS_PUSH] = 1, [PS_WS_PUSHW] = 1, [PS_WS_LOADS] = 1, [PS_WS_LOADL] = 1, [PS_WS_LOADB] = 1, [PS_WS_ADD] = 1,
    [PS_WS_SUB] = 1, [PS_WS_MUL] = 1, [PS_WS_DIV] = 1, [PS_WS_NEG] = 1, [PS_WS_ABS] = 1, [PS_WS_MIN] = 1, [PS_WS_MAX] = 1,
    [PS_WS_CLAMP] = 1, [PS_WS_LT] = 1, [PS_WS_LE] = 1, [PS_WS_GT] = 1, [PS_WS_GE] = 1, [PS_WS_EQ] = 1, [PS_WS_NE] = 1,
    [PS_WS_AND] = 1, [PS_WS_OR] = 1, [PS_WS_NOT] = 1, [PS_WS_SEL] = 1, [PS_WS_SIN] = 1, [PS_WS_COS] = 1,
    [PS_WS_SQRT] = 1, [PS_WS_FLOOR] = 1, [PS_WS_HASHMOD] = 1, [PS_WS_HASHMODN] = 1, [PS_WS_COIN] = 1,
    [PS_WS_TUNED] = 1, [PS_WS_COUNT] = 1, [PS_WS_DATA] = 1,
};

PS_COLD static bool builtin_ok(uint32_t b, int which) {
    switch (b) {
    case PS_WSB_EPISODE: case PS_WSB_WINS: case PS_WSB_LOSSES: return which != PS_WS_RATE;
    case PS_WSB_HOW: return which == PS_WS_BEGIN;
    case PS_WSB_HAVE: case PS_WSB_LEFT: case PS_WSB_RIGHT: case PS_WSB_T: return which == PS_WS_STEP;
    case PS_WSB_CHANNEL: case PS_WSB_I: case PS_WSB_N: return which == PS_WS_RATE;
    default: return false;
    }
}

/* one program, words [from, from + len): see ps_wscript_find */
PS_COLD static bool check_program(const ps_wscript_t *s, int which, uint32_t from, uint32_t len, uint32_t nout) {
    struct { uint32_t at; uint32_t depth; } wait[PS_WSCRIPT_JUMPS];
    uint32_t nwait = 0, depth = 0;
    bool live = true;                                   /* whether the instruction before falls through to this one */
    for (uint32_t pc = 0; pc <= len; ) {
        /* the paths that meet here: all at one depth */
        bool reached = live;
        for (uint32_t k = 0; k < nwait; ) {
            if (wait[k].at != pc) { k++; continue; }
            if (reached && wait[k].depth != depth) return false;
            depth = wait[k].depth; reached = true;
            wait[k] = wait[--nwait];
        }
        if (pc == len) break;
        if (!reached) depth = 0;                        /* (code no path reaches: checked as if from an empty stack) */
        uint32_t ins = ps_wscript_word(s, from + pc), op = ins & 0xFFu, arg = ins >> 8;
        if (op == 0 || op >= PS_WS_OPS) return false;
        uint32_t pops = op == PS_WS_ROW ? arg : POPS[op];
        switch (op) {
        case PS_WS_PUSHW: if (pc + 1 >= len) return false; break;
        case PS_WS_LOADS: if (arg >= s->nstate) return false; break;
        case PS_WS_STORES: if (arg >= s->nstate || which == PS_WS_RATE) return false; break;
        case PS_WS_LOADL: case PS_WS_STOREL: if (arg >= s->nlocal) return false; break;
        case PS_WS_LOADB: if (!builtin_ok(arg, which)) return false; break;
        case PS_WS_TUNED: if (which != PS_WS_RATE) return false; break;
        case PS_WS_HASHMOD: case PS_WS_COIN: case PS_WS_DATA: if (which == PS_WS_RATE) return false; break;
        case PS_WS_COUNT: if (which != PS_WS_STEP || arg >= nout) return false; break;
        case PS_WS_END: if (which != PS_WS_STEP || arg < PS_EP_GOOD || arg > PS_EP_TIME) return false; break;
        case PS_WS_ROW: if (which != PS_WS_STEP || arg < 1 || arg > 7) return false; break;
        case PS_WS_LEAN: if (which != PS_WS_STEP) return false; break;
        case PS_WS_RET: if (which != PS_WS_RATE) return false; break;
        case PS_WS_JZ: case PS_WS_JMP: if (arg == 0 || pc + 1 + arg > len) return false; break;
        default: break;
        }
        if (depth < pops) return false;
        depth = depth - pops + PUSHES[op];
        if (depth > s->stack) return false;
        if (op == PS_WS_JZ || op == PS_WS_JMP) {
            if (nwait >= PS_WSCRIPT_JUMPS) return false;
            wait[nwait].at = pc + 1 + arg; wait[nwait].depth = depth; nwait++;
        }
        live = op != PS_WS_JMP && op != PS_WS_END && op != PS_WS_RET && op != PS_WS_HALT;
        pc += op == PS_WS_PUSHW ? 2u : 1u;
        if (pc > len) return false;
    }
    return nwait == 0;
}

PS_COLD bool ps_wscript_find(const uint32_t *blob, const uint32_t *k, uint32_t nk, uint32_t nout, ps_wscript_t *s) {
    memset(s, 0, sizeof *s);
    if (nk < 3) return false;
    s->nstate = (uint8_t)(k[0] & 0xFFu); s->nlocal = (uint8_t)((k[0] >> 8) & 0xFFu);
    s->stack = (uint8_t)((k[0] >> 16) & 0xFFu); s->shift = (uint8_t)(k[0] >> 24);
    s->len[0] = (uint16_t)(k[1] & 0xFFFFu); s->len[1] = (uint16_t)(k[1] >> 16);
    if (k[2] > 0xFFFFu) return false;
    s->len[2] = (uint16_t)k[2];
    if (s->nstate > PS_WSCRIPT_STATE || s->nlocal > PS_WSCRIPT_LOCALS || s->stack > PS_WSCRIPT_STACK || s->shift > 15u ||
        s->len[0] > PS_WSCRIPT_MAX_BEGIN || s->len[1] > PS_WSCRIPT_MAX_STEP || s->len[2] > PS_WSCRIPT_MAX_RATE)
        return false;
    uint32_t total = (uint32_t)s->len[0] + s->len[1] + s->len[2];
    /* the SCRIPT records: one after another, nothing between them, all but the last full, total words in all */
    uint32_t have = 0;
    const uint32_t *at = 0;
    uint32_t nwords = blob[1], nrec = blob[3] >> 16, i = PS_EXP_HDR_WORDS;
    bool ended = false;
    for (uint32_t r = 0; r < nrec && i < nwords; r++) {
        uint32_t type = blob[i] >> 24, body = (blob[i] >> 16) & 0xFFu;
        if (type == PS_REC_SCRIPT) {
            if (ended || (at && blob + i != at + (have / 255u) * 256u) || (have % 255u)) return false;
            if (!at) at = blob + i;
            have += body;
            if (!body || body < 255u) ended = true;
        } else if (at) ended = true;
        i += 1 + body;
    }
    if (have != total || (total && !at)) return false;
    s->first = at;
    uint32_t from = 0;
    for (int p = 0; p < 3; p++) {
        if (!check_program(s, p, from, s->len[p], nout)) return false;
        from += s->len[p];
    }
    return true;
}

