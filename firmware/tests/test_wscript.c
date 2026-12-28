/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The scripted world's interpreter and its checks (picospinn/wscript.h), on their own: its sine and cosine are
 * ps_turn_sincos's to the bit over the whole turn; programs run across SCRIPT records (a word at a time and by
 * jumps) and its sums, products and quotients keep to their stated wrapping, also at the edges (run with
 * -fsanitize=undefined: no overflow the C standard leaves undefined); the checks refuse what could not run safely.
 * test_psworld.py checks the rest against psim.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "picospinn/wscript.h"
#include "picospinn/world.h"
#include "picospinn/experiment.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define I(op, arg) ((uint32_t)(op) | ((uint32_t)(arg) & 0xFFFFFFu) << 8)

/* a blob of nothing but SCRIPT records holding `code` (n words), as psload lays them out */
static uint32_t blob[8192];
static const uint32_t *script_blob(const uint32_t *code, uint32_t n) {
    uint32_t at = PS_EXP_HDR_WORDS, nrec = 0;
    for (uint32_t k = 0; k < n; k += 255) {
        uint32_t part = n - k < 255 ? n - k : 255;
        blob[at++] = (uint32_t)PS_REC_SCRIPT << 24 | part << 16;
        memcpy(&blob[at], code + k, part * 4);
        at += part; nrec++;
    }
    blob[0] = PS_EXP_MAGIC; blob[1] = at; blob[2] = 1; blob[3] = 1u | 1u << 8 | nrec << 16; blob[4] = 0;
    return blob;
}

/* run `step` (the only program) on state st; how it ended */
static int run_step(const uint32_t *code, uint32_t n, uint32_t nstate, int32_t *st, ps_wscript_out_t *out) {
    uint32_t k[3] = { nstate | 4u << 8 | 32u << 16, n << 16, 0 };
    ps_wscript_t s;
    const uint32_t *b = script_blob(code, n);
    if (!ps_wscript_find(b, k, 3, 2, &s)) return -1;
    ps_wscript_in_t in;
    memset(&in, 0, sizeof in);
    ps_wscript_run(&s, PS_WS_STEP, st, &in, out);
    return out->how;
}

static void sin_cos_are_ps_turn_sincos(void) {
    uint32_t a = 0, bad = 0;
    for (uint64_t k = 0; k < (1u << 22); k++, a += 1024u + (uint32_t)(k & 7u)) {   /* (every 1,024th angle, give or take) */
        int32_t sn, cs;
        ps_turn_sincos(a, &sn, &cs);
        if (ps_wscript_sin(a) != sn || ps_wscript_cos(a) != cs) bad++;
    }
    for (uint32_t q = 0; q < 4; q++)                    /* and each quarter's edges */
        for (int32_t d = -64; d <= 64; d++) {
            uint32_t e = (q << 30) + (uint32_t)d;
            int32_t sn, cs;
            ps_turn_sincos(e, &sn, &cs);
            if (ps_wscript_sin(e) != sn || ps_wscript_cos(e) != cs) bad++;
        }
    CHECK(bad == 0, "%u angles where sin or cos differ from ps_turn_sincos", bad);
}

static void long_programs_read_across_records(void) {
    /* 925 words, four SCRIPT records: a = 0, then 230 times (a = a + 1), with a jump over 100 of them, across headers */
    static uint32_t code[1024];
    uint32_t n = 0;
    code[n++] = I(PS_WS_PUSH, 0); code[n++] = I(PS_WS_STORES, 0);
    for (int k = 0; k < 230; k++) {                     /* (a = a + 1: four words) */
        if (k == 60) code[n++] = I(PS_WS_JMP, 100 * 4);  /* (over the next 100 of them) */
        code[n++] = I(PS_WS_LOADS, 0); code[n++] = I(PS_WS_PUSH, 65536); code[n++] = I(PS_WS_ADD, 0); code[n++] = I(PS_WS_STORES, 0);
    }
    code[n++] = I(PS_WS_LOADS, 0); code[n++] = I(PS_WS_ROW, 1);
    int32_t st[8] = { 0 };
    ps_wscript_out_t out;
    int how = run_step(code, n, 1, st, &out);
    CHECK(how == 0 && n > 600, "it ran (%d, %u words)", how, n);
    CHECK(st[0] == 130 * 65536 && out.row[0] == st[0], "a = %d (130 adds of 1)", st[0] / 65536);
}

static void arithmetic_wraps_as_stated(void) {
    const int32_t MIN = (int32_t)0x80000000, MAX = 0x7FFFFFFF;
    struct { uint32_t op; int32_t a, b, want; } cases[] = {
        { PS_WS_ADD, MAX, 1, MIN }, { PS_WS_SUB, MIN, 1, MAX }, { PS_WS_MUL, MAX, MAX, (int32_t)(((int64_t)MAX * MAX) >> 16) },
        { PS_WS_MUL, MIN, MIN, (int32_t)(((int64_t)MIN * MIN) >> 16) }, { PS_WS_DIV, MIN, -65536, MIN }, { PS_WS_DIV, 5, 0, 0 },
        { PS_WS_DIV, 65536, 3 * 65536, 21845 }, { PS_WS_DIV, -65536, 3 * 65536, -21845 }, { PS_WS_MIN, -1, 1, -1 }, { PS_WS_MAX, -1, 1, 1 },
    };
    for (unsigned k = 0; k < sizeof cases / sizeof cases[0]; k++) {
        uint32_t code[] = { I(PS_WS_PUSHW, 0), (uint32_t)cases[k].a, I(PS_WS_PUSHW, 0), (uint32_t)cases[k].b, I(cases[k].op, 0), I(PS_WS_ROW, 1) };
        int32_t st[8] = { 0 };
        ps_wscript_out_t out;
        run_step(code, 6, 0, st, &out);
        CHECK(out.has_row && out.row[0] == cases[k].want, "op %u of %d, %d: %d, not %d", cases[k].op, cases[k].a, cases[k].b, out.row[0], cases[k].want);
    }
    uint32_t code[] = { I(PS_WS_PUSHW, 0), (uint32_t)MIN, I(PS_WS_NEG, 0), I(PS_WS_PUSHW, 0), (uint32_t)MIN, I(PS_WS_ABS, 0), I(PS_WS_ROW, 2) };
    int32_t st[8] = { 0 };
    ps_wscript_out_t out;
    run_step(code, 7, 0, st, &out);
    CHECK(out.row[0] == MIN && out.row[1] == MIN, "-MIN and |MIN| wrap to MIN: %d %d", out.row[0], out.row[1]);
}

static void what_the_checks_refuse(void) {
    ps_wscript_t s;
    struct { uint32_t code[4]; uint32_t n; const char *what; } bad[] = {
        { { I(PS_WS_ADD, 0) }, 1, "an empty stack" },
        { { I(PS_WS_JMP, 0) }, 1, "a jump of 0" },
        { { I(PS_WS_JMP, 5) }, 1, "a jump past the end" },
        { { I(PS_WS_LOADS, 3), I(PS_WS_POP, 0) }, 2, "a state number past the world's" },
        { { I(PS_WS_RET, 0) }, 1, "rate's RET in step" },
        { { I(PS_WS_JMP, 1), I(PS_WS_PUSHW, 0), 7, I(PS_WS_POP, 0) }, 4, "a jump onto a number" },
        { { 0 }, 1, "op 0" },
        { { PS_WS_OPS }, 1, "an op past the last" },
    };
    for (unsigned k = 0; k < sizeof bad / sizeof bad[0]; k++) {
        uint32_t kw[3] = { 1u | 4u << 8 | 32u << 16, bad[k].n << 16, 0 };
        CHECK(!ps_wscript_find(script_blob(bad[k].code, bad[k].n), kw, 3, 2, &s), "%s taken", bad[k].what);
    }
    uint32_t episode[] = { I(PS_WS_LOADB, PS_WSB_EPISODE), I(PS_WS_RET, 0) };
    uint32_t kw[3] = { 1u | 4u << 8 | 32u << 16, 0, 2 };
    CHECK(!ps_wscript_find(script_blob(episode, 2), kw, 3, 2, &s), "episode read in rate taken");
}

int main(void) {
    sin_cos_are_ps_turn_sincos();
    long_programs_read_across_records();
    arithmetic_wraps_as_stated();
    what_the_checks_refuse();
    if (fails) { printf("%d failed\n", fails); return 1; }
    printf("ok\n");
    return 0;
}
