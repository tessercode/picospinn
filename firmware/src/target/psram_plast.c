/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The learning engine with its weights in PSRAM, on one Feather RP2350 with the chip fitted, on
 * the bench, over USB. Not part of the tile.
 *
 * It runs the node's own code (picospinn/plast.h, lif.h), built here with room for more synapses
 * than a node allows today: one projection that learns, sources firing at random, the target
 * population stepping. Each case runs twice where it fits, weights in the chip's own RAM and
 * weights in PSRAM. Two answers:
 *
 *   - are the weights the same afterwards? (they must be, to the last bit)
 *   - how long does a step take? (the budget is 1000 us, shared with everything else a node does)
 *
 * Results repeat on the console every few seconds as "@pp ..." lines.
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "picospinn/net.h"
#include "picospinn/plast.h"
#include "psram.h"

#define SLOTS 16u
#define MAX_SRC 1024u
#define MAX_TGT 256u
#define INTERNAL_SYN_BYTES (136u * 1024u)        /* in the chip's own RAM, for comparison */

static uint32_t pop_mem[PS_POP_BYTES(MAX_TGT, SLOTS) / 4u];
static uint32_t hot_mem[PS_PLAST_HOT_WORDS(MAX_SRC, MAX_TGT, SLOTS) + MAX_SRC + 1024u * (MAX_TGT / 32u) + 32u + 256u];   /* room for lazy rows too */
static uint32_t internal_syn[INTERNAL_SYN_BYTES / 4u];        /* 136 KB: 65536 plain synapses, or 16384 that wait for a reward */
static ps_pop_t pop;
static ps_plast_t pl;

static char report[9000]; static size_t report_len;
static void say(const char *fmt, ...) {
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(report + report_len, sizeof report - report_len, fmt, ap);
    va_end(ap);
    if (n > 0 && report_len + (size_t)n < sizeof report) { fputs(report + report_len, stdout); report_len += (size_t)n; }
}

static uint32_t crc_of(const void *data, uint32_t len) {                 /* CRC-32, bit by bit: small, and fast enough here */
    const uint8_t *p = data; uint32_t c = 0xFFFFFFFFu;
    while (len--) { c ^= *p++; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); }
    return ~c;
}

static void fired(void *ctx, uint8_t id, uint16_t neuron) { (void)ctx; (void)id; ps_plast_post(&pl, neuron); }

typedef struct { uint16_t src, tgt; uint16_t hz; bool reward, norm; uint8_t part; } case_t;   /* part: 1 no learning, 2 no target ever fires */
typedef struct { bool ran; uint32_t avg, max, crc, spikes, arrivals; } result_t;

/* One run of `steps` steps. syn: where the weights (and eligibilities) go. lazy: rows brought up to date
 * when needed (plain STDP only), not a whole column at each target spike. */
static result_t run_case(const case_t *c, void *syn, uint32_t syn_bytes, uint32_t steps, bool lazy) {
    result_t r = { 0 };
    const ps_lif_params_t lif = { .v_rest = 0, .v_reset = 0, .v_th = PS_Q16(1.0), .decay = PS_Q16(0.95), .refrac = 2 };
    if (4u * PS_PLAST_SYN_WORDS(c->src, c->tgt, true, c->reward) > syn_bytes) return r;
    if (!ps_pop_init(&pop, 1, c->tgt, &lif, SLOTS, pop_mem, sizeof pop_mem)) return r;
    if (lazy && c->norm) return r;
    if (!(lazy ? ps_plast_init_lazy(&pl, c->src, c->tgt, SLOTS, c->reward, hot_mem, sizeof hot_mem, syn, syn_bytes)
               : ps_plast_init_split(&pl, c->src, c->tgt, SLOTS, true, c->reward, hot_mem, sizeof hot_mem, syn, syn_bytes))) return r;
    pl.a_plus = 328; pl.a_minus = 361; pl.d_plus = 62340; pl.d_minus = 62340; pl.d_e = 65209; pl.flags |= PS_PLAST_SOFT;
    if (c->norm) { pl.norm_total = (uint32_t)c->src * 16384u; pl.norm_every = c->tgt; }      /* one neuron every step */
    for (uint32_t k = 0; k < pl.nsyn; k++) pl.g[k] = (uint16_t)(8192u + ps_hash3(7, k, 0) % 16384u);
    /* a weight that lets the targets fire some tens of times a second: 0.1 a step arriving, on average */
    ps_q16_t weight = (ps_q16_t)(65536.0f * 0.1f / ((float)c->src * (float)c->hz / 1000.0f * 0.5f));
    if (c->part == 1) pl.a_plus = pl.a_minus = 0;                            /* delivery alone */
    if (c->part == 2) weight /= 64;                                           /* arrivals and their weakening, but no spike to strengthen */
    const uint32_t thr = (uint32_t)(4294967296.0 * c->hz / 1000.0);
    uint64_t sum = 0;
    for (uint32_t t = 0; t < steps; t++) {
        for (uint16_t i = 0; i < c->src; i++)                             /* which sources are due: not timed (a node's router does this) */
            if (ps_hash3(31, t, i) < thr) { ps_plast_pre(&pl, t + 1u + (i & 3u), i); r.arrivals++; }
        if (c->reward && t % 200u == 150u) ps_plast_add_reward(&pl, (t / 200u) % 3u ? PS_Q16(1.0) : -PS_Q16(1.0));
        uint32_t t0 = time_us_32();
        ps_plast_step(&pl, &pop, weight, t, t);
        r.spikes += ps_pop_step(&pop, t, fired, 0);
        uint32_t dt = time_us_32() - t0;
        sum += dt; if (dt > r.max) r.max = dt;
    }
    r.avg = (uint32_t)(sum / steps);
    ps_plast_sync(&pl);
    r.crc = crc_of(pl.g, pl.nsyn * 2u) ^ (c->reward ? crc_of(pl.e, pl.nsyn * 4u) : 0u);
    r.ran = true;
    return r;
}

int main(void) {
    stdio_init_all();
    for (int i = 0; i < 40 && !stdio_usb_connected(); i++) sleep_ms(100);
    sleep_ms(500);
    ps_psram_t chip = ps_psram_init();
    say("@pp psram %lu bytes (kgd %02x eid %02x), clock %lu MHz | synapses up to %lu, steps of 1000 us\r\n", (unsigned long)chip.bytes, chip.kgd, chip.eid,
        (unsigned long)(chip.clkdiv ? clock_get_hz(clk_sys) / 1000000u / chip.clkdiv : 0), (unsigned long)PS_PLAST_MAX_SYN);
    say("@pp per step, avg/max us: [at once, internal] [at once, PSRAM] [lazy rows, internal] [lazy rows, PSRAM] | weights all the same?\r\n");
    static const case_t CASES[] = {
        { 64, 16, 20, false, false }, { 256, 16, 20, false, false }, { 1024, 4, 20, false, false },          /* a node's limit today: 4096 */
        { 1024, 16, 5, false, false }, { 1024, 16, 20, false, false }, { 1024, 16, 50, false, false },      /* 16384 */
        { 1024, 64, 5, false, false }, { 1024, 64, 20, false, false },                                         /* 65536 */
        { 1024, 256, 5, false, false }, { 1024, 256, 20, false, false },                                       /* 262144 */
        { 1024, 16, 20, false, true },                                                                          /* with a fixed total */
        { 256, 16, 20, true, false }, { 1024, 16, 5, true, false }, { 1024, 16, 20, true, false }, { 1024, 64, 5, true, false },   /* waiting for a reward */
    };
    unsigned differ = 0;
    for (unsigned k = 0; k < sizeof CASES / sizeof CASES[0]; k++) {
        const case_t *c = &CASES[k];
        uint32_t nsyn = (uint32_t)c->src * c->tgt, steps = nsyn > 100000u ? 600u : 2000u;
        result_t r[4];
        r[0] = nsyn > 70000u ? (result_t){ 0 } : run_case(c, internal_syn, sizeof internal_syn, steps, false);
        r[1] = chip.bytes && nsyn <= 70000u ? run_case(c, (void *)PS_PSRAM_BASE, chip.bytes, steps, false) : (result_t){ 0 };
        r[2] = run_case(c, internal_syn, sizeof internal_syn, steps, true);
        r[3] = chip.bytes ? run_case(c, (void *)PS_PSRAM_BASE, chip.bytes, steps, true) : (result_t){ 0 };
        char col[4][24]; const result_t *first = 0; bool same = true; unsigned ran = 0;
        for (int q = 0; q < 4; q++) {
            if (!r[q].ran) { snprintf(col[q], sizeof col[q], "     -     "); continue; }
            snprintf(col[q], sizeof col[q], "%5lu/%6lu", (unsigned long)r[q].avg, (unsigned long)r[q].max);
            if (!first) first = &r[q]; else same = same && r[q].crc == first->crc && r[q].spikes == first->spikes;
            ran++;
        }
        differ += !same;
        say("@pp %4u x %3u = %6lu syn %2u Hz%s%s | %lu arrivals, %lu spikes in %lu steps | %s | %s | %s | %s | %s\r\n", c->src, c->tgt, (unsigned long)nsyn, c->hz,
            c->reward ? " reward" : "", c->norm ? " normalise" : "", (unsigned long)(first ? first->arrivals : 0), (unsigned long)(first ? first->spikes : 0),
            (unsigned long)steps, col[0], col[1], col[2], col[3], ran < 2 ? "-" : same ? "same" : "DIFFER");
    }
    /* where the time goes: the same case with parts of the work taken away */
    for (unsigned part = 0; part < 3; part++) {
        case_t c = { 1024, 16, 20, false, false, (uint8_t)part };
        result_t e = run_case(&c, internal_syn, sizeof internal_syn, 2000, false), l = run_case(&c, internal_syn, sizeof internal_syn, 2000, true);
        say("@pp parts 1024 x 16 at 20 Hz, internal, %s: at once %lu/%lu, lazy %lu/%lu us | %lu arrivals %lu spikes\r\n",
            part == 0 ? "everything" : part == 1 ? "delivery only (no learning)" : "no target fires (delivery and weakening)",
            (unsigned long)e.avg, (unsigned long)e.max, (unsigned long)l.avg, (unsigned long)l.max, (unsigned long)e.arrivals, (unsigned long)e.spikes);
    }
    say("@pp end: %u case(s) differ\r\n", differ);
    for (;;) {
        sleep_ms(4000);
        fwrite(report, 1, report_len, stdout);
        fflush(stdout);
    }
}
