/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * PSRAM measurements P4 and P6 of docs/17 (§3.3), on a node with 8 MB PSRAM, on the bench or in a
 * carrier tile (the report also goes over the side channel, as picospinn_psram_test's does).
 *
 * P4: DMA between SRAM and the PSRAM's uncached alias (PS_PSRAM_RAW), what step 2a (recording) and
 *     4c (delay rings) would do:
 *     - its bandwidth, both ways, for blocks of several sizes;
 *     - what it costs a core meanwhile: a neuron-update loop in SRAM, and weight rows read through
 *       the cache from PSRAM (the same QMI the DMA uses);
 *     - the cache around it: a line cached before the DMA writes the chip is stale until it is
 *       invalidated, and a line written through the cache is not on the chip until it is cleaned.
 *       Both are shown, and what invalidating and cleaning cost.
 * P6: for a fixed-probability projection, what one arriving spike costs:
 *     - hashing every target neuron (what a node does today beyond PS_NET_MAX_SYN, net.c's
 *       "fixed probability, hashed");
 *     - against reading a compiled row of 4-byte entries (net.c's "fixed probability, compiled",
 *       span 0), with the row in SRAM, in PSRAM and in the cache, or in PSRAM and cold
 *       (rows spread over megabytes: the cache almost never has them).
 *     The loops are copies of net.c's, so that the row can be put anywhere; they add the same
 *     weights into the same kind of delay-ring row.
 *
 * It runs from RAM, as the node firmware does. Results repeat on the console every few seconds as
 * "@bench ..." lines.
 */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/sync.h"
#include "hardware/xip_cache.h"
#include "hardware/structs/systick.h"
#include "picospinn/net.h"          /* ps_hash3: the hash the node uses, unchanged */
#include "psram.h"
#include "side_uart.h"

#define XIP_OFFSET(p) ((uintptr_t)(p) - XIP_BASE)          /* what xip_cache_*_range take */

/* ---------------------------------------------------------------- timing and the report */
static inline uint32_t ticks(void) { return systick_hw->cvr; }                 /* 24 bits, down, at the system clock */
static inline uint32_t since(uint32_t t0) { return (t0 - ticks()) & 0xFFFFFFu; }
static uint32_t mhz;

static char report[16000]; static size_t report_len;
static void say(const char *fmt, ...) {
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(report + report_len, sizeof report - report_len, fmt, ap);
    va_end(ap);
    if (n > 0 && report_len + (size_t)n < sizeof report) { fputs(report + report_len, stdout); report_len += (size_t)n; }
}
/* ticks as microseconds with two decimals */
static void us2(char *out, size_t n, uint64_t t) { uint32_t c = (uint32_t)(t * 100u / mhz); snprintf(out, n, "%lu.%02lu", (unsigned long)(c / 100u), (unsigned long)(c % 100u)); }

static inline uint32_t hash32(uint32_t h) { h ^= h >> 16; h *= 0x85EBCA6Bu; h ^= h >> 13; h *= 0xC2B2AE35u; h ^= h >> 16; return h; }
static volatile uint32_t sink;

/* ---------------------------------------------------------------- P4: DMA */
static int dma_ch;
/* 16 KB: a staging block. Aligned to its size: a DMA ring wraps the address within that many bytes, so
 * an unaligned one wraps onto whatever lies below it (here it overwrote the SDK's sleep state). */
static uint32_t sram_blk[16 * 1024 / 4] __attribute__((aligned(16384)));

static void dma_start(volatile void *dst, const volatile void *src, uint32_t words, bool dst_incr, bool src_incr,
                      int ring_bits, bool ring_write) {
    dma_channel_config c = dma_channel_get_default_config(dma_ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, src_incr);
    channel_config_set_write_increment(&c, dst_incr);
    if (ring_bits) channel_config_set_ring(&c, ring_write, (uint)ring_bits);
    dma_channel_configure(dma_ch, &c, dst, src, words, true);
}
static void dma_copy(volatile void *dst, const volatile void *src, uint32_t words) {
    dma_start(dst, src, words, true, true, 0, false);
    dma_channel_wait_for_finish_blocking(dma_ch);
}

static void p4_bandwidth(uint32_t psram_bytes) {
    static const unsigned SIZE[] = { 256, 1024, 4096, 16384 };
    uint8_t *raw = (uint8_t *)PS_PSRAM_RAW;
    for (unsigned k = 0; k < sizeof SIZE / sizeof SIZE[0]; k++) {
        unsigned bytes = SIZE[k], reps = 200;
        uint32_t blocks = psram_bytes / bytes;
        for (int dir = 0; dir < 2; dir++) {                 /* 0: PSRAM to SRAM (reading a record out), 1: SRAM to PSRAM (writing one) */
            uint64_t total = 0; uint32_t worst = 0;
            for (unsigned r = 0; r < reps; r++) {
                uint8_t *at = raw + (size_t)(hash32(r * 7919u + bytes) % blocks) * bytes;
                uint32_t t0 = ticks();
                if (dir == 0) dma_copy(sram_blk, at, bytes / 4u); else dma_copy(at, sram_blk, bytes / 4u);
                uint32_t t = since(t0);
                total += t; if (t > worst) worst = t;
            }
            char a[16], w[16]; us2(a, sizeof a, total / reps); us2(w, sizeof w, worst);
            uint32_t kbps = (uint32_t)((uint64_t)bytes * reps * mhz * 1000u / total);
            say("@bench P4 dma %s block %5u B: avg %s us, max %s us, %lu KB/s\r\n", dir ? "SRAM->PSRAM" : "PSRAM->SRAM", bytes, a, w,
                (unsigned long)kbps);
        }
    }
}

/* What a core does meanwhile: a neuron update over 1,000 neurons in SRAM (as lif.c's loop, simplified),
 * and 64-weight rows updated through the cache, spread over 4 MB of PSRAM (as a learning step). */
#define NEURONS 1000u
static int32_t v_mem[NEURONS], in_mem[NEURONS];
static uint32_t __no_inline_not_in_flash_func(neuron_loop)(void) {
    uint32_t spikes = 0;
    for (uint32_t i = 0; i < NEURONS; i++) {
        int32_t v = v_mem[i] - (v_mem[i] >> 5) + in_mem[i];
        in_mem[i] = (int32_t)hash32(i + (uint32_t)v) & 0xFFF;
        if (v > (1 << 20)) { v = 0; spikes++; }
        v_mem[i] = v;
    }
    return spikes;
}
static uint32_t __no_inline_not_in_flash_func(rows_loop)(uint32_t seed) {
    uint32_t sum = 0;
    for (unsigned r = 0; r < 50; r++) {
        uint16_t *row = (uint16_t *)PS_PSRAM_BASE + (size_t)(hash32(seed + r) % 32768u) * 64u;   /* 4 MB of rows */
        for (unsigned j = 0; j < 64; j++) { uint32_t g = row[j]; sum += g; row[j] = (uint16_t)(g > 3u ? g - 3u : 0u); }
    }
    return sum;
}

/* time `work` alone, then while the DMA streams 1 MB through a 16 KB SRAM ring (read or write side) */
static void p4_contention(const char *what, uint32_t (*work)(uint32_t), uint32_t psram_bytes) {
    const unsigned reps = 200;
    for (int mode = 0; mode < 3; mode++) {                  /* 0: no DMA, 1: PSRAM->SRAM, 2: SRAM->PSRAM */
        uint64_t total = 0; uint32_t worst = 0, n = 0;
        /* the DMA's half of the chip: from 4 MB up, away from rows_loop's */
        volatile uint32_t *far = (volatile uint32_t *)(PS_PSRAM_RAW + psram_bytes / 2u);
        for (unsigned r = 0; r < reps; r++) {
            if (mode && !dma_channel_is_busy(dma_ch)) {
                if (mode == 1) dma_start(sram_blk, far, 1u << 18, true, true, 14, true);     /* ring on the write side */
                else           dma_start(far, sram_blk, 1u << 18, true, true, 14, false);    /* ring on the read side */
            }
            uint32_t t0 = ticks();
            sink += work(r * 131u);
            uint32_t t = since(t0);
            total += t; n++; if (t > worst) worst = t;
        }
        dma_channel_abort(dma_ch);
        char a[16], w[16]; us2(a, sizeof a, total / n); us2(w, sizeof w, worst);
        say("@bench P4 core %-30s %-18s avg %8s us, max %8s us\r\n", what,
            mode == 0 ? "alone" : mode == 1 ? "with DMA PSRAM->SRAM" : "with DMA SRAM->PSRAM", a, w);
    }
}
static uint32_t neuron_work(uint32_t s) { (void)s; return neuron_loop(); }

/* The cache around DMA: stale lines, and what invalidating and cleaning cost. */
static void p4_cache(uint32_t psram_bytes) {
    const uint32_t bytes = 4096, words = bytes / 4u;
    uint32_t *cached = (uint32_t *)(PS_PSRAM_BASE + psram_bytes / 4u), *raw = (uint32_t *)(PS_PSRAM_RAW + psram_bytes / 4u);
    /* 1. lines cached, then the chip written by DMA: stale until invalidated */
    for (uint32_t i = 0; i < words; i++) cached[i] = 0xA0000000u | i;
    xip_cache_clean_range(XIP_OFFSET(cached), bytes);       /* on the chip */
    uint32_t s = 0;
    for (uint32_t i = 0; i < words; i++) s += cached[i];   /* and in the cache */
    sink += s;
    for (uint32_t i = 0; i < words; i++) sram_blk[i] = 0xB0000000u | i;
    dma_copy(raw, sram_blk, words);
    uint32_t stale = 0;
    for (uint32_t i = 0; i < words; i++) stale += cached[i] != (0xB0000000u | i);
    xip_cache_invalidate_range(XIP_OFFSET(cached), bytes);
    uint32_t after = 0;
    for (uint32_t i = 0; i < words; i++) after += cached[i] != (0xB0000000u | i);
    say("@bench P4 cache: DMA wrote 4 KB the cache held: %lu of %lu words stale through the cache; %lu after invalidating\r\n",
        (unsigned long)stale, (unsigned long)words, (unsigned long)after);
    /* 2. written through the cache, then read by DMA: not on the chip until cleaned */
    for (uint32_t i = 0; i < words; i++) cached[i] = 0xC0000000u | i;
    dma_copy(sram_blk, raw, words);
    uint32_t missing = 0;
    for (uint32_t i = 0; i < words; i++) missing += sram_blk[i] != (0xC0000000u | i);
    xip_cache_clean_range(XIP_OFFSET(cached), bytes);
    dma_copy(sram_blk, raw, words);
    uint32_t still = 0;
    for (uint32_t i = 0; i < words; i++) still += sram_blk[i] != (0xC0000000u | i);
    say("@bench P4 cache: 4 KB written through the cache, read by DMA: %lu of %lu words not on the chip; %lu after cleaning\r\n",
        (unsigned long)missing, (unsigned long)words, (unsigned long)still);
    /* 3. their cost: a range with nothing of it cached, and one all cached and dirty */
    static const unsigned SIZE[] = { 512, 4096, 16384 };
    for (unsigned k = 0; k < sizeof SIZE / sizeof SIZE[0]; k++) {
        uint32_t n = SIZE[k], t_inv, t_clean_dirty, t_clean;
        uint8_t *c8 = (uint8_t *)cached;
        xip_cache_invalidate_all();
        uint32_t t0 = ticks(); xip_cache_invalidate_range(XIP_OFFSET(c8), n); t_inv = since(t0);
        t0 = ticks(); xip_cache_clean_range(XIP_OFFSET(c8), n); t_clean = since(t0);
        memset(c8, 0x5A, n);                                /* every line dirty in the cache (up to its 16 KB) */
        t0 = ticks(); xip_cache_clean_range(XIP_OFFSET(c8), n); t_clean_dirty = since(t0);
        char a[16], b[16], c[16]; us2(a, sizeof a, t_inv); us2(b, sizeof b, t_clean); us2(c, sizeof c, t_clean_dirty);
        say("@bench P4 cache: %5lu B: invalidate %s us; clean %s us with nothing dirty, %s us all dirty\r\n", (unsigned long)n, a, b, c);
    }
}

/* ---------------------------------------------------------------- P6: hash against a compiled row */
static int32_t ring_row[4096];                              /* one delay-ring row of the target population */

static inline void add_sat(int32_t *slot, int32_t w) {      /* net.c's add_in */
    int32_t r;
    if (__builtin_add_overflow(*slot, w, &r)) r = (w > 0) ? INT32_MAX : INT32_MIN;
    *slot = r;
}
/* net.c, "fixed probability, hashed" (span 0): every target neuron hashed */
static void __no_inline_not_in_flash_func(spike_hashed)(uint32_t seed, uint32_t threshold, uint16_t src, uint32_t n, int32_t w) {
    for (uint32_t i = 0; i < n; i++) {
        uint32_t h = ps_hash3(seed, src, i);
        if (h >= threshold) continue;
        add_sat(&ring_row[i], w);
    }
}
/* net.c, "fixed probability, compiled" (span 0): the source's row of entries, target in the low 16 bits */
static void __no_inline_not_in_flash_func(spike_compiled)(const uint32_t *row, uint32_t len, int32_t w) {
    for (uint32_t k = 0; k < len; k++) add_sat(&ring_row[row[k] & 0xFFFFu], w);
}
/* a hash alone, to say what one costs */
static uint32_t __no_inline_not_in_flash_func(hashes)(uint32_t seed, uint16_t src, uint32_t n) {
    uint32_t x = 0;
    for (uint32_t i = 0; i < n; i++) x += ps_hash3(seed, src, i);
    return x;
}

static uint32_t sram_rows[2 * 4096];                        /* rows of two sources, in SRAM */

static void p6(uint32_t psram_bytes) {
    static const uint32_t N[] = { 256, 1024, 4096 };
    static const uint32_t P_PCT[] = { 2, 10, 30 };
    const uint32_t seed = 0x5EEDu, reps = 400;
    {
        volatile uint32_t vs = seed, vn = 4096;              /* (not constants: the compiler would work the loop out) */
        uint32_t t0 = ticks(); sink += hashes(vs, 7, vn); uint32_t t = since(t0);
        say("@bench P6 one ps_hash3: %lu ns (4,096 in %lu us)\r\n", (unsigned long)((uint64_t)t * 1000u / mhz / 4096u), (unsigned long)(t / mhz));
    }
    for (unsigned a = 0; a < sizeof N / sizeof N[0]; a++) {
        for (unsigned b = 0; b < sizeof P_PCT / sizeof P_PCT[0]; b++) {
            const uint32_t n = N[a], threshold = (uint32_t)((uint64_t)P_PCT[b] * 0x100000000ull / 100u);
            /* the compiled rows of src_n sources in PSRAM: as many as fit 4 MB, at most 2,048 */
            uint32_t *table = (uint32_t *)PS_PSRAM_BASE, src_n, *start;
            uint32_t est = n * P_PCT[b] / 100u + 64u;      /* room per row */
            src_n = (psram_bytes / 2u) / (est * 4u); if (src_n > 2048u) src_n = 2048u;
            static uint32_t idx[2049];
            start = table; uint32_t at = 0;
            for (uint32_t s = 0; s < src_n; s++) {
                idx[s] = at;
                for (uint32_t i = 0; i < n; i++) if (ps_hash3(seed, s, i) < threshold) start[at++] = i;
            }
            idx[src_n] = at;
            xip_cache_clean_all();
            uint32_t table_kb = at * 4u / 1024u;
            /* two sources' rows in SRAM too */
            uint32_t len0 = idx[1] - idx[0], len1 = idx[2] - idx[1];
            memcpy(sram_rows, start + idx[0], len0 * 4u); memcpy(sram_rows + 4096, start + idx[1], len1 * 4u);
            uint64_t t_hash = 0, t_sram = 0, t_hot = 0, t_cold = 0; uint32_t syn = 0, max_cold = 0;
            for (uint32_t r = 0; r < reps; r++) {
                uint16_t s = (uint16_t)(r & 1u);
                uint32_t t0 = ticks(); spike_hashed(seed, threshold, s, n, 3); t_hash += since(t0);
                t0 = ticks(); spike_compiled(s ? sram_rows + 4096 : sram_rows, s ? len1 : len0, 3); t_sram += since(t0);
                t0 = ticks(); spike_compiled(start + idx[s], idx[s + 1] - idx[s], 3); t_hot += since(t0);   /* the same two rows: cached */
                uint16_t c = (uint16_t)(hash32(r * 2654435761u) % src_n);                                    /* any of them: cold */
                t0 = ticks(); spike_compiled(start + idx[c], idx[c + 1] - idx[c], 3); uint32_t t = since(t0); t_cold += t;
                if (t > max_cold) max_cold = t;
                syn += idx[c + 1] - idx[c];
            }
            char h[16], sr[16], hot[16], cold[16], mc[16];
            us2(h, sizeof h, t_hash / reps); us2(sr, sizeof sr, t_sram / reps); us2(hot, sizeof hot, t_hot / reps);
            us2(cold, sizeof cold, t_cold / reps); us2(mc, sizeof mc, max_cold);
            say("@bench P6 N %4lu p %2lu%% (%4lu synapses a spike; %4lu rows, %5lu KB): hashed %8s us | compiled: SRAM %7s, PSRAM cached %7s, PSRAM cold %7s (max %7s) us\r\n",
                (unsigned long)n, (unsigned long)P_PCT[b], (unsigned long)(syn / reps), (unsigned long)src_n, (unsigned long)table_kb,
                h, sr, hot, cold, mc);
        }
    }
}

int main(void) {
    stdio_init_all();
    ps_side_uart_init();
    for (int i = 0; i < 40 && !stdio_usb_connected(); i++) sleep_ms(100);
    sleep_ms(500);
    mhz = clock_get_hz(clk_sys) / 1000000u;
    systick_hw->rvr = 0xFFFFFFu;
    systick_hw->csr = 5u;
    dma_ch = dma_claim_unused_channel(true);

    ps_psram_t chip = ps_psram_init();
    say("@bench psram %lu bytes, sys %lu MHz, PSRAM clock divider %lu\r\n", (unsigned long)chip.bytes, (unsigned long)mhz, (unsigned long)chip.clkdiv);
    if (chip.bytes >= (4u << 20)) {
        memset((void *)PS_PSRAM_BASE, 0x55, chip.bytes);
        xip_cache_clean_all();
        p4_bandwidth(chip.bytes);
        p4_contention("neuron update, 1000 in SRAM", neuron_work, chip.bytes);
        p4_contention("50 rows of 64 weights, PSRAM", rows_loop, chip.bytes);
        p4_cache(chip.bytes);
        p6(chip.bytes);
    }
    say("@bench end\r\n");
    for (;;) {
        sleep_ms(4000);
        fwrite(report, 1, report_len, stdout);
        fflush(stdout);
    }
}
