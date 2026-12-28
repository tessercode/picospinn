/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * PSRAM test for one Feather RP2350 with 8 MB PSRAM (chip-select on GPIO 8): on the bench over USB,
 * or in a carrier tile, where the report also goes over the side channel to the tile controller
 * (side_uart.h), so `pspinn flash` puts it on all four nodes and /dev/ttyACM1-4 show it.
 *
 * The question it answers: can a node keep its learning synapses in PSRAM? A plastic projection
 * reads a row of 16-bit weights when a source's spike is due, and writes it back changed
 * (picospinn/plast.h). So the test times exactly that, for rows of several sizes, at addresses
 * spread over the whole chip (the cache almost never has them) and at one address again and again
 * (it always has), against the same work in the chip's own RAM.
 *
 * Like the node firmware it runs from RAM, so the flash is idle and everything through the XIP
 * cache is PSRAM. Results repeat on the console every few seconds as "@psram ..." lines.
 */
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "psram.h"
#include "side_uart.h"
#include "hardware/structs/systick.h"

#define PSRAM_BASE PS_PSRAM_BASE
#define PSRAM_RAW  PS_PSRAM_RAW

/* ---------------------------------------------------------------- timing */
static inline uint32_t hash32(uint32_t h) { h ^= h >> 16; h *= 0x85EBCA6Bu; h ^= h >> 13; h *= 0xC2B2AE35u; h ^= h >> 16; return h; }

/* a 24-bit down counter at the system clock: 6.7 ns a count at 150 MHz, good for 0.11 s */
static inline uint32_t ticks(void) { return systick_hw->cvr; }
static inline uint32_t since(uint32_t t0) { return (t0 - ticks()) & 0xFFFFFFu; }

typedef struct { uint32_t min, max; uint64_t sum; uint32_t n; } stat_t;
static void stat_add(stat_t *s, uint32_t v) { if (!s->n || v < s->min) s->min = v; if (v > s->max) s->max = v; s->sum += v; s->n++; }

static char report[6000]; static size_t report_len;
static void say(const char *fmt, ...) {
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(report + report_len, sizeof report - report_len, fmt, ap);
    va_end(ap);
    if (n > 0 && report_len + (size_t)n < sizeof report) { fputs(report + report_len, stdout); report_len += (size_t)n; }
}
static uint32_t mhz;
static void say_stat(const char *what, unsigned bytes, const stat_t *s) {
    /* in hundredths of a microsecond */
    uint32_t avg = (uint32_t)(s->sum * 100u / s->n / mhz), mn = s->min * 100u / mhz, mx = s->max * 100u / mhz;
    say("@psram %-28s row %4u B  min %3lu.%02lu  avg %3lu.%02lu  max %4lu.%02lu us  (%lu ns/byte)\r\n", what, bytes,
        (unsigned long)(mn / 100u), (unsigned long)(mn % 100u), (unsigned long)(avg / 100u), (unsigned long)(avg % 100u),
        (unsigned long)(mx / 100u), (unsigned long)(mx % 100u), (unsigned long)(avg * 10u / bytes));
}

/* What a plastic projection does when a source is due: read each weight, change it, write it back. */
static uint32_t __no_inline_not_in_flash_func(row_update)(uint16_t *row, unsigned n) {
    uint32_t sum = 0;
    for (unsigned j = 0; j < n; j++) { uint32_t g = row[j]; sum += g; row[j] = (uint16_t)(g > 3u ? g - 3u : 0u); }
    return sum;
}
static uint32_t __no_inline_not_in_flash_func(row_read)(const uint16_t *row, unsigned n) {
    uint32_t sum = 0;
    for (unsigned j = 0; j < n; j++) sum += row[j];
    return sum;
}

static uint16_t sram_rows[64 * 1024 / 2];                 /* 64 KB of the chip's own RAM, for comparison */
static volatile uint32_t sink;

static void rows_test(const char *where, uint16_t *base, uint32_t bytes_total, bool spread, bool update, unsigned row_bytes, unsigned count) {
    stat_t s = { 0 };
    unsigned n = row_bytes / 2u;
    uint32_t rows = bytes_total / row_bytes;
    for (unsigned k = 0; k < count; k++) {
        uint16_t *row = base + (size_t)(spread ? hash32(k * 2654435761u + row_bytes) % rows : 5u) * n;
        uint32_t t0 = ticks();
        sink += update ? row_update(row, n) : row_read(row, n);
        stat_add(&s, since(t0));
    }
    char what[40];
    snprintf(what, sizeof what, "%s %s %s", where, update ? "update" : "read", spread ? "spread" : "same");
    say_stat(what, row_bytes, &s);
}

int main(void) {
    stdio_init_all();
    ps_side_uart_init();                                   /* the console over the tile controller too */
    for (int i = 0; i < 40 && !stdio_usb_connected(); i++) sleep_ms(100);
    sleep_ms(500);
    mhz = clock_get_hz(clk_sys) / 1000000u;
    systick_hw->rvr = 0xFFFFFFu;
    systick_hw->csr = 5u;                                  /* on, at the processor clock */

    ps_psram_t chip = ps_psram_init();
    uint32_t size = chip.bytes, psram_div = chip.clkdiv, psram_rxdelay = chip.rxdelay; uint8_t psram_kgd = chip.kgd, psram_eid = chip.eid;
    say("@psram id kgd %02x eid %02x size %lu bytes | sys %lu MHz, clock divider %lu (%lu MHz), rx delay %lu\r\n", psram_kgd, psram_eid,
        (unsigned long)size, (unsigned long)mhz, (unsigned long)psram_div, (unsigned long)(psram_div ? mhz / psram_div : 0), (unsigned long)psram_rxdelay);
    if (size) {
        /* every word written and read back, twice with different contents */
        uint32_t *w = (uint32_t *)PSRAM_BASE, words = size / 4u;
        for (uint32_t pass = 0; pass < 2; pass++) {
            uint64_t t0 = time_us_64();
            for (uint32_t i = 0; i < words; i++) w[i] = hash32(i + pass * 0x9E3779B9u);
            uint64_t t1 = time_us_64();
            uint32_t bad = 0;
            for (uint32_t i = 0; i < words; i++) bad += w[i] != hash32(i + pass * 0x9E3779B9u);
            uint64_t t2 = time_us_64();
            say("@psram whole chip pass %lu: write %lu ms (%lu KB/s), read %lu ms (%lu KB/s), %lu words wrong of %lu\r\n", (unsigned long)pass,
                (unsigned long)((t1 - t0) / 1000u), (unsigned long)((uint64_t)size * 1000u / (t1 - t0)),
                (unsigned long)((t2 - t1) / 1000u), (unsigned long)((uint64_t)size * 1000u / (t2 - t1)), (unsigned long)bad, (unsigned long)words);
        }
        /* and around the cache: what is really on the chip */
        {
            const uint32_t *raw = (const uint32_t *)PSRAM_RAW; uint32_t bad = 0;
            for (uint32_t i = 0; i < words; i += 97u) bad += raw[i] != hash32(i + 0x9E3779B9u);
            say("@psram around the cache: %lu words wrong of %lu sampled (some may still be in the cache)\r\n", (unsigned long)bad, (unsigned long)(words / 97u));
        }
        memset((void *)PSRAM_BASE, 0x55, size);
        memset(sram_rows, 0x55, sizeof sram_rows);

        static const unsigned ROW[] = { 2, 32, 128, 512, 2048 };
        for (unsigned k = 0; k < sizeof ROW / sizeof ROW[0]; k++) {
            rows_test("internal RAM", sram_rows, sizeof sram_rows, true, true, ROW[k], 2000);
            rows_test("PSRAM", (uint16_t *)PSRAM_BASE, size, true, false, ROW[k], 2000);
            rows_test("PSRAM", (uint16_t *)PSRAM_BASE, size, true, true, ROW[k], 2000);
            rows_test("PSRAM", (uint16_t *)PSRAM_BASE, size, false, true, ROW[k], 2000);
        }
        /* a learning step: R rows of 64 weights updated, somewhere in a 256 KB matrix */
        static const unsigned R[] = { 10, 50, 100, 200, 400 };
        for (unsigned k = 0; k < sizeof R / sizeof R[0]; k++) {
            stat_t s = { 0 };
            for (unsigned step = 0; step < 200; step++) {
                uint32_t t0 = ticks();
                for (unsigned r = 0; r < R[k]; r++)
                    sink += row_update((uint16_t *)PSRAM_BASE + (size_t)(hash32(step * 1000u + r) % 2048u) * 64u, 64);
                stat_add(&s, since(t0));
            }
            uint32_t avg = (uint32_t)(s.sum / s.n / mhz), mx = s.max / mhz;
            say("@psram a step updating %3u rows of 64 weights (%5u synapses): avg %4lu us, max %4lu us of the 1000 us step\r\n", R[k], R[k] * 64u,
                (unsigned long)avg, (unsigned long)mx);
        }
    }
    say("@psram end\r\n");
    for (;;) {                                             /* again and again, for whoever connects later */
        sleep_ms(4000);
        fwrite(report, 1, report_len, stdout);
        fflush(stdout);
    }
}
