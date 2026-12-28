/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "swd_flash.h"
#include "swd.h"
#include "pico/stdlib.h"
#include "flash_stub.h"

uint8_t img[IMG_MAX] __attribute__((aligned(4)));
uint32_t img_size;

#define DHCSR 0xE000EDF0u
#define DEMCR 0xE000EDFCu
#define WDOG  0x400D8000u
#define PSM_WDSEL (0x40018000u + 0x08u)
#define STUB_ADDR 0x20000000u
#define STUB_SP   0x20003F00u
#define BUF_ADDR  0x20004000u
#define BUF_SIZE  0x10000u                       /* 64 KiB per program call */

static const char *const NAME[4] = { "(0,0)", "(1,0)", "(0,1)", "(1,1)" };

uint32_t img_crc32(const uint8_t *p, uint32_t n) {
    uint32_t c = 0xFFFFFFFFu;
    while (n--) { c ^= *p++; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); }
    return ~c;
}

static void watchdog_reset(unsigned n, uint32_t wdsel) {
    swd_mem_write(n, WDOG + 0x3000u, 0x40000000u);       /* CTRL: clear ENABLE */
    swd_mem_write(n, WDOG + 0x1Cu, 0);                   /* SCRATCH4: plain boot */
    swd_mem_write(n, PSM_WDSEL, wdsel);
    swd_mem_write(n, WDOG + 0x2000u, 0x80000000u);       /* CTRL: TRIGGER */
}

void swd_reset_node(unsigned n) {
    uint32_t id;
    if (swd_connect(n, &id) != SWD_OK) return;
    swd_mem_write(n, DEMCR, 0);
    swd_mem_write(n, DHCSR, 0xA05F0000u);                /* debug off: run after reset */
    watchdog_reset(n, 0x01FFFFFFu & ~0xCu);              /* everything but ROSC, XOSC */
}

/* Halt core 0 in a clean state: reset with vector catch (processors warm-reset, debug kept),
 * so it stops before the bootrom runs. Falls back to halting it where it is, with core 1
 * halted too. Returns a description, or 0 on failure. */
static const char *halt_clean(unsigned n) {
    uint32_t id, d = 0;
    if (swd_connect(n, &id) != SWD_OK) return 0;
    swd_mem_write(n, DHCSR, 0xA05F0001u);                /* C_DEBUGEN */
    swd_mem_write(n, DEMCR, 0x01000001u);                /* TRCENA | VC_CORERESET */
    watchdog_reset(n, 0x01FFFFFFu & ~0xDu);              /* not ROSC, XOSC, PROC_COLD: debug survives */
    sleep_ms(20);
    const char *how = 0;
    if (swd_connect(n, &id) == SWD_OK && swd_mem_read(n, DHCSR, &d) == SWD_OK && (d & (1u << 17))) how = "reset, halted at the reset vector";
    if (!how) {
        if (swd_connect(n, &id) != SWD_OK) return 0;
        swd_mem_write(n, DHCSR, 0xA05F0003u);            /* halt where it is */
        swd_mem_write_ap(n, SWD_CORE1_AP, DHCSR, 0xA05F0003u);
        if (swd_mem_read(n, DHCSR, &d) != SWD_OK || !(d & (1u << 17))) return 0;
        how = "halted while running (vector catch did not stop it)";
    }
    swd_mem_write(n, DEMCR, 0x01000000u);
    return how;
}

/* Run the helper on every node in *set at once (same arguments); wait for each to stop and
 * collect r0. Nodes that fail drop out of *set. */
static void call(uint8_t *set, uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3, uint32_t timeout_ms, uint32_t ret[4]) {
    const uint32_t r[4] = { op, a1, a2, a3 };
    uint8_t s = *set;
    for (uint8_t i = 0; i < 4; i++) s = swd_bcast_reg_write(s, i, r[i]);
    s = swd_bcast_reg_write(s, 13, STUB_SP);
    s = swd_bcast_reg_write(s, 14, STUB_ADDR + 5u);          /* lr: the bkpt, in case */
    s = swd_bcast_reg_write(s, 16, 0x01000000u);             /* xPSR: thumb */
    s = swd_bcast_reg_write(s, 20, 1u);                      /* PRIMASK */
    s = swd_bcast_reg_write(s, 15, STUB_ADDR);
    s = swd_bcast_mem_write(s, DHCSR, 0xA05F0001u);          /* run */
    uint8_t pending = s, done = 0;
    absolute_time_t end = make_timeout_time_ms(timeout_ms);
    while (pending && !time_reached(end)) {
        for (unsigned n = 0; n < 4; n++) {
            uint32_t d = 0;
            if ((pending & (1u << n)) && swd_mem_read(n, DHCSR, &d) == SWD_OK && (d & (1u << 17))) {
                pending &= (uint8_t)~(1u << n);
                if (swd_reg_read(n, 0, &ret[n]) == SWD_OK) done |= (uint8_t)(1u << n);
            }
        }
        swd_idle();
        sleep_ms(1);
    }
    for (unsigned n = 0; n < 4; n++) if (pending & (1u << n)) swd_mem_write(n, DHCSR, 0xA05F0003u);
    *set = done;
}

static uint32_t ms_since(absolute_time_t t) { return (uint32_t)(absolute_time_diff_us(t, get_absolute_time()) / 1000); }

static void drop(uint8_t *set, uint8_t keep, say_t say, const char *what) {
    for (unsigned n = 0; n < 4; n++)
        if ((*set & (1u << n)) && !(keep & (1u << n))) say("@swd %s flash: %s failed\r\n", NAME[n], what);
    *set &= keep;
}

uint8_t swd_flash_set(uint8_t set, say_t say) {
    if (!img_size) { say("@swd flash: no image loaded (!img)\r\n"); return 0; }
    absolute_time_t t0 = get_absolute_time(), t;
    uint8_t s = 0;
    for (unsigned n = 0; n < 4; n++) {                       /* halting is per node: a reset each */
        if (!(set & (1u << n))) continue;
        const char *how = halt_clean(n);
        if (how) { s |= (uint8_t)(1u << n); say("@swd %s flash: %s\r\n", NAME[n], how); }
        else say("@swd %s flash: could not halt the node\r\n", NAME[n]);
    }
    uint32_t t_halt = ms_since(t0); t = get_absolute_time();
    drop(&s, swd_bcast_mem_write_block(s, STUB_ADDR, flash_stub, sizeof flash_stub / 4), say, "loading the helper");
    uint32_t ret[4] = { 0 }, size = (img_size + 255u) & ~255u, erase = (img_size + 4095u) & ~4095u;
    uint8_t before = s;
    call(&s, 1, 0, erase, 0, 15000, ret);
    drop(&before, s, say, "erase (no answer)");
    for (unsigned n = 0; n < 4; n++) if ((s & (1u << n)) && ret[n]) { say("@swd %s flash: erase returned %08lx\r\n", NAME[n], (unsigned long)ret[n]); s &= (uint8_t)~(1u << n); }
    uint32_t t_erase = ms_since(t); t = get_absolute_time();
    uint32_t t_xfer = 0;
    for (uint32_t off = 0; off < size && s; off += BUF_SIZE) {
        uint32_t len = size - off < BUF_SIZE ? size - off : BUF_SIZE;
        absolute_time_t tx = get_absolute_time();
        drop(&s, swd_bcast_mem_write_block(s, BUF_ADDR, (const uint32_t *)(img + off), len / 4), say, "data transfer");
        t_xfer += ms_since(tx);
        before = s;
        call(&s, 2, off, len, BUF_ADDR, 5000, ret);
        drop(&before, s, say, "program (no answer)");
        for (unsigned n = 0; n < 4; n++) if ((s & (1u << n)) && ret[n]) { say("@swd %s flash: program returned %08lx\r\n", NAME[n], (unsigned long)ret[n]); s &= (uint8_t)~(1u << n); }
    }
    uint32_t t_prog = ms_since(t); t = get_absolute_time();
    uint32_t want = img_crc32(img, img_size);
    before = s;
    call(&s, 3, 0, img_size, 0, 10000, ret);
    drop(&before, s, say, "verify (no answer)");
    uint32_t t_verify = ms_since(t);
    uint8_t ok = 0;
    for (unsigned n = 0; n < 4; n++) {
        if (!(set & (1u << n))) continue;
        swd_reset_node(n);
        if (!(s & (1u << n))) continue;
        if (ret[n] != want) say("@swd %s flash: VERIFY FAILED (crc %08lx, want %08lx)\r\n", NAME[n], (unsigned long)ret[n], (unsigned long)want);
        else { ok |= (uint8_t)(1u << n); say("@swd %s flash: ok, %lu bytes, crc %08lx\r\n", NAME[n], (unsigned long)img_size, (unsigned long)want); }
    }
    say("@swd flash timing: %lu ms total | halt %lu, erase %lu, program %lu (of which transfer %lu at %lu kHz), verify %lu\r\n",
        (unsigned long)ms_since(t0), (unsigned long)t_halt, (unsigned long)t_erase, (unsigned long)t_prog, (unsigned long)t_xfer,
        (unsigned long)swd_khz(), (unsigned long)t_verify);
    return ok;
}
