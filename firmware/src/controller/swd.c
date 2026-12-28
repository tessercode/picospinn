/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "swd.h"
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"

#define PIN_SWCLK 6
static const uint DIO[SWD_NODES] = { 22, 23, 24, 25 };    /* (0,0) (1,0) (0,1) (1,1) */
static uint32_t half = 75;                                /* busy-wait cycles per half bit: ~1 MHz at 150 MHz */
static uint32_t khz = 1000;
static uint dio;                                          /* the selected node's SWDIO pin */
static uint32_t select_cache[SWD_NODES] = { ~0u, ~0u, ~0u, ~0u };

#define RP2350_TARGETSEL 0x00040927u   /* instance 0, part 0x0004, designer Raspberry Pi */
#define CSW_WORD 0xA2000002u           /* DbgSwEnable | MasterType debug | HPROT privileged | 32-bit, secure */

static inline void dly(void) { busy_wait_at_least_cycles(half); }

void swd_set_khz(uint32_t k) {
    if (k < 10) k = 10;
    if (k > 10000) k = 10000;
    khz = k;
    uint32_t cyc = (uint32_t)(150000u / (2u * k));          /* half period in cycles at 150 MHz */
    half = cyc > 8 ? cyc - 8 : 1;                           /* minus the GPIO work per half */
}
uint32_t swd_khz(void) { return khz; }

void swd_init(void) {
    gpio_init(PIN_SWCLK);
    gpio_set_dir(PIN_SWCLK, GPIO_OUT);
    gpio_put(PIN_SWCLK, 0);
    for (unsigned i = 0; i < SWD_NODES; i++) {             /* idle: SWDIO low = idle cycles, never a request */
        gpio_init(DIO[i]);
        gpio_put(DIO[i], 0);
        gpio_set_dir(DIO[i], GPIO_OUT);
        gpio_pull_up(DIO[i]);
    }
}

void swd_float(bool on) {
    gpio_set_oeover(PIN_SWCLK, on ? GPIO_OVERRIDE_LOW : GPIO_OVERRIDE_NORMAL);
    for (unsigned i = 0; i < SWD_NODES; i++) {
        gpio_set_oeover(DIO[i], on ? GPIO_OVERRIDE_LOW : GPIO_OVERRIDE_NORMAL);
        if (on) gpio_disable_pulls(DIO[i]); else gpio_pull_up(DIO[i]);
        select_cache[i] = ~0u;                              /* the nodes restart: reconnect from scratch */
    }
}

static inline void bit_out(uint32_t b) {
    gpio_put(dio, b & 1u);
    gpio_put(PIN_SWCLK, 0); dly();
    gpio_put(PIN_SWCLK, 1); dly();
}
static inline uint32_t bit_in(void) {
    gpio_put(PIN_SWCLK, 0); dly();
    uint32_t b = gpio_get(dio);
    gpio_put(PIN_SWCLK, 1); dly();
    return b;
}
static void bits_out(uint32_t v, unsigned n) { for (unsigned i = 0; i < n; i++) bit_out(v >> i); }
static void seq_out(const uint8_t *s, unsigned nbits) { for (unsigned i = 0; i < nbits; i++) bit_out(s[i / 8] >> (i % 8)); }
static void release(void) { gpio_set_dir(dio, GPIO_IN); }
static void drive(void) { gpio_set_dir(dio, GPIO_OUT); }

static void line_reset(void) { for (int i = 0; i < 56; i++) bit_out(1); for (int i = 0; i < 8; i++) bit_out(0); }

/* ADIv5.2 dormant -> SWD: >= 8 high, 128-bit selection alert, 4 low, activation code 0x1A, then high */
static const uint8_t dormant_to_swd[] = {
    0xff,
    0x92, 0xf3, 0x09, 0x62, 0x95, 0x2d, 0x85, 0x86, 0xe9, 0xaf, 0xdd, 0xe3, 0xa2, 0x0e, 0xbc, 0x19,
    0xa0, 0xf1, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
};

static uint8_t header(uint32_t apndp, uint32_t rnw, uint32_t a) {
    uint32_t a2 = (a >> 2) & 1u, a3 = (a >> 3) & 1u;
    uint32_t par = (apndp + rnw + a2 + a3) & 1u;
    return (uint8_t)(1u | apndp << 1 | rnw << 2 | a2 << 3 | a3 << 4 | par << 5 | 0u << 6 | 1u << 7);
}

static swd_err_t xfer_once(uint32_t apndp, uint32_t rnw, uint32_t a, uint32_t *data) {
    bits_out(header(apndp, rnw, a), 8);
    release();
    bit_in();                                              /* turnaround */
    uint32_t ack = bit_in() | bit_in() << 1 | bit_in() << 2;
    if (ack == 1u) {
        if (rnw) {
            uint32_t v = 0, par = 0;
            for (int i = 0; i < 32; i++) { uint32_t b = bit_in(); v |= b << i; par ^= b; }
            uint32_t p = bit_in();
            bit_in();                                      /* turnaround back to us */
            drive();
            bits_out(0, 8);
            if (p != par) return SWD_PARITY;
            *data = v;
        } else {
            bit_in();                                      /* turnaround */
            drive();
            uint32_t v = *data, par = 0;
            for (int i = 0; i < 32; i++) par ^= (v >> i) & 1u;
            bits_out(v, 32); bit_out(par);
            bits_out(0, 8);
        }
        return SWD_OK;
    }
    bit_in();                                              /* turnaround after a WAIT/FAULT/no answer */
    drive();
    bits_out(0, 8);
    return ack == 2u ? SWD_WAIT : ack == 4u ? SWD_FAULT : SWD_NOACK;
}

static swd_err_t xfer(uint32_t apndp, uint32_t rnw, uint32_t a, uint32_t *data) {
    swd_err_t e = SWD_WAIT;
    for (int t = 0; t < 200 && e == SWD_WAIT; t++) e = xfer_once(apndp, rnw, a, data);
    if (e == SWD_WAIT) return SWD_TIMEOUT;
    return e;
}

static void targetsel(uint32_t v) {
    bits_out(header(0, 0, 0xC), 8);
    release();
    for (int i = 0; i < 5; i++) bit_in();                  /* turnaround, (no) ack, turnaround: nobody answers */
    drive();
    uint32_t par = 0;
    for (int i = 0; i < 32; i++) par ^= (v >> i) & 1u;
    bits_out(v, 32); bit_out(par);
    bits_out(0, 8);
}

static void pick(unsigned n) {
    dio = DIO[n];
    for (unsigned i = 0; i < SWD_NODES; i++) { gpio_put(DIO[i], 0); gpio_set_dir(DIO[i], GPIO_OUT); }
}

static swd_err_t dp_write(uint8_t a, uint32_t v) { return xfer(0, 0, a, &v); }

static swd_err_t set_select(unsigned n, uint32_t sel) {
    if (select_cache[n] == sel) return SWD_OK;
    swd_err_t e = dp_write(0x8, sel);
    select_cache[n] = e == SWD_OK ? sel : ~0u;
    return e;
}

swd_err_t swd_connect(unsigned n, uint32_t *dpidr) {
    if (n >= SWD_NODES) return SWD_NOACK;
    pick(n);
    select_cache[n] = ~0u;
    uint32_t id = 0;
    seq_out(dormant_to_swd, sizeof dormant_to_swd * 8);
    line_reset();
    targetsel(RP2350_TARGETSEL);
    swd_err_t e = xfer(0, 1, 0x0, &id);
    if (e != SWD_OK) {                                     /* maybe not multidrop after all: plain line reset */
        line_reset();
        e = xfer(0, 1, 0x0, &id);
    }
    if (e != SWD_OK) return e;
    *dpidr = id;
    if ((e = dp_write(0x0, 0x1Eu)) != SWD_OK) return e;   /* ABORT: clear sticky errors */
    if ((e = set_select(n, 0)) != SWD_OK) return e;
    if ((e = dp_write(0x4, 0x50000000u)) != SWD_OK) return e;   /* CTRL/STAT: debug + system power-up */
    for (int t = 0; t < 100; t++) {
        uint32_t cs = 0;
        if ((e = xfer(0, 1, 0x4, &cs)) != SWD_OK) return e;
        if ((cs & 0xA0000000u) == 0xA0000000u) return SWD_OK;
        sleep_us(100);
    }
    return SWD_TIMEOUT;
}

swd_err_t swd_dp_read(unsigned n, uint8_t a, uint32_t *v) { pick(n); return xfer(0, 1, a & 0xCu, v); }

swd_err_t swd_ap_read(unsigned n, uint32_t addr, uint32_t *v) {
    pick(n);
    swd_err_t e = set_select(n, addr & ~0xFu);
    if (e != SWD_OK) return e;
    uint32_t dummy;
    if ((e = xfer(1, 1, addr & 0xCu, &dummy)) != SWD_OK) return e;   /* posted: the value comes from RDBUFF */
    return xfer(0, 1, 0xC, v);
}

swd_err_t swd_ap_write(unsigned n, uint32_t addr, uint32_t v) {
    pick(n);
    swd_err_t e = set_select(n, addr & ~0xFu);
    if (e != SWD_OK) return e;
    return xfer(1, 0, addr & 0xCu, &v);
}

swd_err_t swd_mem_read_ap(unsigned n, uint32_t ap, uint32_t addr, uint32_t *v) {
    swd_err_t e;
    if ((e = swd_ap_write(n, ap + 0xD00u, CSW_WORD)) != SWD_OK) return e;
    if ((e = swd_ap_write(n, ap + 0xD04u, addr)) != SWD_OK) return e;
    return swd_ap_read(n, ap + 0xD0Cu, v);
}

swd_err_t swd_mem_write_ap(unsigned n, uint32_t ap, uint32_t addr, uint32_t v) {
    swd_err_t e;
    if ((e = swd_ap_write(n, ap + 0xD00u, CSW_WORD)) != SWD_OK) return e;
    if ((e = swd_ap_write(n, ap + 0xD04u, addr)) != SWD_OK) return e;
    if ((e = swd_ap_write(n, ap + 0xD0Cu, v)) != SWD_OK) return e;
    uint32_t cs;
    return xfer(0, 1, 0x4, &cs);
}

swd_err_t swd_mem_write_block(unsigned n, uint32_t addr, const uint32_t *w, uint32_t count) {
    swd_err_t e;
    if ((e = swd_ap_write(n, SWD_CORE0_AP + 0xD00u, CSW_WORD | 0x10u)) != SWD_OK) return e;   /* auto-increment */
    for (uint32_t i = 0; i < count; i++) {
        uint32_t a = addr + 4u * i;
        if (i == 0 || (a & 0x3FFu) == 0)                                 /* TAR wraps within 1 KiB: reload */
            if ((e = swd_ap_write(n, SWD_CORE0_AP + 0xD04u, a)) != SWD_OK) return e;
        if ((e = swd_ap_write(n, SWD_CORE0_AP + 0xD0Cu, w[i])) != SWD_OK) return e;
        if ((i & 255u) == 255u) swd_idle();
    }
    uint32_t cs;
    e = xfer(0, 1, 0x4, &cs);
    swd_ap_write(n, SWD_CORE0_AP + 0xD00u, CSW_WORD);
    return e;
}

#define DHCSR 0xE000EDF0u
#define DCRSR 0xE000EDF4u
#define DCRDR 0xE000EDF8u
static swd_err_t reg_wait(unsigned n) {
    for (int t = 0; t < 100; t++) {
        uint32_t d;
        swd_err_t e = swd_mem_read(n, DHCSR, &d);
        if (e != SWD_OK) return e;
        if (d & (1u << 16)) return SWD_OK;                               /* S_REGRDY */
    }
    return SWD_TIMEOUT;
}
swd_err_t swd_reg_write(unsigned n, uint8_t reg, uint32_t v) {
    swd_err_t e;
    if ((e = swd_mem_write(n, DCRDR, v)) != SWD_OK) return e;
    if ((e = swd_mem_write(n, DCRSR, (1u << 16) | reg)) != SWD_OK) return e;
    return reg_wait(n);
}
swd_err_t swd_reg_read(unsigned n, uint8_t reg, uint32_t *v) {
    swd_err_t e;
    if ((e = swd_mem_write(n, DCRSR, reg)) != SWD_OK) return e;
    if ((e = reg_wait(n)) != SWD_OK) return e;
    return swd_mem_read(n, DCRDR, v);
}

swd_err_t swd_mem_read(unsigned n, uint32_t addr, uint32_t *v) {
    swd_err_t e;
    if ((e = swd_ap_write(n, SWD_CORE0_AP + 0xD00u, CSW_WORD)) != SWD_OK) return e;
    if ((e = swd_ap_write(n, SWD_CORE0_AP + 0xD04u, addr)) != SWD_OK) return e;
    return swd_ap_read(n, SWD_CORE0_AP + 0xD0Cu, v);
}

swd_err_t swd_mem_write(unsigned n, uint32_t addr, uint32_t v) {
    swd_err_t e;
    if ((e = swd_ap_write(n, SWD_CORE0_AP + 0xD00u, CSW_WORD)) != SWD_OK) return e;
    if ((e = swd_ap_write(n, SWD_CORE0_AP + 0xD04u, addr)) != SWD_OK) return e;
    if ((e = swd_ap_write(n, SWD_CORE0_AP + 0xD0Cu, v)) != SWD_OK) return e;
    uint32_t cs;
    return xfer(0, 1, 0x4, &cs);                            /* wait for the write to finish */
}

/* ---------------------------------------------------------------- broadcast */
static uint32_t pins_of(uint8_t set) {
    uint32_t m = 0;
    for (unsigned i = 0; i < SWD_NODES; i++) if (set & (1u << i)) m |= 1u << DIO[i];
    return m;
}
static const uint32_t ALL_DIO = (1u << 22) | (1u << 23) | (1u << 24) | (1u << 25);

static inline void mbit_out(uint32_t pins, uint32_t b) {
    gpio_put_masked(ALL_DIO, (b & 1u) ? pins : 0);
    gpio_put(PIN_SWCLK, 0); dly();
    gpio_put(PIN_SWCLK, 1); dly();
}
static inline uint32_t mbit_in(void) {
    gpio_put(PIN_SWCLK, 0); dly();
    uint32_t v = gpio_get_all();
    gpio_put(PIN_SWCLK, 1); dly();
    return v;
}

/* one write transfer to every node in set; *ok and *wait get the nodes that answered so */
static void bcast_once(uint8_t set, uint32_t apndp, uint32_t a, uint32_t v, uint8_t *ok, uint8_t *wait) {
    uint32_t pins = pins_of(set);
    gpio_put_masked(ALL_DIO, 0);
    gpio_set_dir_out_masked(ALL_DIO);
    uint8_t h = header(apndp, 0, a);
    for (int i = 0; i < 8; i++) mbit_out(pins, h >> i);
    gpio_set_dir_in_masked(pins);
    mbit_in();                                              /* turnaround */
    uint32_t s0 = mbit_in(), s1 = mbit_in(), s2 = mbit_in();
    mbit_in();                                              /* turnaround (every answer is followed by one) */
    gpio_put_masked(ALL_DIO, 0);
    gpio_set_dir_out_masked(ALL_DIO);
    *ok = 0; *wait = 0;
    for (unsigned i = 0; i < SWD_NODES; i++) {
        if (!(set & (1u << i))) continue;
        uint32_t m = 1u << DIO[i];
        uint32_t ack = ((s0 & m) ? 1u : 0u) | ((s1 & m) ? 2u : 0u) | ((s2 & m) ? 4u : 0u);
        if (ack == 1u) *ok |= (uint8_t)(1u << i);
        else if (ack == 2u) *wait |= (uint8_t)(1u << i);
    }
    uint32_t okpins = pins_of(*ok), par = 0;                /* data only to the nodes that said OK; idle to the rest */
    for (int i = 0; i < 32; i++) { mbit_out(okpins, v >> i); par ^= (v >> i) & 1u; }
    mbit_out(okpins, par);
    for (int i = 0; i < 8; i++) mbit_out(0, 0);
}

static uint8_t bcast(uint8_t set, uint32_t apndp, uint32_t a, uint32_t v) {
    uint8_t done = 0, pending = set;
    for (int t = 0; t < 200 && pending; t++) {
        uint8_t ok, wait;
        bcast_once(pending, apndp, a, v, &ok, &wait);
        done |= ok;
        pending = wait;
    }
    for (unsigned i = 0; i < SWD_NODES; i++) select_cache[i] = ~0u;
    return done;
}

static uint8_t bcast_ap(uint8_t set, uint32_t addr, uint32_t v) {
    set = bcast(set, 0, 0x8, addr & ~0xFu);                /* SELECT */
    return bcast(set, 1, addr & 0xCu, v);
}

uint8_t swd_bcast_mem_write(uint8_t set, uint32_t addr, uint32_t v) {
    set = bcast_ap(set, SWD_CORE0_AP + 0xD00u, CSW_WORD);
    set = bcast(set, 1, 0x4, addr);                         /* TAR (SELECT already on the CSW bank) */
    set = bcast(set, 1, 0xC, v);                            /* DRW */
    return set;
}

uint8_t swd_bcast_mem_write_block(uint8_t set, uint32_t addr, const uint32_t *w, uint32_t count) {
    set = bcast_ap(set, SWD_CORE0_AP + 0xD00u, CSW_WORD | 0x10u);   /* auto-increment */
    for (uint32_t i = 0; i < count && set; i++) {
        uint32_t a = addr + 4u * i;
        if (i == 0 || (a & 0x3FFu) == 0) set = bcast(set, 1, 0x4, a);   /* TAR */
        set = bcast(set, 1, 0xC, w[i]);                     /* DRW */
        if ((i & 255u) == 255u) swd_idle();
    }
    return bcast(set, 1, 0x0, CSW_WORD);                    /* CSW back to single */
}

uint8_t swd_bcast_reg_write(uint8_t set, uint8_t reg, uint32_t v) {
    set = swd_bcast_mem_write(set, 0xE000EDF8u, v);         /* DCRDR */
    set = swd_bcast_mem_write(set, 0xE000EDF4u, (1u << 16) | reg);   /* DCRSR: write */
    uint8_t ready = 0;
    for (unsigned i = 0; i < SWD_NODES; i++)                /* S_REGRDY, per node */
        if ((set & (1u << i)) && reg_wait(i) == SWD_OK) ready |= (uint8_t)(1u << i);
    return ready;
}

/* ---------------------------------------------------------------- raw (CMSIS-DAP) */
void swd_raw_pick(unsigned n) {
    pick(n);
    for (unsigned i = 0; i < SWD_NODES; i++) select_cache[i] = ~0u;
}
uint32_t swd_raw_xfer(uint32_t apndp, uint32_t rnw, uint32_t a, uint32_t *data) {
    uint32_t v = data ? *data : 0;
    swd_err_t e = xfer_once(apndp, rnw, a, &v);
    if (data && rnw && e == SWD_OK) *data = v;
    return e == SWD_OK ? 1u : e == SWD_WAIT ? 2u : e == SWD_FAULT ? 4u : e == SWD_PARITY ? 8u : 7u;
}
void swd_raw_seq_out(const uint8_t *bits, unsigned n) { drive(); seq_out(bits, n); }
void swd_raw_seq_in(uint8_t *bits, unsigned n) {
    release();
    for (unsigned i = 0; i < n; i++) {
        if (!(i % 8)) bits[i / 8] = 0;
        if (bit_in()) bits[i / 8] |= (uint8_t)(1u << (i % 8));
    }
    drive();
}
void swd_raw_targetsel(uint32_t v) { targetsel(v); }
uint32_t swd_raw_pins(void) { return (gpio_get(PIN_SWCLK) ? 1u : 0u) | (gpio_get(dio) ? 2u : 0u); }

const char *swd_err_str(swd_err_t e) {
    static const char *s[] = { "ok", "wait", "FAULT", "no answer", "parity error", "timeout (WAIT)" };
    return (unsigned)e < 6 ? s[e] : "?";
}
