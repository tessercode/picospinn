/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The tile controller's display (docs/21-controller-display.md): an Adafruit #938, a 128x64 SSD1306,
 * on I2C1 (STEMMA QT: SDA GPIO2, SCL GPIO3; the Feather's pull-ups) at 0x3D (0x3C with its jumper changed).
 *
 * It must never change a run: the main loop also steps the cart-pole and the worlds, every 1 ms.
 *   - A frame goes out by DMA into I2C1's FIFO, one transfer: a few commands (on, contrast, the window),
 *     then the 1,024 bytes; about 23 ms on the bus at 400 kHz, with nothing waiting on it.
 *   - A frame is drawn in one go between the loop's other work, never inside env_step: a few tens of
 *     microseconds (!oled says the longest).
 *   - About 20 frames a second while something moves, 2 when nothing does.
 * Screens: a cart-pole (the cart and pole to scale, the step, the time balanced), another world, the run
 * (each node's state from its PS_FR_STATS frames), or the tile while nothing runs, dimmed.
 */
#include "oled.h"
#include "oled_font.h"
#include "env.h"
#include "standalone.h"
#include "picospinn/cartpole.h"
#include "picospinn/nodestats.h"
#include "picospinn/world.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/time.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define OLED_I2C   i2c1
#define OLED_SDA   2u
#define OLED_SCL   3u
#define OLED_HZ    400000u
#define W          128
#define H          64
#define BRIGHT     0xCFu                     /* contrast while a run goes */
#define DIM        0x01u                     /* ... and while nothing runs */
#define MOVING_US  50000u                    /* a frame every 50 ms while something moves */
#define STILL_US   500000u                   /* ... every 500 ms otherwise */
#define LINGER_US  5000000u                  /* a world's screen stays up this long after it ends */
#define STATS_MS   3000u                     /* a node's stats this old: it no longer counts as running */

static uint8_t addr;                         /* 0: no display */
static bool off, test;                       /* !oled off; !oled test (until the next !oled) */
static uint8_t fb[W * H / 8];                /* the frame: byte (page, x) holds rows page*8 .. +7, bit 0 on top */
static uint32_t tx[16 + 1 + W * H / 8];      /* commands and frame as I2C1 takes them (data | STOP) */
static int dma_ch = -1;
static uint32_t frames, aborts, draw_max_us, draw_last_us;
static uint64_t next_us, world_seen_us;
static uint8_t last_type;

/* nodes, from their PS_FR_STATS frames */
static ps_node_stats_t ns[4];
static uint32_t ns_ms[4], ns_rate[4], ns_prev_spikes[4], ns_prev_ms[4];
static bool ns_have[4];

static uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

/* ---------------------------------------------------------------- drawing */

static void pixel(int x, int y) {
    if (x >= 0 && x < W && y >= 0 && y < H) fb[(y >> 3) * W + x] |= (uint8_t)(1u << (y & 7));
}
static void line(int x0, int y0, int x1, int y1) {
    int dx = x1 > x0 ? x1 - x0 : x0 - x1, sx = x0 < x1 ? 1 : -1;
    int dy = y1 > y0 ? y0 - y1 : y1 - y0, sy = y0 < y1 ? 1 : -1, e = dx + dy;
    for (;;) {
        pixel(x0, y0);
        if (x0 == x1 && y0 == y1) return;
        int e2 = 2 * e;
        if (e2 >= dy) { e += dy; x0 += sx; }
        if (e2 <= dx) { e += dx; y0 += sy; }
    }
}
static void box(int x0, int y0, int x1, int y1, bool fill) {
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++)
            if (fill || y == y0 || y == y1 || x == x0 || x == x1) pixel(x, y);
}
/* text at pixel (x, y), 6 pixels a character */
static void text(int x, int y, const char *fmt, ...) {
    char s[24];
    va_list ap; va_start(ap, fmt); vsnprintf(s, sizeof s, fmt, ap); va_end(ap);
    if (y < 0 || y > H - 7) return;
    const int page = y >> 3, sh = y & 7;
    for (const char *c = s; *c && x <= W - 5; c++, x += 6) {      /* a column at a time, into one page or two */
        if (*c < 32 || *c > 126) continue;
        const uint8_t *g = oled_font[*c - 32];
        for (int k = 0; k < 5; k++) {
            fb[page * W + x + k] |= (uint8_t)(g[k] << sh);
            if (sh > 0 && page + 1 < H / 8) fb[(page + 1) * W + x + k] |= (uint8_t)(g[k] >> (8 - sh));
        }
    }
}

/* ---------------------------------------------------------------- screens */

/* The cart and pole to scale: the track's 4.8 m across 120 pixels (25 a metre), the pole 1 m. */
static void cartpole(const env_view_t *v) {
    const int track_y = 40, scale = 25;
    line(4, track_y, 124, track_y);
    line(4, track_y - 3, 4, track_y); line(124, track_y - 3, 124, track_y);      /* the ends, at +-2.4 m */
    const float x = (float)v->st[PS_CP_X] / (float)PS_CP_ONE, th = (float)v->st[PS_CP_TH] / (float)PS_CP_ONE;
    const int cx = 64 + (int)lroundf(x * (float)scale);
    box(cx - 6, track_y - 6, cx + 6, track_y - 1, true);
    const int px = cx + (int)lroundf(sinf(th) * (float)scale), py = (track_y - 6) - (int)lroundf(cosf(th) * (float)scale);
    line(cx, track_y - 6, px, py);
    if (v->episodes) text(0, 0, "ep %lu", (unsigned long)v->episode);
    text(0, 48, "step %lu", (unsigned long)v->steps);
    if (v->failed_at) { text(0, 56, "FELL at step %lu", (unsigned long)v->failed_at); return; }
    if (v->episodes && v->steps < v->ep_start) { text(0, 56, "resting"); return; }   /* between episodes: ep_start is ahead */
    const uint32_t balanced = v->episodes ? v->steps - v->ep_start : v->steps;
    text(0, 56, "balanced %lu.%lu s", (unsigned long)(balanced / 1000u), (unsigned long)(balanced / 100u % 10u));
}

/* Q16.16 in -1..1 (or 0..1) to a pixel across n */
static int to_px(int32_t q, int32_t lo, int n) { return (int)(((int64_t)(q - lo) * (n - 1)) / (65536 * (lo < 0 ? 2 : 1))); }

static void world(const env_view_t *v) {
    switch (v->type) {
    case PS_WORLD_ARENA: {                       /* the square on the left: the bug, its light, the poison */
        box(0, 0, 63, 63, false);
        const int bx = 1 + to_px(v->st[0], -65536, 62), by = 62 - to_px(v->st[1], -65536, 62);
        const float a = (float)(uint32_t)v->st[2] * (6.2831853f / 4294967296.0f);
        box(bx - 1, by - 1, bx + 1, by + 1, true);
        line(bx, by, bx + (int)lroundf(4.0f * cosf(a)), by - (int)lroundf(4.0f * sinf(a)));
        const int lx = 1 + to_px(v->st[3], -65536, 62), ly = 62 - to_px(v->st[4], -65536, 62);
        line(lx - 2, ly, lx + 2, ly); line(lx, ly - 2, lx, ly + 2);
        if ((v->p[5] >> 24) & 1u) {                  /* there is poison (worlds.c's own test) */
            const int qx = 1 + to_px(v->st[5], -65536, 62), qy = 62 - to_px(v->st[6], -65536, 62);
            line(qx - 2, qy - 2, qx + 2, qy + 2); line(qx - 2, qy + 2, qx + 2, qy - 2);
        }
        text(68, 0, "arena"); break;
    }
    case PS_WORLD_PADDLE: {                      /* the strip on the left: the ball falling, the paddle on the floor */
        box(0, 0, 63, 63, false);
        const int bx = 1 + to_px(v->st[0], 0, 62), by = 62 - to_px(v->st[1], 0, 62);
        box(bx - 1, by - 1, bx + 1, by + 1, true);
        const int px = 1 + to_px(v->st[2], 0, 62), hw = (int)(((int64_t)v->p[3] * 61) / 65536);
        box(px - hw, 60, px + hw, 61, true);
        text(68, 0, "paddle"); break;
    }
    case PS_WORLD_PATTERNS:
        text(0, 0, "patterns");
        text(0, 16, "showing %ld", (long)v->st[0]);
        text(0, 26, "picture %ld", (long)v->st[1]);
        text(0, 36, "label %ld", (long)v->st[2]);
        break;
    default:
        text(0, 0, "world %u", v->type);
        break;
    }
    const int tx0 = v->type == PS_WORLD_PATTERNS ? 0 : 68;
    text(tx0, 48, "step %lu", (unsigned long)v->steps);
    if (v->episodes) text(tx0, 56, "ep%lu %lu/%lu", (unsigned long)v->episode, (unsigned long)v->n_good, (unsigned long)v->n_bad);
}

static bool node_running(unsigned i, uint32_t ms) {
    return ns_have[i] && ms - ns_ms[i] < STATS_MS && (ns[i].state == PS_NS_RUNNING || ns[i].state == PS_NS_ARMED);
}

/* The run: its experiment and step, and a line a node: state, spikes a second, longest step, overruns. */
static void run_status(uint32_t ms) {
    uint32_t id = 0, step = 0;
    for (unsigned i = 0; i < 4; i++) if (node_running(i, ms)) { id = ns[i].exp_id; if (ns[i].steps > step) step = ns[i].steps; }
    text(0, 0, "exp %lu", (unsigned long)id);
    text(0, 9, "step %lu", (unsigned long)step);
    static const char *const where[4] = { "00", "10", "01", "11" };
    for (unsigned i = 0; i < 4; i++) {
        const int y = 24 + 10 * (int)i;
        if (!ns_have[i] || ms - ns_ms[i] >= STATS_MS) { text(0, y, "%s --", where[i]); continue; }
        const char st = ns[i].state == PS_NS_RUNNING ? 'R' : ns[i].state == PS_NS_ARMED ? 'A' : ns[i].state == PS_NS_LOADED ? 'L' : '-';
        text(0, y, "%s %c %5lu/s %4luus%s", where[i], st, (unsigned long)ns_rate[i], (unsigned long)ns[i].busy_max,
             ns[i].overruns ? "!" : "");
    }
}

/* The tile while nothing runs. */
static uint32_t heard_prev[4], heard_ms[4];
static void track_heard(const oled_tile_t *t, uint32_t ms) {     /* every frame, whatever the screen */
    for (unsigned i = 0; i < 4; i++)
        if (t->heard[i] != heard_prev[i]) { heard_prev[i] = t->heard[i]; heard_ms[i] = ms; }
}
static void tile_status(const oled_tile_t *tp, uint32_t ms) {
    const oled_tile_t t = *tp;
    text(0, 0, "PicoSpinn tile");
    text(0, 12, "SYNC %s  host %s", t.sync_on ? "on" : "off", t.host ? "yes" : "no");
    if (t.nodes_off) text(0, 22, "nodes off");
    else {
        char s[5] = "----";
        for (unsigned i = 0; i < 4; i++)
            if (t.heard[i] && ms - heard_ms[i] < 3000u) s[i] = 'o';      /* heard in the last 3 s */
        text(0, 22, "nodes %s", s);
    }
    const char *name, *st; bool autorun;
    sa_view(&name, &autorun, &st);
    if (name[0]) {
        text(0, 36, "%.20s", name);
        text(0, 46, "%s%s", st, autorun ? ", auto" : "");
    } else text(0, 36, "nothing deployed");
}

static void pattern(void) {                      /* every pixel, then a frame and a cross */
    memset(fb, 0xFF, sizeof fb);
    if ((now_ms() / 1000u) & 1u) { memset(fb, 0, sizeof fb); box(0, 0, W - 1, H - 1, false); line(0, 0, W - 1, H - 1); line(0, H - 1, W - 1, 0); }
}

/* ---------------------------------------------------------------- the bus */

static void send(bool on, uint8_t contrast) {
    i2c_hw_t *hw = i2c_get_hw(OLED_I2C);
    const uint8_t cmd[] = { 0x00, on ? 0xAFu : 0xAEu, 0x81u, contrast, 0x21u, 0u, W - 1, 0x22u, 0u, H / 8 - 1 };
    size_t n = 0;
    for (size_t k = 0; k < sizeof cmd; k++) tx[n++] = cmd[k] | (k == sizeof cmd - 1u ? I2C_IC_DATA_CMD_STOP_BITS : 0u);
    tx[n++] = 0x40u;                                 /* the frame: one transaction, the window wraps by itself */
    for (size_t k = 0; k < sizeof fb; k++) tx[n++] = fb[k];
    tx[n - 1] |= I2C_IC_DATA_CMD_STOP_BITS;
    dma_channel_config c = dma_channel_get_default_config((uint)dma_ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_dreq(&c, i2c_get_dreq(OLED_I2C, true));
    dma_channel_configure((uint)dma_ch, &c, &hw->data_cmd, tx, n, true);
    frames++;
}

static bool bus_idle(void) {
    i2c_hw_t *hw = i2c_get_hw(OLED_I2C);
    if (hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS) {    /* not answered: drop the frame, start again later */
        dma_channel_abort((uint)dma_ch);
        (void)hw->clr_tx_abrt;
        aborts++;
    }
    return !dma_channel_is_busy((uint)dma_ch) && (hw->status & I2C_IC_STATUS_TFE_BITS) && !(hw->status & I2C_IC_STATUS_MST_ACTIVITY_BITS);
}

/* ---------------------------------------------------------------- entry points */

void oled_init(void) {
    i2c_init(OLED_I2C, OLED_HZ);
    gpio_set_function(OLED_SDA, GPIO_FUNC_I2C);
    gpio_set_function(OLED_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(OLED_SDA); gpio_pull_up(OLED_SCL);            /* (the Feather has its own too) */
    static const uint8_t setup[] = {
        0x00, 0xAE,                                            /* commands: display off */
        0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,              /* clock, 64 rows, no offset, start line 0 */
        0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8,                    /* charge pump on, horizontal addressing, not mirrored */
        0xDA, 0x12, 0x81, DIM, 0xD9, 0xF1, 0xDB, 0x40,         /* COM pins, contrast, precharge, VCOMH */
        0xA4, 0xA6,                                            /* show the frame, not inverted (on with the first frame) */
    };
    for (unsigned k = 0; k < 2 && !addr; k++) {
        const uint8_t a = k ? 0x3Cu : 0x3Du;
        if (i2c_write_timeout_us(OLED_I2C, a, setup, sizeof setup, false, 20000) == (int)sizeof setup) addr = a;
    }
    if (!addr) return;                                         /* none: the controller has no display */
    dma_ch = dma_claim_unused_channel(false);
    if (dma_ch < 0) addr = 0;
}

void oled_on_stats(unsigned node, const uint8_t *p, size_t n) {
    ps_node_stats_t s;
    if (node >= 4 || !ps_node_stats_decode(p, n, &s)) return;
    const uint32_t ms = now_ms();
    uint32_t spikes = 0;
    for (unsigned k = 0; k < s.npops && k < PS_NS_MAX_POPS; k++) spikes += s.pop[k].spikes;
    if (ns_have[node] && s.session == ns[node].session && spikes >= ns_prev_spikes[node] && ms > ns_prev_ms[node])
        ns_rate[node] = (uint32_t)((uint64_t)(spikes - ns_prev_spikes[node]) * 1000u / (ms - ns_prev_ms[node]));
    else ns_rate[node] = 0;
    ns_prev_spikes[node] = spikes; ns_prev_ms[node] = ms;
    ns[node] = s; ns_ms[node] = ms; ns_have[node] = true;
}

void oled_task(void) {
    if (!addr) return;
    const bool idle = bus_idle();
    const uint64_t now = time_us_64();
    if (!idle || now < next_us) return;
    const uint32_t ms = now_ms(), t0 = time_us_32();
    env_view_t v;
    env_view(&v);
    if (v.active) { world_seen_us = now; last_type = v.type; }
    bool nodes_run = false;
    for (unsigned i = 0; i < 4; i++) nodes_run |= node_running(i, ms);
    /* A world's screen stays a few seconds after it ends; a cart-pole that fell stays until the next run. */
    const bool fell = v.type == PS_WORLD_CARTPOLE && v.failed_at && last_type == v.type && !nodes_run;
    const bool show_world = v.type && v.type != PS_WORLD_TRIALS && (v.active || fell || (last_type == v.type && now - world_seen_us < LINGER_US));
    const bool running = v.active || nodes_run;
    oled_tile_t t;
    oled_tile(&t);
    track_heard(&t, ms);
    memset(fb, 0, sizeof fb);
    if (test) pattern();
    else if (off) {}
    else if (show_world) { if (v.type == PS_WORLD_CARTPOLE) cartpole(&v); else world(&v); }
    else if (running) run_status(ms);
    else tile_status(&t, ms);
    const uint32_t us = time_us_32() - t0;
    if (us > draw_max_us) draw_max_us = us;
    draw_last_us = us;
    const bool just_ended = show_world && now - world_seen_us < LINGER_US;     /* a fall's screen then dims like the rest */
    send(!off || test, (running || just_ended || test) ? BRIGHT : DIM);
    next_us = now + ((show_world && v.active) || test ? MOVING_US : STILL_US);
}

void oled_command(char *args, say_t say) {
    while (*args == ' ') args++;
    if (!strcmp(args, "on")) { off = false; test = false; next_us = 0; }
    else if (!strcmp(args, "off")) { off = true; test = false; next_us = 0; }
    else if (!strcmp(args, "test")) { test = true; next_us = 0; }
    else if (*args) { say("@err oled: [on|off|test]\r\n"); return; }
    else test = false;
    if (!addr) { say("@oled none (no display answered at 0x3D or 0x3C on the STEMMA QT port)\r\n"); return; }
    say("@oled at 0x%02X %s%s | frames %lu, not answered %lu | drawing a frame: longest %lu us since the last !oled, last %lu us\r\n",
        addr, off ? "off" : "on", test ? ", test pattern" : "", (unsigned long)frames, (unsigned long)aborts, (unsigned long)draw_max_us,
        (unsigned long)draw_last_us);
    draw_max_us = 0;
}
