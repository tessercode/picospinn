/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Worlds on the tile controller (docs/08 §6-§7): the cart-pole, trials with a reward, and
 * whatever else picospinn/world.h knows. This file is the schedule and the frames; what a
 * world does is in the core (src/core/world.c), which psim drives in the same way.
 *
 * The host sends the experiment blob here too (!exp), then `!env start S N` with the global
 * step S the nodes start at. From then on, at every SYNC step the controller
 *   - does one step of the world, with the output spikes the nodes reported lat_out steps
 *     earlier (SPK_OUT2 frames), prints the row it gives (`@cp ...`, `@tr ...`) and sends
 *     every node the reward it decides, if any;
 *   - asks the world which neurons of the external populations fire at the next step and
 *     sends them, in SPK_IN2 frames to each node.
 * So hardware and simulation should give the same run to the bit.
 *
 * The controller counts SYNC steps from its own boot; nodes report the global step every 256
 * steps (TICK frames), which gives the offset between the two.
 *
 * A live world (PS_WORLD_LIVE, docs/24) is a real one. Its inputs are the NIB's events,
 * handed in by env_nib_event() as they arrive (from the NIB's UART, or `!nib ev` from the
 * host standing in for it). Each is stamped with the first step whose inputs have not been sent
 * yet, which is two steps after the one it arrived in, and every stamped spike is printed
 * (`@ev T node pop neuron ...`), so psim can replay the run. Its outputs' spikes go to the
 * NIB once a step (NIB_OUT, env_send_nib: docs/25), and are printed when there are any
 * (`@out T channel neuron ...`, T the step the spikes were fired at; nib_out).
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "picospinn/world.h"
#include "picospinn/experiment.h"
#include "picospinn/frame.h"
#include "picospinn/keys.h"
#include "picospinn/net.h"
#include "env.h"

/* The experiment, which a world reads as it runs (its DATA records). On the tile controller it lives
 * in the SWD image buffer, 256 KiB, while no node image is being flashed (ctrl_main.c, docs/17 step
 * 3a): a blob for a tile with PSRAM is up to PS_EXP_MAX_WORDS. Other builds keep it here. */
#if PS_ENV_BLOB_IN_IMG
uint32_t env_blob_cap(void);                      /* the controller's: words it holds ... */
uint32_t *env_blob_take(void);                    /* ... and the memory, taken from whatever had it */
#else
static uint32_t env_blob_cap(void) { return PS_EXP_MAX_WORDS; }
static uint32_t *env_blob_take(void) { static uint32_t b[PS_EXP_MAX_WORDS]; return b; }
#endif
static uint32_t *blob;
static uint32_t blob_words, blob_expect, blob_crc;
static bool blob_ok;
void env_blob_lost(void) { blob_ok = false; blob_expect = 0; }

/* global step = controller step + offset */
static int32_t g_off;
static bool g_known;
static uint32_t g_changes, ticks_seen;

/* the run of a world */
static bool on, armed;
static ps_world_t world;
static uint32_t rewards;
static uint32_t S, N, R_done;
static ps_ext_pop_t ext[PS_EXP_MAX_EXT];
static unsigned next;
static struct { uint32_t r; uint16_t n; bool valid; } cnt[PS_WORLD_MAX_OUT][16];    /* output counts by relative step */
/* A live world's output spikes, as the nodes reported them (SPK_OUT2: the output's number in the top 4 bits, the
 * neuron in the other 12), by relative step and node: kept by node so that what goes to the NIB is in the same
 * order whichever node's frame came first. Eight steps: nib_out reads step R - 2 - lat_out when the nodes' frames
 * up to R - 1 may be in, and a live world's lat_out is 2 or 3 (ps_exp_check). */
#define OUT_STEPS 8u
static struct { uint32_t r; bool valid; uint8_t n[4]; uint16_t pn[4][PS_OUT_SPIKES_NODE]; } outs[OUT_STEPS];
static uint32_t missing, sent_spikes, failed_at;
static uint32_t last_G;
static bool have_last_G;

/* the world's cost to the controller (env.h): this run's, and the window since the last @wt line */
typedef struct { uint32_t steps, max_us, own_max_us, step_max_us, inputs_max_us, print_max_us, over, late, skipped; uint64_t sum_us; } env_time_t;
static env_time_t tm, tw;
static int32_t last_R;                                  /* the last step done (a gap: steps given up) */
__attribute__((weak)) uint32_t env_now_us(void) { return 0; }
__attribute__((weak)) void env_flush(void) {}
__attribute__((weak)) bool env_has_clock(void) { return false; }

static void time_add(env_time_t *t, uint32_t step_us, uint32_t inputs_us, uint32_t print_us, bool late, uint32_t skipped) {
    uint32_t us = step_us + inputs_us + print_us;
    t->steps++; t->sum_us += us;
    if (us > t->max_us) t->max_us = us;
    if (step_us + inputs_us > t->own_max_us) t->own_max_us = step_us + inputs_us;
    if (step_us > t->step_max_us) t->step_max_us = step_us;
    if (inputs_us > t->inputs_max_us) t->inputs_max_us = inputs_us;
    if (print_us > t->print_max_us) t->print_max_us = print_us;
    if (step_us + inputs_us > ENV_STEP_US) t->over++;
    t->late += late; t->skipped += skipped;
}

/* its printing, timed apart: a row waits for room on a port the host does not read fast enough (up to 2 ms). Its
 * buffer, and the timing fields' (tf), are static: the controller's stack is the SDK's 2 KB, and a world's row is
 * printed from deep in its step (env_step, plant_step, this, cprintf, TinyUSB). Inside a print, cprintf's wait pumps
 * the nodes' channels, so env_on_tick and env_on_spk_out can run (counters only), and so can env_stop (a "!stop" typed
 * on node 0's console, ctrl_main.c host_to_root): it prints through cprintf, not this, and rewrites tf (say_time),
 * which no print is still reading by then (a line is formatted into cprintf's own buffer before it waits). env_step
 * looks at `on` again after each print that could have stopped it. */
static say_t real_say;
static uint32_t print_us;
static char tf[224];
static void timed_say(const char *fmt, ...) {
    static char buf[256];
    va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    uint32_t a = env_now_us();
    real_say("%s", buf);
    print_us += env_now_us() - a;
}

/* " world_us MEAN world_max MAX world_own_max W world_step_max S world_inputs_max I world_print_max P over O late L
 * skipped K kind T" (a field each: records::field; own: its step and inputs together, no printing; kind: PS_WORLD_*),
 * or nothing without a clock; in tf */
static const char *time_fields(const env_time_t *t) {
    if (!env_has_clock() || !t->steps) { tf[0] = 0; return tf; }
    snprintf(tf, sizeof tf, " world_us %lu world_max %lu world_own_max %lu world_step_max %lu world_inputs_max %lu world_print_max %lu"
             " over %lu late %lu skipped %lu kind %u", (unsigned long)(t->sum_us / t->steps), (unsigned long)t->max_us,
             (unsigned long)t->own_max_us, (unsigned long)t->step_max_us, (unsigned long)t->inputs_max_us,
             (unsigned long)t->print_max_us, (unsigned long)t->over, (unsigned long)t->late, (unsigned long)t->skipped,
             (unsigned)world.type);
    return tf;
}

/* a live world's events: (channel, neuron) as they arrived, waiting for the next SPK_IN2 frames */
#define NIB_MAX 2048u               /* (32 full steps' worth; 3 bytes each: the controller's RAM is nearly full too) */
static struct __attribute__((packed)) { uint8_t ch; uint16_t neuron; } nib_q[NIB_MAX];
static uint32_t nib_head, nib_tail;               /* free-running; an entry lives at [k % NIB_MAX] */
static uint32_t nib_events, nib_dropped, nib_unknown, nib_lost, nib_outs, nib_out_spikes, nib_out_dropped;
/* the spikes put in in one step at most (what is over waits a step): well under what a node's router takes in a
 * step, and all of a node's in one SPK_IN2 frame */
#define NIB_STEP_MAX 64u
_Static_assert(4u + 3u * (NIB_STEP_MAX + PS_EXP_MAX_EXT) <= PS_FR_MAX, "a step's NIB spikes fit one frame");
static struct { uint8_t node, pop; uint16_t i; } nib_in[NIB_STEP_MAX + PS_EXP_MAX_EXT];
/* a step's output spikes to the NIB: in one OUT message (docs/25 §4.3), as many as the link carries in a step
 * (env.h); a step that has more, or whose nodes left some out, sends fewer still, to leave room for its COUNTS */
#define NIB_OUT_MAX ENV_NIB_OUT_MAX
_Static_assert(5u + 3u * NIB_OUT_MAX <= PS_FR_MAX, "a step's output spikes fit one message");
_Static_assert(ENV_NIB_OUT_BYTES(0) + ENV_NIB_COUNTS_BYTES(PS_WORLD_MAX_OUT) <= ENV_NIB_STEP_BYTES, "a step's COUNTS of every output fits a step of the link");
static say_t say_live;

static bool live(void) { return world.type == PS_WORLD_LIVE; }

/* The NIB on the link, as its HELLO said (docs/25 §4.1), and the count of its EV messages */
static struct { bool known, seq_known; uint8_t version, level, n_in, n_out, seq; uint16_t kind, fw; } board;
static uint32_t nib_ev_msgs, nib_ev_lost, nib_ev_ignored, nib_faults;
/* RUN, to a NIB that has said HELLO. A run that begins with none known asks who is there: a NIB that was welcomed
 * before the controller restarted is waiting for a RUN that would never come, and answers WHO with HELLO. */
static void nib_run(bool run) {
    const uint8_t f[1] = { run ? 1u : 0u };
    if (board.known && board.version) env_send_nib(PS_FR_NIB_RUN, f, 1);
    else if (run && !board.known) env_send_nib(PS_FR_NIB_WHO, 0, 0);
}
void env_nib_forget(void) { memset(&board, 0, sizeof board); }

void env_nib_message(uint8_t type, const uint8_t *p, size_t n, say_t say) {
    if (type == PS_FR_NIB_HELLO && n >= 12) {
        /* The version both speak is the lower of the two; 0 (in WELCOME): none, and the NIB stops. */
        const uint8_t version = p[0] < ENV_NIB_VERSION ? p[0] : ENV_NIB_VERSION;
        board.known = true; board.seq_known = false; board.version = version; board.level = p[1];
        board.kind = (uint16_t)(p[2] | p[3] << 8); board.fw = (uint16_t)(p[4] | p[5] << 8);
        board.n_in = p[10]; board.n_out = p[11];
        const uint32_t step_us = ENV_STEP_US;
        const uint8_t w[14] = { version, ENV_NIB_KIND_TILE, (uint8_t)step_us, (uint8_t)(step_us >> 8), (uint8_t)(step_us >> 16), (uint8_t)(step_us >> 24),
                                (uint8_t)NIB_STEP_MAX, 0, (uint8_t)NIB_OUT_MAX, 0, 1, 0, (uint8_t)ENV_NIB_WATCHDOG_MS, 0 };
        env_send_nib(PS_FR_NIB_WELCOME, w, sizeof w);
        say("@nib hello version %u level %u kind %u fw %u in %u out %u\r\n", p[0], board.level, board.kind, board.fw, board.n_in, board.n_out);
        if (on && live()) nib_run(true);               /* (it came, or came back, in the middle of a run) */
    } else if (type == PS_FR_NIB_EV && n >= 1) {
        if (!board.known || !board.version) { nib_ev_ignored++; return; }   /* (not welcomed: its events do not go in) */
        nib_ev_msgs++;
        if (board.seq_known) nib_ev_lost += (uint8_t)(p[0] - board.seq - 1u);
        board.seq = p[0]; board.seq_known = true;
        for (size_t i = 1; i + 2 < n; i += 3) env_nib_event(p[i], (uint16_t)(p[i + 1] | p[i + 2] << 8));
    } else if (type == PS_FR_NIB_FAULT && n >= 2) {
        nib_faults++;
        say("@nibf %lu %u %u\r\n", (unsigned long)R_done, p[0], p[1]);
    } else if (type == PS_FR_NIB_STATE) {
        char line[96]; int ll = snprintf(line, sizeof line, "@nibst %lu", (unsigned long)R_done);
        for (size_t i = 0; i + 3 < n && i < 24; i += 4)
            ll += snprintf(line + ll, sizeof line - (size_t)ll, " %ld", (long)(int32_t)((uint32_t)p[i] | (uint32_t)p[i + 1] << 8 | (uint32_t)p[i + 2] << 16 | (uint32_t)p[i + 3] << 24));
        say("%s\r\n", line);
    }
}

void env_nib_event(uint8_t channel, uint16_t neuron) {
    if (!on && !armed) return;
    if (nib_tail - nib_head >= NIB_MAX) { nib_dropped++; return; }
    nib_q[nib_tail % NIB_MAX].ch = channel; nib_q[nib_tail % NIB_MAX].neuron = neuron;
    nib_tail++;
}

void env_nib_command(char *args, say_t say) {
    char *cmd = strtok(args, " ");
    if (cmd && !strcmp(cmd, "who")) {                 /* ask the NIB to stop and say HELLO again (docs/25 §4.1) */
        board.known = false;
        say(env_send_nib(PS_FR_NIB_WHO, 0, 0) ? "@nib who sent\r\n" : "@err nib who: no link\r\n");
        return;
    }
    if (!cmd || strcmp(cmd, "ev")) { say("@err nib: ev CHANNEL NEURON [CHANNEL NEURON ...] | who\r\n"); return; }
    if (!(on || armed) || !live()) { say("@err nib ev: no live world running (!env start)\r\n"); return; }
    for (char *c = strtok(0, " "), *n; c; c = strtok(0, " ")) {
        if (!(n = strtok(0, " "))) { say("@err nib ev: a channel with no neuron (%s)\r\n", c); return; }
        char *ce, *ne;
        unsigned long cv = strtoul(c, &ce, 0), nv = strtoul(n, &ne, 0);
        if (ce == c || *ce || ne == n || *ne || cv > 255u || nv > 65535u) { nib_unknown++; continue; }   /* (no such channel or neuron) */
        env_nib_event((uint8_t)cv, (uint16_t)nv);
    }
}

uint32_t env_crc32(const uint8_t *p, uint32_t n) {
    uint32_t c = 0xFFFFFFFFu;
    while (n--) { c ^= *p++; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); }
    return ~c;
}

static int hexval(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }

void env_exp_command(char *args, say_t say) {
    char *cmd = strtok(args, " ");
    if (!cmd) { say("@err exp: begin WORDS CRC | d OFFSET HEXBYTES | end\r\n"); return; }
    if (!strcmp(cmd, "begin")) {
        char *a = strtok(0, " "), *b = strtok(0, " ");
        uint32_t want = a ? (uint32_t)strtoul(a, 0, 0) : 0, cap = env_blob_cap();
        /* (checked before the memory is taken, which loses whatever was in it) */
        if (!b || !want || want > cap) { say("@err exp begin WORDS CRC (at most %lu words)\r\n", (unsigned long)cap); blob_expect = 0; return; }
        if (env_active()) { say("@err exp: not while its world is running (!stop)\r\n"); blob_expect = 0; return; }
        blob = env_blob_take();
        blob_expect = want;
        memset(blob, 0, blob_expect * 4u); blob_ok = false; blob_words = 0;
        blob_crc = (uint32_t)strtoul(b, 0, 16);
        say("@exp ready %lu\r\n", (unsigned long)blob_expect);
    } else if (!strcmp(cmd, "d")) {
        char *a = strtok(0, " "), *h = strtok(0, " ");
        if (!a || !h || !blob_expect) { say("@err exp d\r\n"); return; }
        uint32_t off = (uint32_t)strtoul(a, 0, 16), n = (uint32_t)strlen(h) / 2;
        uint8_t *bytes = (uint8_t *)blob;
        if (off + n > blob_expect * 4u) { say("@err exp d: past the end\r\n"); return; }
        for (uint32_t i = 0; i < n; i++) {
            int hi = hexval(h[2 * i]), lo = hexval(h[2 * i + 1]);
            if (hi < 0 || lo < 0) { say("@err exp d: bad hex\r\n"); return; }
            bytes[off + i] = (uint8_t)(hi << 4 | lo);
        }
    } else if (!strcmp(cmd, "end")) {
        if (!blob_expect) { say("@err exp end: nothing begun (or the memory was taken back)\r\n"); return; }
        uint32_t want = blob_crc, crc = env_crc32((const uint8_t *)blob, blob_expect * 4u);
        blob_words = blob_expect;
        if (crc != want) { say("@err exp: crc %08lx, expected %08lx\r\n", (unsigned long)crc, (unsigned long)want); return; }
        ps_exp_status_t st = ps_exp_check(blob, blob_words);
        if (st != PS_EXP_OK) { say("@err exp: %s\r\n", ps_exp_status_str(st)); return; }
        blob_ok = true;
        next = ps_exp_ext_pops(blob, ext, PS_EXP_MAX_EXT);
        const char *name = ps_world_init(&world, blob) ? ps_world_name(world.type) : ps_exp_env(blob) || ps_exp_world(blob, 0) ? "unknown" : "none";
        say("@exp ok id %lu, %u external populations, environment %s\r\n", (unsigned long)ps_exp_id(blob), next, name);
    } else say("@err exp: begin | d | end\r\n");
}

bool env_load_blob(const uint32_t *w, uint32_t n) {
    if (n > env_blob_cap() || ps_exp_check(w, n) != PS_EXP_OK) return false;
    blob = env_blob_take();
    if (w != blob) memcpy(blob, w, n * 4u);
    blob_words = n; blob_ok = true;
    next = ps_exp_ext_pops(blob, ext, PS_EXP_MAX_EXT);
    return true;
}

void env_start_command(char *args, say_t say) {
    const bool was_live = on && live();                /* (a run this one replaces: its NIB is told it is over) */
    char *a = strtok(args, " "), *b = strtok(0, " ");
    if (!a) { say("@err env start S [STEPS]\r\n"); return; }
    if (!blob_ok || !ps_world_init(&world, blob)) { say("@err env: no experiment with an environment loaded (!exp)\r\n"); return; }
    if (!g_known) { say("@err env: global step not known yet (no TICK from the nodes)\r\n"); return; }
    S = (uint32_t)strtoul(a, 0, 0); N = b ? (uint32_t)strtoul(b, 0, 0) : 60000u;
    memset(cnt, 0, sizeof cnt);
    memset(&tm, 0, sizeof tm); memset(&tw, 0, sizeof tw);
    missing = sent_spikes = 0; failed_at = 0; R_done = 0; rewards = 0;
    nib_head = nib_tail = 0; nib_events = nib_dropped = nib_unknown = nib_lost = nib_outs = nib_out_spikes = nib_out_dropped = 0;
    nib_ev_msgs = nib_ev_lost = nib_ev_ignored = nib_faults = 0;
    memset(outs, 0, sizeof outs);
    if (was_live) nib_run(false);
    armed = true; on = false;
    uint32_t G = env_controller_step() + (uint32_t)g_off;
    say("@env armed: start at global step %lu (now %lu), %lu steps, scheme %u, latencies %u/%u\r\n", (unsigned long)S,
        (unsigned long)G, (unsigned long)N, world.scheme, world.lat_in, world.lat_out);
}

static void say_nothing(const char *fmt, ...) { (void)fmt; }
bool env_start(uint32_t start, uint32_t n) {
    char args[32];
    snprintf(args, sizeof args, "%lu %lu", (unsigned long)start, (unsigned long)n);
    if (on && live()) nib_run(false);
    armed = on = false;
    env_start_command(args, say_nothing);
    return armed;
}
bool env_active(void) { return on || armed; }
uint32_t env_world_id(void) {
    ps_world_t w;
    return blob_ok && ps_world_init(&w, blob) ? ps_exp_id(blob) : 0u;
}
void env_result(uint32_t *steps, bool *failed, int32_t *x, int32_t *theta) {
    *steps = R_done; *failed = failed_at != 0;
    *x = world.type == PS_WORLD_CARTPOLE ? world.st[PS_CP_X] : 0; *theta = world.type == PS_WORLD_CARTPOLE ? world.st[PS_CP_TH] : 0;
}

void env_view(env_view_t *v) {
    v->active = on || armed; v->type = world.type; v->steps = R_done; v->failed_at = failed_at;
    for (unsigned k = 0; k < 8u; k++) { v->st[k] = world.st[k]; v->p[k] = world.p[k]; }
    v->episodes = world.episodes; v->episode = world.episode; v->ep_start = world.ep_start;
    v->n_good = world.n_good; v->n_bad = world.n_bad;
}

/* the world's time, on a line of its own just before its end line (`@cp time ...`: together they could pass
 * cprintf's 255 characters) */
static void say_time(say_t say) {
    if (env_has_clock() && tm.steps) say("@%s time%s\r\n", ps_world_tag(world.type), time_fields(&tm));
}

void env_stop(say_t say) {
    if (on || armed) {
        say_time(say);
        say("@%s end %lu stopped missing %lu\r\n", ps_world_tag(world.type), (unsigned long)R_done, (unsigned long)missing);
    }
    if (on && live()) nib_run(false);
    on = armed = false;
}

void env_on_tick(unsigned node, const uint8_t *p, size_t n, uint32_t ctrl_step, uint32_t us_since_wrap) {
    (void)node;
    if (n < 6) return;
    uint32_t g = (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
    uint32_t d = (uint32_t)p[4] | (uint32_t)p[5] << 8;
    uint32_t c = ctrl_step;
    if (us_since_wrap < d) c -= 1u;                    /* a SYNC edge came between the node's and now */
    int32_t off = (int32_t)(g - c);
    ticks_seen++;
    /* A TICK handled late (the controller busy for over a step) looks one step off. So a new
     * offset needs two TICKs in a row that agree on it; the first one sets it. */
    static int32_t cand; static unsigned cand_n;
    if (!g_known) { g_off = off; g_known = true; cand_n = 0; return; }
    if (off == g_off) { cand_n = 0; return; }
    if (cand_n && off == cand) cand_n++; else { cand = off; cand_n = 1; }
    if (cand_n >= 2) { g_off = off; g_changes++; cand_n = 0; }
}

void env_on_spk_out(unsigned node, const uint8_t *p, size_t n) {
    (void)node;
    if (!on && !armed) return;
    if (n < 5 || n < 5u + 3u * p[4]) return;
    uint32_t g = (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
    uint32_t r = g - S;
    if ((int32_t)r < 0) return;
    size_t i = 5;
    for (unsigned k = 0; k < p[4]; k++, i += 3) {
        uint8_t side = p[i] % PS_WORLD_MAX_OUT;
        cnt[side][r & 15u].r = r; cnt[side][r & 15u].n = (uint16_t)(p[i + 1] | p[i + 2] << 8); cnt[side][r & 15u].valid = true;
    }
    if (!live() || node > 3) return;
    __typeof__(outs[0]) *o = &outs[r % OUT_STEPS];             /* the spikes themselves */
    if (!o->valid || o->r != r) { memset(o, 0, sizeof *o); o->r = r; o->valid = true; }
    o->n[node] = 0;
    for (; i + 1 < n && o->n[node] < PS_OUT_SPIKES_NODE; i += 2) o->pn[node][o->n[node]++] = (uint16_t)(p[i] | p[i + 1] << 8);
}

/* " N" onto a line being built. snprintf took about 17 us a spike (its three numbers), measured: 0.67 ms for a
 * log line of 40, of a step's one millisecond. */
static int put_u(char *line, int ll, unsigned v) {
    char d[10]; int n = 0;
    do { d[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    line[ll++] = ' ';
    while (n) line[ll++] = d[--n];
    return ll;
}

static say_t say_miss;
static uint32_t count_at(uint8_t side, uint32_t r) {
    if (cnt[side][r & 15u].valid && cnt[side][r & 15u].r == r) return cnt[side][r & 15u].n;
    if (missing++ < 5 && say_miss) say_miss("@cp missing output counts: side %u, step %lu\r\n", side, (unsigned long)r);
    return 0;
}

/* The SPK_IN2 frames being filled, one a node: kept here, not on the stack (1 KB: the controller's core 0 has the
 * SDK's 2 KB, and a scripted world's rate runs below this, its rows' printing below inj_step). send_inputs and
 * inj_step each fill and send all of them before returning; what can run in the middle (inside a print: env_on_tick,
 * env_on_spk_out, env_stop; see timed_say) does not touch them. */
static uint8_t frames[4][PS_FR_MAX];

/* The spikes of every external population at relative step T, as the world gives them: SPK_IN2
 * frames to each node, as many as they take. */
static void send_inputs(uint32_t T) {
    uint8_t (*frame)[PS_FR_MAX] = frames; size_t len[4];
    uint32_t g = S + T;
    for (unsigned k = 0; k < 4; k++) { frame[k][0] = (uint8_t)g; frame[k][1] = (uint8_t)(g >> 8); frame[k][2] = (uint8_t)(g >> 16); frame[k][3] = (uint8_t)(g >> 24); len[k] = 4; }
    for (unsigned e = 0; e < next; e++) {
        unsigned node = (unsigned)ext[e].at.x + 2u * ext[e].at.y;
        if (node > 3) continue;
        if (live()) continue;                              /* (its spikes are the NIB's events, below) */
        for (uint16_t i = 0; i < ext[e].n && i < 256u; i++) {   /* (a world numbers a population's neurons in 8 bits) */
            if (!ps_world_fires(&world, T, &ext[e], (uint8_t)i)) continue;
            if (len[node] + 3 > PS_FR_MAX) { env_send_frame(node, PS_FR_SPK_IN2, frame[node], len[node]); len[node] = 4; }
            frame[node][len[node]++] = ext[e].pop; frame[node][len[node]++] = (uint8_t)i; frame[node][len[node]++] = 0; sent_spikes++;
        }
    }
    unsigned nin = 0;
    if (live()) {
        /* The events that have arrived go in this step, NIB_STEP_MAX spikes of them at most: the rest wait for the
         * next step, in order (stamped and logged with the step they do go in at). An event is a spike for every
         * external population on its channel that has that neuron, as a world's channel is. All of a node's fit
         * its one frame (NIB_STEP_MAX + PS_EXP_MAX_EXT spikes at most, under PS_FR_MAX). */
        while (nib_head != nib_tail && nin < NIB_STEP_MAX) {
            const uint8_t ch = nib_q[nib_head % NIB_MAX].ch; const uint16_t i = nib_q[nib_head % NIB_MAX].neuron;
            nib_head++;
            bool any = false;
            for (unsigned e = 0; e < next; e++) {
                unsigned node = (unsigned)ext[e].at.x + 2u * ext[e].at.y;
                if (ext[e].channel != ch || i >= ext[e].n || node > 3 || len[node] + 3 > PS_FR_MAX) continue;
                frame[node][len[node]++] = ext[e].pop; frame[node][len[node]++] = (uint8_t)i; frame[node][len[node]++] = (uint8_t)(i >> 8);
                nib_in[nin].node = (uint8_t)node; nib_in[nin].pop = ext[e].pop; nib_in[nin].i = i; nin++;
                any = true;
            }
            if (!any) nib_unknown++;
        }
    }
    bool went[4];
    for (unsigned k = 0; k < 4; k++) went[k] = env_send_frame(k, PS_FR_SPK_IN2, frame[k], len[k]);  /* empty too: tells the node a run is live */
    env_flush();                                       /* on their way now: they are for the next step, whatever is logged meanwhile */
    if (nin) {
        /* The log, once the frames are on their way (env_flush: on the controller they then leave at the wire's own
         * speed, whatever this does; a print can wait for the host, and the frames must not): only the spikes whose
         * frame went, so that the log is what the nodes were given. */
        static char line[200]; int ll = 0;             /* (static: the controller's 2 KB stack, as frames) */
        for (unsigned k = 0; k < nin; k++) {
            if (!went[nib_in[k].node]) { nib_lost++; continue; }
            sent_spikes++; nib_events++;
            if (!say_live) continue;
            if (!ll) ll = snprintf(line, sizeof line, "@ev %lu", (unsigned long)T);
            ll = put_u(line, ll, nib_in[k].node); ll = put_u(line, ll, nib_in[k].pop); ll = put_u(line, ll, nib_in[k].i);
            line[ll] = 0;
            if (ll > (int)sizeof line - 24) { say_live("%s\r\n", line); ll = 0; }
        }
        if (ll && say_live) say_live("%s\r\n", line);
    }
}

/* The output spikes of relative step s to the NIB (docs/25 §4.3): one OUT message, every step, with the spikes the
 * nodes reported, in the order of node, output and neuron, as many as a step of the link carries (NIB_OUT_MAX, 28;
 * fewer in a step that also sends COUNTS: 25 less the outputs that fired). Its dropped byte is every
 * spike of the step that is not in it (the counts are whole, whatever a node or this left out), and then a COUNTS
 * message gives each output's count. An output's channel is its place in the world's list.
 * The messages go first and the log after (nib_out_log, once the step's inputs have left too): a print can wait
 * for the host, and while it waits a node's frame may come in and take the slot of `outs` being read. What the log
 * needs is kept here until then. */
static struct { bool any; uint32_t s, dropped; unsigned nev; uint8_t f[5 + 3 * NIB_OUT_MAX]; uint32_t counts[PS_WORLD_MAX_OUT]; } out_log;
static void nib_out(uint32_t s, const uint32_t *counts) {
    static uint8_t cf[4 + 3 * PS_WORLD_MAX_OUT];       /* (static: the controller's 2 KB stack, as frames) */
    uint8_t *f = out_log.f;
    const uint32_t g = S + s;
    f[0] = (uint8_t)g; f[1] = (uint8_t)(g >> 8); f[2] = (uint8_t)(g >> 16); f[3] = (uint8_t)(g >> 24);
    uint32_t total = 0, have = 0; unsigned nev = 0, fired = 0; size_t n = 5;
    for (uint8_t k = 0; k < world.nout; k++) { total += counts[k]; fired += counts[k] != 0; }
    const __typeof__(outs[0]) *o = &outs[s % OUT_STEPS];
    const bool reported = o->valid && o->r == s;
    if (reported) for (unsigned node = 0; node < 4; node++) have += o->n[node];
    if (have > total) have = total;
    /* All of them, if the nodes reported all and they fit a step of the link; else what fits beside the COUNTS that
     * a step with any left out sends too. */
    unsigned most = NIB_OUT_MAX;
    if (have < total || total > NIB_OUT_MAX) most = (ENV_NIB_STEP_BYTES - ENV_NIB_OUT_BYTES(0) - ENV_NIB_COUNTS_BYTES(fired)) / 3u;
    if (reported)
        for (unsigned node = 0; node < 4; node++)
            for (unsigned k = 0; k < o->n[node] && nev < most && nev < total; k++, nev++) {
                const unsigned ch = o->pn[node][k] >> 12, neuron = o->pn[node][k] & 0xFFFu;
                f[n++] = (uint8_t)ch; f[n++] = (uint8_t)neuron; f[n++] = (uint8_t)(neuron >> 8);
            }
    const uint32_t dropped = total - nev;
    f[4] = (uint8_t)(dropped > 255u ? 255u : dropped);
    env_send_nib(PS_FR_NIB_OUT, f, n);
    nib_outs++; nib_out_spikes += nev; nib_out_dropped += dropped;
    out_log.any = nev || dropped; out_log.s = s; out_log.dropped = dropped; out_log.nev = nev;
    memcpy(out_log.counts, counts, sizeof out_log.counts);
    if (!dropped) return;
    memcpy(cf, f, 4); n = 4;
    for (uint8_t k = 0; k < world.nout; k++) {
        if (!counts[k]) continue;
        const uint32_t c = counts[k] > 65535u ? 65535u : counts[k];
        cf[n++] = k; cf[n++] = (uint8_t)c; cf[n++] = (uint8_t)(c >> 8);
    }
    env_send_nib(PS_FR_NIB_COUNTS, cf, n);
}
/* The log of what nib_out sent: "@out s channel neuron ..." (as many lines as they take) and, for a step that left
 * spikes out, "@outn s dropped channel count ...". */
static void nib_out_log(say_t say) {
    if (!out_log.any) return;
    out_log.any = false;
    static char line[200]; int ll = 0;
    for (unsigned k = 0; k < out_log.nev; k++) {
        const uint8_t *e = out_log.f + 5u + 3u * k;
        if (!ll) ll = snprintf(line, sizeof line, "@out %lu", (unsigned long)out_log.s);
        ll = put_u(line, ll, e[0]); ll = put_u(line, ll, (unsigned)(e[1] | e[2] << 8));
        line[ll] = 0;
        if (ll > (int)sizeof line - 24) { say("%s\r\n", line); ll = 0; }
    }
    if (ll) say("%s\r\n", line);
    if (!out_log.dropped) return;
    ll = snprintf(line, sizeof line, "@outn %lu %lu", (unsigned long)out_log.s, (unsigned long)out_log.dropped);
    for (uint8_t k = 0; k < world.nout; k++)
        if (out_log.counts[k]) ll += snprintf(line + ll, sizeof line - (size_t)ll, " %u %lu", k, (unsigned long)(out_log.counts[k] > 65535u ? 65535u : out_log.counts[k]));
    say("%s\r\n", line);
}

/* one step of the world for relative step T; false when the run ends */
static bool plant_step(uint32_t T, say_t say) {
    /* the outputs of step T - lat_out are in. A reward the world decides goes to every node, for
     * a step the nodes can still be told of. */
    uint32_t counts[PS_WORLD_MAX_OUT] = { 0 };
    if (T >= world.lat_out) for (uint8_t k = 0; k < world.nout; k++) counts[k] = count_at(k, T - world.lat_out);
    if (live() && T >= world.lat_out) nib_out(T - world.lat_out, counts);
    ps_world_said_t said;
    ps_world_step(&world, T, counts, &said);
    char line[128];
    if (said.has_row) { ps_world_print(&said.row, line, sizeof line); say("%s\r\n", line); }
    if (said.has_episode) { ps_world_print(&said.episode, line, sizeof line); say("%s\r\n", line); }
    if (said.has_reward) {
        uint32_t g = S + said.reward_step, v = (uint32_t)said.reward_value;
        const uint8_t f[8] = { (uint8_t)g, (uint8_t)(g >> 8), (uint8_t)(g >> 16), (uint8_t)(g >> 24), (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24) };
        for (unsigned k = 0; k < 4; k++) env_send_frame(k, PS_FR_REWARD, f, sizeof f);
        rewards++;
    }
    if (said.has_side)                                 /* a reward for each of two nodes: where output 0 is, and output 1 */
        for (unsigned k = 0; k < 2; k++) {
            uint32_t g = S + said.side_step, v = (uint32_t)said.side_value[k];
            const uint8_t f[8] = { (uint8_t)g, (uint8_t)(g >> 8), (uint8_t)(g >> 16), (uint8_t)(g >> 24), (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24) };
            unsigned node = (world.out[k] & 0xFFu) + 2u * ((world.out[k] >> 8) & 0xFFu);
            if (node < 4) env_send_frame(node, PS_FR_REWARD, f, sizeof f);
            rewards++;
        }
    R_done = T + 1u;
    if (said.ended) { failed_at = T + 1u; return false; }
    return T + 1u < N;
}

/* ---- open-loop replay (C5): a spike list from the host, injected step by step ----
 *
 * Live (`!inj start S live`): the replay goes on after its list has run out, until `!inj stop`,
 * and the host adds to the list while it runs: `!inj more HEX` (steps from the start, as the
 * list's; one for a step already sent goes to the next step instead) or `!inj now HEX` (steps
 * counted from the first step that can still be sent: a key). The answer says where they went,
 * `@inj more N MOVED T0` / `@inj now N T0` (T0: that first step), so the host knows each
 * spike's step exactly and a replay in psim gives the same run. The list is a ring: indices run
 * free, and an entry lives at [k % INJ_MAX]. */
#define INJ_MAX 16384u
#define INJ_AT(k) inj[(k) & (INJ_MAX - 1u)]
static uint32_t inj[INJ_MAX];                  /* T << 12 | node << 10 | pop << 6 | neuron, sorted by T */
static uint32_t inj_n, inj_expect, inj_crc, inj_next, inj_S, inj_sent;
static bool inj_ok, inj_on, inj_armed, inj_live;
static int32_t inj_last_T = -1;                /* the last relative step sent (live) */
static uint32_t inj_last_G; static bool inj_have_G;

/* the first relative step whose spikes have not been sent yet */
static uint32_t inj_first_open(void) { return inj_on ? (uint32_t)(inj_last_T + 1) : 0u; }

/* add one spike to the list, in step order (a key's spike goes before the rest of a text) */
static bool inj_insert(uint32_t w) {
    if (inj_n - inj_next >= INJ_MAX) return false;
    uint32_t k = inj_n++;
    while (k > inj_next && (INJ_AT(k - 1u) >> 12) > (w >> 12)) { INJ_AT(k) = INJ_AT(k - 1u); k--; }
    INJ_AT(k) = w;
    return true;
}

static void inj_add_live(char *h, bool now, say_t say) {
    uint32_t T0 = inj_first_open(), n = 0, moved = 0, full = 0;
    for (size_t i = 0; h[i] && h[i + 1] && h[i + 2] && h[i + 3] && h[i + 4] && h[i + 5] && h[i + 6] && h[i + 7]; i += 8) {
        uint32_t w = 0;
        for (int k = 0; k < 8; k++) { int v = hexval(h[i + (size_t)k]); if (v < 0) { say("@err inj: bad hex\r\n"); return; } w = w << 4 | (uint32_t)v; }
        uint32_t T = w >> 12;
        if (now) T += T0;
        else if (T < T0) { T = T0; moved++; }
        if (T >= (1u << 20)) { full++; continue; }
        if (inj_insert((T << 12) | (w & 0xFFFu))) n++; else full++;
    }
    if (now) say("@inj now %lu %lu%s\r\n", (unsigned long)n, (unsigned long)T0, full ? " full" : "");
    else say("@inj more %lu %lu %lu%s\r\n", (unsigned long)n, (unsigned long)moved, (unsigned long)T0, full ? " full" : "");
}

void env_inj_command(char *args, say_t say) {
    char *cmd = strtok(args, " ");
    if (!cmd) { say("@err inj: begin N CRC | d HEXWORDS | end | start S [live] | more HEXWORDS | now HEXWORDS | stop\r\n"); return; }
    if (!strcmp(cmd, "begin")) {
        char *a = strtok(0, " "), *b = strtok(0, " ");
        inj_expect = a ? (uint32_t)strtoul(a, 0, 0) : 0;
        if (!b || inj_expect > INJ_MAX) { say("@err inj begin N CRC (N at most %u)\r\n", INJ_MAX); inj_expect = 0; return; }
        inj_crc = (uint32_t)strtoul(b, 0, 16); inj_n = 0; inj_next = 0; inj_ok = false; inj_on = inj_armed = inj_live = false;
        say("@inj ready %lu\r\n", (unsigned long)inj_expect);
    } else if (!strcmp(cmd, "d")) {
        char *h = strtok(0, " ");
        if (!h) { say("@err inj d\r\n"); return; }
        for (size_t i = 0; h[i] && h[i + 1] && h[i + 2] && h[i + 3] && h[i + 4] && h[i + 5] && h[i + 6] && h[i + 7]; i += 8) {
            uint32_t w = 0;
            for (int k = 0; k < 8; k++) { int v = hexval(h[i + (size_t)k]); if (v < 0) { say("@err inj d: bad hex\r\n"); return; } w = w << 4 | (uint32_t)v; }
            if (inj_n < inj_expect) INJ_AT(inj_n++) = w;
        }
    } else if (!strcmp(cmd, "end")) {
        uint32_t crc = env_crc32((const uint8_t *)inj, inj_n * 4u);
        if (inj_n != inj_expect || crc != inj_crc) { say("@err inj: %lu of %lu spikes, crc %08lx, expected %08lx\r\n", (unsigned long)inj_n, (unsigned long)inj_expect, (unsigned long)crc, (unsigned long)inj_crc); return; }
        for (uint32_t i = 1; i < inj_n; i++) if ((inj[i] >> 12) < (inj[i - 1] >> 12)) { say("@err inj: not sorted by step\r\n"); return; }
        inj_ok = true;
        say("@inj ok %lu spikes, steps %lu..%lu\r\n", (unsigned long)inj_n, (unsigned long)(inj_n ? inj[0] >> 12 : 0), (unsigned long)(inj_n ? inj[inj_n - 1] >> 12 : 0));
    } else if (!strcmp(cmd, "start")) {
        char *a = strtok(0, " ");
        if (!a || !inj_ok) { say("@err inj start S (after a list)\r\n"); return; }
        if (!g_known) { say("@err inj: global step not known yet\r\n"); return; }
        char *l = strtok(0, " ");
        inj_live = l && !strcmp(l, "live");
        inj_S = (uint32_t)strtoul(a, 0, 0); inj_next = 0; inj_sent = 0; inj_armed = true; inj_on = false; inj_have_G = false; inj_last_T = -1;
        say("@inj armed: start at global step %lu, %lu spikes%s\r\n", (unsigned long)inj_S, (unsigned long)inj_n, inj_live ? ", live" : "");
    } else if (!strcmp(cmd, "more") || !strcmp(cmd, "now")) {
        char *h = strtok(0, " ");
        if (!inj_live || (!inj_on && !inj_armed)) { say("@err inj %s: no live replay (inj start S live)\r\n", cmd); return; }
        if (!h) { say("@err inj %s HEXWORDS\r\n", cmd); return; }
        inj_add_live(h, !strcmp(cmd, "now"), say);
    } else if (!strcmp(cmd, "stop")) {
        inj_on = inj_armed = inj_live = false;
        say("@inj stopped after %lu spikes\r\n", (unsigned long)inj_sent);
    } else say("@err inj: begin | d | end | start | stop\r\n");
}

/* at the edge before relative step T, send every listed spike of step T */
static void inj_step(uint32_t G, say_t say) {
    if (!inj_on && !inj_armed) return;
    if (inj_have_G && G == inj_last_G) return;
    inj_last_G = G; inj_have_G = true;
    int32_t R = (int32_t)(G - inj_S);
    if (inj_armed && R >= -1) { inj_armed = false; inj_on = true; }
    if (!inj_on) return;
    uint32_t T = (uint32_t)(R + 1), g = inj_S + T;
    while (inj_next < inj_n && (INJ_AT(inj_next) >> 12) < T) inj_next++;   /* (none: sent in order) */
    uint8_t (*frame)[PS_FR_MAX] = frames; size_t len[4];
    for (unsigned k = 0; k < 4; k++) { frame[k][0] = (uint8_t)g; frame[k][1] = (uint8_t)(g >> 8); frame[k][2] = (uint8_t)(g >> 16); frame[k][3] = (uint8_t)(g >> 24); len[k] = 4; }
    for (; inj_next < inj_n && (INJ_AT(inj_next) >> 12) == T; inj_next++) {
        uint32_t w = INJ_AT(inj_next), node = (w >> 10) & 3u;
        if (len[node] + 3 > PS_FR_MAX) { env_send_frame(node, PS_FR_SPK_IN2, frame[node], len[node]); len[node] = 4; }
        frame[node][len[node]++] = (uint8_t)((w >> 6) & 0xFu); frame[node][len[node]++] = (uint8_t)(w & 0x3Fu); frame[node][len[node]++] = 0; inj_sent++;
    }
    for (unsigned k = 0; k < 4; k++) env_send_frame(k, PS_FR_SPK_IN2, frame[k], len[k]);  /* empty too: tells the node a run is live */
    inj_last_T = (int32_t)T;
    if (inj_next >= inj_n && !inj_live) { inj_on = false; say("@inj done: %lu spikes sent\r\n", (unsigned long)inj_sent); }
}

void env_step(uint32_t ctrl_step, say_t say) {
    uint32_t t0 = env_now_us();
    real_say = say; print_us = 0;
    if (g_known) inj_step(ctrl_step + (uint32_t)g_off, timed_say);     /* (a replay's spikes: the inputs' time) */
    if (!g_known || (!on && !armed)) return;
    uint32_t G = ctrl_step + (uint32_t)g_off;
    if (have_last_G && G == last_G) return;
    last_G = G; have_last_G = true;
    int32_t R = (int32_t)(G - S);
    if (armed && R >= -1) { armed = false; on = true; last_R = R - 1; if (live()) nib_run(true); }
    if (!on) return;
    say_miss = timed_say; say_live = timed_say;
    uint32_t skipped = R > last_R + 1 ? (uint32_t)(R - last_R - 1) : 0u;  /* (the controller gave steps up, behind) */
    last_R = R;
    uint32_t inj_us = env_now_us() - t0 - print_us, p0 = print_us;
    /* advance the plant for step R-2: it needs the outputs of step R-4, which leaves the nodes
     * three steps to report them; the inputs sent below need the state of step R-1, which this
     * produces */
    uint32_t t1 = env_now_us(), t2 = t1, step_print = 0;
    if (R >= 2) {
        bool more = plant_step((uint32_t)R - 2u, timed_say);
        t2 = env_now_us();
        step_print = print_us - p0;
        if (!on) return;                               /* (stopped inside its rows' printing: env_stop said its end) */
        if (!more) {
            time_add(&tm, t2 - t1 - step_print, inj_us, print_us, env_has_clock() && env_controller_step() != ctrl_step, skipped);
            say_time(say);
            say("@%s end %lu %s missing %lu inputs %lu\r\n", ps_world_tag(world.type), (unsigned long)R_done, failed_at ? "failed" : "done",
                (unsigned long)missing, (unsigned long)sent_spikes);
            if (live()) nib_run(false);
            on = false;
            return;
        }
    }
    send_inputs((uint32_t)(R + 1));                    /* the inputs for the next step */
    if (live()) nib_out_log(timed_say);                 /* (and only then the log of what went to the NIB) */
    uint32_t t3 = env_now_us();
    if (env_has_clock() && tw.steps >= ENV_TIME_EVERY) {   /* (the window so far; its own printing is this step's) */
        timed_say("@wt %lu mean %lu max %lu over %lu late %lu skipped %lu\r\n", (unsigned long)R_done,
                  (unsigned long)(tw.sum_us / tw.steps), (unsigned long)tw.max_us, (unsigned long)tw.over,
                  (unsigned long)tw.late, (unsigned long)tw.skipped);
        memset(&tw, 0, sizeof tw);
        if (!on) return;                               /* (stopped inside that print: its totals are said) */
    }
    /* late: finished after the next step had begun (by the step clock), whatever held it up: the world's work, the
     * controller's other work, or a catch-up after the loop was held up (ctrl_main.c) */
    bool late = env_has_clock() && env_controller_step() != ctrl_step;
    uint32_t step_us = t2 - t1 - step_print, inputs_us = inj_us + (t3 - t2);
    time_add(&tm, step_us, inputs_us, print_us, late, skipped);
    time_add(&tw, step_us, inputs_us, print_us, late, skipped);
}

void env_status(say_t say) {
    say("@env global %s offset %ld (ticks %lu, changes %lu) | %s | step %lu missing %lu inputs %lu | blob %s\r\n",
        g_known ? "known" : "unknown", (long)g_off, (unsigned long)ticks_seen, (unsigned long)g_changes,
        on ? "running" : armed ? "armed" : "idle", (unsigned long)R_done, (unsigned long)missing, (unsigned long)sent_spikes,
        blob_ok ? "loaded" : "none");
    if (tm.steps && env_has_clock())                   /* (a line of its own: together they would pass cprintf's 255) */
        say("@env time%s\r\n", time_fields(&tm));
    if (live()) say("@env live: events %lu (dropped %lu, no population %lu, not sent %lu, waiting %lu), out %lu steps %lu spikes (not sent %lu)\r\n",
                    (unsigned long)nib_events, (unsigned long)nib_dropped, (unsigned long)nib_unknown, (unsigned long)nib_lost,
                    (unsigned long)(nib_tail - nib_head), (unsigned long)nib_outs, (unsigned long)nib_out_spikes, (unsigned long)nib_out_dropped);
    if (board.known || nib_ev_ignored)
        say("@env nib: %s version %u level %u kind %u fw %u, %u in %u out | EV messages %lu (lost %lu, ignored %lu), faults %lu\r\n",
            board.known ? "known" : "none", board.version, board.level, board.kind, board.fw, board.n_in, board.n_out,
            (unsigned long)nib_ev_msgs, (unsigned long)nib_ev_lost, (unsigned long)nib_ev_ignored, (unsigned long)nib_faults);
}
