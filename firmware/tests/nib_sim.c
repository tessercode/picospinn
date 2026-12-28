/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * A NIB board in the simulator: the board library (nib/nib_core.c) on one end of a serial link, the tile
 * controller's own code (src/controller/env.c, inside psim) on the other, and a live world between them
 * (docs/25, step P2).
 *
 *   nib_sim BLOB STEPS EVENTS.csv SPIKES.csv CTRL.log BOARD.log [--who-at T] [--cut-at T N] [--lose-ev K]
 *   nib_sim --unit BLOB
 *
 * EVENTS.csv: rows step,channel,neuron: what the board's sensors say, handed to the library after that step
 * has run (as psim --nib-events hands them to the controller: they go in two steps later). The board's clock
 * moves a step's 1000 us each step.
 *
 * The link is the serial binding in both directions. The board's bytes are taken apart by the firmware's
 * deframer (picospinn/frame.h) and its messages given to the controller; the controller's messages are framed
 * by the firmware's encoder and their bytes given to the library. So each side's framing is read by the
 * other's.
 *   --who-at T     at step T the board is sent WHO (as the controller's `!nib who`)
 *   --cut-at T N   for N steps from T nothing the controller sends reaches the board (a pulled wire)
 *   --lose-ev K    the board's K-th EV frame (from 1) is lost on the way
 *   --world-steps N  the world runs N steps (by default it is still running when the STEPS are done)
 *
 * BOARD.log: what the board saw, a line each:
 *   welcome VERSION ENDPOINT STEP_US MAX_IN MAX_OUT BATCH WATCHDOG_MS
 *   run 1|0 AT      safe AT      (AT: the simulator's step it happened after)
 *   out STEP DROPPED [channel neuron ...]        counts STEP [channel count ...]
 *   stats ...       (at the end)
 * --unit: checks that need no run (framing against the firmware's, versions, a refused board, WHO).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "picospinn/experiment.h"
#include "picospinn/frame.h"
#include "picospinn/psim.h"
#include "nib_core.h"

static psim_t *sim;
static nib_t board;
static FILE *blog, *ctrl_file;
static uint32_t now_us, step_now;
static uint32_t cut_from = 0xFFFFFFFFu, cut_n, lose_ev, ev_frames;
static ps_deframer_t to_ctrl;
static bool welcomed;

static void log_line(const char *line, void *ctx) { (void)ctx; if (ctrl_file) fprintf(ctrl_file, "%s\n", line); }

/* the board's port */
static uint32_t board_micros(void *ctx) { (void)ctx; return now_us; }
static void board_write(void *ctx, const uint8_t *b, size_t n) {
    (void)ctx;
    for (size_t i = 0; i < n; i++) {
        uint8_t type; const uint8_t *p; size_t len;
        if (!ps_deframe_push(&to_ctrl, b[i], &type, &p, &len)) continue;
        if (type == NIB_EV && ++ev_frames == lose_ev) continue;         /* lost on the wire */
        if (sim) psim_nib_message(sim, type, p, len);
    }
}
static void board_out(void *ctx, uint32_t step, unsigned dropped, const nib_event_t *ev, unsigned n) {
    (void)ctx;
    fprintf(blog, "out %u %u", step, dropped);
    for (unsigned k = 0; k < n; k++) fprintf(blog, " %u %u", ev[k].channel, ev[k].neuron);
    fputc('\n', blog);
}
static void board_counts(void *ctx, uint32_t step, const nib_count_t *c, unsigned n) {
    (void)ctx;
    fprintf(blog, "counts %u", step);
    for (unsigned k = 0; k < n; k++) fprintf(blog, " %u %u", c[k].channel, c[k].count);
    fputc('\n', blog);
}
static void board_run(void *ctx, bool on) { (void)ctx; fprintf(blog, "run %d %u\n", on, step_now); }
static void board_safe(void *ctx) { (void)ctx; fprintf(blog, "safe %u\n", step_now); }

/* the controller's messages, framed as the firmware frames them, to the board */
static void ctrl_to_board(uint8_t type, const uint8_t *p, size_t n, void *ctx) {
    (void)ctx;
    if (step_now - cut_from < cut_n) return;                            /* the wire is out */
    uint8_t enc[PS_FR_ENCODED_MAX];
    const size_t m = ps_frame_encode(type, p, n, enc);
    nib_rx(&board, enc, m);
    if (type == NIB_WELCOME && !welcomed && blog) {
        const nib_welcome_t *w = nib_welcome(&board);
        welcomed = true;
        if (w) fprintf(blog, "welcome %u %u %u %u %u %u %u\n", w->version, w->endpoint, w->step_us, w->max_in, w->max_out, w->batch, w->watchdog_ms);
    }
}

static const nib_channel_t IN[3] = { { 8, 1 }, { 4, 1 }, { 300, 2 } }, OUT[4] = { { 8, 1 }, { 4, 1 }, { 300, 3 }, { 300, 3 } };
static const nib_desc_t DESC = { .board_kind = 1, .firmware = 7, .level = 0, .in = IN, .n_in = 3, .out = OUT, .n_out = 4 };
static const nib_port_t PORT = { .write = board_write, .micros = board_micros, .on_out = board_out, .on_counts = board_counts,
                                 .on_run = board_run, .safe = board_safe };

static uint32_t read_blob(const char *path, uint32_t *buf) {
    static uint8_t bytes[4 * PS_EXP_MAX_WORDS];
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return 0; }
    size_t nb = fread(bytes, 1, sizeof bytes, f); fclose(f);
    uint32_t nw = (uint32_t)(nb / 4);
    for (uint32_t i = 0; i < nw; i++)
        buf[i] = (uint32_t)bytes[4 * i] | (uint32_t)bytes[4 * i + 1] << 8 | (uint32_t)bytes[4 * i + 2] << 16 | (uint32_t)bytes[4 * i + 3] << 24;
    ps_exp_status_t st = ps_exp_check(buf, nw);
    if (st != PS_EXP_OK) { fprintf(stderr, "%s: %s\n", path, ps_exp_status_str(st)); return 0; }
    return nw;
}

/* ---- --unit ---- */
static int fails;
#define CHECK(c, what) do { if (!(c)) { fails++; printf("FAIL %s (line %d)\n", what, __LINE__); } else printf("ok   %s\n", what); } while (0)

static uint8_t seen_type[64]; static uint8_t seen_first[64]; static size_t seen_len[64]; static unsigned nseen;
static ps_deframer_t unit_df;
static void unit_write(void *ctx, const uint8_t *b, size_t n) {
    (void)ctx;
    for (size_t i = 0; i < n; i++) {
        uint8_t type; const uint8_t *p; size_t len;
        if (ps_deframe_push(&unit_df, b[i], &type, &p, &len) && nseen < 64) { seen_type[nseen] = type; seen_first[nseen] = len ? p[0] : 0; seen_len[nseen++] = len; }
    }
}
static unsigned safes, runs_on, runs_off;
static void unit_safe(void *ctx) { (void)ctx; safes++; }
static void unit_run(void *ctx, bool on) { (void)ctx; if (on) runs_on++; else runs_off++; }
static void give(nib_t *b, uint8_t type, const uint8_t *p, size_t n) {
    uint8_t enc[PS_FR_ENCODED_MAX];
    nib_rx(b, enc, ps_frame_encode(type, p, n, enc));
}
static uint8_t ctrl_type[16], ctrl_first[16]; static unsigned nctrl;
static void unit_ctrl(uint8_t type, const uint8_t *p, size_t n, void *ctx) { (void)ctx; if (nctrl < 16) { ctrl_type[nctrl] = type; ctrl_first[nctrl++] = n ? p[0] : 0; } }

static char unit_logged[4096];
static void unit_log(const char *line, void *ctx) { (void)ctx; if (strlen(unit_logged) + strlen(line) + 2 < sizeof unit_logged) { strcat(unit_logged, line); strcat(unit_logged, "\n"); } }

static int unit(const char *blob_path) {
    /* the two framings give the same bytes, for every length and for payloads full of zeros and of 0xFF runs */
    bool same = true;
    uint32_t r = 12345;
    for (unsigned n = 0; n <= NIB_MSG_MAX && same; n++)
        for (unsigned kind = 0; kind < 4 && same; kind++) {
            uint8_t p[NIB_MSG_MAX], a[NIB_ENC_MAX], b[PS_FR_ENCODED_MAX];
            for (unsigned i = 0; i < n; i++) { r = r * 1664525u + 1013904223u; p[i] = kind == 0 ? (uint8_t)(r >> 24) : kind == 1 ? 0 : kind == 2 ? 0xFF : (uint8_t)((r >> 24) & 1u); }
            const size_t la = nib_frame((uint8_t)(0x40u + n % 11u), p, n, a), lb = ps_frame_encode((uint8_t)(0x40u + n % 11u), p, n, b);
            same = la == lb && !memcmp(a, b, la);
        }
    CHECK(same && NIB_ENC_MAX == PS_FR_ENCODED_MAX && NIB_MSG_MAX == PS_FR_MAX, "the library's frames are the firmware's, byte for byte (every length, four kinds of payload)");
    CHECK(nib_frame(NIB_EV, 0, NIB_MSG_MAX + 1u, (uint8_t[NIB_ENC_MAX]){ 0 }) == 0, "a payload over 250 bytes is not framed");
    static const int mine[] = { NIB_TEXT, NIB_HELLO, NIB_CFG, NIB_ACTCFG, NIB_RUN, NIB_EV, NIB_OUT, NIB_STATE, NIB_FAULT, NIB_WELCOME, NIB_WHO, NIB_COUNTS };
    static const int theirs[] = { PS_FR_TEXT, PS_FR_NIB_HELLO, PS_FR_NIB_CFG, PS_FR_NIB_ACTCFG, PS_FR_NIB_RUN, PS_FR_NIB_EV, PS_FR_NIB_OUT, PS_FR_NIB_STATE,
                                  PS_FR_NIB_FAULT, PS_FR_NIB_WELCOME, PS_FR_NIB_WHO, PS_FR_NIB_COUNTS };
    CHECK(sizeof mine == sizeof theirs && !memcmp(mine, theirs, sizeof mine), "the library's message types are the firmware's");

    /* a board by itself: HELLO at start and every second until WELCOME; refused by version 0; WHO brings it back */
    nib_t b; ps_deframer_init(&unit_df);
    nib_port_t port = { .write = unit_write, .micros = board_micros, .safe = unit_safe, .on_run = unit_run };
    now_us = 0xFFFFF000u;                                               /* (the clock wraps during this) */
    nib_init(&b, &port, &DESC);
    CHECK(nseen == 1 && seen_type[0] == NIB_HELLO && seen_first[0] == NIB_VERSION && seen_len[0] == 12 + 3 * 7, "HELLO at start: version 1, 7 channels");
    for (unsigned k = 0; k < 2500; k++) { now_us += 1000; nib_poll(&b); }
    CHECK(nseen == 3 && seen_type[2] == NIB_HELLO, "HELLO again every second while no WELCOME comes");
    CHECK(!nib_event(&b, 0, 1) && b.stats.ev_refused == 1, "an event before the run is refused and counted");
    const uint8_t w0[14] = { 0, 1, 0xE8, 3, 0, 0, 64, 0, 64, 0, 1, 0, 20, 0 };
    give(&b, NIB_WELCOME, w0, sizeof w0);
    nseen = 0;
    for (unsigned k = 0; k < 2500; k++) { now_us += 1000; nib_poll(&b); }
    CHECK(b.state == NIB_ST_REFUSED && nseen == 0, "WELCOME with version 0: the board stops and stays silent");
    give(&b, NIB_WHO, 0, 0);
    CHECK(b.state == NIB_ST_HELLO && nseen == 1 && seen_type[0] == NIB_HELLO, "WHO: it says HELLO again");
    uint8_t w1[14]; memcpy(w1, w0, sizeof w1); w1[0] = 1;
    give(&b, NIB_WELCOME, w1, sizeof w1);
    const nib_welcome_t *w = nib_welcome(&b);
    CHECK(b.state == NIB_ST_READY && w && w->step_us == 1000 && w->max_in == 64 && w->max_out == 64 && w->batch == 1 && w->watchdog_ms == 20, "WELCOME: the limits, as sent");
    const uint8_t one = 1, zero = 0;
    give(&b, NIB_RUN, &one, 1);
    CHECK(nib_running(&b) && runs_on == 1, "RUN 1 starts it");
    /* events: held for the poll, a message's worth goes at once, the sequence counts messages */
    nseen = 0;
    for (unsigned k = 0; k < 5; k++) nib_event(&b, 2, (uint16_t)(290 + k));
    CHECK(nseen == 0, "events wait for the poll");
    nib_poll(&b);
    CHECK(nseen == 1 && seen_type[0] == NIB_EV && seen_len[0] == 1 + 15 && seen_first[0] == 0, "then leave in one EV, sequence 0");
    for (unsigned k = 0; k < NIB_EV_MAX + 2u; k++) nib_event(&b, 0, (uint16_t)k);
    CHECK(nseen == 2 && seen_len[1] == 1 + 3 * NIB_EV_MAX && seen_first[1] == 1, "83 events fill a message, which goes at once (sequence 1)");
    nib_poll(&b);
    CHECK(nseen == 3 && seen_len[2] == 1 + 6 && seen_first[2] == 2, "and the two over follow at the poll (sequence 2)");
    /* a damaged frame is dropped and counted; the next one is read */
    uint8_t enc[PS_FR_ENCODED_MAX]; size_t m = ps_frame_encode(NIB_RUN, &zero, 1, enc);
    enc[2] ^= 0x10;
    nib_rx(&b, enc, m);
    CHECK(nib_running(&b) && b.stats.rx_bad == 1, "a frame with a bad CRC is dropped and counted");
    /* the watchdog: 20 ms with no OUT */
    safes = 0; nseen = 0;
    for (unsigned k = 0; k < 20; k++) { now_us += 1000; nib_poll(&b); }
    CHECK(nib_running(&b) && safes == 0, "20 ms without OUT: still running");
    now_us += 1000; nib_poll(&b);
    CHECK(!nib_running(&b) && safes == 1 && runs_off == 1 && b.stats.watchdogs == 1 && nseen == 2 && seen_type[0] == NIB_FAULT && seen_first[0] == NIB_FAULT_WATCHDOG
          && seen_type[1] == NIB_HELLO, "after that: actuators safe, FAULT watchdog, HELLO again");
    give(&b, NIB_WELCOME, w1, sizeof w1); give(&b, NIB_RUN, &one, 1);
    give(&b, NIB_RUN, &zero, 1);
    CHECK(!nib_running(&b) && safes == 2 && runs_off == 2, "RUN 0 stops it, actuators safe first");
    /* a RUN 1 that never came: the first OUT starts the run; a repeated or earlier step is not a gap */
    const uint8_t o5[5] = { 5, 0, 0, 0, 0 }, o6[5] = { 6, 0, 0, 0, 0 }, o9[5] = { 9, 0, 0, 0, 0 };
    runs_on = 0;
    give(&b, NIB_OUT, o5, 5);
    CHECK(nib_running(&b) && runs_on == 1 && b.stats.out_steps == 1, "welcomed, and an OUT with no RUN before it: the run is on");
    give(&b, NIB_OUT, o6, 5); give(&b, NIB_OUT, o9, 5); give(&b, NIB_OUT, o9, 5); give(&b, NIB_OUT, o5, 5);
    CHECK(b.stats.out_gaps == 2 && b.stats.out_back == 2, "steps 5 6 9 9 5: two steps skipped, two not after the last");
    give(&b, NIB_RUN, &zero, 1);
    uint8_t w9[14]; memcpy(w9, w0, sizeof w9); w9[0] = 9;
    give(&b, NIB_WHO, 0, 0); nseen = 0; give(&b, NIB_WELCOME, w9, sizeof w9);
    CHECK(b.state == NIB_ST_REFUSED && nseen == 1 && seen_type[0] == NIB_FAULT && seen_first[0] == NIB_FAULT_VERSION, "WELCOME with a version above its own: FAULT version, and it stops");

    /* the endpoint's side of versions: it answers the lower of the two, and 0 to a board of version 0 */
    static uint32_t blob[PS_EXP_MAX_WORDS];
    uint32_t nw = read_blob(blob_path, blob);
    psim_error_t err;
    psim_t *s = nw ? psim_create(blob, nw, PSIM_CTRL_ENV, 100, &err) : 0;
    if (!s) { printf("FAIL the blob (%s)\n", nw ? err.message : "not read"); return 1; }
    psim_set_nib(s, unit_ctrl, 0);
    psim_set_ctrl_log(s, unit_log, 0);
    const uint8_t e1[4] = { 0, 0, 1, 0 };
    psim_nib_message(s, NIB_EV, e1, sizeof e1);                         /* from a board that has not said HELLO */
    psim_ctrl_status(s);
    CHECK(strstr(unit_logged, "@env nib: none") && strstr(unit_logged, "ignored 1"), "the controller takes no events from a board it has not welcomed");
    uint8_t h[12 + 3] = { 5, 0, 1, 0, 7, 0, 0, 0, 0, 0, 1, 0, 8, 0, 1 };
    psim_nib_message(s, NIB_HELLO, h, sizeof h);
    h[0] = 0; psim_nib_message(s, NIB_HELLO, h, sizeof h);
    h[0] = 1; psim_nib_message(s, NIB_HELLO, h, 5);                     /* too short to be one */
    CHECK(nctrl == 3 && ctrl_type[0] == NIB_WELCOME && ctrl_first[0] == 1 && ctrl_type[1] == NIB_RUN && ctrl_first[1] == 1
          && ctrl_type[2] == NIB_WELCOME && ctrl_first[2] == 0,
          "the controller answers a version 5 board with 1 (and RUN, a run being on), a version 0 board with 0 alone, a short HELLO not at all");
    psim_destroy(s);
    return fails ? 1 : 0;
}

int main(int argc, char **argv) {
    if (argc == 3 && !strcmp(argv[1], "--unit")) return unit(argv[2]);
    if (argc < 7) { fprintf(stderr, "usage: nib_sim BLOB STEPS EVENTS.csv SPIKES.csv CTRL.log BOARD.log [--who-at T] [--cut-at T N] [--lose-ev K] [--world-steps N]\n       nib_sim --unit BLOB\n"); return 2; }
    uint32_t steps = (uint32_t)strtoul(argv[2], 0, 0), who_at = 0xFFFFFFFFu, world_steps = 0;
    for (int a = 7; a < argc; a++) {
        if (!strcmp(argv[a], "--who-at") && a + 1 < argc) who_at = (uint32_t)strtoul(argv[++a], 0, 0);
        else if (!strcmp(argv[a], "--cut-at") && a + 2 < argc) { cut_from = (uint32_t)strtoul(argv[a + 1], 0, 0); cut_n = (uint32_t)strtoul(argv[a + 2], 0, 0); a += 2; }
        else if (!strcmp(argv[a], "--lose-ev") && a + 1 < argc) lose_ev = (uint32_t)strtoul(argv[++a], 0, 0);
        else if (!strcmp(argv[a], "--world-steps") && a + 1 < argc) world_steps = (uint32_t)strtoul(argv[++a], 0, 0);
        else { fprintf(stderr, "nib_sim: %s?\n", argv[a]); return 2; }
    }
    static uint32_t blob[PS_EXP_MAX_WORDS];
    uint32_t nw = read_blob(argv[1], blob);
    if (!nw) return 1;
    typedef struct { uint32_t step; uint8_t ch; uint16_t neuron; } row_t;
    row_t *ev = 0; size_t nev = 0, cap = 0, kev = 0;
    FILE *fi = fopen(argv[3], "r");
    if (!fi) { perror(argv[3]); return 2; }
    char line[128];
    while (fgets(line, sizeof line, fi)) {
        unsigned stp, c, nr;
        if (sscanf(line, "%u,%u,%u", &stp, &c, &nr) != 3) continue;
        if (nev == cap) { cap = cap ? cap * 2 : 1024; ev = realloc(ev, cap * sizeof *ev); if (!ev) return 1; }
        ev[nev++] = (row_t){ stp, (uint8_t)c, (uint16_t)nr };
    }
    fclose(fi);
    FILE *csv = fopen(argv[4], "w"); ctrl_file = fopen(argv[5], "w"); blog = fopen(argv[6], "w");
    if (!csv || !ctrl_file || !blog) { perror("nib_sim"); return 2; }
    fprintf(csv, "step,x,y,pop,neuron\n");
    psim_error_t err;
    sim = psim_create(blob, nw, PSIM_REC_SPIKES | PSIM_CTRL_ENV, world_steps ? world_steps : steps, &err);
    if (!sim) { fprintf(stderr, "%s\n", err.message); return 1; }
    psim_set_ctrl_log(sim, log_line, 0);
    psim_set_nib(sim, ctrl_to_board, 0);
    ps_deframer_init(&to_ctrl);
    nib_init(&board, &PORT, &DESC);                                     /* its HELLO goes to the controller, which answers */
    uint32_t refused = 0;
    for (uint32_t T = 0; T < steps; T++) {
        if (!psim_step(sim, 1)) break;
        step_now = T; now_us += 1000;
        if (T == who_at) { uint8_t enc[PS_FR_ENCODED_MAX]; nib_rx(&board, enc, ps_frame_encode(NIB_WHO, 0, 0, enc)); }
        for (; kev < nev && ev[kev].step <= T; kev++) refused += !nib_event(&board, ev[kev].ch, ev[kev].neuron);
        nib_poll(&board);
        static psim_spike_t sp[4096]; size_t n;
        while ((n = psim_drain_spikes(sim, sp, 4096)) > 0)
            for (size_t i = 0; i < n; i++) fprintf(csv, "%u,%u,%u,%u,%u\n", sp[i].step, sp[i].x, sp[i].y, sp[i].pop, sp[i].neuron);
    }
    psim_ctrl_status(sim);
    const nib_stats_t *st = &board.stats;
    fprintf(blog, "stats rx_frames %u rx_bad %u ev_sent %u ev_refused %u out_steps %u out_spikes %u out_dropped %u out_gaps %u out_back %u watchdogs %u whos %u state %d\n",
            st->rx_frames, st->rx_bad, st->ev_sent, st->ev_refused, st->out_steps, st->out_spikes, st->out_dropped, st->out_gaps, st->out_back, st->watchdogs, st->whos, (int)board.state);
    (void)refused;
    psim_destroy(sim);
    fclose(csv); fclose(ctrl_file); fclose(blog); free(ev);
    return 0;
}
