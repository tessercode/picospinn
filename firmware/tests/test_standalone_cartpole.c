/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* A standalone cart-pole run against the simulator.
 *
 * The controller's supervisor (src/controller/standalone.c) deploys the cart-pole experiment,
 * loads it through a root that answers like the root, starts it and starts its environment
 * (src/controller/env.c). The four nodes are the simulator (psim_lib.c), which hands the
 * environment's input spikes to the network and the network's output spikes back, as the
 * nodes do. What the supervisor then writes in its summary must be what `psim --ctrl-env`
 * gives for the same experiment by itself: the same trajectory to the last bit, the same end,
 * and the same spike count for every population.
 *
 *   test_standalone_cartpole BLOB_DIR      (studio/testdata/golden/blobs)
 */
#include "check.h"
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include "picospinn/experiment.h"
#include "picospinn/nodestats.h"
#include "picospinn/psim.h"
#include "env.h"
#include "standalone.h"

#define STEPS 5000u
#define MAX_ROWS 8192u
#define MAX_POPS 32u

/* ---------------------------------------------------------------- what the supervisor needs */
static uint8_t flash[SA_REGION_BYTES];
void sa_flash_read(uint32_t off, void *buf, uint32_t n) { memcpy(buf, flash + off, n); }
void sa_flash_erase(uint32_t off, uint32_t n) { memset(flash + off, 0xFF, n); }
void sa_flash_program(uint32_t off, const void *p, uint32_t n) { for (uint32_t k = 0; k < n; k++) flash[off + k] &= ((const uint8_t *)p)[k]; }
static uint8_t scratch[SA_SLOT_BYTES];
uint8_t *sa_scratch(uint32_t *cap) { *cap = sizeof scratch; return scratch; }
uint32_t sa_crc32(const uint8_t *p, uint32_t n) { return env_crc32(p, n); }
bool sa_hold_jumper(void) { return false; }

static char said[16384]; static size_t nsaid;
static void say(const char *fmt, ...) {
    va_list ap; va_start(ap, fmt);
    if (nsaid < sizeof said) nsaid += (size_t)vsnprintf(said + nsaid, sizeof said - nsaid, fmt, ap);
    va_end(ap);
}
static void say_nothing(const char *fmt, ...) { (void)fmt; }
static const char *ask(const char *args) {
    static char a[1024];
    nsaid = 0; said[0] = 0;
    strncpy(a, args, sizeof a - 1);
    sa_command(a, say);
    return said;
}

/* ---------------------------------------------------------------- the nodes: the simulator */
static uint32_t now, blob[PS_EXP_MAX_WORDS], blob_words;
static psim_t *sim;                     /* the four nodes, once the root has been told to start */
static bool primed, ended, finished;    /* the supervisor has started the environment; the run is over */
static uint8_t session; static uint32_t have, expect_words;
static uint8_t node_state = PS_NS_LOADED;       /* after power-up: the built-in ring, loaded and not started */
static unsigned loads, starts, stops;

/* a node's STATS frame, with its populations' counts from the simulator */
static void send_stats(unsigned i, uint8_t state) {
    ps_node_stats_t s; memset(&s, 0, sizeof s);
    uint8_t f[PS_NS_MAX_BYTES];
    s.state = state; s.session = session; s.exp_id = ps_exp_id(blob);
    if (sim && (state == PS_NS_RUNNING || state == PS_NS_FINAL)) {
        psim_stats_t st; psim_stats(sim, &st);
        s.steps = st.steps;
        for (uint32_t k = 0; k < st.pops; k++) {
            psim_pop_stats_t p;
            if (psim_pop_stats(sim, k, &p) || (unsigned)(p.y * 2 + p.x) != i || s.npops >= PS_NS_MAX_POPS) continue;
            s.pop[s.npops].id = p.pop_id; s.pop[s.npops].n = p.n; s.pop[s.npops].spikes = (uint32_t)p.spikes; s.npops++;
        }
    }
    sa_on_stats(i, f, ps_node_stats_encode(&s, f));
}
static void all_stats(uint8_t state) { for (unsigned i = 0; i < 4; i++) send_stats(i, state); }
static void root_says(const char *line) { sa_on_root_text((const uint8_t *)line, strlen(line)); sa_on_root_text((const uint8_t *)"\r\n", 2); }

/* the root's console, as far as the supervisor uses it */
bool sa_send_root(const char *line) {
    char cmd[160], r[48]; strncpy(cmd, line, sizeof cmd - 1); cmd[sizeof cmd - 1] = 0;
    char *t = strtok(cmd, " \n");
    if (!t) return true;
    if (!strcmp(t, "!load")) {
        strtok(0, " \n"); expect_words = (uint32_t)strtoul(strtok(0, " \n"), 0, 10); have = 0; loads++;
        root_says("@ready");
    } else if (!strcmp(t, "!w")) {
        strtok(0, " \n");
        for (char *w; (w = strtok(0, " \n")) != 0; ) { CHECK_EQ((uint32_t)strtoul(w, 0, 16), blob[have]); have++; }
        snprintf(r, sizeof r, "@ack %lx", (unsigned long)have); root_says(r);
    } else if (!strcmp(t, "!commit")) {
        CHECK_EQ(have, expect_words); CHECK_EQ(have, blob_words);
        session = 1; node_state = PS_NS_LOADED; all_stats(PS_NS_LOADED);
        root_says("@session 1");
    } else if (!strcmp(t, "!start")) {
        /* the nodes will begin at global step 0, which is the controller's step 0 too */
        psim_error_t err;
        sim = psim_create(blob, blob_words, PSIM_CTRL_ENV | PSIM_REC_TRAJ, STEPS, &err);
        CHECK(sim != 0);
        starts++; node_state = PS_NS_RUNNING;
        root_says("@start 1 0");
        all_stats(PS_NS_RUNNING);
    } else if (!strcmp(t, "!stop")) {
        stops++;
        if (node_state == PS_NS_RUNNING) { all_stats(PS_NS_FINAL); node_state = PS_NS_LOADED; all_stats(PS_NS_LOADED); }
        root_says("@stop");
    }
    return true;
}

/* the world's blob held between its load and its start, before env_active (docs/17, step 3a) */
static unsigned held_ticks, held_before_active;   /* (the reference run before may leave a world on) */
/* one millisecond, which is one step */
static void tick(void) {
    now++;
    if (sim && primed && !ended) {
        if (psim_step(sim, 1) == 0) ended = true;       /* the environment has ended the run */
    }
    if (sim && ended && !finished) { psim_finish(sim); finished = true; }
    if (now % 1000u == 0) all_stats(node_state);
    sa_task(now, say_nothing);
    if (sa_world_held()) { held_ticks++; if (!env_active()) held_before_active++; }
    /* the steps begin once the supervisor has started the environment (psim_create has already
     * given the controller's SYNC edge before step 0, which gives the network its first inputs) */
    if (sim && !primed && env_active()) primed = true;
}

static void load_blob(const char *dir, const char *name) {
    char path[1024]; snprintf(path, sizeof path, "%s/%s.bin", dir, name);
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(2); }
    static uint8_t b[4 * PS_EXP_MAX_WORDS];
    size_t nb = fread(b, 1, sizeof b, f); fclose(f);
    blob_words = (uint32_t)(nb / 4);
    for (uint32_t i = 0; i < blob_words; i++) blob[i] = (uint32_t)b[4 * i] | (uint32_t)b[4 * i + 1] << 8 | (uint32_t)b[4 * i + 2] << 16 | (uint32_t)b[4 * i + 3] << 24;
}

static const char *deploy(void) {
    static uint8_t body[SA_SLOT_BYTES]; char line[700];
    uint32_t total = blob_words * 4u;
    memcpy(body, blob, total);
    snprintf(line, sizeof line, "begin %u 300 %u %u 0 1795000000 cartpole", SA_FLAG_ENV, STEPS, blob_words);
    if (!strstr(ask(line), "@sa ready")) return said;
    for (uint32_t off = 0; off < total; off += 256u) {
        int n = snprintf(line, sizeof line, "d %x ", off);
        for (uint32_t k = off; k < off + 256u && k < total; k++) n += snprintf(line + n, sizeof line - (size_t)n, "%02x", body[k]);
        if (ask(line)[0]) return said;
    }
    snprintf(line, sizeof line, "end %08x", env_crc32(body, total));
    return ask(line);
}

static long field(const char *line, const char *name) {
    char key[32]; snprintf(key, sizeof key, " %s ", name);
    const char *p = strstr(line, key);
    return p ? strtol(p + strlen(key), 0, 10) : -999999999L;
}

/* one experiment: by itself in the simulator, then as a standalone run */
static void one(const char *dir, const char *name) {
    static psim_cp_row_t ref_rows[MAX_ROWS], rows[MAX_ROWS];
    psim_pop_stats_t ref_pop[MAX_POPS];
    psim_stats_t ref;
    psim_error_t err;
    load_blob(dir, name);

    /* ---- the reference: what `psim --ctrl-env` does ---- */
    psim_t *r = psim_create(blob, blob_words, PSIM_CTRL_ENV | PSIM_REC_TRAJ, STEPS, &err);
    CHECK(r != 0);
    if (!r) return;
    while (psim_step(r, 64)) { }
    psim_finish(r);
    psim_stats(r, &ref);
    size_t ref_n = psim_drain_traj(r, ref_rows, MAX_ROWS);
    uint32_t ref_steps; bool ref_failed; int32_t ref_x, ref_th;
    env_result(&ref_steps, &ref_failed, &ref_x, &ref_th);
    CHECK(ref.pops <= MAX_POPS);
    for (uint32_t k = 0; k < ref.pops && k < MAX_POPS; k++) psim_pop_stats(r, k, &ref_pop[k]);
    psim_destroy(r);
    CHECK(ref_n > 0 && ref_steps > 0);

    /* ---- the same experiment deployed and run by the supervisor ---- */
    memset(flash, 0xFF, sizeof flash);
    now = 0; sim = 0; primed = ended = finished = false; session = 0; node_state = PS_NS_LOADED; loads = starts = stops = 0;
    sa_init(now);
    CHECK(strstr(deploy(), "@sa ok") != 0);
    ask("run");
    held_ticks = held_before_active = 0;
    for (unsigned k = 0; k < 20000 && !strstr(ask(""), "@sa state done"); k++) tick();
    CHECK(strstr(ask(""), "@sa state done") != 0);
    CHECK(held_before_active > 0);                  /* held while it starts, before its world is armed ... */
    CHECK(!sa_world_held());                        /* ... and not once it has ended */
    CHECK_EQ(loads, 1); CHECK_EQ(starts, 1); CHECK_EQ(stops, 1);
    CHECK(sim != 0);
    if (!sim) return;

    /* the trajectory, row for row and bit for bit */
    size_t n = psim_drain_traj(sim, rows, MAX_ROWS);
    CHECK_EQ(n, ref_n);
    CHECK(n == ref_n && memcmp(rows, ref_rows, n * sizeof rows[0]) == 0);

    /* the summary: how it ended, after how many steps, and where the cart and pole were */
    const char *log = ask("log 1");
    CHECK(strstr(log, ref_failed ? "state fell" : "state ended") != 0);
    CHECK_EQ(field(log, "cp_steps"), (long)ref_steps);
    CHECK_EQ(field(log, "cp_x"), (long)ref_x);
    CHECK_EQ(field(log, "cp_theta"), (long)ref_th);
    CHECK_EQ(sa_light(now) == (ref_failed ? SA_LIGHT_FELL : SA_LIGHT_DONE) || sa_light(now) == SA_LIGHT_OFF, 1);

    /* and every population's spike count: "@sa pop <rec> <x> <y> <pop> <neurons> <spikes>" */
    unsigned pops = 0;
    for (const char *p = log; (p = strstr(p, "@sa pop ")) != 0; p += 8) {
        unsigned long rec; unsigned x, y, id, nn; unsigned long spikes;
        CHECK_EQ(sscanf(p, "@sa pop %lu %u %u %u %u %lu", &rec, &x, &y, &id, &nn, &spikes), 6);
        bool found = false;
        for (uint32_t k = 0; k < ref.pops && k < MAX_POPS; k++)
            if (ref_pop[k].x == x && ref_pop[k].y == y && ref_pop[k].pop_id == id) {
                found = true;
                CHECK_EQ(nn, ref_pop[k].n);
                CHECK_EQ(spikes, (unsigned long)ref_pop[k].spikes);
            }
        CHECK(found);
        pops++;
    }
    CHECK_EQ(pops, ref.pops);
    CHECK(ref.spikes > 0);
    psim_destroy(sim); sim = 0;
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: test_standalone_cartpole BLOB_DIR\n"); return 2; }
    one(argv[1], "tools__cartpole__cartpole_signed");
    one(argv[1], "tools__cartpole__cartpole_gauss");
    return CHECK_DONE();
}
