/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Standalone runs (src/controller/standalone.c) against a flash that behaves like flash, a root
 * that answers like the root, and four nodes that report like nodes.
 *
 *   test_standalone BLOB_DIR      (studio/testdata/golden/blobs)
 */
#include "check.h"
#include <setjmp.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include "picospinn/experiment.h"
#include "picospinn/frame.h"
#include "picospinn/nodestats.h"
#include "env.h"
#include "standalone.h"

/* ---------------------------------------------------------------- the flash */
static uint8_t flash[SA_REGION_BYTES];
static unsigned flash_ops, cut_after;          /* a power cut at the cut_after-th write or erase */
static jmp_buf power_cut;
static uint32_t erases;

static void op(void) { if (cut_after && ++flash_ops == cut_after) longjmp(power_cut, 1); }
void sa_flash_read(uint32_t off, void *buf, uint32_t n) { CHECK(off + n <= sizeof flash); memcpy(buf, flash + off, n); }
void sa_flash_erase(uint32_t off, uint32_t n) {
    CHECK(off % SA_SECTOR == 0 && n % SA_SECTOR == 0 && off + n <= sizeof flash);
    for (uint32_t s = 0; s < n; s += SA_SECTOR) { op(); memset(flash + off + s, 0xFF, SA_SECTOR); erases++; }
}
void sa_flash_program(uint32_t off, const void *p, uint32_t n) {
    CHECK(off % SA_PAGE == 0 && n % SA_PAGE == 0 && off + n <= sizeof flash);
    for (uint32_t k = 0; k < n; k++) {
        if (k % SA_PAGE == 0) op();
        uint8_t want = ((const uint8_t *)p)[k];
        CHECK((flash[off + k] & want) == want);                 /* programming only clears bits: the page was erased */
        flash[off + k] &= want;
    }
}
static uint8_t scratch[SA_SLOT_BYTES];
uint8_t *sa_scratch(uint32_t *cap) { *cap = sizeof scratch; return scratch; }
uint32_t sa_crc32(const uint8_t *p, uint32_t n) { return env_crc32(p, n); }
static bool jumper;
bool sa_hold_jumper(void) { return jumper; }

/* ---------------------------------------------------------------- the nodes */
static uint32_t now, blob[PS_EXP_MAX_WORDS], blob_words;
static struct {
    uint32_t expect, words[PS_EXP_MAX_WORDS], have;
    uint32_t session, start_at, started_at; bool running, loaded;
    bool deaf;                                       /* answers nothing */
    unsigned loads, starts, stops;
    uint32_t final_due;
    uint32_t boot; unsigned ring_runs;               /* the built-in ring: when the nodes came up, and how often it ran */
} root;
static struct { uint8_t state, session; uint32_t run_from; bool dead; } node[4];
static char said[16384]; static size_t nsaid;

static void say(const char *fmt, ...) {
    va_list ap; va_start(ap, fmt);
    nsaid += (size_t)vsnprintf(said + nsaid, sizeof said - nsaid, fmt, ap);
    va_end(ap);
}
static void root_says(const char *line) { sa_on_root_text((const uint8_t *)line, strlen(line)); sa_on_root_text((const uint8_t *)"\r\n", 2); }

static void send_stats(unsigned i, uint8_t state) {
    ps_node_stats_t s; memset(&s, 0, sizeof s);
    uint8_t f[PS_NS_MAX_BYTES];
    s.state = state; s.session = node[i].session; s.exp_id = ps_exp_id(blob);
    if (state == PS_NS_RUNNING || state == PS_NS_FINAL) {
        s.steps = now - node[i].run_from; s.npops = 1; s.busy_max = 80;
        s.overruns = 7u + (now - node[i].run_from) / 1000u;        /* seven from getting ready, then one a second */
        s.pop[0].id = 1; s.pop[0].n = 4; s.pop[0].spikes = (now - node[i].run_from) / 10u * (i + 1u);   /* a made-up count */
    }
    sa_on_stats(i, f, ps_node_stats_encode(&s, f));
}

bool sa_send_root(const char *line) {
    char cmd[160]; strncpy(cmd, line, sizeof cmd - 1); cmd[sizeof cmd - 1] = 0;
    if (root.deaf) return true;
    char *t = strtok(cmd, " \n");
    if (!t) return true;
    if (!strcmp(t, "!load")) {
        strtok(0, " \n"); root.expect = (uint32_t)strtoul(strtok(0, " \n"), 0, 10); root.have = 0; root.loads++;
        root_says("@ready");
    } else if (!strcmp(t, "!w")) {
        uint32_t at = (uint32_t)strtoul(strtok(0, " \n"), 0, 16);
        if (at != root.have) { root_says("@err index"); return true; }
        for (char *w; (w = strtok(0, " \n")) != 0; ) root.words[root.have++] = (uint32_t)strtoul(w, 0, 16);
        char r[32]; snprintf(r, sizeof r, "@ack %lx", (unsigned long)root.have); root_says(r);
    } else if (!strcmp(t, "!commit")) {
        CHECK_EQ(root.have, root.expect);
        if (ps_exp_check(root.words, root.have) != PS_EXP_OK) { root_says("@err bad crc"); return true; }
        root.session = root.session % 15u + 1u; root.loaded = true; root.running = false; root.start_at = 0;
        for (unsigned i = 0; i < 4; i++) if (!node[i].dead) {
            /* whatever a node was running ends here (after power-up, the built-in ring), and it says what that came to */
            if (node[i].state == PS_NS_RUNNING) send_stats(i, PS_NS_FINAL);
            node[i].session = (uint8_t)root.session; node[i].state = PS_NS_LOADED; send_stats(i, PS_NS_LOADED);
        }
        char r[32]; snprintf(r, sizeof r, "@session %lu", (unsigned long)root.session); root_says(r);
    } else if (!strcmp(t, "!start")) {
        uint32_t d = (uint32_t)strtoul(strtok(0, " \n"), 0, 10);
        root.start_at = now + d; root.starts++;
        char r[48]; snprintf(r, sizeof r, "@start %lu %lu", (unsigned long)root.session, (unsigned long)(100000u + now + d)); root_says(r);
    } else if (!strcmp(t, "!stop")) {
        /* the nodes hear of the stop a little later, and then say what the run came to */
        root.stops++; root.start_at = 0; root.final_due = now + 20u;
        root.running = false;
        root_says("@stop");
    }
    return true;
}

static void say_nothing(const char *fmt, ...) { (void)fmt; }

/* one millisecond: the nodes do what nodes do, then the controller's task */
static void tick(void) {
    now++;
    if (root.start_at && now >= root.start_at && !root.running) {
        root.running = true; root.started_at = now;
        for (unsigned i = 0; i < 4; i++) if (!node[i].dead && node[i].session == root.session) { node[i].state = PS_NS_RUNNING; node[i].run_from = now; send_stats(i, PS_NS_RUNNING); }
    }
    if (root.final_due && now >= root.final_due) {
        root.final_due = 0;
        for (unsigned i = 0; i < 4; i++) if (node[i].state == PS_NS_RUNNING) { send_stats(i, PS_NS_FINAL); node[i].state = PS_NS_LOADED; send_stats(i, PS_NS_LOADED); }
    }
    if (root.session == 0 && now - root.boot == 1500u)               /* the nodes have found each other: each holds the built-in ring */
        for (unsigned i = 0; i < 4; i++) if (!node[i].dead) { node[i].state = PS_NS_LOADED; send_stats(i, PS_NS_LOADED); }
    if (root.session == 0 && now - root.boot == 4500u) {             /* and with nothing loaded three seconds later, the root starts it */
        root.ring_runs++;
        for (unsigned i = 0; i < 4; i++) if (!node[i].dead) { node[i].state = PS_NS_RUNNING; send_stats(i, PS_NS_RUNNING); }
    }
    if (now % 1000u == 0) {
        for (unsigned i = 0; i < 4; i++) if (!node[i].dead) send_stats(i, node[i].state);
        root_says("exp 210 (0,0) | SYNC ext 1000.000 Hz | step 5 global 6");    /* the report for people: to be ignored */
    }
    sa_task(now, say);
    env_step(now, say_nothing);                      /* the controller's loop: once per step */
}
static void run_ms(uint32_t ms) { while (ms--) tick(); }

/* the nodes as they are after power-up, and the controller's code started afresh */
static void power_up(void) {
    memset(&root, 0, sizeof root); memset(node, 0, sizeof node);
    for (unsigned i = 0; i < 4; i++) { node[i].state = PS_NS_IDLE; node[i].session = 0; }       /* not yet found each other */
    root.boot = now;
    flash_ops = 0; cut_after = 0;
    sa_init(now);
}

static const char *ask(const char *args) {
    static char a[1024];
    nsaid = 0; said[0] = 0;
    strncpy(a, args, sizeof a - 1);
    sa_command(a, say);
    return said;
}

/* deploy the blob with a source text, as a host does */
static const char *deploy(uint32_t flags, uint32_t stop, const char *src) {
    static uint8_t body[SA_SLOT_BYTES]; char line[700];
    uint32_t nsrc = (uint32_t)strlen(src), total = blob_words * 4u + nsrc;
    memcpy(body, blob, blob_words * 4u); memcpy(body + blob_words * 4u, src, nsrc);
    snprintf(line, sizeof line, "begin %u 300 %u %u %u 1795000000 wta_test", flags, stop, blob_words, nsrc);
    if (!strstr(ask(line), "@sa ready")) return said;
    for (uint32_t off = 0; off < total; off += 256u) {
        int n = snprintf(line, sizeof line, "d %x ", off);
        for (uint32_t k = off; k < off + 256u && k < total; k++) n += snprintf(line + n, sizeof line - (size_t)n, "%02x", body[k]);
        if (ask(line)[0]) return said;
    }
    snprintf(line, sizeof line, "end %08x", env_crc32(body, total));
    return ask(line);
}

/* env.c's other needs */
bool env_send_frame(unsigned n, uint8_t type, const uint8_t *p, size_t len) { (void)n; (void)type; (void)p; (void)len; return true; }
bool env_send_nib(uint8_t type, const uint8_t *p, size_t len) { (void)type; (void)p; (void)len; return true; }
uint32_t env_controller_step(void) { return now; }

static void load_blob(const char *dir, const char *name) {
    char path[1024]; snprintf(path, sizeof path, "%s/%s.bin", dir, name);
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(2); }
    static uint8_t b[4 * PS_EXP_MAX_WORDS];
    size_t nb = fread(b, 1, sizeof b, f); fclose(f);
    blob_words = (uint32_t)(nb / 4);
    for (uint32_t i = 0; i < blob_words; i++) blob[i] = (uint32_t)b[4 * i] | (uint32_t)b[4 * i + 1] << 8 | (uint32_t)b[4 * i + 2] << 16 | (uint32_t)b[4 * i + 3] << 24;
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: test_standalone BLOB_DIR\n"); return 2; }
    load_blob(argv[1], "notebook__book1__10-wta__wta");
    const char *SRC = "{\"id\": 210, \"_about\": \"what was deployed, so that any computer can show it\"}";

    /* ---- an empty flash: nothing to do, and it says so ---- */
    memset(flash, 0xFF, sizeof flash);
    power_up();
    run_ms(8000);
    CHECK(strstr(ask(""), "@sa state none") != 0);
    CHECK_EQ(root.loads, 0);
    CHECK(strstr(ask("run"), "@err sa: nothing is deployed") != 0);
    CHECK_EQ(sa_light(now), SA_LIGHT_OFF);                            /* the status light: nothing to say */

    /* ---- deploy without autostart: kept, shown, and not started ---- */
    CHECK(strstr(deploy(0, 0, SRC), "@sa ok seq 1") != 0);
    CHECK(strstr(ask(""), "@sa state off auto 0 held 0 cfg 1 name wta_test") != 0);
    run_ms(8000);
    CHECK_EQ(root.loads, 0);
    /* the source comes back as it went in */
    { const char *r = ask("src"); char text[256]; unsigned n = 0;
      for (const char *l = r; (l = strstr(l, "@sa src ")) != 0 && strncmp(l, "@sa src end", 11); l++) {
          const char *h = strchr(l + 8, ' ') + 1;
          while (h[0] != '\r' && n < sizeof text - 1) { unsigned v; sscanf(h, "%2x", &v); text[n++] = (char)v; h += 2; }
      }
      text[n] = 0;
      CHECK(strcmp(text, SRC) == 0);
      CHECK(strstr(r, "@sa src end") != 0); }
    /* after a power cycle it is still there, and still does not start by itself */
    power_up(); run_ms(8000);
    CHECK(strstr(ask(""), "@sa state off") != 0);
    CHECK_EQ(root.loads, 0);

    /* ---- !sa run: loaded as a host would, started, watched, and stopped at its last step ---- */
    CHECK(strstr(deploy(0, 5000, SRC), "@sa ok seq 2") != 0);
    ask("run");
    run_ms(3900);
    CHECK_EQ(root.loads, 1); CHECK_EQ(root.starts, 1);
    CHECK_EQ(root.have, blob_words);
    CHECK(memcmp(root.words, blob, blob_words * 4u) == 0);            /* the root got the experiment, word for word */
    CHECK(strstr(ask(""), "@sa state running") != 0);
    CHECK_EQ(sa_light(now), SA_LIGHT_RUNNING);
    CHECK(strstr(ask("begin 0 300 0 10 0 1 x"), "@err sa: a standalone run is in progress") != 0);
    run_ms(6000);
    CHECK_EQ(root.stops, 1);
    CHECK(strstr(ask(""), "@sa state done") != 0);
    { bool on = false, off = false;                                   /* done: green, on and off */
      for (unsigned k = 0; k < 2000; k++) { uint32_t c = sa_light(now + k); CHECK(c == SA_LIGHT_DONE || c == SA_LIGHT_OFF); if (c) on = true; else off = true; }
      CHECK(on && off); }
    { const char *r = ask("log 1");
      /* (the nodes ran 20 ms more before they heard of the stop) */
      CHECK(strstr(r, "cfg 2 run 1 state stopped reason none steps 5020 redeploys 0") != 0);
      CHECK(strstr(r, "@sa pop") != 0 && strstr(r, " 1 1 1 4 2008\r\n") != 0);          /* node (1,1): 5020 / 10 * 4 spikes */
      CHECK(strstr(r, "overruns 5 busy_max 80") != 0);                 /* the late steps of this run, not the seven before it */
      CHECK(strstr(r, "@sa log end") != 0); }

    /* ---- autostart: after power-up, with no host at all ---- */
    CHECK(strstr(deploy(SA_FLAG_AUTO, 3000, SRC), "@sa ok seq 3") != 0);
    power_up();
    CHECK(strstr(ask(""), "@sa state waiting auto 1") != 0);
    { uint32_t lo = 255, hi = 0;                                      /* waiting: white, rising and falling, never out */
      for (unsigned k = 0; k < 2000; k++) { uint32_t c = sa_light(now + k), v = c & 0xFFu; CHECK_EQ(c, v << 16 | v << 8 | v); if (v < lo) lo = v; if (v > hi) hi = v; }
      CHECK_EQ(lo, 1); CHECK_EQ(hi, 12); }
    run_ms(1400);
    CHECK_EQ(root.loads, 0);                                          /* the nodes are still finding each other */
    { bool blue = false;                                              /* then blue while it loads and starts */
      for (unsigned k = 0; k < 3000 && !root.starts; k++) { run_ms(1); if (sa_light(now) == SA_LIGHT_LOADING) blue = true; }
      CHECK(blue); }
    { unsigned blue_ms = 0;                                           /* and long enough to be seen, however quick the load was */
      for (unsigned k = 0; k < 1000; k++) { if (sa_light(now) == SA_LIGHT_LOADING) blue_ms++; run_ms(1); }
      CHECK(blue_ms >= 100); CHECK(strstr(ask(""), "@sa state running") != 0); CHECK_EQ(sa_light(now), SA_LIGHT_RUNNING); }
    run_ms(9000);
    CHECK_EQ(root.loads, 1); CHECK_EQ(root.stops, 1);
    CHECK_EQ(root.ring_runs, 0);                                      /* loaded before the built-in ring could start: it never ran */
    CHECK(strstr(ask("log 1"), "cfg 3 run 1 state stopped reason none steps 3020") != 0);
    /* and again at the next power-up: run 2 */
    power_up(); run_ms(15000);
    CHECK(strstr(ask("log 1"), "cfg 3 run 2 state stopped") != 0);

    /* ---- the jumper holds it; auto off holds it too ---- */
    jumper = true; power_up(); run_ms(10000);
    CHECK_EQ(root.loads, 0);
    CHECK(strstr(ask(""), "@sa state held auto 1 held 1") != 0);
    CHECK_EQ(sa_light(now), SA_LIGHT_HELD);
    jumper = false;
    CHECK(strstr(ask("auto 0"), "auto 0") != 0);
    power_up(); run_ms(10000);
    CHECK_EQ(root.loads, 0);
    CHECK(strstr(ask(""), "@sa state off auto 0 held 0 cfg 4") != 0);
    CHECK_EQ(sa_light(now), SA_LIGHT_OFF);
    ask("auto 1");

    /* ---- a host that takes the tile over is not fought ---- */
    power_up(); run_ms(4000);
    CHECK(strstr(ask(""), "@sa state running") != 0);
    CHECK_EQ(root.ring_runs, 0);
    sa_host_took_over();
    run_ms(10000);
    CHECK_EQ(root.stops, 0);
    CHECK(strstr(ask(""), "@sa state yielded") != 0);
    CHECK_EQ(sa_light(now), SA_LIGHT_HELD);

    /* ---- a node that restarts in the middle: everything is loaded afresh ---- */
    CHECK(strstr(deploy(SA_FLAG_AUTO, 0, SRC), "@sa ok") != 0);       /* no last step: it runs until told to stop */
    power_up(); run_ms(9000);
    CHECK(strstr(ask(""), "@sa state running") != 0);
    node[2].state = PS_NS_IDLE; node[2].session = 0;                  /* (0,1) restarted: nothing loaded */
    run_ms(12000);
    CHECK_EQ(root.loads, 2); CHECK_EQ(root.starts, 2);
    CHECK(strstr(ask(""), "redeploys 1") != 0 && strstr(said, "@sa state running") != 0);
    /* a checkpoint is written once a minute, so a power cut loses a minute at most */
    run_ms(70000);
    CHECK(strstr(ask("log 1"), "state running reason none") != 0);
    CHECK(strstr(ask("stop"), "@sa state stopping") != 0);
    run_ms(100);
    CHECK(strstr(ask("log 1"), "state halted") != 0);

    /* ---- nodes that restart now and then do not end a run: only five restarts in a row do ---- */
    power_up(); run_ms(9000);
    CHECK(strstr(ask(""), "@sa state running") != 0);
    for (unsigned k = 0; k < 8; k++) {                                /* eight restarts, over a minute of good running after each */
        node[k % 4u].state = PS_NS_IDLE; node[k % 4u].session = 0;
        run_ms(12000 + 70000);
    }
    CHECK(strstr(ask(""), "@sa state running") != 0 && strstr(said, "redeploys 8") != 0);
    CHECK_EQ(root.loads, 9);
    for (unsigned k = 0; k < 4; k++) {                                /* then one after another, as soon as it runs again */
        node[2].state = PS_NS_IDLE; node[2].session = 0;
        run_ms(12000);
        CHECK(strstr(ask(""), "@sa state running") != 0);
    }
    CHECK(strstr(ask(""), "redeploys 12") != 0);
    node[2].state = PS_NS_IDLE; node[2].session = 0;                  /* the fifth in a row */
    run_ms(12000);
    CHECK(strstr(ask(""), "@sa failed nodes-kept-restarting") != 0);
    CHECK_EQ(root.loads, 13);                                         /* it was not loaded a fourteenth time */
    CHECK_EQ(sa_light(now), SA_LIGHT_FAILED);
    CHECK(strstr(ask("log 1"), "state failed reason nodes-kept-restarting") != 0 && strstr(said, "redeploys 13") != 0);

    /* ---- a node that never comes back: it gives up, and says why ---- */
    power_up(); node[3].dead = true; run_ms(40000);
    CHECK(strstr(ask(""), "@sa failed nodes-missing 1,1\r\n") != 0);       /* and which node */
    CHECK(strstr(ask("nodes"), "@sa node 0 0 running session 0") != 0 && strstr(said, "@sa node 1 1 silent session 0") != 0 && strstr(said, "@sa nodes end") != 0);
    CHECK_EQ(sa_light(now), SA_LIGHT_FAILED);
    CHECK(strstr(ask("log 1"), "state failed reason nodes-missing") != 0);
    /* a root that does not answer */
    power_up(); root.deaf = true; run_ms(20000);
    CHECK(strstr(ask(""), "@sa failed load") != 0);

    /* ---- a power cut at any moment of a deployment leaves a sound one: the old or the new ---- */
    for (unsigned cut = 1; cut < 400; cut++) {
        memset(flash, 0xFF, sizeof flash);
        power_up();
        CHECK(strstr(deploy(0, 111, SRC), "@sa ok seq 1") != 0);
        cut_after = cut; flash_ops = 0;
        bool finished = false;
        if (!setjmp(power_cut)) { finished = strstr(deploy(SA_FLAG_AUTO, 222, SRC), "@sa ok seq 2") != 0; }
        power_up();
        const char *r = ask("");
        bool old = strstr(r, "cfg 1 ") && strstr(r, "stop 111"), new = strstr(r, "cfg 2 ") && strstr(r, "stop 222");
        CHECK(old || new);
        if (finished) { CHECK(new); break; }
    }

    /* ---- the log is a ring: it wraps, and the newest summaries are still read back in order ---- */
    memset(flash, 0xFF, sizeof flash);
    power_up();
    deploy(0, 20, SRC);
    for (unsigned k = 0; k < 1100; k++) { ask("run"); run_ms(4600); }
    { const char *r = ask("log 3");
      CHECK(strstr(r, "run 1100 state stopped") != 0 && strstr(r, "run 1099 state stopped") != 0 && strstr(r, "run 1098 ") != 0);
      CHECK(strstr(r, "run 1097 ") == 0); }
    power_up();                                                       /* the end of the log is found again after power-up */
    ask("run"); run_ms(4600);
    CHECK(strstr(ask("log 2"), "run 1101 state stopped") != 0 && strstr(said, "run 1100 state stopped") != 0);
    CHECK(erases < 400);                                              /* a sector is erased once for every sixteen summaries */

    /* ---- clear ---- */
    CHECK(strstr(ask("clear"), "@sa state none") != 0);
    power_up();
    CHECK(strstr(ask(""), "@sa state none") != 0);
    CHECK(strstr(ask("log 1"), "run 1101") != 0);                     /* the log is kept until it is cleared too */
    ask("clear log");
    CHECK(strncmp(ask("log 1"), "@sa log end", 11) == 0);

    /* ---- what is refused ---- */
    CHECK(strstr(ask("begin 0 300 0 99999 0 1 x"), "@err sa: the experiment must be at most 4096 words, and it and its source must fit") != 0);
    blob[7] ^= 1u;
    CHECK(strstr(deploy(0, 0, SRC), "@err sa:") != 0);                /* a blob whose CRC is wrong */
    blob[7] ^= 1u;
    CHECK(strstr(deploy(SA_FLAG_ENV, 0, SRC), "@err sa: the experiment has no environment") != 0);
    CHECK(strstr(ask(""), "@sa state none") != 0);

    /* ---- a cart-pole whose pole falls in the first moments: the nodes are stopped then, not two
     * seconds later (nothing here pushes the cart, so the pole falls by itself) ---- */
    load_blob(argv[1], "tools__cartpole__cartpole_signed");
    { uint8_t t[6] = { 0 }; uint32_t g = 100000u + now;              /* a node's TICK: the global step is 100000 ahead of the controller's */
      t[0] = (uint8_t)g; t[1] = (uint8_t)(g >> 8); t[2] = (uint8_t)(g >> 16); t[3] = (uint8_t)(g >> 24);
      env_on_tick(0, t, sizeof t, now, 1); }
    CHECK(strstr(deploy(SA_FLAG_ENV, 5000, SRC), "@sa ok") != 0);
    power_up(); ask("run");
    { uint32_t stops = root.stops, t0 = now, fell_at = 0;
      for (unsigned k = 0; k < 8000; k++) { run_ms(1); if (!fell_at && root.stops > stops) fell_at = now; }
      CHECK(strstr(ask("log 1"), "state fell") != 0);
      unsigned long cp = 0; const char *c = strstr(said, "cp_steps "); if (c) cp = strtoul(c + 9, 0, 10);
      CHECK(cp > 0 && cp < 1500);                                      /* it fell early */
      CHECK(fell_at != 0 && fell_at - t0 < cp + 1500u);                /* and the nodes were told to stop about then */
      CHECK_EQ(sa_light(now) == SA_LIGHT_FELL || sa_light(now) == SA_LIGHT_OFF, 1); }
    return CHECK_DONE();
}
