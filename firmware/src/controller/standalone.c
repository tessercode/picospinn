/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Standalone runs: see standalone.h and docs/12-standalone.md.
 *
 * A deployment is the experiment blob, how to run it, and the JSON it was made from (so that
 * any computer can show what is on the tile). It is written to whichever of two slots does
 * not hold the current one, with a higher sequence number, so a power cut during a write
 * leaves the old deployment intact.
 *
 * A run is: wait for the four nodes, send the blob to the root as a host would
 * (!load, !w, !commit), wait until every node reports it loaded, !start, and if the
 * experiment has an environment start that too. Then watch: if a node restarts or goes
 * quiet, do it all again (a node that restarted has lost the experiment, and loading it
 * afresh is the only way to keep every node on the same step). What the run came to is
 * written to the log when it ends, and once a minute while it runs.
 *
 * Flash is never written while an environment is running: an erase holds interrupts off for
 * tens of milliseconds, and the controller would lose count of the steps.
 */
#include "standalone.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "picospinn/experiment.h"
#include "picospinn/nodestats.h"
#include "env.h"

#define NODES 4u
#define HEAD_MAGIC 0x41535350u          /* "PSSA" */
#define REC_MAGIC  0x4C535350u          /* "PSSL" */
#define HEAD_BYTES SA_PAGE              /* the header has the first page of a slot to itself */
#define BODY_MAX (SA_SLOT_BYTES - HEAD_BYTES)
#define LOG_PAGES (SA_LOG_SECTORS * SA_SECTOR / SA_PAGE)

#define BOOT_MS      4000u              /* by now the nodes have found each other, whatever they say */
#define NODES_MS     30000u             /* how long to wait for all four nodes */
#define REPLY_MS     2500u
#define LOADED_MS    10000u
#define SILENT_MS    4000u              /* a node that says nothing for this long has gone */
#define FINAL_MS     1500u              /* after a stop: wait this long for the nodes' last figures */
#define CHECKPOINT_MS 60000u
#define MAX_TRIES    3u
#define MAX_REDEPLOYS 5u                /* this many loads afresh in a row, and the run has failed */
#define STEADY_MS 60000u                 /* running this long after a load afresh ends the row */

typedef struct {
    uint32_t magic, version, seq, flags;
    uint32_t start_delay;               /* steps between !start and the first step */
    uint32_t stop_step;                 /* stop after this many steps; 0: run until told to stop */
    uint32_t blob_words, src_bytes;
    uint32_t deployed;                  /* the host's clock when it was deployed, seconds since 1970 */
    char name[32];
    uint32_t body_crc;                  /* of the blob's bytes and then the source */
    uint32_t head_crc;                  /* of everything before this field */
} head_t;

enum { R_RUNNING = 1, R_STOPPED, R_ENDED, R_FELL, R_FAILED, R_HALTED };
static const char *const R_NAME[] = { "?", "running", "stopped", "ended", "fell", "failed", "halted" };
enum { WHY_NONE, WHY_NODES, WHY_LOAD, WHY_START, WHY_ENV, WHY_REDEPLOYS, WHY_BLOB };
static const char *const WHY_NAME[] = { "none", "nodes-missing", "load", "start", "environment", "nodes-kept-restarting", "bad-experiment" };

/* one summary: 256 bytes in the log */
typedef struct {
    uint32_t magic, seq, cfg_seq, run;
    uint8_t state, reason, redeploys, session;
    uint32_t steps, exp_id;
    uint32_t cp_steps; int32_t cp_x, cp_theta;
    struct { uint8_t state, session; uint16_t overruns, busy_max, late; } node[NODES];
    struct { uint8_t node, id; uint16_t n; uint32_t spikes; } pop[NODES * PS_NS_MAX_POPS];
    uint8_t npop, pad[3];
    uint32_t crc;                       /* of everything before this field */
} rec_t;
_Static_assert(sizeof(rec_t) <= SA_PAGE, "a summary is one page");
_Static_assert(sizeof(head_t) <= HEAD_BYTES, "the header is one page");

enum { S_NONE, S_HELD, S_OFF, S_YIELDED, S_WAIT, S_LOAD, S_LOADED, S_START, S_ENV, S_RUN, S_STOPPING, S_DONE, S_FAILED };
static const char *const S_NAME[] = { "none", "held", "off", "yielded", "waiting", "loading", "loading", "starting", "starting", "running",
                                      "stopping", "done", "failed" };
enum { X_NONE, X_READY, X_ACK, X_SESSION, X_START };

static head_t cfg; static bool cfg_ok; static uint32_t cfg_slot;
static uint32_t blob[SA_MAX_WORDS];
static uint32_t log_next, log_seq;      /* the next page of the log to write, and its record number */
static bool held;

static int state = S_NONE;
static uint32_t t_boot, t_state, t_sent, t_checkpoint;
static uint32_t t_load; static bool load_shown;      /* when loading last began, for the light */
static int expect; static uint32_t next_word;
static unsigned tries, redeploys;        /* redeploys: in this run, for its summary */
static unsigned streak;                 /* redeploys in a row, with no good spell of running between them */
static uint32_t run_no, session, start_step, t_started;
static uint8_t end_state, end_reason;
static uint8_t missing;                 /* with WHY_NODES: the nodes that were not heard from, a bit each */

static ps_node_stats_t stats[NODES], final[NODES];
static uint32_t stats_at[NODES]; static bool have_stats[NODES], have_final[NODES];
static uint32_t late_before[NODES]; static bool have_before[NODES];   /* a node's count of late steps when the run began */
static uint32_t now;

static char rx[96]; static unsigned rxn;

/* ---------------------------------------------------------------- flash: the deployment */

static uint32_t head_crc(const head_t *h) { return sa_crc32((const uint8_t *)h, (uint32_t)offsetof(head_t, head_crc)); }

/* Read the header of a slot; true if it and its body are sound (the body is left in the scratch buffer). */
static bool slot_read(uint32_t slot, head_t *h) {
    uint32_t cap = 0; uint8_t *buf = sa_scratch(&cap);
    sa_flash_read(slot * SA_SLOT_BYTES, h, sizeof *h);
    if (!buf || h->magic != HEAD_MAGIC || h->version != 1u || h->head_crc != head_crc(h)) return false;
    uint32_t body = h->blob_words * 4u + h->src_bytes;
    if (!h->blob_words || h->blob_words > SA_MAX_WORDS || body > BODY_MAX || body > cap) return false;
    sa_flash_read(slot * SA_SLOT_BYTES + HEAD_BYTES, buf, body);
    return sa_crc32(buf, body) == h->body_crc;
}

static void find_deployment(void) {
    head_t h[2]; bool ok[2];
    for (uint32_t s = 0; s < 2; s++) ok[s] = slot_read(s, &h[s]);
    cfg_ok = ok[0] || ok[1];
    if (!cfg_ok) return;
    cfg_slot = ok[0] && (!ok[1] || h[0].seq > h[1].seq) ? 0u : 1u;
    cfg = h[cfg_slot];
    cfg.name[sizeof cfg.name - 1] = 0;
}

/* Write a deployment (header h, body in buf) to the slot that is not the current one. */
static void slot_write(head_t *h, const uint8_t *buf) {
    uint32_t slot = cfg_ok ? 1u - cfg_slot : 0u;
    uint32_t body = h->blob_words * 4u + h->src_bytes;
    uint8_t page[SA_PAGE];
    h->magic = HEAD_MAGIC; h->version = 1u; h->seq = cfg_ok ? cfg.seq + 1u : 1u;
    h->body_crc = sa_crc32(buf, body);
    h->head_crc = head_crc(h);
    uint32_t total = HEAD_BYTES + body, sectors = (total + SA_SECTOR - 1u) / SA_SECTOR;
    sa_flash_erase(slot * SA_SLOT_BYTES, sectors * SA_SECTOR);
    /* the body first and the header last: until the header is there, the slot does not count */
    for (uint32_t off = 0; off < body; off += SA_PAGE) {
        uint32_t n = body - off < SA_PAGE ? body - off : SA_PAGE;
        memset(page, 0xFF, sizeof page); memcpy(page, buf + off, n);
        sa_flash_program(slot * SA_SLOT_BYTES + HEAD_BYTES + off, page, SA_PAGE);
    }
    memset(page, 0xFF, sizeof page); memcpy(page, h, sizeof *h);
    sa_flash_program(slot * SA_SLOT_BYTES, page, SA_PAGE);
    cfg = *h; cfg_slot = slot; cfg_ok = true;
    cfg.name[sizeof cfg.name - 1] = 0;
}

/* ---------------------------------------------------------------- flash: the log */

static bool rec_read(uint32_t page, rec_t *r) {
    sa_flash_read(SA_LOG_OFF + page * SA_PAGE, r, sizeof *r);
    return r->magic == REC_MAGIC && r->crc == sa_crc32((const uint8_t *)r, (uint32_t)offsetof(rec_t, crc));
}

static void find_log_end(void) {
    rec_t r; bool any = false; uint32_t newest = 0, at = 0;
    for (uint32_t p = 0; p < LOG_PAGES; p++) {
        struct { uint32_t magic, seq; } peek;
        sa_flash_read(SA_LOG_OFF + p * SA_PAGE, &peek, sizeof peek);
        if (peek.magic != REC_MAGIC || !rec_read(p, &r)) continue;
        if (!any || (int32_t)(r.seq - newest) > 0) { newest = r.seq; at = p; any = true; }
    }
    log_next = any ? (at + 1u) % LOG_PAGES : 0u;
    log_seq = any ? newest + 1u : 1u;
    run_no = 0;
    if (any && cfg_ok && rec_read(at, &r) && r.cfg_seq == cfg.seq) run_no = r.run;
}

static void log_write(rec_t *r) {
    uint8_t page[SA_PAGE];
    uint32_t off = SA_LOG_OFF + log_next * SA_PAGE;
    /* a page that is not blank (the ring has come round, or a write was cut short): clear its sector */
    sa_flash_read(off, page, sizeof page);
    bool blank = true;
    for (unsigned k = 0; k < sizeof page; k++) if (page[k] != 0xFF) blank = false;
    if (!blank || log_next % (SA_SECTOR / SA_PAGE) == 0u) {
        uint32_t sector = off & ~(SA_SECTOR - 1u);
        /* keep the records before this one in the sector, if the page was reached mid-sector */
        static uint8_t keep[SA_SECTOR];
        uint32_t before = off - sector;
        if (before) sa_flash_read(sector, keep, before);
        sa_flash_erase(sector, SA_SECTOR);
        for (uint32_t k = 0; k < before; k += SA_PAGE) sa_flash_program(sector + k, keep + k, SA_PAGE);
    }
    r->magic = REC_MAGIC; r->seq = log_seq++;
    r->crc = sa_crc32((const uint8_t *)r, (uint32_t)offsetof(rec_t, crc));
    memset(page, 0xFF, sizeof page); memcpy(page, r, sizeof *r);
    sa_flash_program(off, page, SA_PAGE);
    log_next = (log_next + 1u) % LOG_PAGES;
}

/* What the run has come to, from the nodes' latest figures (their last ones, if they have sent them). */
static void summarise(uint8_t st, uint8_t why) {
    rec_t r; memset(&r, 0, sizeof r);
    r.cfg_seq = cfg.seq; r.run = run_no; r.state = st; r.reason = why;
    r.redeploys = (uint8_t)redeploys; r.session = (uint8_t)session;
    for (unsigned i = 0; i < NODES; i++) {
        const ps_node_stats_t *s = have_final[i] ? &final[i] : &stats[i];
        if (!have_final[i] && !have_stats[i]) continue;
        r.node[i].state = s->state; r.node[i].session = s->session;
        /* the steps begun late in this run: the node counts them from its own power-up */
        uint32_t over = have_before[i] && s->overruns >= late_before[i] ? s->overruns - late_before[i] : s->overruns;
        r.node[i].overruns = (uint16_t)(over > 65535u ? 65535u : over); r.node[i].busy_max = (uint16_t)s->busy_max; r.node[i].late = (uint16_t)s->late;
        if (s->steps > r.steps) r.steps = s->steps;
        if (s->exp_id) r.exp_id = s->exp_id;
        for (uint8_t k = 0; k < s->npops && r.npop < NODES * PS_NS_MAX_POPS; k++) {
            r.pop[r.npop].node = (uint8_t)i; r.pop[r.npop].id = s->pop[k].id; r.pop[r.npop].n = s->pop[k].n; r.pop[r.npop].spikes = s->pop[k].spikes;
            r.npop++;
        }
    }
    if (cfg.flags & SA_FLAG_ENV) { bool failed; env_result(&r.cp_steps, &failed, &r.cp_x, &r.cp_theta); }
    log_write(&r);
}

/* ---------------------------------------------------------------- a run */

static void quiet(const char *fmt, ...) { (void)fmt; }

static void enter(int s) { state = s; t_state = now; }

static void fail(uint8_t why) {
    end_state = R_FAILED; end_reason = why;
    missing = 0;
    if (why == WHY_NODES) for (unsigned i = 0; i < NODES; i++) if (!have_stats[i] || now - stats_at[i] > SILENT_MS) missing |= (uint8_t)(1u << i);
    if (cfg_ok) summarise(R_FAILED, why);
    enter(S_FAILED);
}

/* (what is awaited is set first: a test's root answers before sa_send_root returns) */
static void send(const char *line, int then) { expect = then; t_sent = now; sa_send_root(line); }

static void send_words(void) {
    char line[128]; int n = snprintf(line, sizeof line, "!w %lx", (unsigned long)next_word);
    uint32_t end = next_word + 8u < cfg.blob_words ? next_word + 8u : cfg.blob_words;
    for (uint32_t i = next_word; i < end; i++) n += snprintf(line + n, sizeof line - (size_t)n, " %lx", (unsigned long)blob[i]);
    snprintf(line + n, sizeof line - (size_t)n, "\n");
    next_word = end;
    send(line, X_ACK);
}

static void begin_load(void) {
    char line[48];
    sa_flash_read(cfg_slot * SA_SLOT_BYTES + HEAD_BYTES, blob, cfg.blob_words * 4u);
    if (ps_exp_check(blob, cfg.blob_words) != PS_EXP_OK) { fail(WHY_BLOB); return; }
    memset(have_final, 0, sizeof have_final);
    memset(have_before, 0, sizeof have_before);
    next_word = 0;
    snprintf(line, sizeof line, "!load %lu %lu\n", (unsigned long)ps_exp_id(blob), (unsigned long)cfg.blob_words);
    enter(S_LOAD); t_load = now; load_shown = true;
    send(line, X_READY);
}

static void retry_load(void) {
    if (++tries >= MAX_TRIES) fail(WHY_LOAD);
    else begin_load();
}

/* Begin a run: wait for the nodes first. */
static void begin(void) {
    tries = 0; redeploys = 0; streak = 0; end_state = 0; end_reason = 0;
    run_no++;
    enter(S_WAIT);
}

/* A node has restarted or gone quiet: stop what is left and load the experiment afresh. */
static void redeploy(void) {
    if ((cfg.flags & SA_FLAG_ENV) && env_active()) env_stop(quiet);
    redeploys++;
    if (++streak >= MAX_REDEPLOYS) { sa_send_root("!stop\n"); fail(WHY_REDEPLOYS); return; }     /* the fifth in a row: give up */
    sa_send_root("!stop\n");
    tries = 0;
    enter(S_WAIT);
}

static void stop_run(uint8_t how) {
    end_state = how; end_reason = WHY_NONE;
    if ((cfg.flags & SA_FLAG_ENV) && env_active()) env_stop(quiet);
    memset(have_final, 0, sizeof have_final);
    sa_send_root("!stop\n");
    enter(S_STOPPING);
}

static void reply(const char *line) {
    if (state != S_LOAD && state != S_START) return;
    if (!strncmp(line, "@err", 4)) {
        /* busy: the root is still handing out something else; anything else: start the load again */
        if (state != S_LOAD) fail(WHY_START);
        else if (strstr(line, "busy")) { t_sent = now; expect = X_NONE; }
        else retry_load();
        return;
    }
    if (expect == X_READY && !strcmp(line, "@ready")) send_words();
    else if (expect == X_ACK && !strncmp(line, "@ack ", 5)) {
        if (strtoul(line + 5, 0, 16) != next_word) { retry_load(); return; }
        if (next_word < cfg.blob_words) send_words(); else send("!commit\n", X_SESSION);
    }
    else if (expect == X_SESSION && !strncmp(line, "@session ", 9)) { session = (uint32_t)strtoul(line + 9, 0, 10); expect = X_NONE; enter(S_LOADED); }
    else if (expect == X_START && !strncmp(line, "@start ", 7)) {
        const char *sp = strchr(line + 7, ' ');
        start_step = sp ? (uint32_t)strtoul(sp + 1, 0, 10) : 0;
        expect = X_NONE; t_started = now + cfg.start_delay;
        enter((cfg.flags & SA_FLAG_ENV) ? S_ENV : S_RUN);
        t_checkpoint = now;
    }
}

void sa_on_root_text(const uint8_t *p, size_t n) {
    for (size_t k = 0; k < n; k++) {
        char c = (char)p[k];
        if (c == '\r' || c == '\n') {
            /* a copy, and the buffer emptied first: answering may bring the next line at once (in a test) */
            char line[sizeof rx];
            rx[rxn] = 0; rxn = 0;
            memcpy(line, rx, sizeof line);
            if (line[0] == '@') reply(line);
        } else if (rxn < sizeof rx - 1) rx[rxn++] = c;
    }
}

void sa_on_stats(unsigned node, const uint8_t *p, size_t n) {
    ps_node_stats_t s;
    if (node >= NODES || !ps_node_stats_decode(p, n, &s)) return;
    if (s.state == PS_NS_FINAL) {
        /* only the end of our own run: what the nodes were running before (the built-in ring,
         * after power-up) also ends with one of these, when our experiment replaces it */
        if (s.session == session && (state == S_RUN || state == S_STOPPING)) { final[node] = s; have_final[node] = true; }
        return;
    }
    if (s.state == PS_NS_RUNNING && !have_before[node] && (state == S_RUN || state == S_ENV || state == S_START)) {
        late_before[node] = s.overruns; have_before[node] = true;
    }
    stats[node] = s; stats_at[node] = now; have_stats[node] = true;
}

void sa_view(const char **name, bool *autorun, const char **st) {
    *name = state == S_NONE ? "" : cfg.name; *autorun = (cfg.flags & SA_FLAG_AUTO) != 0; *st = S_NAME[state];
}

bool sa_world_held(void) { return (cfg.flags & SA_FLAG_ENV) && state >= S_LOADED && state <= S_ENV; }

void sa_host_took_over(void) {
    if (state >= S_WAIT && state <= S_STOPPING) {
        if ((cfg.flags & SA_FLAG_ENV) && env_active()) env_stop(quiet);
        enter(S_YIELDED);
    }
}

void sa_init(uint32_t now_ms) {
    now = t_boot = t_state = now_ms;
    memset(have_stats, 0, sizeof have_stats);       /* nothing has been heard from the nodes yet */
    find_deployment();
    find_log_end();
    held = sa_hold_jumper();
    if (!cfg_ok) state = S_NONE;
    else if (held) state = S_HELD;
    else if (!(cfg.flags & SA_FLAG_AUTO)) state = S_OFF;
    else begin();
}

/* Every node has found its place and holds an experiment (after power-up, the built-in ring). The
 * root starts that ring by itself about three seconds later, and a load before then keeps it from
 * ever running, so this is the moment to load. */
static bool nodes_placed(void) {
    for (unsigned i = 0; i < NODES; i++)
        if (!have_stats[i] || now - stats_at[i] > SILENT_MS || stats[i].state == PS_NS_IDLE) return false;
    return true;
}

static bool all_nodes(uint8_t want, bool same_session) {
    for (unsigned i = 0; i < NODES; i++) {
        if (!have_stats[i] || now - stats_at[i] > SILENT_MS) return false;
        if (same_session && (stats[i].session != session || stats[i].state != want)) return false;
    }
    return true;
}

void sa_task(uint32_t now_ms, say_t say) {
    (void)say;
    now = now_ms;
    switch (state) {
    case S_WAIT:
        if (now - t_state >= 500u && (nodes_placed() || (now - t_boot >= BOOT_MS && all_nodes(0, false)))) begin_load();
        else if (now - t_state > NODES_MS) fail(WHY_NODES);
        break;
    case S_LOAD:
        if (expect == X_NONE && now - t_sent > 500u) begin_load();             /* the root was busy */
        else if (expect != X_NONE && now - t_sent > REPLY_MS) retry_load();
        break;
    case S_LOADED:
        if (all_nodes(PS_NS_LOADED, true)) {
            char line[32];
            if ((cfg.flags & SA_FLAG_ENV) && !env_load_blob(blob, cfg.blob_words)) { fail(WHY_ENV); break; }
            snprintf(line, sizeof line, "!start %lu\n", (unsigned long)cfg.start_delay);
            enter(S_START);
            send(line, X_START);
        } else if (now - t_state > LOADED_MS) retry_load();
        break;
    case S_START:
        if (now - t_sent > REPLY_MS) fail(WHY_START);
        break;
    case S_ENV:
        /* the environment needs the global step, which the nodes tell the controller now and then */
        if (env_start(start_step, cfg.stop_step ? cfg.stop_step : 0xFFFFFFF0u)) enter(S_RUN);
        else if ((int32_t)(now - t_started) > 0) fail(WHY_ENV);                 /* too late: the nodes have begun */
        break;
    case S_RUN: {
        /* the environment's end is the controller's own knowledge and needs no waiting: a pole that
         * falls in the first moments stops the nodes then, not two seconds later */
        if ((cfg.flags & SA_FLAG_ENV) && !env_active()) {
            uint32_t steps; bool failed; int32_t x, th;
            env_result(&steps, &failed, &x, &th);
            stop_run(failed ? R_FELL : R_ENDED);
            break;
        }
        if ((int32_t)(now - t_started) < 2000) break;                           /* give every node time to begin */
        bool lost = false;
        for (unsigned i = 0; i < NODES; i++)
            if (now - stats_at[i] > SILENT_MS || stats[i].session != session || stats[i].state != PS_NS_RUNNING) lost = true;
        if (lost) { redeploy(); break; }
        if (streak && now - t_started >= STEADY_MS) streak = 0;                 /* it has run well since: the next loss is a first one again */
        if (cfg.flags & SA_FLAG_ENV) {
            if (!env_active()) {                        /* the environment has ended the run */
                uint32_t steps; bool failed; int32_t x, th;
                env_result(&steps, &failed, &x, &th);
                stop_run(failed ? R_FELL : R_ENDED);
            }
        } else {
            if (cfg.stop_step && now - t_started >= cfg.stop_step) { stop_run(R_STOPPED); break; }
            if (now - t_checkpoint >= CHECKPOINT_MS) { t_checkpoint = now; summarise(R_RUNNING, WHY_NONE); }
        }
        break;
    }
    case S_STOPPING: {
        bool all = true;
        for (unsigned i = 0; i < NODES; i++) if (!have_final[i]) all = false;
        if (all || now - t_state > FINAL_MS) { summarise(end_state, end_reason); enter(S_DONE); }
        break;
    }
    default: break;
    }
}

/* ---------------------------------------------------------------- the status light */

uint32_t sa_light(uint32_t now_ms) {
    uint32_t t = now_ms - t_state;
    switch (state) {
    case S_HELD: case S_YIELDED: return SA_LIGHT_HELD;
    case S_WAIT: {
        uint32_t ph = t % 2000u, v = 1u + (ph < 1000u ? ph : 2000u - ph) * 11u / 1000u;    /* 1..12 */
        return v << 16 | v << 8 | v;
    }
    case S_LOAD: case S_LOADED: case S_START: case S_ENV: return SA_LIGHT_LOADING;
    case S_RUN: if (load_shown && now_ms - t_load < SA_LIGHT_LOAD_MS) return SA_LIGHT_LOADING;     /* loading takes too little time to see */
        return SA_LIGHT_RUNNING;
    case S_STOPPING: return SA_LIGHT_RUNNING;
    case S_DONE: return t % 2000u >= 1000u ? SA_LIGHT_OFF : end_state == R_FELL ? SA_LIGHT_FELL : SA_LIGHT_DONE;
    case S_FAILED: return SA_LIGHT_FAILED;
    default: return SA_LIGHT_OFF;
    }
}

/* ---------------------------------------------------------------- the console */

static head_t incoming; static uint32_t in_bytes, in_have; static bool in_open;
void sa_scratch_lost(void) { in_open = false; }

static int hexval(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }

static void status(say_t say) {
    if (!cfg_ok) { say("@sa state none held %u\r\n", held); return; }
    uint32_t steps = 0;
    for (unsigned i = 0; i < NODES; i++) if (have_stats[i] && stats[i].steps > steps) steps = stats[i].steps;
    say("@sa state %s auto %u held %u cfg %lu name %s words %lu src %lu delay %lu stop %lu env %u deployed %lu run %lu steps %lu redeploys %u session %lu\r\n",
        S_NAME[state], (unsigned)(cfg.flags & SA_FLAG_AUTO), held, (unsigned long)cfg.seq, cfg.name[0] ? cfg.name : "-",
        (unsigned long)cfg.blob_words, (unsigned long)cfg.src_bytes, (unsigned long)cfg.start_delay, (unsigned long)cfg.stop_step,
        (unsigned)((cfg.flags & SA_FLAG_ENV) != 0), (unsigned long)cfg.deployed, (unsigned long)run_no,
        (unsigned long)(state == S_RUN ? steps : 0), redeploys, (unsigned long)session);
    if (state == S_FAILED) {            /* "@sa failed nodes-missing 0,1": the reason, then the nodes that were not heard from */
        char who[8 * NODES + 1]; size_t n = 0; who[0] = 0;
        for (unsigned i = 0; i < NODES; i++) if (missing >> i & 1u) n += (size_t)snprintf(who + n, sizeof who - n, " %u,%u", i % 2u, i / 2u);
        say("@sa failed %s%s\r\n", WHY_NAME[end_reason], who);
    }
}

static void print_log(uint32_t count, say_t say) {
    static rec_t r;
    for (uint32_t k = 1; k <= LOG_PAGES && count; k++) {
        uint32_t page = (log_next + LOG_PAGES - k) % LOG_PAGES;
        if (!rec_read(page, &r)) break;
        count--;
        say("@sa rec %lu cfg %lu run %lu state %s reason %s steps %lu redeploys %u exp %lu cp_steps %lu cp_x %ld cp_theta %ld\r\n",
            (unsigned long)r.seq, (unsigned long)r.cfg_seq, (unsigned long)r.run, R_NAME[r.state <= R_HALTED ? r.state : 0],
            WHY_NAME[r.reason <= WHY_BLOB ? r.reason : 0], (unsigned long)r.steps, r.redeploys, (unsigned long)r.exp_id,
            (unsigned long)r.cp_steps, (long)r.cp_x, (long)r.cp_theta);
        for (unsigned i = 0; i < NODES; i++)
            say("@sa node %lu %u %u state %u session %u overruns %u busy_max %u late %u\r\n", (unsigned long)r.seq, i % 2u, i / 2u,
                r.node[i].state, r.node[i].session, r.node[i].overruns, r.node[i].busy_max, r.node[i].late);
        for (unsigned i = 0; i < r.npop; i++)
            say("@sa pop %lu %u %u %u %u %lu\r\n", (unsigned long)r.seq, r.pop[i].node % 2u, r.pop[i].node / 2u, r.pop[i].id, r.pop[i].n,
                (unsigned long)r.pop[i].spikes);
    }
    say("@sa log end\r\n");
}

void sa_command(char *args, say_t say) {
    char *cmd = strtok(args, " ");
    bool running = state >= S_WAIT && state <= S_STOPPING;
    if (!cmd) { status(say); return; }
    if (!strcmp(cmd, "begin")) {
        /* begin FLAGS DELAY STOP WORDS SRCBYTES UNIXTIME NAME */
        char *a[7]; for (int k = 0; k < 7; k++) a[k] = strtok(0, " ");
        if (!a[5]) { say("@err sa begin FLAGS DELAY STOP WORDS SRCBYTES TIME [NAME]\r\n"); return; }
        if (running) { say("@err sa: a standalone run is in progress (!sa stop)\r\n"); return; }
        memset(&incoming, 0, sizeof incoming);
        incoming.flags = (uint32_t)strtoul(a[0], 0, 0); incoming.start_delay = (uint32_t)strtoul(a[1], 0, 0);
        incoming.stop_step = (uint32_t)strtoul(a[2], 0, 0); incoming.blob_words = (uint32_t)strtoul(a[3], 0, 0);
        incoming.src_bytes = (uint32_t)strtoul(a[4], 0, 0); incoming.deployed = (uint32_t)strtoul(a[5], 0, 0);
        if (a[6]) strncpy(incoming.name, a[6], sizeof incoming.name - 1);
        if (incoming.start_delay < 300u) incoming.start_delay = 300u;
        in_bytes = incoming.blob_words * 4u + incoming.src_bytes;
        uint32_t cap = 0;                           /* (the size checked before the scratch is taken, which loses what was in it) */
        bool fits = incoming.blob_words && incoming.blob_words <= SA_MAX_WORDS && in_bytes <= BODY_MAX;
        if (fits && !sa_scratch(&cap)) { say("@err sa: not while an experiment's world is running or starting (!stop)\r\n"); in_open = false; return; }
        if (!fits || in_bytes > cap) {
            say("@err sa: the experiment must be at most %u words, and it and its source must fit %lu bytes\r\n", SA_MAX_WORDS,
                (unsigned long)BODY_MAX);
            in_open = false; return;
        }
        in_have = 0; in_open = true;
        say("@sa ready %lu\r\n", (unsigned long)in_bytes);
    } else if (!strcmp(cmd, "d")) {
        char *a = strtok(0, " "), *h = strtok(0, " ");
        uint32_t cap = 0; uint8_t *buf = in_open ? sa_scratch(&cap) : 0;
        if (!in_open || !buf || !a || !h) { say("@err sa d\r\n"); in_open = false; return; }
        uint32_t off = (uint32_t)strtoul(a, 0, 16); size_t n = strlen(h) / 2u;
        if (off != in_have || off + n > in_bytes) { say("@err sa d: out of order at %lu\r\n", (unsigned long)in_have); in_open = false; return; }
        for (size_t k = 0; k < n; k++) {
            int hi = hexval(h[2 * k]), lo = hexval(h[2 * k + 1]);
            if (hi < 0 || lo < 0) { say("@err sa d: bad hex\r\n"); in_open = false; return; }
            buf[off + k] = (uint8_t)(hi << 4 | lo);
        }
        in_have += (uint32_t)n;
    } else if (!strcmp(cmd, "end")) {
        char *c = strtok(0, " ");
        uint32_t cap = 0; uint8_t *buf = in_open ? sa_scratch(&cap) : 0;
        if (!in_open || !buf || !c || in_have != in_bytes) { say("@err sa end: %lu of %lu bytes\r\n", (unsigned long)in_have, (unsigned long)in_bytes); in_open = false; return; }
        in_open = false;
        if (sa_crc32(buf, in_bytes) != (uint32_t)strtoul(c, 0, 16)) { say("@err sa: the data did not arrive whole (crc)\r\n"); return; }
        memcpy(blob, buf, incoming.blob_words * 4u);
        ps_exp_status_t st = ps_exp_check(blob, incoming.blob_words);
        if (st != PS_EXP_OK) { say("@err sa: %s\r\n", ps_exp_status_str(st)); return; }
        if ((incoming.flags & SA_FLAG_ENV) && !ps_exp_env(blob)) { say("@err sa: the experiment has no environment\r\n"); return; }
        if (running) { say("@err sa: a standalone run is in progress (!sa stop)\r\n"); return; }
        slot_write(&incoming, buf);
        run_no = 0;
        if (state == S_NONE || state == S_HELD || state == S_OFF || state == S_DONE || state == S_FAILED || state == S_YIELDED)
            state = held ? S_HELD : S_OFF;      /* it starts at the next power-up, or with !sa run */
        say("@sa ok seq %lu\r\n", (unsigned long)cfg.seq);
    } else if (!strcmp(cmd, "auto")) {
        char *a = strtok(0, " ");
        head_t h;
        if (!a || !cfg_ok) { say("@err sa auto 0|1 (with something deployed)\r\n"); return; }
        if ((running && (cfg.flags & SA_FLAG_ENV)) || env_active()) { say("@err sa: not while its environment is running\r\n"); return; }
        uint32_t cap = 0; uint8_t *buf = sa_scratch(&cap);
        if (!slot_read(cfg_slot, &h) || cap < BODY_MAX) { say("@err sa: the deployment cannot be read back\r\n"); return; }
        h.flags = (h.flags & ~SA_FLAG_AUTO) | (a[0] == '1' ? SA_FLAG_AUTO : 0u);
        slot_write(&h, buf);
        status(say);
    } else if (!strcmp(cmd, "run")) {
        if (!cfg_ok) { say("@err sa: nothing is deployed\r\n"); return; }
        if (!running) { t_boot = now - BOOT_MS; begin(); }
        status(say);
    } else if (!strcmp(cmd, "stop")) {
        if (state == S_RUN) stop_run(R_HALTED);
        else if (running) { sa_send_root("!stop\n"); enter(S_OFF); }
        status(say);
    } else if (!strcmp(cmd, "clear")) {
        char *a = strtok(0, " ");
        if (running) { say("@err sa: a standalone run is in progress (!sa stop)\r\n"); return; }
        if (a && !strcmp(a, "log")) {
            sa_flash_erase(SA_LOG_OFF, SA_LOG_SECTORS * SA_SECTOR);
            log_next = 0; log_seq = 1; run_no = 0;
        } else {
            sa_flash_erase(0, SA_SECTOR); sa_flash_erase(SA_SLOT_BYTES, SA_SECTOR);     /* the headers go; that is enough */
            cfg_ok = false; state = S_NONE;
        }
        status(say);
    } else if (!strcmp(cmd, "log")) {
        char *a = strtok(0, " ");
        print_log(a ? (uint32_t)strtoul(a, 0, 0) : 8u, say);
    } else if (!strcmp(cmd, "src")) {
        if (!cfg_ok) { say("@err sa: nothing is deployed\r\n"); return; }
        uint8_t chunk[64]; char hex[2 * sizeof chunk + 1];
        for (uint32_t off = 0; off < cfg.src_bytes; off += sizeof chunk) {
            uint32_t n = cfg.src_bytes - off < sizeof chunk ? cfg.src_bytes - off : (uint32_t)sizeof chunk;
            sa_flash_read(cfg_slot * SA_SLOT_BYTES + HEAD_BYTES + cfg.blob_words * 4u + off, chunk, n);
            for (uint32_t k = 0; k < n; k++) snprintf(hex + 2 * k, 3, "%02x", chunk[k]);
            say("@sa src %lx %s\r\n", (unsigned long)off, hex);
        }
        say("@sa src end %lu\r\n", (unsigned long)cfg.src_bytes);
    } else if (!strcmp(cmd, "nodes")) {
        /* what each node says of itself over its own wire to the controller, whatever the mesh is doing */
        static const char *const NS[] = { "idle", "loaded", "armed", "running", "loaded" };
        for (unsigned i = 0; i < NODES; i++) {
            bool heard = have_stats[i] && now - stats_at[i] <= SILENT_MS;
            say("@sa node %u %u %s session %u age %lu\r\n", i % 2u, i / 2u, heard ? NS[stats[i].state <= PS_NS_FINAL ? stats[i].state : 0] : "silent",
                heard ? stats[i].session : 0u, (unsigned long)(have_stats[i] ? now - stats_at[i] : 0u));
        }
        say("@sa nodes end\r\n");
    } else say("@err sa: begin | d | end | auto 0|1 | run | stop | clear [log] | log [N] | src | nodes\r\n");
}
