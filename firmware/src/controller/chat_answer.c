/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The chat's answers in plain words (chat_answer.h). Each read tool's output, as the console and the nodes
 * print it, said as a sentence or two. Anything unexpected, and every error, goes back as the raw lines.
 */
#include "chat_answer.h"
#include "chat.h"
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *const NODE[CHAT_NODES] = { "(0,0)", "(1,0)", "(0,1)", "(1,1)" };
#define ALL_NODES ((1u << CHAT_NODES) - 1u)

/* ---------------------------------------------------------------- reading the lines */
typedef struct { const char *t; size_t n, pos; } lines_t;

/* the next line, NUL-terminated in buf, without its node prefix (node: its index, or -1) */
static bool next_line(lines_t *L, char *buf, size_t cap, int *node) {
    if (L->pos >= L->n) return false;
    size_t i = L->pos, j = i;
    while (j < L->n && L->t[j] != '\n') j++;
    L->pos = j + 1;
    while (j > i && L->t[j - 1] == '\r') j--;
    *node = -1;
    if (j - i >= 2 && L->t[i] >= '0' && L->t[i] < (char)('0' + CHAT_NODES) && L->t[i + 1] == '|') { *node = L->t[i] - '0'; i += 2; }
    size_t m = j - i < cap - 1 ? j - i : cap - 1;
    memcpy(buf, L->t + i, m);
    buf[m] = 0;
    return true;
}

static bool starts(const char *l, const char *p) { return !strncmp(l, p, strlen(p)); }

/* the value after the word `key` (a whole word: spaces around it), or NULL */
static const char *val(const char *l, const char *key) {
    size_t k = strlen(key);
    for (const char *p = strstr(l, key); p; p = strstr(p + 1, key))
        if ((p == l || p[-1] == ' ') && p[k] == ' ') return p + k + 1;
    return 0;
}
static bool num(const char *l, const char *key, unsigned long *v) {
    const char *p = val(l, key);
    if (!p || *p < '0' || *p > '9') return false;
    *v = strtoul(p, 0, 10);
    return true;
}
static bool word(const char *l, const char *key, char *w, size_t cap) {
    const char *p = val(l, key);
    if (!p) return false;
    size_t n = 0;
    while (p[n] && p[n] != ' ' && n + 1 < cap) { w[n] = p[n]; n++; }
    w[n] = 0;
    return n > 0;
}
/* "(x,y)" at the start of s (after a keyword), as a node index; -1 if not one */
static int node_of(const char *s) {
    if (s[0] != '(' || s[2] != ',' || s[4] != ')' || s[1] < '0' || s[1] > '1' || s[3] < '0' || s[3] > '1') return -1;
    return (s[1] - '0') + 2 * (s[3] - '0');
}
static int node_xy(unsigned long x, unsigned long y) { return x <= 1 && y <= 1 ? (int)(x + 2u * y) : -1; }

/* ---------------------------------------------------------------- writing the answer */
typedef struct { char *b; size_t cap, n; } out_t;
static void put(out_t *o, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void put(out_t *o, const char *fmt, ...) {
    if (o->n + 1 >= o->cap) return;
    va_list ap; va_start(ap, fmt);
    int k = vsnprintf(o->b + o->n, o->cap - o->n, fmt, ap);
    va_end(ap);
    if (k > 0) o->n += (size_t)k < o->cap - o->n ? (size_t)k : o->cap - o->n - 1;
}
static void put_num(out_t *o, unsigned long v) {                   /* 48,106,657 */
    char d[24]; int n = snprintf(d, sizeof d, "%lu", v);
    for (int i = 0; i < n; i++) { put(o, "%c", d[i]); if ((n - i - 1) % 3 == 0 && i + 1 < n) put(o, ","); }
}
static void put_nodes(out_t *o, unsigned mask) {                    /* (0,0), (1,0) and (1,1) */
    unsigned total = (unsigned)__builtin_popcount(mask), k = 0;
    for (unsigned i = 0; i < CHAT_NODES; i++) {
        if (!(mask & (1u << i))) continue;
        put(o, "%s%s", k ? (k + 1 == total ? " and " : ", ") : "", NODE[i]);
        k++;
    }
}
/* "all 4 nodes" for every node of `of`, else the list */
static void put_which(out_t *o, unsigned mask, unsigned of, bool cap) {
    if (mask == of && __builtin_popcount(of) > 1) put(o, "%s %u nodes", cap ? "All" : "all", (unsigned)__builtin_popcount(of));
    else put_nodes(o, mask);
}
static void put_rate(out_t *o, unsigned long b) {
    if (b >= 1000000u && b % 100000u == 0) { if (b % 1000000u) put(o, "%lu.%lu Mbit/s", b / 1000000u, b / 100000u % 10u); else put(o, "%lu Mbit/s", b / 1000000u); }
    else if (b >= 1000u && b % 100u == 0) { if (b % 1000u) put(o, "%lu.%lu kbit/s", b / 1000u, b / 100u % 10u); else put(o, "%lu kbit/s", b / 1000u); }
    else put(o, "%lu bit/s", b);
}
static void put_bytes(out_t *o, unsigned long b) {
    if (b >= 1048576u) { unsigned long t = (b * 10u + 524288u) / 1048576u; if (t % 10u) put(o, "%lu.%lu MB", t / 10u, t % 10u); else put(o, "%lu MB", t / 10u); }
    else if (b >= 1024u) put(o, "%lu KB", (b + 512u) / 1024u);
    else put(o, "%lu bytes", b);
}
static void put_time(out_t *o, unsigned long ms) {
    unsigned long s = ms / 1000u;
    if (ms < 1000u) put(o, "%lu ms", ms);
    else if (s < 60u) put(o, "%lu s", s);
    else if (s < 3600u) { put(o, "%lu min", s / 60u); if (s % 60u) put(o, " %lu s", s % 60u); }
    else if (s < 86400u) { put(o, "%lu h", s / 3600u); if (s / 60u % 60u) put(o, " %lu min", s / 60u % 60u); }
    else put(o, "%lu days", s / 86400u);
}
static void put_missing(out_t *o, unsigned asked, unsigned answered) {
    unsigned m = asked & ~answered;
    if (!m) return;
    put(o, " No answer from ");
    put_nodes(o, m);
    put(o, " (powered off, or not running picospinn_exp?).");
}

/* states grouped: "(0,0) and (1,0) are running; (1,1) is silent" */
#define MAX_KINDS 6
typedef struct { char name[16]; unsigned mask; } kind_t;
typedef struct { kind_t k[MAX_KINDS]; unsigned n; } kinds_t;
static bool add_kind(kinds_t *K, const char *name, int node) {
    for (unsigned i = 0; i < K->n; i++) if (!strcmp(K->k[i].name, name)) { K->k[i].mask |= 1u << node; return true; }
    if (K->n == MAX_KINDS) return false;
    snprintf(K->k[K->n].name, sizeof K->k[K->n].name, "%s", name);
    K->k[K->n++].mask = 1u << node;
    return true;
}
static void put_kinds(out_t *o, const kinds_t *K, unsigned of) {
    for (unsigned i = 0; i < K->n; i++) {
        unsigned m = K->k[i].mask;
        if (i) put(o, "; ");
        put_which(o, m, of, i == 0);
        put(o, " %s %s", __builtin_popcount(m) > 1 ? "are" : "is", K->k[i].name);
    }
}

/* ---------------------------------------------------------------- one answer per tool */
#define LINE 240

static bool a_status(lines_t *L, out_t *o) {                       /* !ctrl */
    char l[LINE], sync[16] = "", power[8] = "", fw[24] = "";
    unsigned long steps = 0, frames, bad, bad_sum = 0;
    unsigned seen = 0, quiet = 0;
    bool ctrl = false; int nd;
    while (next_line(L, l, sizeof l, &nd)) {
        if (starts(l, "@ctrl ")) ctrl = word(l, "sync", sync, sizeof sync) && num(l, "steps", &steps) && word(l, "nodes", power, sizeof power) && word(l, "fw", fw, sizeof fw);
        else if (starts(l, "@chan ")) {
            int k = node_of(l + 6);
            if (k < 0 || !num(l, "frames", &frames) || !num(l, "bad", &bad)) return false;
            seen |= 1u << k; bad_sum += bad;
            if (!frames) quiet |= 1u << k;
        }
    }
    if (!ctrl) return false;
    if (!strcmp(sync, "on")) { put(o, "SYNC is on ("); put_num(o, steps); put(o, " steps)"); }
    else put(o, "SYNC is %s", !strcmp(sync, "BLOCKED") ? "blocked" : sync);
    put(o, "; node power is %s; controller firmware %s.", power, fw);
    if (seen) {
        if (!quiet) { put(o, " Frames have arrived from "); put_which(o, seen, seen, false); }
        else { put(o, " No frames yet from "); put_nodes(o, quiet); }
        if (bad_sum) { put(o, quiet ? "; " : ", "); put_num(o, bad_sum); put(o, " bad frame%s in all", bad_sum > 1 ? "s" : ""); }
        put(o, ".");
    }
    return true;
}

static bool a_power(lines_t *L, out_t *o) {                        /* !power */
    char l[LINE], st[8] = ""; int nd;
    unsigned long ms = 0;
    unsigned answered = 0, silent = 0;
    bool head = false, no_switch = false;
    while (next_line(L, l, sizeof l, &nd)) {
        if (starts(l, "@power node ")) {
            int k = node_of(l + 12);
            if (k < 0) return false;
            if (strstr(l, " answered ")) answered |= 1u << k;
            else if (strstr(l, " silent ")) silent |= 1u << k;
            else return false;
        } else if (starts(l, "@power on for ") || starts(l, "@power off for ")) {
            head = sscanf(l, "@power %7s for %lu ms", st, &ms) == 2;
            no_switch = strstr(l, "no switch") != 0;
        }
    }
    if (!head) return false;
    put(o, "Node power is %s (for ", st); put_time(o, ms); put(o, ")");
    if (strcmp(st, "on")) { put(o, "."); return true; }
    unsigned all = answered | silent;
    if (!silent && answered) { put(o, "; "); put_which(o, answered, all, false); put(o, " %s answered.", __builtin_popcount(answered) > 1 ? "have" : "has"); }
    else if (!answered && silent) put(o, "; no node has answered: is the FAULT LED lit (over-current) or the input above 5.7 V?");
    else if (silent) {
        put(o, "; "); put_nodes(o, silent);
        bool pl = __builtin_popcount(silent) > 1;
        put(o, " %s not answered: check %s fully in %s and %s picospinn_exp.", pl ? "have" : "has", pl ? "they sit" : "it sits",
            pl ? "their sockets" : "its socket", pl ? "run" : "runs");
    } else put(o, ".");
    if (no_switch) put(o, " This firmware is built for a tile with no node power switch, so the controller cannot turn the nodes off.");
    return true;
}

static bool a_link(lines_t *L, out_t *o) {                         /* !link */
    char l[LINE]; int nd;
    unsigned long baud[CHAT_NODES] = { 0 };
    unsigned seen = 0;
    while (next_line(L, l, sizeof l, &nd)) {
        if (!starts(l, "@link (")) continue;
        int k = node_of(l + 6);
        if (k < 0 || !num(l, "baud", &baud[k])) return false;
        seen |= 1u << k;
    }
    if (!seen) return false;
    bool same = true; unsigned first = (unsigned)__builtin_ctz(seen);
    for (unsigned k = 0; k < CHAT_NODES; k++) if ((seen & (1u << k)) && baud[k] != baud[first]) same = false;
    if (same) { put(o, seen == ALL_NODES ? "All 4 side channels run at " : "The side channel runs at "); put_rate(o, baud[first]); put(o, "."); return true; }
    put(o, "Side channels: ");
    for (unsigned k = 0, i = 0; k < CHAT_NODES; k++) if (seen & (1u << k)) { put(o, "%s%s at ", i++ ? ", " : "", NODE[k]); put_rate(o, baud[k]); }
    put(o, ".");
    return true;
}

static bool a_env(lines_t *L, out_t *o) {                          /* !env */
    char l[LINE]; int nd;
    while (next_line(L, l, sizeof l, &nd)) {
        if (!starts(l, "@env global ")) continue;
        char clock[16] = "", state[48] = "", blob[16] = "";
        unsigned long step, missing, inputs;
        if (!word(l, "global", clock, sizeof clock) || !num(l, "step", &step) || !num(l, "missing", &missing) || !num(l, "inputs", &inputs) ||
            !word(l, "blob", blob, sizeof blob))
            return false;
        const char *a = strstr(l, " | "), *b = a ? strstr(a + 3, " | ") : 0;     /* the second field: the environment's state */
        if (!a || !b || (size_t)(b - a - 3) >= sizeof state) return false;
        memcpy(state, a + 3, (size_t)(b - a - 3)); state[b - a - 3] = 0;
        put(o, "The environment is %s: step ", state); put_num(o, step); put(o, ", "); put_num(o, inputs);
        put(o, " inputs, "); if (missing) { put_num(o, missing); put(o, " missing."); } else put(o, "none missing.");
        if (strcmp(blob, "loaded")) put(o, " No environment program is loaded (%s).", blob);
        if (strcmp(clock, "known")) put(o, " The tile's global step is %s.", clock);
        return true;
    }
    return false;
}

static bool a_sa(lines_t *L, out_t *o) {                           /* !sa */
    char l[LINE]; int nd;
    while (next_line(L, l, sizeof l, &nd)) {
        if (!starts(l, "@sa state ")) continue;
        unsigned long held = 0, aut, run, steps;
        char st[16] = "", name[40] = "";
        word(l, "state", st, sizeof st);
        num(l, "held", &held);
        if (!strcmp(st, "none")) put(o, "No standalone deployment is stored.");
        else {
            if (!num(l, "auto", &aut) || !word(l, "name", name, sizeof name) || !num(l, "run", &run) || !num(l, "steps", &steps)) return false;
            put(o, "The standalone deployment \"%s\" is %s", name, st);
            if (!strcmp(st, "running")) { put(o, ": run %lu, ", run); put_num(o, steps); put(o, " steps"); }
            put(o, ". It %s.", aut ? "starts at every power-up" : "does not start by itself at power-up");
        }
        if (held) put(o, " The hold jumper kept it from starting at boot.");
        return true;
    }
    return false;
}

static bool a_sa_nodes(lines_t *L, out_t *o) {                     /* !sa nodes */
    char l[LINE]; int nd;
    kinds_t K = { .n = 0 };
    unsigned seen = 0; unsigned long session = 0; bool one_session = true, have_session = false;
    while (next_line(L, l, sizeof l, &nd)) {
        if (!starts(l, "@sa node ")) continue;
        unsigned long x, y, ses; char st[16];
        if (sscanf(l, "@sa node %lu %lu %15s", &x, &y, st) != 3 || !num(l, "session", &ses)) return false;
        int k = node_xy(x, y);
        if (k < 0 || !add_kind(&K, st, k)) return false;
        seen |= 1u << k;
        if (strcmp(st, "silent")) { if (have_session && ses != session) one_session = false; session = ses; have_session = true; }
    }
    if (!seen) return false;
    put_kinds(o, &K, seen);
    if (have_session && one_session) put(o, " (session %lu)", session);
    put(o, ".");
    return true;
}

static bool a_dap(lines_t *L, out_t *o) {                          /* !dap */
    char l[LINE]; int nd;
    while (next_line(L, l, sizeof l, &nd)) {
        if (!starts(l, "@dap node ")) continue;
        int k = node_of(l + 10);
        unsigned long p;
        if (k < 0 || !num(l, "packets", &p)) return false;
        put(o, "The CMSIS-DAP debugger (OpenOCD, gdb) reaches node %s; ", NODE[k]);
        if (p) { put(o, "it has handled "); put_num(o, p); put(o, " packets."); }
        else put(o, "nothing has used it yet.");
        return true;
    }
    return false;
}

static bool a_swd_scan(lines_t *L, out_t *o) {                     /* !swd scan */
    char l[LINE]; int nd;
    unsigned seen = 0, running = 0, halted = 0, dead = 0;
    char why[CHAT_NODES][48];
    while (next_line(L, l, sizeof l, &nd)) {
        if (!starts(l, "@swd (")) continue;
        int k = node_of(l + 5);
        if (k < 0) return false;
        seen |= 1u << k;
        const char *c = strstr(l, " connect: ");
        if (c) { dead |= 1u << k; snprintf(why[k], sizeof why[k], "%s", c + 10); continue; }
        if (strstr(l, "(err)")) return false;                                 /* a read failed: show it as it is */
        size_t n = strlen(l);
        if (n > 8 && !strcmp(l + n - 8, " running")) running |= 1u << k;
        else if (n > 7 && !strcmp(l + n - 7, " halted")) halted |= 1u << k;
        else return false;
    }
    if (!seen) return false;
    unsigned ok = running | halted;
    if (ok) {
        put_which(o, ok, seen, true);
        put(o, " answer%s over SWD", __builtin_popcount(ok) > 1 ? "" : "s");
        if (!halted) put(o, __builtin_popcount(ok) > 1 ? " and every core is running." : " and its core is running.");
        else if (!running) put(o, __builtin_popcount(ok) > 1 ? "; every core is halted." : "; its core is halted.");
        else { put(o, "; the core of "); put_nodes(o, halted); put(o, " is halted, the other%s running.", __builtin_popcount(running) > 1 ? "s are" : " is"); }
    }
    for (unsigned k = 0; k < CHAT_NODES; k++)
        if (dead & (1u << k)) put(o, "%s%s does not answer over SWD (%s).", o->n ? " " : "", NODE[k], why[k]);
    return true;
}

static bool a_info(lines_t *L, out_t *o, unsigned asked, unsigned answered) {   /* >!info */
    char l[LINE]; int nd;
    char fw[CHAT_NODES][24]; unsigned long exp[CHAT_NODES];
    unsigned seen = 0, roots = 0;
    while (next_line(L, l, sizeof l, &nd)) {
        if (nd < 0 || !starts(l, "@info ")) continue;
        unsigned long x, y; char role[8];
        if (sscanf(l, "@info %lu %lu %7s", &x, &y, role) != 3 || !word(l, "fw", fw[nd], sizeof fw[nd]) || !num(l, "exp", &exp[nd])) return false;
        if (node_xy(x, y) != nd) return false;                               /* it says it is somewhere else */
        seen |= 1u << nd;
        if (!strcmp(role, "root")) roots |= 1u << nd;
    }
    if (!seen) return false;
    unsigned first = (unsigned)__builtin_ctz(seen);
    bool same = true;
    for (unsigned k = 0; k < CHAT_NODES; k++) if ((seen & (1u << k)) && (strcmp(fw[k], fw[first]) || exp[k] != exp[first])) same = false;
    if (same) { put_which(o, seen, asked, true); put(o, " run%s firmware %s (experiment level %lu)", __builtin_popcount(seen) > 1 ? "" : "s", fw[first], exp[first]); }
    else {
        put(o, "Firmware: ");
        for (unsigned k = 0, i = 0; k < CHAT_NODES; k++) if (seen & (1u << k)) put(o, "%s%s %s (level %lu)", i++ ? ", " : "", NODE[k], fw[k], exp[k]);
    }
    if (roots) { put(o, "; the root is "); put_nodes(o, roots); }
    put(o, ".");
    put_missing(o, asked, answered);
    return true;
}

static bool a_links(lines_t *L, out_t *o, unsigned asked, unsigned answered) {  /* >!links */
    static const char *const DIR[4] = { "north", "south", "east", "west" };
    char l[LINE]; int nd;
    unsigned seen = 0, down[CHAT_NODES] = { 0 }, ndown = 0;
    while (next_line(L, l, sizeof l, &nd)) {
        if (nd < 0 || !starts(l, "@links div ")) continue;
        for (unsigned p = 0; p < 4; p++) {
            char key[2] = { "NSEW"[p], 0 }, s[8];
            if (!word(l, key, s, sizeof s)) return false;
            if (strcmp(s, "UP")) { down[nd] |= 1u << p; ndown++; }
        }
        seen |= 1u << nd;
    }
    if (!seen) return false;
    unsigned total = 4u * (unsigned)__builtin_popcount(seen);
    if (!ndown && seen == ALL_NODES) put(o, "All %u mesh links are up.", total);
    else if (!ndown && __builtin_popcount(seen) == 1) put(o, "All 4 of %s's mesh links are up.", NODE[__builtin_ctz(seen)]);
    else if (!ndown) { put(o, "All %u mesh links of ", total); put_nodes(o, seen); put(o, " are up."); }
    else {
        put(o, "Mesh links down: ");
        for (unsigned k = 0, i = 0; k < CHAT_NODES; k++) {
            if (!down[k]) continue;
            put(o, "%s%s ", i++ ? "; " : "", NODE[k]);
            for (unsigned p = 0, j = 0, c = (unsigned)__builtin_popcount(down[k]); p < 4; p++)
                if (down[k] & (1u << p)) { put(o, "%s%s", j ? (j + 1 == c ? " and " : ", ") : "", DIR[p]); j++; }
        }
        if (ndown == total) put(o, ". None is up.");
        else put(o, ". The other %u %s up.", total - ndown, total - ndown > 1 ? "are" : "is");
    }
    put_missing(o, asked, answered);
    return true;
}

static bool a_psram(lines_t *L, out_t *o, unsigned asked, unsigned answered) {  /* >!psram */
    char l[LINE]; int nd;
    unsigned long size[CHAT_NODES] = { 0 }, used[CHAT_NODES] = { 0 };
    unsigned seen = 0, have = 0;
    while (next_line(L, l, sizeof l, &nd)) {
        if (nd < 0 || !starts(l, "@psram ")) continue;
        if (sscanf(l, "@psram %lu used %lu", &size[nd], &used[nd]) != 2) return false;
        seen |= 1u << nd;
        if (size[nd]) have |= 1u << nd;
    }
    if (!seen) return false;
    if (!have) {
        if (__builtin_popcount(seen) > 1) put(o, "None of the %u nodes has PSRAM.", (unsigned)__builtin_popcount(seen));
        else put(o, "%s has no PSRAM.", NODE[__builtin_ctz(seen)]);
    }
    else {
        for (unsigned k = 0, i = 0; k < CHAT_NODES; k++) {
            if (!(have & (1u << k))) continue;
            put(o, "%s%s has ", i++ ? "; " : "", NODE[k]); put_bytes(o, size[k]); put(o, " of PSRAM ("); put_bytes(o, used[k]); put(o, " used)");
        }
        if (seen & ~have) { put(o, "; "); put_nodes(o, seen & ~have); put(o, " %s none", __builtin_popcount(seen & ~have) > 1 ? "have" : "has"); }
        put(o, ".");
    }
    put_missing(o, asked, answered);
    return true;
}

static bool a_tile_status(lines_t *L, out_t *o, unsigned asked, unsigned answered) {   /* >0!status, from the root */
    char l[LINE], dist[12] = ""; int nd;
    unsigned long session = 0, pass = 0, step = 0, run = 0, S = 0;
    kinds_t K = { .n = 0 };
    unsigned seen = 0; bool head = false, run_same = true; unsigned long since = 0; bool have_since = false;
    while (next_line(L, l, sizeof l, &nd)) {
        if (starts(l, "@status ")) {
            head = num(l, "session", &session) && word(l, "dist", dist, sizeof dist) && num(l, "pass", &pass) && num(l, "step", &step) &&
                   num(l, "run", &run) && num(l, "S", &S);
        } else if (starts(l, "@node ")) {
            unsigned long x, y, ses, v; char code[16];
            if (sscanf(l, "@node %lu %lu %15s %lu %lu", &x, &y, code, &ses, &v) != 5) return false;
            int k = node_xy(x, y);
            if (k < 0 || !add_kind(&K, code, k)) return false;
            seen |= 1u << k;
            if (!strcmp(code, "running")) { if (have_since && v != since) run_same = false; since = v; have_since = true; }
        }
    }
    if (!head) return false;
    if (!strcmp(dist, "idle") && !session) put(o, "No experiment has been sent to the tile.");
    else {
        put(o, "Session %lu is %s.", session, run ? "running" : "not running");
        if (!strcmp(dist, "sending")) put(o, " It is still being sent to the nodes (pass %lu).", pass);
        else if (!strcmp(dist, "failed")) put(o, " Sending it to the nodes failed.");
    }
    if (seen) {
        put(o, " "); put_kinds(o, &K, seen);
        if (have_since && run_same) { put(o, " (since step "); put_num(o, since); put(o, ")"); }
        put(o, ".");
    }
    if (run) { put(o, " The root is at step "); put_num(o, step); put(o, "."); }
    put_missing(o, asked, answered);
    return true;
}

bool chat_answer(int tool, const char *text, size_t n, unsigned asked, unsigned answered, char *out, size_t cap) {
    if (tool < 0 || (unsigned)tool >= chat_ntools || !cap) return false;
    out[0] = 0;
    lines_t L = { text, n, 0 };
    char l[LINE]; int nd;
    while (next_line(&L, l, sizeof l, &nd)) if (starts(l, "@err")) return false;    /* errors as they came */
    L.pos = 0;
    out_t o = { out, cap, 0 };
    const char *t = chat_tools[tool].name;
    bool ok = !strcmp(t, "status") ? a_status(&L, &o) : !strcmp(t, "power") ? a_power(&L, &o) : !strcmp(t, "link") ? a_link(&L, &o) :
              !strcmp(t, "env") ? a_env(&L, &o) : !strcmp(t, "sa") ? a_sa(&L, &o) : !strcmp(t, "sa.nodes") ? a_sa_nodes(&L, &o) :
              !strcmp(t, "dap") ? a_dap(&L, &o) : !strcmp(t, "swd.scan") ? a_swd_scan(&L, &o) :
              !strcmp(t, "node.info") ? a_info(&L, &o, asked, answered) : !strcmp(t, "node.links") ? a_links(&L, &o, asked, answered) :
              !strcmp(t, "node.psram") ? a_psram(&L, &o, asked, answered) : !strcmp(t, "tile.status") ? a_tile_status(&L, &o, asked, answered) :
              false;
    if (!ok || o.n + 1 >= cap) { out[0] = 0; return false; }   /* not recognised, or did not fit: the raw lines */
    return true;
}
