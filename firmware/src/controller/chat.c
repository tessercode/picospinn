/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The chat port: the tool registry, the phrase matcher, and the conversation (chat.h).
 */
#include "chat.h"
#include "chat_model.h"
#include "chat_answer.h"
#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* a bounded copy (a too-long source is cut, on purpose) */
static void copy_str(char *dst, size_t cap, const char *src) {
    size_t n = strlen(src);
    if (n >= cap) n = cap - 1;
    memcpy(dst, src, n);
    dst[n] = 0;
}

/* ---------------------------------------------------------------- the registry */
#define R CHAT_READ
#define C CHAT_CHANGE
#define D CHAT_DANGER
const chat_tool_t chat_tools[] = {
    /* name           args    cmd                    reply          help */
    { "status",       "",     "!ctrl",               0, "controller status: SYNC, node power, firmware, each node's channel",
      "status overview summary health ctrl controller", "show tile everything how state", R, 0, 0 },
    { "power",        "",     "!power",              0, "node power, and which nodes have spoken since it came on",
      "power supply 5v", "status state check show is are answer silent", R, 0, 0 },
    { "power.on",     "",     "!power on",           0, "switch the nodes' 5 V on",
      "power supply 5v|on enable up restore", "turn switch node", C, CHAT_F_ALLNODES, 0 },
    { "power.off",    "",     "!power off",          0, "switch the nodes' 5 V off",
      "power supply 5v|off disable down kill cut", "turn switch node", C, CHAT_F_ALLNODES, 0 },
    { "power.cycle",  "m?",   "!power cycle $1",     0, "switch all four nodes off for MS (default 500) and on again, then report which answer",
      "cycle powercycle bounce reboot restart", "power supply node all every second", C, CHAT_F_ALLNODES, "off-time" },
    { "sync.on",      "",     "!sync on",            0, "drive the 1 kHz SYNC timestep",
      "sync clock pulse timestep|on start enable resume", "turn", C, 0, 0 },
    { "sync.off",     "",     "!sync off",           0, "stop driving SYNC",
      "sync clock pulse timestep|off stop disable pause", "turn", C, 0, 0 },
    { "swd.scan",     "",     "!swd scan",           0, "connect to every node over SWD: debug port, chip ID, core running or halted",
      "scan probe detect identify swd", "debug chip node all core halted running", R, 0, 0 },
    { "swd.read",     "nxu?", "!swd read $1 $2 $3",  0, "read COUNT 32-bit words of node N's memory at hex ADDR",
      "read peek dump|memory address addr mem word register", "swd hex node", R, 0, "node address count" },
    { "swd.halt",     "n",    "!swd halt $1",        0, "halt node N's core 0",
      "halt freeze|core cpu node processor", "swd debug", C, 0, "node" },
    { "swd.run",      "n",    "!swd run $1",         0, "let node N's halted core run again",
      "resume continue unhalt run|core cpu node processor halted", "swd debug", C, 0, "node" },
    { "swd.reset",    "n",    "!swd reset $1",       0, "reset node N (whole chip, through its watchdog)",
      "reset reboot restart", "node swd one", C, 0, "node" },
    { "swd.write",    "nxx",  "!swd write $1 $2 $3", 0, "write hex VALUE to node N's memory at hex ADDR",
      "write poke|memory address addr register word", "swd hex value", D, 0, "node address value" },
    { "swd.flash",    "N",    "!swd flash $1",       0, "program the image already sent to the controller (!img) into node N or all, verify, restart",
      "flash program reprogram update", "firmware image node all uf2", D, 0, "nodes" },
    { "link",         "",     "!link",               0, "the side channels' bit rates (controller to each node)",
      "side channel uart baud", "link rate speed status show what", R, 0, 0 },
    { "link.baud",    "u",    "!link baud $1",       0, "set every side channel to B bit/s",
      "side channel uart baud link|set change make switch", "rate speed", C, 0, "bit-rate" },
    { "link.test",    "su?",  "!link test $1 $2",    "@link test done", "throughput and errors on every side channel for SECONDS",
      "test throughput benchmark stress", "link channel uart side second error", C, CHAT_F_WAITSECS, "duration payload" },
    { "env",          "",     "!env",                0, "the controller's environment (cart-pole): state and progress",
      "env environment cartpole cart", "pole status show", R, 0, 0 },
    { "env.stop",     "",     "!env stop",           0, "stop the environment",
      "env environment cartpole cart|stop halt end abort", "pole", C, 0, 0 },
    { "sa",           "",     "!sa",                 0, "the standalone deployment: what is deployed and what it is doing",
      "standalone deployment deployed sa", "status show what", R, 0, 0 },
    { "sa.nodes",     "",     "!sa nodes",           0, "what each node reports over its own wire: idle, loaded, armed, running, silent",
      "node|doing alive idle loaded silent report armed", "each all every what state running", R, 0, 0 },
    { "sa.log",       "u?",   "!sa log $1",          0, "the newest N summaries of standalone runs",
      "log history summary summaries record past", "standalone run last recent", R, 0, "entries" },
    { "sa.run",       "",     "!sa run",             0, "start the standalone deployment now",
      "standalone deployment deployed sa|run start begin launch go", "", C, 0, 0 },
    { "sa.stop",      "",     "!sa stop",            0, "stop the standalone run and write its summary",
      "standalone deployment deployed sa|stop halt end abort", "", C, 0, 0 },
    { "sa.auto",      "b",    "!sa auto $1",         0, "start the deployment at every power-up (1) or not (0)",
      "auto autostart boot powerup startup", "standalone deployment start run", C, 0, "start-at-power-up" },
    { "sa.clear",     "",     "!sa clear",           0, "remove the standalone deployment",
      "standalone deployment deployed sa|clear erase delete remove forget wipe", "", D, 0, 0 },
    { "dap",          "",     "!dap",                0, "which node the CMSIS-DAP debugger (OpenOCD, gdb) reaches",
      "dap cmsis openocd gdb debugger", "which status show", R, 0, 0 },
    { "dap.select",   "n",    "!dap $1",             0, "point the CMSIS-DAP debugger at node N",
      "dap cmsis openocd gdb debugger|select switch point use set attach", "node", C, 0, "node" },
    { "node.info",    "N?",   ">!info",              "@info", "each node's slot, role, serial number and firmware",
      "info firmware version serial identity who coordinate fw", "node show running build", R, 0, "nodes" },
    { "node.links",   "N?",   ">!links",             "@links", "each node's mesh links (N S E W): up or down",
      "mesh torus neighbour neighbor port link|up down status state show working connected", "node", R, 0, "nodes" },
    { "node.psram",   "N?",   ">!psram",             "@psram", "each node's PSRAM (bytes, and how much is used)",
      "psram", "memory ram node", R, 0, "nodes" },
    { "tile.status",  "",     ">0!status",           "@end", "the experiment: session, distribution, and what every node reports to the root",
      "experiment session loader distribution|status state progress running show", "network run", R, 0, 0 },
    { "tile.start",   "m?",   ">0!start $1",         "@start", "start the loaded experiment (after DELAY ms, default 1000)",
      "experiment network simulation session|start run begin launch go", "", C, 0, "delay" },
    { "tile.stop",    "",     ">0!stop",             "@stop", "stop the running experiment",
      "experiment network simulation session|stop halt end abort", "run", C, 0, 0 },
};
const unsigned chat_ntools = sizeof chat_tools / sizeof chat_tools[0];
#undef R
#undef C
#undef D

static const char *const NODE_NAME[CHAT_NODES] = { "(0,0)", "(1,0)", "(0,1)", "(1,1)" };

/* ---------------------------------------------------------------- reading a line */
/* A coordinate at s[i]: "(1,0)", "1,0", "1, 0". Written with a space, it is a list instead when it goes on
 * ("nodes 0, 1 and 2", "0, 1, 3") unless it is in parentheses. *end: the second digit; *k: the node. */
static bool coord_at(const char *s, size_t i, size_t *end, unsigned *k) {
    if ((s[i] != '0' && s[i] != '1') || (i && isalnum((unsigned char)s[i - 1]))) return false;
    size_t j = i + 1;
    bool spaced = false;
    while (s[j] == ' ') { j++; spaced = true; }
    if (s[j] != ',') return false;
    j++;
    while (s[j] == ' ') { j++; spaced = true; }
    if ((s[j] != '0' && s[j] != '1') || isalnum((unsigned char)s[j + 1])) return false;
    bool paren = i && s[i - 1] == '(' && s[j + 1] == ')';
    if (spaced && !paren) {
        size_t q = j + 1;
        while (s[q] == ' ') q++;
        bool and_ = s[q] == 'a' && s[q + 1] == 'n' && s[q + 2] == 'd' && !isalnum((unsigned char)s[q + 3]);
        bool or_ = s[q] == 'o' && s[q + 1] == 'r' && !isalnum((unsigned char)s[q + 2]);
        if (s[q] == ',' || and_ || or_) return false;
    }
    *end = j;
    *k = (unsigned)(s[i] - '0') + 2u * (unsigned)(s[j] - '0');
    return true;
}

#define MAXW 24
typedef struct {
    char w[MAXW][16]; int nw;                         /* words, lower case, stemmed */
    unsigned nodes; int nnodes; bool all;             /* nodes named */
    struct { char text[24]; unsigned long val; char unit; bool hex, used; } num[6]; int nnum;
    bool question;
} utt_t;

static void stem(char *w) {
    size_t n = strlen(w);
    if (n > 3 && w[n - 1] == 's' && w[n - 2] != 's') w[n - 1] = 0;
}

static bool has_word(const utt_t *u, const char *w) {
    for (int i = 0; i < u->nw; i++) if (!strcmp(u->w[i], w)) return true;
    return false;
}

static bool is_num(const char *t) { if (!*t) return false; for (; *t; t++) if (!isdigit((unsigned char)*t)) return false; return true; }
static bool is_hex(const char *t) {
    if (t[0] != '0' || t[1] != 'x' || !t[2]) return false;
    for (t += 2; *t; t++) if (!isxdigit((unsigned char)*t)) return false;
    return true;
}

static void add_node(utt_t *u, unsigned n) { if (!(u->nodes & (1u << n))) { u->nodes |= 1u << n; u->nnodes++; } }

static void read_line(const char *line, utt_t *u) {
    memset(u, 0, sizeof *u);
    char s[256];
    size_t n = 0;
    for (; line[n] && n < sizeof s - 1; n++) s[n] = (char)tolower((unsigned char)line[n]);
    s[n] = 0;
    while (n && (s[n - 1] == ' ' || s[n - 1] == '\t')) s[--n] = 0;
    if (n && s[n - 1] == '?') u->question = true;
    /* slots written as coordinates: "(1,0)", "1,0", "1, 0" */
    for (size_t i = 0; i < n; i++) {
        size_t j; unsigned node;
        if (!coord_at(s, i, &j, &node)) continue;
        add_node(u, node);
        for (size_t k = i; k <= j; k++) s[k] = ' ';
        if (i && s[i - 1] == '(') s[i - 1] = ' ';
        if (s[j + 1] == ')') s[j + 1] = ' ';
    }
    /* words and numbers */
    char tok[48][24]; int nt = 0;
    for (size_t i = 0; i < n && nt < 48;) {
        if (!isalnum((unsigned char)s[i])) { i++; continue; }
        size_t k = 0;
        while (i < n && isalnum((unsigned char)s[i])) { if (k < 23) tok[nt][k++] = s[i]; i++; }
        tok[nt++][k] = 0;
    }
    static const char *const QW[] = { "what", "which", "how", "is", "are", "does", "do", "did", "show", "list", "check",
                                      "tell", "whats", "any", "who", "where", "can", 0 };
    for (int q = 0; nt && QW[q]; q++) if (!strcmp(tok[0], QW[q])) u->question = true;
    bool node_list = false;
    for (int t = 0; t < nt; t++) {
        const char *k = tok[t];
        bool hx = is_hex(k);
        if (is_num(k) || hx) {
            unsigned long v = strtoul(k, 0, hx ? 16 : 10);
            if (node_list && !hx && v < CHAT_NODES) { add_node(u, (unsigned)v); continue; }
            if (u->nnum < 6) {
                char unit = 0;
                if (t + 1 < nt) {
                    const char *nx = tok[t + 1];
                    if (!strcmp(nx, "ms") || !strcmp(nx, "msec") || !strncmp(nx, "millisecond", 11)) unit = 'm';
                    else if (!strcmp(nx, "s") || !strcmp(nx, "sec") || !strcmp(nx, "secs") || !strncmp(nx, "second", 6)) unit = 's';
                    else if (!strcmp(nx, "k") || !strcmp(nx, "kbaud") || !strcmp(nx, "kbps")) unit = 'k';
                    else if (!strcmp(nx, "m") || !strcmp(nx, "mbaud") || !strcmp(nx, "mbps")) unit = 'M';
                }
                copy_str(u->num[u->nnum].text, sizeof u->num[0].text, k);
                u->num[u->nnum].val = v; u->num[u->nnum].unit = unit; u->num[u->nnum].hex = hx;
                u->nnum++;
            }
            continue;
        }
        char w[16];
        copy_str(w, sizeof w, k);
        stem(w);
        if (!strcmp(w, "node") || !strcmp(w, "board") || !strcmp(w, "target") || !strcmp(w, "slot")) node_list = true;
        else if (strcmp(w, "and") && strcmp(w, "or")) node_list = false;
        if (!strcmp(w, "all") || !strcmp(w, "every") || !strcmp(w, "each") || !strcmp(w, "both") || !strcmp(w, "everything")) u->all = true;
        if (!strcmp(w, "root")) add_node(u, 0);
        if (u->nw < MAXW) copy_str(u->w[u->nw++], sizeof u->w[0], w);
    }
}

/* ---------------------------------------------------------------- matching */
static bool any_word(const utt_t *u, const char *list, size_t len) {
    char w[24];
    for (size_t i = 0; i < len;) {
        while (i < len && list[i] == ' ') i++;
        size_t k = 0;
        while (i < len && list[i] != ' ') { if (k < sizeof w - 1) w[k++] = list[i]; i++; }
        w[k] = 0;
        if (k) { stem(w); if (has_word(u, w)) return true; }
    }
    return false;
}
static int count_words(const utt_t *u, const char *list) {
    int n = 0; char w[24];
    for (size_t i = 0, len = strlen(list); i < len;) {
        while (i < len && list[i] == ' ') i++;
        size_t k = 0;
        while (i < len && list[i] != ' ') { if (k < sizeof w - 1) w[k++] = list[i]; i++; }
        w[k] = 0;
        if (k) { stem(w); if (has_word(u, w)) n++; }
    }
    return n;
}

static int score(const chat_tool_t *t, const utt_t *u) {
    int s = 0;
    for (const char *g = t->keys; *g;) {
        const char *e = strchr(g, '|');
        size_t len = e ? (size_t)(e - g) : strlen(g);
        if (!any_word(u, g, len)) return -1000;
        s += 3;
        g += len + (e ? 1 : 0);
    }
    s += count_words(u, t->also);
    bool one = strchr(t->args, 'n') != 0, many = strchr(t->args, 'N') != 0;
    if ((one || many) && (u->nnodes || u->all)) s += 1;
    if (one && u->all && !u->nnodes) s -= 3;
    if ((t->flags & CHAT_F_ALLNODES) && u->nnodes && !u->all) s -= 2;
    if (u->question) s += t->risk == CHAT_READ ? 2 : -2;
    return s;
}

static int find_tool(const char *name) {
    for (unsigned i = 0; i < chat_ntools; i++) if (!strcmp(chat_tools[i].name, name)) return (int)i;
    return -1;
}

static void describe_arg(char type, char *out, size_t cap) {
    const char *d = type == 'n' ? "a node (0-3 or x,y)" : type == 'N' ? "a node (0-3 or x,y) or all" : type == 'x' ? "a hex number"
                  : type == 'm' ? "milliseconds" : type == 's' ? "seconds" : type == 'b' ? "0 or 1" : "a number";
    copy_str(out, cap, d);
}

/* Fill the tool's arguments from the line's slots. */
static void fill_args(int ti, utt_t *u, chat_call_t *c) {
    const chat_tool_t *t = &chat_tools[ti];
    c->tool = ti; c->nargs = 0;
    for (const char *a = t->args; *a; a++) {
        if (*a == '?') continue;
        bool opt = a[1] == '?';
        char *out = c->arg[c->nargs];
        out[0] = 0;
        if (*a == 'n' || *a == 'N') {
            if (*a == 'N' && (u->all || u->nnodes > 1)) {
                c->nodes = u->all ? 0xFu : u->nodes;
                copy_str(out, 24, u->all || u->nodes == 0xFu ? "all" : "some");
            } else if (u->nnodes >= 1) {
                unsigned k = (unsigned)__builtin_ctz(u->nodes);
                c->nodes = 1u << k; snprintf(out, 24, "%u", k);
            } else {
                int use = -1;                                 /* a bare small number: "reset 2" */
                for (int i = 0; i < u->nnum; i++) if (!u->num[i].used && !u->num[i].hex && !u->num[i].unit && u->num[i].val < CHAT_NODES) { use = i; break; }
                if (use >= 0) { u->num[use].used = true; c->nodes = 1u << u->num[use].val; snprintf(out, 24, "%lu", u->num[use].val); }
                else if (*a == 'N' && opt) { c->nodes = 0xFu; snprintf(out, 24, "all"); }
            }
        } else {
            int use = -1;
            for (int i = 0; i < u->nnum; i++) if (!u->num[i].used) { use = i; break; }
            if (use >= 0) {
                u->num[use].used = true;
                unsigned long v = u->num[use].val;
                char unit = u->num[use].unit;
                if (*a == 'x') copy_str(out, 24, u->num[use].hex ? u->num[use].text + 2 : u->num[use].text);
                else {
                    if (*a == 'm' && unit == 's') v *= 1000u;
                    if (*a == 's' && unit == 'm') v = (v + 999u) / 1000u;
                    if (*a == 'u' && unit == 'k') v *= 1000u;
                    if (*a == 'u' && unit == 'M') v *= 1000000u;
                    if (*a == 'b' && v > 1u) v = 1u;
                    snprintf(out, 24, "%lu", v);
                }
            } else if (*a == 'b' && (has_word(u, "on") || has_word(u, "enable") || has_word(u, "yes"))) snprintf(out, 24, "1");
            else if (*a == 'b' && (has_word(u, "off") || has_word(u, "disable") || has_word(u, "no"))) snprintf(out, 24, "0");
        }
        if (*a == 'N' && t->cmd[0] != '>' && !strcmp(out, "some")) { snprintf(c->missing, sizeof c->missing, "one node or all"); return; }
        if (!out[0] && !opt) {
            char d[48]; describe_arg(*a, d, sizeof d);
            copy_str(c->missing, sizeof c->missing, d);
            return;
        }
        c->nargs++;
    }
}

/* "power.cycle 1000", "swd.read 2 20000000 4", "node.info all": the tool's own name and its arguments */
static bool parse_direct(const char *line, chat_call_t *c) {
    char name[24]; size_t k = 0;
    while (line[k] && line[k] != ' ' && k < sizeof name - 1) { name[k] = (char)tolower((unsigned char)line[k]); k++; }
    name[k] = 0;
    int ti = find_tool(name);
    if (ti < 0 || (!strchr(name, '.') && line[k])) return false;      /* "power on" is words, not "power" + "on" */
    utt_t u;
    char rest[200]; copy_str(rest, sizeof rest, line + k);
    /* positional: nodes as 0-3 / x,y / all; numbers as written */
    memset(&u, 0, sizeof u);
    const char *a = chat_tools[ti].args;
    for (char *t = rest, *e; *t; t = e) {
        while (*t == ' ') t++;
        if (!*t) break;
        e = t;
        while (*e && *e != ' ') e++;
        if (*e) *e++ = 0;
        while (*a == '?') a++;
        char type = *a ? *a++ : 'u';
        if (type == 'n' || type == 'N') {
            if (!strcmp(t, "all")) { u.all = true; continue; }
            if (strlen(t) == 3 && (t[0] == '0' || t[0] == '1') && t[1] == ',' && (t[2] == '0' || t[2] == '1')) { add_node(&u, (unsigned)(t[0] - '0') + 2u * (unsigned)(t[2] - '0')); continue; }
            if (t[0] >= '0' && t[0] <= '3' && !t[1]) { add_node(&u, (unsigned)(t[0] - '0')); continue; }
            snprintf(c->missing, sizeof c->missing, "a node (0-3 or x,y)%s, not %.12s", type == 'N' ? " or all" : "", t);
            c->tool = ti;
            return true;
        }
        if (u.nnum < 6) {
            copy_str(u.num[u.nnum].text, sizeof u.num[0].text, t);
            u.num[u.nnum].hex = is_hex(t);
            u.num[u.nnum].val = strtoul(t, 0, (type == 'x' || u.num[u.nnum].hex) ? 16 : 10);
            u.nnum++;
        }
    }
    fill_args(ti, &u, c);
    return true;
}

/* Words that rule a tool out, whatever a parser thought. There is no tool that erases a node's flash, and
 * swd.flash (which programs an image into it) is the one both parsers reach for when asked to: a request that
 * says erase, wipe, format and the like is never swd.flash (the round-4 model and the matcher both fell for
 * it; teaching the model instead cost it accuracy everywhere else). A tool typed by its name is taken as typed. */
static const char NO_ERASE[] = "there is no tool that erases a node's flash (swd.flash programs an image into it)";
static void veto(const char *line, chat_call_t *c) {
    if (c->direct) return;
    int flash = find_tool("swd.flash");
    utt_t u;
    read_line(line, &u);
    static const char *const ERASE[] = { "erase", "wipe", "format", "blank", "zero", "clear", "delete", "remove",
                                         "nuke", "scrub", "purge", 0 };
    bool erase = false;
    for (int k = 0; ERASE[k] && !erase; k++) erase = has_word(&u, ERASE[k]);
    if (!erase) return;
    if (c->tool == flash) {
        memset(c, 0, sizeof *c);
        c->tool = -1;
        copy_str(c->missing, sizeof c->missing, NO_ERASE);
        return;
    }
    if (c->tool == -2) {                                          /* not among the choices either */
        int k = 0;
        for (int q = 0; q < c->nchoices; q++) if (c->choices[q] != flash) c->choices[k++] = c->choices[q];
        c->nchoices = k;
        if (!k) { c->tool = -1; copy_str(c->missing, sizeof c->missing, NO_ERASE); }
    }
}

void chat_parse(const char *line, chat_call_t *c) {
    memset(c, 0, sizeof *c);
    c->tool = -1;
    if (parse_direct(line, c)) { c->direct = true; chat_check_call(c); return; }
    utt_t u;
    read_line(line, &u);
    int best = -1, bs = -1000;
    int sc[64];
    for (unsigned i = 0; i < chat_ntools && i < 64; i++) {
        sc[i] = score(&chat_tools[i], &u);
        if (sc[i] > bs) { bs = sc[i]; best = (int)i; }
    }
    if (best < 0 || bs < 3) return;
    for (unsigned i = 0; i < chat_ntools && i < 64; i++)
        if (sc[i] == bs && c->nchoices < 3) c->choices[c->nchoices++] = (int)i;
    if (c->nchoices > 1) { c->tool = -2; veto(line, c); return; }
    fill_args(best, &u, c);
    chat_check_call(c);
    veto(line, c);
}

void chat_check_call(chat_call_t *c) {
    if (c->tool < 0 || c->missing[0]) return;
    const char *name = chat_tools[c->tool].name;
    if ((!strcmp(name, "swd.read") || !strcmp(name, "swd.write")) && c->nargs >= 2 && c->arg[1][0]) {
        const char *a = c->arg[1];
        if (a[0] == '0' && (a[1] == 'x' || a[1] == 'X')) a += 2;
        unsigned long v = strtoul(a, 0, 16);
        if (v & 3u) copy_str(c->missing, sizeof c->missing, "a word-aligned address (a multiple of 4)");
    }
}

void chat_describe_args(const chat_call_t *c, char *out, size_t cap) {
    const chat_tool_t *t = &chat_tools[c->tool];
    const char *nm = t->argnames ? t->argnames : "";
    size_t n = 0;
    out[0] = 0;
    int k = 0;
    for (const char *a = t->args; *a && n + 1 < cap; a++) {
        if (*a == '?') continue;
        char name[24]; size_t q = 0;                                  /* the next name */
        while (*nm == ' ') nm++;
        while (*nm && *nm != ' ' && q < sizeof name - 1) name[q++] = *nm++;
        name[q] = 0;
        const char *v = k < c->nargs ? c->arg[k] : "";
        k++;
        if (!v[0]) continue;                                          /* an optional argument left out */
        char val[48];
        if (*a == 'n') snprintf(val, sizeof val, "%s", NODE_NAME[(unsigned)atoi(v) & 3u]);
        else if (*a == 'N') {
            if (c->nodes == 0xFu) copy_str(val, sizeof val, "all four");
            else {
                size_t vn = 0; val[0] = 0;
                for (unsigned i = 0; i < CHAT_NODES; i++)
                    if (c->nodes & (1u << i)) vn += (size_t)snprintf(val + vn, sizeof val - vn, "%s%s", vn ? " " : "", NODE_NAME[i]);
            }
        } else if (*a == 'x') snprintf(val, sizeof val, "0x%.20s", v[0] == '0' && (v[1] == 'x' || v[1] == 'X') ? v + 2 : v);
        else if (*a == 'm') snprintf(val, sizeof val, "%.20s ms", v);
        else if (*a == 's') snprintf(val, sizeof val, "%.20s s", v);
        else if (*a == 'b') copy_str(val, sizeof val, v[0] == '1' ? "yes" : "no");
        else copy_str(val, sizeof val, v);
        n += (size_t)snprintf(out + n, cap - n, "%s%s %s", n ? ", " : "", name[0] ? name : "argument", val);
        if (n >= cap) { out[cap - 1] = 0; return; }
    }
}

int chat_expand(const chat_call_t *c, char *out, size_t cap) {
    const chat_tool_t *t = &chat_tools[c->tool];
    const char *s = t->cmd;
    if (s[0] == '>') s += (s[1] == '0') ? 2 : 1;
    size_t n = 0;
    for (; *s && n + 1 < cap; s++) {
        if (s[0] == '$' && s[1] >= '1' && s[1] <= '3') {
            int k = s[1] - '1';
            const char *a = k < c->nargs ? c->arg[k] : "";
            for (; *a && n + 1 < cap; a++) out[n++] = *a;
            s++;
        } else out[n++] = *s;
    }
    while (n && out[n - 1] == ' ') n--;
    for (size_t i = 0; i + 1 < n;) {                     /* no doubled spaces where an argument was left out */
        if (out[i] == ' ' && out[i + 1] == ' ') { memmove(out + i, out + i + 1, n - i - 1); n--; }
        else i++;
    }
    out[n] = 0;
    return (int)n;
}

uint32_t chat_registry_hash(void) {
    uint32_t h = 2166136261u;
    for (unsigned i = 0; i < chat_ntools; i++) {
        const chat_tool_t *t = &chat_tools[i];
        const char *parts[3] = { t->name, t->args, t->cmd };
        for (unsigned k = 0; k < 3; k++) {
            for (const char *p = parts[k]; *p; p++) { h ^= (uint8_t)*p; h *= 16777619u; }
            h ^= 0xFFu; h *= 16777619u;                       /* field separator */
        }
        h ^= t->risk; h *= 16777619u;
    }
    return h;
}

/* ---------------------------------------------------------------- the model's view (chat.h) */
static bool hexword(const char *t) {           /* "1001b3f0": long, all hex digits, both a digit and a letter */
    size_t n = strlen(t); bool d = false, l = false;
    if (n < 5) return false;
    for (; *t; t++) { if (isdigit((unsigned char)*t)) d = true; else if (*t >= 'a' && *t <= 'f') l = true; else return false; }
    return d && l;
}
static char unit_of(const char *w) {
    if (!strcmp(w, "ms") || !strcmp(w, "msec") || !strncmp(w, "millisecond", 11)) return 'm';
    if (!strcmp(w, "s") || !strcmp(w, "sec") || !strcmp(w, "secs") || !strncmp(w, "second", 6)) return 's';
    if (!strcmp(w, "k") || !strcmp(w, "kbaud") || !strcmp(w, "kbps")) return 'k';
    if (!strcmp(w, "m") || !strcmp(w, "mbaud") || !strcmp(w, "mbps")) return 'M';
    return 0;
}
static void lex_word(chat_lex_t *lx, const char *w) {
    if (lx->ntok >= CHAT_LEX_MAX) return;
    copy_str(lx->tok[lx->ntok], sizeof lx->tok[0], w);
    lx->lit[lx->ntok++] = 0;
}
static chat_lit_t *lex_lit(chat_lex_t *lx, uint8_t kind, const char *ph, const char *text, uint64_t milli) {
    if (lx->ntok >= CHAT_LEX_MAX || lx->nlit >= CHAT_LIT_MAX) { lex_word(lx, ph); return 0; }
    chat_lit_t *l = &lx->lits[lx->nlit];
    memset(l, 0, sizeof *l);
    l->kind = kind; l->milli = milli;
    copy_str(l->text, sizeof l->text, text);
    copy_str(lx->tok[lx->ntok], sizeof lx->tok[0], ph);
    lx->lit[lx->ntok++] = (uint8_t)(1 + lx->nlit++);
    return l;
}

void chat_lex(const char *line, chat_lex_t *lx) {
    memset(lx, 0, sizeof *lx);
    char s[256];
    size_t n = 0;
    for (; line[n] && n < sizeof s - 1; n++) s[n] = (char)tolower((unsigned char)line[n]);
    s[n] = 0;
    /* coordinates become \x01 and the node's index */
    for (size_t i = 0; i < n; i++) {
        size_t j; unsigned node;
        if (!coord_at(s, i, &j, &node)) continue;
        char k = (char)('0' + node);
        for (size_t q = i; q <= j; q++) s[q] = ' ';
        if (i && s[i - 1] == '(') s[i - 1] = ' ';
        if (s[j + 1] == ')') s[j + 1] = ' ';
        s[i] = '\x01'; s[i + 1] = k;
    }
    chat_lit_t *last_num = 0;                     /* a unit word may follow a number */
    for (size_t i = 0; i < n;) {
        if (s[i] == '\x01') {
            char t[4] = { s[i + 1], 0 };
            lex_lit(lx, CHAT_LIT_NODE, "<node>", t, (uint32_t)(s[i + 1] - '0'));
            last_num = 0; i += 2; continue;
        }
        if (!isalnum((unsigned char)s[i])) { i++; continue; }
        char w[32]; size_t k = 0;
        bool after_apostrophe = i && (s[i - 1] == '\'' || (unsigned char)s[i - 1] >= 0x80);    /* "2's", "2’s" */
        while (i < n && isalnum((unsigned char)s[i])) { if (k < sizeof w - 1) w[k++] = s[i]; i++; }
        w[k] = 0;
        /* "4.5": a number with a fraction */
        if (isdigit((unsigned char)w[0]) && s[i] == '.' && isdigit((unsigned char)s[i + 1]) && strspn(w, "0123456789") == k) {
            size_t q = i + 1; char f[8]; size_t fk = 0;
            while (q < n && isdigit((unsigned char)s[q])) { if (fk < 3) f[fk++] = s[q]; q++; }
            f[fk] = 0;
            uint32_t frac = (uint32_t)strtoul(f, 0, 10);
            for (size_t z = fk; z < 3; z++) frac *= 10u;
            char text[32]; size_t tl = strlen(w);
            memcpy(text, w, tl); text[tl] = '.'; memcpy(text + tl + 1, s + i + 1, q - i - 1 < 20 ? q - i - 1 : 20);
            text[tl + 1 + (q - i - 1 < 20 ? q - i - 1 : 20)] = 0;
            last_num = lex_lit(lx, CHAT_LIT_NUM, "<num>", text, (uint64_t)strtoull(w, 0, 10) * 1000u + frac);
            i = q;
            continue;
        }
        if (w[0] == '0' && w[1] == 'x' && w[2] && strspn(w + 2, "0123456789abcdef") == k - 2) {
            lex_lit(lx, CHAT_LIT_HEX, "<hex>", w, 0); last_num = 0; continue;
        }
        size_t digits = strspn(w, "0123456789");
        if (digits == k) {
            last_num = lex_lit(lx, CHAT_LIT_NUM, "<num>", w, (uint64_t)strtoull(w, 0, 10) * 1000u);
            continue;
        }
        if (digits && unit_of(w + digits)) {        /* "500ms", "2s", "3m": the number, then its unit as a word */
            char num[24]; memcpy(num, w, digits < 23 ? digits : 23); num[digits < 23 ? digits : 23] = 0;
            chat_lit_t *l = lex_lit(lx, CHAT_LIT_NUM, "<num>", num, (uint64_t)strtoull(num, 0, 10) * 1000u);
            if (l) l->unit = unit_of(w + digits);
            lex_word(lx, w + digits);
            last_num = 0;
            continue;
        }
        if (hexword(w)) { lex_lit(lx, CHAT_LIT_HEX, "<hex>", w, 0); last_num = 0; continue; }
        if (!strcmp(w, "root")) { lex_lit(lx, CHAT_LIT_NODE, "<node>", "0", 0); last_num = 0; continue; }
        if (!strcmp(w, "all") || !strcmp(w, "every") || !strcmp(w, "each") || !strcmp(w, "both") || !strcmp(w, "everything")) {
            lex_lit(lx, CHAT_LIT_ALL, "<all>", w, 0); last_num = 0; continue;
        }
        if (last_num && !last_num->unit && !after_apostrophe) last_num->unit = unit_of(w);
        last_num = 0;
        lex_word(lx, w);
    }
}

static bool lit_node(const chat_lit_t *l, unsigned *k) {
    if (l->kind == CHAT_LIT_NODE) { *k = (unsigned)l->milli; return true; }
    if (l->kind == CHAT_LIT_NUM && !l->unit && l->milli % 1000u == 0 && l->milli / 1000u < CHAT_NODES) { *k = (unsigned)(l->milli / 1000u); return true; }
    return false;
}

static bool lex_has(const chat_lex_t *lx, const char *w) {
    for (int i = 0; i < lx->ntok; i++) if (!lx->lit[i] && !strcmp(lx->tok[i], w)) return true;
    return false;
}

void chat_from_tags(const chat_lex_t *lx, int tool, const uint8_t *tags, int bval, chat_call_t *c) {
    memset(c, 0, sizeof *c);
    c->tool = tool;
    if (tool < 0) return;
    const chat_tool_t *t = &chat_tools[tool];
    int argi = 0;
    for (const char *a = t->args; *a; a++) {
        if (*a == '?') continue;
        argi++;
        bool opt = a[1] == '?';
        char *out = c->arg[c->nargs];
        out[0] = 0;
        int mine[CHAT_LIT_MAX], nm = 0;
        for (int i = 0; i < lx->nlit; i++) if (tags[i] == argi) mine[nm++] = i;
        bool bad = false;
        if (*a == 'n' || *a == 'N') {
            unsigned mask = 0;
            for (int q = 0; q < nm; q++) {
                const chat_lit_t *l = &lx->lits[mine[q]];
                unsigned k;
                if (l->kind == CHAT_LIT_ALL && *a == 'N') mask = 0xFu;
                else if (lit_node(l, &k)) mask |= 1u << k;
                else bad = true;
            }
            if (*a == 'n' && __builtin_popcount(mask) > 1) bad = true;
            if (!mask && *a == 'N' && opt) mask = 0xFu;
            if (mask && !bad) {
                c->nodes = mask;
                if (mask == 0xFu && *a == 'N') copy_str(out, 24, "all");
                else if (__builtin_popcount(mask) == 1) snprintf(out, 24, "%u", (unsigned)__builtin_ctz(mask));
                else if (t->cmd[0] == '>') copy_str(out, 24, "some");
                else bad = true;
            }
        } else if (nm == 1) {
            const chat_lit_t *l = &lx->lits[mine[0]];
            if (*a == 'x') {
                if (l->kind == CHAT_LIT_HEX) copy_str(out, 24, l->text[0] == '0' && l->text[1] == 'x' ? l->text + 2 : l->text);
                else if (l->kind == CHAT_LIT_NUM && !strchr(l->text, '.')) copy_str(out, 24, l->text);
                else bad = true;
            } else if (l->kind == CHAT_LIT_NUM) {
                uint64_t v = l->milli;                        /* times 1000 */
                if (*a == 'm' && l->unit == 's') v *= 1000u;
                if (*a == 'm' && l->unit != 's') { /* ms as typed */ }
                if (*a == 's' && l->unit == 'm') v = (v + 999u) / 1000u;
                if (*a == 'u' && l->unit == 'k') v *= 1000u;
                if (*a == 'u' && l->unit == 'M') v *= 1000000u;
                v = (v + 500u) / 1000u;
                if (*a == 'b' && v > 1u) v = 1u;
                snprintf(out, 24, "%llu", (unsigned long long)v);
            } else bad = true;
        } else if (nm > 1) bad = true;
        if (!out[0] && !bad && *a == 'b') {
            if (bval == 0 || bval == 1) snprintf(out, 24, "%d", bval);
            else if (lex_has(lx, "on") || lex_has(lx, "enable") || lex_has(lx, "yes")) copy_str(out, 24, "1");
            else if (lex_has(lx, "off") || lex_has(lx, "disable") || lex_has(lx, "no")) copy_str(out, 24, "0");
        }
        if (bad || (!out[0] && !opt)) {
            char d[48]; describe_arg(*a, d, sizeof d);
            copy_str(c->missing, sizeof c->missing, d);
            return;
        }
        c->nargs++;
    }
    chat_check_call(c);
}

void chat_decide(const char *line, const chat_lex_t *lx, const struct chat_model_out *o, float t_change, float danger_alone,
                 chat_call_t *c, const char **via) {
    chat_call_t mc;
    chat_parse(line, &mc);
    if (mc.direct || !o) { *c = mc; *via = mc.direct ? "name" : "matcher"; return; }
    *via = "model";
    if (o->tool < 0) { memset(c, 0, sizeof *c); c->tool = -1; return; }
    const uint8_t risk = chat_tools[o->tool].risk;
    bool agree = mc.tool == o->tool;
    for (int k = 0; k < mc.nchoices; k++) if (mc.choices[k] == o->tool) agree = true;
    chat_from_tags(lx, o->tool, o->tags, o->bval, c);
    bool unsure = risk != CHAT_READ && o->p < t_change;
    bool held = risk == CHAT_DANGER && !agree && !(o->p >= danger_alone && !c->missing[0]);
    if (unsure || held) {
        memset(c, 0, sizeof *c);
        c->tool = -2;
        for (int k = 0; k < 3; k++) {
            int t = o->top_tool[k];
            bool seen = t < 0;
            for (int q = 0; q < c->nchoices; q++) if (c->choices[q] == t) seen = true;
            if (!seen) c->choices[c->nchoices++] = t;
        }
        if (!c->nchoices) c->tool = -1;
        *via = "model, unsure";
    }
    veto(line, c);
}

/* ---------------------------------------------------------------- the conversation */
typedef enum { ST_IDLE, ST_CONFIRM, ST_CHOOSE, ST_WAIT_NODES, ST_WAIT_CTRL, ST_THINK } state_t;
static state_t st;
static uint8_t esc;                                          /* 0 none, 1 after ESC, 2 in ESC [, 3 after ESC O */
static char line[256]; static size_t line_n; static bool line_ready;
static chat_call_t pend;
static char choose_line[256];            /* the request a choice was offered for */
static uint32_t now, wait_until;
static unsigned wait_nodes, done_nodes;
static char node_line[CHAT_NODES][200]; static size_t node_line_n[CHAT_NODES];
static char cap[4096]; static size_t cap_n; static bool capturing, cap_cut;
static const char *wait_reply;
static int wait_tool;                    /* the node tool waited for: a read's answers are kept in cap, said at the end */
static bool more_ok;                     /* cap holds the raw lines of the last answer said in words ('more') */
static chat_call_t last; static bool have_last;   /* the last call offered or run: what "now node 2" and "again" refer to */
static bool model_ok; static float gate_change = 1.0f, gate_danger = 1.0f;
static char model_note[96] = "no model: phrase matching";
static char think_line[256]; static chat_lex_t think_lx; static uint32_t think_until;

static void say(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void say(const char *fmt, ...) {
    char b[512];
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    size_t m = (size_t)n < sizeof b ? (size_t)n : sizeof b - 1;
    chat_out(b, m);
}

static void prompt(void) { say("> "); }

void chat_init(void) {
    have_last = false;
    more_ok = false;
    st = ST_IDLE; line_n = 0; line_ready = false; capturing = false; cap_n = 0; esc = 0;
    memset(node_line_n, 0, sizeof node_line_n);
}

void chat_connected(void) {
    say("\r\nPicoSpinn chat. Ask in plain words, for example:\r\n"
        "  power cycle the nodes | are the links up? | scan the debug ports | reset node 1,0\r\n"
        "'help' lists everything, 'help WORD' the tools about WORD. Anything that changes the tile\r\n"
        "says what it will run and waits for you to agree.\r\n");
    say("(%s)\r\n", model_note);
    prompt();
}

static const char *risk_name(uint8_t r) { return r == CHAT_READ ? "" : r == CHAT_CHANGE ? "  [asks first]" : "  [asks first: dangerous]"; }

static void usage(const chat_tool_t *t, char *out, size_t cap) {
    copy_str(out, cap, t->name);
    size_t n = strlen(out);
    for (const char *a = t->args; *a && n < cap; a++) {
        if (*a == '?') continue;
        bool opt = a[1] == '?';
        const char *nm = *a == 'n' ? "N" : *a == 'N' ? "N|all" : *a == 'x' ? "HEX" : *a == 'm' ? "MS" : *a == 's' ? "SECONDS" : *a == 'b' ? "0|1" : "NUM";
        n += (size_t)snprintf(out + n, cap - n, opt ? " [%s]" : " %s", nm);
    }
}

static void help(const char *about) {
    utt_t u; read_line(about, &u);
    unsigned shown = 0;
    for (unsigned i = 0; i < chat_ntools; i++) {
        const chat_tool_t *t = &chat_tools[i];
        if (u.nw && !strstr(t->name, u.w[0]) && !strstr(t->keys, u.w[0]) && !strstr(t->also, u.w[0]) && !strstr(t->help, u.w[0])) continue;
        char us[48]; usage(t, us, sizeof us);
        say("  %-22s %s%s\r\n", us, t->help, risk_name(t->risk));
        shown++;
    }
    if (!shown) say("nothing about '%s'; 'help' lists everything\r\n", about);
    else if (!u.nw) say("Type a tool as shown (power.cycle 1000) or say it in words. Ctrl-C cancels a wait.\r\n"
                        "After a request: 'now node 2' or 'and all nodes' asks the same of other nodes, 'again' repeats it,\r\n"
                        "'more' shows the lines behind an answer.\r\n");
}

/* print what came back: '@' lines, readably */
static void show_line(const char *prefix, const char *s, size_t n) {
    while (n && (s[n - 1] == '\r' || s[n - 1] == '\n')) n--;
    if (!n) return;
    if (n >= 4 && !strncmp(s, "@err", 4)) { say("%s  error:%.*s\r\n", prefix, (int)(n - 4), s + 4); return; }
    if (s[0] == '@') { s++; n--; }
    say("%s  %.*s\r\n", prefix, (int)n, s);
}

static void show_captured(void) {
    size_t i = 0;
    while (i < cap_n) {
        size_t j = i;
        while (j < cap_n && cap[j] != '\n') j++;
        show_line("", cap + i, j - i);
        i = j + 1;
    }
    if (cap_cut) say("  (more output was cut)\r\n");
    cap_n = 0; cap_cut = false;
}

/* cap's lines as they came; a node's are kept as "k|line" */
static void show_raw(void) {
    size_t i = 0;
    while (i < cap_n) {
        size_t j = i;
        while (j < cap_n && cap[j] != '\n') j++;
        if (j - i >= 2 && cap[i] >= '0' && cap[i] < (char)('0' + CHAT_NODES) && cap[i + 1] == '|') {
            char pre[16]; snprintf(pre, sizeof pre, "  %s", NODE_NAME[cap[i] - '0']);
            show_line(pre, cap + i + 2, j - i - 2);
        } else show_line("", cap + i, j - i);
        i = j + 1;
    }
    if (cap_cut) say("  (more output was cut)\r\n");
}

/* a read's output: in words if chat_answer knows it, else as it came. The raw lines stay for 'more'. */
static bool answer(int tool, unsigned asked, unsigned answered) {
    char a[480];
    if (cap_cut || !chat_answer(tool, cap, cap_n, asked, answered, a, sizeof a)) { show_raw(); cap_n = 0; cap_cut = false; return false; }
    say("  %s\r\n  ('more' shows what came back)\r\n", a);
    more_ok = true;
    return true;
}

static void finish(void) { st = ST_IDLE; prompt(); }

static void run(const chat_call_t *c) {
    const chat_tool_t *t = &chat_tools[c->tool];
    char cmd[200];
    chat_expand(c, cmd, sizeof cmd);
    more_ok = false; cap_n = 0; cap_cut = false;
    if (t->cmd[0] == '>') {                                   /* a line for nodes */
        unsigned nodes = t->cmd[1] == '0' ? 1u : (c->nodes ? c->nodes : 0xFu);
        wait_nodes = done_nodes = 0;
        wait_tool = t->risk == CHAT_READ ? c->tool : -1;
        if (nodes == 0xFu) say("-> all 4 nodes: %s\r\n", cmd);
        else for (unsigned k = 0; k < CHAT_NODES; k++) if (nodes & (1u << k)) say("-> node %s: %s\r\n", NODE_NAME[k], cmd);
        for (unsigned k = 0; k < CHAT_NODES; k++) {
            if (!(nodes & (1u << k))) continue;
            if (chat_send_node(k, cmd)) { wait_nodes |= 1u << k; node_line_n[k] = 0; }
            else say("  node %s: cannot send (nodes powered off?)\r\n", NODE_NAME[k]);
        }
        if (!wait_nodes) { finish(); return; }
        wait_reply = t->reply;
        wait_until = now + (t->reply && !strcmp(t->reply, "@end") ? 1500u : 800u);
        st = ST_WAIT_NODES;
        return;
    }
    say("-> %s\r\n", cmd);
    cap_n = 0; cap_cut = false;
    capturing = true;
    chat_run_ctrl(cmd);
    if (t->reply) {                                           /* the answer comes later */
        uint32_t ms = 5000u;
        if (t->flags & CHAT_F_WAITSECS) ms += 1000u * (uint32_t)strtoul(c->arg[0], 0, 10);
        show_captured();
        wait_reply = t->reply; wait_until = now + ms;
        st = ST_WAIT_CTRL;
        return;
    }
    capturing = false;
    if (t->risk == CHAT_READ) answer(c->tool, 0, 0);
    else show_captured();
    finish();
}

static void propose(const chat_call_t *c) {
    const chat_tool_t *t = &chat_tools[c->tool];
    last = *c; have_last = true;
    char cmd[200];
    chat_expand(c, cmd, sizeof cmd);
    if (t->risk == CHAT_READ) { run(c); return; }
    pend = *c;
    say("%s: %s\r\n", t->name, t->help);
    char what[160];
    chat_describe_args(c, what, sizeof what);
    if (what[0]) say("  %s\r\n", what);
    if (t->cmd[0] == '>') say("  will send to node %s: %s\r\n", t->cmd[1] == '0' ? "(0,0)" : (c->nodes == 0xFu ? "all" : c->arg[0]), cmd);
    else say("  will run: %s\r\n", cmd);
    say(t->risk == CHAT_DANGER ? "  Type yes to go ahead: " : "  Go ahead? [y/N] ");
    st = ST_CONFIRM;
}

static void act(chat_call_t *cp, const char *l);

/* A follow-up to the last call: "again", "now node 2", "what about the root", "and all nodes too". Only words
 * that carry no request of their own, plus nodes: anything else is a new request. The call is the last one with
 * its nodes replaced (other arguments kept), and it is offered exactly like a new one. */
static bool follow_up(const char *l, chat_call_t *c) {
    if (!have_last) return false;
    static const char *const FILL[] = { "now", "and", "also", "same", "for", "what", "about", "how", "the", "do", "it", "on",
        "please", "pls", "plz", "too", "then", "with", "ok", "okay", "that", "this", "one", "again", "repeat", "once", "node", "board",
        "all", "every", "each", "both", "of", "them", "to", "try", "just", "root", "instead", "as", "well", "thank",
        "thanks", "but", "next", "over", "redo", "can", "you", "a", "in", 0 };
    utt_t u;
    read_line(l, &u);
    if (!u.nw && !u.nnum && !u.nnodes) return false;
    for (int i = 0; i < u.nw; i++) {
        bool fill = false;
        for (int k = 0; FILL[k] && !fill; k++) fill = !strcmp(u.w[i], FILL[k]);
        if (!fill) return false;
    }
    int bare = -1;                                        /* a bare small number is a node ("and 3") */
    for (int i = 0; i < u.nnum; i++) {
        if (u.num[i].hex || u.num[i].unit || u.num[i].val >= CHAT_NODES || bare >= 0) return false;
        bare = (int)u.num[i].val;
    }
    if (bare >= 0) { if (u.nnodes) return false; u.nodes = 1u << bare; u.nnodes = 1; }
    bool again = has_word(&u, "again") || has_word(&u, "repeat") || has_word(&u, "redo") || has_word(&u, "same");
    *c = last;
    c->direct = false; c->missing[0] = 0; c->nchoices = 0;
    if (!u.nnodes && !u.all) return again;               /* "again": the same call */
    const chat_tool_t *t = &chat_tools[last.tool];
    int k = 0, at = -1; char type = 0;
    for (const char *a = t->args; *a; a++) { if (*a == '?') continue; if (*a == 'n' || *a == 'N') { at = k; type = *a; break; } k++; }
    if (at < 0) return false;                             /* the last tool takes no node: a new request */
    while (c->nargs <= at) c->arg[c->nargs++][0] = 0;
    unsigned want = u.all ? 0xFu : u.nodes;
    if (type == 'n' && __builtin_popcount(want) != 1) return false;   /* one node only: let the parsers say so */
    c->nodes = want;
    if (__builtin_popcount(want) == 1) snprintf(c->arg[at], sizeof c->arg[at], "%u", (unsigned)__builtin_ctz(want));
    else if (want == 0xFu) copy_str(c->arg[at], sizeof c->arg[at], "all");
    else if (t->cmd[0] == '>') copy_str(c->arg[at], sizeof c->arg[at], "some");
    else copy_str(c->missing, sizeof c->missing, "one node or all");
    chat_check_call(c);
    return true;
}

static void handle(char *l) {
    while (*l == ' ') l++;
    size_t n = strlen(l);
    while (n && l[n - 1] == ' ') l[--n] = 0;
    if (st == ST_CONFIRM) {
        bool yes = chat_tools[pend.tool].risk == CHAT_DANGER ? !strcmp(l, "yes") : (!strcmp(l, "y") || !strcmp(l, "yes"));
        if (yes) run(&pend); else { say("  not done\r\n"); finish(); }
        return;
    }
    if (st == ST_CHOOSE) {
        int k = atoi(l);
        st = ST_IDLE;
        if (k >= 1 && k <= pend.nchoices) {
            utt_t u; read_line(choose_line, &u);
            chat_call_t c; memset(&c, 0, sizeof c);
            fill_args(pend.choices[k - 1], &u, &c);
            if (c.missing[0]) { char us[48]; usage(&chat_tools[c.tool], us, sizeof us); say("  %s needs %s: %s\r\n", chat_tools[c.tool].name, c.missing, us); finish(); }
            else propose(&c);
            return;
        }
        if (!*l) { say("  never mind\r\n"); finish(); return; }
        /* anything else is a new request */
    }
    if (!*l) { prompt(); return; }
    if (l[0] == '!') { say("@err this is the tile controller's chat port: console commands go to port 0\r\n"); prompt(); return; }
    if (!strcmp(l, "help") || !strcmp(l, "?") || !strcmp(l, "tools")) { help(""); prompt(); return; }
    if (!strcmp(l, "more") || !strcmp(l, "details") || !strcmp(l, "raw")) {
        if (more_ok) show_raw(); else say("  nothing more to show\r\n");
        prompt(); return;
    }
    if (!strncmp(l, "help ", 5)) { help(l + 5); prompt(); return; }
    chat_call_t c;
    if (follow_up(l, &c)) {                               /* "now node 2", "again": the last call, said so */
        char what[160];
        chat_describe_args(&c, what, sizeof what);
        say("  (as before: %s%s%s)\r\n", chat_tools[c.tool].name, what[0] ? ", " : "", what);
        act(&c, l);
        return;
    }
    /* the model, if there is one and the request is not a tool's own name; else the phrase matcher */
    chat_parse(l, &c);
    if (model_ok && !c.direct) {
        chat_lex(l, &think_lx);
        if (chat_model_start(&think_lx)) {
            copy_str(think_line, sizeof think_line, l);
            think_until = now + 3000u;
            st = ST_THINK;
            return;
        }
    }
    act(&c, l);
}

/* what a request became: do it, ask which, or say what is missing */
static void act(chat_call_t *cp, const char *l) {
    chat_call_t c = *cp;
    if (c.tool == -1 && c.missing[0]) { say("  I can't do that: %s.\r\n", c.missing); prompt(); return; }
    if (c.tool == -1) { say("  I don't know how to do that. 'help' lists what I can do.\r\n"); prompt(); return; }
    if (c.tool == -2) {
        say("  That could be:\r\n");
        for (int i = 0; i < c.nchoices; i++) say("   %d) %-12s %s\r\n", i + 1, chat_tools[c.choices[i]].name, chat_tools[c.choices[i]].help);
        say("  Which? (number, or Enter for none) ");
        pend = c;
        copy_str(choose_line, sizeof choose_line, l);   /* kept to fill the arguments from */
        st = ST_CHOOSE;
        return;
    }
    if (c.missing[0]) {
        char us[48]; usage(&chat_tools[c.tool], us, sizeof us);
        say("  %s needs %s: %s\r\n", chat_tools[c.tool].name, c.missing, us);
        prompt();
        return;
    }
    propose(&c);
}

/* Keys that send escape sequences (arrows, Delete, Home, F-keys: ESC [ ... final, or ESC O x) are
 * swallowed whole; the line has no cursor to move. */

void chat_input(const uint8_t *p, size_t n) {
    for (size_t k = 0; k < n; k++) {
        char ch = (char)p[k];
        if (esc == 1) { esc = ch == '[' ? 2 : ch == 'O' ? 3 : 0; continue; }
        if (esc == 2) { if (ch >= 0x40 && ch <= 0x7E) esc = 0; continue; }
        if (esc == 3) { esc = 0; continue; }
        if (ch == 27) { esc = 1; continue; }
        if (ch == 3) {                                       /* Ctrl-C */
            if (st == ST_WAIT_NODES || st == ST_WAIT_CTRL || st == ST_THINK) { capturing = false; say("^C (stopped waiting)\r\n"); finish(); }
            else { line_n = 0; line_ready = false; say("^C\r\n"); if (st != ST_IDLE) say("  not done\r\n"); finish(); }
            continue;
        }
        if (line_ready) continue;                            /* one line at a time */
        if (ch == '\r' || ch == '\n') {
            if (ch == '\n' && k && p[k - 1] == '\r') continue;
            line[line_n] = 0; line_ready = true;
            say("\r\n");
            continue;
        }
        if (ch == 8 || ch == 127) { if (line_n) { line_n--; say("\b \b"); } continue; }
        if ((unsigned char)ch < 32) continue;
        if (line_n < sizeof line - 1) { line[line_n++] = ch; chat_out(&ch, 1); }
    }
}

bool chat_capturing(void) { return capturing; }

void chat_on_ctrl_text(const char *s, size_t n) {
    for (size_t k = 0; k < n; k++) {
        if (s[k] == '\r') continue;
        if (cap_n < sizeof cap) cap[cap_n++] = s[k]; else cap_cut = true;
    }
    if (st == ST_WAIT_CTRL && wait_reply) {
        size_t i = 0;                                        /* show finished lines; stop at the reply */
        while (i < cap_n) {
            size_t j = i;
            while (j < cap_n && cap[j] != '\n') j++;
            if (j == cap_n) break;
            show_line("", cap + i, j - i);
            bool end = (size_t)(j - i) >= strlen(wait_reply) && !strncmp(cap + i, wait_reply, strlen(wait_reply));
            i = j + 1;
            if (end) { capturing = false; cap_n = 0; finish(); return; }
        }
        memmove(cap, cap + i, cap_n - i); cap_n -= i;
    }
}

void chat_on_node_text(unsigned node, const uint8_t *p, size_t n) {
    if (st != ST_WAIT_NODES || node >= CHAT_NODES || !(wait_nodes & (1u << node))) return;
    for (size_t k = 0; k < n; k++) {
        char ch = (char)p[k];
        if (ch == '\r') continue;
        if (ch != '\n') { if (node_line_n[node] < sizeof node_line[0] - 1) node_line[node][node_line_n[node]++] = ch; continue; }
        const char *l = node_line[node]; size_t ln = node_line_n[node];
        node_line_n[node] = 0;
        if (!ln || l[0] != '@') continue;                    /* the node's 2 s report, and the like */
        if (wait_tool >= 0) {                                /* a read: kept, said when every node is done */
            if (cap_n + ln + 3 <= sizeof cap) {
                cap[cap_n++] = (char)('0' + node); cap[cap_n++] = '|';
                memcpy(cap + cap_n, l, ln); cap_n += ln; cap[cap_n++] = '\n';
            } else cap_cut = true;
        } else {
            char pre[16]; snprintf(pre, sizeof pre, "  %s", NODE_NAME[node]);
            show_line(pre, l, ln);
        }
        size_t rl = wait_reply ? strlen(wait_reply) : 0;
        if ((rl && ln >= rl && !strncmp(l, wait_reply, rl)) || (ln >= 4 && !strncmp(l, "@err", 4))) {
            done_nodes |= 1u << node;
            if (done_nodes == wait_nodes) { if (wait_tool >= 0) answer(wait_tool, wait_nodes, done_nodes); finish(); return; }
        }
    }
}

void chat_model_available(bool yes, float t_change, float danger_alone, const char *note) {
    model_ok = yes; gate_change = t_change; gate_danger = danger_alone;
    copy_str(model_note, sizeof model_note, note);
}

void chat_model_answer(const struct chat_model_out *o) {
    if (st != ST_THINK) return;                                 /* given up on, or cancelled */
    chat_call_t c; const char *via;
    chat_decide(think_line, &think_lx, o, gate_change, gate_danger, &c, &via);
    st = ST_IDLE;
    act(&c, think_line);
}

void chat_task(uint32_t now_ms) {
    now = now_ms;
    if (st == ST_THINK && (int32_t)(now - think_until) >= 0) {   /* no answer: the phrase matcher's, then */
        chat_call_t c;
        chat_parse(think_line, &c);
        st = ST_IDLE;
        say("  (the model did not answer; phrase matching)\r\n");
        act(&c, think_line);
    }
    if ((st == ST_WAIT_NODES || st == ST_WAIT_CTRL) && (int32_t)(now - wait_until) >= 0) {
        if (st == ST_WAIT_NODES && !(wait_tool >= 0 && done_nodes && answer(wait_tool, wait_nodes, done_nodes)))   /* words name the silent */
            for (unsigned k = 0; k < CHAT_NODES; k++)
                if ((wait_nodes & ~done_nodes) & (1u << k)) say("  %s: no answer (powered off, or not running picospinn_exp?)\r\n", NODE_NAME[k]);
        if (st == ST_WAIT_CTRL) { show_captured(); say("  (stopped waiting for the rest)\r\n"); capturing = false; }
        finish();
    }
    if (line_ready && (st == ST_IDLE || st == ST_CONFIRM || st == ST_CHOOSE)) {
        char l[256]; memcpy(l, line, sizeof l);
        line_n = 0; line_ready = false;
        handle(l);
    }
}
