/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * chat_eval: the chat's registry and phrase matcher on the host, for the model's data and evaluation
 * (tools/chat/model).
 *
 *   chat_eval --registry      the tool registry as JSON (and its hash)
 *   chat_eval < lines.txt     one JSON line per input line: the call the phrase matcher makes of it
 *   chat_eval --lex           one JSON line per input line: what the model sees (chat_lex)
 *   chat_eval --model FILE    one JSON line per input line: what the C engine (chat_model.c) answers, in the
 *                             shape train.py's predict gives: {"cls", "p", "top", "tags"}; the time per request
 *                             goes to stderr
 *   chat_eval --decide FILE [MAXT]   the whole decision as the controller makes it (engine, gate, phrase matcher):
 *                             the call per line, as the phrase matcher's lines plus "via" and "p"; MAXT: the
 *                             controller's token limit (CM_MAXT there)
 *   chat_eval --decode        input lines "TOOL<tab>TAGS<tab>TEXT" (TAGS: one number per placeholder, comma
 *                             separated; TOOL a name, NAME@V for a 0-or-1 argument read from the meaning, or
 *                             none): the call the model's answer makes (chat_from_tags)
 *
 * Output per line: {"tool": NAME | "none" | "ambiguous", "args": [...], "nodes": MASK, "missing": "...",
 * "choices": [NAMES]}
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "chat.h"
#include "chat_model.h"

void chat_out(const char *s, size_t n) { (void)s; (void)n; }
bool chat_model_start(const chat_lex_t *lx) { (void)lx; return false; }
void chat_run_ctrl(char *line) { (void)line; }
bool chat_send_node(unsigned node, const char *line) { (void)node; (void)line; return false; }

static void js(const char *s) {
    putchar('"');
    for (; *s; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') { putchar('\\'); putchar(c); }
        else if (c < 32) printf("\\u%04x", c);
        else putchar(c);
    }
    putchar('"');
}

static void registry(void) {
    printf("{\"hash\": \"%08x\", \"tools\": [\n", (unsigned)chat_registry_hash());
    for (unsigned i = 0; i < chat_ntools; i++) {
        const chat_tool_t *t = &chat_tools[i];
        printf("  {\"name\": "); js(t->name);
        printf(", \"args\": [");
        int first = 1;
        for (const char *a = t->args; *a; a++) {
            if (*a == '?') continue;
            printf("%s{\"type\": \"%c\", \"optional\": %s}", first ? "" : ", ", *a, a[1] == '?' ? "true" : "false");
            first = 0;
        }
        printf("], \"cmd\": "); js(t->cmd);
        printf(", \"reply\": "); if (t->reply) js(t->reply); else printf("null");
        printf(", \"risk\": \"%s\"", t->risk == CHAT_READ ? "read" : t->risk == CHAT_CHANGE ? "change" : "danger");
        printf(", \"all_nodes\": %s", (t->flags & CHAT_F_ALLNODES) ? "true" : "false");
        printf(", \"argnames\": "); if (t->argnames) js(t->argnames); else printf("null");
        printf(", \"help\": "); js(t->help);
        printf(", \"keys\": "); js(t->keys);
        printf(", \"also\": "); js(t->also);
        printf("}%s\n", i + 1 < chat_ntools ? "," : "");
    }
    printf("]}\n");
}

static void print_lex(const char *line) {
    chat_lex_t lx;
    chat_lex(line, &lx);
    printf("{\"tokens\": [");
    for (int i = 0; i < lx.ntok; i++) { if (i) printf(", "); js(lx.tok[i]); }
    printf("], \"lits\": [");
    static const char *const KIND[] = { "", "num", "hex", "node", "all" };
    for (int i = 0; i < lx.nlit; i++) {
        const chat_lit_t *l = &lx.lits[i];
        printf("%s{\"kind\": \"%s\", \"text\": ", i ? ", " : "", KIND[l->kind]);
        js(l->text);
        printf(", \"milli\": %llu, \"unit\": \"%s\"}", (unsigned long long)l->milli, l->unit ? (char[2]){ l->unit, 0 } : "");
    }
    printf("]}\n");
}

static chat_model_ws_t ws;

static void print_call(const chat_call_t *c, const char *via, double p) {
    printf("{\"tool\": ");
    if (c->tool >= 0) js(chat_tools[c->tool].name); else js(c->tool == -2 ? "ambiguous" : "none");
    printf(", \"args\": [");
    for (int k = 0; k < c->nargs; k++) { if (k) printf(", "); js(c->arg[k]); }
    printf("], \"nodes\": %u, \"missing\": ", c->nodes);
    js(c->missing);
    printf(", \"choices\": [");
    for (int k = 0; k < c->nchoices; k++) { if (k) printf(", "); js(c->choices[k] >= 0 ? chat_tools[c->choices[k]].name : "none"); }
    printf("]");
    if (via) { printf(", \"via\": "); js(via); printf(", \"p\": %.6f", p); }
    printf("}\n");
}

static int run_model(const char *path, bool decide, unsigned maxt) {
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "%s: cannot open\n", path); return 1; }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *blob = malloc((size_t)n);
    if (!blob || fread(blob, 1, (size_t)n, f) != (size_t)n) { fprintf(stderr, "%s: cannot read\n", path); return 1; }
    fclose(f);
    chat_model_t m;
    cm_err_t e = chat_model_open(&m, blob, (size_t)n, chat_registry_hash());
    if (e != CM_OK) { fprintf(stderr, "%s: %s\n", path, chat_model_err_str(e)); return 1; }
    m.maxt = maxt;
    m.int8 = getenv("CHAT_MODEL_INT8") && *getenv("CHAT_MODEL_INT8") == '1';   /* the integer products */
    char line[512];
    double secs = 0; unsigned count = 0, tokens = 0;
    while (fgets(line, sizeof line, stdin)) {
        size_t len = strlen(line);
        while (len && (line[len - 1] == '\n' || line[len - 1] == '\r')) line[--len] = 0;
        chat_lex_t lx; chat_lex(line, &lx);
        chat_model_out_t o;
        clock_t t0 = clock();
        chat_model_run(&m, &lx, &ws, &o);
        secs += (double)(clock() - t0) / CLOCKS_PER_SEC; count++; tokens += (unsigned)lx.ntok;
        if (decide) {
            chat_call_t c; const char *via;
            chat_decide(line, &lx, &o, m.h.t_change, m.h.danger_alone, &c, &via);
            print_call(&c, via, (double)o.p);
            continue;
        }
        char name[48];
        chat_model_class(&m, o.cls, name, sizeof name);
        printf("{\"cls\": "); js(name);
        printf(", \"p\": %.7f, \"top\": [", (double)o.p);
        for (int k = 0; k < 3; k++) { chat_model_class(&m, o.top[k], name, sizeof name); if (k) printf(", "); js(name); }
        printf("], \"tags\": [");
        for (int k = 0; k < o.ntags; k++) printf("%s%u", k ? ", " : "", o.tags[k]);
        printf("]}\n");
    }
    if (count) fprintf(stderr, "chat_model: %u requests, %.1f tokens each, %.3f ms each on this host\n", count,
                       (double)tokens / count, 1000.0 * secs / count);
    free(blob);
    return 0;
}

int main(int argc, char **argv) {
    if (argc > 1 && !strcmp(argv[1], "--registry")) { registry(); return 0; }
    if (argc > 2 && !strcmp(argv[1], "--model")) return run_model(argv[2], false, 0);
    if (argc > 2 && !strcmp(argv[1], "--decide")) return run_model(argv[2], true, argc > 3 ? (unsigned)atoi(argv[3]) : 0);
    bool lex = argc > 1 && !strcmp(argv[1], "--lex"), decode = argc > 1 && !strcmp(argv[1], "--decode");
    char line[512];
    while (fgets(line, sizeof line, stdin)) {
        size_t n = strlen(line);
        while (n && (line[n - 1] == '\n' || line[n - 1] == '\r')) line[--n] = 0;
        if (lex) { print_lex(line); fflush(stdout); continue; }
        chat_call_t c;
        if (decode) {
            char *tab1 = strchr(line, '\t'), *tab2 = tab1 ? strchr(tab1 + 1, '\t') : 0;
            if (!tab2) { printf("{\"tool\": \"none\", \"args\": [], \"nodes\": 0, \"missing\": \"bad input\", \"choices\": []}\n"); continue; }
            *tab1 = 0; *tab2 = 0;
            int tool = -1, bval = -1;
            char *at = strchr(line, '@');
            if (at) { *at = 0; bval = atoi(at + 1); }
            for (unsigned i = 0; i < chat_ntools; i++) if (!strcmp(chat_tools[i].name, line)) tool = (int)i;
            chat_lex_t lx; chat_lex(tab2 + 1, &lx);
            uint8_t tags[CHAT_LIT_MAX] = { 0 };
            int k = 0;
            for (char *t = tab1 + 1; *t && k < CHAT_LIT_MAX;) {
                tags[k++] = (uint8_t)strtoul(t, &t, 10);
                if (*t == ',') t++; else break;
            }
            chat_from_tags(&lx, tool, tags, bval, &c);
        } else chat_parse(line, &c);
        printf("{\"tool\": ");
        if (c.tool >= 0) js(chat_tools[c.tool].name); else js(c.tool == -2 ? "ambiguous" : "none");
        printf(", \"args\": [");
        for (int k = 0; k < c.nargs; k++) { if (k) printf(", "); js(c.arg[k]); }
        printf("], \"nodes\": %u, \"missing\": ", c.nodes);
        js(c.missing);
        printf(", \"choices\": [");
        for (int k = 0; k < c.nchoices; k++) { if (k) printf(", "); js(chat_tools[c.choices[k]].name); }
        printf("]}\n");
        fflush(stdout);
    }
    return 0;
}
