/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The chat port (CDC 5): ask the tile controller for things in plain words.
 *
 * Everything the chat can do is a tool in a registry (chat.c): a name, its arguments, the
 * console command it becomes, and how much it can change (read / change / danger). A line typed
 * here is turned into one tool call, either written out ("power.cycle 1000") or matched from
 * plain words ("restart the nodes for a second"). Calls that change anything say exactly what
 * they will run and wait for "y" (or "yes" for the dangerous ones) before they run.
 *
 * The phrase matcher here is the first way in. The language model planned for core 1 will be a
 * second: it produces the same tool calls from the same registry, and everything after the call
 * (confirmation, running it, collecting the answers) stays as it is.
 *
 * Lines starting with '!' are console commands for port 0 and are refused here with an @err that
 * names the tile controller, so tools probing every port (psload.py) skip this one.
 *
 * Portable: the controller's main loop supplies the few things below that touch hardware, and the
 * host test supplies its own (tests/test_chat.c).
 */
#ifndef PICOSPINN_CTRL_CHAT_H
#define PICOSPINN_CTRL_CHAT_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CHAT_NODES 4

typedef enum { CHAT_READ, CHAT_CHANGE, CHAT_DANGER } chat_risk_t;

/* ---- called by the controller's main loop ---- */
void chat_init(void);
void chat_connected(void);                                  /* the chat port was opened: greet */
void chat_input(const uint8_t *p, size_t n);                /* bytes typed on the chat port */
void chat_task(uint32_t now_ms);                            /* often */
bool chat_capturing(void);                                  /* true: console output belongs to the chat now */
void chat_on_ctrl_text(const char *s, size_t n);            /* console output while chat_capturing() */
void chat_on_node_text(unsigned node, const uint8_t *p, size_t n);   /* everything a node prints */

/* ---- supplied by the controller's main loop (or a test) ---- */
void chat_out(const char *s, size_t n);                     /* text for the chat port */
void chat_run_ctrl(char *line);                             /* run a console command; its output comes back
                                                               through chat_on_ctrl_text (the line may be changed) */
bool chat_send_node(unsigned node, const char *line);       /* a line for a node's console; false: cannot now */

/* ---- the registry, for tests and for the model's grammar later ---- */
typedef struct {
    const char *name;       /* "power.cycle" */
    const char *args;       /* one letter per argument, '?' after an optional one:
                               n node 0-3 | N node(s) or all | x hex | u number | m milliseconds |
                               s seconds | b 0 or 1 */
    const char *cmd;        /* console line, $1..$3 = arguments; ">..." = a line for the node(s) of the
                               first argument, ">0..." = a line for node 0 (the root) */
    const char *reply;      /* the reply line that ends the answer (node lines, or late console output) */
    const char *help;
    const char *keys;       /* groups separated by '|': each group must have a word in the line */
    const char *also;       /* more words that make this tool likelier */
    uint8_t risk;           /* chat_risk_t */
    uint8_t flags;          /* CHAT_F_* */
    const char *argnames;   /* one word per argument, for the confirmation: "node address value" */
} chat_tool_t;
#define CHAT_F_ALLNODES 1u  /* acts on every node at once (power): unlikely when one node is named */
#define CHAT_F_WAITSECS 2u  /* the answer comes after "seconds" (argument 1) plus 5 s */

extern const chat_tool_t chat_tools[];
extern const unsigned chat_ntools;

/* The call a line becomes, for tests: tool index (-1 none, -2 several fit), arguments as text
 * (a node as 0-3, or "all"), and the console lines it will run. */
typedef struct {
    int tool;
    int nargs;
    char arg[3][24];
    unsigned nodes;         /* node lines: which nodes */
    char missing[64];       /* what is missing, if anything */
    int choices[3]; int nchoices;
    bool direct;            /* written as the tool's own name ("power.cycle 1000"): taken as written */
} chat_call_t;
void chat_parse(const char *line, chat_call_t *c);
/* What the target rules out, whichever parser made the call: an SWD address must be word-aligned (so an
 * address and value given the wrong way round is caught). Sets c->missing to say what is wrong. */
void chat_check_call(chat_call_t *c);
/* The call's arguments with their meaning: "node (0,1), address 0x40014000, value 0x00000001" */
void chat_describe_args(const chat_call_t *c, char *out, size_t cap);
int chat_expand(const chat_call_t *c, char *out, size_t cap);   /* the console line (or node line); its length */

/* A fingerprint of the registry (names, arguments, commands, risk), FNV-1a. A trained model carries the
 * hash of the registry it learned; a model whose hash differs is refused and the phrase matcher used. */
uint32_t chat_registry_hash(void);

/* ---- what the model sees, and how its answer becomes a call ----
 * chat_lex: the request as lower-case words, with every literal replaced by a placeholder:
 *   <num>  a number (with its unit, if one follows: ms, s, k, M)     <hex>  0x... or a long hex word
 *   <node> "(1,0)", "1,0", "root"                                     <all>  all, every, each, both
 * The model reads the words, picks a tool, and tags each placeholder with the argument it fills (or
 * none). chat_from_tags turns that into the call, with the same conversions as the phrase matcher
 * (units, nodes as masks, hex as typed). */
#define CHAT_LEX_MAX 48
#define CHAT_LIT_MAX 8
enum { CHAT_LIT_NUM = 1, CHAT_LIT_HEX, CHAT_LIT_NODE, CHAT_LIT_ALL };
typedef struct {
    uint8_t kind;           /* CHAT_LIT_* */
    char unit;              /* 'm' ms, 's' seconds, 'k' kilo, 'M' mega, 0 none */
    uint64_t milli;         /* a number times 1000 ("4.5" = 4500), a node's index for <node> */
    char text[24];          /* as typed */
} chat_lit_t;
typedef struct {
    char tok[CHAT_LEX_MAX][16];
    uint8_t lit[CHAT_LEX_MAX];          /* 1 + literal index for a placeholder, 0 for a word */
    int ntok;
    chat_lit_t lits[CHAT_LIT_MAX];
    int nlit;
} chat_lex_t;
void chat_lex(const char *line, chat_lex_t *lx);
/* tags[i]: 0 = literal i fills nothing, k = it fills the tool's argument k (1-based). bval: the value of a
 * 0-or-1 argument the model read from the meaning ("start it automatically" = 1), or -1 */
void chat_from_tags(const chat_lex_t *lx, int tool, const uint8_t *tags, int bval, chat_call_t *c);

/* ---- the language model (chat_model.h), when the controller has one ----
 * The chat lexes a request and hands it over (chat_model_start, supplied); the answer comes back later
 * (chat_model_answer), and chat_decide turns it into the call with the gate the model was tuned with. With no
 * model, or while it is busy, the phrase matcher answers as before. */
struct chat_model_out;
bool chat_model_start(const chat_lex_t *lx);                     /* supplied: false if there is no model, or it is busy */
void chat_model_answer(const struct chat_model_out *o);          /* the model's answer to the last chat_model_start */
void chat_model_available(bool yes, float t_change, float danger_alone, const char *note);
/* The call for a request, from the phrase matcher and the model's answer (o: none, use the matcher):
 *  - a request written as a tool's own name is taken as written;
 *  - the model's "none" is no tool;
 *  - a change or dangerous tool needs confidence t_change; a dangerous one also needs the phrase matcher to name
 *    it, or confidence danger_alone with every argument decoded;
 *  - otherwise the chat offers the model's likeliest tools (c->tool -2).
 * *via: "name", "matcher", "model" or "model, unsure". Pure: the host tests and the console's !chat parse use it. */
void chat_decide(const char *line, const chat_lex_t *lx, const struct chat_model_out *o, float t_change, float danger_alone,
                 chat_call_t *c, const char **via);
#endif
