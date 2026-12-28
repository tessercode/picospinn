/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* The chat port (src/controller/chat.c): plain words become the right tool call, changes wait for
 * a yes, node answers are collected, and console commands are refused with an @err that psload's
 * probe recognises. The controller's side is faked here. */
#include <stdio.h>
#include <string.h>
#include "check.h"
#include "chat.h"
#include "chat_answer.h"
#include "chat_model.h"

/* ---- the fake controller ---- */
static char out[16384]; static size_t out_n;
static char ran[8][128]; static int nran;
static char sent[8][128]; static unsigned sent_node[8]; static int nsent;
static bool nodes_off;

void chat_out(const char *s, size_t n) { if (out_n + n < sizeof out) { memcpy(out + out_n, s, n); out_n += n; out[out_n] = 0; } }
void chat_run_ctrl(char *line) {
    if (nran < 8) snprintf(ran[nran++], sizeof ran[0], "%s", line);
    const char *reply = !strcmp(line, "!power") ? "@power on for 1234 ms (NODE_PWR_EN high)\r\n@power node (0,0) answered (10 bytes since power-on)\r\n"
                      : !strncmp(line, "!link test", 10) ? "@link test running 2000 ms, payload 200, nodes 0xf, both\r\n"
                      : "@ok\r\n";
    chat_on_ctrl_text(reply, strlen(reply));
}
/* the model: none unless a test switches it on; the request it was given is kept */
static bool model_on; static chat_lex_t model_lx; static int model_asked;
bool chat_model_start(const chat_lex_t *lx) { if (!model_on) return false; model_lx = *lx; model_asked++; return true; }
static int tool_of(const char *name) { for (unsigned i = 0; i < chat_ntools; i++) if (!strcmp(chat_tools[i].name, name)) return (int)i; return -1; }
static char words[480];
static bool in_words(const char *tool, const char *text, unsigned asked, unsigned answered) {
    return chat_answer(tool_of(tool), text, strlen(text), asked, answered, words, sizeof words);
}
static chat_model_out_t answer(const char *tool, float p, const uint8_t *tags, int ntags) {
    chat_model_out_t o; memset(&o, 0, sizeof o);
    o.tool = tool ? tool_of(tool) : -1; o.bval = -1; o.p = p;
    o.top_tool[0] = o.tool; o.top_tool[1] = tool_of("status"); o.top_tool[2] = -1;
    for (int k = 0; k < ntags; k++) o.tags[k] = tags[k];
    o.ntags = ntags;
    return o;
}

bool chat_send_node(unsigned node, const char *line) {
    if (nodes_off) return false;
    if (nsent < 8) { sent_node[nsent] = node; snprintf(sent[nsent++], sizeof sent[0], "%s", line); }
    return true;
}

static void reset(void) { out_n = 0; out[0] = 0; nran = nsent = 0; }
static uint32_t t_ms = 1000;
static void type(const char *s) { chat_input((const uint8_t *)s, strlen(s)); chat_task(t_ms); }
static void node_says(unsigned k, const char *s) { chat_on_node_text(k, (const uint8_t *)s, strlen(s)); chat_task(t_ms); }

static int tool(const char *line) { chat_call_t c; chat_parse(line, &c); return c.tool; }
static const char *name_of(const char *line) {
    int t = tool(line);
    return t >= 0 ? chat_tools[t].name : t == -2 ? "<several>" : "<none>";
}
static void expect(const char *line, const char *want_tool, const char *want_cmd) {
    chat_call_t c; chat_parse(line, &c);
    const char *got = c.tool >= 0 ? chat_tools[c.tool].name : c.tool == -2 ? "<several>" : "<none>";
    check_count++;
    if (strcmp(got, want_tool)) { check_failures++; fprintf(stderr, "'%s' -> %s, wanted %s\n", line, got, want_tool); return; }
    if (!want_cmd) return;
    char cmd[200]; cmd[0] = 0;
    if (!c.missing[0]) chat_expand(&c, cmd, sizeof cmd);
    check_count++;
    if (strcmp(cmd, want_cmd)) { check_failures++; fprintf(stderr, "'%s' -> '%s', wanted '%s' (missing: %s)\n", line, cmd, want_cmd, c.missing); }
}

int main(void) {
    /* every tool in the registry is well formed */
    for (unsigned i = 0; i < chat_ntools; i++) {
        const chat_tool_t *t = &chat_tools[i];
        CHECK(t->name && t->args && t->cmd && t->help && t->keys && t->also);
        CHECK(t->risk <= CHAT_DANGER);
        CHECK(t->cmd[0] == '>' || t->cmd[0] == '!');
        for (unsigned j = 0; j < i; j++) CHECK(strcmp(chat_tools[j].name, t->name) != 0);
        for (const char *a = t->args; *a; a++) CHECK(strchr("nNxumsb?", *a) != 0);
        if (t->cmd[0] == '>' && t->cmd[1] != '0') CHECK(t->args[0] == 'N' && t->reply);   /* node lines name their nodes and their answer */
        /* the bulk transfers stay with the host tools */
        CHECK(!strstr(t->cmd, "!img") && !strstr(t->cmd, "!exp ") && !strstr(t->cmd, "!inj") && !strstr(t->cmd, "!sa begin"));
        /* every argument has a name for the confirmation, and only arguments do */
        {
            unsigned nargs = 0, nnames = 0;
            for (const char *a = t->args; *a; a++) if (*a != '?') nargs++;
            for (const char *p = t->argnames ? t->argnames : ""; *p; p++) if (*p != ' ' && (p == t->argnames || p[-1] == ' ')) nnames++;
            CHECK_EQ(nnames, nargs);
        }
        /* writing a tool's own name always picks it */
        CHECK_EQ(tool(t->name), (int)i);
    }

    /* written out */
    expect("power.cycle 1000", "power.cycle", "!power cycle 1000");
    expect("power.cycle", "power.cycle", "!power cycle");
    expect("swd.read 2 20000000 4", "swd.read", "!swd read 2 20000000 4");
    expect("swd.read 1,0 0x20000000", "swd.read", "!swd read 1 20000000");
    expect("swd.flash all", "swd.flash", "!swd flash all");
    expect("node.info", "node.info", "!info");

    /* plain words */
    expect("power cycle the nodes", "power.cycle", "!power cycle");
    expect("restart all the nodes for 2 seconds", "power.cycle", "!power cycle 2000");
    expect("bounce the tile, 300 ms off", "power.cycle", "!power cycle 300");
    expect("turn the power off", "power.off", "!power off");
    expect("switch node power on", "power.on", "!power on");
    expect("is the power on?", "power", "!power");
    expect("which nodes are answering? check power", "power", "!power");
    expect("reset node 2", "swd.reset", "!swd reset 2");
    expect("restart node (1,1)", "swd.reset", "!swd reset 3");
    expect("reboot 1,0", "swd.reset", "!swd reset 1");
    expect("scan the debug ports", "swd.scan", "!swd scan");
    expect("halt the core on node 3", "swd.halt", "!swd halt 3");
    expect("resume the halted cpu on node 3", "swd.run", "!swd run 3");
    expect("read memory on node 1 at 0x20000000, 8 words", "swd.read", "!swd read 1 20000000 8");
    expect("are the mesh links up?", "node.links", "!links");
    expect("are node 2's links up", "node.links", "!links");
    expect("what firmware are the nodes running", "node.info", "!info");
    expect("set the side channel baud to 4500000", "link.baud", "!link baud 4500000");
    expect("set side channel baud rate 3 mbaud", "link.baud", "!link baud 3000000");
    expect("test the side channels for 10 seconds", "link.test", "!link test 10");
    expect("controller status", "status", "!ctrl");
    expect("stop sync", "sync.off", "!sync off");
    expect("start the sync clock", "sync.on", "!sync on");
    expect("show the last 3 standalone runs log", "sa.log", "!sa log 3");
    expect("what are the nodes doing", "sa.nodes", "!sa nodes");
    expect("start the experiment", "tile.start", "!start");
    expect("stop the experiment", "tile.stop", "!stop");
    expect("experiment status", "tile.status", "!status");
    expect("point the debugger at node 2", "dap.select", "!dap 2");
    expect("erase the standalone deployment", "sa.clear", "!sa clear");
    expect("enable autostart at boot", "sa.auto", "!sa auto 1");
    expect("how much psram does node 0 have", "node.psram", "!psram");
    expect("make me a sandwich", "<none>", 0);

    /* something missing is named, not guessed */
    { chat_call_t c; chat_parse("reset the core", &c); CHECK(c.tool >= 0 && !strcmp(chat_tools[c.tool].name, "swd.reset") && strstr(c.missing, "node")); }
    { chat_call_t c; chat_parse("swd.read 2", &c); CHECK(c.missing[0] != 0); }
    { chat_call_t c; chat_parse("swd.halt 7", &c); CHECK(c.missing[0] != 0); }
    { chat_call_t c; chat_parse("node.info 1,0", &c); CHECK(c.nodes == 2u); }
    { chat_call_t c; chat_parse("node info for nodes 1 and 3", &c); CHECK(c.tool >= 0 && c.nodes == ((1u << 1) | (1u << 3))); }
    /* "0, 1 and 2" is a list of nodes, not the coordinate (0,1); in parentheses or alone it is a coordinate */
    { chat_call_t c; chat_parse("node info for nodes 0, 1 and 2", &c); CHECK(c.tool >= 0 && c.nodes == 7u); }
    { chat_call_t c; chat_parse("node.info 1,0", &c); CHECK(c.nodes == 2u); }
    { chat_call_t c; chat_parse("reset node 1, 0", &c); CHECK(c.tool >= 0 && c.nodes == 2u); }
    { chat_call_t c; chat_parse("node info for (0, 1) and (1,1)", &c); CHECK(c.tool >= 0 && c.nodes == ((1u << 2) | (1u << 3))); }
    { chat_lex_t lx; chat_lex("links on boards 0, 1 and 2", &lx); CHECK(lx.nlit == 3 && lx.lits[0].kind == CHAT_LIT_NUM); }
    { chat_lex_t lx; chat_lex("reset 1, 0", &lx); CHECK(lx.nlit == 1 && lx.lits[0].kind == CHAT_LIT_NODE && lx.lits[0].milli == 1); }

    /* what the target rules out: an SWD address must be word-aligned, whichever parser made the call */
    { chat_call_t c; chat_parse("swd.write 2 40014000 1", &c); CHECK(c.missing[0] == 0); }
    { chat_call_t c; chat_parse("swd.write 2 00000001 40014000", &c); CHECK(strstr(c.missing, "word-aligned") != 0); }
    { chat_call_t c; chat_parse("swd.read 1 0x20000002", &c); CHECK(strstr(c.missing, "word-aligned") != 0); }
    { chat_call_t c; chat_parse("poke 0x00000001 into 0x40014000 on node 2", &c); CHECK(c.tool < 0 || c.missing[0] != 0); }
    {   /* the model's answer with address and value the wrong way round */
        chat_lex_t lx; chat_lex("poke 0x00000001 into 0x40014000 on board (0,1)", &lx);
        int tool = -1;
        for (unsigned i = 0; i < chat_ntools; i++) if (!strcmp(chat_tools[i].name, "swd.write")) tool = (int)i;
        uint8_t swapped[CHAT_LIT_MAX] = { 2, 3, 1 }, right[CHAT_LIT_MAX] = { 3, 2, 1 };
        chat_call_t c;
        chat_from_tags(&lx, tool, swapped, -1, &c);
        CHECK(strstr(c.missing, "word-aligned") != 0);
        chat_from_tags(&lx, tool, right, -1, &c);
        CHECK(c.missing[0] == 0 && !strcmp(c.arg[1], "40014000") && !strcmp(c.arg[2], "00000001"));
    }
    /* each argument with its meaning */
    {
        chat_call_t c; char d[160];
        chat_parse("swd.write 2 40014000 deadbeef", &c); chat_describe_args(&c, d, sizeof d);
        CHECK(!strcmp(d, "node (0,1), address 0x40014000, value 0xdeadbeef"));
        chat_parse("power.cycle 1500", &c); chat_describe_args(&c, d, sizeof d);
        CHECK(!strcmp(d, "off-time 1500 ms"));
        chat_parse("power.cycle", &c); chat_describe_args(&c, d, sizeof d);
        CHECK(d[0] == 0);
        chat_parse("swd.flash all", &c); chat_describe_args(&c, d, sizeof d);
        CHECK(!strcmp(d, "nodes all four"));
        chat_parse("sa.auto 0", &c); chat_describe_args(&c, d, sizeof d);
        CHECK(!strcmp(d, "start-at-power-up no"));
    }

    /* ---- the model's answer through the gate (chat_decide) ---- */
    {
        chat_call_t c; const char *via; chat_lex_t lx;
        const uint8_t t1[1] = { 1 }, write_ok[3] = { 2, 3, 1 }, write_swapped[3] = { 3, 2, 1 };   /* placeholders: address, value, node */
        /* a tool's own name is taken as written, whatever the model says */
        chat_lex("power.cycle 1000", &lx); chat_model_out_t o = answer("swd.reset", 0.99f, t1, 1);
        chat_decide("power.cycle 1000", &lx, &o, 0.95f, 0.99f, &c, &via);
        CHECK(c.tool == tool_of("power.cycle") && !strcmp(via, "name"));
        /* the model's none is no tool */
        chat_lex("make me a sandwich", &lx); o = answer(0, 0.99f, 0, 0);
        chat_decide("make me a sandwich", &lx, &o, 0.95f, 0.99f, &c, &via);
        CHECK(c.tool == -1 && !strcmp(via, "model"));
        /* a confident read runs; an unsure change becomes a choice of the model's likeliest tools */
        chat_lex("turn the boards off and back on, wait 3s", &lx);
        o = answer("power.cycle", 0.999f, t1, 1);
        chat_decide("turn the boards off and back on, wait 3s", &lx, &o, 0.95f, 0.99f, &c, &via);
        CHECK(c.tool == tool_of("power.cycle") && !strcmp(c.arg[0], "3000") && !strcmp(via, "model"));
        o = answer("power.cycle", 0.80f, t1, 1);
        chat_decide("turn the boards off and back on, wait 3s", &lx, &o, 0.95f, 0.99f, &c, &via);
        CHECK(c.tool == -2 && c.nchoices == 2 && c.choices[0] == tool_of("power.cycle") && !strcmp(via, "model, unsure"));
        /* a dangerous tool the matcher does not name: only with 99 % and every argument decoded */
        const char *w = "set 0x20008000 to 0xcafebabe on node 3";
        chat_lex(w, &lx);
        o = answer("swd.write", 0.97f, write_ok, 3);
        chat_decide(w, &lx, &o, 0.95f, 0.99f, &c, &via);
        CHECK(c.tool == -2);
        o = answer("swd.write", 0.995f, write_ok, 3);
        chat_decide(w, &lx, &o, 0.95f, 0.99f, &c, &via);
        CHECK(c.tool == tool_of("swd.write") && !strcmp(c.arg[1], "20008000") && !strcmp(c.arg[2], "cafebabe") && !c.missing[0]);
        /* address and value the wrong way round: refused by the address check, so held */
        o = answer("swd.write", 0.995f, write_swapped, 3);
        chat_decide(w, &lx, &o, 0.95f, 0.99f, &c, &via);
        CHECK(c.tool == -2);
        /* erase, wipe, format...: never swd.flash, from either parser, however sure; typed by name it is as typed */
        const char *e = "erase the flash on node 3";
        chat_lex(e, &lx);
        o = answer("swd.flash", 0.999f, t1, 1);
        chat_decide(e, &lx, &o, 0.95f, 0.99f, &c, &via);
        CHECK(c.tool == -1 && strstr(c.missing, "no tool that erases"));
        chat_decide(e, &lx, 0, 0.95f, 0.99f, &c, &via);
        CHECK(c.tool == -1 && strstr(c.missing, "no tool that erases"));
        chat_lex("wipe node 1's firmware and format it", &lx);
        chat_decide("wipe node 1's firmware and format it", &lx, 0, 0.95f, 0.99f, &c, &via);
        CHECK(c.tool != tool_of("swd.flash"));
        CHECK(tool("swd.flash 3") == tool_of("swd.flash"));
        CHECK(tool("flash node 3 with the uploaded image") == tool_of("swd.flash"));
        CHECK(tool("erase the standalone deployment") == tool_of("sa.clear"));
        /* no model answer: the phrase matcher's */
        chat_lex("controller status", &lx);
        chat_decide("controller status", &lx, 0, 0.95f, 0.99f, &c, &via);
        CHECK(c.tool == tool_of("status") && !strcmp(via, "matcher"));
    }

    /* ---- answers in words (chat_answer), from output recorded on the 4-node tile ---- */
    {
        CHECK(in_words("status", "@ctrl serial 588D176DC51F722C sync on steps 67264 nodes on fw 136fc85+ exp 3\n@chan (0,0) port 1 closed to_usb 0 to_node 0 dropped 649 lost 0 unread 0 | frames 66844 bad 1 other 66807\n@chan (1,0) port 2 closed to_usb 0 to_node 0 dropped 952 lost 0 unread 0 | frames 66799 bad 1 other 66780\n@chan (0,1) port 3 closed to_usb 0 to_node 0 dropped 817 lost 0 unread 0 | frames 353 bad 0 other 335\n@chan (1,1) port 4 closed to_usb 0 to_node 0 dropped 818 lost 0 unread 0 | frames 0 bad 0 other 335\n", 0u, 0u) && !strcmp(words, "SYNC is on (67,264 steps); node power is on; controller firmware 136fc85+. No frames yet from (1,1); 2 bad frames in all."));
        CHECK(in_words("power", "@power on for 68816 ms (NODE_PWR_EN high)\n@power node (0,0) answered (822536 bytes since power-on)\n@power node (1,0) answered (1 bytes)\n@power node (0,1) answered (6051 bytes since power-on)\n@power node (1,1) answered (6052 bytes since power-on)\n", 0u, 0u) && !strcmp(words, "Node power is on (for 1 min 8 s); all 4 nodes have answered."));
        CHECK(in_words("power", "@power on for 3400 ms (NODE_PWR_EN high)\n@power node (0,0) answered (8 bytes since power-on)\n@power node (1,0) answered (1 bytes since power-on)\n@power node (0,1) silent (0 bytes since power-on)\n@power node (1,1) silent (0 bytes since power-on)\n@power some nodes are silent: check they sit fully in their sockets and run picospinn_exp\n", 0u, 0u) && !strcmp(words, "Node power is on (for 3 s); (0,1) and (1,1) have not answered: check they sit fully in their sockets and run picospinn_exp."));
        CHECK(in_words("link", "@link (0,0) baud 3000000\n@link (1,0) baud 3000000\n@link (0,1) baud 3000000\n@link (1,1) baud 3000000\n", 0u, 0u) && !strcmp(words, "All 4 side channels run at 3 Mbit/s."));
        CHECK(in_words("env", "@env global known offset 48105049 (ticks 1121, changes 2) | running | step 70235 missing 0 inputs 7964 | blob loaded\n", 0u, 0u) && !strcmp(words, "The environment is running: step 70,235, 7,964 inputs, none missing."));
        CHECK(in_words("sa", "@sa state running auto 1 held 0 cfg 17 name cartpole_signed words 141 src 3428 delay 500 stop 0 env 1 deployed 1795148195 run 27 steps 71519 redeploys 0 session 9\n", 0u, 0u) && !strcmp(words, "The standalone deployment \"cartpole_signed\" is running: run 27, 71,519 steps. It starts at every power-up."));
        CHECK(in_words("sa", "@sa state waiting auto 1 held 0 cfg 17 name cartpole_signed words 141 src 3428 delay 500 stop 0 env 1 deployed 1795148195 run 15 steps 0 redeploys 0 session 9\n", 0u, 0u) && !strcmp(words, "The standalone deployment \"cartpole_signed\" is waiting. It starts at every power-up."));
        CHECK(in_words("sa.nodes", "@sa node 0 0 running session 9 age 757\n@sa node 1 0 running session 9 age 87\n@sa node 0 1 running session 9 age 786\n@sa node 1 1 running session 9 age 785\n@sa nodes end\n", 0u, 0u) && !strcmp(words, "All 4 nodes are running (session 9)."));
        CHECK(in_words("sa.nodes", "@sa node 0 0 running session 9 age 757\n@sa node 1 0 loaded session 9 age 87\n@sa node 0 1 silent session 0 age 0\n@sa node 1 1 running session 9 age 785\n@sa nodes end\n", 0u, 0u) && !strcmp(words, "(0,0) and (1,1) are running; (1,0) is loaded; (0,1) is silent (session 9)."));
        CHECK(in_words("dap", "@dap node (0,0) | packets 0 transfers 0\n", 0u, 0u) && !strcmp(words, "The CMSIS-DAP debugger (OpenOCD, gdb) reaches node (0,0); nothing has used it yet."));
        CHECK(in_words("swd.scan", "@swd (0,0) dpidr 4c013477 ap_idr 34770008 chip_id 30004927 dhcsr 01100001 running\n@swd (1,0) dpidr 4c013477 ap_idr 34770008 chip_id 30004927 dhcsr 01100000 running\n@swd (0,1) dpidr 4c013477 ap_idr 34770008 chip_id 30004927 dhcsr 01100000 running\n@swd (1,1) dpidr 4c013477 ap_idr 34770008 chip_id 30004927 dhcsr 01100000 running\n", 0u, 0u) && !strcmp(words, "All 4 nodes answer over SWD and every core is running."));
        CHECK(in_words("swd.scan", "@swd (0,0) dpidr 4c013477 ap_idr 34770008 chip_id 30004927 dhcsr 01100001 halted\n@swd (1,0) dpidr 4c013477 ap_idr 34770008 chip_id 30004927 dhcsr 01100000 running\n@swd (0,1) connect: no ACK\n@swd (1,1) dpidr 4c013477 ap_idr 34770008 chip_id 30004927 dhcsr 01100000 running\n", 0u, 0u) && !strcmp(words, "(0,0), (1,0) and (1,1) answer over SWD; the core of (0,0) is halted, the others are running. (0,1) does not answer over SWD (no ACK)."));
        CHECK(in_words("node.info", "0|@info 0 0 root 21565194F9FE15E1 inventory fw c829f01 exp 3\n1|@info 1 0 node 6C0DDE1E7354E500 inventory fw c829f01 exp 3\n2|@info 0 1 node DD9423CCF3AF62A9 inventory fw c829f01 exp 3\n3|@info 1 1 node CBEFF50AF4930B7C inventory fw c829f01 exp 3\n", 15u, 15u) && !strcmp(words, "All 4 nodes run firmware c829f01 (experiment level 3); the root is (0,0)."));
        CHECK(in_words("node.links", "0|@links div 10 N UP S UP E UP W UP\n1|@links div 10 N UP S UP E UP W UP\n2|@links div 10 N UP S UP E UP W UP\n3|@links div 10 N UP S UP E UP W UP\n", 15u, 15u) && !strcmp(words, "All 16 mesh links are up."));
        CHECK(in_words("node.links", "3|@links div 10 N UP S UP E UP W UP\n", 8u, 8u) && !strcmp(words, "All 4 of (1,1)'s mesh links are up."));
        CHECK(in_words("node.psram", "0|@psram 0 used 0 kgd 00 eid 00 clkdiv 0\n1|@psram 0 used 0 kgd 00 eid 00 clkdiv 0\n2|@psram 0 used 0 kgd 00 eid 00 clkdiv 0\n3|@psram 0 used 0 kgd 00 eid 00 clkdiv 0\n", 15u, 15u) && !strcmp(words, "None of the 4 nodes has PSRAM."));
        CHECK(in_words("node.psram", "0|@psram 8388608 used 1258291 kgd 5d eid 00 clkdiv 2\n1|@psram 0 used 0 kgd 00 eid 00 clkdiv 0\n", 3u, 3u) && !strcmp(words, "(0,0) has 8 MB of PSRAM (1.2 MB used); (1,0) has none."));
        CHECK(in_words("tile.status", "0|@status session 9 dist done pass 0 step 48214092 run 1 S 48106657 nodes 4\n0|@node 0 0 running 9 48106657 934\n0|@node 1 0 running 9 48106657 934\n0|@node 0 1 running 9 48106657 934\n0|@node 1 1 running 9 48106657 934\n0|@end\n", 1u, 1u) && !strcmp(words, "Session 9 is running. All 4 nodes are running (since step 48,106,657). The root is at step 48,214,092."));
        CHECK(in_words("tile.status", "0|@status session 9 dist done pass 0 step 48225427 run 0 S 48106657 nodes 4\n0|@node 0 0 loaded 9 40 319\n0|@node 1 0 loaded 9 40 319\n0|@node 0 1 loaded 9 40 319\n0|@node 1 1 loaded 9 40 319\n0|@end\n", 1u, 1u) && !strcmp(words, "Session 9 is not running. All 4 nodes are loaded."));
        CHECK(!in_words("sa.log", "@sa log end\n", 0u, 0u));
        CHECK(!in_words("power", "@err nope\n", 0u, 0u));
        CHECK(in_words("power", "@power on for 5022 ms (NODE_PWR_EN high, no switch: built for the breadboard tile)\n@power node (0,0) answered (3504 bytes since power-on)\n", 0u, 0u)
              && !strcmp(words, "Node power is on (for 5 s); (0,0) has answered. This firmware is built for a tile with no node power switch, so the controller cannot turn the nodes off."));
        /* too small a buffer: the raw lines, never a cut sentence */
        char a[12];
        CHECK(!chat_answer(tool_of("link"), "@link (0,0) baud 3000000\n", 25, 0u, 0u, a, sizeof a));
    }

    /* ---- the conversation ---- */
    chat_init();
    reset(); chat_connected();
    CHECK(strstr(out, "PicoSpinn chat") && strstr(out, "> "));

    /* psload's probe: an @err that names the tile controller, and nothing run */
    reset(); type("!info\r");
    CHECK(strstr(out, "@err") && strstr(out, "tile controller") && nran == 0);

    /* a read runs at once and says its answer in words; 'more' shows the lines it came from */
    reset(); type("is the power on?\r");
    CHECK(nran == 1 && !strcmp(ran[0], "!power"));
    CHECK(strstr(out, "Node power is on (for 1 s); (0,0) has answered.") != 0);   /* one node: no plural slip */
    CHECK(strstr(out, "Node power is on (for 1 s)") && strstr(out, "'more'") && !strstr(out, "node (0,0) answered"));
    reset(); type("more\r");
    CHECK(strstr(out, "node (0,0) answered") != 0);
    CHECK(strstr(out, "@power") == 0);                       /* shown without its tag */
    reset(); type("more\r");                                 /* and again, until the next request */
    CHECK(strstr(out, "node (0,0) answered") != 0);

    /* a change waits for y; anything else cancels */
    reset(); type("power cycle the nodes\r");
    CHECK(nran == 0 && strstr(out, "will run: !power cycle") && strstr(out, "[y/N]"));
    type("n\r");
    CHECK(nran == 0 && strstr(out, "not done"));
    reset(); type("power cycle the nodes\r"); type("y\r");
    CHECK(nran == 1 && !strcmp(ran[0], "!power cycle"));

    /* a dangerous one wants the whole word */
    reset(); type("swd.flash all\r"); type("y\r");
    CHECK(nran == 0 && strstr(out, "Type yes") && strstr(out, "not done"));
    reset(); type("swd.flash all\r"); type("yes\r");
    CHECK(nran == 1 && !strcmp(ran[0], "!swd flash all"));
    /* the confirmation says what each argument is, so a swap can be seen */
    reset(); type("swd.write 2 40014000 deadbeef\r");
    CHECK(strstr(out, "node (0,1), address 0x40014000, value 0xdeadbeef") && strstr(out, "Type yes") && nran == 0);
    type("no\r");
    /* an unaligned address is refused before anything is offered */
    reset(); type("swd.write 2 00000001 40014000\r");
    CHECK(strstr(out, "word-aligned") && !strstr(out, "Type yes") && nran == 0);

    /* node lines: sent to each node, answers collected, the 2 s report ignored, a silent node named */
    reset(); type("node.info all\r");
    CHECK(nsent == 4 && !strcmp(sent[0], "!info"));
    node_says(0, "  sync: edges 1000 | glitches 0\n@info 0 0 root ABC strap fw 1234 exp 9\n");
    node_says(1, "@info 1 0 node DEF strap fw 1234 exp 9\n");
    node_says(2, "@err not the root\n");
    CHECK(strstr(out, "info 0 0") == 0);                     /* a read's answers are said together, at the end */
    t_ms += 900; chat_task(t_ms);
    /* an error among them: every line as it came, and the silent node named */
    CHECK(strstr(out, "(0,0)  info 0 0 root") && strstr(out, "(1,0)  info 1 0 node") && strstr(out, "error:"));
    CHECK(strstr(out, "sync: edges") == 0);
    CHECK(strstr(out, "(1,1): no answer") != 0);
    reset(); type("more\r");
    CHECK(strstr(out, "nothing more") != 0);                 /* the lines were shown already */
    /* without errors: in words, the silent node named in them */
    reset(); type("node.info all\r");
    node_says(0, "@info 0 0 root ABC strap fw 1234 exp 9\n");
    node_says(1, "@info 1 0 node DEF strap fw 1234 exp 9\n");
    node_says(2, "@info 0 1 node GHI strap fw 1234 exp 9\n");
    t_ms += 900; chat_task(t_ms);
    CHECK(strstr(out, "(0,0), (1,0) and (0,1) run firmware 1234 (experiment level 9); the root is (0,0). No answer from (1,1)") != 0);
    CHECK(strstr(out, "(1,1): no answer") == 0);
    reset(); type("node.links all\r");
    for (unsigned k = 0; k < 4; k++) node_says(k, k == 3 ? "@links div 10 N UP S -- E UP W --\n" : "@links div 10 N UP S UP E UP W UP\n");
    CHECK(strstr(out, "Mesh links down: (1,1) south and west. The other 14 are up.") != 0);

    /* follow-ups: the last call, with its nodes replaced, or again; offered exactly like a new one */
    reset(); type("now node 2\r");
    CHECK(nsent == 1 && sent_node[0] == 2 && !strcmp(sent[0], "!links") && strstr(out, "(as before: node.links, nodes (0,1))"));
    node_says(2, "@links div 10 N UP S UP E UP W UP\n");
    CHECK(strstr(out, "All 4 of (0,1)'s mesh links are up.") != 0);
    reset(); type("what about the root?\r");
    CHECK(nsent == 1 && sent_node[0] == 0);
    node_says(0, "@links div 10 N UP S UP E UP W UP\n");
    reset(); type("and 3 too\r");
    CHECK(nsent == 1 && sent_node[0] == 3);
    node_says(3, "@links div 10 N UP S UP E UP W UP\n");
    reset(); type("and all nodes please\r");
    CHECK(nsent == 4);
    t_ms += 900; chat_task(t_ms);
    reset(); type("again\r");
    CHECK(nsent == 4 && !strcmp(sent[3], "!links"));
    t_ms += 900; chat_task(t_ms);
    /* a change is confirmed as ever, declined or not */
    reset(); type("swd.reset 1\r"); type("n\r");
    reset(); type("now node 3\r");
    CHECK(nran == 0 && strstr(out, "(as before: swd.reset, node (1,1))") && strstr(out, "will run: !swd reset 3") && strstr(out, "[y/N]"));
    type("y\r");
    CHECK(nran == 1 && !strcmp(ran[0], "!swd reset 3"));
    reset(); type("same for all nodes\r");                 /* swd.reset takes one node: a new request, not a guess */
    CHECK(strstr(out, "as before") == 0 && nran == 0);
    if (strstr(out, "Which?")) type("\r");
    else if (strstr(out, "[y/N]")) type("n\r");
    /* a dangerous one still wants yes */
    reset(); type("swd.flash 1\r"); type("no\r");
    reset(); type("and node 2\r");
    CHECK(strstr(out, "(as before: swd.flash, nodes (0,1))") && strstr(out, "will run: !swd flash 2") && strstr(out, "Type yes") && nran == 0);
    type("no\r");
    /* the chat says why it will not */
    reset(); type("erase the flash on node 3\r");
    CHECK(strstr(out, "I can't do that: there is no tool that erases a node's flash") && nran == 0 && !strstr(out, "Type yes"));
    /* a request with its own words is a new request */
    reset(); type("reset node 2\r");
    CHECK(strstr(out, "as before") == 0 && strstr(out, "will run: !swd reset 2"));
    type("n\r");
    /* the last tool takes no node: "now node 2" is a new request */
    reset(); type("is the power on?\r");
    reset(); type("now node 2\r");
    CHECK(strstr(out, "as before") == 0 && nran == 0);
    if (strstr(out, "Which?")) type("\r");
    /* back to idle: the next line is taken */
    reset(); type("controller status\r");
    CHECK(nran == 1 && !strcmp(ran[0], "!ctrl"));

    /* the root's experiment status ends at @end */
    reset(); type("experiment status\r");
    CHECK(nsent == 1 && sent_node[0] == 0 && !strcmp(sent[0], "!status"));
    node_says(0, "@status session 1 dist done pass 1 step 5 run 1 S 3 nodes 4\n@node 0 0 running 1 3 10\n");
    CHECK(chat_capturing() == false && strstr(out, "@end") == 0);
    node_says(0, "@end\n");
    reset(); type("controller status\r");
    CHECK(nran == 1);

    /* powered off: nothing can be sent, and it says so */
    nodes_off = true;
    reset(); type("node.links 2\r");
    CHECK(nsent == 0 && strstr(out, "cannot send"));
    nodes_off = false;

    /* late console output: link.test keeps capturing until its report */
    reset(); type("test the side channels for 2 seconds\r"); type("y\r");
    CHECK(nran == 1 && chat_capturing());
    const char *late = "@link down (0,0) baud 3000000 secs 2.00\r\n@link test done\r\n";
    chat_on_ctrl_text(late, strlen(late)); chat_task(t_ms);
    CHECK(!chat_capturing() && strstr(out, "link test done"));

    /* several tools fit: a numbered choice; the number picks one */
    reset(); type("start\r");
    if (strstr(out, "Which?")) {
        type("1\r");
        CHECK(strstr(out, "Go ahead?") || nran == 1);
        type("n\r");
    }
    /* Ctrl-C cancels a confirmation */
    reset(); type("turn the power off\r"); type("\x03");
    CHECK(nran == 0 && strstr(out, "not done"));
    /* backspace edits the line */
    reset(); type("controlx\x7fler status\r");
    CHECK(nran == 1 && !strcmp(ran[0], "!ctrl"));
    /* escape sequences (Delete, arrows, Home, F1) are swallowed, not typed into the line */
    reset(); type("controlx\x1b[3~\x1b[D\x1b[1;5C\x1bOP\x7fler status\r");
    CHECK(nran == 1 && !strcmp(ran[0], "!ctrl") && !strstr(out, "[3~") && !strstr(out, "OP"));
    /* with a model: the request goes to it, the chat waits, and acts on the answer */
    model_on = true;
    chat_model_available(true, 0.95f, 0.99f, "model: test");
    reset(); type("turn the boards off and back on, wait 3s\r");
    CHECK(model_asked == 1 && nran == 0 && !strstr(out, "Go ahead"));
    { const uint8_t t1[1] = { 1 }; chat_model_out_t o = answer("power.cycle", 0.999f, t1, 1); chat_model_answer(&o); }
    CHECK(strstr(out, "will run: !power cycle 3000") && strstr(out, "off-time 3000 ms"));
    type("n\r");
    /* a tool's own name does not wait for the model */
    reset(); type("controller status\r");
    CHECK(model_asked == 2);
    { chat_model_out_t o = answer("status", 0.99f, 0, 0); chat_model_answer(&o); }
    CHECK(nran == 1 && !strcmp(ran[0], "!ctrl"));
    reset(); type("status\r");
    CHECK(model_asked == 2 && nran == 1);
    /* the model does not answer: after 3 s the phrase matcher does */
    reset(); type("is the power on?\r");
    CHECK(nran == 0);
    t_ms += 3100; chat_task(t_ms);
    CHECK(nran == 1 && !strcmp(ran[0], "!power") && strstr(out, "did not answer"));
    model_on = false;
    chat_model_available(false, 1.0f, 1.0f, "no model");

    /* help lists tools, and by word */
    reset(); type("help\r");
    CHECK(strstr(out, "power.cycle") && strstr(out, "swd.flash"));
    reset(); type("help swd\r");
    CHECK(strstr(out, "swd.scan") && !strstr(out, "sa.clear"));

    (void)name_of;
    return CHECK_DONE();
}
