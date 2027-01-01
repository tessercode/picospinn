/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * psim as a library (picospinn/psim.h): the whole torus on the host, one step at a time.
 *
 * Every node is simulated with the same portable code the firmware runs:
 * ps_exp_build_net / ps_exp_build_routes / ps_exp_apply_stim, the LIF kernel, and the M7
 * take-in rule (a spike sent at step s lands at s + 1 + delay). Spikes are routed through
 * each node's own multicast table. Because the nodes are deterministic (integer
 * arithmetic, hashed randomness, exact spike timing), a recording from the hardware
 * should match this output spike for spike over the same steps.
 *
 * External populations (EXTPOP records) are driven by an environment (an ENV record:
 * cart-pole, with its encoders, decoder and fixed loop latencies, the same code the tile
 * controller runs) or by psim_set_inject. With PSIM_CTRL_ENV the environment runs in the
 * tile controller's own code (src/controller/env.c) with its frame schedule: SPK_IN2 sent at
 * the controller's SYNC edge for the next step, SPK_OUT2 counted after each node's step.
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "picospinn/psim.h"
#include "picospinn/world.h"
#include "picospinn/experiment.h"
#include "picospinn/frame.h"
#include "picospinn/keys.h"
#include "picospinn/mcast.h"
#include "picospinn/router.h"
#include "picospinn/state.h"
#include "env.h"

#ifndef PS_SIM_MAXN
#define PS_SIM_MAXN 64u
#endif
#ifndef PS_SIM_MAXPEND
#define PS_SIM_MAXPEND (1u << 16)
#endif
#define MAXN PS_SIM_MAXN
#define MAXEMIT (PS_EXP_MAX_POPS_PER_NODE * PS_POP_MAX + 1024u)   /* every local neuron, plus external spikes */
#define MAXPEND PS_SIM_MAXPEND                                    /* spikes a node takes in per step */

typedef struct { uint32_t g, key; } cinj_t;
typedef struct { uint32_t step; unsigned node; uint32_t key; } inj_t;

typedef struct {
    ps_coord_t c;
    ps_router_t rt;
    ps_net_t net;
    ps_pop_t *pops;
    ps_exp_local_t loc;
    ps_probe_t probe[PS_EXP_MAX_PROBES];
    unsigned nprobe;
#if PS_EXP_VPROBE
    ps_vprobe_t vprobe[PS_EXP_MAX_POPS_PER_NODE];   /* whole populations' voltages (docs/19) */
    unsigned nvprobe;
#if PS_NET_PLASTIC
    ps_wsnap_t wsnap[PS_EXP_MAX_PLAST];             /* whole projections' weights (docs/19) */
    unsigned nwsnap;
#endif
#endif
    uint64_t *in_keys;            /* spikes delivered here this step: key | sent step << 32 */
    unsigned nin, in_cap;
    uint64_t *pending;            /* ... and those of the step before, taken in at this one */
    unsigned npend, pend_cap;
    uint32_t *emitted;            /* keys sent this step */
    unsigned nemit, emit_cap;
    cinj_t *cinj;                 /* SPK_IN2 frames from the controller's code, not yet due */
    size_t ncinj, cinj_cap;
    /* statistics */
    uint64_t pop_spikes[PS_EXP_MAX_POPS_PER_NODE];
    uint32_t *last_spike[PS_EXP_MAX_POPS_PER_NODE];
    double *isi_sum[PS_EXP_MAX_POPS_PER_NODE], *isi_sq[PS_EXP_MAX_POPS_PER_NODE];
    uint32_t *isi_n[PS_EXP_MAX_POPS_PER_NODE];
    uint64_t link_pkts[4];
} node_t;

/* a queue the caller drains */
typedef struct { void *buf; size_t n, head, cap; } queue_t;

struct psim {
    uint32_t *blob; uint32_t nwords;
    uint32_t flags;
    node_t *N; unsigned nn;
    ps_dims_t D;
    uint32_t T;                   /* the next step to run */
    int ended, finished;
    uint32_t *step_count; size_t step_cap;      /* spikes in the whole network per step */
    queue_t q_spikes, q_volts, q_traj, q_weights, q_trials, q_world;
    /* the rewards a world has decided that are still to be applied */
    struct { uint32_t step; int32_t value; unsigned node; } due[64]; unsigned ndue;       /* each for one node */
    inj_t *inj; size_t ninj, inj_next;
    /* external populations and the built-in environment */
    ps_ext_pop_t ext[PS_EXP_MAX_EXT]; unsigned next;
    int world_on;                 /* the world runs here (built in), not in the controller's code */
    ps_world_t world;
    uint32_t out_key[PS_WORLD_MAX_OUT]; unsigned nout;
    uint32_t *cnt[PS_WORLD_MAX_OUT]; size_t cnt_cap[PS_WORLD_MAX_OUT];      /* the outputs' spikes per step */
    uint32_t cp_steps; int cp_failed, had_env;
    /* the controller's code */
    int ctrl_env, ctrl_ended;
    uint32_t ctrl_rows, ctrl_step_now;
    char ctrl_msg[256];
    psim_log_fn ctrl_log; void *ctrl_log_ctx;      /* every line the controller's code prints */
    psim_nib_fn nib_fn; void *nib_ctx;             /* the controller's messages to a NIB (none: they go nowhere) */
};

/* ---- storage ---- */

/* Make *p hold at least `need` elements of `size` bytes, new space zeroed. */
static int reserve(void *p, size_t *cap, size_t need, size_t size) {
    void **pp = (void **)p;
    if (need <= *cap) return 1;
    size_t ncap = *cap ? *cap : 256;
    while (ncap < need) ncap *= 2;
    void *nb = realloc(*pp, ncap * size);
    if (!nb) return 0;
    memset((char *)nb + *cap * size, 0, (ncap - *cap) * size);
    *pp = nb; *cap = ncap;
    return 1;
}

static void *q_push(queue_t *q, size_t size) {
    if (q->head && q->head == q->n) q->head = q->n = 0;
    if (!reserve(&q->buf, &q->cap, q->n + 1, size)) return 0;
    return (char *)q->buf + q->n++ * size;
}

static size_t q_drain(queue_t *q, void *out, size_t cap, size_t size) {
    size_t k = q->n - q->head;
    if (k > cap) k = cap;
    if (k) memcpy(out, (char *)q->buf + q->head * size, k * size);
    q->head += k;
    if (q->head == q->n) q->head = q->n = 0;
    return k;
}

static void emit_push(node_t *nd, uint32_t key) {
    if (nd->nemit >= MAXEMIT) return;
    size_t cap = nd->emit_cap;
    if (!reserve(&nd->emitted, &cap, (size_t)nd->nemit + 1, sizeof *nd->emitted)) return;
    nd->emit_cap = (unsigned)cap;
    nd->emitted[nd->nemit++] = key;
}

static void emit(void *ctx, uint32_t key) { emit_push((node_t *)ctx, key); }

/* ---- routing ---- */

static void deliver(psim_t *s, unsigned node, uint32_t key) {
    node_t *nd = &s->N[node];
    size_t cap = nd->in_cap;
    if (!reserve(&nd->in_keys, &cap, (size_t)nd->nin + 1, sizeof *nd->in_keys)) return;
    nd->in_cap = (unsigned)cap;
    nd->in_keys[nd->nin++] = key | ((uint64_t)s->T << 32);
}

static void route(psim_t *s, unsigned src, uint32_t key) {
    unsigned stack[4 * MAXN]; int sp = 0, guard = 0;
    stack[sp++] = src;
    while (sp > 0 && guard++ < (int)(4 * MAXN)) {
        unsigned node = stack[--sp];
        uint8_t r = 0;
        if (!ps_rt_lookup_linear(&s->N[node].rt, key, &r)) continue;
        if (r & PS_OUT_NEURAL) deliver(s, node, key);
        for (int p = 0; p < 4; p++) if (r & (1u << p)) {
            s->N[node].link_pkts[p]++;
            stack[sp++] = ps_node_index(ps_neighbor(s->N[node].c, (ps_port_t)p, s->D), s->D);
        }
    }
}

static int pop_index(const node_t *nd, uint8_t id) {
    for (uint8_t k = 0; k < nd->net.npops; k++) if (nd->loc.pop_ids[k] == id) return k;
    return -1;
}

/* ---- the controller's env.c, driven as on the hardware ---- */

static psim_t *ctrl_owner;      /* env.c is one instance: the simulation that is using it */

/* A reward for one node at a step to come. */
static void due_push(psim_t *s, uint32_t step, int32_t value, unsigned node) {
    if (s->ndue < sizeof s->due / sizeof s->due[0]) { s->due[s->ndue].step = step; s->due[s->ndue].value = value; s->due[s->ndue++].node = node; }
}

/* A row a world gave, into the queue its kind has. */
static void push_row(psim_t *s, const ps_world_row_t *w) {
    if (w->type != PS_WORLD_TRIALS && w->type != PS_WORLD_CARTPOLE) {     /* an episode, or a world's own row */
        if (!(s->flags & PSIM_REC_WORLD)) return;
        psim_world_row_t *r = q_push(&s->q_world, sizeof *r);
        if (r) { r->type = w->type; r->step = w->step; memcpy(r->v, w->v, sizeof r->v); }
        return;
    }
    if (w->type == PS_WORLD_TRIALS) {
        if (!(s->flags & PSIM_REC_TRIALS)) return;
        psim_trial_t *r = q_push(&s->q_trials, sizeof *r);
        if (r) *r = (psim_trial_t){ (uint32_t)w->v[0], (uint32_t)w->v[1], w->step, w->v[3], (uint8_t)w->v[2], { 0, 0, 0 } };
        return;
    }
    if (s->ctrl_env) s->ctrl_rows++;
    if (!(s->flags & PSIM_REC_TRAJ)) return;
    psim_cp_row_t *r = q_push(&s->q_traj, sizeof *r);
    if (r) *r = (psim_cp_row_t){ w->step, w->v[0], w->v[1], w->v[2], w->v[3], w->v[4] };
}

static void ctrl_say(const char *fmt, ...) {
    psim_t *s = ctrl_owner;
    char buf[256]; va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    if (!s) return;
    if (s->ctrl_log) s->ctrl_log(buf, s->ctrl_log_ctx);
    if (!strncmp(buf, "@cp end", 7) || !strncmp(buf, "@tr end", 7) || !strncmp(buf, "@wd end", 7)) {
        s->ctrl_ended = 1;
        snprintf(s->ctrl_msg, sizeof s->ctrl_msg, "%s", buf + 1);
        return;
    }
    ps_world_row_t row;
    if (ps_world_parse(buf, &row)) push_row(s, &row);
}

bool env_send_frame(unsigned node, uint8_t type, const uint8_t *p, size_t n) {
    psim_t *s = ctrl_owner;
    if (!s || node >= s->nn || n < 4) return true;
    uint32_t g = (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
    if (type == PS_FR_REWARD && n >= 8) {               /* the same to every node: kept once */
        int32_t v = (int32_t)((uint32_t)p[4] | (uint32_t)p[5] << 8 | (uint32_t)p[6] << 16 | (uint32_t)p[7] << 24);
        due_push(s, g, v, node);
        return true;
    }
    if (type != PS_FR_SPK_IN2) return true;
    node_t *nd = &s->N[node];
    for (size_t i = 4; i + 2 < n; i += 3) {
        const uint32_t neuron = (uint32_t)p[i + 1] | (uint32_t)p[i + 2] << 8;
        if (neuron >= PS_POP_MAX) continue;              /* (as a node: no such neuron) */
        if (!reserve(&nd->cinj, &nd->cinj_cap, nd->ncinj + 1, sizeof *nd->cinj)) return true;
        nd->cinj[nd->ncinj++] = (cinj_t){ g, ps_mc_key(nd->c.x, nd->c.y, 1, p[i], (uint16_t)neuron) };
    }
    return true;
}

uint32_t env_controller_step(void) { return ctrl_owner ? ctrl_owner->ctrl_step_now : 0; }

/* The NIB's link: the controller's messages go to whoever psim_set_nib named (a test's NIB), or nowhere; what
 * they say is in the log either way. */
bool env_send_nib(uint8_t type, const uint8_t *p, size_t n) {
    psim_t *s = ctrl_owner;
    if (!s || !s->nib_fn) return !!s;
    s->nib_fn(type, p, n, s->nib_ctx);
    return true;
}
void psim_set_nib(psim_t *s, psim_nib_fn fn, void *ctx) { s->nib_fn = fn; s->nib_ctx = ctx; }
void psim_ctrl_status(psim_t *s) { if (s->ctrl_env && ctrl_owner == s) env_status(ctrl_say); }
int psim_nib_message(psim_t *s, uint8_t type, const uint8_t *payload, size_t n) {
    if (!s->ctrl_env || ctrl_owner != s) return -1;
    env_nib_message(type, payload, n, ctrl_say);
    return 0;
}

void psim_set_ctrl_log(psim_t *s, psim_log_fn fn, void *ctx) { s->ctrl_log = fn; s->ctrl_log_ctx = ctx; }

int psim_nib_event(psim_t *s, uint8_t channel, uint16_t neuron) {
    if (!s->ctrl_env || ctrl_owner != s) return -1;
    env_nib_event(channel, neuron);
    return 0;
}

/* ---- create and destroy ---- */

static psim_t *fail(psim_t *s, psim_error_t *err, psim_status_t st, const char *fmt, ...) {
    if (err) {
        err->status = st;
        va_list ap; va_start(ap, fmt); vsnprintf(err->message, sizeof err->message, fmt, ap); va_end(ap);
    }
    psim_destroy(s);
    return 0;
}

static psim_status_t build_node(psim_t *s, node_t *nd, ps_exp_status_t *why);

psim_t *psim_create(const uint32_t *blob, uint32_t nwords, uint32_t flags, uint32_t env_steps, psim_error_t *err) {
    if (err) { err->status = PSIM_OK; err->message[0] = 0; }
    ps_exp_status_t st = ps_exp_check(blob, nwords);
    if (st != PS_EXP_OK) return fail(0, err, PSIM_ERR_BLOB, "%s", ps_exp_status_str(st));
    psim_t *s = calloc(1, sizeof *s);
    if (!s) return fail(0, err, PSIM_ERR_MEMORY, "out of memory");
    s->flags = flags;
    s->nwords = nwords;
    s->blob = malloc((size_t)nwords * sizeof *s->blob);
    if (!s->blob) return fail(s, err, PSIM_ERR_MEMORY, "out of memory");
    memcpy(s->blob, blob, (size_t)nwords * sizeof *s->blob);
    blob = s->blob;

    s->D = ps_exp_dims(blob);
    unsigned nn = (unsigned)s->D.w * s->D.h;
    if (nn > MAXN) return fail(s, err, PSIM_ERR_TOO_LARGE, "torus too large");
    s->N = calloc(nn ? nn : 1, sizeof *s->N);
    if (!s->N) return fail(s, err, PSIM_ERR_MEMORY, "out of memory");
    s->nn = nn;
    for (unsigned i = 0; i < nn; i++) {
        node_t *nd = &s->N[i];
        nd->c = ps_node_coord(i, s->D);
        nd->pops = calloc(PS_EXP_MAX_POPS_PER_NODE, sizeof(ps_pop_t));
        nd->loc.pops = nd->pops;
        nd->loc.mem = malloc(PS_EXP_NEURON_BYTES);                   /* the same budget as a node */
        nd->loc.mem_bytes = PS_EXP_NEURON_BYTES;
        if (flags & PSIM_SYN_POOL) {                    /* as a node with PSRAM: the weights in their first place, then the pool */
            nd->loc.syn_bytes = 1u << 20; nd->loc.syn_mem = malloc(nd->loc.syn_bytes);
            nd->loc.syn_first_bytes = PS_EXP_SYN_FIRST_BYTES; nd->loc.syn_first = malloc(nd->loc.syn_first_bytes);
        }
        if (!nd->pops || !nd->loc.mem || ((flags & PSIM_SYN_POOL) && (!nd->loc.syn_mem || !nd->loc.syn_first))) return fail(s, err, PSIM_ERR_MEMORY, "out of memory");
        psim_status_t bs = build_node(s, nd, &st);
        if (bs == PSIM_ERR_BUILD)
            return fail(s, err, PSIM_ERR_BUILD, "node (%u,%u): %s", nd->c.x, nd->c.y, ps_exp_status_str(st));
        if (bs != PSIM_OK) return fail(s, err, bs, "out of memory");
        ps_rt_init(&nd->rt);
        if (ps_exp_build_routes(blob, nd->c, &nd->rt) < 0) return fail(s, err, PSIM_ERR_ROUTES, "routing table full");
        ps_rt_compile(&nd->rt);
    }

    /* external populations and the environment */
    s->next = ps_exp_ext_pops(blob, s->ext, PS_EXP_MAX_EXT);
    const uint32_t *env = ps_exp_env(blob);
    if (!env) env = ps_exp_world(blob, 0);
    if (env && ps_world_init(&s->world, blob)) {
        s->nout = ps_exp_outputs(blob, s->world.out);    /* (an ENV record's two, even where its world looks at one) */
        for (unsigned k = 0; k < s->nout; k++) {
            uint32_t o = s->world.out[k];
            s->out_key[k] = ps_mc_key((uint8_t)(o & 0xFFu), (uint8_t)((o >> 8) & 0xFFu), 0, (uint8_t)((o >> 16) & 0xFFu), 0);
        }
        s->world_on = 1;
    } else env = 0;
    if (flags & PSIM_CTRL_ENV) {
        if (!env) return fail(s, err, PSIM_ERR_NO_ENV, "--ctrl-env needs an ENV record");
        if (ctrl_owner) return fail(s, err, PSIM_ERR_BUSY, "another simulation is using the controller's code");
        s->world_on = 0;                                /* the controller's code runs it instead */
        s->ctrl_env = 1;
        ctrl_owner = s;
        env_nib_forget();                               /* (env.c is one instance: no NIB carried over from the last simulation) */
        if (!env_load_blob(blob, nwords)) return fail(s, err, PSIM_ERR_ENV_LOAD, "env_load_blob failed");
        uint8_t tick[6] = { 0, 0, 0, 0, 0, 0 };
        env_on_tick(0, tick, 6, 0, 0);                  /* global step = controller step */
        char cmd[64]; snprintf(cmd, sizeof cmd, "0 %u", env_steps);
        env_start_command(cmd, ctrl_say);
        s->ctrl_step_now = UINT32_MAX;
        env_step(UINT32_MAX, ctrl_say);                 /* the edge before step 0: inputs for step 0 */
    }
    s->had_env = s->world_on && s->world.type == PS_WORLD_CARTPOLE;
    return s;
}

/* psim_create's part for one node, after its memory is there: the network, the probes, and the
 * statistics' arrays. Returns 0, or a status. */
static psim_status_t build_node(psim_t *s, node_t *nd, ps_exp_status_t *why) {
    ps_net_init(&nd->net, nd->c, emit, nd);
    *why = ps_exp_build_net(s->blob, nd->c, &nd->net, &nd->loc);
    if (*why != PS_EXP_OK) return PSIM_ERR_BUILD;
    nd->nprobe = ps_exp_probes(s->blob, nd->c, &nd->loc, nd->net.npops, nd->probe, PS_EXP_MAX_PROBES);
#if PS_EXP_VPROBE
    nd->nvprobe = ps_exp_vprobes(s->blob, nd->c, &nd->loc, nd->net.npops, nd->vprobe, PS_EXP_MAX_POPS_PER_NODE);
#if PS_NET_PLASTIC
    nd->nwsnap = ps_exp_wsnaps(s->blob, nd->c, &nd->loc, nd->wsnap, PS_EXP_MAX_PLAST);
#endif
#endif
    for (unsigned k = 0; k < nd->net.npops && k < PS_EXP_MAX_POPS_PER_NODE; k++) {
        if (!nd->last_spike[k]) nd->last_spike[k] = malloc(PS_POP_MAX * sizeof(uint32_t));
        if (!nd->isi_sum[k]) nd->isi_sum[k] = calloc(PS_POP_MAX, sizeof(double));
        if (!nd->isi_sq[k]) nd->isi_sq[k] = calloc(PS_POP_MAX, sizeof(double));
        if (!nd->isi_n[k]) nd->isi_n[k] = calloc(PS_POP_MAX, sizeof(uint32_t));
        if (!nd->last_spike[k] || !nd->isi_sum[k] || !nd->isi_sq[k] || !nd->isi_n[k]) return PSIM_ERR_MEMORY;
        for (unsigned j = 0; j < PS_POP_MAX; j++) nd->last_spike[k][j] = UINT32_MAX;
    }
    return PSIM_OK;
}

/* Nodes built by psim_extend back to empty, as the old blob had them. */
static void unbuild(psim_t *s, const unsigned *nodes, unsigned n, const uint32_t *old) {
    for (unsigned h = 0; h < n; h++) {
        node_t *e = &s->N[nodes[h]];
        ps_net_init(&e->net, e->c, emit, e);
        ps_exp_build_net(old, e->c, &e->net, &e->loc);
        e->nprobe = 0;
#if PS_EXP_VPROBE
        e->nvprobe = 0;
#if PS_NET_PLASTIC
        e->nwsnap = 0;
#endif
#endif
    }
}

int psim_extend(psim_t *s, const uint32_t *blob, uint32_t nwords, psim_error_t *err) {
    if (err) { err->status = PSIM_OK; err->message[0] = 0; }
#define GROW_FAIL(st, ...) do { if (err) { err->status = (st); snprintf(err->message, sizeof err->message, __VA_ARGS__); } \
                                goto out; } while (0)
    int ret = -1;
    uint64_t *was = 0, *now = 0;
    uint32_t *big = 0, *old = s->blob;
    ps_router_t *rt = 0;
    unsigned *grown = 0, ngrown = 0, *reach = 0, nreach = 0;
    ps_exp_mark_t *mark = 0;
    ps_exp_status_t st = ps_exp_check(blob, nwords);
    if (st != PS_EXP_OK) GROW_FAIL(PSIM_ERR_BLOB, "%s", ps_exp_status_str(st));
    if (s->ctrl_env) GROW_FAIL(PSIM_ERR_GROW, "a simulation running the controller's code cannot grow");
    ps_grow_t gr = ps_exp_grows(s->blob, blob);
    if (gr != PS_GROW_OK) GROW_FAIL(PSIM_ERR_GROW, "%s", ps_grow_str(gr));
    was = malloc(s->nn * sizeof *was); now = malloc(s->nn * sizeof *now);
    big = malloc((size_t)nwords * sizeof *big);
    rt = malloc(s->nn * sizeof *rt);
    grown = malloc(s->nn * sizeof *grown);
    reach = malloc(s->nn * sizeof *reach);
    mark = malloc(s->nn * sizeof *mark);
    if (!was || !now || !big || !rt || !grown || !reach || !mark) GROW_FAIL(PSIM_ERR_MEMORY, "out of memory");
    memcpy(big, blob, (size_t)nwords * sizeof *big);
    ps_exp_node_sigs(s->blob, was);
    ps_exp_node_sigs(big, now);
    for (unsigned i = 0; i < s->nn; i++) {
        if (was[i] && was[i] != now[i]) {              /* a node in use: only projections into it may be added */
            if (!ps_exp_node_grows(old, big, s->N[i].c))
                GROW_FAIL(PSIM_ERR_GROW, "node (%u,%u): %s", s->N[i].c.x, s->N[i].c.y, ps_grow_str(PS_GROW_NODE));
            reach[nreach++] = i;
        }
        if (!was[i] && now[i]) grown[ngrown++] = i;
    }
    for (unsigned i = 0; i < s->nn; i++) {             /* every node's routes, from the larger blob */
        ps_rt_init(&rt[i]);
        if (ps_exp_build_routes(big, s->N[i].c, &rt[i]) < 0) GROW_FAIL(PSIM_ERR_ROUTES, "routing table full");
        ps_rt_compile(&rt[i]);
    }
    s->blob = big;                                     /* the new nodes build from it */
    for (unsigned g = 0; g < ngrown; g++) {
        node_t *nd = &s->N[grown[g]];
        psim_status_t bs = build_node(s, nd, &st);
        if (bs != PSIM_OK) {
            unbuild(s, grown, g + 1, old);
            s->blob = old;
            if (bs == PSIM_ERR_BUILD) GROW_FAIL(bs, "node (%u,%u): %s", nd->c.x, nd->c.y, ps_exp_status_str(st));
            GROW_FAIL(bs, "out of memory");
        }
    }
    for (unsigned r = 0; r < nreach; r++) {            /* nodes in use, by what reaches into them */
        node_t *nd = &s->N[reach[r]];
        ps_exp_net_mark(&nd->net, &nd->loc, &mark[r]);
        st = ps_exp_extend_net(old, big, nd->c, &nd->net, &nd->loc, s->T);
        if (st != PS_EXP_OK) {
            for (unsigned q = 0; q <= r; q++) ps_exp_net_undo(&s->N[reach[q]].net, &s->N[reach[q]].loc, &mark[q]);
            unbuild(s, grown, ngrown, old);
            s->blob = old;
            GROW_FAIL(PSIM_ERR_BUILD, "node (%u,%u): %s", nd->c.x, nd->c.y, ps_exp_status_str(st));   /* memory, how many */
        }
    }
    for (unsigned i = 0; i < s->nn; i++) s->N[i].rt = rt[i];
    if (s->world.blob == old) s->world.blob = s->blob;   /* a world reads its DATA as it goes (ps_world_init kept the old) */
    s->nwords = nwords;
    big = old;                                         /* freed below */
    ret = 0;
out:
    free(was); free(now); free(big); free(rt); free(grown); free(reach); free(mark);
    return ret;
#undef GROW_FAIL
}

int psim_shrink(psim_t *s, const uint32_t *blob, uint32_t nwords, psim_error_t *err) {
    if (err) { err->status = PSIM_OK; err->message[0] = 0; }
#define SHRINK_FAIL(st, ...) do { if (err) { err->status = (st); snprintf(err->message, sizeof err->message, __VA_ARGS__); } \
                                  goto out; } while (0)
    int ret = -1;
    uint64_t *was = 0, *now = 0;
    uint32_t *small = 0, *old = s->blob;
    ps_router_t *rt = 0;
    bool *keep = 0;
    unsigned char *how = 0;                            /* 0 as it is, 1 emptied, 2 projections taken away */
    ps_exp_status_t st = ps_exp_check(blob, nwords);
    if (st != PS_EXP_OK) SHRINK_FAIL(PSIM_ERR_BLOB, "%s", ps_exp_status_str(st));
    if (s->ctrl_env) SHRINK_FAIL(PSIM_ERR_GROW, "a simulation running the controller's code cannot shrink");
    ps_grow_t gr = ps_exp_shrinks(s->blob, blob);
    if (gr != PS_GROW_OK) SHRINK_FAIL(PSIM_ERR_GROW, "%s", ps_grow_str(gr));
    was = malloc(s->nn * sizeof *was); now = malloc(s->nn * sizeof *now);
    small = malloc((size_t)nwords * sizeof *small);
    rt = malloc(s->nn * sizeof *rt);
    keep = calloc((size_t)s->nn * PS_NET_MAX_PROJ, sizeof *keep);
    how = calloc(s->nn, 1);
    if (!was || !now || !small || !rt || !keep || !how) SHRINK_FAIL(PSIM_ERR_MEMORY, "out of memory");
    memcpy(small, blob, (size_t)nwords * sizeof *small);
    ps_exp_node_sigs(s->blob, was);
    ps_exp_node_sigs(small, now);
    for (unsigned i = 0; i < s->nn; i++) {             /* every node checked before any is changed */
        node_t *nd = &s->N[i];
        if (!was[i] && now[i])
            SHRINK_FAIL(PSIM_ERR_GROW, "node (%u,%u): a smaller blob that adds to a node (grow by it instead)", nd->c.x, nd->c.y);
        if (was[i] && !now[i]) { how[i] = 1; continue; }
        if (was[i] == now[i]) continue;
        bool *k = &keep[(size_t)i * PS_NET_MAX_PROJ];
        unsigned nold = 0;
        if (!ps_exp_node_shrinks(old, small, nd->c, k, PS_NET_MAX_PROJ, &nold) || nold != nd->net.nproj)
            SHRINK_FAIL(PSIM_ERR_GROW, "node (%u,%u): it changes a running node other than by taking projections away",
                        nd->c.x, nd->c.y);
        st = ps_exp_reduce_net(small, nd->c, &nd->net, &nd->loc, k, false);
        if (st != PS_EXP_OK) SHRINK_FAIL(PSIM_ERR_GROW, "node (%u,%u): %s", nd->c.x, nd->c.y, ps_exp_status_str(st));
        how[i] = 2;
    }
    for (unsigned i = 0; i < s->nn; i++) {             /* every node's routes, from the smaller blob */
        ps_rt_init(&rt[i]);
        if (ps_exp_build_routes(small, s->N[i].c, &rt[i]) < 0) SHRINK_FAIL(PSIM_ERR_ROUTES, "routing table full");
        ps_rt_compile(&rt[i]);
    }
    /* nothing fails from here on */
    for (unsigned i = 0; i < s->nn; i++) {
        node_t *nd = &s->N[i];
        if (how[i] == 1) {                             /* emptied: it holds nothing, and takes nothing in */
            /* (but what it counted stays in the run's totals) */
            const uint32_t in = nd->net.spikes_in, um = nd->net.spikes_unmatched, out = nd->net.spikes_out,
                           late = nd->net.spikes_late, early = nd->net.spikes_early;
            ps_net_init(&nd->net, nd->c, emit, nd);
            nd->net.spikes_in = in; nd->net.spikes_unmatched = um; nd->net.spikes_out = out;
            nd->net.spikes_late = late; nd->net.spikes_early = early;
            ps_exp_build_net(small, nd->c, &nd->net, &nd->loc);
            nd->nprobe = 0;
#if PS_EXP_VPROBE
            nd->nvprobe = 0;
#if PS_NET_PLASTIC
            nd->nwsnap = 0;
#endif
#endif
            nd->npend = 0;
            for (unsigned k = 0; k < PS_EXP_MAX_POPS_PER_NODE; k++) {
                nd->pop_spikes[k] = 0;
                if (nd->last_spike[k]) for (unsigned j = 0; j < PS_POP_MAX; j++) nd->last_spike[k][j] = UINT32_MAX;
                if (nd->isi_sum[k]) memset(nd->isi_sum[k], 0, PS_POP_MAX * sizeof(double));
                if (nd->isi_sq[k]) memset(nd->isi_sq[k], 0, PS_POP_MAX * sizeof(double));
                if (nd->isi_n[k]) memset(nd->isi_n[k], 0, PS_POP_MAX * sizeof(uint32_t));
            }
        } else if (how[i] == 2) {
            ps_exp_reduce_net(small, nd->c, &nd->net, &nd->loc, &keep[(size_t)i * PS_NET_MAX_PROJ], true);
        } else {
            ps_exp_renumber(small, nd->c, &nd->loc);    /* the others' projections that learn may count from a new place */
        }
#if PS_EXP_VPROBE && PS_NET_PLASTIC
        if (how[i] != 1) nd->nwsnap = ps_exp_wsnaps(small, nd->c, &nd->loc, nd->wsnap, PS_EXP_MAX_PLAST);   /* (renumbered too) */
#endif
        nd->rt = rt[i];
    }
    s->blob = small;
    if (s->world.blob == old) s->world.blob = s->blob;
    s->nwords = nwords;
    small = old;                                       /* freed below */
    ret = 0;
out:
    free(was); free(now); free(small); free(rt); free(keep); free(how);
    return ret;
#undef SHRINK_FAIL
}

void psim_destroy(psim_t *s) {
    if (!s) return;
    if (ctrl_owner == s) ctrl_owner = 0;
    for (unsigned i = 0; s->N && i < s->nn; i++) {
        node_t *nd = &s->N[i];
        free(nd->pops); free(nd->loc.mem); free(nd->loc.syn_mem); free(nd->loc.syn_first); free(nd->in_keys); free(nd->pending); free(nd->emitted); free(nd->cinj);
        for (unsigned k = 0; k < PS_EXP_MAX_POPS_PER_NODE; k++) {
            free(nd->last_spike[k]); free(nd->isi_sum[k]); free(nd->isi_sq[k]); free(nd->isi_n[k]);
        }
    }
    free(s->N); free(s->blob); free(s->step_count); free(s->inj);
    free(s->q_spikes.buf); free(s->q_volts.buf); free(s->q_traj.buf); free(s->q_weights.buf); free(s->q_trials.buf); free(s->q_world.buf);
    for (unsigned k = 0; k < PS_WORLD_MAX_OUT; k++) free(s->cnt[k]);
    free(s);
}

int psim_set_inject(psim_t *s, const psim_spike_t *rows, size_t n) {
    free(s->inj); s->inj = 0; s->ninj = 0; s->inj_next = 0;
    if (!n) return 0;
    s->inj = malloc(n * sizeof *s->inj);
    if (!s->inj) return -1;
    for (size_t a = 0; a < n; a++) {
        const psim_spike_t *r = &rows[a];
        if (r->x >= s->D.w || r->y >= s->D.h) continue;
        s->inj[s->ninj++] = (inj_t){ r->step, ps_node_index((ps_coord_t){ r->x, r->y }, s->D),
                                     ps_mc_key(r->x, r->y, (uint8_t)(r->pop >> 7), (uint8_t)(r->pop & 0x7Fu), r->neuron) };
    }
    for (size_t a = 1; a < s->ninj; a++) {                 /* stable insertion sort by step */
        inj_t t = s->inj[a]; size_t b = a;
        while (b > 0 && s->inj[b - 1].step > t.step) { s->inj[b] = s->inj[b - 1]; b--; }
        s->inj[b] = t;
    }
    return 0;
}

/* ---- one step ---- */

/* The nodes' order within a step: take in what arrived, stimuli, then the step. */
static void step_once(psim_t *s) {
    const uint32_t T = s->T;
    const unsigned nn = s->nn;
    node_t *N = s->N;
    /* a reward decided some steps ago and due now: to every projection of its node that waits for one */
    for (unsigned d = 0; d < s->ndue; ) {
        if (s->due[d].step != T) { d++; continue; }
        unsigned i = s->due[d].node;
        for (unsigned k = 0; i < nn && k < N[i].loc.nplast; k++)
            if (N[i].loc.plast[k].e) ps_plast_add_reward(&N[i].loc.plast[k], s->due[d].value);
        s->due[d] = s->due[--s->ndue];
    }
    for (unsigned i = 0; i < nn; i++) {
        node_t *nd = &N[i];
        for (unsigned k = 0; k < nd->npend; k++)
            ps_net_on_spike_sent(&nd->net, (uint32_t)nd->pending[k], (uint32_t)(nd->pending[k] >> 32), T);
        nd->npend = 0;
        ps_exp_apply_stim(&nd->loc, T, T);
        nd->nemit = 0;
        ps_net_step(&nd->net, T);
        if (s->flags & PSIM_REC_VOLTS)
            for (unsigned k = 0; k < nd->nprobe; k++) {
                const ps_probe_t *pr = &nd->probe[k];
                psim_volt_t *v = q_push(&s->q_volts, sizeof *v);
                if (v) *v = (psim_volt_t){ T, nd->c.x, nd->c.y, pr->pop_id, 0, pr->neuron, 0,
                                           (int32_t)nd->pops[pr->pop_index].v[pr->neuron] };
            }
#if PS_EXP_VPROBE
        if (s->flags & PSIM_REC_VOLTS)
            for (unsigned k = 0; k < nd->nvprobe; k++) {
                const ps_vprobe_t *vp = &nd->vprobe[k];
                if (T % vp->every) continue;
                const ps_pop_t *pop = &nd->pops[vp->pop_index];
                for (uint16_t j = 0; j < pop->n; j++) {
                    psim_volt_t *v = q_push(&s->q_volts, sizeof *v);
                    if (v) *v = (psim_volt_t){ T, nd->c.x, nd->c.y, vp->pop_id, 0, j, 0, (int32_t)pop->v[j] };
                }
            }
#endif
        if (s->flags & PSIM_REC_WEIGHTS)
            for (unsigned k = 0; k < nd->loc.nwprobe; k++) {
                const ps_wprobe_t *wp = &nd->loc.wprobe[k];
                if (T % wp->every) continue;
                psim_weight_t *g = q_push(&s->q_weights, sizeof *g);
                if (g) *g = (psim_weight_t){ T, nd->c.x, nd->c.y, wp->pop_id, 0, wp->ordinal, wp->pre, wp->post,
                                             ps_plast_get(&nd->loc.plast[wp->plast], wp->pre, wp->post) };
            }
#if PS_EXP_VPROBE && PS_NET_PLASTIC
        if (s->flags & PSIM_REC_WEIGHTS)                /* a piece of a whole projection's weights (WSNAP) */
            for (unsigned k = 0; k < nd->nwsnap; k++) {
                const ps_wsnap_t *ws = &nd->wsnap[k];
                ps_plast_t *pl = &nd->loc.plast[ws->plast];
                const uint64_t first = (uint64_t)(T % ws->every) * ws->per_step;
                if (first >= pl->nsyn) continue;
                const uint32_t end = (uint32_t)(first + ws->per_step < pl->nsyn ? first + ws->per_step : pl->nsyn);
                for (uint32_t j = (uint32_t)first; j < end; j++) {
                    uint16_t pre, post;
                    ps_exp_syn_ends(pl, j, &pre, &post);
                    uint16_t g = ps_plast_get(pl, pre, post);   /* (a lazy row brought up to date first) */
                    if (g == PS_PLAST_ABSENT) continue;
                    psim_weight_t *r = q_push(&s->q_weights, sizeof *r);
                    if (r) *r = (psim_weight_t){ T, nd->c.x, nd->c.y, ws->pop_id, 0, ws->ordinal, pre, post, g };
                }
            }
#endif
    }
    /* external spikes, emitted at their attach node at this step */
    if (s->world_on && !s->world.failed)
        for (unsigned e = 0; e < s->next; e++) {
            const ps_ext_pop_t *x = &s->ext[e];
            for (uint16_t k = 0; k < x->n && k < 256u; k++)   /* (a world numbers a population's neurons in 8 bits) */
                if (ps_world_fires(&s->world, T, x, (uint8_t)k)) emit_push(&N[ps_node_index(x->at, s->D)], ps_mc_key(x->at.x, x->at.y, 1, x->pop, k));
        }
    if (s->ctrl_env)                                    /* SPK_IN2 frames for this step */
        for (unsigned i = 0; i < nn; i++) {
            node_t *nd = &N[i];
            size_t w = 0;
            for (size_t k = 0; k < nd->ncinj; k++) {
                if (nd->cinj[k].g == T) emit_push(nd, nd->cinj[k].key);
                else if (nd->cinj[k].g > T) nd->cinj[w++] = nd->cinj[k];
            }
            nd->ncinj = w;
        }
    while (s->inj_next < s->ninj && s->inj[s->inj_next].step < T) s->inj_next++;
    for (; s->inj_next < s->ninj && s->inj[s->inj_next].step == T; s->inj_next++)
        emit_push(&N[s->inj[s->inj_next].node], s->inj[s->inj_next].key);

    int counting = reserve(&s->step_count, &s->step_cap, (size_t)T + 1, sizeof *s->step_count);
    int counted = s->world_on;
    for (unsigned k = 0; s->world_on && k < s->world.nout; k++)
        if (!reserve(&s->cnt[k], &s->cnt_cap[k], (size_t)T + 1, sizeof *s->cnt[k])) counted = 0;
    for (unsigned i = 0; i < nn; i++) {
        node_t *nd = &N[i];
        for (unsigned k = 0; k < nd->nemit; k++) {
            uint32_t key = nd->emitted[k];
            bool external = ps_mc_core(key) != 0;
            int pk = external ? -1 : pop_index(nd, ps_mc_pop(key));
            uint16_t n = ps_mc_neuron(key);
            if (s->flags & PSIM_REC_SPIKES) {
                psim_spike_t *sp = q_push(&s->q_spikes, sizeof *sp);
                if (sp) *sp = (psim_spike_t){ T, nd->c.x, nd->c.y, (uint8_t)(ps_mc_pop(key) | (external ? 128u : 0u)), 0, n, 0 };
            }
            if (!external && counting) s->step_count[T]++;
            if (counted && !external)
                for (unsigned o = 0; o < s->world.nout; o++)
                    if ((key & PS_MC_POP_KEYMASK) == s->out_key[o]) { s->cnt[o][T]++; break; }
            if (pk >= 0 && n < PS_POP_MAX) {
                nd->pop_spikes[pk]++;
                uint32_t *ls = &nd->last_spike[pk][n];
                if (*ls != UINT32_MAX) { double d = (double)(T - *ls); nd->isi_sum[pk][n] += d; nd->isi_sq[pk][n] += d * d; nd->isi_n[pk][n]++; }
                *ls = T;
            }
            route(s, i, key);
        }
    }
    if (s->ctrl_env)                                    /* SPK_OUT2: each node reports its output populations, as a node does */
        for (unsigned i = 0; i < nn; i++) {
            uint8_t f[5 + 3 * PS_WORLD_MAX_OUT + 2 * PS_OUT_SPIKES_NODE]; size_t n = 5; unsigned c[PS_WORLD_MAX_OUT] = { 0 }; int has[PS_WORLD_MAX_OUT] = { 0 }, any = 0;
            f[0] = (uint8_t)T; f[1] = (uint8_t)(T >> 8); f[2] = (uint8_t)(T >> 16); f[3] = (uint8_t)(T >> 24); f[4] = 0;
            for (unsigned side = 0; side < s->nout; side++) {
                ps_coord_t oc = { (uint8_t)ps_key_x(s->out_key[side]), (uint8_t)ps_key_y(s->out_key[side]) };
                any |= has[side] = oc.x == N[i].c.x && oc.y == N[i].c.y;
            }
            if (!any) continue;
            for (unsigned k = 0; k < N[i].nemit; k++)
                for (unsigned side = 0; side < s->nout; side++)
                    if (has[side] && (N[i].emitted[k] & PS_MC_POP_KEYMASK) == s->out_key[side]) c[side]++;
            for (uint8_t side = 0; side < s->nout; side++)
                if (has[side]) { const unsigned cc = c[side] > 65535u ? 65535u : c[side]; f[n++] = side; f[n++] = (uint8_t)cc; f[n++] = (uint8_t)(cc >> 8); f[4]++; }
            if (s->world.type == PS_WORLD_LIVE) {       /* the spikes themselves: by output and neuron, the first PS_OUT_SPIKES_NODE */
                unsigned left = PS_OUT_SPIKES_NODE;
                for (unsigned side = 0; side < s->nout && left; side++) {
                    if (!has[side]) continue;
                    for (int32_t last = -1; left;) {    /* (the smallest neuron above the last: a step's spikes are few) */
                        int32_t next_n = -1;
                        for (unsigned k = 0; k < N[i].nemit; k++) {
                            const int32_t nr = (int32_t)(N[i].emitted[k] & PS_MC_NEURON_MASK);
                            if ((N[i].emitted[k] & PS_MC_POP_KEYMASK) == s->out_key[side] && nr > last && (next_n < 0 || nr < next_n)) next_n = nr;
                        }
                        if (next_n < 0) break;
                        const unsigned pn = side << 12 | (unsigned)next_n;
                        f[n++] = (uint8_t)pn; f[n++] = (uint8_t)(pn >> 8); left--; last = next_n;
                    }
                }
            }
            env_on_spk_out(i, f, n);
        }
    /* the world's step T, with the outputs of lat_out steps ago; it may give a row for the record,
     * decide a reward for a step to come, or end the run */
    if (counted && !s->world.failed) {
        uint32_t counts[PS_WORLD_MAX_OUT] = { 0 };
        if (T >= s->world.lat_out) for (unsigned k = 0; k < s->world.nout; k++) counts[k] = s->cnt[k][T - s->world.lat_out];
        ps_world_said_t said;
        ps_world_step(&s->world, T, counts, &said);
        if (said.has_row) push_row(s, &said.row);
        if (said.has_episode) push_row(s, &said.episode);
        if (said.has_reward) for (unsigned i = 0; i < nn; i++) due_push(s, said.reward_step, said.reward_value, i);
        if (said.has_side)
            for (unsigned k = 0; k < 2; k++) {
                ps_coord_t at = { (uint8_t)(s->world.out[k] & 0xFFu), (uint8_t)((s->world.out[k] >> 8) & 0xFFu) };
                due_push(s, said.side_step, said.side_value[k], ps_node_index(at, s->D));
            }
        if (s->world.type == PS_WORLD_CARTPOLE) s->cp_steps = T + 1u;
        if (said.ended) { s->cp_failed = 1; s->ended = 1; }
    }
    /* deliveries made this step are taken in next step */
    for (unsigned i = 0; i < nn; i++) {
        node_t *nd = &N[i];
        for (unsigned k = 0; k < nd->nin; k++) {
            if (nd->npend >= MAXPEND) break;
            size_t cap = nd->pend_cap;
            if (!reserve(&nd->pending, &cap, (size_t)nd->npend + 1, sizeof *nd->pending)) break;
            nd->pend_cap = (unsigned)cap;
            nd->pending[nd->npend++] = nd->in_keys[k];
        }
        nd->nin = 0;
    }
}

int psim_stop(psim_t *s, uint32_t step, uint32_t what) {
    if (step < s->T || !what || (what & ~(PS_STOP_LEARNING | PS_STOP_ADAPT))) return -1;
    for (unsigned i = 0; i < s->nn; i++) ps_net_stop(&s->N[i].net, step, what);    /* (every node steps at r = T) */
    return 0;
}

uint32_t psim_step(psim_t *s, uint32_t nsteps) {
    uint32_t ran = 0;
    while (ran < nsteps && !s->ended) {
        if (s->ctrl_env) {                              /* the controller's SYNC edge for this step */
            s->ctrl_step_now = s->T;
            env_step(s->T, ctrl_say);
            if (s->ctrl_ended) { s->ended = 1; break; }
        }
        step_once(s);
        s->T++; ran++;
    }
    return ran;
}

void psim_finish(psim_t *s) {
    if (s->finished) return;
    s->finished = 1;
    for (uint32_t k = 0; s->ctrl_env && !s->ctrl_ended && k < 2; k++) {      /* the last plant steps */
        s->ctrl_step_now = s->T + k;
        env_step(s->T + k, ctrl_say);
    }
}

int psim_ended(const psim_t *s) { return s->ended; }

size_t psim_drain_spikes(psim_t *s, psim_spike_t *out, size_t cap) { return q_drain(&s->q_spikes, out, cap, sizeof *out); }
size_t psim_drain_volts(psim_t *s, psim_volt_t *out, size_t cap) { return q_drain(&s->q_volts, out, cap, sizeof *out); }
size_t psim_drain_traj(psim_t *s, psim_cp_row_t *out, size_t cap) { return q_drain(&s->q_traj, out, cap, sizeof *out); }
size_t psim_drain_weights(psim_t *s, psim_weight_t *out, size_t cap) { return q_drain(&s->q_weights, out, cap, sizeof *out); }
size_t psim_drain_trials(psim_t *s, psim_trial_t *out, size_t cap) { return q_drain(&s->q_trials, out, cap, sizeof *out); }
size_t psim_drain_world(psim_t *s, psim_world_row_t *out, size_t cap) { return q_drain(&s->q_world, out, cap, sizeof *out); }

/* ---- projections that learn ---- */

static const ps_plast_t *plastic(const psim_t *s, uint32_t index, const node_t **at, unsigned *local) {
    for (unsigned i = 0; i < s->nn; i++)
        for (unsigned k = 0; k < s->N[i].loc.nplast; k++)
            if (s->N[i].loc.plast_ordinal[k] == index) { *at = &s->N[i]; *local = k; return &s->N[i].loc.plast[k]; }
    return 0;
}

uint32_t psim_plastic_count(const psim_t *s) {
    uint32_t n = 0;
    for (unsigned i = 0; i < s->nn; i++) n += s->N[i].loc.nplast;
    return n;
}

int psim_plastic_info(const psim_t *s, uint32_t index, psim_plastic_t *out) {
    const node_t *nd; unsigned k;
    const ps_plast_t *pl = plastic(s, index, &nd, &k);
    if (!pl) return -1;
    *out = (psim_plastic_t){ nd->c.x, nd->c.y, nd->loc.plast_pop[k], pl->dense, pl->src_n, pl->tgt_n, pl->nsyn };
    return 0;
}

size_t psim_weights(const psim_t *s, uint32_t index, uint16_t *out, size_t cap) {
    const node_t *nd; unsigned k;
    const ps_plast_t *pl = plastic(s, index, &nd, &k);
    if (!pl) return 0;
    return ps_plast_read((ps_plast_t *)pl, 0, out, cap);       /* (lazy rows brought up to date: what anyone can see does not change) */
}

/* ---- statistics ---- */

int psim_pop_stats(const psim_t *s, uint32_t index, psim_pop_stats_t *out) {
    for (unsigned i = 0; i < s->nn; i++) {
        const node_t *nd = &s->N[i];
        if (index >= nd->net.npops) { index -= nd->net.npops; continue; }
        unsigned k = index;
        const ps_pop_t *p = &nd->pops[k];
        double cv_sum = 0; unsigned cv_n = 0;
        for (unsigned j = 0; j < p->n; j++) if (nd->isi_n[k][j] >= 3) {
            double m = nd->isi_sum[k][j] / nd->isi_n[k][j], v = nd->isi_sq[k][j] / nd->isi_n[k][j] - m * m;
            cv_sum += sqrt(v > 0 ? v : 0) / m; cv_n++;
        }
        *out = (psim_pop_stats_t){ nd->c.x, nd->c.y, nd->loc.pop_ids[k], p->n, nd->pop_spikes[k], cv_n, cv_n ? cv_sum / cv_n : 0.0 };
        return 0;
    }
    return -1;
}

int psim_thresholds(const psim_t *s, uint32_t index, int32_t *out, size_t cap) {
    for (unsigned i = 0; i < s->nn; i++) {
        const node_t *nd = &s->N[i];
        if (index >= nd->net.npops) { index -= nd->net.npops; continue; }
        const ps_pop_t *p = &nd->pops[index];
        if (p->model != PS_MODEL_ALIF && p->model != PS_MODEL_HOMEO) return 0;
        size_t n = p->n < cap ? p->n : cap;
        for (size_t j = 0; j < n; j++) out[j] = p->u[j];
        return (int)n;
    }
    return -1;
}

void psim_stats(const psim_t *s, psim_stats_t *out) {
    memset(out, 0, sizeof *out);
    const uint32_t steps = s->T;
    out->exp_id = ps_exp_id(s->blob);
    out->w = s->D.w; out->h = s->D.h;
    out->steps = steps;
    for (unsigned i = 0; i < s->nn; i++) {
        out->pops += s->N[i].net.npops;
        for (uint8_t k = 0; k < s->N[i].net.npops; k++) out->spikes += s->N[i].pop_spikes[k];
        out->late += s->N[i].net.spikes_late;
        out->unmatched += s->N[i].net.spikes_unmatched;
    }
    /* synchrony: variance of the network's spike count per 5-step bin over its mean (1 = Poisson) */
    double m = 0, v = 0; unsigned bins = steps / 5;
    for (unsigned b = 0; b < bins; b++) {
        double c = 0;
        for (unsigned k = 0; k < 5; k++) { size_t t = (size_t)b * 5 + k; c += t < s->step_cap ? s->step_count[t] : 0; }
        m += c; v += c * c;
    }
    if (bins) { m /= bins; v = v / bins - m * m; }
    out->fano = m > 0 ? v / m : 0.0;
    uint64_t maxlink = 0; unsigned ml_node = 0, ml_port = 0;
    for (unsigned i = 0; i < s->nn; i++) for (int p = 0; p < 4; p++)
        if (s->N[i].link_pkts[p] > maxlink) { maxlink = s->N[i].link_pkts[p]; ml_node = i; ml_port = (unsigned)p; }
    if (s->nn) { out->busiest_x = s->N[ml_node].c.x; out->busiest_y = s->N[ml_node].c.y; }
    out->busiest_port = (uint8_t)ml_port;
    out->busiest_packets = maxlink;
    out->has_env = (uint8_t)s->had_env;
    out->cp_failed = (uint8_t)s->cp_failed;
    out->cp_steps = s->cp_steps;
    out->cp_x = s->world.st[PS_CP_X]; out->cp_theta = s->world.st[PS_CP_TH];
    out->ctrl_env = (uint8_t)s->ctrl_env;
    out->ctrl_ended = (uint8_t)s->ctrl_ended;
    out->ctrl_rows = s->ctrl_rows;
}

const char *psim_ctrl_message(const psim_t *s) { return s->ctrl_msg; }

/* ---- a run saved and restored (picospinn/state.h) ---- */
#define PSIM_SAVE_MAGIC   0x4D495350u     /* "PSIM" */
#define PSIM_SAVE_VERSION 1u

static uint32_t blob_hash(const uint32_t *w, uint32_t n) {     /* FNV-1a over the blob's words */
    uint32_t h = 2166136261u;
    for (uint32_t i = 0; i < n; i++) for (unsigned k = 0; k < 4; k++) { h ^= (w[i] >> (8 * k)) & 0xFFu; h *= 16777619u; }
    return h;
}
static void sput(ps_state_out_t *o, uint32_t v) { if (o->n < o->cap) o->w[o->n] = v; o->n++; }
static void sput64(ps_state_out_t *o, uint64_t v) { sput(o, (uint32_t)v); sput(o, (uint32_t)(v >> 32)); }
static void sputd(ps_state_out_t *o, double d) { uint64_t v; memcpy(&v, &d, sizeof v); sput64(o, v); }

uint32_t psim_save(psim_t *s, uint32_t *w, uint32_t cap) {
    ps_state_out_t o = { w, cap, 0 };
    if (s->ctrl_env) return 0;                          /* (the controller's code holds state of its own) */
    sput(&o, PSIM_SAVE_MAGIC); sput(&o, PSIM_SAVE_VERSION);
    sput(&o, blob_hash(s->blob, s->nwords)); sput(&o, s->nn);
    sput(&o, s->T);
    sput(&o, (uint32_t)s->ended | (uint32_t)s->finished << 1 | (uint32_t)s->cp_failed << 2 | (uint32_t)s->world_on << 3);
    sput(&o, s->cp_steps);
    sput(&o, s->ndue);
    for (unsigned d = 0; d < s->ndue; d++) { sput(&o, s->due[d].step); sput(&o, (uint32_t)s->due[d].value); sput(&o, s->due[d].node); }
    for (unsigned i = 0; i < s->nn; i++) {
        node_t *nd = &s->N[i];
        sput(&o, nd->npend);
        for (unsigned k = 0; k < nd->npend; k++) sput64(&o, nd->pending[k]);
        for (unsigned p = 0; p < 4; p++) sput64(&o, nd->link_pkts[p]);
        for (unsigned k = 0; k < nd->net.npops; k++) {
            const unsigned n = nd->net.pops[k]->n;
            sput64(&o, nd->pop_spikes[k]);
            for (unsigned j = 0; j < n; j++) {
                sput(&o, nd->last_spike[k][j]); sputd(&o, nd->isi_sum[k][j]); sputd(&o, nd->isi_sq[k][j]); sput(&o, nd->isi_n[k][j]);
            }
        }
        ps_state_save_node(&nd->net, &nd->loc, s->T, &o);
    }
    /* the network's spikes per step (the statistics' synchrony) */
    sput(&o, s->T);
    for (uint32_t t = 0; t < s->T; t++) sput(&o, t < s->step_cap ? s->step_count[t] : 0u);
    if (s->world_on) {
        ps_state_save_world(&s->world, &o);
        const uint32_t lat = s->world.lat_out, from = s->T > lat ? s->T - lat : 0;   /* what it still reads */
        sput(&o, from);
        for (unsigned k = 0; k < s->world.nout; k++)
            for (uint32_t t = from; t < s->T; t++) sput(&o, t < s->cnt_cap[k] ? s->cnt[k][t] : 0u);
    }
    return o.n;
}

typedef struct { const uint32_t *w; uint32_t n, at; int bad; } srd_t;
static uint32_t sget(srd_t *r) { if (r->at >= r->n) { r->bad = 1; return 0; } return r->w[r->at++]; }
static uint64_t sget64(srd_t *r) { uint64_t lo = sget(r); return lo | (uint64_t)sget(r) << 32; }
static double sgetd(srd_t *r) { uint64_t v = sget64(r); double d; memcpy(&d, &v, sizeof d); return d; }

/* One pass over the saved words: write 0 checks everything and changes nothing; write 1 restores. */
static int restore_pass(psim_t *s, const uint32_t *w, uint32_t n, int write, psim_error_t *err) {
#define RFAIL_AS(code, ...) do { if (err) { err->status = (code); snprintf(err->message, sizeof err->message, __VA_ARGS__); } return -1; } while (0)
#define RFAIL(...) RFAIL_AS(PSIM_ERR_BUILD, __VA_ARGS__)
    srd_t r = { w, n, 0, 0 };
    if (sget(&r) != PSIM_SAVE_MAGIC || sget(&r) != PSIM_SAVE_VERSION) RFAIL("not a saved simulation of this version");
    if (sget(&r) != blob_hash(s->blob, s->nwords)) RFAIL("saved from another experiment");
    if (sget(&r) != s->nn) RFAIL("saved from a torus of another size");
    const uint32_t T = sget(&r), fl = sget(&r), cp_steps = sget(&r), ndue = sget(&r);
    if (r.bad) RFAIL("the saved simulation ends too soon");
    if (((fl >> 3) & 1u) != (uint32_t)s->world_on) RFAIL("saved with a world running here, and this one without (or the other way)");
    if (ndue > sizeof s->due / sizeof s->due[0]) RFAIL("more rewards due than a simulation keeps");
    if (write) {
        s->T = T; s->ended = fl & 1u; s->finished = (fl >> 1) & 1u; s->cp_failed = (fl >> 2) & 1u; s->cp_steps = cp_steps;
        s->ndue = ndue;
    }
    for (unsigned d = 0; d < ndue; d++) {
        uint32_t st = sget(&r), v = sget(&r), node = sget(&r);
        if (node >= s->nn) RFAIL("a reward due for a node the torus does not have");
        if (write) { s->due[d].step = st; s->due[d].value = (int32_t)v; s->due[d].node = node; }
    }
    for (unsigned i = 0; i < s->nn; i++) {
        node_t *nd = &s->N[i];
        const uint32_t npend = sget(&r);
        if (r.bad || npend > MAXPEND || npend > (r.n - r.at) / 2) RFAIL("the saved simulation ends too soon");
        if (!write) {                                   /* (room made in the check pass: the writing one cannot fail) */
            size_t cap = nd->pend_cap;
            if (!reserve(&nd->pending, &cap, npend ? npend : 1, sizeof *nd->pending)) RFAIL_AS(PSIM_ERR_MEMORY, "out of memory");
            nd->pend_cap = (unsigned)cap;
        } else {
            nd->npend = npend;
            nd->nin = 0;
        }
        for (unsigned k = 0; k < npend; k++) { uint64_t v = sget64(&r); if (write) nd->pending[k] = v; }
        for (unsigned p = 0; p < 4; p++) { uint64_t v = sget64(&r); if (write) nd->link_pkts[p] = v; }
        for (unsigned k = 0; k < nd->net.npops; k++) {
            const unsigned pn = nd->net.pops[k]->n;
            uint64_t ps = sget64(&r);
            if (write) nd->pop_spikes[k] = ps;
            for (unsigned j = 0; j < pn; j++) {
                uint32_t ls = sget(&r); double a = sgetd(&r), b = sgetd(&r); uint32_t c = sget(&r);
                if (write) { nd->last_spike[k][j] = ls; nd->isi_sum[k][j] = a; nd->isi_sq[k][j] = b; nd->isi_n[k][j] = c; }
            }
        }
        if (r.bad) RFAIL("the saved simulation ends too soon");
        uint32_t used = 0;
        ps_state_status_t st = write ? ps_state_restore_node(&nd->net, &nd->loc, T, r.w + r.at, r.n - r.at, &used)
                                     : ps_state_check_node(&nd->net, &nd->loc, T, r.w + r.at, r.n - r.at, &used);
        if (st != PS_STATE_OK) RFAIL("node (%u, %u): %s", nd->c.x, nd->c.y, ps_state_status_str(st));
        r.at += used;
    }
    const uint32_t steps = sget(&r);
    if (r.bad || steps != T || steps > r.n - r.at) RFAIL("the saved simulation ends too soon");
    if (!write && !reserve(&s->step_count, &s->step_cap, (size_t)T + 1, sizeof *s->step_count)) RFAIL_AS(PSIM_ERR_MEMORY, "out of memory");
    for (uint32_t t = 0; t < steps; t++) { uint32_t c = sget(&r); if (write) s->step_count[t] = c; }
    if (write) memset(s->step_count + T, 0, (s->step_cap - T) * sizeof *s->step_count);   /* (steps a stepped one ran past it) */
    if (s->world_on) {
        uint32_t used = 0;
        if (write) {
            if (ps_state_restore_world(&s->world, r.w + r.at, r.n - r.at, &used) != PS_STATE_OK) RFAIL("its world's state does not fit");
        } else {
            ps_world_t probe = s->world;             /* (checked on a copy: nothing changes) */
            if (ps_state_restore_world(&probe, r.w + r.at, r.n - r.at, &used) != PS_STATE_OK) RFAIL("its world's state does not fit");
        }
        r.at += used;
        const uint32_t from = sget(&r);
        if (r.bad || from > T) RFAIL("the saved simulation ends too soon");
        for (unsigned k = 0; k < s->world.nout; k++) {
            if (!write && !reserve(&s->cnt[k], &s->cnt_cap[k], (size_t)T + 1, sizeof *s->cnt[k])) RFAIL_AS(PSIM_ERR_MEMORY, "out of memory");
            if (write) memset(s->cnt[k], 0, s->cnt_cap[k] * sizeof *s->cnt[k]);
            for (uint32_t t = from; t < T; t++) { uint32_t c = sget(&r); if (write) s->cnt[k][t] = c; }
        }
    }
    if (r.bad) RFAIL("the saved simulation ends too soon");
    if (r.at != r.n) RFAIL("%u words left over after the saved simulation", r.n - r.at);
    if (write) s->inj_next = 0;                         /* (the input table: found again from the step) */
    return 0;
#undef RFAIL
#undef RFAIL_AS
}

int psim_restore(psim_t *s, const uint32_t *w, uint32_t n, psim_error_t *err) {
    if (err) { err->status = PSIM_OK; err->message[0] = 0; }
    if (s->ctrl_env) {
        if (err) { err->status = PSIM_ERR_BUILD; snprintf(err->message, sizeof err->message, "a simulation with the controller's code attached cannot be restored"); }
        return -1;
    }
    if (restore_pass(s, w, n, 0, err)) return -1;
    return restore_pass(s, w, n, 1, err);
}
