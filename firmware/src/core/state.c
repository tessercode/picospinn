/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* A node's run state, saved and restored exactly: picospinn/state.h. */
#include "picospinn/state.h"
#include <string.h>

const char *ps_state_status_str(ps_state_status_t s) {
    switch (s) {
    case PS_STATE_OK: return "ok";
    case PS_STATE_ERR_SHORT: return "the saved state ends too soon";
    case PS_STATE_ERR_FORMAT: return "not a saved node state of this version";
    case PS_STATE_ERR_NODE: return "saved for another node or another step";
    case PS_STATE_ERR_SHAPE: return "its populations or projections are not this node's";
    case PS_STATE_ERR_RING: return "input is due later than this node's rings reach";
    }
    return "?";
}

/* ---- writing ---- */
static void put(ps_state_out_t *o, uint32_t v) {
    if (o->n < o->cap) o->w[o->n] = v;
    o->n++;
}
static void put_u32s(ps_state_out_t *o, const uint32_t *a, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) put(o, a[i]);
}
static void put_u16s(ps_state_out_t *o, const uint16_t *a, uint32_t n) {   /* two to a word, the first low */
    for (uint32_t i = 0; i < n; i += 2) put(o, (uint32_t)a[i] | (i + 1 < n ? (uint32_t)a[i + 1] << 16 : 0u));
}
static void put_u8s(ps_state_out_t *o, const uint8_t *a, uint32_t n) {     /* four to a word, the first low */
    for (uint32_t i = 0; i < n; i += 4) {
        uint32_t v = 0;
        for (uint32_t k = 0; k < 4 && i + k < n; k++) v |= (uint32_t)a[i + k] << (8 * k);
        put(o, v);
    }
}

/* ---- reading: a cursor that checks before it is trusted (pass 0) and writes (pass 1) ---- */
typedef struct { const uint32_t *w; uint32_t n, at; bool short_; } rd_t;
static uint32_t get(rd_t *r) {
    if (r->at >= r->n) { r->short_ = true; return 0; }
    return r->w[r->at++];
}
static void get_u32s(rd_t *r, uint32_t *a, uint32_t n, bool write) {
    for (uint32_t i = 0; i < n; i++) { uint32_t v = get(r); if (write) a[i] = v; }
}
static void get_u16s(rd_t *r, uint16_t *a, uint32_t n, bool write) {
    for (uint32_t i = 0; i < n; i += 2) {
        uint32_t v = get(r);
        if (!write) continue;
        a[i] = (uint16_t)v;
        if (i + 1 < n) a[i + 1] = (uint16_t)(v >> 16);
    }
}
static void get_u8s(rd_t *r, uint8_t *a, uint32_t n, bool write) {
    for (uint32_t i = 0; i < n; i += 4) {
        uint32_t v = get(r);
        for (uint32_t k = 0; write && k < 4 && i + k < n; k++) a[i + k] = (uint8_t)(v >> (8 * k));
    }
}

/* ---- a population ---- */
static void save_pop(ps_state_out_t *o, const ps_pop_t *p, uint32_t now) {
    put(o, (uint32_t)p->id | (uint32_t)p->model << 8 | (uint32_t)p->n << 16);
    put(o, p->slots | (p->u ? 1u << 16 : 0u) | (p->adapt_off ? 1u << 17 : 0u));
    put(o, p->spikes);
    put(o, p->adapt_until);
    put_u32s(o, (const uint32_t *)(const void *)p->v, p->n);
    if (p->u) put_u32s(o, (const uint32_t *)(const void *)p->u, p->n);
    put_u8s(o, p->refr, p->n);
    for (uint32_t d = 0; d < p->slots; d++)                  /* the input due at steps now, now + 1, ... */
        put_u32s(o, (const uint32_t *)(const void *)ps_pop_row(p, now + d), p->n);
}

static ps_state_status_t load_pop(rd_t *r, ps_pop_t *p, uint32_t now, bool write) {
    uint32_t a = get(r), b = get(r);
    if (r->short_) return PS_STATE_ERR_SHORT;
    if ((a & 0xFFu) != p->id || ((a >> 8) & 0xFFu) != p->model || (a >> 16) != p->n || !!(b & (1u << 16)) != !!p->u)
        return PS_STATE_ERR_SHAPE;
    const uint32_t slots = b & 0xFFFFu;
    if (!slots || (slots & (slots - 1u))) return PS_STATE_ERR_FORMAT;
    uint32_t spikes = get(r), until = get(r);
    if (write) { p->spikes = spikes; p->adapt_until = until; p->adapt_off = (b >> 17) & 1u; }
    get_u32s(r, (uint32_t *)(void *)p->v, p->n, write);
    if (p->u) get_u32s(r, (uint32_t *)(void *)p->u, p->n, write);
    get_u8s(r, p->refr, p->n, write);
    if (write) {
#if PS_POP_ROW_APART
        p->cur = NULL;
#endif
        memset(p->in, 0, (size_t)p->slots * p->n * sizeof *p->in);
    }
    for (uint32_t d = 0; d < slots; d++) {
        if (d < p->slots) {
            ps_q16_t *row = &p->in[((now + d) & (p->slots - 1u)) * (uint32_t)p->n];
            get_u32s(r, (uint32_t *)(void *)row, p->n, write);
        } else {                                               /* beyond this node's ring: must hold nothing */
            for (uint32_t i = 0; i < p->n; i++) if (get(r) && !r->short_) return PS_STATE_ERR_RING;
        }
    }
    return r->short_ ? PS_STATE_ERR_SHORT : PS_STATE_OK;
}

#if PS_NET_PLASTIC
/* ---- a projection that learns ---- */
static uint32_t plast_held(const ps_plast_t *pl) {        /* entries of g (and e, te): by slot in rewiring's store */
    return (pl->flags & PS_PLAST_REWIRE) && pl->rs_cap ? (uint32_t)pl->tgt_n * pl->rs_cap : pl->nsyn;
}
static uint32_t plast_shape(const ps_plast_t *pl) {
    return (uint32_t)pl->flags | (pl->dense ? 1u << 8 : 0u) | (pl->lazy ? 1u << 9 : 0u) | (pl->e ? 1u << 10 : 0u)
         | (pl->rw ? 1u << 11 : 0u) | (pl->ptab ? 1u << 12 : 0u) | (uint32_t)pl->rs_cap << 16;
}

static void save_plast(ps_state_out_t *o, ps_plast_t *pl, uint16_t ordinal, uint32_t now) {
    put(o, ordinal | (uint32_t)pl->row << 16);
    put(o, (uint32_t)pl->src_n | (uint32_t)pl->tgt_n << 16);
    put(o, plast_shape(pl));
    put(o, pl->nsyn);
    put(o, pl->slots | (pl->learning ? 1u << 16 : 0u));
    put(o, pl->lazy ? pl->hmask : 0u);
    put(o, pl->lazy ? pl->hrow : 0u);
    /* the numbers that change as it runs */
    put(o, pl->until); put(o, (uint32_t)pl->reward); put(o, pl->k); put(o, pl->nlearn); put(o, pl->rn);
    put(o, pl->lost); put(o, pl->rw_made); put(o, pl->rw_gone); put(o, pl->pow_n); put(o, pl->pow_f);
    put(o, pl->dpow_of);
    put_u16s(o, pl->dpow, 16);
    /* the sources due at steps now, now + 1, ... */
    for (uint32_t d = 0; d < pl->slots; d++) put_u32s(o, pl->ring + ((now + d) & (pl->slots - 1u)) * (uint32_t)pl->row, pl->row);
    put_u16s(o, pl->x, pl->src_n);
    put_u16s(o, pl->y, pl->tgt_n);
    const uint32_t G = plast_held(pl);
    put_u16s(o, pl->g, G);
    if ((pl->flags & PS_PLAST_REWIRE) && pl->rs_cap) {       /* (counts first: a restore checks the slots they hold) */
        put_u16s(o, ps_plast_rw_n(pl), pl->tgt_n);
        put_u16s(o, ps_plast_rw_src(pl), G);
        put_u32s(o, ps_plast_rw_bits(pl), (uint32_t)pl->src_n * ((pl->tgt_n + 31u) / 32u));
    }
    if (pl->e) { put_u16s(o, (const uint16_t *)(const void *)pl->e, G); put_u16s(o, pl->te, G); }
    if (pl->lazy) {
        put_u32s(o, pl->upto, pl->src_n);
        put_u32s(o, pl->hist, (pl->hmask + 1u) * pl->hrow);
        if (pl->rw) for (uint32_t i = 0; i < PS_PLAST_RW_CAP; i++) { put(o, pl->rw[i].step); put(o, (uint32_t)pl->rw[i].r); }
        if (pl->ptab) put_u16s(o, pl->ptab, PS_PLAST_POW_N);
    }
}

static ps_state_status_t load_plast(rd_t *r, ps_plast_t *pl, uint16_t ordinal, uint32_t now, bool write) {
    uint32_t a = get(r), b = get(r), shape = get(r), nsyn = get(r), sl = get(r), hmask = get(r), hrow = get(r);
    if (r->short_) return PS_STATE_ERR_SHORT;
    if ((a & 0xFFFFu) != ordinal || (a >> 16) != pl->row || b != ((uint32_t)pl->src_n | (uint32_t)pl->tgt_n << 16)
        || shape != plast_shape(pl) || nsyn != pl->nsyn
        || hmask != (pl->lazy ? pl->hmask : 0u) || hrow != (pl->lazy ? pl->hrow : 0u))
        return PS_STATE_ERR_SHAPE;
    const uint32_t slots = sl & 0xFFFFu;
    if (!slots || (slots & (slots - 1u))) return PS_STATE_ERR_FORMAT;
    uint32_t v[11];
    for (unsigned i = 0; i < 11; i++) v[i] = get(r);
    if (r->short_) return PS_STATE_ERR_SHORT;
    if (v[4] > (pl->rw ? PS_PLAST_RW_CAP : 0u)) return PS_STATE_ERR_FORMAT;     /* (rewards waiting: rw[] holds RW_CAP) */
    if (write) {
        pl->learning = (sl >> 16) & 1u;
        pl->until = v[0]; pl->reward = (int32_t)v[1]; pl->k = v[2]; pl->nlearn = v[3]; pl->rn = (uint8_t)v[4];
        pl->lost = v[5]; pl->rw_made = v[6]; pl->rw_gone = v[7]; pl->pow_n = v[8]; pl->pow_f = v[9];
        pl->dpow_of = (uint16_t)v[10];
    }
    get_u16s(r, pl->dpow, 16, write);
    if (write) memset(pl->ring, 0, (size_t)pl->slots * pl->row * sizeof *pl->ring);
    for (uint32_t d = 0; d < slots; d++) {
        if (d < pl->slots) get_u32s(r, pl->ring + ((now + d) & (pl->slots - 1u)) * (uint32_t)pl->row, pl->row, write);
        else for (uint32_t i = 0; i < pl->row; i++) if (get(r) && !r->short_) return PS_STATE_ERR_RING;
    }
    get_u16s(r, pl->x, pl->src_n, write);
    get_u16s(r, pl->y, pl->tgt_n, write);
    const uint32_t G = plast_held(pl);
    get_u16s(r, pl->g, G, write);
    if ((pl->flags & PS_PLAST_REWIRE) && pl->rs_cap) {       /* (how many each target holds, then each slot's
                                                              * source: checked, they index the store) */
        uint16_t *src = ps_plast_rw_src(pl), *cnt = ps_plast_rw_n(pl);
        const uint32_t cnt_at = r->at;                       /* (the counts are read again from here: no copy on the stack) */
        for (uint32_t j = 0; j < pl->tgt_n; j += 2) {
            uint32_t v2 = get(r);
            for (uint32_t h = 0; h < 2 && j + h < pl->tgt_n; h++) {
                uint16_t c = (uint16_t)(v2 >> (16 * h));
                if (!r->short_ && c > pl->rs_cap) return PS_STATE_ERR_FORMAT;
                if (write) cnt[j + h] = c;
            }
        }
        if (r->short_) return PS_STATE_ERR_SHORT;
        for (uint32_t i = 0; i < G; i += 2) {
            uint32_t v2 = get(r);
            for (uint32_t h = 0; h < 2 && i + h < G; h++) {
                uint16_t sv = (uint16_t)(v2 >> (16 * h));
                const uint32_t slot = i + h, j = slot / pl->rs_cap;
                const uint16_t held = (uint16_t)(r->w[cnt_at + j / 2] >> (16 * (j & 1u)));
                if (!r->short_ && slot % pl->rs_cap < held && sv >= pl->src_n) return PS_STATE_ERR_FORMAT;
                if (write) src[slot] = sv;
            }
        }
        get_u32s(r, ps_plast_rw_bits(pl), (uint32_t)pl->src_n * ((pl->tgt_n + 31u) / 32u), write);
    }
    if (pl->e) { get_u16s(r, (uint16_t *)(void *)pl->e, G, write); get_u16s(r, pl->te, G, write); }
    if (pl->lazy) {
        for (uint32_t i = 0; i < pl->src_n; i++) {             /* a row is current to a half-step not past 2 nlearn */
            uint32_t u = get(r);
            if ((uint64_t)u > 2u * (uint64_t)v[3] && !r->short_) return PS_STATE_ERR_FORMAT;
            if (write) pl->upto[i] = u;
        }
        get_u32s(r, pl->hist, (pl->hmask + 1u) * pl->hrow, write);
        if (pl->rw) for (uint32_t i = 0; i < PS_PLAST_RW_CAP; i++) {
            uint32_t st = get(r), rv = get(r);
            if (write) { pl->rw[i].step = st; pl->rw[i].r = (int32_t)rv; }
        }
        if (pl->ptab) get_u16s(r, pl->ptab, PS_PLAST_POW_N, write);
    }
    return r->short_ ? PS_STATE_ERR_SHORT : PS_STATE_OK;
}
#endif

/* ---- a node ---- */
static unsigned node_nplast(const ps_exp_local_t *local) {
#if PS_NET_PLASTIC
    return local->nplast;
#else
    (void)local; return 0;
#endif
}

void ps_state_save_node(ps_net_t *net, ps_exp_local_t *local, uint32_t now, ps_state_out_t *out) {
    ps_net_settle(net);                     /* (held synapses, into the rings: the same values) */
    put(out, PS_STATE_MAGIC);
    put(out, PS_STATE_VERSION);
    put(out, (uint32_t)net->here.x | (uint32_t)net->here.y << 8);
    put(out, now);
    put(out, (uint32_t)net->npops | (uint32_t)node_nplast(local) << 8 | (net->silenced ? 1u << 16 : 0u));
    put(out, net->spikes_in); put(out, net->spikes_unmatched); put(out, net->spikes_out);
    put(out, net->last_step_spikes); put(out, net->spikes_late); put(out, net->spikes_early);
    for (unsigned i = 0; i < net->npops; i++) save_pop(out, net->pops[i], now);
#if PS_NET_PLASTIC
    for (unsigned k = 0; k < local->nplast; k++) save_plast(out, &local->plast[k], local->plast_ordinal[k], now);
#endif
}

static ps_state_status_t load_node(rd_t *r, ps_net_t *net, ps_exp_local_t *local, uint32_t now, bool write) {
    if (get(r) != PS_STATE_MAGIC || get(r) != PS_STATE_VERSION) return r->short_ ? PS_STATE_ERR_SHORT : PS_STATE_ERR_FORMAT;
    uint32_t here = get(r), at = get(r), counts = get(r);
    if (r->short_) return PS_STATE_ERR_SHORT;
    if (here != ((uint32_t)net->here.x | (uint32_t)net->here.y << 8) || at != now) return PS_STATE_ERR_NODE;
    if ((counts & 0xFFu) != net->npops || ((counts >> 8) & 0xFFu) != node_nplast(local) || (counts >> 17)) return PS_STATE_ERR_SHAPE;
    if (write) net->silenced = (counts >> 16) & 1u;
    uint32_t c[6];
    for (unsigned i = 0; i < 6; i++) c[i] = get(r);
    if (write) {
        net->spikes_in = c[0]; net->spikes_unmatched = c[1]; net->spikes_out = c[2];
        net->last_step_spikes = c[3]; net->spikes_late = c[4]; net->spikes_early = c[5];
    }
    for (unsigned i = 0; i < net->npops; i++) {
        ps_state_status_t st = load_pop(r, net->pops[i], now, write);
        if (st != PS_STATE_OK) return st;
    }
#if PS_NET_PLASTIC
    for (unsigned k = 0; k < local->nplast; k++) {
        ps_state_status_t st = load_plast(r, &local->plast[k], local->plast_ordinal[k], now, write);
        if (st != PS_STATE_OK) return st;
    }
#endif
    return r->short_ ? PS_STATE_ERR_SHORT : PS_STATE_OK;
}

ps_state_status_t ps_state_check_node(ps_net_t *net, ps_exp_local_t *local, uint32_t now,
                                      const uint32_t *w, uint32_t n, uint32_t *used) {
    rd_t r = { w, n, 0, false };
    ps_state_status_t st = load_node(&r, net, local, now, false);
    if (used) *used = r.at;
    return st;
}

ps_state_status_t ps_state_restore_node(ps_net_t *net, ps_exp_local_t *local, uint32_t now,
                                        const uint32_t *w, uint32_t n, uint32_t *used) {
    rd_t r = { w, n, 0, false };
    ps_state_status_t st = load_node(&r, net, local, now, false);     /* every size checked, nothing written */
    if (st != PS_STATE_OK) return st;
    ps_net_settle(net);                     /* (a stepped net's held synapses: gone with the rest) */
    rd_t r2 = { w, n, 0, false };
    st = load_node(&r2, net, local, now, true);
#if PS_NET_GROUPED
    net->held = NULL;                       /* (holding is off: the caller holds again, ps_net_hold, if it will) */
#endif
    if (used) *used = r2.at;
    return st;
}

/* ---- a world ---- */
#include <stddef.h>
#define WORLD_WORDS ((uint32_t)((sizeof(ps_world_t) + 3u) / 4u))
#define BLOB_AT     ((uint32_t)offsetof(ps_world_t, blob))
#define BLOB_END    (BLOB_AT + (uint32_t)sizeof(((ps_world_t *)0)->blob))

void ps_state_save_world(const ps_world_t *wd, ps_state_out_t *out) {
    const uint8_t *b = (const uint8_t *)wd;
    put(out, PS_STATE_WORLD);
    put(out, (uint32_t)sizeof(ps_world_t));
    for (uint32_t i = 0; i < WORLD_WORDS; i++) {          /* its bytes, but for the experiment pointer (0s) */
        uint32_t v = 0;
        for (uint32_t k = 0; k < 4; k++) {
            uint32_t at = 4 * i + k;
            if (at < sizeof(ps_world_t) && (at < BLOB_AT || at >= BLOB_END)) v |= (uint32_t)b[at] << (8 * k);
        }
        put(out, v);
    }
}

ps_state_status_t ps_state_restore_world(ps_world_t *wd, const uint32_t *w, uint32_t n, uint32_t *used) {
    if (n < 2 + WORLD_WORDS) return PS_STATE_ERR_SHORT;
    if (w[0] != PS_STATE_WORLD || w[1] != (uint32_t)sizeof(ps_world_t)) return PS_STATE_ERR_FORMAT;
    /* what the experiment fixes must be the destination's (it was built from the same one): its kind, its outputs,
     * its latencies, its seeds; then nothing read from the saved bytes can index past what the world holds */
    static const struct { uint32_t at, size; } fixed[] = {
        { (uint32_t)offsetof(ps_world_t, type), (uint32_t)sizeof(((ps_world_t *)0)->type) },
        { (uint32_t)offsetof(ps_world_t, lat_in), (uint32_t)sizeof(((ps_world_t *)0)->lat_in) },
        { (uint32_t)offsetof(ps_world_t, lat_out), (uint32_t)sizeof(((ps_world_t *)0)->lat_out) },
        { (uint32_t)offsetof(ps_world_t, nout), (uint32_t)sizeof(((ps_world_t *)0)->nout) },
        { (uint32_t)offsetof(ps_world_t, out), (uint32_t)sizeof(((ps_world_t *)0)->out) },
        { (uint32_t)offsetof(ps_world_t, seed), (uint32_t)sizeof(((ps_world_t *)0)->seed) },
        { (uint32_t)offsetof(ps_world_t, enc_seed), (uint32_t)sizeof(((ps_world_t *)0)->enc_seed) },
        { (uint32_t)offsetof(ps_world_t, episodes), (uint32_t)sizeof(((ps_world_t *)0)->episodes) },
        { (uint32_t)offsetof(ps_world_t, p), 3u * (uint32_t)sizeof(uint32_t) },   /* (a scripted world's header) */
    };
    const uint8_t *have = (const uint8_t *)wd;
    for (unsigned f = 0; f < sizeof fixed / sizeof fixed[0]; f++)
        for (uint32_t at = fixed[f].at; at < fixed[f].at + fixed[f].size; at++)
            if ((uint8_t)(w[2 + at / 4] >> (8 * (at % 4))) != have[at]) return PS_STATE_ERR_SHAPE;
    /* the kind's own numbers too: all of them, but for a scripted world where its code is (p[3]), which is this
     * experiment's (laid out, perhaps, otherwise than the one it was saved from) */
    for (uint32_t at = (uint32_t)offsetof(ps_world_t, p) + 3u * 4u; at < (uint32_t)offsetof(ps_world_t, p) + (uint32_t)sizeof(wd->p); at++) {
        if (wd->type == PS_WORLD_SCRIPT && at < (uint32_t)offsetof(ps_world_t, p) + 4u * 4u) continue;
        if ((uint8_t)(w[2 + at / 4] >> (8 * (at % 4))) != have[at]) return PS_STATE_ERR_SHAPE;
    }
    const uint32_t code_at = wd->p[3];                 /* (a scripted world: where its code is in this experiment, which
                                                         * may be laid out otherwise than the one it was saved from) */
    uint8_t *b = (uint8_t *)wd;
    for (uint32_t at = 0; at < sizeof(ps_world_t); at++)
        if (at < BLOB_AT || at >= BLOB_END) b[at] = (uint8_t)(w[2 + at / 4] >> (8 * (at % 4)));
    if (wd->type == PS_WORLD_SCRIPT) wd->p[3] = code_at;
    if (used) *used = 2 + WORLD_WORDS;
    return PS_STATE_OK;
}
