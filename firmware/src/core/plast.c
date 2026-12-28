/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include <string.h>
#include "picospinn/plast.h"
#include "picospinn/net.h"
#include "picospinn/cold.h"

/* Rewiring's store and the dense reader kept small and out of line: the tile runs from a RAM that is nearly full. */
#if defined(__GNUC__) && !defined(__clang__)
#define PS_NOINLINE __attribute__((noinline, optimize("Os")))
#elif defined(__GNUC__)
#define PS_NOINLINE __attribute__((noinline))
#else
#define PS_NOINLINE
#endif

/* hot: the ring, then x and y. syn: g, then (rounded up to a word) e and te. With syn = 0 everything is in
 * hot, in the order ring, g, x, y, e, te: one block, as PS_PLAST_BYTES_R counts it. */
PS_COLD static bool init(ps_plast_t *pl, uint16_t src_n, uint16_t tgt_n, uint16_t slots, bool dense, bool reward,
                 void *hot, uint32_t hot_bytes, void *syn, uint32_t syn_bytes) {
    memset(pl, 0, sizeof *pl);
    if (src_n == 0 || src_n > PS_PLAST_MAX_SRC || tgt_n == 0 || tgt_n > PS_PLAST_MAX_TGT ||
        slots == 0 || slots > PS_DELAY_SLOTS || (slots & (slots - 1u)) ||
        PS_PLAST_NSYN(src_n, tgt_n, dense) > PS_PLAST_MAX_SYN || !hot || ((uintptr_t)hot & 3u) || ((uintptr_t)syn & 3u))
        return false;
    if (syn ? (hot_bytes < 4u * PS_PLAST_HOT_WORDS(src_n, tgt_n, slots) || syn_bytes < 4u * PS_PLAST_SYN_WORDS(src_n, tgt_n, dense, reward))
            : hot_bytes < PS_PLAST_BYTES_R(src_n, tgt_n, slots, dense, reward))
        return false;
    pl->src_n = src_n;
    pl->tgt_n = tgt_n;
    pl->slots = slots;
    pl->row = (uint16_t)((src_n + 31u) / 32u);
    pl->dense = dense;
    pl->nsyn = PS_PLAST_NSYN(src_n, tgt_n, dense);
    pl->until = PS_PLAST_NEVER;
    pl->ring = hot;
    uint16_t *after_ring = (uint16_t *)(pl->ring + (uint32_t)slots * pl->row);
    if (syn) {
        pl->g = syn;
        pl->x = after_ring;
        if (reward) pl->e = (int16_t *)((uint32_t *)syn + (pl->nsyn + 1u) / 2u);
    } else {
        pl->g = after_ring;
        pl->x = pl->g + pl->nsyn;
        if (reward) pl->e = (int16_t *)(pl->ring + PS_PLAST_WORDS(src_n, tgt_n, slots, dense));   /* after the 16-bit arrays, rounded up to a word */
    }
    pl->y = pl->x + src_n;
    if (reward) { pl->te = (uint16_t *)(pl->e + pl->nsyn); pl->flags = PS_PLAST_REWARD; }
    for (uint32_t k = 0; k < pl->nsyn; k++) pl->g[k] = (uint16_t)PS_PLAST_G1;
    ps_plast_clear(pl);
    return true;
}

PS_COLD bool ps_plast_init(ps_plast_t *pl, uint16_t src_n, uint16_t tgt_n, uint16_t slots, bool dense, void *mem, uint32_t bytes) {
    return init(pl, src_n, tgt_n, slots, dense, false, mem, bytes, 0, 0);
}

PS_COLD bool ps_plast_init_reward(ps_plast_t *pl, uint16_t src_n, uint16_t tgt_n, uint16_t slots, bool dense, void *mem, uint32_t bytes) {
    return init(pl, src_n, tgt_n, slots, dense, true, mem, bytes, 0, 0);
}

PS_COLD bool ps_plast_init_split(ps_plast_t *pl, uint16_t src_n, uint16_t tgt_n, uint16_t slots, bool dense, bool reward,
                         void *hot, uint32_t hot_bytes, void *syn, uint32_t syn_bytes) {
    return syn ? init(pl, src_n, tgt_n, slots, dense, reward, hot, hot_bytes, syn, syn_bytes) : false;
}

PS_COLD bool ps_plast_init_lazy(ps_plast_t *pl, uint16_t src_n, uint16_t tgt_n, uint16_t slots, bool reward,
                        void *hot, uint32_t hot_bytes, void *syn, uint32_t syn_bytes) {
    memset(pl, 0, sizeof *pl);
    if (src_n == 0 || src_n > PS_PLAST_MAX_SRC || tgt_n == 0 || tgt_n > PS_PLAST_MAX_TGT) return false;
    uint32_t hot_words = ps_plast_lazy_hot_words(src_n, tgt_n, slots, reward), syn_words = PS_PLAST_SYN_WORDS(src_n, tgt_n, true, reward);
    if (!hot || hot_bytes < 4u * (hot_words + (syn ? 0u : syn_words)) || (syn && syn_bytes < 4u * syn_words)) return false;
    uint32_t *at = syn ? syn : (uint32_t *)hot + hot_words;
    if (!init(pl, src_n, tgt_n, slots, true, reward, hot, 4u * PS_PLAST_HOT_WORDS(src_n, tgt_n, slots), at, 4u * syn_words)) return false;
    pl->lazy = true;
    pl->upto = pl->ring + PS_PLAST_HOT_WORDS(src_n, tgt_n, slots);
    pl->hist = pl->upto + src_n;
    pl->hmask = ps_plast_hist_steps(src_n) - 1u;
    pl->hrow = (uint16_t)((tgt_n + 31u) / 32u);
    if (reward) {
        pl->rw = (ps_plast_reward_t *)(pl->hist + (pl->hmask + 1u) * pl->hrow);
        pl->ptab = (uint16_t *)(pl->rw + PS_PLAST_RW_CAP);
    }
    ps_plast_clear(pl);
    return true;
}

/* Rewiring's store. hot: the ring, x and y; how many each target holds; the bit for each pair. syn: each slot's
 * source, g, then (reward) e and te. */
PS_COLD bool ps_plast_init_rewire(ps_plast_t *pl, uint16_t src_n, uint16_t tgt_n, uint16_t slots, bool reward, uint16_t rw_k,
                                  void *hot, uint32_t hot_bytes, void *syn, uint32_t syn_bytes) {
    memset(pl, 0, sizeof *pl);
    const uint32_t cap = ps_plast_rw_cap(src_n, rw_k);
    if (src_n == 0 || src_n > PS_PLAST_MAX_SRC || tgt_n == 0 || tgt_n > PS_PLAST_MAX_TGT ||
        slots == 0 || slots > PS_DELAY_SLOTS || (slots & (slots - 1u)) || rw_k == 0 ||
        (uint32_t)tgt_n * cap > PS_PLAST_MAX_SYN || !hot || ((uintptr_t)hot & 3u) || ((uintptr_t)syn & 3u))
        return false;
    const uint32_t hw = ps_plast_rw_hot_words(src_n, tgt_n, slots), sw = ps_plast_rw_syn_words(tgt_n, cap, reward);
    if (syn ? (hot_bytes < 4u * hw || syn_bytes < 4u * sw) : hot_bytes < 4u * (hw + sw)) return false;
    if (!syn) syn = (uint32_t *)hot + hw;
    pl->src_n = src_n;
    pl->tgt_n = tgt_n;
    pl->slots = slots;
    pl->row = (uint16_t)((src_n + 31u) / 32u);
    pl->dense = true;
    pl->nsyn = (uint32_t)src_n * tgt_n;                    /* outside, it is all-to-all as before */
    pl->until = PS_PLAST_NEVER;
    pl->ring = hot;
    pl->x = (uint16_t *)(pl->ring + (uint32_t)slots * pl->row);
    pl->y = pl->x + src_n;
    pl->rs_cap = (uint16_t)cap;
    pl->g = (uint16_t *)syn + (uint32_t)tgt_n * cap;       /* after each slot's source */
    pl->flags = PS_PLAST_REWIRE;
    if (reward) {
        pl->e = (int16_t *)(pl->g + (uint32_t)tgt_n * cap);
        pl->te = (uint16_t *)(pl->e + (uint32_t)tgt_n * cap);
        pl->flags |= PS_PLAST_REWARD;
    }
    pl->rw_k = rw_k;
    memset(ps_plast_rw_n(pl), 0, tgt_n * sizeof(uint16_t));
    memset(pl->g, 0xFF, (size_t)tgt_n * cap * sizeof(uint16_t));      /* (PS_PLAST_ABSENT: every slot empty) */
    memset(ps_plast_rw_bits(pl), 0, (size_t)src_n * ((tgt_n + 31u) / 32u) * sizeof(uint32_t));
    ps_plast_clear(pl);
    return true;
}

void ps_plast_add_reward(ps_plast_t *pl, int32_t r) {
    int32_t sum;
    if (__builtin_add_overflow(pl->reward, r, &sum)) sum = r > 0 ? INT32_MAX : INT32_MIN;
    pl->reward = sum;
}

PS_COLD void ps_plast_sparse(ps_plast_t *pl, uint32_t seed, uint32_t threshold) {
    if (!pl->dense || pl->rs_cap) return;
    for (uint16_t i = 0; i < pl->src_n; i++)
        for (uint16_t j = 0; j < pl->tgt_n; j++)
            if (ps_hash3(seed, i, j) >= threshold) pl->g[(uint32_t)i * pl->tgt_n + j] = (uint16_t)PS_PLAST_ABSENT;
}

PS_COLD void ps_plast_fill(ps_plast_t *pl, uint16_t g) {
    if (g > PS_PLAST_G1) g = (uint16_t)PS_PLAST_G1;
    if (pl->rs_cap) {                                      /* rewiring's store: the slots held */
        for (uint32_t j = 0; j < pl->tgt_n; j++)
            for (uint32_t p = 0, n = ps_plast_rw_n(pl)[j]; p < n; p++) pl->g[j * pl->rs_cap + p] = g;
        return;
    }
    for (uint32_t k = 0; k < pl->nsyn; k++) if (pl->g[k] != PS_PLAST_ABSENT) pl->g[k] = g;
}

PS_COLD void ps_plast_clear(ps_plast_t *pl) {
    if (!pl->src_n) return;
    memset(pl->ring, 0, (size_t)pl->slots * pl->row * sizeof *pl->ring);
    memset(pl->x, 0, pl->src_n * sizeof *pl->x);
    memset(pl->y, 0, pl->tgt_n * sizeof *pl->y);
    if (pl->e) {
        const uint32_t n = pl->rs_cap ? (uint32_t)pl->tgt_n * pl->rs_cap : pl->nsyn;      /* (rewiring's store: by slot) */
        memset(pl->e, 0, n * sizeof *pl->e); memset(pl->te, 0, n * sizeof *pl->te);
    }
    pl->reward = 0;
    pl->learning = false;
    pl->lost = 0;
    pl->k = pl->nlearn = 0;
    pl->rn = 0;
    if (pl->lazy) {
        memset(pl->upto, 0, pl->src_n * sizeof *pl->upto);
        memset(pl->hist, 0, (size_t)(pl->hmask + 1u) * pl->hrow * sizeof *pl->hist);
    }
}

/* ---------------------------------------------------------------- rewiring's store */


static inline uint32_t rs_words(const ps_plast_t *pl) { return ((uint32_t)pl->tgt_n + 31u) >> 5; }   /* a source's row of bits */
static inline bool rs_held(const ps_plast_t *pl, uint32_t i, uint32_t j) {
    return (ps_plast_rw_bits(pl)[i * rs_words(pl) + (j >> 5)] >> (j & 31u)) & 1u;
}
/* Where i is among j's slots, or would go: the first slot whose source is not below i. */
static inline uint32_t rs_find(const ps_plast_t *pl, uint32_t i, uint32_t j) {
    const uint16_t *src = ps_plast_rw_src(pl) + j * pl->rs_cap;
    uint32_t lo = 0, hi = ps_plast_rw_n(pl)[j];
    while (lo < hi) {
        const uint32_t mid = (lo + hi) >> 1;
        if (src[mid] < i) lo = mid + 1u; else hi = mid;
    }
    return lo;
}
/* Slots p.. of target j's arrays (sources, g, and e and te) moved by one: down over slot p - 1 (by < 0) or up
 * to free slot p (by > 0). */
static void rs_shift(ps_plast_t *pl, uint32_t j, uint32_t p, int by) {
    const uint32_t base = j * pl->rs_cap, n = ps_plast_rw_n(pl)[j] - p;
    uint16_t *arr[4] = { ps_plast_rw_src(pl), pl->g, (uint16_t *)pl->e, pl->te };
    for (unsigned a = 0; a < (pl->e ? 4u : 2u); a++) memmove(arr[a] + base + p + by, arr[a] + base + p, n * sizeof(uint16_t));
}
/* Take away j's synapse in slot p (its eligibility with it). The slot left empty at the end holds no synapse and
 * no eligibility, as every slot beyond a target's count does (so a reward may go over every slot). */
static PS_NOINLINE void rs_remove(ps_plast_t *pl, uint32_t j, uint32_t p) {
    const uint32_t i = ps_plast_rw_src(pl)[j * pl->rs_cap + p];
    ps_plast_rw_bits(pl)[i * rs_words(pl) + (j >> 5)] &= ~(1u << (j & 31u));
    rs_shift(pl, j, p + 1u, -1);
    const uint32_t last = j * pl->rs_cap + --ps_plast_rw_n(pl)[j];
    pl->g[last] = (uint16_t)PS_PLAST_ABSENT;
    if (pl->e) pl->e[last] = 0;
}
/* Make i -> j at g in slot p (where rs_find puts it), with no eligibility. j must have room. */
static PS_NOINLINE void rs_insert(ps_plast_t *pl, uint32_t i, uint32_t j, uint32_t p, uint16_t g) {
    const uint32_t at = j * pl->rs_cap + p;
    rs_shift(pl, j, p, 1);
    ps_plast_rw_src(pl)[at] = (uint16_t)i;
    pl->g[at] = g;
    if (pl->e) { pl->e[at] = 0; pl->te[at] = 0; }
    ps_plast_rw_bits(pl)[i * rs_words(pl) + (j >> 5)] |= 1u << (j & 31u);
    ps_plast_rw_n(pl)[j]++;
}

PS_COLD bool ps_plast_rw_put(ps_plast_t *pl, uint16_t i, uint16_t j, uint16_t g) {
    if (i >= pl->src_n || j >= pl->tgt_n) return false;
    if (g != PS_PLAST_ABSENT && g > PS_PLAST_G1) g = (uint16_t)PS_PLAST_G1;
    if (!pl->rs_cap) {                                       /* the dense store: the same rule, at most rw_k onto a target */
        uint16_t *const s = &pl->g[(uint32_t)i * pl->tgt_n + j];
        if (g != PS_PLAST_ABSENT && *s == PS_PLAST_ABSENT) {
            uint32_t held = 0;
            for (uint32_t q = 0; q < pl->src_n; q++) held += pl->g[q * pl->tgt_n + j] != PS_PLAST_ABSENT;
            if (held >= ps_plast_rw_cap(pl->src_n, pl->rw_k)) return false;
        }
        *s = g;
        return true;
    }
    const uint32_t p = rs_find(pl, i, j);
    if (rs_held(pl, i, j)) {
        if (g == PS_PLAST_ABSENT) rs_remove(pl, j, p); else pl->g[j * pl->rs_cap + p] = g;
        return true;
    }
    if (g == PS_PLAST_ABSENT) return true;
    if (ps_plast_rw_n(pl)[j] >= pl->rs_cap) return false;
    rs_insert(pl, i, j, p, g);
    return true;
}

static inline uint16_t *syn(const ps_plast_t *pl, uint16_t i, uint16_t j) {
    if (i >= pl->src_n || j >= pl->tgt_n) return 0;
    if (pl->rs_cap) return rs_held(pl, i, j) ? &pl->g[(uint32_t)j * pl->rs_cap + rs_find(pl, i, j)] : 0;
    if (pl->dense) return &pl->g[(uint32_t)i * pl->tgt_n + j];
    return (i == j) ? &pl->g[i] : 0;
}

PS_COLD void ps_plast_set(ps_plast_t *pl, uint16_t i, uint16_t j, uint16_t g) {
    uint16_t *s = syn(pl, i, j);
    if (s && *s != PS_PLAST_ABSENT) *s = (g > PS_PLAST_G1) ? (uint16_t)PS_PLAST_G1 : g;
}

void ps_plast_pre(ps_plast_t *pl, uint32_t due, uint16_t i) {
    if (i >= pl->src_n) return;
    uint32_t *w = &pl->ring[(due & (pl->slots - 1u)) * (uint32_t)pl->row + (i >> 5)], bit = 1u << (i & 31u);
    if (*w & bit) pl->lost++;
    *w |= bit;
}

static inline uint16_t raised(const ps_plast_t *pl, uint16_t trace) {
    if (!(pl->flags & PS_PLAST_ALL)) return (uint16_t)PS_PLAST_ONE;
    uint32_t r = (uint32_t)trace + PS_PLAST_ONE;
    return (uint16_t)(r > 0xFFFFu ? 0xFFFFu : r);
}

/* ---------------------------------------------------------------- eligibilities */

/* d_e to the powers 1, 2, 4, ...: each the square of the one before, rounded down. */
PS_COLD void ps_plast_prepare(ps_plast_t *pl) {
    if (!pl->e) return;
    uint32_t d = pl->d_e;
    for (unsigned k = 0; k < 16; k++) { pl->dpow[k] = (uint16_t)d; d = (d * d) >> 16; }
    pl->dpow_of = pl->d_e;
    pl->pow_n = 0; pl->pow_f = 65536u;
    if (pl->ptab)
        for (uint32_t n = 1; n < PS_PLAST_POW_N; n++) {
            uint32_t f = 65536u, m = n;
            for (const uint16_t *q = pl->dpow; m && f; m >>= 1, q++) if (m & 1u) f = (f * *q) >> 16;
            pl->ptab[n] = (uint16_t)f;
        }
}

/* What an eligibility set to e is worth n steps (0..65535) later: e times d_e to the power n, the power
 * built from the table above with every product rounded down; nothing from PS_PLAST_E_GONE steps on. */
static inline int32_t worth(ps_plast_t *pl, int32_t e, uint32_t n) {
    if (!e || n >= PS_PLAST_E_GONE) return 0;
    uint32_t f = pl->pow_f;
    if (n < PS_PLAST_POW_N && pl->ptab) f = n ? pl->ptab[n] : 65536u;        /* the same numbers, worked out once */
    else if (n != pl->pow_n) {                                  /* neighbours in a row were mostly set on the same step: remember the last power */
        pl->pow_n = n;
        f = 65536u;
        for (const uint16_t *d = pl->dpow; n && f; n >>= 1, d++) if (n & 1u) f = (f * *d) >> 16;
        pl->pow_f = f;
    }
    int32_t m = (int32_t)(((uint32_t)(e < 0 ? -e : e) * f) >> 16);
    return e < 0 ? -m : m;
}

/* A pairing at learning step `step` changes synapse k's eligibility by dg, up or down: what it is worth
 * now, plus the change, kept within a whole weight either way. No change, nothing done. */
static inline void e_change(ps_plast_t *pl, uint32_t k, uint32_t dg, bool up, uint32_t step) {
    if (!dg) return;
    int32_t d = dg > 65535u ? 65535 : (int32_t)dg;
    int32_t e = worth(pl, pl->e[k], (uint16_t)(step - pl->te[k])) + (up ? d : -d);
    pl->e[k] = (int16_t)(e > 32767 ? 32767 : e < -32767 ? -32767 : e);
    pl->te[k] = (uint16_t)step;
}

/* A reward r (Q16.16) at the start of learning step `step`: synapse k moves by what its eligibility was
 * worth at the end of the step before, times r. */
static inline void e_reward(ps_plast_t *pl, uint32_t k, int32_t r, uint32_t step) {
    uint32_t g = pl->g[k];
    if (g == PS_PLAST_ABSENT || !pl->e[k]) return;
    int64_t n = (int64_t)g + (((int64_t)worth(pl, pl->e[k], (uint16_t)(step - pl->te[k] - 1u)) * r) >> 16);
    pl->g[k] = (uint16_t)(n < 0 ? 0 : n > (int64_t)PS_PLAST_G1 ? (int64_t)PS_PLAST_G1 : n);
}

/* An eligibility too old to be worth anything is forgotten, so that its 16-bit step can never be mistaken
 * for a recent one. Every synapse must come by here at least every PS_PLAST_FORGET_SPAN (16384) steps. */
static inline void e_forget(ps_plast_t *pl, uint32_t k, uint32_t step) {
    if (pl->e[k] && (uint16_t)(step - pl->te[k]) >= PS_PLAST_E_GONE) pl->e[k] = 0;
}

/* A change dg (up or down) for a synapse at the step in progress: into its weight, or with PS_PLAST_REWARD
 * into its eligibility. */
static inline void change(ps_plast_t *pl, uint16_t *s, uint32_t dg, bool up) {
    if (pl->e) { e_change(pl, (uint32_t)(s - pl->g), dg, up, pl->k); return; }
    uint32_t g = *s;
    if (up) { g += dg; *s = (uint16_t)(g > PS_PLAST_G1 ? PS_PLAST_G1 : g); }
    else *s = (uint16_t)(g > dg ? g - dg : 0u);
}

/* ---------------------------------------------------------------- lazy rows */

/* How far row i is current, in half steps. 2c: every target spike of the learning steps before c has been
 * applied, and every reward of the steps before c; x[i] is the source's trace as step c finds it (after
 * that step's fading). 2c + 1: the reward of step c as well, if there was one: what the arrivals of
 * step c must find. Without reward the two are the same thing.
 *
 * This brings the row to `to`. For each step missed: the reward of that step, then the targets that fired
 * on it strengthen their synapse by the trace as it was, then the trace fades. */
static void row_upto_plain(ps_plast_t *pl, uint16_t i, uint32_t to) {
    uint32_t c = pl->upto[i] >> 1;
    const uint32_t end = to >> 1;
    uint16_t *const row = &pl->g[(uint32_t)i * pl->tgt_n];
    const uint32_t *const hist = pl->hist;
    const uint32_t hmask = pl->hmask, hrow = pl->hrow, fade = pl->d_plus, a_plus = pl->a_plus;
    const bool soft = (pl->flags & PS_PLAST_SOFT) != 0;
    uint32_t x = pl->x[i];
    /* most steps no target fired: get past those with as little as possible */
#define ROW_STRENGTHEN(bits, base) do { \
        const uint32_t dg0 = (a_plus * x) >> 12; \
        uint32_t b_ = dg0 ? (bits) : 0u; \
        while (b_) { \
            uint16_t *s = &row[(base) + (unsigned)__builtin_ctz(b_)]; \
            b_ &= b_ - 1u; \
            uint32_t g = *s; \
            if (g == PS_PLAST_ABSENT) continue; \
            g += soft ? (uint32_t)(((uint64_t)dg0 * (PS_PLAST_G1 - g)) >> 15) : dg0; \
            *s = (uint16_t)(g > PS_PLAST_G1 ? PS_PLAST_G1 : g); \
        } } while (0)
    if (hrow == 1u) {                                      /* up to 32 targets: one word a step */
        for (; c < end && x; c++) {
            uint32_t bits = hist[c & hmask];
            if (bits) ROW_STRENGTHEN(bits, 0u);
            x = (x * fade) >> 16;
        }
    } else {
        for (; c < end && x; c++) {
            const uint32_t *h = &hist[(c & hmask) * hrow];
            for (uint32_t w = 0; w < hrow; w++) if (h[w]) ROW_STRENGTHEN(h[w], 32u * w);
            x = (x * fade) >> 16;
        }
    }
#undef ROW_STRENGTHEN
    pl->x[i] = (uint16_t)x;                                /* 0 from here on: nothing more can change the row */
    pl->upto[i] = to;
}

static void row_upto_reward(ps_plast_t *pl, uint16_t i, uint32_t to) {
    const uint32_t at = pl->upto[i];
    const uint32_t first = (uint32_t)i * pl->tgt_n, end = to >> 1;
    uint16_t *const row = &pl->g[first];
    const uint32_t *const hist = pl->hist;
    const uint32_t hmask = pl->hmask, hrow = pl->hrow, fade = pl->d_plus, a_plus = pl->a_plus, n = pl->tgt_n;
    const bool soft = (pl->flags & PS_PLAST_SOFT) != 0;
    uint32_t x = pl->x[i], c = at >> 1;

    /* with reward: the spikes change eligibilities, the rewards change weights */
    bool rewarded = (at & 1u) != 0;                        /* the reward of step c is in */
    unsigned ri = 0;
    while (ri < pl->rn && pl->rw[ri].step < c + (rewarded ? 1u : 0u)) ri++;
    for (;;) {
        if (!rewarded) {
            if (c == end && !(to & 1u)) break;
            if (ri < pl->rn && pl->rw[ri].step == c) {
                for (uint32_t j = 0; j < n; j++) e_reward(pl, first + j, pl->rw[ri].r, c);
                ri++;
            }
            rewarded = true;
        }
        if (c == end) break;
        if (x) {
            const uint32_t *h = &hist[(c & hmask) * hrow];
            const uint32_t dg0 = (a_plus * x) >> 12;
            for (uint32_t w = 0; dg0 && w < hrow; w++) {
                uint32_t bits = h[w];
                while (bits) {
                    uint32_t j = 32u * w + (unsigned)__builtin_ctz(bits);
                    bits &= bits - 1u;
                    uint32_t g = row[j];
                    if (g == PS_PLAST_ABSENT) continue;
                    e_change(pl, first + j, soft ? (uint32_t)(((uint64_t)dg0 * (PS_PLAST_G1 - g)) >> 15) : dg0, true, c);
                }
            }
            x = (x * fade) >> 16;
        }
        c++; rewarded = false;
        if (!x) {                                          /* no trace left: only rewards can matter; go to the next one */
            uint32_t next = (ri < pl->rn && pl->rw[ri].step < end) ? pl->rw[ri].step : end;
            if (next > c) c = next;
        }
    }
    pl->x[i] = (uint16_t)x;
    pl->upto[i] = to;
}

static inline void row_upto(ps_plast_t *pl, uint16_t i, uint32_t to) {
    if (pl->upto[i] >= to) return;
    if (pl->e) row_upto_reward(pl, i, to); else row_upto_plain(pl, i, to);
}

/* Row i as the arrivals of learning step k must find it; or, between steps and once learning is over, with
 * everything that has happened in it. */
static inline void row_for_step(ps_plast_t *pl, uint16_t i) { row_upto(pl, i, 2u * pl->k + 1u); }
static inline void row_now(ps_plast_t *pl, uint16_t i) { row_upto(pl, i, 2u * pl->nlearn); }

void ps_plast_sync(ps_plast_t *pl) {
    if (!pl->lazy) return;
    for (uint16_t i = 0; i < pl->src_n; i++) row_now(pl, i);
}

PS_NOINLINE size_t ps_plast_read(ps_plast_t *pl, uint32_t first, uint16_t *out, size_t n) {
    if (first >= pl->nsyn) return 0;
    if (n > pl->nsyn - first) n = pl->nsyn - first;
    if (!n) return 0;
    if (pl->rs_cap) {                                      /* rewiring's store: each pair's bit (in the hot block), and
                                                            * where it is set the synapse's slot; 32 bits at a time */
        const uint32_t tn = pl->tgt_n, words = rs_words(pl), cap = pl->rs_cap;
        const uint32_t *const bits = ps_plast_rw_bits(pl);
        const uint16_t *const src = ps_plast_rw_src(pl), *const held = ps_plast_rw_n(pl);
        uint32_t i = first / tn, j = first % tn;
        for (size_t k = 0; k < n;) {
            uint32_t run = 32u - (j & 31u), w = bits[i * words + (j >> 5)] >> (j & 31u);
            if (run > tn - j) run = tn - j;
            if (run > n - k) run = (uint32_t)(n - k);
            for (uint32_t q = 0; q < run; q++, w >>= 1) {
                uint16_t v = (uint16_t)PS_PLAST_ABSENT;
                if (w & 1u) {                              /* held: find i among j + q's sources */
                    const uint32_t jj = j + q;
                    const uint16_t *s = src + jj * cap;
                    uint32_t lo = 0, hi = held[jj];
                    while (lo < hi) { const uint32_t mid = (lo + hi) >> 1; if (s[mid] < i) lo = mid + 1u; else hi = mid; }
                    v = pl->g[jj * cap + lo];
                }
                out[k + q] = v;
            }
            k += run; j += run;
            if (j == tn) { j = 0; i++; }
        }
        return n;
    }
    if (pl->lazy) {                                        /* the rows it covers, brought up to date (as ps_plast_get does) */
        const uint32_t i1 = (first + (uint32_t)n - 1u) / pl->tgt_n;
        for (uint32_t i = first / pl->tgt_n; i <= i1; i++) (void)ps_plast_get(pl, (uint16_t)i, 0);
    }
    memcpy(out, pl->g + first, n * sizeof *out);
    return n;
}

uint16_t ps_plast_get(ps_plast_t *pl, uint16_t i, uint16_t j) {
    if (pl->lazy && i < pl->src_n) row_now(pl, i);
    const uint16_t *s = syn(pl, i, j);
    return s ? *s : (uint16_t)PS_PLAST_ABSENT;
}

/* Lazy rows: source i's spike is due. Each synapse of its row delivers its share, and is weakened by its
 * target's trace. (arrive's arithmetic, for a whole row, with the target's input row found once.) */
static void row_arrive(ps_plast_t *pl, ps_pop_t *target, ps_q16_t weight, uint32_t t, uint16_t i) {
    const uint32_t first = (uint32_t)i * pl->tgt_n;
    uint16_t *const row = &pl->g[first];
    ps_q16_t *const in = ps_pop_row(target, t);
    const uint16_t *const y = pl->y;
    const uint32_t n = pl->tgt_n, there = target->n, a_minus = pl->learning ? pl->a_minus : 0u;
    const bool soft = (pl->flags & PS_PLAST_SOFT) != 0, wait = pl->e != 0;
    /* (the sum below is the loop's own further down, and ps_pop_input's: the three must stay one) */
    if (!a_minus) {                                      /* nothing weakens (it does not learn, or only strengthens): deliver, no more */
        const ps_q16_t w_min = pl->w_min;
        const uint32_t m = n < there ? n : there;
        for (uint32_t j = 0; j < m; j++) {
            const uint32_t g = row[j];
            if (g == PS_PLAST_ABSENT) continue;
            const ps_q16_t w = w_min + (ps_q16_t)(((int64_t)g * weight) >> 15);
            ps_q16_t sum;
            if (__builtin_add_overflow(in[j], w, &sum)) sum = (w > 0) ? INT32_MAX : INT32_MIN;      /* as ps_pop_input: saturate */
            in[j] = sum;
        }
        return;
    }
    for (uint32_t j = 0; j < n; j++) {
        uint32_t g = row[j];
        if (g == PS_PLAST_ABSENT) continue;
        if (j < there) {
            ps_q16_t w = pl->w_min + (ps_q16_t)(((int64_t)g * weight) >> 15), sum;
            if (__builtin_add_overflow(in[j], w, &sum)) sum = (w > 0) ? INT32_MAX : INT32_MIN;      /* as ps_pop_input: saturate */
            in[j] = sum;
        }
        uint32_t dg = (a_minus * y[j]) >> 12;
        if (!dg) continue;
        if (soft) dg = (uint32_t)(((uint64_t)dg * g) >> 15);
        if (wait) e_change(pl, first + j, dg, false, pl->k);
        else row[j] = (uint16_t)(g > dg ? g - dg : 0u);
    }
}

/* Lazy rows: step t. */
static void step_lazy(ps_plast_t *pl, ps_pop_t *target, ps_q16_t weight, uint32_t t) {
    if (pl->learning) {
        const uint32_t k = pl->k = pl->nlearn++;
        if (pl->e) {
            while (pl->rn && pl->rw[0].step + pl->src_n <= k)          /* every row has had it */
                memmove(&pl->rw[0], &pl->rw[1], --pl->rn * sizeof *pl->rw);
            if (pl->reward) {
                if (pl->rn == PS_PLAST_RW_CAP) {           /* no room to keep it waiting: every row, now */
                    for (uint16_t i = 0; i < pl->src_n; i++) {
                        row_upto(pl, i, 2u * k);
                        for (uint32_t j = 0; j < pl->tgt_n; j++) e_reward(pl, (uint32_t)i * pl->tgt_n + j, pl->reward, k);
                        pl->upto[i] = 2u * k + 1u;
                    }
                    pl->rn = 0;
                } else {
                    pl->rw[pl->rn++] = (ps_plast_reward_t){ k, pl->reward };
                }
            }
        }
        const uint16_t old = (uint16_t)(k % pl->src_n);    /* the row longest left alone: no row waits more than src_n steps */
        row_for_step(pl, old);
        if (pl->e) for (uint32_t j = 0; j < pl->tgt_n; j++) e_forget(pl, (uint32_t)old * pl->tgt_n + j, k);
        memset(&pl->hist[(k & pl->hmask) * (uint32_t)pl->hrow], 0, pl->hrow * sizeof *pl->hist);   /* this step's own history, empty */
        for (uint16_t j = 0; j < pl->tgt_n; j++) pl->y[j] = (uint16_t)(((uint32_t)pl->y[j] * pl->d_minus) >> 16);
    }
    pl->reward = 0;
    uint32_t *due = &pl->ring[(t & (pl->slots - 1u)) * (uint32_t)pl->row];
    for (uint16_t k = 0; k < pl->row; k++) {
        uint32_t bits = due[k];
        if (!bits) continue;
        due[k] = 0;
        while (bits) {
            uint16_t i = (uint16_t)(32u * k + (unsigned)__builtin_ctz(bits));
            bits &= bits - 1u;
            if (pl->learning) row_for_step(pl, i); else row_now(pl, i);       /* its weights are about to be delivered */
            row_arrive(pl, target, weight, t, i);
            if (pl->learning) pl->x[i] = raised(pl, pl->x[i]);
        }
    }
}

/* ---------------------------------------------------------------- at once */

/* The synapse i -> j, whose source is due: deliver, and weaken by the target's trace. */
static inline void arrive(ps_plast_t *pl, ps_pop_t *target, ps_q16_t weight, uint32_t t, uint16_t *s, uint16_t j) {
    uint32_t g = *s;
    if (g == PS_PLAST_ABSENT) return;
    ps_pop_input(target, t, j, pl->w_min + (ps_q16_t)(((int64_t)g * weight) >> 15), 0);
    if (!pl->learning) return;
    uint32_t dg = ((uint32_t)pl->a_minus * pl->y[j]) >> 12;
    if (pl->flags & PS_PLAST_SOFT) dg = (uint32_t)(((uint64_t)dg * g) >> 15);
    change(pl, s, dg, false);
}

/* Scale target neuron j's inputs by one factor so that they add up to norm_total. */
static void normalise(ps_plast_t *pl, uint32_t j) {
    uint32_t sum = 0;
    uint16_t *s = pl->g + j;
    for (uint32_t i = 0; i < pl->src_n; i++) if (s[i * pl->tgt_n] != PS_PLAST_ABSENT) sum += s[i * pl->tgt_n];
    if (!sum || sum == pl->norm_total) return;
    uint64_t f = ((uint64_t)pl->norm_total << 16) / sum;          /* Q16.16; g * f stays inside 64 bits */
    if (f > 0xFFFFFFFFu) f = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < pl->src_n; i++) {
        uint16_t *g = &s[i * pl->tgt_n];
        if (*g == PS_PLAST_ABSENT) continue;
        uint64_t n = (*g * f) >> 16;
        *g = (uint16_t)(n > PS_PLAST_G1 ? PS_PLAST_G1 : n);
    }
}

/* ---------------------------------------------------------------- rewiring */

/* Rewiring's store: j's rs_cap sources with the smallest (hash, source), as the dense store chooses them. They
 * are gathered in that order in j's slots (a hash worked out again when compared, rather than kept), marked in
 * the bits, and then written back in source order from the bits, at g = 1 (as ps_plast_init leaves them). */
static PS_COLD void rewire_init_store(ps_plast_t *pl) {
    const uint32_t n = pl->src_n, cap = pl->rs_cap, seed = pl->rw_seed;
    memset(ps_plast_rw_bits(pl), 0, (size_t)n * rs_words(pl) * sizeof(uint32_t));
    for (uint32_t j = 0; j < pl->tgt_n; j++) {
        uint16_t *src = ps_plast_rw_src(pl) + j * cap;
        uint32_t have = 0, top = 0;                        /* top: the hash of src[have - 1], the largest kept */
        for (uint32_t i = 0; i < n; i++) {
            const uint32_t h = ps_hash3(seed, i, j);
            if (have == cap && (h > top || (h == top && i > src[have - 1u]))) continue;
            uint32_t lo = 0, hi = have;                    /* the first kept that comes after (h, i) */
            while (lo < hi) {
                const uint32_t mid = (lo + hi) >> 1, hm = ps_hash3(seed, src[mid], j);
                if (hm < h || (hm == h && src[mid] < i)) lo = mid + 1u; else hi = mid;
            }
            if (have < cap) have++;
            for (uint32_t q = have - 1u; q > lo; q--) src[q] = src[q - 1u];
            src[lo] = (uint16_t)i;
            top = ps_hash3(seed, src[have - 1u], j);
        }
        for (uint32_t q = 0; q < have; q++) ps_plast_rw_bits(pl)[(uint32_t)src[q] * rs_words(pl) + (j >> 5)] |= 1u << (j & 31u);
        uint32_t q = 0;
        for (uint32_t i = 0; i < n && q < have; i++)
            if (rs_held(pl, i, j)) { src[q] = (uint16_t)i; pl->g[j * cap + q] = (uint16_t)PS_PLAST_G1; q++; }
        for (; q < cap; q++) pl->g[j * cap + q] = (uint16_t)PS_PLAST_ABSENT;
        ps_plast_rw_n(pl)[j] = (uint16_t)have;
    }
}

PS_COLD void ps_plast_rewire_init(ps_plast_t *pl) {
    if (!pl->dense || !(pl->flags & PS_PLAST_REWIRE)) return;
    if (pl->rs_cap) { rewire_init_store(pl); return; }
    const uint32_t n = pl->src_n, tn = pl->tgt_n;
    for (uint32_t j = 0; j < tn; j++) {
        /* the rw_k sources with the smallest hash for j (lowest source first in a tie) keep their synapse */
        uint32_t last_h = 0, last_i = 0;
        bool any = false;
        for (uint32_t k = 0; k < pl->rw_k && k < n; k++) {
            uint32_t best_h = 0xFFFFFFFFu, best_i = n;
            for (uint32_t i = 0; i < n; i++) {
                const uint32_t h = ps_hash3(pl->rw_seed, i, j);
                const bool after = !any || h > last_h || (h == last_h && i > last_i);
                if (after && (best_i == n || h < best_h || (h == best_h && i < best_i))) { best_h = h; best_i = i; }
            }
            last_h = best_h; last_i = best_i; any = true;
        }
        for (uint32_t i = 0; i < n; i++) {
            const uint32_t h = ps_hash3(pl->rw_seed, i, j);
            const bool kept = pl->rw_k && any && (h < last_h || (h == last_h && i <= last_i));
            if (!kept) pl->g[i * tn + j] = (uint16_t)PS_PLAST_ABSENT;
        }
    }
}

/* Rewiring's store, target j at step r: what rewire() does to the dense column, slot by slot. The absent sources
 * are those without a bit, in source order, so the m-th of them is the same source. */
static PS_NOINLINE void rewire_store(ps_plast_t *pl, uint32_t j, uint32_t r) {
    const uint32_t n = pl->src_n, base = j * pl->rs_cap;
    uint16_t *const src = ps_plast_rw_src(pl) + base;
    for (uint32_t p = 0; p < ps_plast_rw_n(pl)[j];) {               /* the weak taken away, in source order */
        if (pl->g[base + p] < pl->rw_prune) { rs_remove(pl, j, p); pl->rw_gone++; }
        else p++;
    }
    uint32_t have = ps_plast_rw_n(pl)[j];
    const bool active = pl->rw_choose == PS_REWIRE_ACTIVE;
    uint32_t live = 0, held_live = 0;                      /* "active": sources that may be chosen; those of them held */
    if (active && have < pl->rw_k) {
        live = 0; held_live = 0;
        for (uint32_t i = 0; i < n; i++) live += pl->x[i] != 0;
        for (uint32_t p = 0; p < have; p++) held_live += pl->x[src[p]] != 0;
    }
    while (have < pl->rw_k) {
        const uint32_t m = active ? live - held_live : n - have;     /* how many absent sources may be chosen */
        if (!m) return;
        uint32_t pick = ps_hash3(pl->rw_seed ^ r, j, have) % m, i;
        if (!active) {                                     /* the pick-th source without a bit: step over those held */
            i = pick;
            for (uint32_t p = 0; p < have && src[p] <= i; p++) i++;
        } else {                                           /* ... among those whose trace is not 0 */
            uint32_t p = 0;
            for (i = 0; i < n; i++) {
                while (p < have && src[p] < i) p++;
                if (!pl->x[i] || (p < have && src[p] == i)) continue;
                if (!pick--) break;
            }
            held_live++;
        }
        rs_insert(pl, i, j, rs_find(pl, i, j), pl->rw_start);
        pl->rw_made++;
        have++;
    }
}

/* Target neuron j at step r: the weak taken away, then new ones made while it has fewer than rw_k. */
static void rewire(ps_plast_t *pl, uint32_t j, uint32_t r) {
    const uint32_t n = pl->src_n, tn = pl->tgt_n;
    uint16_t *col = pl->g + j;
    uint32_t have = 0;
    for (uint32_t i = 0; i < n; i++) {
        uint16_t *s = &col[i * tn];
        if (*s == PS_PLAST_ABSENT) continue;
        if (*s < pl->rw_prune) {
            *s = (uint16_t)PS_PLAST_ABSENT;
            if (pl->e) pl->e[i * tn + j] = 0;
            pl->rw_gone++;
        } else have++;
    }
    const bool active = pl->rw_choose == PS_REWIRE_ACTIVE;
    while (have < pl->rw_k) {
        uint32_t m = 0;
        for (uint32_t i = 0; i < n; i++) m += col[i * tn] == PS_PLAST_ABSENT && (!active || pl->x[i]);
        if (!m) return;
        uint32_t pick = ps_hash3(pl->rw_seed ^ r, j, have) % m;
        for (uint32_t i = 0; i < n; i++) {
            if (col[i * tn] != PS_PLAST_ABSENT || (active && !pl->x[i])) continue;
            if (pick--) continue;
            col[i * tn] = pl->rw_start;
            if (pl->e) pl->e[i * tn + j] = 0;
            pl->rw_made++;
            break;
        }
        have++;
    }
}

/* Rewiring's store at learning step k: a whole target's eligibilities forgotten if worth nothing, so that each
 * comes round within tgt_n steps however its slots shift. */
static PS_NOINLINE void store_forget(ps_plast_t *pl, uint32_t k) {
    const uint32_t j = k % pl->tgt_n, base = j * pl->rs_cap;
    for (uint32_t p = 0, n = ps_plast_rw_n(pl)[j]; p < n; p++) e_forget(pl, base + p, k);
}

/* Rewiring's store: source i's spike is due. Its targets from its bits, in order, each synapse found in its
 * target's slots. */
static PS_NOINLINE void store_arrive(ps_plast_t *pl, ps_pop_t *target, ps_q16_t weight, uint32_t t, uint16_t i) {
    const uint32_t words = rs_words(pl), *b = &ps_plast_rw_bits(pl)[(uint32_t)i * words];
    for (uint32_t w = 0; w < words; w++)
        for (uint32_t bits = b[w]; bits; bits &= bits - 1u) {
            const uint16_t j = (uint16_t)(32u * w + (unsigned)__builtin_ctz(bits));
            arrive(pl, target, weight, t, &pl->g[(uint32_t)j * pl->rs_cap + rs_find(pl, i, j)], j);
        }
}

void ps_plast_step(ps_plast_t *pl, ps_pop_t *target, ps_q16_t weight, uint32_t t, uint32_t r) {
    pl->learning = r < pl->until && (pl->a_plus || pl->a_minus);
    weight -= pl->w_min;                                 /* from here on: what g = 1 adds to w_min (the blob's check: it fits) */
    if (pl->e && pl->dpow_of != pl->d_e) ps_plast_prepare(pl);     /* not on the tile: its set-up has done it */
    if (pl->lazy) { step_lazy(pl, target, weight, t); return; }
    if (pl->learning) {
        const uint32_t k = pl->k = pl->nlearn++;
        if (pl->e) {
            if (pl->reward) {                              /* the reward that came since the last step: every synapse */
                const uint32_t n = pl->rs_cap ? (uint32_t)pl->tgt_n * pl->rs_cap : pl->nsyn;   /* (rewiring's store: every slot;
                                                            * an empty one has neither synapse nor eligibility) */
                for (uint32_t s = 0; s < n; s++) e_reward(pl, s, pl->reward, k);
            }
            if (pl->rs_cap) store_forget(pl, k);
            else {                                         /* m a step: each comes round within 16384 steps (m = 1 up to
                                                            * 16384 synapses, the tile's most: as before) */
                if (pl->nsyn <= PS_PLAST_FORGET_SPAN) e_forget(pl, k % pl->nsyn, k);   /* (32-bit: the tile's) */
                else {
                    const uint32_t m = (pl->nsyn + PS_PLAST_FORGET_SPAN - 1u) / PS_PLAST_FORGET_SPAN;
                    for (uint32_t i = 0; i < m; i++) e_forget(pl, (uint32_t)(((uint64_t)k * m + i) % pl->nsyn), k);
                }
            }
        }
    }
    pl->reward = 0;
    if (pl->learning && pl->norm_total && pl->norm_every && pl->dense && !pl->rs_cap) {
        uint32_t j = r % pl->norm_every;
        if (j < pl->tgt_n) normalise(pl, j);
    }
    if (pl->learning) {
        for (uint16_t i = 0; i < pl->src_n; i++) pl->x[i] = (uint16_t)(((uint32_t)pl->x[i] * pl->d_plus) >> 16);
        for (uint16_t j = 0; j < pl->tgt_n; j++) pl->y[j] = (uint16_t)(((uint32_t)pl->y[j] * pl->d_minus) >> 16);
    }
    if (pl->learning && pl->rw_every && pl->dense && (pl->flags & PS_PLAST_REWIRE)) {
        uint32_t j = r % pl->rw_every;
        if (j < pl->tgt_n) { if (pl->rs_cap) rewire_store(pl, j, r); else rewire(pl, j, r); }
    }
    uint32_t *row = &pl->ring[(t & (pl->slots - 1u)) * (uint32_t)pl->row];
    for (uint16_t k = 0; k < pl->row; k++) {
        uint32_t bits = row[k];
        if (!bits) continue;
        row[k] = 0;
        while (bits) {
            uint16_t i = (uint16_t)(32u * k + (unsigned)__builtin_ctz(bits));
            bits &= bits - 1u;
            if (pl->rs_cap) {
                store_arrive(pl, target, weight, t, i);
            } else if (pl->dense) {
                uint16_t *s = &pl->g[(uint32_t)i * pl->tgt_n];
                for (uint16_t j = 0; j < pl->tgt_n; j++) arrive(pl, target, weight, t, &s[j], j);
            } else if (i < pl->tgt_n) {
                arrive(pl, target, weight, t, &pl->g[i], i);
            }
            if (pl->learning) pl->x[i] = raised(pl, pl->x[i]);
        }
    }
}

/* The synapse i -> j, whose target fired: strengthen by the source's trace. */
static inline void strengthen(ps_plast_t *pl, uint16_t *s, uint16_t i) {
    uint32_t g = *s;
    if (g == PS_PLAST_ABSENT || !pl->x[i]) return;
    uint32_t dg = ((uint32_t)pl->a_plus * pl->x[i]) >> 12;
    if (pl->flags & PS_PLAST_SOFT) dg = (uint32_t)(((uint64_t)dg * (PS_PLAST_G1 - g)) >> 15);
    change(pl, s, dg, true);
}

/* Rewiring's store: target j fired; its own slots, in source order. */
static PS_NOINLINE void store_post(ps_plast_t *pl, uint16_t j) {
    const uint32_t base = (uint32_t)j * pl->rs_cap;
    const uint16_t *const src = ps_plast_rw_src(pl) + base;
    for (uint32_t p = 0, n = ps_plast_rw_n(pl)[j]; p < n; p++) strengthen(pl, &pl->g[base + p], src[p]);
}

void ps_plast_post(ps_plast_t *pl, uint16_t j) {
    if (!pl->learning || j >= pl->tgt_n) return;
    if (pl->lazy) {                              /* noted now, applied to each row when the row is next needed */
        pl->hist[(pl->k & pl->hmask) * (uint32_t)pl->hrow + (j >> 5)] |= 1u << (j & 31u);
        pl->y[j] = raised(pl, pl->y[j]);
        return;
    }
    if (pl->rs_cap) {
        store_post(pl, j);
    } else if (pl->dense) {
        for (uint16_t i = 0; i < pl->src_n; i++) strengthen(pl, &pl->g[(uint32_t)i * pl->tgt_n + j], i);
    } else if (j < pl->src_n) {
        strengthen(pl, &pl->g[j], j);
    }
    pl->y[j] = raised(pl, pl->y[j]);
}
