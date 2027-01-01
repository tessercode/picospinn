/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include <string.h>
#include "picospinn/net.h"
#include "picospinn/cold.h"
#include "picospinn/keys.h"
#if PS_NET_GROUPED && defined(__SSE2__)
#include <emmintrin.h>
#endif
#if PS_NET_GROUPED && defined(__AVX__)
#include <immintrin.h>
#endif

void ps_net_init(ps_net_t *net, ps_coord_t here, ps_net_emit_fn emit, void *ctx) {
    memset(net, 0, sizeof *net);
    net->here = here;
    net->emit = emit;
    net->ctx = ctx;
}

PS_COLD int ps_net_add_pop(ps_net_t *net, ps_pop_t *pop) {
    if (net->npops >= PS_NET_MAX_POPS) return -1;
    net->pops[net->npops] = pop;
    return net->npops++;
}

PS_COLD bool ps_net_add_proj(ps_net_t *net, const ps_proj_t *p) {
    if (net->nproj >= PS_NET_MAX_PROJ || p->target >= net->npops) return false;
    if (p->plast) {                                    /* its state must be made for this projection */
#if PS_NET_PLASTIC
        const ps_plast_t *pl = p->plast;
        const ps_pop_t *pop = net->pops[p->target];
        if (p->conn == PS_CONN_RAMP || p->span || (p->conn == PS_CONN_ONE_TO_ONE && p->slope) || pl->src_n != p->src_n || pl->tgt_n != pop->n || pl->slots != pop->slots ||
            pl->dense != (p->conn != PS_CONN_ONE_TO_ONE)) return false;
        net->nplast++;
#else
        return false;
#endif
    }
    net->proj[net->nproj] = *p;
#if PS_NET_POOL_EXT
    net->proj[net->nproj].ext_index = 0;
#endif
    net->proj[net->nproj++].syn_index = 0;             /* until ps_net_compile */
    net->compiled = false;                             /* the index must be rebuilt */
    return true;
}

void ps_net_on_spike(ps_net_t *net, uint32_t key, uint32_t now) {
    ps_net_on_spike_sent(net, key, now - 1u, now);
}

/* Where an input due at `due` can go, seen at step `now`: a passed step lands
 * now (late), and the target's delay ring holds only `slots` steps ahead. */
static inline uint32_t place(const ps_pop_t *pop, uint32_t due, uint32_t now, bool *late) {
    int32_t ahead = (int32_t)(due - now);
    if (ahead < 0) { *late = true; return now; }
    if (ahead >= (int32_t)pop->slots) return now + pop->slots - 1u;
    return due;
}

/* Saturating add into a delay-ring slot (the same result as ps_pop_input). */
static inline void add_in(ps_pop_t *pop, uint32_t step, uint16_t neuron, ps_q16_t w) {
    ps_q16_t *slot = &ps_pop_row(pop, step)[neuron];
    ps_q16_t r;
    if (__builtin_add_overflow(*slot, w, &r)) r = (w > 0) ? INT32_MAX : INT32_MIN;
    *slot = r;
}

/* proj_input's fast path keeps a row pointer per extra delay: spans below this many steps. */
#define PS_NET_ROWS 32u

static inline unsigned bucket_of(uint32_t key) {
    uint32_t s = key >> 15;                    /* x, y, core, population */
    return (s ^ (s >> 5) ^ (s >> 11)) & (PS_NET_BUCKETS - 1u);
}

static bool proj_input(const ps_net_t *net, const ps_proj_t *pr, ps_pop_t *pop, uint16_t src, uint32_t sent, uint32_t now) {
    bool late = false;
    uint32_t due = sent + 1u + pr->delay;
#if PS_NET_PLASTIC
    if (pr->plast) {                                   /* it learns: nothing is delivered until the step it is due */
        if (src >= pr->src_n) return false;
        ps_plast_pre(pr->plast, place(pop, due, now, &late), src);
        return late;
    }
#endif
    if (pr->conn == PS_CONN_ONE_TO_ONE) {
        const uint32_t to = (uint32_t)src + (uint32_t)pr->slope;        /* (slope: its offset; below 0 or past the end reaches nothing) */
        if (to < pop->n) add_in(pop, place(pop, due, now, &late), (uint16_t)to, pr->weight);
    } else if (pr->conn == PS_CONN_ALL_TO_ALL) {
        uint32_t w = place(pop, due, now, &late);
        for (uint16_t i = 0; i < pop->n; i++) add_in(pop, w, i, pr->weight);
    } else if (pr->conn == PS_CONN_RAMP) {
        if (src >= (pr->src_n ? pr->src_n : PS_POP_MAX)) return false;
        uint32_t w = place(pop, due, now, &late);
        ps_q16_t wt = pr->weight + (ps_q16_t)src * pr->slope;
        for (uint16_t i = 0; i < pop->n; i++) add_in(pop, w, i, wt);
#if PS_NET_POOL_EXT
    } else if (pr->syn_index || pr->ext_index) {                       /* fixed probability, compiled (here or in the external pool) */
#else
    } else if (pr->syn_index) {                                        /* fixed probability, compiled */
#endif
        if (src >= pr->src_n) return false;
#if PS_NET_GROUPED
        /* A group per extra delay. Each target is in the list once, so every addition is to a
         * different cell and their order within the list does not matter. */
        const uint16_t *cnt = &net->gsyn[pr->syn_index[src]], *t = cnt + pr->span + 1u;
        const bool fits = (int32_t)(due - now) >= 0 && (int32_t)(due + pr->span - now) < (int32_t)pop->slots;
        const ps_q16_t w = pr->weight;
        for (uint32_t x = 0; x <= pr->span; x++) {
            const uint32_t c = cnt[x];
            if (!c) continue;
            const uint32_t at = fits ? due + x : place(pop, due + x, now, &late);
            ps_q16_t *row = ps_pop_row(pop, at);
            for (const uint16_t *e = t + c; t < e; t++) {
                ps_q16_t r;
                if (__builtin_add_overflow(row[*t], w, &r)) r = (w > 0) ? INT32_MAX : INT32_MIN;
                row[*t] = r;
            }
        }
        return late;
#else
#if PS_NET_POOL_EXT
        const uint32_t *syn = pr->ext_index ? net->ext.syn : net->syn;
        uint32_t k, end;
        if (pr->ext_index) { k = pr->ext_index[src]; end = pr->ext_index[src + 1u]; }
        else { k = pr->syn_index[src]; end = pr->syn_index[src + 1u]; }
#else
        const uint32_t *syn = net->syn;
        ps_synidx_t k = pr->syn_index[src], end = pr->syn_index[src + 1u];
#endif
        if (pr->span == 0) {                                           /* one slot for all */
            uint32_t w = place(pop, due, now, &late);
            for (; k < end; k++) add_in(pop, w, (uint16_t)(syn[k] & 0xFFFFu), pr->weight);
        } else if (pr->span < PS_NET_ROWS && (int32_t)(due - now) >= 0 &&
                   (int32_t)(due + pr->span - now) < (int32_t)pop->slots) {
            /* Every delay due + 0..span lands in the ring as it is (place() would change none
             * and none is late): one row per extra delay, then a saturating add per synapse.
             * The same additions, in the same order, as the loop below. */
            ps_q16_t *row[PS_NET_ROWS];
            for (uint32_t x = 0; x <= pr->span; x++)
                row[x] = ps_pop_row(pop, due + x);
            const ps_q16_t w = pr->weight;
            for (; k < end; k++) {
                uint32_t e = syn[k];
                ps_q16_t *slot = row[e >> 16] + (e & 0xFFFFu), r;
                if (__builtin_add_overflow(*slot, w, &r)) r = (w > 0) ? INT32_MAX : INT32_MIN;
                *slot = r;
            }
        } else {
            for (; k < end; k++) {
                uint32_t e = syn[k];
                add_in(pop, place(pop, due + (e >> 16), now, &late), (uint16_t)(e & 0xFFFFu), pr->weight);
            }
        }
#endif
    } else {                                                           /* fixed probability, hashed */
        if (src >= (pr->src_n ? pr->src_n : PS_POP_MAX)) return false; /* only real source neurons */
        for (uint16_t i = 0; i < pop->n; i++) {
            uint32_t h = ps_hash3(pr->seed, src, i);
            if (h >= pr->threshold) continue;
            uint32_t d = due + (pr->span ? ps_hash32(h) % (pr->span + 1u) : 0u);
            add_in(pop, place(pop, d, now, &late), i, pr->weight);
        }
    }
    return late;
}

void ps_net_prefetch(const ps_net_t *net, uint32_t key, int stage) {
#if PS_NET_PREFETCH
    if (!net->compiled) return;
    uint16_t src = ps_mc_neuron(key);
    ps_projmask_t cand = (ps_projmask_t)(net->bucket[bucket_of(key)] | net->wild);
    while (cand) {
        unsigned j = PS_PROJMASK_CTZ(cand);
        cand &= (ps_projmask_t)(cand - 1u);
        const ps_proj_t *pr = &net->proj[j];
#if PS_NET_POOL_EXT
        if (((key ^ pr->key) & pr->mask) != 0 || (!pr->syn_index && !pr->ext_index) || src >= pr->src_n) continue;
        if (pr->ext_index) {                                       /* in the external pool */
            if (stage == 1) __builtin_prefetch(&pr->ext_index[src]);
            else __builtin_prefetch(&net->ext.syn[pr->ext_index[src]]);
            continue;
        }
#else
        if (((key ^ pr->key) & pr->mask) != 0 || !pr->syn_index || src >= pr->src_n) continue;
#endif
        if (stage == 1) __builtin_prefetch(&pr->syn_index[src]);
#if PS_NET_GROUPED
        else __builtin_prefetch(&net->gsyn[pr->syn_index[src]]);
#else
        else __builtin_prefetch(&net->syn[pr->syn_index[src]]);
#endif
    }
#else
    (void)net; (void)key; (void)stage;
#endif
}

#if PS_NET_GROUPED
_Static_assert(PS_POP_ROW_APART, "ps_net_hold gives a released step rows apart from the rings");
static void held_flush(ps_net_t *net, uint32_t hs, const uint32_t *released);
#define HELD_PAST ((uint64_t)1 << 62)                      /* a held_sum past any limit */
/* Additions are about to be made that the bounds do not follow: nothing may wait. */
static PS_COLD void held_spoil(ps_net_t *net) {
    for (uint32_t hs = 0; hs < net->held_slots; hs++) {
        if (net->held_fill[hs]) held_flush(net, hs, NULL);
        net->held_sum[hs] = HELD_PAST;
        net->held_ring[hs] = true;
    }
    net->held_spoiled = true;
}
#endif

void ps_net_on_spike_sent(ps_net_t *net, uint32_t key, uint32_t sent, uint32_t now) {
#if PS_NET_GROUPED
    if (net->held && !net->held_spoiled) held_spoil(net);
#endif
    if (net->silenced) return;
    net->spikes_in++;
    if ((int32_t)(sent - now) > 1) net->spikes_early++;
    bool matched = false, late = false;
    uint16_t src = ps_mc_neuron(key);
    /* candidates: the projections indexed under this source, plus any with unusual masks */
    ps_projmask_t cand = net->compiled ? (ps_projmask_t)(net->bucket[bucket_of(key)] | net->wild)
                                       : PS_PROJMASK_ALL(net->nproj);
    while (cand) {
        unsigned j = PS_PROJMASK_CTZ(cand);
        cand &= (ps_projmask_t)(cand - 1u);
        const ps_proj_t *pr = &net->proj[j];
        if (((key ^ pr->key) & pr->mask) != 0) continue;
        matched = true;
        late |= proj_input(net, pr, net->pops[pr->target], src, sent, now);
    }
    if (late) net->spikes_late++;
    if (!matched) net->spikes_unmatched++;
}

#if PS_NET_GROUPED
enum { ITEM_LIST, ITEM_CELL, ITEM_ALL };

#ifndef PS_NET_AHEAD
#define PS_NET_AHEAD 16u            /* items between asking for a synapse list and reading it */
#endif
#ifndef PS_NET_COPYW
#define PS_NET_COPYW 16u            /* targets copied at once when sorting (at most 16: the slack after a group) */
#endif
#ifndef PS_NET_PART
#define PS_NET_PART 8u              /* sort by row and projection when a batch has this many synapses per ring cell of a row / 64 */
#endif
#ifndef PS_NET_HOLD_PART
#define PS_NET_HOLD_PART 32u        /* ... and of more than this many synapses per ring cell of a row / 64, added at once (ps_net_hold) */
#endif
#ifndef PS_NET_HOLD_WINDOW
#define PS_NET_HOLD_WINDOW 64u      /* batches between judging whether a net's synapses should wait */
#endif
#ifndef PS_NET_HOLD_MIN
#define PS_NET_HOLD_MIN 1u          /* a batch of fewer synapses is added in place, not kept (ps_net_hold) */
#endif
#ifndef PS_NET_HOLD_SWEEP
#define PS_NET_HOLD_SWEEP 512u      /* words waiting for a step from which its rows are read through before the additions */
#endif
#if PS_NET_PROF
#ifndef PS_NET_PROF_CTR
#define PROF_NOW() __builtin_ia32_rdtsc()
#else
#define PROF_NOW() __builtin_ia32_rdpmc(PS_NET_PROF_CTR)
#endif
#define PROF(i) do { uint64_t t_ = PROF_NOW(); sc->prof[i] += t_ - prof_t; prof_t = t_; } while (0)
#else
#define PROF(i) ((void)0)
#endif

static inline void add_sat(ps_q16_t *cell, ps_q16_t w) {
    ps_q16_t v;
    if (__builtin_add_overflow(*cell, w, &v)) v = (w > 0) ? INT32_MAX : INT32_MIN;
    *cell = v;
}

/* At least the largest |cell| - 1 of a row: every cell's bits, a negative one's turned over. */
static inline uint32_t row_bound(const ps_q16_t *row, uint32_t n) {
    uint32_t m = 0, i = 0;
#if defined(__AVX__)
    /* eight cells at a time, as bit patterns (AVX has no 256-bit integer shift or compare; the
     * blend picks ~x where x's top bit is set) */
    const __m256 ones = _mm256_castsi256_ps(_mm256_set1_epi32(-1));
    __m256 acc = _mm256_setzero_ps();
    for (; i + 8u <= n; i += 8u) {
        const __m256 x = _mm256_loadu_ps((const float *)(const void *)(row + i));
        acc = _mm256_or_ps(acc, _mm256_blendv_ps(x, _mm256_xor_ps(x, ones), x));
    }
    uint32_t a[8];
    _mm256_storeu_ps((float *)(void *)a, acc);
    m = a[0] | a[1] | a[2] | a[3] | a[4] | a[5] | a[6] | a[7];
#endif
    for (; i < n; i++) m |= (uint32_t)(row[i] ^ (row[i] >> 31));
    return m;
}

/* One item's part in ring step r, added in place (what ps_net_on_spike_sent would add there). */
static inline void item_row(const ps_net_item_t *it, uint32_t r) {
    const uint32_t x = r - it->due;
    if (x > it->span) return;
    ps_q16_t *row = ps_pop_row(it->pop, r);
    const ps_q16_t w = it->w;
    if (it->kind == ITEM_LIST) {
        const uint16_t *t = it->cur;
        for (uint32_t g = 0; g < x; g++) t += it->cnt[g];
        for (const uint16_t *e = t + it->cnt[x]; t < e; t++) add_sat(&row[*t], w);
    } else if (it->kind == ITEM_CELL) {
        add_sat(&row[it->src], w);
    } else {
        for (uint32_t i = 0; i < it->n; i++) add_sat(&row[i], w);
    }
}

/* What waits for a step is a row of runs: a projection, a count (1..65535), that many targets;
 * each copied in order from where the batch's sort left it, 8 words at a time, so a copy may
 * write up to 7 words past its run: the next run goes over them, and HELD_SPARE words stay free
 * at the end. (Sorting straight into this memory would write to as many places as there are
 * steps and projections, none of them in the caches.) */
#define HELD_SPARE 8u
static inline void held_copy(uint16_t *dst, const uint16_t *src, uint32_t words) {
#if defined(__SSE2__)
    for (uint32_t i = 0; i < words; i += 8u)
        _mm_storeu_si128((__m128i *)(void *)(dst + i), _mm_loadu_si128((const __m128i *)(const void *)(src + i)));
#else
    memcpy(dst, src, (size_t)words * sizeof *dst);
#endif
}

/* What waits for the step at hs: added to its rows, batch after batch as they came, a projection
 * at a time. Every addition was let in under held_sum, so none can reach a cell's limit. The rows
 * are those of step *released, the step being released, or (NULL) the rings': a step still to come. */
static void held_flush(ps_net_t *net, uint32_t hs, const uint32_t *released) {
    const uint16_t *p = net->held + (size_t)hs * net->held_cap, *e = p + net->held_fill[hs];
    ps_q16_t *rows[PS_NET_MAX_POPS];
    for (unsigned k = 0; k < net->npops; k++) {
        const ps_pop_t *pop = net->pops[k];
        rows[k] = released ? ps_pop_row(pop, *released) : &pop->in[(hs & (pop->slots - 1u)) * (uint32_t)pop->n];
        if (!released && net->held_fill[hs] >= PS_NET_HOLD_SWEEP)      /* a ring's row, read through once: the additions then find it near */
            net->held_touch |= row_bound(rows[k], pop->n);
    }
    if (!released) net->held_ring[hs] = true;
    while (p < e) {
        const ps_proj_t *pr = &net->proj[p[0]];
        ps_q16_t *row = rows[pr->target];
        const ps_q16_t w = pr->weight;
        const uint16_t *t = p + 2, *te = t + p[1];
        p = te;
        for (; t + 4 <= te; t += 4) { row[t[0]] += w; row[t[1]] += w; row[t[2]] += w; row[t[3]] += w; }
        for (; t < te; t++) row[*t] += w;
    }
    net->held_fill[hs] = 0;
}

/* Take in keys[0..n) or as many as fit a batch (returned), every projection landing inside its
 * ring: what ps_net_on_spike_sent does for each in turn, but one step of the rings at a time.
 * A ring cell belongs to one step, so each cell must only get its additions in the same order:
 *  - in place, item after item (a spike into a projection), as the spikes came; or
 *  - sorted first by step and projection, then a projection at a time. That changes the order
 *    in which different projections add to a cell, which matters only if an addition saturates;
 *    the row is read first, and it is done only where what is there plus all that can be added
 *    cannot reach the limit. */
static uint32_t take_in_batch(ps_net_t *net, ps_net_scratch_t *sc, const uint32_t *keys, uint32_t n, uint32_t sent, uint32_t now) {
#if PS_NET_PROF
    uint64_t prof_t = PROF_NOW();
#endif
    ps_net_item_t *item = sc->item;
    uint32_t ni = 0, lo = UINT32_MAX, hi = 0, s, touch = 0, pops = 0;
    uint64_t most[PS_NET_MAX_POPS];                    /* the most the batch can add to one cell of a population's row */
    bool any_all = false;
    uint8_t match[PS_NET_MAX_PROJ];
    uint32_t nmatch = 0;
    for (unsigned k = 0; k < net->npops; k++) most[k] = 0;
    for (s = 0; s < n && s < PS_NET_BATCH && ni + PS_NET_MAX_PROJ <= PS_NET_BATCH_ITEMS; s++) {
        const uint32_t key = keys[s];
        const uint16_t src = ps_mc_neuron(key);
        /* the projections it matches: the same as the last spike's when the source population
         * is, and no projection looks at more of the key than that */
        if (s == 0 || !net->pop_only || ((key ^ keys[s - 1u]) & PS_MC_POP_KEYMASK) != 0) {
            nmatch = 0;
            ps_projmask_t cand = (ps_projmask_t)(net->bucket[bucket_of(key)] | net->wild);
            while (cand) {
                unsigned j = PS_PROJMASK_CTZ(cand);
                cand &= (ps_projmask_t)(cand - 1u);
                if (((key ^ net->proj[j].key) & net->proj[j].mask) == 0) match[nmatch++] = (uint8_t)j;
            }
        }
        if (!nmatch) net->spikes_unmatched++;
        for (uint32_t q = 0; q < nmatch; q++) {
            const unsigned j = match[q];
            const ps_proj_t *pr = &net->proj[j];
            const ps_pop_t *pop = net->pops[pr->target];
            ps_net_item_t *it = &item[ni];
            it->pop = pop; it->n = pop->n;
            it->due = sent + 1u + pr->delay; it->w = pr->weight; it->src = src; it->span = 0; it->proj = (uint8_t)j;
            if (pr->conn == PS_CONN_ONE_TO_ONE) {
                const uint32_t to = (uint32_t)src + (uint32_t)pr->slope;        /* (its offset, as in proj_input) */
                if (to >= pop->n) continue;
                it->kind = ITEM_CELL; it->src = (uint16_t)to;
            } else if (pr->conn == PS_CONN_ALL_TO_ALL) {
                it->kind = ITEM_ALL;
                any_all = true;
            } else if (pr->conn == PS_CONN_RAMP) {
                if (src >= (pr->src_n ? pr->src_n : PS_POP_MAX)) continue;
                it->kind = ITEM_ALL;
                any_all = true;
                it->w = pr->weight + (ps_q16_t)src * pr->slope;
            } else {                                                   /* fixed probability, compiled */
                if (src >= pr->src_n) continue;
                it->kind = ITEM_LIST;
                it->span = pr->span;
                it->ix = &pr->syn_index[src];
                __builtin_prefetch(it->ix);
            }
            pops |= 1u << pr->target;
            most[pr->target] += (uint64_t)(it->w < 0 ? -(int64_t)it->w : (int64_t)it->w);
            if (it->due < lo) lo = it->due;
            if (it->due + it->span > hi) hi = it->due + it->span;
            ni++;
        }
    }
    PROF(0);
    if (!ni) return s;
    /* The lists: each is asked for some items before its first word is read, so that several
     * are on their way from memory at once; then how many synapses land at each step from each
     * projection. */
    const uint32_t nr = hi - lo + 1u, np = net->nproj;
    uint32_t *size = sc->size, tot = 0;
    const bool sort_ok = !any_all && nr <= PS_NET_SCR_ROWS;
    if (sort_ok) memset(size, 0, (size_t)nr * np * sizeof *size);
    for (uint32_t k = 0; k < ni + PS_NET_AHEAD; k++) {                 /* each list is asked for PS_NET_AHEAD items before it is read */
        if (k < ni && item[k].kind == ITEM_LIST) {
            const ps_net_item_t *a = &item[k];
            const char *p = (const char *)&net->gsyn[a->ix[0]], *e = (const char *)&net->gsyn[a->ix[1]];
            for (; p < e; p += 64) __builtin_prefetch(p);
            __builtin_prefetch(e - 1);
        }
        if (k < PS_NET_AHEAD || item[k - PS_NET_AHEAD].kind != ITEM_LIST) continue;
        ps_net_item_t *it = &item[k - PS_NET_AHEAD];
        const uint16_t *rec = &net->gsyn[it->ix[0]];
        it->cnt = rec;
        it->cur = rec + it->span + 1u;
        touch += *(const volatile uint16_t *)rec;
    }
    for (uint32_t k = 0; sort_ok && k < ni; k++) {
        const ps_net_item_t *it = &item[k];
        uint32_t *sz = &size[(it->due - lo) * np + it->proj];
        if (it->kind == ITEM_CELL) { sz[0]++; tot++; continue; }
        for (uint32_t x = 0; x <= it->span; x++, sz += np) { const uint32_t c = it->cnt[x]; *sz += c; tot += c; }
    }
    sc->touched += touch;
    PROF(1);
    uint64_t cells = 0;
    for (unsigned k = 0; k < net->npops; k++) if (pops & (1u << k)) cells += net->pops[k]->n;
    uint64_t mostmax = 0;                              /* the most the batch can add to any one cell */
    for (unsigned k = 0; k < net->npops; k++) if (most[k] > mostmax) mostmax = most[k];
    /* Waiting pays where batches leave most cells of the rows alone (then the rows cost more to
     * bring in at every step than the synapses do to keep); where they add to most, the rings do
     * better. Judged over PS_NET_HOLD_WINDOW batches at a time, not batch by batch: a net whose
     * steps are done now one way and now the other pays for both. */
    if (net->held && sort_ok) {
        if (!net->held_wn && !net->held_wc) net->held_sparse = (uint64_t)tot * 64u < (uint64_t)PS_NET_HOLD_PART * cells * nr;
        net->held_wt += tot;
        net->held_wc += cells * nr;
        if (++net->held_wn >= PS_NET_HOLD_WINDOW) {
            net->held_sparse = net->held_wt * 64u < (uint64_t)PS_NET_HOLD_PART * net->held_wc;
            net->held_wn = 0; net->held_wt = 0; net->held_wc = 1;      /* (not 0: the first batch of all is past) */
        }
    }
    const bool hold = net->held && sort_ok && tot >= PS_NET_HOLD_MIN && net->held_sparse;
    if (sort_ok && (hold || (uint64_t)tot * 64u >= (uint64_t)PS_NET_PART * cells * nr) &&
        (uint64_t)tot + (uint64_t)nr * np * 16u <= PS_NET_BKT) {
        /* deal the synapses out: a run of targets for every step and projection, to be added now
         * (in the scratch) or, where a step's additions cannot reach a cell's limit in any order
         * and there is room, to wait for their step (ps_net_hold) */
        sc->sorted++;
        uint16_t **pos = sc->pos, *b = sc->bkt;
        uint8_t waits[PS_NET_SCR_ROWS], lands[PS_NET_SCR_ROWS];
        for (uint32_t q = 0; q < nr * np; q++) { pos[q] = b; b += size[q] + 16u; }
        for (uint32_t x = 0; x < nr; x++) {
            waits[x] = 0;
            const uint32_t *sz = &size[x * np];
            uint32_t any = 0;
            for (unsigned j = 0; j < np; j++) any |= sz[j];
            lands[x] = any != 0;                                       /* (a row nothing lands in is skipped below) */
            if (!net->held) continue;
            const uint32_t r = lo + x, hs = r & (net->held_slots - 1u);
            uint32_t runs = 1, words = HELD_SPARE;                     /* (not waiting: taken as adding to the rings) */
            if (hold) {
                runs = 0;
                for (unsigned j = 0; j < np; j++) { runs += sz[j] != 0; words += sz[j] + 2u * ((sz[j] + 65534u) / 65535u); }
            }
            if (net->held_sum[hs] + mostmax <= (uint64_t)INT32_MAX) {
                net->held_sum[hs] += mostmax;                          /* in any order, with what waits */
                const bool later = !net->held_began || (int32_t)(r - net->held_done) > 0;
                if (hold && runs && later && net->held_fill[hs] + words <= net->held_cap) waits[x] = 1;
                else if (hold && runs) { if (later) net->held_full++; else net->held_early++; }
            } else {                                                   /* near the limit: what waits goes in first, as it came */
                if (net->held_fill[hs]) held_flush(net, hs, NULL);
                net->held_sum[hs] = HELD_PAST;
                net->held_limit++;
            }
            if (!waits[x] && runs) net->held_ring[hs] = true;          /* added now, in the ring (or in a released step's row, which is as well) */
        }
        for (uint32_t k = 0; k < ni; k++) {
            const ps_net_item_t *it = &item[k];
            uint16_t **ps = &pos[(it->due - lo) * np + it->proj];
            if (it->kind == ITEM_CELL) { *ps[0]++ = it->src; continue; }
            const uint16_t *t = it->cur;
            for (uint32_t x = 0; x <= it->span; x++, ps += np) {
                const uint32_t c = it->cnt[x];
                uint16_t *d = *ps;
                __builtin_memcpy(d, t, PS_NET_COPYW * sizeof *d);                /* several at once; what is past c is written over */
                for (uint32_t i = PS_NET_COPYW; i < c; i += PS_NET_COPYW) __builtin_memcpy(d + i, t + i, PS_NET_COPYW * sizeof *d);
                *ps = d + c;
                t += c;
            }
        }
        PROF(2);
        const uint16_t *p = sc->bkt;
        for (uint32_t x = 0; x < nr; x++) {
            if (waits[x]) {                                            /* the step's runs, one after another */
                const uint32_t *sz = &size[x * np], hs = (lo + x) & (net->held_slots - 1u);
                uint16_t *const base = net->held + (size_t)hs * net->held_cap, *h = base + net->held_fill[hs];
                for (unsigned j = 0; j < np; j++) {
                    for (uint32_t left = sz[j], at = 0; left; ) {
                        const uint32_t c = left > 65535u ? 65535u : left;
                        h[0] = (uint16_t)j; h[1] = (uint16_t)c;
                        held_copy(h + 2, p + at, c);
                        h += 2u + c; at += c; left -= c;
                    }
                    p += sz[j] + 16u;
                }
                net->held_fill[hs] = (uint32_t)(h - base);
                net->held_chunks++;
                continue;
            }
            const uint32_t r = lo + x;
            if (!lands[x]) { p += 16u * np; sc->empty_rows++; continue; }   /* a row nothing lands in: nothing to add, so no row to bound */
            uint32_t safe = 0;                                         /* populations whose row cannot saturate */
            for (unsigned k = 0; k < net->npops; k++) {
                const ps_pop_t *pop = net->pops[k];
                if (!(pops & (1u << k)) || r - now >= pop->slots) continue;
                const ps_q16_t *row = ps_pop_row(pop, r);
                const uint32_t m = row_bound(row, pop->n);
                if ((uint64_t)m + 1u + most[k] <= (uint64_t)INT32_MAX && !PS_NET_STRICT) safe |= 1u << k;
            }
            uint32_t strict = 0;
            for (unsigned j = 0; j < np; j++) {
                const uint32_t c = size[x * np + j];
                const uint16_t *t = p, *e = p + c;
                p = e + 16u;
                if (!c) continue;
                const ps_proj_t *pr = &net->proj[j];
                if (!(safe & (1u << pr->target))) { strict |= 1u << pr->target; continue; }
                const ps_pop_t *pop = net->pops[pr->target];
                ps_q16_t *row = ps_pop_row(pop, r);
                const ps_q16_t w = pr->weight;
                for (; t + 4 <= e; t += 4) { row[t[0]] += w; row[t[1]] += w; row[t[2]] += w; row[t[3]] += w; }
                for (; t < e; t++) row[*t] += w;
            }
            sc->strict_rows += strict != 0;
            if (strict)                                                /* near the limit: in place, in the spikes' order */
                for (uint32_t k = 0; k < ni; k++)
                    if (strict & (1u << net->proj[item[k].proj].target)) item_row(&item[k], r);
        }
        PROF(3);
        return s;
    }
    PROF(2);
    sc->in_place++;
    if (net->held)                                                     /* added now, around what waits: only where no order matters */
        for (uint32_t r = lo; r - lo < nr; r++) {
            const uint32_t hs = r & (net->held_slots - 1u);
            net->held_ring[hs] = true;
            if (net->held_sum[hs] + mostmax <= (uint64_t)INT32_MAX) { net->held_sum[hs] += mostmax; continue; }
            if (net->held_fill[hs]) held_flush(net, hs, NULL);
            net->held_sum[hs] = HELD_PAST;
            net->held_limit++;
        }
    for (uint32_t r = lo; r - lo < nr; r++) {                          /* in place: the rings' steps, one at a time */
        for (uint32_t k = 0; k < ni; k++) {
            ps_net_item_t *it = &item[k];
            const uint32_t x = r - it->due;
            if (x > it->span) continue;
            if (it->kind != ITEM_LIST) { item_row(it, r); continue; }
            ps_q16_t *row = ps_pop_row(it->pop, r);
            const ps_q16_t w = it->w;
            const uint16_t *t = it->cur, *e = t + it->cnt[x];
            it->cur = e;
            for (; t < e; t++) add_sat(&row[*t], w);
        }
    }
    PROF(3);
    return s;
}
#endif

void ps_net_on_spikes(ps_net_t *net, const uint32_t *keys, uint32_t n, uint32_t sent, uint32_t now, ps_net_scratch_t *scratch) {
#if PS_NET_GROUPED
    /* Row by row only if nothing learns or hashes, and every projection lands inside its ring
     * as it is (then nothing is late and place() would change nothing). */
    bool batch = scratch && net->compiled && net->batchable && !net->silenced;
    for (unsigned j = 0; batch && j < net->nproj; j++) {
        const ps_proj_t *pr = &net->proj[j];
        const uint32_t due = sent + 1u + pr->delay;
        const uint32_t span = pr->conn == PS_CONN_FIXED_PROB ? pr->span : 0u;
        if ((int32_t)(due - now) < 0 || (int32_t)(due + span - now) >= (int32_t)net->pops[pr->target]->slots) batch = false;
    }
    if (batch) {
        net->spikes_in += n;
        if ((int32_t)(sent - now) > 1) net->spikes_early += n;
        for (uint32_t k = 0; k < n;) k += take_in_batch(net, scratch, keys + k, n - k, sent, now);
        return;
    }
#else
    (void)scratch;
#endif
    for (uint32_t k = 0; k < n; k++) ps_net_on_spike_sent(net, keys[k], sent, now);
}

PS_COLD bool ps_net_hold(ps_net_t *net, uint16_t *mem, uint32_t words) {
#if PS_NET_GROUPED
    uint32_t slots = 0;
    for (unsigned k = 0; k < net->npops; k++) if (net->pops[k]->slots > slots) slots = net->pops[k]->slots;
    if (!mem || !slots || !net->compiled || !net->batchable || PS_NET_STRICT) return false;
    if ((uintptr_t)mem & 63u) {                        /* the rows start on a cache line */
        const uint32_t skip = (uint32_t)((64u - ((uintptr_t)mem & 63u)) / sizeof *mem);
        if (((uintptr_t)mem & 1u) || words < skip) return false;
        mem += skip; words -= skip;
    }
    for (unsigned k = 0; k < net->npops; k++) {        /* first a row for each population, 64-byte aligned */
        const uint32_t rw = (((uint32_t)net->pops[k]->n * 2u) + 31u) & ~31u;
        if (words < rw) return false;
        net->held_row[k] = (ps_q16_t *)(void *)mem;
        memset(mem, 0, (size_t)rw * sizeof *mem);
        mem += rw; words -= rw;
    }
    const uint32_t cap = (words / slots) & ~7u;
    if (cap < 1024u) return false;
    net->held_cap = cap;
    net->held_slots = slots;                           /* a power of two, and a multiple of every ring's length */
    memset(net->held_fill, 0, sizeof net->held_fill);
    memset(net->held_sum, 0, sizeof net->held_sum);
    memset(net->held_ring, 1, sizeof net->held_ring);  /* whatever the rings hold now */
    net->held_began = net->held_spoiled = false;
    net->held_stepped = true;
    net->held_sparse = false;
    net->held_wn = 0; net->held_wt = net->held_wc = 0;
    net->held_chunks = net->held_early = net->held_full = net->held_limit = 0;
    net->held = mem;
    return true;
#else
    (void)net; (void)mem; (void)words;
    return false;
#endif
}

PS_COLD void ps_net_settle(ps_net_t *net) {
#if PS_NET_GROUPED
    if (net->held) held_spoil(net);                    /* (and after, as when spikes come one by one) */
#else
    (void)net;
#endif
}

void ps_net_release(ps_net_t *net, uint32_t t) {
#if PS_NET_GROUPED
    if (!net->held || (net->held_began && net->held_done == t)) return;
    const uint32_t hs = t & (net->held_slots - 1u);
    const bool ring = net->held_ring[hs];              /* step t has input in the rings: then that is where it stays */
    for (unsigned k = 0; k < net->npops; k++) {        /* otherwise its rows from here on are one a population, all 0 now */
        ps_pop_t *pop = net->pops[k];
        if (!net->held_stepped && pop->cur == net->held_row[k]) {      /* the last step released was not stepped: its row back to its ring */
            memcpy(&pop->in[(pop->cur_t & (pop->slots - 1u)) * (uint32_t)pop->n], pop->cur, (size_t)pop->n * sizeof *pop->cur);
            memset(pop->cur, 0, (size_t)pop->n * sizeof *pop->cur);
        }
        pop->cur = ring ? NULL : net->held_row[k];
        pop->cur_t = t;
    }
    if (!net->held_stepped && net->held_began) {       /* (that step's row is in its ring again) */
        net->held_ring[net->held_done & (net->held_slots - 1u)] = true;
        net->held_sum[net->held_done & (net->held_slots - 1u)] = HELD_PAST;
    }
    if (net->held_fill[hs]) held_flush(net, hs, ring ? NULL : &t);
    net->held_sum[hs] = 0;                             /* the slot is the step one ring's length on from here */
    net->held_ring[hs] = false;
    net->held_spoiled = false;
    net->held_done = t;
    net->held_began = true;
    net->held_stepped = false;
#else
    (void)net; (void)t;
#endif
}

#if PS_NET_POOL_EXT
PS_COLD void ps_net_set_pool(ps_net_t *net, const ps_net_pool_t *pool) {
    if (pool && pool->syn && pool->index && pool->format == PS_NET_POOL_FLAT) net->ext = *pool;
    else memset(&net->ext, 0, sizeof net->ext);
    net->compiled = false;                             /* the lists must be placed again */
}

/* Projection pr's synapse lists in the external pool, after what is there, as the embedded flat
 * format has them (the same synapses, delays and order); false, and the pool as it was, if they
 * do not fit. */
static PS_COLD bool compile_ext(ps_net_t *net, ps_proj_t *pr) {
    const uint32_t nsrc = pr->src_n;
    if (!net->ext.syn || net->ext_nidx + nsrc + 1u > net->ext.index_cap) return false;
    const ps_pop_t *pop = net->pops[pr->target];
    if ((uint64_t)net->ext_nsyn + (uint64_t)nsrc * pop->n > net->ext.syn_cap) {
        /* it might not fit: count first, so that one that does not writes nothing past what is placed
         * (the node keeps a recording there, docs/19) */
        uint64_t need = 0;
        for (uint32_t s = 0; s < nsrc; s++)
            for (uint16_t i = 0; i < pop->n; i++) need += ps_hash3(pr->seed, s, i) < pr->threshold;
        if (net->ext_nsyn + need > net->ext.syn_cap) return false;
    }
    uint32_t *idx = &net->ext.index[net->ext_nidx], n = net->ext_nsyn;
    for (uint32_t s = 0; s < nsrc; s++) {
        idx[s] = n;
        for (uint16_t i = 0; i < pop->n; i++) {
            uint32_t h = ps_hash3(pr->seed, s, i);
            if (h >= pr->threshold) continue;
            if (n >= net->ext.syn_cap) return false;
            uint32_t extra = pr->span ? ps_hash32(h) % (pr->span + 1u) : 0u;
            net->ext.syn[n++] = (uint32_t)i | (extra << 16);
        }
    }
    idx[nsrc] = n;
    net->ext_nsyn = n;
    net->ext_nidx += nsrc + 1u;
    pr->ext_index = idx;
    return true;
}

PS_COLD void ps_net_compiled_size(const ps_net_t *net, uint32_t *entries, uint32_t *index_entries, uint32_t *per_proj) {
    uint32_t e = 0, x = 0;
    for (unsigned j = 0; j < net->nproj; j++) {
        const ps_proj_t *pr = &net->proj[j];
        uint32_t m = 0;
        if (pr->conn == PS_CONN_FIXED_PROB && pr->src_n != 0 && !pr->plast) {
            const ps_pop_t *pop = net->pops[pr->target];
            for (uint32_t s = 0; s < pr->src_n; s++)
                for (uint16_t i = 0; i < pop->n; i++) m += ps_hash3(pr->seed, s, i) < pr->threshold;
            x += pr->src_n + 1u;
        }
        e += m;
        if (per_proj) per_proj[j] = m;
    }
    if (entries) *entries = e;
    if (index_entries) *index_entries = x;
}
#endif

PS_COLD void ps_net_compile(ps_net_t *net) {
    net->nsyn = 0;
    net->nsynidx = 0;
#if PS_NET_POOL_EXT
    net->ext_nsyn = net->ext_nidx = 0;
#endif
    memset(net->bucket, 0, sizeof net->bucket);
    net->wild = 0;
#if PS_NET_PLASTIC
    memset(net->post, 0, sizeof net->post);
#endif
#if PS_NET_GROUPED
    net->batchable = true;
#endif
    for (unsigned j = 0; j < net->nproj; j++) {
        ps_proj_t *pr = &net->proj[j];
        /* projection index: a population mask pins x, y, core and population */
        if ((pr->mask & PS_MC_POP_KEYMASK) == PS_MC_POP_KEYMASK) net->bucket[bucket_of(pr->key)] |= PS_PROJMASK_BIT(j);
        else net->wild |= PS_PROJMASK_BIT(j);
#if PS_NET_PLASTIC
        if (pr->plast && pr->target < PS_NET_MAX_POPS) net->post[pr->target] |= PS_PROJMASK_BIT(j);
#endif
        pr->syn_index = 0;
#if PS_NET_POOL_EXT
        pr->ext_index = 0;
#endif
        /* synapse lists for fixed-probability projections from a source of known size:
         * the same hash and delay as the hashed path, which any that do not fit keep
         * (PS_NET_POOL_EXT: unless the external pool takes them) */
        if (pr->conn != PS_CONN_FIXED_PROB || pr->src_n == 0 || pr->plast) continue;
        unsigned nsrc = pr->src_n;
#if PS_NET_POOL_EXT
        if (net->nsynidx + nsrc + 1u > PS_NET_MAX_SYNIDX) { compile_ext(net, pr); continue; }
#else
        if (net->nsynidx + nsrc + 1u > PS_NET_MAX_SYNIDX) continue;
#endif
        const ps_pop_t *pop = net->pops[pr->target];
        ps_synidx_t *idx = &net->syn_index_pool[net->nsynidx];
        ps_synidx_t start = net->nsyn;
        bool fits = true;
#if PS_NET_GROUPED
        const uint32_t groups = pr->span + 1u;
        for (unsigned s = 0; s < nsrc && fits; s++) {
            idx[s] = net->nsyn;
            if ((uint64_t)net->nsyn + groups > 2u * PS_NET_MAX_SYN) { fits = false; break; }
            uint16_t *cnt = &net->gsyn[net->nsyn];
            memset(cnt, 0, groups * sizeof *cnt);
            uint32_t m = 0;
            for (uint16_t i = 0; i < pop->n; i++) {            /* the same synapses and delays as hashing gives */
                uint32_t h = ps_hash3(pr->seed, s, i);
                if (h >= pr->threshold) continue;
                uint32_t extra = pr->span ? ps_hash32(h) % groups : 0u;
                net->tmp_target[m] = i;
                net->tmp_extra[m++] = (uint8_t)extra;
                cnt[extra]++;
            }
            if ((uint64_t)net->nsyn + groups + m + 16u > 2u * PS_NET_MAX_SYN) { fits = false; break; }   /* 16: take_in_batch reads past a group */
            uint16_t *t = cnt + groups;
            if (groups == 1u) memcpy(t, net->tmp_target, m * sizeof *t);
            else {                                             /* by delay, each group in target order */
                uint32_t at[256], a = 0;
                for (uint32_t x = 0; x < groups; x++) { at[x] = a; a += cnt[x]; }
                for (uint32_t q = 0; q < m; q++) t[at[net->tmp_extra[q]]++] = net->tmp_target[q];
            }
            net->nsyn = (ps_synidx_t)(net->nsyn + groups + m);
        }
#else
        for (unsigned s = 0; s < nsrc && fits; s++) {
            idx[s] = net->nsyn;
            for (uint16_t i = 0; i < pop->n; i++) {
                uint32_t h = ps_hash3(pr->seed, s, i);
                if (h >= pr->threshold) continue;
                if (net->nsyn >= PS_NET_MAX_SYN) { fits = false; break; }
                uint32_t extra = pr->span ? ps_hash32(h) % (pr->span + 1u) : 0u;
                net->syn[net->nsyn++] = (uint32_t)i | (extra << 16);
            }
        }
#endif
#if PS_NET_POOL_EXT
        if (!fits) { net->nsyn = start; compile_ext(net, pr); continue; }
#else
        if (!fits) { net->nsyn = start; continue; }
#endif
        idx[nsrc] = net->nsyn;
        net->nsynidx = (ps_synidx_t)(net->nsynidx + nsrc + 1u);
        pr->syn_index = idx;
    }
#if PS_NET_GROUPED
    for (unsigned j = 0; j < net->nproj; j++)
        if (net->proj[j].plast || (net->proj[j].conn == PS_CONN_FIXED_PROB && !net->proj[j].syn_index)) net->batchable = false;
    net->pop_only = true;
    for (unsigned j = 0; j < net->nproj; j++)
        if (net->proj[j].mask != PS_MC_POP_KEYMASK) net->pop_only = false;
#endif
    net->compiled = true;
}

static void emit_local(void *ctx, uint8_t pop_id, uint16_t neuron) {
    ps_net_t *net = ctx;
    net->spikes_out++;
#if PS_NET_PLASTIC
    if (net->nplast) {                                 /* strengthen what led to this spike, in projection order */
        if (net->compiled) {                           /* the projections that learn into this population, noted by ps_net_compile */
            for (ps_projmask_t m = net->post[net->stepping]; m; m &= (ps_projmask_t)(m - 1u))
                ps_plast_post(net->proj[PS_PROJMASK_CTZ(m)].plast, neuron);
        } else {
            for (unsigned j = 0; j < net->nproj; j++)
                if (net->proj[j].plast && net->proj[j].target == net->stepping) ps_plast_post(net->proj[j].plast, neuron);
        }
    }
#endif
    if (net->emit) net->emit(net->ctx, ps_mc_key(net->here.x, net->here.y, 0, pop_id, neuron));
}

unsigned ps_net_step(ps_net_t *net, uint32_t t) { return ps_net_step_at(net, t, t); }

void ps_net_stop(ps_net_t *net, uint32_t r, uint32_t what) {
    if (what & PS_STOP_LEARNING)
        for (unsigned k = 0; k < net->nproj; k++) {
            ps_plast_t *pl = net->proj[k].plast;
            if (pl && pl->until > r) pl->until = r;
        }
    if (what & PS_STOP_ADAPT)
        for (unsigned k = 0; k < net->npops; k++)
            if (net->pops[k]->adapt_until > r) net->pops[k]->adapt_until = r;
}

unsigned ps_net_step_at(ps_net_t *net, uint32_t t, uint32_t r) {
    unsigned s = 0;
    ps_net_release(net, t);
#if PS_NET_PLASTIC
    if (net->nplast)                                   /* what is due now: deliver it, in projection order */
        for (unsigned j = 0; j < net->nproj; j++)
            if (net->proj[j].plast) ps_plast_step(net->proj[j].plast, net->pops[net->proj[j].target], net->proj[j].weight, t, r);
#endif
    for (unsigned k = 0; k < net->npops; k++) {
        net->stepping = (uint8_t)k;
        net->pops[k]->adapt_off = r >= net->pops[k]->adapt_until;   /* (the experiment's step, as `until` of learning) */
        s += ps_pop_step(net->pops[k], t, emit_local, net);
    }
#if PS_NET_GROUPED
    if (net->held && net->held_began && net->held_done == t) net->held_stepped = true;
#endif
    net->last_step_spikes = s;
    return s;
}
