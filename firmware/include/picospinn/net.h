/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * A node's neural network: local populations plus projections from source
 * populations anywhere on the torus, matched by spike key (the master
 * population table, in SpiNNaker terms). A spike key is
 * ps_mc_key(x, y, core 0, population, neuron).
 */
#ifndef PICOSPINN_NET_H
#define PICOSPINN_NET_H

#include <stdbool.h>
#include <stdint.h>
#include "picospinn/profile.h"
#include "picospinn/lif.h"
#include "picospinn/coords.h"
#include "picospinn/plast.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Projections that learn (picospinn/plast.h). 0 leaves the code out: a build without it refuses
 * such a projection (ps_net_add_proj) and is otherwise the same. */
#ifndef PS_NET_PLASTIC
#define PS_NET_PLASTIC 1
#endif

#ifndef PS_NET_MAX_POPS
#define PS_NET_MAX_POPS  9u
#endif
#ifndef PS_NET_MAX_PROJ
#define PS_NET_MAX_PROJ  32u
#endif
#ifndef PS_NET_MAX_SYN
#define PS_NET_MAX_SYN   3072u      /* compiled synapses per node (4 bytes each); more keep hashing */
#endif
#ifndef PS_NET_MAX_SYNIDX
#define PS_NET_MAX_SYNIDX 2048u     /* index entries for them: (source neurons + 1) per projection */
#endif
/* A set of a node's projections, one bit each: PS_PROJMASK_BIT(j) is projection j's, PS_PROJMASK_ALL(n)
 * the first n, and PS_PROJMASK_CTZ the lowest set bit's index (of a mask that is not 0). */
#if PS_NET_MAX_PROJ <= 16
typedef uint16_t ps_projmask_t;
#elif PS_NET_MAX_PROJ <= 32
typedef uint32_t ps_projmask_t;
#elif PS_NET_MAX_PROJ <= 64
typedef uint64_t ps_projmask_t;
#else
#error "PS_NET_MAX_PROJ: at most 64 (the candidate mask in ps_net_on_spike_sent)"
#endif
#if PS_NET_MAX_PROJ <= 32                   /* (32-bit arithmetic, as before: the tile's M33 has no 64-bit ctz) */
#define PS_PROJMASK_BIT(j) ((ps_projmask_t)(1u << (j)))
#define PS_PROJMASK_ALL(n) ((n) >= 32u ? (ps_projmask_t)0xFFFFFFFFu : (ps_projmask_t)((1u << (n)) - 1u))
#define PS_PROJMASK_CTZ(m) ((unsigned)__builtin_ctz((uint32_t)(m)))
#else
#define PS_PROJMASK_BIT(j) ((ps_projmask_t)1u << (j))
#define PS_PROJMASK_ALL(n) ((n) >= 64u ? ~(ps_projmask_t)0 : (((ps_projmask_t)1u << (n)) - 1u))
#define PS_PROJMASK_CTZ(m) ((unsigned)__builtin_ctzll((unsigned long long)(m)))
#endif
/* A place in the compiled synapse pool: 16 bits on the tile, 32 where the pool is larger. */
#if PS_NET_MAX_SYN <= 65535u && PS_NET_MAX_SYNIDX <= 65535u
typedef uint16_t ps_synidx_t;
#else
typedef uint32_t ps_synidx_t;
#endif
#ifndef PS_NET_PREFETCH
#define PS_NET_PREFETCH 0u
#endif
/* PS_NET_GROUPED (the large profile): a compiled projection keeps each source neuron's synapses
 * grouped by delay, 2 bytes a synapse, and ps_net_on_spikes takes a step's spikes in one delay
 * row at a time, so the additions stay in the cache. The same additions to every ring cell, in
 * the same order, as without it. */
#ifndef PS_NET_GROUPED
#define PS_NET_GROUPED 0
#endif
#ifndef PS_NET_PROF
#define PS_NET_PROF 0
#endif
/* PS_NET_POOL_EXT (docs/18): ps_net_compile may place fixed-probability projections that do not fit
 * the embedded pool in one the caller gives (ps_net_set_pool: on a tile node, its PSRAM). 1 on the
 * tile; 0 in the large profile, whose ps_net_t, ps_proj_t and code are then exactly as before. */
#ifndef PS_NET_POOL_EXT
#  if PS_NET_GROUPED
#    define PS_NET_POOL_EXT 0
#  else
#    define PS_NET_POOL_EXT 1
#  endif
#endif
#if PS_NET_POOL_EXT && PS_NET_GROUPED
#error "PS_NET_POOL_EXT: only the flat format (PS_NET_POOL_FLAT) so far, not with PS_NET_GROUPED"
#endif
#if !PS_NET_GROUPED
typedef struct { char unused; } ps_net_scratch_t;
#endif
#if PS_NET_GROUPED
#ifndef PS_NET_BATCH
#define PS_NET_BATCH 512u           /* spikes taken in together by ps_net_on_spikes */
#endif
#define PS_NET_BATCH_ITEMS (PS_NET_BATCH * 4u + PS_NET_MAX_PROJ)
/* One spike into one projection, while a batch is taken in. */
typedef struct {
    const ps_synidx_t *ix;    /* a synapse list's index entry */
    const uint16_t *cnt;      /* its group sizes, one per delay 0..span */
    const uint16_t *cur;      /* the next group's targets */
    const ps_pop_t *pop;      /* the target population */
    uint32_t n;
    uint32_t due;             /* the step delay 0 lands at */
    ps_q16_t w;
    uint16_t src;
    uint8_t  span, kind, proj;
} ps_net_item_t;
#ifndef PS_NET_BKT
#define PS_NET_BKT (1u << 18)       /* 16-bit words for a batch's synapses, sorted by step and projection */
#endif
#define PS_NET_SCR_ROWS 64u         /* ring steps one batch may spread over, sorted (more: in place) */
#ifndef PS_NET_STRICT
#define PS_NET_STRICT 0             /* 1 (to test it): treat every row as near the limit */
#endif
/* What ps_net_on_spikes works in: one for each thread that calls it, for any of its nets. */
typedef struct {
    ps_net_item_t item[PS_NET_BATCH_ITEMS];
    uint32_t size[PS_NET_SCR_ROWS * PS_NET_MAX_PROJ];
    uint16_t *pos[PS_NET_SCR_ROWS * PS_NET_MAX_PROJ];
    uint16_t bkt[PS_NET_BKT];
    uint32_t touched;                       /* what reading ahead read (so that it is read) */
    uint32_t sorted, in_place, strict_rows; /* batches taken in sorted and in place; sorted rows near the limit, done in place */
    uint32_t empty_rows;                    /* sorted rows nothing landed in, skipped (not bounded) */
    uint64_t prof[4];                       /* PS_NET_PROF: items, lists, sorting, additions */
} ps_net_scratch_t;
#endif
#define PS_NET_BUCKETS   32u        /* projection index: source population -> projections */

/* PS_CONN_RAMP: all-to-all, but source neuron i's weight is weight + i * slope.
 * A linear read-out of a population code (receptive fields ordered by centre). */
typedef enum { PS_CONN_ONE_TO_ONE, PS_CONN_ALL_TO_ALL, PS_CONN_FIXED_PROB, PS_CONN_RAMP } ps_conn_t;

/* A 32-bit integer hash (murmur3 finaliser). Random connectivity and Poisson
 * input are hashes of their coordinates, not draws from a generator: no state,
 * no memory, independent of processing order, identical on every node and on
 * the host. */
static inline uint32_t ps_hash32(uint32_t h) {
    h ^= h >> 16; h *= 0x85EBCA6Bu; h ^= h >> 13; h *= 0xC2B2AE35u; h ^= h >> 16;
    return h;
}
static inline uint32_t ps_hash3(uint32_t a, uint32_t b, uint32_t c) {
    return ps_hash32(a ^ ps_hash32(b ^ ps_hash32(c + 0x9E3779B9u)));
}

typedef struct {
    uint32_t key, mask;       /* source population: matches (spike ^ key) & mask == 0 */
    uint8_t  target;          /* index into net->pops */
    ps_conn_t conn;
    ps_q16_t weight;
    uint16_t delay;           /* steps after the spike is taken in */
    /* PS_CONN_FIXED_PROB: source neuron i -> target j exists iff
     * ps_hash3(seed, i, j) < threshold; its delay is delay + (hash % (span + 1)) */
    uint32_t seed, threshold;
    uint8_t  span;
    /* set by ps_net_compile for fixed-probability projections: source neuron i < src_n has
     * synapses syn[syn_index[i] .. syn_index[i+1]), each target | extra delay << 16
     * (PS_NET_GROUPED: gsyn[syn_index[i] ..) holds span + 1 group sizes, one per extra delay,
     * then the targets, group after group) */
    const ps_synidx_t *syn_index;
    uint16_t src_n;           /* source population size (0: unknown, take PS_POP_MAX) */
    ps_q16_t slope;           /* PS_CONN_RAMP: weight step per source neuron. PS_CONN_ONE_TO_ONE: its offset, a whole
                               * number: source neuron i reaches target neuron i + slope, or nothing if there is none */
    /* A projection that learns (picospinn/plast.h): its state, set up by the caller for src_n
     * sources, the target population's size and its ring. One-to-one, all-to-all, or fixed
     * probability without a delay span; weight is then the most a synapse delivers. */
    ps_plast_t *plast;
#if PS_NET_POOL_EXT
    /* or (ps_net_set_pool) in the external pool: syn_index is 0, the same lists in net->ext.syn. Last,
     * so that an initialiser by position reads as without it. */
    const uint32_t *ext_index;
#endif
} ps_proj_t;

typedef void (*ps_net_emit_fn)(void *ctx, uint32_t key);

#if PS_NET_POOL_EXT
/* A pool for compiled synapses beyond the embedded one, in memory the caller owns (docs/18). */
#define PS_NET_POOL_FLAT 1u          /* entries as syn[]: target | extra delay << 16; 32-bit index offsets */
typedef struct ps_net_pool {
    uint32_t  format;                /* PS_NET_POOL_FLAT */
    uint32_t *syn;                   /* entries ... */
    uint32_t  syn_cap;               /* ... this many */
    uint32_t *index;                 /* (source neurons + 1) per projection placed here: offsets into syn ... */
    uint32_t  index_cap;             /* ... this many */
} ps_net_pool_t;
#endif

typedef struct {
    ps_coord_t here;
    ps_pop_t *pops[PS_NET_MAX_POPS];
    uint8_t npops;
    ps_proj_t proj[PS_NET_MAX_PROJ];
    uint8_t nproj;
    ps_net_emit_fn emit;
    void *ctx;
    bool silenced;            /* drop incoming spikes (stops activity passing through) */
    uint8_t nplast;           /* projections that learn */
    uint8_t stepping;         /* the population ps_net_step_at is stepping now */
    uint32_t spikes_in, spikes_unmatched, spikes_out, last_step_spikes;
    uint32_t spikes_late;      /* arrived too late for their slot; applied at once instead */
    uint32_t spikes_early;     /* stamped as sent more than a step ahead of this node: impossible
                                * while every node keeps up, so the tile has fallen behind real time
                                * and spikes between nodes may not land at their exact steps */
    /* ps_net_compile: synapse lists for fixed-probability projections, and an index
     * from a spike's source population to the projections that can match it */
    bool compiled;
#if PS_NET_GROUPED
    bool batchable;                         /* no projection learns or hashes: ps_net_on_spikes may go row by row */
    bool pop_only;                          /* every projection's mask is the population's: the neuron does not decide a match */
    uint16_t gsyn[2u * PS_NET_MAX_SYN];     /* the same bytes as syn[] would take */
    uint16_t tmp_target[PS_POP_MAX];        /* ps_net_compile: one source neuron's synapses */
    uint8_t  tmp_extra[PS_POP_MAX];
    /* ps_net_hold: a batch's synapses that land at a later step wait here, sorted, until that step */
    uint16_t *held;                         /* held_slots regions of held_cap words, one for each step of the rings; NULL: off */
    uint32_t held_cap, held_slots;
    uint32_t held_fill[PS_DELAY_SLOTS];     /* words waiting for step r, at r & (held_slots - 1) */
    uint64_t held_sum[PS_DELAY_SLOTS];      /* no cell of step r's rows has had more than this added to it, in absolute values, waiting or not */
    bool     held_ring[PS_DELAY_SLOTS];     /* something was added to step r's rows in the rings (they are not all 0) */
    ps_q16_t *held_row[PS_NET_MAX_POPS];    /* a row for each population, for the step released: all 0 between steps */
    uint32_t held_done;                     /* the last step released, if held_began */
    bool     held_began, held_spoiled;      /* held_spoiled: every held_sum is past the limit (spikes came one by one) */
    bool     held_stepped;                  /* the step released has been stepped (its rows are consumed) */
    bool     held_sparse;                   /* lately batches added to few cells of their rows: their synapses wait */
    uint32_t held_wn;                       /* batches, synapses and row cells since that was last judged */
    uint64_t held_wt, held_wc;
    uint32_t held_chunks, held_early, held_full, held_limit;   /* a step's part of a batch: kept; for a step already released; no room; near the limit */
    uint32_t held_touch;                    /* (what reading rows ahead read) */
#else
    uint32_t syn[PS_NET_MAX_SYN];
#endif
    ps_synidx_t syn_index_pool[PS_NET_MAX_SYNIDX];
    ps_synidx_t nsyn, nsynidx;
#if PS_NET_POOL_EXT
    struct ps_net_pool ext;                 /* ps_net_set_pool: none if ext.syn is 0 */
    uint32_t ext_nsyn, ext_nidx;            /* what ps_net_compile placed there */
#endif
    ps_projmask_t bucket[PS_NET_BUCKETS];   /* bit j: projection j's source hashes here */
    ps_projmask_t wild;                     /* projections with non-population masks: always checked */
#if PS_NET_PLASTIC
    ps_projmask_t post[PS_NET_MAX_POPS];    /* bit j: projection j learns, and population k is its target (ps_net_compile):
                                             * what a spike of population k strengthens, found without a walk a spike */
#endif
} ps_net_t;

void ps_net_init(ps_net_t *net, ps_coord_t here, ps_net_emit_fn emit, void *ctx);
int  ps_net_add_pop(ps_net_t *net, ps_pop_t *pop);            /* returns index or -1 */
bool ps_net_add_proj(ps_net_t *net, const ps_proj_t *p);
/* A spike taken in at step `now` (normally: arrived during the previous step). */
void ps_net_on_spike(ps_net_t *net, uint32_t key, uint32_t now);
/* A spike that was SENT at step `sent` (this node's step numbering), taken in at
 * step `now`. Its inputs land at sent + 1 + delay, the same step as if it had
 * arrived exactly one step after it was sent, however early (sent == now) or late
 * it actually arrived. Inputs whose step has already passed land at `now` and are
 * counted in spikes_late. ps_net_on_spike(net, key, now) is the on-time case,
 * sent = now - 1. */
void ps_net_on_spike_sent(ps_net_t *net, uint32_t key, uint32_t sent, uint32_t now);
/* Precompute, at load time: each fixed-probability projection's synapses as a list
 * of (target, extra delay) per source neuron — the same hash, evaluated once, so an
 * incoming spike touches only its real synapses with no hashing — and an index from
 * source population to projections. Call after the last ps_net_add_proj; results
 * are identical with or without it (a projection that does not fit the synapse
 * pool keeps the hashing path). */
void ps_net_compile(ps_net_t *net);
#if PS_NET_POOL_EXT
/* The pool ps_net_compile may use after the embedded one (NULL, or a pool with syn 0: none). It stays
 * the caller's; ps_net_compile writes it from the start each time, so it must not move or be reused
 * while the net runs, and must be given again (or the net compiled again) when it does. */
void ps_net_set_pool(ps_net_t *net, const ps_net_pool_t *pool);
/* What ps_net_compile would need to compile every fixed-probability projection, wherever it goes:
 * synapse entries and index entries, and (per_proj, if not NULL: net->nproj of them) each
 * projection's entries, 0 for one that is not compiled (hashed, learning, or of unknown source size).
 * For a node that sizes its pool by need. It hashes as ps_net_compile does, so it costs as much. */
void ps_net_compiled_size(const ps_net_t *net, uint32_t *entries, uint32_t *index_entries, uint32_t *per_proj);
#endif
/* n spikes, all sent at `sent` and taken in at `now`, in this order: the same as
 * ps_net_on_spike_sent for each in turn. With PS_NET_GROUPED and a scratch (not NULL) they are
 * taken in together, one delay row of the targets' rings at a time, in whatever order is
 * certain to give every ring cell the same value. */
void ps_net_on_spikes(ps_net_t *net, const uint32_t *keys, uint32_t n, uint32_t sent, uint32_t now, ps_net_scratch_t *scratch);
/* PS_NET_GROUPED: let ps_net_on_spikes keep the synapses that land at later steps, sorted by step
 * and projection, in mem (`words` 16-bit words) and add each step's to its rows only when that
 * step comes, so a row is brought from memory once and not at every step until then. The rows get
 * the same values: for every step the net keeps a bound on what its cells can hold, and synapses
 * wait only while no order of additions can reach a cell's limit; otherwise what waits for that
 * step is added at once and the step is done as without this. The rows of a released step with no
 * input in the rings are not the rings' but one row a population (ps_pop_row), which stays in the
 * caches. Batches that add to most cells of their rows do not wait: the rings do better. Call after
 * ps_net_compile. Then
 *  - call ps_net_release(net, t) once the spikes of step t are taken in and before anything else
 *    adds to step t's rows (stimuli), and step t before the next is released;
 *  - let nothing but the net add to the rows of later steps;
 *  - find a row with ps_pop_row.
 * Returns false, and changes nothing, if the net is not one ps_net_on_spikes batches (it learns
 * or hashes) or the memory is too small. */
bool ps_net_hold(ps_net_t *net, uint16_t *mem, uint32_t words);
/* Add everything that waits (ps_net_hold) to the rings now, as when spikes come one by one: a held
 * entry names its projection by its place in net->proj, so this must come first when they move. */
void ps_net_settle(ps_net_t *net);
/* Add what waits for step t to its rows (ps_net_hold). ps_net_step_at does it too, if it was not done. */
void ps_net_release(ps_net_t *net, uint32_t t);
/* A hint, no effect on results: start fetching what ps_net_on_spike_sent(net, key, ...) will
 * read. stage 1: the projections' synapse index entries; stage 2 (later, once those are in):
 * the synapse lists. A host taking in many spikes calls it some spikes ahead. Does nothing
 * unless built with PS_NET_PREFETCH (the large profile). */
void ps_net_prefetch(const ps_net_t *net, uint32_t key, int stage);
/* Run step t for every local population; emits keys for local spikes. */
unsigned ps_net_step(ps_net_t *net, uint32_t t);
/* The same, where the experiment's own step count r differs from the node's t: projections
 * that learn stop changing at their `until`, counted in r. ps_net_step(net, t) is r = t. */
unsigned ps_net_step_at(ps_net_t *net, uint32_t t, uint32_t r);
/* Stop learning (PS_STOP_LEARNING) and/or adaptation (PS_STOP_ADAPT) from the experiment's step r on:
 * every projection that learns has its `until` lowered to r if it is later, every population its
 * adapt_until (neither is ever raised). Called between steps, with r no earlier than the next step to
 * run, it gives what the same blob with those untils at r would have given: each step decides from
 * r < until whether it learns (ps_plast_step) and whether u changes (ps_net_step_at), and nothing is
 * decided from them ahead of time. The caller applies it to every node at once (the host's "stop now":
 * a training phase whose length depends on the run). It changes what is loaded now: a projection or
 * population added later (ps_exp_extend_net) takes its own blob's untils, as a grown blob says. */
#define PS_STOP_LEARNING 1u
#define PS_STOP_ADAPT    2u
void ps_net_stop(ps_net_t *net, uint32_t r, uint32_t what);

#ifdef __cplusplus
}
#endif
#endif
