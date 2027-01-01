/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "picospinn/wscript.h"
#include "picospinn/world.h"
#include <string.h>
#include "picospinn/experiment.h"
#include "picospinn/cold.h"
#include "picospinn/keys.h"
#include "picospinn/mcast.h"
#include "picospinn/synfire.h"

PS_COLD const char *ps_exp_status_str(ps_exp_status_t s) {
    switch (s) {
    case PS_EXP_OK: return "ok";
    case PS_EXP_ERR_SHORT: return "too short";
    case PS_EXP_ERR_MAGIC: return "bad magic";
    case PS_EXP_ERR_LENGTH: return "bad length";
    case PS_EXP_ERR_CRC: return "CRC mismatch";
    case PS_EXP_ERR_RECORD: return "bad record";
    case PS_EXP_ERR_DIMS: return "dimensions do not match the torus";
    case PS_EXP_ERR_TOO_MANY: return "too many for one node: populations, projections in, projections or synapses that learn, stimuli or probes";
    case PS_EXP_ERR_MEMORY: return "not enough neuron memory on one node";
    case PS_EXP_ERR_RING: return "a projection into a running population has a longer delay than its ring holds";
    case PS_EXP_ERR_ROUTES: return "more routes through one node than its routing table holds";
    }
    return "?";
}

PS_COLD uint32_t ps_crc32_more(uint32_t crc, const void *data, uint32_t len) {
    const uint8_t *p = data;
    uint32_t c = ~crc;
    for (uint32_t i = 0; i < len; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}
uint32_t ps_crc32(const void *data, uint32_t len) { return ps_crc32_more(0, data, len); }

/* CRC-32 of the whole blob, bytes in little-endian order, with word 4 (the CRC
 * itself) taken as zero. Independent of host endianness. */
static uint32_t body_crc(const uint32_t *w, uint32_t nwords) {
    uint32_t c = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < nwords; i++) {
        uint32_t v = (i == 4) ? 0u : w[i];
        for (int b = 0; b < 4; b++) {
            c ^= (v >> (8 * b)) & 0xFFu;
            for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
        }
    }
    return ~c;
}

#if PS_EXP_VPROBE
#define REC_MAX (PS_NET_PLASTIC ? PS_REC_WSNAP : PS_REC_MODEL)    /* without learning: as older firmware, a bad record */
#else
#define REC_MAX (PS_NET_PLASTIC ? PS_REC_DATA : PS_REC_MODEL)     /* without learning: as older firmware, a bad record */
#endif
/* the types a blob may hold: up to REC_MAX, and THETA (starting thresholds) wherever adaptive models are */
/* (and SALT, in every build: what an ENV record's draws mix with) */
static inline bool rec_type_ok(uint32_t type) {
    return (type >= 1 && type <= REC_MAX) || type == PS_REC_THETA || type == PS_REC_SALT || type == PS_REC_SCRIPT;
}
static const uint8_t BODY_WORDS[13] = { 0, 6, 4, 4, 2, 7, 1, 7, 8, 0, 3, 0, 0 };   /* WEIGHTS: 2 + a word for every two values; WORLD, DATA: as they say */

/* n of a POP record (low byte in word 0, high byte above refrac in word 5) */
/* A MODEL record's model byte: 1..3, PS_MODEL_UNTIL only with an adaptive model (older firmware refuses it) */
static inline bool model_ok(uint32_t m) {
    const uint32_t k = m & PS_MODEL_MASK;
    return !(m & ~(PS_MODEL_MASK | PS_MODEL_UNTIL)) && k >= 1u && k <= 3u &&
           (!(m & PS_MODEL_UNTIL) || k == PS_MODEL_ALIF || k == PS_MODEL_HOMEO);
}
static inline uint32_t rec_pop_n(const uint32_t *b) { return (b[0] >> 24) | (((b[5] >> 8) & 0xFFu) << 8); }
/* n of an EXTPOP record (low byte in word 0, high byte in bits 16..23 of word 1: 0 before level 12) */
static inline uint32_t rec_ext_n(const uint32_t *b) { return (b[0] >> 24) | (((b[1] >> 16) & 0xFFu) << 8); }
/* neuron of a PROBE record (low byte in bits 24..31, bits 8..11 in bits 20..23) */
static inline uint32_t rec_probe_neuron(const uint32_t *b) { return (b[0] >> 24) | (((b[0] >> 20) & 0xFu) << 8); }
/* A PLAST record's body, by its flags; and its w_min (Q16.16: the last word of a body with a range, else 0). */
static inline uint32_t plast_words(uint32_t flags) { return ((flags & PS_PLAST_REWIRE) ? 11u : 8u) + ((flags & PS_PLAST_RANGE) ? 1u : 0u); }
static inline ps_q16_t plast_w_min(const uint32_t *b) {
    return ((b[0] >> 24) & PS_PLAST_RANGE) ? (ps_q16_t)b[plast_words(b[0] >> 24) - 1u] : 0;
}
/* first of a WEIGHTS record (low 16 bits in word 1, the bits above in word 0's top byte: a rewiring projection
 * may have more than 65536) */
static inline uint32_t weights_first(const uint32_t *b) { return (b[1] & 0xFFFFu) | ((b[0] >> 24) << 16); }

PS_COLD ps_exp_status_t ps_exp_check(const uint32_t *w, uint32_t nwords) {
    if (nwords < PS_EXP_HDR_WORDS) return PS_EXP_ERR_SHORT;
    if (w[0] != PS_EXP_MAGIC) return PS_EXP_ERR_MAGIC;
    if (w[1] < PS_EXP_HDR_WORDS || w[1] > nwords || w[1] > PS_EXP_MAX_WORDS) return PS_EXP_ERR_LENGTH;
    uint32_t len = w[1];
    if (body_crc(w, len) != w[4]) return PS_EXP_ERR_CRC;
    ps_dims_t d = ps_exp_dims(w);
    if (d.w == 0 || d.h == 0 || d.w > 64 || d.h > 64) return PS_EXP_ERR_DIMS;
    uint32_t nrec = w[3] >> 16, i = PS_EXP_HDR_WORDS;
    uint32_t prev = 0, learns = 0;                     /* the record before; the target of the PLAST that WEIGHTS may follow */
    bool salted = false;                               /* (a SALT record: one at most) */
    bool scripts = false;                              /* (SCRIPT records: only with a scripted world) */
    bool ext_big = false;                              /* (an external population of over 255: only without a world, or a live one) */
    const uint32_t *pb = 0;
    for (uint32_t r = 0; r < nrec; r++) {
        if (i >= len) return PS_EXP_ERR_RECORD;
        uint32_t type = w[i] >> 24, body = (w[i] >> 16) & 0xFFu;
        if (!rec_type_ok(type) || i + 1 + body > len) return PS_EXP_ERR_RECORD;
        if (type == PS_REC_THETA) {                     /* 2 words, then count (1 .. 253) offsets */
            if (body < 3) return PS_EXP_ERR_RECORD;     /* (before its words are read: they are inside the body) */
            const uint32_t first = w[i + 2] & 0xFFFFu, count = w[i + 2] >> 16;
            if (count > PS_EXP_THETA_MAX || body != 2u + count || (w[i + 1] >> 24) != 0 || first + count > PS_POP_MAX)
                return PS_EXP_ERR_RECORD;
        } else if (type == PS_REC_SCRIPT) {              /* a scripted world's code: checked with its world, below */
            if (body == 0) return PS_EXP_ERR_RECORD;
            scripts = true;
        } else if (type == PS_REC_SALT) {                /* one word, any value; one record at most */
            if (body != 1u || salted) return PS_EXP_ERR_RECORD;
            salted = true;
        } else if (type == PS_REC_WEIGHTS) {
            if (body < 3 || body != 2u + ((w[i + 2] >> 16) + 1u) / 2u) return PS_EXP_ERR_RECORD;
        } else if (type == PS_REC_WORLD) {
            uint32_t nout = body ? (w[i + 1] >> 8) & 0xFFu : 0xFFu;
            const uint32_t most = body && (w[i + 1] & 0xFFu) == PS_WORLD_LIVE ? PS_EXP_WORLD_OUT : PS_EXP_SCRIPTED_OUT;
            if (nout > most || body < PS_EXP_WORLD_HDR + nout) return PS_EXP_ERR_RECORD;
            /* (a live world's outputs go to the NIB 2 or 3 steps after their spikes: what the controller keeps them for) */
            if (most == PS_EXP_WORLD_OUT && ((w[i + 1] >> 24) < 2u || (w[i + 1] >> 24) > 3u)) return PS_EXP_ERR_RECORD;
            for (uint32_t k = 0; k < nout; k++) {
                uint32_t o = w[i + 1 + PS_EXP_WORLD_HDR + k];
                if ((o & 0xFFu) >= d.w || ((o >> 8) & 0xFFu) >= d.h || (o >> 16) > 15u) return PS_EXP_ERR_RECORD;
            }
        } else if (type == PS_REC_DATA) {
#if PS_EXP_VPROBE
        } else if (type == PS_REC_VPROBE) {
            if (body != 2u || (w[i + 1] >> 24) != 0 || (w[i + 2] & 0xFFFFu) == 0 || (w[i + 2] >> 16) != 0) return PS_EXP_ERR_RECORD;
        } else if (type == PS_REC_WSNAP) {
            if (body != 3u || (w[i + 1] >> 24) != 0 || (w[i + 2] >> 16) == 0 || (w[i + 3] & 0xFFFFu) == 0 || (w[i + 3] >> 16) != 0)
                return PS_EXP_ERR_RECORD;
#endif
        } else if (type == PS_REC_PLAST) {                /* 8 words, 11 with rewiring (flags 8), one more with a range
                                                           * (flags 16): its body first */
            if (body < 8u || body != plast_words(w[i + 1] >> 24)) return PS_EXP_ERR_RECORD;
        } else if (body != BODY_WORDS[type] && !((type == PS_REC_PROJ || type == PS_REC_STIM) && body == BODY_WORDS[type] + 1u))
            return PS_EXP_ERR_RECORD;                   /* (PROJ and STIM: a 5th word, its own seed, may follow) */
        const uint32_t *b = &w[i + 1];
        /* every node and population field must fit the torus and the key (a probe's
         * population number is bits 16..19; bits 20..23 carry its neuron's high bits) */
        uint32_t popf = (b[0] >> 16) & (type == PS_REC_PROBE ? 0x0Fu : 0xFFu);
        if (type != PS_REC_WORLD && type != PS_REC_DATA && type != PS_REC_SALT && type != PS_REC_SCRIPT &&   /* (those begin with other things) */
            ((b[0] & 0xFFu) >= d.w || ((b[0] >> 8) & 0xFFu) >= d.h || popf > PS_MC_POP_MASK))
            return PS_EXP_ERR_RECORD;
        if (type == PS_REC_PROJ) {
            uint32_t conn = b[0] >> 24, p = b[1] >> 24, delay = b[3] & 0xFFu, span = (b[3] >> 8) & 0xFFu;
            if ((b[1] & 0xFFu) >= d.w || ((b[1] >> 8) & 0xFFu) >= d.h ||
                ((b[1] >> 16) & 0x7Fu) > PS_MC_POP_MASK ||
                conn > PS_CONN_RAMP || ((b[3] >> 16) != 0 && conn != PS_CONN_RAMP && conn != PS_CONN_ONE_TO_ONE) || delay + span >= PS_DELAY_SLOTS ||
                (conn == PS_CONN_FIXED_PROB) != (p != 0) || (conn != PS_CONN_FIXED_PROB && span != 0))
                return PS_EXP_ERR_RECORD;
        }
        if (type == PS_REC_STIM && (b[0] >> 24) > (PS_NET_PLASTIC ? 3u : 2u)) return PS_EXP_ERR_RECORD;
        if (type == PS_REC_MODEL && !model_ok(b[0] >> 24)) return PS_EXP_ERR_RECORD;
        if (type == PS_REC_POP && (rec_pop_n(b) == 0 || rec_pop_n(b) > PS_POP_MAX || (b[5] >> 17) != 0))
            return PS_EXP_ERR_RECORD;
        if (type == PS_REC_PROBE && rec_probe_neuron(b) >= PS_POP_MAX) return PS_EXP_ERR_RECORD;
        if (type == PS_REC_EXTPOP) {
            if (rec_ext_n(b) == 0 || rec_ext_n(b) > PS_POP_MAX || (b[1] >> 24) != 0) return PS_EXP_ERR_RECORD;
            ext_big |= rec_ext_n(b) > 255u;
        }
        if (type == PS_REC_PLAST) {                      /* right after the projection it makes learn */
            if (prev != PS_REC_PROJ || (pb[0] & 0xFFFFFFu) != (b[0] & 0xFFFFFFu) || (pb[0] >> 24) == PS_CONN_RAMP ||
                (pb[3] >> 16) != 0 ||                           /* (a one-to-one at an offset does not learn) */
                ((pb[3] >> 8) & 0xFFu) != 0 || (b[0] >> 24) > 31u ||
                (b[1] & 0xFFFFu) > PS_PLAST_G1 || (b[1] >> 16) > PS_PLAST_G1 ||
                (b[3] & 0xFFFFu) > (b[3] >> 16) || (b[3] >> 16) > PS_PLAST_G1 || b[5] > 0xFFFFu || (b[5] && !((b[0] >> 24) & PS_PLAST_REWARD)) ||
                b[6] > PS_PLAST_MAX_SRC * PS_PLAST_G1 || b[7] > 0xFFFFu || !b[6] != !b[7] || (b[6] && (pb[0] >> 24) == PS_CONN_ONE_TO_ONE))
                return PS_EXP_ERR_RECORD;
            if (((b[0] >> 24) & PS_PLAST_REWIRE) &&           /* rewiring: all-to-all, no fixed total, a rule that makes sense */
                ((pb[0] >> 24) != PS_CONN_ALL_TO_ALL || b[6] || (b[8] & 0xFFFFu) == 0 || (b[8] >> 16) == 0 ||
                 (b[9] & 0xFFFFu) > PS_PLAST_G1 || (b[9] >> 16) > PS_PLAST_G1 || b[10] > PS_REWIRE_ACTIVE))
                return PS_EXP_ERR_RECORD;
            if (((b[0] >> 24) & PS_PLAST_RANGE) &&            /* a range: w_min below the weight, their difference a Q16.16 */
                ((int64_t)(ps_q16_t)pb[2] - plast_w_min(b) <= 0 || (int64_t)(ps_q16_t)pb[2] - plast_w_min(b) > INT32_MAX))
                return PS_EXP_ERR_RECORD;
            learns = (b[0] & 0xFFFFFFu) | 0x80000000u;
        } else if (type == PS_REC_WEIGHTS) {
            if ((prev != PS_REC_PLAST && prev != PS_REC_WEIGHTS) || ((b[0] & 0xFFFFFFu) | 0x80000000u) != learns ||
                weights_first(b) + (b[1] >> 16) > PS_PLAST_MAX_SRC * PS_PLAST_MAX_TGT) return PS_EXP_ERR_RECORD;
        } else if (type == PS_REC_WPROBE) {
            if ((b[0] >> 24) != 0 || (b[2] >> 16) == 0) return PS_EXP_ERR_RECORD;
        }
        prev = type; pb = b;
        i += 1 + body;
    }
    if (i != len) return PS_EXP_ERR_RECORD;
    /* a scripted world's programs: all there, and every instruction one the interpreter can run safely
     * (wscript.h); SCRIPT records only with one */
    uint32_t nw = 0;
    const uint32_t *wb = ps_exp_world(w, &nw);
    bool scripted = wb && (wb[0] & 0xFFu) == PS_WORLD_SCRIPT;
    /* (a world that makes its own spikes numbers a population's neurons in 8 bits: ps_world_fires) */
    if (ext_big && ((wb && (wb[0] & 0xFFu) != PS_WORLD_LIVE) || ps_exp_env(w))) return PS_EXP_ERR_RECORD;
    if (scripts && !scripted) return PS_EXP_ERR_RECORD;
    if (scripted) {
        uint32_t nout = (wb[0] >> 8) & 0xFFu;
        ps_wscript_t s;
        if (!ps_wscript_find(w, wb + PS_EXP_WORLD_HDR + nout, nw - PS_EXP_WORLD_HDR - nout, nout, &s)) return PS_EXP_ERR_RECORD;
    }
    return PS_EXP_OK;
}

/* Record cursor over a checked blob. */
typedef struct { const uint32_t *w; uint32_t i, r, n; } cur_t;
static cur_t cur_begin(const uint32_t *w) { return (cur_t){ w, PS_EXP_HDR_WORDS, 0, w[3] >> 16 }; }
/* Advance to the next record; *type and *body describe it. */
static bool cur_next(cur_t *c, uint32_t *type, const uint32_t **body, uint32_t *at) {
    if (c->r >= c->n) return false;
    *type = c->w[c->i] >> 24; *body = &c->w[c->i + 1]; if (at) *at = c->i;
    c->i += 1u + ((c->w[c->i] >> 16) & 0xFFu); c->r++;
    return true;
}
/* A PROJ's or STIM's seed: its own 5th word if it has one (the network's, wherever it is placed, under any experiment
 * id), else as ever, from the experiment's id and where it is (dflt). b is the record's body: its head word is b[-1]. */
static uint32_t rec_seed(const uint32_t *b, uint32_t dflt) {
    return ((b[-1] >> 16) & 0xFFu) > 4u ? b[4] : dflt;
}
static bool at_node(const uint32_t *b, ps_coord_t here) {
    return (b[0] & 0xFFu) == here.x && ((b[0] >> 8) & 0xFFu) == here.y;
}

static int local_index(const ps_exp_local_t *local, uint8_t npops, uint8_t pop_id) {
    for (uint8_t k = 0; k < npops; k++) if (local->pop_ids[k] == pop_id) return k;
    return -1;
}

/* The longest delay (plus span) of this node's projections into population pop_id. */
static uint32_t max_delay_into(const uint32_t *w, ps_coord_t here, uint8_t pop_id) {
    uint32_t type, m = 0; const uint32_t *b;
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, 0);) {
        if (type != PS_REC_PROJ || !at_node(b, here) || ((b[0] >> 16) & 0xFFu) != pop_id) continue;
        uint32_t d = (b[3] & 0xFFu) + ((b[3] >> 8) & 0xFFu);
        if (d > m) m = d;
    }
    return m;
}

#if PS_NET_POOL_EXT
/* Compile the net, with what the weights' pool has left after them (a node with PSRAM) for the
 * compiled synapses that do not fit the net's own (docs/18). Every build, extend, undo and shrink
 * compiles from the start, so whatever the pool held before (weights allocated over it since) is dead. */
static PS_COLD void compile_net(ps_net_t *net, const ps_exp_local_t *local) {
    ps_net_pool_t pool = { 0 };
    if (local->syn_mem && local->syn_bytes > local->syn_used) {
        uintptr_t at = ((uintptr_t)local->syn_mem + local->syn_used + 3u) & ~(uintptr_t)3u;
        uintptr_t end = ((uintptr_t)local->syn_mem + local->syn_bytes) & ~(uintptr_t)3u;
        uint32_t words = end > at ? (uint32_t)((end - at) / 4u) : 0u;
        /* an eighth for the index: (sources + 1) a projection, at most every projection from the largest population */
        uint32_t iw = words / 8u, imax = PS_NET_MAX_PROJ * (PS_POP_MAX + 1u);
        if (iw > imax) iw = imax;
        if (words > iw + 16u) {
            pool.format = PS_NET_POOL_FLAT;
            pool.index = (uint32_t *)at; pool.index_cap = iw;
            pool.syn = pool.index + iw; pool.syn_cap = words - iw;
        }
    }
    ps_net_set_pool(net, &pool);
    ps_net_compile(net);
}
/* Before an extend allocates in the weights' pool, where the external lists lie after the weights:
 * those lists may be overwritten, so their projections hash (the same synapses, the same results)
 * until compile_net places them again. An extend that fails part-way is then safe however long the
 * net runs before it is undone. */
static PS_COLD void forget_ext(ps_net_t *net) {
    for (unsigned j = 0; j < net->nproj; j++) net->proj[j].ext_index = 0;
    ps_net_set_pool(net, 0);
}
#else
#define compile_net(net, local) ps_net_compile(net)
#endif

/* A PROJ record (b, with the cursor c just past it) into net: the projection, and if the next
 * record is its PLAST, its learning state from local's memory (and any WEIGHTS after that).
 * *ordinal_p counts PLAST records so far in the blob; *plast_syn_p the synapses that learn here.
 * Shared by ps_exp_build_net and ps_exp_extend_net, so that a projection added to a running node is
 * built as it would be there from the start. */
static PS_COLD ps_exp_status_t proj_from(const uint32_t *w, cur_t c, const uint32_t *b, int t, ps_net_t *net, ps_exp_local_t *local,
                                 uint32_t *ordinal_p, uint32_t *plast_syn_p) {
#if PS_NET_PLASTIC
    uint32_t ordinal = *ordinal_p, plast_syn = *plast_syn_p;
#else
    (void)ordinal_p; (void)plast_syn_p;
#endif
    /* the source population's size, from its POP record (bounds the synapse lists) */
    uint16_t src_n = 0;
    {
        uint32_t type2; const uint32_t *b2;
        for (cur_t c2 = cur_begin(w); cur_next(&c2, &type2, &b2, 0);) {
            uint32_t me = b2[0] & 0xFFFFFFu;
            if (type2 == PS_REC_EXTPOP) me |= PS_EXP_EXT_FLAG << 16;
            else if (type2 != PS_REC_POP) continue;
            if (me == (b[1] & 0xFFFFFFu))
                src_n = (uint16_t)(type2 == PS_REC_POP ? rec_pop_n(b2) : rec_ext_n(b2));
        }
    }
    ps_proj_t pr = {
        .src_n = src_n,
        .key = ps_mc_key((uint8_t)(b[1] & 0xFFu), (uint8_t)((b[1] >> 8) & 0xFFu), (uint8_t)((b[1] >> 23) & 1u),
                        (uint8_t)((b[1] >> 16) & 0x7Fu), 0),
        .mask = PS_MC_POP_KEYMASK, .target = (uint8_t)t,
        .conn = (ps_conn_t)((b[0] >> 24) & 0xFFu), .weight = (ps_q16_t)b[2], .delay = (uint16_t)(b[3] & 0xFFu),
        .seed = rec_seed(b, ps_hash3(w[2], b[0], b[1] & 0xFFFFFFu)), .threshold = (b[1] >> 24) << 24,
        .span = (uint8_t)((b[3] >> 8) & 0xFFu), .slope = (ps_q16_t)(int16_t)(b[3] >> 16) };
#if PS_NET_PLASTIC
    cur_t c2 = c; uint32_t type2; const uint32_t *p;
    if (cur_next(&c2, &type2, &p, 0) && type2 == PS_REC_PLAST) {   /* this projection learns */
        ps_pop_t *pop = &local->pops[t];
        bool dense = pr.conn != PS_CONN_ONE_TO_ONE;
        if (local->nplast >= PS_EXP_MAX_PLAST || src_n == 0 || src_n > PS_PLAST_MAX_SRC || pop->n > PS_PLAST_MAX_TGT)
            return PS_EXP_ERR_TOO_MANY;
        bool reward = ((p[0] >> 24) & PS_PLAST_REWARD) != 0;           /* an eligibility too: it counts twice */
        const bool rewires = ((p[0] >> 24) & PS_PLAST_REWIRE) != 0, eager = p[6] != 0 || rewires;   /* (a column at a time) */
        const bool store = rewires && !PS_PLAST_REWIRE_DENSE;           /* rewiring keeps only what it holds (docs/20) */
        bool lazy = ps_plast_is_lazy(dense, eager);                      /* rows brought up to date when needed */
        const uint16_t rw_k = (uint16_t)(rewires ? p[8] & 0xFFFFu : 0u);
        const uint32_t cap = ps_plast_rw_cap(src_n, rw_k);
        /* what counts against the limits: the synapses kept (rewiring's store: its slots) */
        uint32_t nsyn = store ? (uint32_t)pop->n * cap : PS_PLAST_NSYN(src_n, pop->n, dense);
        uint32_t need = store ? ps_plast_rw_bytes(src_n, pop->n, pop->slots, cap, reward)
                              : ps_plast_block_bytes(src_n, pop->n, pop->slots, dense, reward, eager);
        const uint32_t node_max = local->plast_syn_max ? local->plast_syn_max : PS_EXP_MAX_PLAST_SYN;
        if (nsyn > (eager && !store ? PS_PLAST_EAGER_MAX_SYN : PS_PLAST_MAX_SYN) || plast_syn + (reward ? 2u : 1u) * nsyn > node_max)
            return PS_EXP_ERR_TOO_MANY;
        ps_plast_t *pl = &local->plast[local->nplast];
        uint8_t *at = (uint8_t *)local->mem + local->mem_used;
        if (local->syn_mem && local->syn_bytes) {                   /* the weights in their own pool */
            uint32_t hot = 4u * (store ? ps_plast_rw_hot_words(src_n, pop->n, pop->slots)
                                 : lazy ? ps_plast_lazy_hot_words(src_n, pop->n, pop->slots, reward) : PS_PLAST_HOT_WORDS(src_n, pop->n, pop->slots));
            uint32_t syn = 4u * (store ? ps_plast_rw_syn_words(pop->n, cap, reward) : PS_PLAST_SYN_WORDS(src_n, pop->n, dense, reward));
            /* in the first place while they fit there, each projection's whole; else in the pool */
            const bool first = local->syn_first && local->syn_first_used + syn <= local->syn_first_bytes;
            uint8_t *sat = first ? (uint8_t *)local->syn_first + local->syn_first_used : (uint8_t *)local->syn_mem + local->syn_used;
            if (local->mem_used + hot > local->mem_bytes || (!first && local->syn_used + syn > local->syn_bytes)) return PS_EXP_ERR_MEMORY;
            if (!(store ? ps_plast_init_rewire(pl, src_n, pop->n, pop->slots, reward, rw_k, at, hot, sat, syn)
                  : lazy ? ps_plast_init_lazy(pl, src_n, pop->n, pop->slots, reward, at, hot, sat, syn)
                         : ps_plast_init_split(pl, src_n, pop->n, pop->slots, dense, reward, at, hot, sat, syn))) return PS_EXP_ERR_MEMORY;
            local->mem_used += hot;
            if (first) local->syn_first_used += syn; else local->syn_used += syn;
        } else {
            if (local->mem_used + need > local->mem_bytes) return PS_EXP_ERR_MEMORY;
            if (!(store ? ps_plast_init_rewire(pl, src_n, pop->n, pop->slots, reward, rw_k, at, need, 0, 0)
                  : lazy ? ps_plast_init_lazy(pl, src_n, pop->n, pop->slots, reward, at, need, 0, 0)
                         : (reward ? ps_plast_init_reward : ps_plast_init)(pl, src_n, pop->n, pop->slots, dense, at, need)))
                return PS_EXP_ERR_MEMORY;
            local->mem_used += need;
        }
        plast_syn += (reward ? 2u : 1u) * nsyn;
        pl->d_e = (uint16_t)p[5];
        if (pr.conn == PS_CONN_FIXED_PROB) ps_plast_sparse(pl, pr.seed, pr.threshold);
        pl->flags = (uint8_t)(p[0] >> 24); pl->w_min = plast_w_min(p);
        pl->a_plus = (uint16_t)p[1]; pl->a_minus = (uint16_t)(p[1] >> 16);
        pl->d_plus = (uint16_t)p[2]; pl->d_minus = (uint16_t)(p[2] >> 16);
        pl->until = p[4];
        pl->norm_total = p[6]; pl->norm_every = (uint16_t)p[7];
        ps_plast_prepare(pl);
        if (rewires) {                                               /* each target's first synapses; the rest absent */
            pl->rw_k = rw_k; pl->rw_every = (uint16_t)(p[8] >> 16);
            pl->rw_prune = (uint16_t)(p[9] & 0xFFFFu); pl->rw_start = (uint16_t)(p[9] >> 16);
            pl->rw_choose = (uint8_t)p[10];
            pl->rw_seed = ps_hash32(pr.seed ^ 0x72657769u);
            ps_plast_rewire_init(pl);                                /* (before the starting weights: it only says which there are) */
        }
        uint32_t lo = p[3] & 0xFFFFu, hi = p[3] >> 16;
        if (pl->rs_cap) {                                            /* each held synapse draws as it would dense: by its place there */
            const uint16_t *const src = ps_plast_rw_src(pl), *const held = ps_plast_rw_n(pl);
            for (uint32_t j = 0; j < pl->tgt_n; j++)
                for (uint32_t q = 0; q < held[j]; q++) {
                    const uint32_t s = (uint32_t)src[j * pl->rs_cap + q] * pl->tgt_n + j;
                    pl->g[j * pl->rs_cap + q] = (uint16_t)(lo + (hi > lo ? ps_hash3(pr.seed, 0x57u, s) % (hi - lo + 1u) : 0u));
                }
        } else {
            for (uint32_t s = 0; s < pl->nsyn; s++)
                if (pl->g[s] != PS_PLAST_ABSENT) pl->g[s] = (uint16_t)(lo + (hi > lo ? ps_hash3(pr.seed, 0x57u, s) % (hi - lo + 1u) : 0u));
        }
        /* Any starting weights written out in full. Rewiring's say which synapses there are: those taken away
         * first, then the rest, so that a target never holds more than it may on the way (its records must be
         * in order and not overlap, as the tools write them). */
        for (unsigned pass = rewires ? 0u : 1u; pass < 2u; pass++) {
            cur_t c3 = c2;
            uint32_t end = 0;
            while (cur_next(&c3, &type2, &p, 0) && type2 == PS_REC_WEIGHTS) {
                uint32_t first = weights_first(p), count = p[1] >> 16;
                if (first + count > pl->nsyn || (rewires && first < end)) return PS_EXP_ERR_RECORD;
                end = first + count;
                for (uint32_t k = 0; k < count; k++) {
                    uint32_t g = (p[2 + k / 2u] >> (16u * (k & 1u))) & 0xFFFFu;
                    if (rewires) {
                        if ((g == PS_PLAST_ABSENT) != (pass == 0u)) continue;
                        const uint32_t sk = first + k;                   /* (all-to-all: source * targets + target) */
                        if (!ps_plast_rw_put(pl, (uint16_t)(sk / pl->tgt_n), (uint16_t)(sk % pl->tgt_n), (uint16_t)g))
                            return PS_EXP_ERR_RECORD;                    /* more than rw_k onto that target */
                    } else if (pl->g[first + k] != PS_PLAST_ABSENT) pl->g[first + k] = (uint16_t)(g > PS_PLAST_G1 ? PS_PLAST_G1 : g);
                }
            }
        }
        local->plast_ordinal[local->nplast] = (uint16_t)ordinal++;
        local->plast_pop[local->nplast] = local->pop_ids[t];
        local->nplast++;
        pr.plast = pl;
    }
#endif
    if (!ps_net_add_proj(net, &pr)) return PS_EXP_ERR_TOO_MANY;
#if PS_NET_PLASTIC
    *ordinal_p = ordinal; *plast_syn_p = plast_syn;
#endif
    return PS_EXP_OK;
}

#if PS_NET_PLASTIC
/* A WPROBE record into local's weight probes. */
static PS_COLD ps_exp_status_t wprobe_from(const uint32_t *b, ps_exp_local_t *local) {
    uint32_t pre = b[1] & 0xFFFFu, post = b[1] >> 16, which = b[2] & 0xFFFFu;
    int k = -1;
    for (uint8_t j = 0; j < local->nplast; j++) if (local->plast_ordinal[j] == which) k = j;
    if (k < 0 || ps_plast_get(&local->plast[k], (uint16_t)pre, (uint16_t)post) == PS_PLAST_ABSENT) return PS_EXP_ERR_RECORD;
    if (local->nwprobe >= PS_EXP_MAX_WPROBES) return PS_EXP_ERR_TOO_MANY;
    local->wprobe[local->nwprobe++] = (ps_wprobe_t){ (uint8_t)k, local->plast_pop[k], (uint16_t)which, (uint16_t)pre, (uint16_t)post, (uint16_t)(b[2] >> 16) };
    return PS_EXP_OK;
}
#endif

PS_COLD ps_exp_status_t ps_exp_build_net(const uint32_t *w, ps_coord_t here, ps_net_t *net, ps_exp_local_t *local) {
    uint32_t type; const uint32_t *b;
    local->nstim = 0;
    local->mem_used = 0;
    local->syn_used = 0; local->syn_first_used = 0;
    uint32_t ordinal = 0, plast_syn = 0;               /* PLAST records so far, on any node; synapses that learn here */
#if PS_NET_PLASTIC
    local->nplast = 0;
    local->nwprobe = 0;
#endif
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, 0);) {
        if (type != PS_REC_POP || !at_node(b, here)) continue;
        if (net->npops >= PS_EXP_MAX_POPS_PER_NODE || net->npops >= PS_NET_MAX_POPS) return PS_EXP_ERR_TOO_MANY;
        uint32_t n = rec_pop_n(b);
        if (n == 0 || n > PS_POP_MAX) return PS_EXP_ERR_RECORD;
        ps_lif_params_t p = { (ps_q16_t)b[1], (ps_q16_t)b[2], (ps_q16_t)b[3], (ps_q16_t)b[4], (uint8_t)b[5] };
        uint8_t k = net->npops;
        local->pop_ids[k] = (uint8_t)((b[0] >> 16) & 0xFFu);
        uint16_t slots = ps_pop_slots_for(max_delay_into(w, here, local->pop_ids[k]));
        uint32_t need = PS_POP_BYTES(n, slots);
        if (!local->mem || local->mem_used + need > local->mem_bytes) return PS_EXP_ERR_MEMORY;
        if (!ps_pop_init(&local->pops[k], local->pop_ids[k], (uint16_t)n, &p, slots,
                         (uint8_t *)local->mem + local->mem_used, need)) return PS_EXP_ERR_MEMORY;
        local->mem_used += need;
        local->pops[k].resets = (b[5] & PS_POP_RESETS) != 0;
        if (ps_net_add_pop(net, &local->pops[k]) < 0) return PS_EXP_ERR_TOO_MANY;
    }
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, 0);) {
        if (type != PS_REC_MODEL || !at_node(b, here)) continue;
        int k = local_index(local, net->npops, (uint8_t)((b[0] >> 16) & 0xFFu));
        if (k < 0) return PS_EXP_ERR_RECORD;
        ps_q16_t prm[PS_MODEL_PARAMS];
        for (unsigned j = 0; j < PS_MODEL_PARAMS; j++) prm[j] = (ps_q16_t)b[1 + j];
        const uint32_t m = b[0] >> 24;
        ps_pop_set_model(&local->pops[k], (uint8_t)(m & PS_MODEL_MASK), prm);
        if (local->pops[k].resets && local->pops[k].model == PS_MODEL_IZHIKEVICH)
            return PS_EXP_ERR_RECORD;                       /* (resets: a neuron with a refractory count) */
        local->pops[k].adapt_until = (m & PS_MODEL_UNTIL) ? b[5] : PS_ADAPT_NEVER;   /* (p4) */
    }
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, 0);) {    /* starting thresholds (a trained copy's) */
        if (type != PS_REC_THETA || !at_node(b, here)) continue;
        int k = local_index(local, net->npops, (uint8_t)((b[0] >> 16) & 0xFFu));
        if (k < 0) return PS_EXP_ERR_RECORD;
        ps_pop_t *p = &local->pops[k];
        const uint32_t first = b[1] & 0xFFFFu, count = b[1] >> 16;
        if ((p->model != PS_MODEL_ALIF && p->model != PS_MODEL_HOMEO) || first + count > p->n) return PS_EXP_ERR_RECORD;
        for (uint32_t i = 0; i < count; i++) p->u[first + i] = (ps_q16_t)b[2 + i];
    }
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, 0);) {
#if PS_NET_PLASTIC
        if (type == PS_REC_PLAST && !at_node(b, here)) ordinal++;       /* another node's: only counted */
#endif
        if ((type != PS_REC_PROJ && type != PS_REC_STIM) || !at_node(b, here)) continue;
        int t = local_index(local, net->npops, (uint8_t)((b[0] >> 16) & 0xFFu));
        if (t < 0) return PS_EXP_ERR_RECORD;                 /* targets a population this node lacks */
        if (type == PS_REC_PROJ) {
            ps_exp_status_t st = proj_from(w, c, b, t, net, local, &ordinal, &plast_syn);
            if (st != PS_EXP_OK) return st;
        } else {
            if (local->nstim >= PS_EXP_MAX_STIM) return PS_EXP_ERR_TOO_MANY;
            local->stim[local->nstim++] = (ps_stim_t){ .pop_index = (uint8_t)t, .kind = (uint8_t)(b[0] >> 24),
                .at = b[1], .period = b[2], .seed = rec_seed(b, ps_hash3(w[2], b[0], 0x57u)), .weight = (ps_q16_t)b[3] };
        }
    }
#if PS_NET_PLASTIC
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, 0);) {
        if (type != PS_REC_WPROBE || !at_node(b, here)) continue;
        ps_exp_status_t st = wprobe_from(b, local);
        if (st != PS_EXP_OK) return st;
    }
#endif
    compile_net(net, local);
    return PS_EXP_OK;
}

PS_COLD int ps_exp_build_routes(const uint32_t *w, ps_coord_t here, ps_router_t *rt) {
    ps_dims_t d = ps_exp_dims(w);
    uint32_t type, type2, at, at2; const uint32_t *b, *b2;
    int added = 0;
    /* each distinct source population (first projection from it, in record order);
     * its destinations are the target nodes of every projection from it */
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, &at);) {
        if (type != PS_REC_PROJ) continue;
        uint32_t src = b[1] & 0xFFFFFFu;
        bool seen = false;
        ps_nodeset_t dests = { { 0 } };
        for (cur_t c2 = cur_begin(w); cur_next(&c2, &type2, &b2, &at2);) {
            if (type2 != PS_REC_PROJ || (b2[1] & 0xFFFFFFu) != src) continue;
            if (at2 < at) { seen = true; break; }
            ps_coord_t t = { (uint8_t)(b2[0] & 0xFFu), (uint8_t)((b2[0] >> 8) & 0xFFu) };
            if (t.x >= d.w || t.y >= d.h || ps_node_index(t, d) >= PS_MAX_NODES) return -1;
            ps_nodeset_add(&dests, ps_node_index(t, d));
        }
        if (seen) continue;
        ps_coord_t s = { (uint8_t)(src & 0xFFu), (uint8_t)((src >> 8) & 0xFFu) };
        if (s.x >= d.w || s.y >= d.h) return -1;
        uint32_t key = ps_mc_key(s.x, s.y, (uint8_t)((src >> 23) & 1u), (uint8_t)((src >> 16) & 0x7Fu), 0);
        uint8_t plus = ps_mcast_route_set(s, here, d, &dests, false);
        uint8_t minus = ps_mcast_route_set(s, here, d, &dests, true);
        if (plus == minus) {                              /* no ties on this tree here: one entry */
            if (plus) {
                if (!ps_rt_add(rt, key, PS_MC_POP_KEYMASK, plus)) return -1;
                added++;
            }
        } else {                                          /* even neurons tie +, odd neurons tie - */
            if (plus) {
                if (!ps_rt_add(rt, key, PS_MC_POP_KEYMASK | 1u, plus)) return -1;
                added++;
            }
            if (minus) {
                if (!ps_rt_add(rt, key | 1u, PS_MC_POP_KEYMASK | 1u, minus)) return -1;
                added++;
            }
        }
    }
    return added;
}

PS_COLD unsigned ps_exp_ext_pops(const uint32_t *w, ps_ext_pop_t *ext, unsigned max) {
    uint32_t type; const uint32_t *b; unsigned n = 0;
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, 0);) {
        if (type != PS_REC_EXTPOP || n >= max) continue;
        ext[n++] = (ps_ext_pop_t){ .at = { (uint8_t)(b[0] & 0xFFu), (uint8_t)((b[0] >> 8) & 0xFFu) },
            .pop = (uint8_t)((b[0] >> 16) & 0xFFu), .n = (uint16_t)rec_ext_n(b),
            .channel = (uint8_t)(b[1] & 0xFFu), .kind = (uint8_t)((b[1] >> 8) & 0xFFu) };
    }
    return n;
}

PS_COLD unsigned ps_exp_probes(const uint32_t *w, ps_coord_t here, const ps_exp_local_t *local, uint8_t npops,
                       ps_probe_t *out, unsigned max) {
    uint32_t type; const uint32_t *b; unsigned n = 0;
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, 0);) {
        if (type != PS_REC_PROBE || !at_node(b, here) || n >= max) continue;
        uint8_t id = (uint8_t)((b[0] >> 16) & 0x0Fu);
        int k = local_index(local, npops, id);
        uint16_t neuron = (uint16_t)rec_probe_neuron(b);
        if (k < 0 || neuron >= local->pops[k].n) continue;
        out[n++] = (ps_probe_t){ (uint8_t)k, id, neuron };
    }
    return n;
}

#if PS_EXP_VPROBE
PS_COLD unsigned ps_exp_vprobes(const uint32_t *w, ps_coord_t here, const ps_exp_local_t *local, uint8_t npops,
                                ps_vprobe_t *out, unsigned max) {
    uint32_t type; const uint32_t *b; unsigned n = 0;
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, 0);) {
        if (type != PS_REC_VPROBE || !at_node(b, here) || n >= max) continue;
        uint8_t id = (uint8_t)((b[0] >> 16) & 0xFFu);
        int k = local_index(local, npops, id);
        bool again = false;
        for (unsigned j = 0; j < n; j++) again |= out[j].pop_id == id;
        if (k < 0 || again) continue;
        out[n++] = (ps_vprobe_t){ (uint8_t)k, id, (uint16_t)(b[1] & 0xFFFFu) };
    }
    return n;
}
#if PS_NET_PLASTIC
PS_COLD unsigned ps_exp_wsnaps(const uint32_t *w, ps_coord_t here, const ps_exp_local_t *local, ps_wsnap_t *out, unsigned max) {
    uint32_t type; const uint32_t *b; unsigned n = 0;
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, 0);) {
        if (type != PS_REC_WSNAP || !at_node(b, here) || n >= max) continue;
        const uint16_t which = (uint16_t)(b[1] & 0xFFFFu);
        int k = -1;
        for (uint8_t j = 0; j < local->nplast; j++) if (local->plast_ordinal[j] == which) k = j;
        bool again = false;
        for (unsigned j = 0; j < n; j++) again |= out[j].ordinal == which;
        if (k < 0 || again || local->plast_pop[k] != ((b[0] >> 16) & 0xFFu)) continue;
        out[n++] = (ps_wsnap_t){ (uint8_t)k, local->plast_pop[k], which, (uint16_t)(b[1] >> 16), (uint16_t)(b[2] & 0xFFFFu) };
    }
    return n;
}
#endif
#endif

/* ---- growing a running experiment (experiment.h) ---- */

/* Records that belong to one node (body word 0 names it), against those every node shares. */
static PS_COLD bool own_record(uint32_t type) {
    switch (type) {
    case PS_REC_POP: case PS_REC_PROJ: case PS_REC_STIM: case PS_REC_PROBE: case PS_REC_MODEL:
    case PS_REC_PLAST: case PS_REC_WEIGHTS: case PS_REC_WPROBE: case PS_REC_THETA:
#if PS_EXP_VPROBE
    case PS_REC_VPROBE: case PS_REC_WSNAP:
#endif
        return true;
    default:
        return false;
    }
}

PS_COLD void ps_exp_node_sigs(const uint32_t *w, uint64_t *sig) {
    const ps_dims_t d = ps_exp_dims(w);
    const uint32_t nn = (uint32_t)d.w * d.h;
    for (uint32_t i = 0; i < nn; i++) sig[i] = 0;
    uint32_t type; const uint32_t *b; uint32_t at;
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, &at);) {
        if (!own_record(type)) continue;
        const uint32_t x = b[0] & 0xFFu, y = (b[0] >> 8) & 0xFFu;
        if (x >= d.w || y >= d.h) continue;
        uint64_t *h = &sig[ps_node_index((ps_coord_t){ (uint8_t)x, (uint8_t)y }, d)];
        if (*h == 0) *h = 0xCBF29CE484222325ull;                     /* FNV-1a over the record, its header word included */
        const uint32_t nb = (w[at] >> 16) & 0xFFu;
        for (uint32_t k = 0; k <= nb; k++) {
            uint32_t v = w[at + k];
            for (int byte = 0; byte < 4; byte++, v >>= 8) { *h ^= v & 0xFFu; *h *= 0x100000001B3ull; }
        }
        if (*h == 0) *h = 1;                                         /* 0 is kept for "nothing here" */
    }
}

/* The next record of a kind (or, with kind 0, the next that is not a node's own). */
static PS_COLD bool next_of(cur_t *c, uint32_t kind, uint32_t *type, const uint32_t **b, uint32_t *at) {
    while (cur_next(c, type, b, at))
        if (kind ? *type == kind : !own_record(*type)) return true;
    return false;
}

static PS_COLD bool same_record(const uint32_t *wa, uint32_t a, const uint32_t *wb, uint32_t b) {
    if (wa[a] != wb[b]) return false;
    const uint32_t n = (wa[a] >> 16) & 0xFFu;
    for (uint32_t k = 1; k <= n; k++) if (wa[a + k] != wb[b + k]) return false;
    return true;
}

PS_COLD ps_grow_t ps_exp_grows(const uint32_t *old, const uint32_t *big) {
    if (old[2] != big[2] || (old[3] & 0xFFFFu) != (big[3] & 0xFFFFu)) return PS_GROW_HEADER;
    uint32_t ta, tb, aa, ab; const uint32_t *ba, *bb;
    /* what every node shares: the same records, in the same order */
    cur_t ca = cur_begin(old), cb = cur_begin(big);
    for (;;) {
        const bool ha = next_of(&ca, 0, &ta, &ba, &aa), hb = next_of(&cb, 0, &tb, &bb, &ab);
        if (ha != hb) return PS_GROW_SHARED;
        if (!ha) break;
        if (!same_record(old, aa, big, ab)) return PS_GROW_SHARED;
    }
    /* projections that learn: the old ones first, as they were */
    ca = cur_begin(old); cb = cur_begin(big);
    while (next_of(&ca, PS_REC_PLAST, &ta, &ba, &aa))
        if (!next_of(&cb, PS_REC_PLAST, &tb, &bb, &ab) || !same_record(old, aa, big, ab)) return PS_GROW_LEARNING;
    return PS_GROW_OK;
}

/* The next unit of this node's records of a kind (a PROJ with the PLAST and WEIGHTS after it, or a
 * record of another kind): where it starts and how many words it takes. */
static PS_COLD bool next_unit(cur_t *c, ps_coord_t here, uint32_t kind, uint32_t *at, uint32_t *len) {
    uint32_t type, a; const uint32_t *b;
    while (cur_next(c, &type, &b, &a)) {
        if (type != kind || !at_node(b, here)) continue;
        uint32_t end = a + 1u + ((c->w[a] >> 16) & 0xFFu);
        for (;;) {                                       /* a PROJ's learning records go with it */
            cur_t d = *c; uint32_t t2, a2; const uint32_t *b2;
            if (kind != PS_REC_PROJ || !cur_next(&d, &t2, &b2, &a2) || (t2 != PS_REC_PLAST && t2 != PS_REC_WEIGHTS)) break;
            end = a2 + 1u + ((c->w[a2] >> 16) & 0xFFu);
            *c = d;
        }
        *at = a; *len = end - a;
        return true;
    }
    return false;
}

PS_COLD bool ps_exp_node_grows(const uint32_t *old, const uint32_t *big, ps_coord_t here) {
    static const uint32_t kinds[] = { PS_REC_POP, PS_REC_MODEL, PS_REC_THETA, PS_REC_PROJ, PS_REC_STIM, PS_REC_PROBE, PS_REC_WPROBE,
#if PS_EXP_VPROBE
                                      PS_REC_VPROBE, PS_REC_WSNAP,   /* a node's whole-population and whole-projection probes stay as they were */
#endif
    };
    for (unsigned k = 0; k < sizeof kinds / sizeof kinds[0]; k++) {
        cur_t ca = cur_begin(old), cb = cur_begin(big);
        for (;;) {
            uint32_t aa, la, ab, lb;
            const bool ha = next_unit(&ca, here, kinds[k], &aa, &la), hb = next_unit(&cb, here, kinds[k], &ab, &lb);
            if (!ha) {
                if (hb && kinds[k] != PS_REC_PROJ && kinds[k] != PS_REC_WPROBE) return false;   /* only those may be added */
                break;
            }
            if (!hb || la != lb) return false;
            for (uint32_t i = 0; i < la; i++) if (old[aa + i] != big[ab + i]) return false;
        }
    }
    return true;
}

/* Population k's ring made `slots` long, and the rings of sources due of the projections into it that
 * learn with it (each as long as its target's, as ps_net_add_proj has them: a spike that came early is
 * placed by its target's ring): what they hold for the steps now .. now + old length - 1 moved to where
 * those steps fall in the longer rings. Between two steps that is all they hold (a step's row is
 * emptied as it is used). The population's state moves too, to a block after what the node has used.
 * Held rows (ps_net_hold) are settled and turned off: they are as long as the longest ring, and the
 * caller holds again if it will (as the large host does). */
static PS_COLD ps_exp_status_t grow_ring(ps_net_t *net, ps_exp_local_t *local, unsigned k, uint16_t slots, uint32_t now) {
    ps_pop_t *pop = &local->pops[k];
    const uint32_t n = pop->n, os = pop->slots;
    uint32_t need = PS_POP_BYTES(n, slots);
#if PS_NET_PLASTIC
    for (unsigned j = 0; j < net->nproj; j++)
        if (net->proj[j].target == k && net->proj[j].plast) need += 4u * (uint32_t)slots * net->proj[j].plast->row;
#endif
    if (!local->mem || local->mem_used + need > local->mem_bytes) return PS_EXP_ERR_MEMORY;
    ps_net_settle(net);                                 /* what waits in held rows, into the rings first */
#if PS_NET_GROUPED
    net->held = NULL;                                   /* (sized for the shorter ring: the caller may hold again) */
#endif
    uint8_t *at = (uint8_t *)local->mem + local->mem_used;
    ps_q16_t *in = (ps_q16_t *)(void *)at, *v = in + (uint32_t)slots * n, *u = v + n;
    uint8_t *refr = (uint8_t *)(u + n);
    memset(in, 0, (size_t)slots * n * sizeof *in);
    for (uint32_t d = 0; d < os; d++) {
        const uint32_t t = now + d;
        memcpy(&in[(t & (slots - 1u)) * n], &pop->in[(t & (os - 1u)) * n], n * sizeof *in);
    }
    memcpy(v, pop->v, n * sizeof *v);
    memcpy(u, pop->u, n * sizeof *u);
    memcpy(refr, pop->refr, n);
    pop->in = in; pop->v = v; pop->u = u; pop->refr = refr; pop->slots = slots;
#if PS_POP_ROW_APART
    for (unsigned q = 0; q < net->npops; q++) net->pops[q]->cur = NULL;   /* (the rows apart were the last step's, used up) */
#endif
    at += PS_POP_BYTES(n, slots);
#if PS_NET_PLASTIC
    for (unsigned j = 0; j < net->nproj; j++) {
        ps_plast_t *pl = net->proj[j].plast;
        if (net->proj[j].target != k || !pl) continue;
        uint32_t *ring = (uint32_t *)(void *)at;
        const uint32_t row = pl->row;
        memset(ring, 0, (size_t)slots * row * sizeof *ring);
        for (uint32_t d = 0; d < os; d++) {
            const uint32_t t = now + d;
            memcpy(&ring[(t & (slots - 1u)) * row], &pl->ring[(t & (os - 1u)) * row], row * sizeof *ring);
        }
        pl->ring = ring;
        pl->slots = slots;
        at += 4u * (uint32_t)slots * row;
    }
#endif
    local->mem_used += need;
    return PS_EXP_OK;
}

PS_COLD ps_exp_status_t ps_exp_extend_net(const uint32_t *old, const uint32_t *big, ps_coord_t here, ps_net_t *net, ps_exp_local_t *local,
                                          uint32_t now) {
    uint32_t type; const uint32_t *b;
    uint32_t old_proj = 0, old_wprobe = 0;
    for (cur_t c = cur_begin(old); cur_next(&c, &type, &b, 0);) {
        if (type == PS_REC_PROJ && at_node(b, here)) old_proj++;
        if (type == PS_REC_WPROBE && at_node(b, here)) old_wprobe++;
    }
    if (old_proj != net->nproj) return PS_EXP_ERR_RECORD;     /* not the node the old blob built */
#if PS_NET_POOL_EXT
    forget_ext(net);                                          /* (before anything is allocated) */
#endif
    /* rings made long enough for what comes, before anything is added (a projection that learns is set
     * up for its target's ring) */
    uint32_t longest[PS_EXP_MAX_POPS_PER_NODE] = { 0 };
    uint32_t seen = 0;
    for (cur_t c = cur_begin(big); cur_next(&c, &type, &b, 0);) {
        if (type != PS_REC_PROJ || !at_node(b, here) || seen++ < old_proj) continue;
        int t = local_index(local, net->npops, (uint8_t)((b[0] >> 16) & 0xFFu));
        if (t < 0) return PS_EXP_ERR_RECORD;
        const uint32_t d = (b[3] & 0xFFu) + ((b[3] >> 8) & 0xFFu);
        if (d > longest[t]) longest[t] = d;
    }
    for (unsigned k = 0; k < net->npops; k++) {
        const uint16_t want = ps_pop_slots_for(longest[k]);
        if (want > local->pops[k].slots) {
            ps_exp_status_t st = grow_ring(net, local, k, want, now);
            if (st != PS_EXP_OK) return st;
        }
    }
    uint32_t ordinal = 0, plast_syn = 0;
    seen = 0;
#if PS_NET_PLASTIC
    for (uint8_t k = 0; k < local->nplast; k++) {                    /* (counted as proj_from counts them: rewiring's store, its slots) */
        const ps_plast_t *q = &local->plast[k];
        plast_syn += (q->e ? 2u : 1u) * (q->rs_cap ? (uint32_t)q->tgt_n * q->rs_cap : q->nsyn);
    }
#endif
    for (cur_t c = cur_begin(big); cur_next(&c, &type, &b, 0);) {
#if PS_NET_PLASTIC
        if (type == PS_REC_PLAST && !at_node(b, here)) ordinal++;    /* another node's: only counted */
#endif
        if (type != PS_REC_PROJ || !at_node(b, here)) continue;
        if (seen++ < old_proj) {                                     /* there already: its PLAST only counted */
#if PS_NET_PLASTIC
            cur_t c2 = c; uint32_t t2; const uint32_t *p;
            if (cur_next(&c2, &t2, &p, 0) && t2 == PS_REC_PLAST) ordinal++;
#endif
            continue;
        }
        int t = local_index(local, net->npops, (uint8_t)((b[0] >> 16) & 0xFFu));
        if (t < 0) return PS_EXP_ERR_RECORD;
        ps_exp_status_t st = proj_from(big, c, b, t, net, local, &ordinal, &plast_syn);
        if (st != PS_EXP_OK) return st;
    }
#if PS_NET_PLASTIC
    seen = 0;
    for (cur_t c = cur_begin(big); cur_next(&c, &type, &b, 0);) {
        if (type != PS_REC_WPROBE || !at_node(b, here) || seen++ < old_wprobe) continue;
        ps_exp_status_t st = wprobe_from(b, local);
        if (st != PS_EXP_OK) return st;
    }
#endif
    compile_net(net, local);
    return PS_EXP_OK;
}

PS_COLD void ps_exp_net_mark(const ps_net_t *net, const ps_exp_local_t *local, ps_exp_mark_t *m) {
    *m = (ps_exp_mark_t){ .nproj = net->nproj, .nplast = net->nplast, .mem_used = local->mem_used, .syn_used = local->syn_used,
                           .syn_first_used = local->syn_first_used };
    for (unsigned k = 0; k < net->npops && k < PS_EXP_MAX_POPS_PER_NODE; k++) {
        const ps_pop_t *p = &local->pops[k];
        m->pop[k].in = p->in; m->pop[k].v = p->v; m->pop[k].u = p->u; m->pop[k].refr = p->refr; m->pop[k].slots = p->slots;
    }
#if PS_NET_PLASTIC
    m->local_nplast = local->nplast;
    m->nwprobe = local->nwprobe;
    for (unsigned k = 0; k < local->nplast; k++) { m->plast[k].ring = local->plast[k].ring; m->plast[k].slots = local->plast[k].slots; }
#endif
}

PS_COLD void ps_exp_net_undo(ps_net_t *net, ps_exp_local_t *local, const ps_exp_mark_t *m) {
    for (unsigned k = 0; k < net->npops && k < PS_EXP_MAX_POPS_PER_NODE; k++) {   /* rings grown: the old ones, untouched */
        ps_pop_t *p = &local->pops[k];
        p->in = m->pop[k].in; p->v = m->pop[k].v; p->u = m->pop[k].u; p->refr = m->pop[k].refr; p->slots = m->pop[k].slots;
    }
#if PS_NET_PLASTIC
    for (unsigned k = 0; k < m->local_nplast; k++) { local->plast[k].ring = m->plast[k].ring; local->plast[k].slots = m->plast[k].slots; }
#endif
    net->nproj = m->nproj;                              /* growing otherwise only appends: back to the mark */
    net->nplast = m->nplast;
    local->mem_used = m->mem_used;
    local->syn_used = m->syn_used; local->syn_first_used = m->syn_first_used;
#if PS_NET_PLASTIC
    local->nplast = m->local_nplast;
    local->nwprobe = m->nwprobe;
#endif
    compile_net(net, local);
}

PS_COLD ps_grow_t ps_exp_shrinks(const uint32_t *old, const uint32_t *small) {
    if (old[2] != small[2] || (old[3] & 0xFFFFu) != (small[3] & 0xFFFFu)) return PS_GROW_HEADER;
    uint32_t ta, tb, aa, ab; const uint32_t *ba, *bb;
    cur_t ca = cur_begin(old), cb = cur_begin(small);
    for (;;) {
        const bool ha = next_of(&ca, 0, &ta, &ba, &aa), hb = next_of(&cb, 0, &tb, &bb, &ab);
        if (ha != hb) return PS_GROW_SHARED;
        if (!ha) break;
        if (!same_record(old, aa, small, ab)) return PS_GROW_SHARED;
    }
    return PS_GROW_OK;
}

static PS_COLD bool same_unit(const uint32_t *wa, uint32_t a, uint32_t la, const uint32_t *wb, uint32_t b, uint32_t lb) {
    if (la != lb) return false;
    for (uint32_t i = 0; i < la; i++) if (wa[a + i] != wb[b + i]) return false;
    return true;
}

/* A WPROBE unit as a shrink compares it: all but the number naming its projection, which may change. */
static PS_COLD bool same_probe(const uint32_t *wa, uint32_t a, const uint32_t *wb, uint32_t b) {
    return wa[a] == wb[b] && wa[a + 1] == wb[b + 1] && wa[a + 2] == wb[b + 2] && (wa[a + 3] >> 16) == (wb[b + 3] >> 16);
}

PS_COLD bool ps_exp_node_shrinks(const uint32_t *old, const uint32_t *small, ps_coord_t here, bool *keep, unsigned nkeep,
                                 unsigned *nold) {
    static const uint32_t same_kinds[] = { PS_REC_POP, PS_REC_MODEL, PS_REC_THETA, PS_REC_STIM, PS_REC_PROBE,
#if PS_EXP_VPROBE
                                           PS_REC_VPROBE,
#endif
    };
    for (unsigned k = 0; k < sizeof same_kinds / sizeof same_kinds[0]; k++) {     /* these, all kept as they were */
        cur_t ca = cur_begin(old), cb = cur_begin(small);
        for (;;) {
            uint32_t aa, la, ab, lb;
            const bool ha = next_unit(&ca, here, same_kinds[k], &aa, &la), hb = next_unit(&cb, here, same_kinds[k], &ab, &lb);
            if (ha != hb) return false;
            if (!ha) break;
            if (!same_unit(old, aa, la, small, ab, lb)) return false;
        }
    }
    /* projections: the smaller blob's, in order, among the old ones (the first that is the same) */
    cur_t ca = cur_begin(old), cb = cur_begin(small);
    uint32_t ab = 0, lb = 0;
    bool hb = next_unit(&cb, here, PS_REC_PROJ, &ab, &lb);
    unsigned j = 0;
    for (uint32_t aa, la; next_unit(&ca, here, PS_REC_PROJ, &aa, &la); j++) {
        if (j >= nkeep) return false;
        keep[j] = hb && same_unit(old, aa, la, small, ab, lb);
        if (keep[j]) hb = next_unit(&cb, here, PS_REC_PROJ, &ab, &lb);
    }
    *nold = j;
    if (hb) return false;                               /* every one of the smaller blob's found */
    /* weight probes: the smaller blob's among the old ones, in order (those on what goes may go too) */
    ca = cur_begin(old); cb = cur_begin(small);
    hb = next_unit(&cb, here, PS_REC_WPROBE, &ab, &lb);
    for (uint32_t aa, la; hb && next_unit(&ca, here, PS_REC_WPROBE, &aa, &la);)
        if (same_probe(old, aa, small, ab)) hb = next_unit(&cb, here, PS_REC_WPROBE, &ab, &lb);
#if PS_EXP_VPROBE
    if (hb) return false;
    /* whole projections' weights: all kept, as they were but for the number naming the projection, which
     * may change as a weight probe's does (the caller reads them again, ps_exp_wsnaps) */
    ca = cur_begin(old); cb = cur_begin(small);
    for (;;) {
        uint32_t aa, la;
        const bool ha = next_unit(&ca, here, PS_REC_WSNAP, &aa, &la), hs = next_unit(&cb, here, PS_REC_WSNAP, &ab, &lb);
        if (ha != hs) return false;
        if (!ha) break;
        if (old[aa] != small[ab] || old[aa + 1] != small[ab + 1] || (old[aa + 2] >> 16) != (small[ab + 2] >> 16) ||
            old[aa + 3] != small[ab + 3])
            return false;
    }
#endif
    return !hb;
}

PS_COLD void ps_exp_renumber(const uint32_t *w, ps_coord_t here, ps_exp_local_t *local) {
#if PS_NET_PLASTIC
    uint32_t type, ordinal = 0; const uint32_t *b; uint8_t k = 0;
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, 0);) {
        if (type != PS_REC_PLAST) continue;
        if (at_node(b, here) && k < local->nplast) local->plast_ordinal[k++] = (uint16_t)ordinal;
        ordinal++;
    }
    for (uint8_t i = 0; i < local->nwprobe; i++) local->wprobe[i].ordinal = local->plast_ordinal[local->wprobe[i].plast];
#else
    (void)w; (void)here; (void)local;
#endif
}

PS_COLD ps_exp_status_t ps_exp_reduce_net(const uint32_t *small, ps_coord_t here, ps_net_t *net, ps_exp_local_t *local,
                                          const bool *keep, bool apply) {
#if PS_NET_PLASTIC
    /* which of the node's projections that learn stay, and the number each will have in `small` */
    bool stays[PS_EXP_MAX_PLAST] = { false };
    for (unsigned j = 0; j < net->nproj; j++)
        if (keep[j] && net->proj[j].plast) stays[net->proj[j].plast - local->plast] = true;
    uint32_t type; const uint32_t *b;
    if (!apply) {                                       /* checking: the weight probes name what stays, by its new number */
        uint16_t ord[PS_EXP_MAX_PLAST];
        for (unsigned j = 0; j < PS_EXP_MAX_PLAST; j++) ord[j] = 0xFFFFu;
        uint32_t ordinal = 0; uint8_t k = 0;
        for (cur_t c = cur_begin(small); cur_next(&c, &type, &b, 0);) {
            if (type != PS_REC_PLAST) continue;
            if (at_node(b, here)) {
                while (k < local->nplast && !stays[k]) k++;
                if (k < local->nplast) ord[k++] = (uint16_t)ordinal;
            }
            ordinal++;
        }
        unsigned n = 0;
        for (cur_t c = cur_begin(small); cur_next(&c, &type, &b, 0);) {
            if (type != PS_REC_WPROBE || !at_node(b, here)) continue;
            int found = -1;
            for (uint8_t j = 0; j < local->nplast; j++) if (stays[j] && ord[j] == (b[2] & 0xFFFFu)) found = j;
            if (found < 0 || ps_plast_get(&local->plast[found], (uint16_t)(b[1] & 0xFFFFu), (uint16_t)(b[1] >> 16)) == PS_PLAST_ABSENT)
                return PS_EXP_ERR_RECORD;
            if (++n > PS_EXP_MAX_WPROBES) return PS_EXP_ERR_TOO_MANY;
        }
        return PS_EXP_OK;
    }
    ps_net_settle(net);                                 /* held synapses name their projection by its place: before they move */
    uint8_t to[PS_EXP_MAX_PLAST], n = 0;
    for (uint8_t k = 0; k < local->nplast; k++) {
        to[k] = n;
        if (!stays[k]) continue;
        local->plast[n] = local->plast[k];              /* (its state is in the node's memory, not in the struct) */
        local->plast_pop[n++] = local->plast_pop[k];
    }
    unsigned w = 0;
    for (unsigned j = 0; j < net->nproj; j++) {
        if (!keep[j]) continue;
        ps_proj_t pr = net->proj[j];
        if (pr.plast) pr.plast = &local->plast[to[pr.plast - local->plast]];
        net->proj[w++] = pr;
    }
    net->nproj = (uint8_t)w;
    net->nplast = n;
    local->nplast = n;
    compile_net(net, local);                                /* (before anything that might return early) */
    ps_exp_renumber(small, here, local);
    local->nwprobe = 0;                                 /* the weight probes, made again from the smaller blob */
    for (cur_t c = cur_begin(small); cur_next(&c, &type, &b, 0);)
        if (type == PS_REC_WPROBE && at_node(b, here) && wprobe_from(b, local) != PS_EXP_OK) return PS_EXP_ERR_RECORD;
#else
    if (apply) {
        ps_net_settle(net);
        unsigned w = 0;
        for (unsigned j = 0; j < net->nproj; j++) if (keep[j]) net->proj[w++] = net->proj[j];
        net->nproj = (uint8_t)w;
        compile_net(net, local);
    }
    (void)small; (void)here; (void)local;
#endif
    return PS_EXP_OK;
}

PS_COLD const char *ps_grow_str(ps_grow_t g) {
    switch (g) {
    case PS_GROW_OK: return "ok";
    case PS_GROW_HEADER: return "another experiment: its id or torus differs";
    case PS_GROW_SHARED: return "its external populations or world differ from the running experiment's";
    case PS_GROW_LEARNING: return "the running experiment's projections that learn are not its first, as they were";
    case PS_GROW_NODE: return "it changes a node the running experiment is using, other than by projections into it";
    }
    return "?";
}

const uint32_t *ps_exp_env(const uint32_t *w) {
    uint32_t type; const uint32_t *b;
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, 0);) if (type == PS_REC_ENV) return b;
    return 0;
}

const uint32_t *ps_exp_world(const uint32_t *w, uint32_t *nbody) {
    uint32_t type, at; const uint32_t *b;
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, &at);)
        if (type == PS_REC_WORLD) { if (nbody) *nbody = (w[at] >> 16) & 0xFFu; return b; }
    return 0;
}
uint32_t ps_exp_salt(const uint32_t *w) {
    uint32_t type; const uint32_t *b;
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, 0);) if (type == PS_REC_SALT) return b[0];
    return ps_exp_id(w);
}
/* (a record holds 255 words at most, so the data may be several DATA records, one after another) */
uint32_t ps_exp_data_words(const uint32_t *w) {
    uint32_t type, at, n = 0; const uint32_t *b;
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, &at);) if (type == PS_REC_DATA) n += (w[at] >> 16) & 0xFFu;
    return n;
}
uint32_t ps_exp_data_at(const uint32_t *w, uint32_t k) {
    uint32_t type, at; const uint32_t *b;
    for (cur_t c = cur_begin(w); cur_next(&c, &type, &b, &at);) {
        if (type != PS_REC_DATA) continue;
        uint32_t n = (w[at] >> 16) & 0xFFu;
        if (k < n) return b[k];
        k -= n;
    }
    return 0;
}

PS_COLD unsigned ps_exp_outputs(const uint32_t *w, uint32_t out[PS_EXP_WORLD_OUT]) {
    const uint32_t *b = ps_exp_world(w, 0);
    if (b) {
        unsigned n = (b[0] >> 8) & 0xFFu;
        for (unsigned k = 0; k < n; k++) out[k] = b[PS_EXP_WORLD_HDR + k] & 0xFFFFFFu;
        return n;
    }
    if (!(b = ps_exp_env(w))) return 0;
    out[0] = b[2] & 0xFFFFFFu; out[1] = b[3] & 0xFFFFFFu;
    return 2;
}

/* Add w to row[i] for every neuron, or (hits) only where hit; saturating, as ps_pop_input does
 * with delay 0. Branch-free, so a compiler may vectorise it: a miss adds 0, which never
 * overflows and changes nothing. */
static void stim_row(ps_q16_t *row, uint16_t n, ps_q16_t w, uint32_t thr, uint32_t sr, bool hits) {
    for (uint16_t i = 0; i < n; i++) {
        uint32_t hit = hits ? (ps_hash32(sr ^ (i * 0x9E3779B9u)) < thr) : 1u;
        uint32_t a = (uint32_t)row[i], b = hit ? (uint32_t)w : 0u, s = a + b;
        bool over = (int32_t)((a ^ s) & (b ^ s)) < 0;
        row[i] = over ? (w > 0 ? INT32_MAX : INT32_MIN) : (ps_q16_t)s;
    }
}

void ps_exp_apply_stim(const ps_exp_local_t *local, uint32_t r, uint32_t t) {
    for (unsigned k = 0; k < local->nstim; k++) {
        const ps_stim_t *st = &local->stim[k];
        if (r < st->at) continue;
        ps_pop_t *pp = &local->pops[st->pop_index];
#if PS_NET_PLASTIC
        if (st->kind == 3) {                             /* a reward for every projection into this population that waits for one */
            if (r == st->at || (st->period && (r - st->at) % st->period == 0))
                for (unsigned j = 0; j < local->nplast; j++)
                    if (local->plast_pop[j] == local->pop_ids[st->pop_index]) ps_plast_add_reward((ps_plast_t *)&local->plast[j], st->weight);
            continue;
        }
#endif
        if (!pp->n) continue;
        /* the row of input due at step t (ps_pop_input with delay 0) */
        ps_q16_t *row = ps_pop_row(pp, t);
        if (st->kind == 0) {
            if (r == st->at || (st->period && (r - st->at) % st->period == 0))
                stim_row(row, pp->n, st->weight, 0, 0, false);
        } else if (st->kind == 2) {
            if (r < st->period)
                stim_row(row, pp->n, st->weight, 0, 0, false);
        } else {
            stim_row(row, pp->n, st->weight, st->period << 16, ps_hash32(st->seed ^ r), true);
        }
    }
}

/* ---- writer ---- */
static void put(ps_exp_writer_t *wr, uint32_t v) { if (wr->n < wr->cap) wr->w[wr->n++] = v; else wr->overflow = true; }

PS_COLD void ps_exp_begin(ps_exp_writer_t *wr, uint32_t *buf, uint32_t cap, uint32_t id, ps_dims_t d) {
    *wr = (ps_exp_writer_t){ .w = buf, .cap = cap };
    put(wr, PS_EXP_MAGIC); put(wr, 0); put(wr, id); put(wr, (uint32_t)d.w | ((uint32_t)d.h << 8)); put(wr, 0);
}
PS_COLD void ps_exp_pop(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint16_t n, const ps_lif_params_t *p) {
    put(wr, (PS_REC_POP << 24) | (6u << 16));
    put(wr, (uint32_t)at.x | ((uint32_t)at.y << 8) | ((uint32_t)pop << 16) | ((uint32_t)(n & 0xFFu) << 24));
    put(wr, (uint32_t)p->v_rest); put(wr, (uint32_t)p->v_reset); put(wr, (uint32_t)p->v_th);
    put(wr, (uint32_t)p->decay); put(wr, p->refrac | ((uint32_t)(n >> 8) & 0xFFu) << 8);
    wr->nrec++;
}
PS_COLD void ps_exp_pop_resets(ps_exp_writer_t *wr) {
    if (wr->overflow || wr->n < 7u || (wr->w[wr->n - 7u] >> 16) != ((PS_REC_POP << 8) | 6u)) { wr->overflow = true; return; }
    wr->w[wr->n - 1u] |= PS_POP_RESETS;
}
PS_COLD void ps_exp_proj(ps_exp_writer_t *wr, ps_coord_t src, uint8_t spop, ps_coord_t tgt, uint8_t tpop,
                 ps_conn_t conn, ps_q16_t weight, uint16_t delay) {
    put(wr, (PS_REC_PROJ << 24) | (4u << 16));
    put(wr, (uint32_t)tgt.x | ((uint32_t)tgt.y << 8) | ((uint32_t)tpop << 16) | ((uint32_t)conn << 24));
    put(wr, (uint32_t)src.x | ((uint32_t)src.y << 8) | ((uint32_t)spop << 16));
    put(wr, (uint32_t)weight); put(wr, delay);
    wr->nrec++;
}
PS_COLD void ps_exp_stim(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint32_t step, uint32_t period, ps_q16_t weight) {
    put(wr, (PS_REC_STIM << 24) | (4u << 16));
    put(wr, (uint32_t)at.x | ((uint32_t)at.y << 8) | ((uint32_t)pop << 16));
    put(wr, step); put(wr, period); put(wr, (uint32_t)weight);
    wr->nrec++;
}
PS_COLD void ps_exp_proj_prob(ps_exp_writer_t *wr, ps_coord_t src, uint8_t spop, ps_coord_t tgt, uint8_t tpop,
                      uint8_t p256, ps_q16_t weight, uint8_t delay, uint8_t span) {
    put(wr, (PS_REC_PROJ << 24) | (4u << 16));
    put(wr, (uint32_t)tgt.x | ((uint32_t)tgt.y << 8) | ((uint32_t)tpop << 16) | ((uint32_t)PS_CONN_FIXED_PROB << 24));
    put(wr, (uint32_t)src.x | ((uint32_t)src.y << 8) | ((uint32_t)spop << 16) | ((uint32_t)p256 << 24));
    put(wr, (uint32_t)weight); put(wr, (uint32_t)delay | ((uint32_t)span << 8));
    wr->nrec++;
}
PS_COLD void ps_exp_stim_poisson(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint32_t from, uint16_t p65536, ps_q16_t weight) {
    put(wr, (PS_REC_STIM << 24) | (4u << 16));
    put(wr, (uint32_t)at.x | ((uint32_t)at.y << 8) | ((uint32_t)pop << 16) | (1u << 24));
    put(wr, from); put(wr, p65536); put(wr, (uint32_t)weight);
    wr->nrec++;
}

PS_COLD void ps_exp_proj_ramp(ps_exp_writer_t *wr, ps_coord_t src, uint8_t spop, ps_coord_t tgt, uint8_t tpop,
                      ps_q16_t weight, ps_q16_t slope, uint8_t delay) {
    put(wr, (PS_REC_PROJ << 24) | (4u << 16));
    put(wr, (uint32_t)tgt.x | ((uint32_t)tgt.y << 8) | ((uint32_t)tpop << 16) | ((uint32_t)PS_CONN_RAMP << 24));
    put(wr, (uint32_t)src.x | ((uint32_t)src.y << 8) | ((uint32_t)spop << 16));
    put(wr, (uint32_t)weight); put(wr, (uint32_t)delay | ((uint32_t)(uint16_t)(int16_t)slope << 16));
    wr->nrec++;
}
PS_COLD void ps_exp_extpop(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint16_t n, uint8_t channel, uint8_t kind) {
    put(wr, (PS_REC_EXTPOP << 24) | (2u << 16));
    put(wr, (uint32_t)at.x | ((uint32_t)at.y << 8) | ((uint32_t)pop << 16) | ((uint32_t)(n & 0xFFu) << 24));
    put(wr, (uint32_t)channel | ((uint32_t)kind << 8) | ((uint32_t)(n >> 8) << 16));
    wr->nrec++;
}
PS_COLD void ps_exp_env_rec(ps_exp_writer_t *wr, const uint32_t body[7]) {
    put(wr, (PS_REC_ENV << 24) | (7u << 16));
    for (int i = 0; i < 7; i++) put(wr, body[i]);
    wr->nrec++;
}

PS_COLD void ps_exp_world_rec(ps_exp_writer_t *wr, const uint32_t *body, unsigned n) {
    put(wr, ((uint32_t)PS_REC_WORLD << 24) | ((uint32_t)n << 16));
    for (unsigned i = 0; i < n; i++) put(wr, body[i]);
    wr->nrec++;
}
PS_COLD void ps_exp_salt_rec(ps_exp_writer_t *wr, uint32_t salt) {
    put(wr, ((uint32_t)PS_REC_SALT << 24) | (1u << 16));
    put(wr, salt);
    wr->nrec++;
}
PS_COLD void ps_exp_data_rec(ps_exp_writer_t *wr, const uint32_t *body, unsigned n) {
    put(wr, ((uint32_t)PS_REC_DATA << 24) | ((uint32_t)n << 16));
    for (unsigned i = 0; i < n; i++) put(wr, body[i]);
    wr->nrec++;
}

#if PS_EXP_VPROBE
PS_COLD void ps_exp_vprobe(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint16_t every) {
    put(wr, ((uint32_t)PS_REC_VPROBE << 24) | (2u << 16));
    put(wr, (uint32_t)at.x | ((uint32_t)at.y << 8) | ((uint32_t)pop << 16));
    put(wr, every);
    wr->nrec++;
}
PS_COLD void ps_exp_wsnap(ps_exp_writer_t *wr, ps_coord_t tgt, uint8_t tpop, uint16_t plast, uint16_t every, uint16_t per_step) {
    put(wr, ((uint32_t)PS_REC_WSNAP << 24) | (3u << 16));
    put(wr, (uint32_t)tgt.x | ((uint32_t)tgt.y << 8) | ((uint32_t)tpop << 16));
    put(wr, (uint32_t)plast | ((uint32_t)every << 16));
    put(wr, per_step);
    wr->nrec++;
}
#endif

PS_COLD void ps_exp_probe(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint16_t neuron) {
    put(wr, (PS_REC_PROBE << 24) | (1u << 16));
    put(wr, (uint32_t)at.x | ((uint32_t)at.y << 8) | ((uint32_t)(pop & 0x0Fu) << 16) |
            ((uint32_t)(neuron >> 8) & 0xFu) << 20 | ((uint32_t)neuron & 0xFFu) << 24);
    wr->nrec++;
}

PS_COLD void ps_exp_model(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint8_t model, const ps_q16_t params[PS_MODEL_PARAMS]) {
    put(wr, (PS_REC_MODEL << 24) | (7u << 16));
    put(wr, (uint32_t)at.x | ((uint32_t)at.y << 8) | ((uint32_t)pop << 16) | ((uint32_t)model << 24));
    for (unsigned k = 0; k < PS_MODEL_PARAMS; k++) put(wr, (uint32_t)params[k]);
    wr->nrec++;
}
PS_COLD void ps_exp_theta(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint16_t first, uint8_t count, const ps_q16_t *u) {
    if (count == 0 || count > PS_EXP_THETA_MAX) { wr->overflow = true; return; }   /* (a record holds 1..253) */
    put(wr, ((uint32_t)PS_REC_THETA << 24) | ((2u + count) << 16));
    put(wr, (uint32_t)at.x | ((uint32_t)at.y << 8) | ((uint32_t)pop << 16));
    put(wr, (uint32_t)first | ((uint32_t)count << 16));
    for (unsigned k = 0; k < count; k++) put(wr, (uint32_t)u[k]);
    wr->nrec++;
}
PS_COLD void ps_exp_stim_current(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint32_t from, uint32_t until, ps_q16_t weight) {
    put(wr, (PS_REC_STIM << 24) | (4u << 16));
    put(wr, (uint32_t)at.x | ((uint32_t)at.y << 8) | ((uint32_t)pop << 16) | (2u << 24));
    put(wr, from); put(wr, until); put(wr, (uint32_t)weight);
    wr->nrec++;
}

PS_COLD void ps_exp_plast(ps_exp_writer_t *wr, ps_coord_t tgt, uint8_t tpop, uint8_t flags, uint16_t a_plus, uint16_t a_minus,
                  uint16_t d_plus, uint16_t d_minus, uint16_t g_lo, uint16_t g_hi, uint32_t until, uint16_t d_e,
                  uint32_t norm_total, uint16_t norm_every) {
    wr->plast_at = wr->n;
    put(wr, ((uint32_t)PS_REC_PLAST << 24) | (8u << 16));
    put(wr, (uint32_t)tgt.x | ((uint32_t)tgt.y << 8) | ((uint32_t)tpop << 16) | ((uint32_t)flags << 24));
    put(wr, (uint32_t)a_plus | ((uint32_t)a_minus << 16));
    put(wr, (uint32_t)d_plus | ((uint32_t)d_minus << 16));
    put(wr, (uint32_t)g_lo | ((uint32_t)g_hi << 16));
    put(wr, until); put(wr, d_e); put(wr, norm_total); put(wr, norm_every);
    wr->nrec++;
}
PS_COLD void ps_exp_plast_rewire(ps_exp_writer_t *wr, ps_coord_t tgt, uint8_t tpop, uint8_t flags, uint16_t a_plus, uint16_t a_minus,
                  uint16_t d_plus, uint16_t d_minus, uint16_t g_lo, uint16_t g_hi, uint32_t until, uint16_t d_e,
                  uint16_t per_target, uint16_t every, uint16_t prune, uint16_t start, uint8_t choose) {
    wr->plast_at = wr->n;
    put(wr, ((uint32_t)PS_REC_PLAST << 24) | (11u << 16));
    put(wr, (uint32_t)tgt.x | ((uint32_t)tgt.y << 8) | ((uint32_t)tpop << 16) | ((uint32_t)(flags | PS_PLAST_REWIRE) << 24));
    put(wr, (uint32_t)a_plus | ((uint32_t)a_minus << 16));
    put(wr, (uint32_t)d_plus | ((uint32_t)d_minus << 16));
    put(wr, (uint32_t)g_lo | ((uint32_t)g_hi << 16));
    put(wr, until); put(wr, d_e); put(wr, 0); put(wr, 0);
    put(wr, (uint32_t)per_target | ((uint32_t)every << 16));
    put(wr, (uint32_t)prune | ((uint32_t)start << 16));
    put(wr, choose);
    wr->nrec++;
}
PS_COLD void ps_exp_plast_range(ps_exp_writer_t *wr, ps_q16_t w_min) {
    const uint32_t at = wr->plast_at;
    if (wr->overflow || !at || wr->n != at + 1u + ((wr->w[at] >> 16) & 0xFFu) || (wr->w[at + 1u] >> 24) & PS_PLAST_RANGE) { wr->overflow = true; return; }
    wr->w[at] += 1u << 16;
    wr->w[at + 1u] |= (uint32_t)PS_PLAST_RANGE << 24;
    put(wr, (uint32_t)w_min);
}
PS_COLD void ps_exp_weights(ps_exp_writer_t *wr, ps_coord_t tgt, uint8_t tpop, uint32_t first, uint16_t count, const uint16_t *g) {
    put(wr, ((uint32_t)PS_REC_WEIGHTS << 24) | ((2u + ((uint32_t)count + 1u) / 2u) << 16));
    put(wr, (uint32_t)tgt.x | ((uint32_t)tgt.y << 8) | ((uint32_t)tpop << 16) | ((first >> 16) << 24));
    put(wr, (first & 0xFFFFu) | ((uint32_t)count << 16));
    for (uint32_t k = 0; k < count; k += 2u) put(wr, (uint32_t)g[k] | (k + 1u < count ? (uint32_t)g[k + 1u] << 16 : 0u));
    wr->nrec++;
}
PS_COLD void ps_exp_wprobe(ps_exp_writer_t *wr, ps_coord_t tgt, uint8_t tpop, uint16_t plast, uint16_t pre, uint16_t post, uint16_t every) {
    put(wr, ((uint32_t)PS_REC_WPROBE << 24) | (3u << 16));
    put(wr, (uint32_t)tgt.x | ((uint32_t)tgt.y << 8) | ((uint32_t)tpop << 16));
    put(wr, (uint32_t)pre | ((uint32_t)post << 16));
    put(wr, (uint32_t)plast | ((uint32_t)every << 16));
    wr->nrec++;
}

PS_COLD uint32_t ps_exp_end(ps_exp_writer_t *wr) {
    if (wr->overflow || wr->n < PS_EXP_HDR_WORDS) return 0;
    wr->w[1] = wr->n;
    wr->w[3] |= wr->nrec << 16;
    wr->w[4] = body_crc(wr->w, wr->n);
    return wr->n;
}

PS_COLD uint32_t ps_exp_write_synfire(uint32_t *buf, uint32_t cap, uint32_t id, ps_dims_t d,
                              uint16_t n, ps_q16_t weight, uint16_t delay, uint8_t pop) {
    ps_exp_writer_t wr;
    ps_exp_begin(&wr, buf, cap, id, d);
    ps_lif_params_t lif = ps_synfire_lif();
    unsigned nn = (unsigned)d.w * d.h;
    for (unsigned k = 0; k < nn; k++) ps_exp_pop(&wr, ps_synfire_at(k, d), pop, n, &lif);
    for (unsigned k = 0; k < nn; k++)
        ps_exp_proj(&wr, ps_synfire_at(k, d), pop, ps_synfire_at((k + 1u) % nn, d), pop, PS_CONN_ALL_TO_ALL, weight, delay);
    ps_exp_stim(&wr, ps_synfire_at(0, d), pop, 0, 0, lif.v_th * 2);
    return ps_exp_end(&wr);
}
