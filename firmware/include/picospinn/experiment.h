/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Experiments as data (M7). One blob describes a whole torus experiment:
 * populations (where they live, LIF parameters), projections (source
 * population -> target population, connectivity, weight, delay) and stimuli.
 * Every node receives the same blob; each builds only its own populations and
 * projections, and derives its own routing entries from the projection list
 * (no routing is shipped).
 *
 * Format: little-endian 32-bit words.
 *   word 0  magic   0x31585350 ("PSX1")
 *   word 1  length  total words, header included
 *   word 2  experiment id
 *   word 3  w | h << 8 | record count << 16
 *   word 4  CRC-32 (IEEE, as zlib) of the whole blob as little-endian bytes,
 *           with word 4 taken as zero
 *   then records: header word  type << 24 | body words << 16, then the body.
 *
 *   POP  (1): x | y<<8 | pop<<16 | n<<24 ; v_rest ; v_reset ; v_th ; decay ; refrac   (Q16.16 values)
 *             refrac's word: bits 8..15 the bits of n above its low byte; bit 16 (PS_POP_RESETS): the population
 *             takes resets (picospinn/lif.h): a step's input of PS_RESET_AT or below empties a neuron without a
 *             spike, so a PROJ whose weight is PS_RESET_WEIGHT resets what it reaches. Not for a population
 *             whose MODEL is Izhikevich.
 *   PROJ (2): tx | ty<<8 | tpop<<16 | conn<<24 ; sx | sy<<8 | spop<<16 | p<<24 ; weight ; delay | span<<8
 *             [; seed]: a 5th word, its own seed (wiring, random initial weights, rewiring): the same draws
 *             wherever it is placed and under any experiment id. Without it (4 words), as ever: from the
 *             experiment's id and its placed source and target (hash3(id, word 0, word 1 & 0xFFFFFF)).
 *             conn 0 one-to-one, 1 all-to-all, 2 fixed probability p/256 per neuron pair;
 *             a fixed-probability synapse's delay is delay + 0..span (hashed per synapse)
 *   STIM (3): x | y<<8 | pop<<16 | kind<<24 ; at (steps after start) ; period ; weight
 *             [; seed]: a 5th word, its own seed (a random stimulus's draws); without it, hash3(id, word 0, 0x57)
 *             kind 0: every neuron gets `weight` at step `at`, and every `period` steps after (0 = once)
 *             kind 1: Poisson, from step `at` on: each neuron gets `weight` with probability
 *                     period/65536 each step, independently (hashed per neuron and step)
 *   EXTPOP (4): x | y<<8 | pop<<16 | (n & 255)<<24 ; channel | kind<<8 | (n >> 8)<<16
 *             (n: 1 .. PS_POP_MAX. More than 255 since level 12, and only without a world or with a live one:
 *             a world that makes its own spikes numbers a population's neurons in 8 bits)
 *             an external population (spike source outside the tile) attached at node (x, y):
 *             its keys are ps_mc_key(x, y, core 1, pop, neuron). Projections name it as source
 *             population pop | 0x80. channel: which encoder output feeds it (environment-defined).
 *   ENV (5):  0 | env<<24 ; scheme | lat_in<<8 | lat_out<<16 | filter_shift<<24 ;
 *             left output x | y<<8 | pop<<16 ; right output (same) ; rate (p65536 at most) ;
 *             force limit (Q16.16 N) ; seed
 *             a closed-loop environment run by the controller (and psim); nodes ignore it.
 *             env 1 = cart-pole (picospinn/cartpole.h).
 *
 *   MODEL (7): x | y<<8 | pop<<16 | model<<24 ; p0 .. p5   (Q16.16)
 *             switch population pop at (x, y) to another neuron model (picospinn/lif.h:
 *             1 Izhikevich a b c d, 2 adaptive-threshold LIF decay_a da, 3 homeostatic LIF drift up
 *             min max, those four in Q8.24). Needs this version.
 *             model | PS_MODEL_UNTIL (0x10; models 2 and 3 only): p4 is a step (a whole number, not
 *             Q16.16) from which the threshold offset stops changing (ps_pop_t.adapt_until). Older
 *             firmware refuses the model byte.
 *   THETA (15): x | y<<8 | pop<<16 ; first | count<<16 ; then count words: the starting threshold offset u of
 *             neurons first .. first + count - 1 of population pop at (x, y), whose MODEL is adaptive (2 or 3),
 *             in that model's own units (ALIF Q16.16, homeostatic Q8.24) in place of 0: a copy of a trained
 *             network starts at its learnt thresholds. After the MODEL (several for a large population:
 *             count is 1..253). Needs this version (older firmware refuses the record type).
 *   STIM kind 2 (current): every neuron gets `weight` on every step from `at` until `period`
 *             (exclusive): a constant current switched on and off.
 *   PROBE (6): x | y<<8 | pop<<16 | neuron<<24
 *             record this neuron's membrane voltage every step while recording (at most
 *             PS_EXP_MAX_PROBES per node; probes beyond that are ignored). Older firmware
 *             rejects the record type, so a blob with probes needs this version.
 *   VPROBE (13): x | y<<8 | pop<<16 ; every (1..65535; the high 16 bits 0)
 *             record every neuron's voltage of the population, on each step whose number from the
 *             start is a multiple of every, while recording locally (docs/19: a tile with PSRAM;
 *             PS_EXP_VPROBE). At most one a population.
 *
 * Synapses that learn (picospinn/plast.h; firmware built without them refuses these records):
 *   PLAST (8): tx | ty<<8 | tpop<<16 | flags<<24 ; a_plus | a_minus<<16 ; d_plus | d_minus<<16 ;
 *             g_lo | g_hi<<16 ; until ; d_e ; norm_total ; norm_every
 *             directly after a PROJ (one-to-one, all-to-all, or fixed probability without a span;
 *             the source's size must be known) and naming the same target: that projection's
 *             synapses each keep a weight g (0 .. 32768 = the projection's weight) and change it
 *             by spike timing. flags: 1 soft bounds, 2 all earlier spikes count, 4 the changes wait
 *             in an eligibility (decaying by d_e /65536 a step) for a reward. a_plus, a_minus:
 *             Q1.15. d_plus, d_minus: the traces' decay per step, /65536. Each synapse starts at
 *             g_lo, or if g_hi > g_lo at g_lo + hash % (g_hi - g_lo + 1). Weights change while the
 *             step after the start is below `until` (0xFFFFFFFF: always). norm_total (0: none; not
 *             for one-to-one): each target neuron's inputs are scaled to add up to this many
 *             g (32768 = one whole weight), neuron j at every step with step % norm_every == j;
 *             both zero or neither.
 *             flags 8 (rewiring, picospinn/plast.h): three words more (a body of 11), the projection
 *             all-to-all and without a fixed total: per_target | every<<16 ; prune | start<<16 (g,
 *             0 .. 32768) ; choose (0 any source, 1 one whose trace is not 0). Each target neuron keeps
 *             at most per_target synapses: the weak taken away, new ones made, neuron j at every step
 *             with step % every == j while learning. Its WEIGHTS, if any, say which synapses there are
 *             at the start (65535: none), in place of the hash's choice.
 *             flags 16 (a range, docs/22): one word more, the body's last (9, or 12 with rewiring): w_min
 *             (Q16.16), what a synapse delivers at g = 0. At g it delivers w_min + (weight - w_min) * g, the
 *             projection's weight being what it delivers at g = 1: with w_min below 0 and the weight above,
 *             a synapse learns to excite or to inhibit. w_min is below the weight, and their difference
 *             a Q16.16 value. Learning, a fixed total and rewiring are about g, as without it; a synapse
 *             that is not there delivers nothing.
 *   STIM kind 3 (reward): at step `at`, and every `period` steps after (0 = once), every projection
 *             into the population that waits for a reward gets `weight` (Q16.16; 1.0 moves each
 *             synapse by its whole eligibility).
 *   WEIGHTS (9): tx | ty<<8 | tpop<<16 | first_hi<<24 ; first | count<<16 ; then count 16-bit values,
 *             two a word after a PLAST (or another WEIGHTS of it): the starting g of its synapses
 *             first + (first_hi << 16) .. + count - 1, in the order source * targets + target (one-to-one:
 *             source). first_hi is 0 but for a rewiring projection of more than 65536 possible synapses.
 *             A place without a synapse takes no value. A rewiring projection's are in order and do not
 *             overlap, and give no target more than per_target.
 *   WPROBE (10): tx | ty<<8 | tpop<<16 ; pre | post<<16 ; plast | every<<16
 *             record the weight of synapse pre -> post of the blob's plast-th PLAST record
 *             (counted from 0) every `every` steps (at most PS_EXP_MAX_WPROBES per node).
 *   WSNAP (14): tx | ty<<8 | tpop<<16 ; plast | every<<16 ; per_step (1..65535; the high 16 bits 0)
 *             record every weight of the blob's plast-th PLAST record, in pieces of per_step synapses
 *             (in the order of WEIGHTS), one piece a step: on a step whose number from the start is
 *             T, piece T % every if there is one. While recording locally (docs/19: a tile with
 *             PSRAM; PS_EXP_VPROBE). At most one a projection.
 *
 * A PROJ's source population may be external (pop | 0x80). conn 3 (ramp) is all-to-all with
 * source neuron i's weight = weight + i * slope; slope is word 3's high 16 bits as a signed
 * Q16.16 value (so |slope| < 0.5). For conn 0 (one-to-one) the same 16 bits are a signed whole number,
 * its offset: source neuron i reaches target neuron i + offset, and nothing where the target has no such
 * neuron. Not with a PLAST record.
 *
 * tools/loader/psload.py writes the same format; tests/test_experiment.c checks
 * that the two agree.
 */
#ifndef PICOSPINN_EXPERIMENT_H
#define PICOSPINN_EXPERIMENT_H

#include <stdbool.h>
#include <stdint.h>
#include "picospinn/profile.h"
#include "picospinn/coords.h"
#include "picospinn/lif.h"
#include "picospinn/net.h"
#include "picospinn/router.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PS_EXP_MAGIC     0x31585350u
#define PS_EXP_HDR_WORDS 5u
/* The largest blob a tile node takes: one with PSRAM (docs/17, the target "tile_psram"), as many words
 * as the flood fill numbers (picospinn/fill.h). A node without PSRAM holds PS_EXP_SRAM_WORDS (the
 * target "tile"), and refuses more. psim and the checks take the larger, so that they run every
 * experiment for the tile; whether one fits a node is for the tools (the target) and the node. */
#ifndef PS_EXP_MAX_WORDS
#define PS_EXP_MAX_WORDS 65536u         /* 256 KiB */
#endif
#define PS_EXP_SRAM_WORDS 4096u         /* 16 KiB: a node without PSRAM */
#ifndef PS_EXP_MAX_POPS_PER_NODE
#define PS_EXP_MAX_POPS_PER_NODE 9u
#endif
/* Memory for one node's neurons (all its populations' PS_POP_BYTES, each rounded up to
 * 4 bytes), as with PS_EXP_MAX_WORDS: a node with PSRAM keeps its blob buffers there and gives
 * their SRAM to its neurons; one without holds PS_EXP_SRAM_NEURON_BYTES. psim takes the larger. */
#ifndef PS_EXP_NEURON_BYTES
#define PS_EXP_NEURON_BYTES 225280u     /* 220 KiB */
#endif
#define PS_EXP_SRAM_NEURON_BYTES 176128u   /* 172 KiB: a node without PSRAM */
#ifndef PS_EXP_MAX_STIM
#define PS_EXP_MAX_STIM  8u
#endif

/* Which form of the experiment blob this firmware reads. Raise it by one whenever the blob gains
 * something older firmware would refuse or misread: a record kind, a longer record, a new value
 * of a field. The nodes (!info) and the tile controller (!ctrl) both say it as "exp N", so a host
 * can tell when one of them is behind the other: the controller reads the same blob for its
 * environment. Firmware from before 2026-11-21 does not say; a host takes that as 0.
 *   1  everything up to a fixed total for a projection that learns (PS_REC_PLAST words 6 and 7)
 *   2  a WORLD record (a world with episodes and up to four outputs) and a DATA record
 *   3  an arena's reward for each side can count turning from the poison (its words 6 and 7); a paddle's
 *      channel 4 (the ball as the paddle sees it)
 *   4  rewiring: a PLAST record's flags 8, and three words more
 *   5  seeds: a PROJ or STIM record's 5th word, its own seed (docs/13-learning.md)
 *   6  a SALT record: what a world's (or an ENV record's) draws mix with in place of the experiment's id
 *   7  a scripted world (a WORLD record of kind 6) and its SCRIPT records (picospinn/wscript.h)
 *   8  a node holds 9 populations, 32 incoming projections and 8 projections that learn (3, 16 and 4 before:
 *      older firmware refuses more with PS_EXP_ERR_TOO_MANY)
 *   9  a range for a projection that learns: a PLAST record's flags 16, and one word more (w_min)
 *  10  a population that takes resets: bit 16 of a POP record's last word (picospinn/lif.h, docs/23)
 *  11  a WORLD record of kind 7, live (docs/24): the tile controller takes its inputs from the
 *      NIB and sends its outputs' counts there; no words of its own
 *  12  the NIB protocol's tile side (docs/25): a live world has up to 16 outputs and is sent their spikes, each
 *      with its neuron, not counts; an external population has up to PS_POP_MAX neurons (EXTPOP's second word).
 *      The controller and the nodes speak new frames to each other (SPK_IN2, SPK_OUT2: picospinn/frame.h), so
 *      both must be at this level for any world or replay to run
 *  13  a one-to-one projection at an offset: the high 16 bits of a PROJ record's word 3, which were 0 for it */
#define PS_EXP_LEVEL 13u

#define PS_POP_RESETS 0x10000u          /* in a POP record's last word */
enum { PS_REC_POP = 1, PS_REC_PROJ = 2, PS_REC_STIM = 3, PS_REC_EXTPOP = 4, PS_REC_ENV = 5, PS_REC_PROBE = 6, PS_REC_MODEL = 7,
       PS_REC_PLAST = 8, PS_REC_WEIGHTS = 9, PS_REC_WPROBE = 10, PS_REC_WORLD = 11, PS_REC_DATA = 12, PS_REC_VPROBE = 13,
       PS_REC_WSNAP = 14, PS_REC_THETA = 15, PS_REC_SALT = 16, PS_REC_SCRIPT = 17 };
/* SCRIPT records (level 7): a scripted world's code, in order, every one but the last 255 words (wscript.h). */
/* A SALT record (level 6): one word, what the world's encoder and the trials draw with (their seed mixed
 * with it) in place of the experiment's id, so that a world draws the same under any id. psload writes one
 * from an experiment's "seed" (docs/13-learning.md, Seeds); without one the id is used, as before. */
#define PS_EXP_THETA_MAX 253u                  /* a THETA record's offsets at most (its body: 2 + count <= 255) */
/* VPROBE and WSNAP (docs/19, stages 2 and 4): the tile with PSRAM records whole populations' voltages and
 * whole projections' weights. Not in the large
 * profile, whose firmware takes such a blob as a bad record, as older firmware does. */
#ifndef PS_EXP_VPROBE
#  if defined(PS_PROFILE_LARGE) && PS_PROFILE_LARGE
#    define PS_EXP_VPROBE 0
#  else
#    define PS_EXP_VPROBE 1
#  endif
#endif
/* A WORLD record (picospinn/world.h): what an ENV record says and more. Its body, of 5 + nout +
 * however many words that kind of world takes:
 *   0  kind | nout << 8 | lat_in << 16 | lat_out << 24
 *   1  seed
 *   2  episodes: pause (steps, 16 bits) | reward when one ends well << 16 | when it ends badly << 24
 *      (signed, in 1/16)
 *   3  the most steps an episode runs (0: no limit); what reaching it means is the kind's affair
 *   4  a reward for each side: every `period` steps (16 bits; 0: never) the world says which of
 *      its first two outputs should be doing more, and by how much (-1 .. 1). The node output 1
 *      is on gets gain << 16 (signed, in 1/256) times that as a reward, the node output 0 is on
 *      gets the opposite. (The two must be on different nodes.)
 *   5  the nout output populations, x | y << 8 | pop << 16 each (nout <= PS_EXP_WORLD_OUT for a live world,
 *      PS_EXP_SCRIPTED_OUT for any other)
 *   .. the kind's own words
 * A DATA record is words for a world to read (pictures to show): its body is the data. */
#define PS_MODEL_MASK  0x0Fu        /* a MODEL record's model byte: the model ... */
#define PS_MODEL_UNTIL 0x10u        /* ... and its adaptation stops at the step in p4 */
#define PS_EXP_WORLD_OUT 16u         /* a live world's outputs at most ... */
#define PS_EXP_SCRIPTED_OUT 4u       /* ... and any other kind's */
#define PS_EXP_WORLD_HDR 5u
#define PS_EXP_MAX_PLAST 8u          /* projections that learn, per node */
#ifndef PS_EXP_MAX_PLAST_SYN
#define PS_EXP_MAX_PLAST_SYN 16384u  /* their synapses, per node, counting twice those that wait for a reward: the tile
                                      * family's most, a node with PSRAM (docs/17, 1b) */
#endif
/* A tile node's first place for its weights (ps_exp_local_t.syn_first): what 16,384 plain synapses take, at 2 bytes
 * each with each projection's rounded up to a word. A synapse that waits for a reward keeps 6 bytes and counts
 * twice, and a projection that rewires keeps 4 bytes a synapse it holds (8 with a reward), so a node's full
 * allowance of those takes up to 48 or 64 KiB, and the ones that do not fit here go to the pool. */
#define PS_EXP_SYN_FIRST_BYTES ((32u << 10) + 4u * PS_EXP_MAX_PLAST)
#define PS_EXP_SRAM_PLAST_SYN 4096u  /* ... on a node without PSRAM (ps_exp_local_t.plast_syn_max) */
#define PS_EXP_MAX_WPROBES 8u        /* weight probes per node */
#ifndef PS_EXP_MAX_PROBES
#define PS_EXP_MAX_PROBES 4u
#endif
#define PS_EXP_EXT_FLAG 0x80u        /* in a PROJ source population: external */
#define PS_EXP_MAX_EXT  16u

typedef enum {
    PS_EXP_OK = 0, PS_EXP_ERR_SHORT, PS_EXP_ERR_MAGIC, PS_EXP_ERR_LENGTH, PS_EXP_ERR_CRC,
    PS_EXP_ERR_RECORD, PS_EXP_ERR_DIMS, PS_EXP_ERR_TOO_MANY, PS_EXP_ERR_MEMORY,
    PS_EXP_ERR_RING,                    /* (no longer returned: ps_exp_extend_net makes a running ring longer instead) */
    PS_EXP_ERR_ROUTES,                  /* a node's routing table is full (PS_RT_MAX_ENTRIES): the firmware's start says so */
} ps_exp_status_t;

const char *ps_exp_status_str(ps_exp_status_t s);
uint32_t ps_crc32(const void *data, uint32_t len);
uint32_t ps_crc32_more(uint32_t crc, const void *data, uint32_t len);   /* the CRC of what came before (0 at first), carried on */

/* Validate a blob: magic, length, CRC, record framing. */
ps_exp_status_t ps_exp_check(const uint32_t *w, uint32_t nwords);
static inline uint32_t ps_exp_id(const uint32_t *w) { return w[2]; }
static inline ps_dims_t ps_exp_dims(const uint32_t *w) { return (ps_dims_t){ (uint8_t)(w[3] & 0xFFu), (uint8_t)((w[3] >> 8) & 0xFFu) }; }

/* One stimulus for this node: at step `at` after start (and every `period`
 * steps if period > 0), add `weight` to every neuron of local population `pop`. */
typedef struct { uint8_t pop_index, kind; uint32_t at, period, seed; ps_q16_t weight; } ps_stim_t;
/* One weight probe on this node: synapse pre -> post of local plastic projection `plast`. */
typedef struct { uint8_t plast, pop_id; uint16_t ordinal, pre, post, every; } ps_wprobe_t;

typedef struct {
    ps_pop_t *pops;                     /* caller's storage: PS_EXP_MAX_POPS_PER_NODE */
    void *mem;                          /* caller's neuron memory, 4-byte aligned ... */
    uint32_t mem_bytes;                 /* ... of this many bytes (PS_EXP_NEURON_BYTES) */
    uint32_t mem_used;                  /* set by ps_exp_build_net */
    void    *syn_mem;                   /* optional (a node with PSRAM): where the weights that learn go ... */
    uint32_t syn_bytes;                 /* ... of this many bytes; 0 or absent: they come out of mem */
    uint32_t syn_used;                  /* set by ps_exp_build_net */
    void    *syn_first;                 /* optional, with syn_mem: a place tried first for each projection's weights (a
                                         * node's SRAM: memory behind a cache is slower once the weights outgrow the cache) */
    uint32_t syn_first_bytes;           /* ... of this many bytes (a tile node: PS_EXP_SYN_FIRST_BYTES) */
    uint32_t syn_first_used;            /* set by ps_exp_build_net */
    uint32_t plast_syn_max;             /* synapses that learn here at most (as PS_EXP_MAX_PLAST_SYN counts them);
                                         * 0: PS_EXP_MAX_PLAST_SYN. A node without PSRAM: PS_EXP_SRAM_PLAST_SYN */
    ps_stim_t stim[PS_EXP_MAX_STIM];
    uint8_t nstim;
    uint8_t pop_ids[PS_EXP_MAX_POPS_PER_NODE];   /* key population number of each local pop */
#if PS_NET_PLASTIC
    ps_plast_t plast[PS_EXP_MAX_PLAST];          /* this node's projections that learn, in record order */
    uint16_t plast_ordinal[PS_EXP_MAX_PLAST];    /* each one's number among the blob's PLAST records */
    uint8_t  plast_pop[PS_EXP_MAX_PLAST];        /* and its target's key population number */
    uint8_t  nplast;
    ps_wprobe_t wprobe[PS_EXP_MAX_WPROBES];
    uint8_t  nwprobe;
#endif
} ps_exp_local_t;

/* Growing a running experiment (psim_extend; the large host's own extend call). A larger blob may be loaded
 * into a running one, between two steps, when it only adds: populations, with what reaches them,
 * on nodes the running one leaves empty, and projections into running populations (below). Each
 * node's own records (those naming it in body word 0: POP, PROJ and PLAST and WEIGHTS and WPROBE by
 * target, STIM, PROBE, MODEL) are what it builds from; those the larger blob gives an empty node are
 * built there as at the start, and a node in use whose records differ must pass ps_exp_node_grows. Routes are made anew from the larger
 * blob on every node, which is how a projection from a running population reaches a new one.
 *
 * ps_exp_node_sigs: one signature for each node, in node index order (w * h of them): 0 for a node
 * with no records of its own, otherwise a 64-bit hash of its records, in order.
 * ps_exp_grows: whether `big` can be loaded into a running `old`, apart from the nodes: the same
 * id and torus, the same records that are not a node's own (external populations, the world, its
 * data), and the old blob's projections that learn, in order, the first of the larger blob's (a
 * weight probe names one by its place among them). Both blobs must pass ps_exp_check. */
typedef enum { PS_GROW_OK = 0, PS_GROW_HEADER, PS_GROW_SHARED, PS_GROW_LEARNING, PS_GROW_NODE } ps_grow_t;
void ps_exp_node_sigs(const uint32_t *w, uint64_t *sig);
ps_grow_t ps_exp_grows(const uint32_t *old, const uint32_t *big);
const char *ps_grow_str(ps_grow_t g);

/* A node in use may grow too, by projections into its populations (a network that arrives reaching
 * into a running one): ps_exp_node_grows says whether `big` only adds those to what `old` gives the
 * node. Its records are taken in units (a PROJ with the PLAST and WEIGHTS after it is one); of
 * every kind, the old node's are the first of the larger blob's, unchanged; and only projections
 * and weight probes are added. ps_exp_extend_net then adds them to the node built from `old` (and
 * running), as ps_exp_build_net would have built them: each projection, its learning state from
 * the node's memory after what is there, and its weight probes; then compiles the node again. A
 * projection longer than its target's ring makes the ring longer (and the rings of sources due of
 * the projections into it that learn, which are as long): the population's state, and what the rings
 * hold for the steps from `now` (the next step to run) on, moved to a block of the node's memory after
 * what is there (the old one a hole until the next load). A net that held rows (ps_net_hold) then
 * holds none: the caller holds again if it will. PS_EXP_ERR_MEMORY if it does not fit. Nothing that is
 * there changes: what the node holds of the run (voltages, rings, weights, traces) stays.
 * A projection that learns is new, though: its traces start empty, so it learns from the step it
 * comes, not as one there from the start (which would have seen its target fire before).
 * On an error the node may be part-grown: ps_exp_net_undo, with what ps_exp_net_mark kept before,
 * takes it back to as it was. */
bool ps_exp_node_grows(const uint32_t *old, const uint32_t *big, ps_coord_t here);
ps_exp_status_t ps_exp_extend_net(const uint32_t *old, const uint32_t *big, ps_coord_t here, ps_net_t *net, ps_exp_local_t *local,
                                  uint32_t now);
typedef struct {
    uint8_t nproj, nplast, local_nplast, nwprobe;
    uint32_t mem_used, syn_used, syn_first_used;
    struct { ps_q16_t *in, *v, *u; uint8_t *refr; uint16_t slots; } pop[PS_EXP_MAX_POPS_PER_NODE];   /* (rings grown) */
    struct { uint32_t *ring; uint16_t slots; } plast[PS_EXP_MAX_PLAST];
} ps_exp_mark_t;
void ps_exp_net_mark(const ps_net_t *net, const ps_exp_local_t *local, ps_exp_mark_t *m);
void ps_exp_net_undo(ps_net_t *net, ps_exp_local_t *local, const ps_exp_mark_t *m);

/* Shrinking a running experiment (psim_shrink; the large host's own shrink call): a smaller blob may be loaded
 * into a running one, between two steps, when it only takes away: whole nodes (every record of the
 * node gone: the node is emptied), and projections into running populations, with their learning and
 * weight probes. A node that keeps something must keep its populations, models, stimuli and probes
 * exactly, and its projections in units (a PROJ with its PLAST and WEIGHTS), in order, unchanged.
 *
 * ps_exp_shrinks: the same id and torus, and the same records that every node shares.
 * ps_exp_node_shrinks: whether `small` only takes projections (and weight probes) from what `old` gives
 * this node; keep[j] (for the node's projections, in order: at most nkeep) says which stay, and *nold how
 * many `old` gives it (the running node must have as many). Where two units are the same, the first
 * ones stay. A weight probe is compared but for the number it names its projection by (renumbered).
 * ps_exp_reduce_net: takes the others away from the running node built from `old`: their projections
 * and learning state (its memory is left where it was: a hole until the next load), and makes its
 * weight probes again from `small`. What a static projection taken away had sent on its way is in its
 * target's ring, and lands; what one that learns had (in its own ring of sources due) goes with it. With apply false it only checks that it can (the weight probes
 * name what stays), and changes nothing; with apply true, after such a check, it does not fail.
 * ps_exp_renumber: a node's projections that learn are numbered among the blob's PLAST records (a
 * weight probe names one so); after a shrink, every node's numbers are worked out again from `small`. */
ps_grow_t ps_exp_shrinks(const uint32_t *old, const uint32_t *small);
bool ps_exp_node_shrinks(const uint32_t *old, const uint32_t *small, ps_coord_t here, bool *keep, unsigned nkeep, unsigned *nold);
ps_exp_status_t ps_exp_reduce_net(const uint32_t *small, ps_coord_t here, ps_net_t *net, ps_exp_local_t *local,
                                  const bool *keep, bool apply);
void ps_exp_renumber(const uint32_t *w, ps_coord_t here, ps_exp_local_t *local);

/* Neural side: build this node's populations, projections and stimuli into net.
 * Each population gets a delay ring just long enough for the longest delay (plus
 * span) of the projections into it, and its state from local->mem in record order;
 * PS_EXP_ERR_MEMORY if they do not all fit. The blob must already pass ps_exp_check.
 *
 * Population sizes above 255: a POP record keeps n's low byte in body word 0 (bits
 * 24..31) and its high byte in body word 5 (bits 8..15, above refrac). A PROBE
 * record's neuron keeps its low byte in bits 24..31 and bits 8..11 in bits 20..23
 * (population numbers fit in bits 16..19). Older blobs have zeros there. */
ps_exp_status_t ps_exp_build_net(const uint32_t *w, ps_coord_t here, ps_net_t *net, ps_exp_local_t *local);
/* Apply this node's stimuli for step r after the start (local step t). The same
 * function runs on the nodes and in the host simulator. */
void ps_exp_apply_stim(const ps_exp_local_t *local, uint32_t r, uint32_t t);

/* Routing side: add this node's multicast entries for every source population
 * that has projections, toward all of that source's target nodes. Where a ring
 * tie (a destination exactly halfway round an even ring) makes two shortest
 * trees, even neurons take one and odd neurons the other, so parallel links
 * share the load. Returns the
 * number of entries added (call ps_rt_compile() afterwards), or -1 on error. */
int ps_exp_build_routes(const uint32_t *w, ps_coord_t here, ps_router_t *rt);

/* External populations and the environment (controller and psim side). */
typedef struct { ps_coord_t at; uint8_t pop, channel, kind; uint16_t n; } ps_ext_pop_t;
/* Its size as a world takes it: a world that makes a population's spikes is only given one of 255 neurons or fewer
 * (ps_exp_check). */
static inline uint8_t ps_ext_n8(const ps_ext_pop_t *x) { return (uint8_t)x->n; }
/* Fill ext[] (up to max) in record order; returns the count. */
unsigned ps_exp_ext_pops(const uint32_t *w, ps_ext_pop_t *ext, unsigned max);
/* The ENV record's body (7 words), or 0 if there is none. */
const uint32_t *ps_exp_env(const uint32_t *w);
/* The body of the WORLD record and how many words it has, or 0. */
const uint32_t *ps_exp_world(const uint32_t *w, uint32_t *nbody);
/* What a world's draws mix with: a SALT record's word if the blob has one, else the experiment's id. */
uint32_t ps_exp_salt(const uint32_t *w);
/* The words of the DATA records, taken together in order: how many, and word k (0 past the end). */
uint32_t ps_exp_data_words(const uint32_t *w);
uint32_t ps_exp_data_at(const uint32_t *w, uint32_t k);
/* The populations a world watches, x | y << 8 | pop << 16 each, from the WORLD record or else
 * the ENV record (its two). Returns how many (0 with no world). */
unsigned ps_exp_outputs(const uint32_t *w, uint32_t out[PS_EXP_WORLD_OUT]);

/* Voltage probes on this node, in record order: local population index (into
 * net->pops) and neuron. Probes naming a population this node does not have are
 * skipped. Returns the count (at most max). */
typedef struct { uint8_t pop_index, pop_id; uint16_t neuron; } ps_probe_t;
#if PS_EXP_VPROBE
/* A VPROBE for this node: local population pop_index (key number pop_id), every `every` steps. */
typedef struct { uint8_t pop_index, pop_id; uint16_t every; } ps_vprobe_t;
/* This node's VPROBE records, at most max, in blob order (one a population; one beyond is ignored). */
unsigned ps_exp_vprobes(const uint32_t *w, ps_coord_t here, const ps_exp_local_t *local, uint8_t npops,
                        ps_vprobe_t *out, unsigned max);
#if PS_NET_PLASTIC
/* A WSNAP for this node: local plastic projection `plast` (local->plast[], its number among the blob's
 * PLAST records `ordinal`, its target's key number pop_id), every `every` steps, per_step synapses a step. */
typedef struct { uint8_t plast, pop_id; uint16_t ordinal, every, per_step; } ps_wsnap_t;
/* This node's WSNAP records, at most max, in blob order (one a projection; one beyond, or one naming no
 * projection of this node that learns, is ignored). After ps_exp_build_net. */
unsigned ps_exp_wsnaps(const uint32_t *w, ps_coord_t here, const ps_exp_local_t *local, ps_wsnap_t *out, unsigned max);
/* Synapse s of a projection that learns, as pre -> post (the order of WEIGHTS). */
static inline void ps_exp_syn_ends(const ps_plast_t *pl, uint32_t s, uint16_t *pre, uint16_t *post) {
    if (pl->dense) { *pre = (uint16_t)(s / pl->tgt_n); *post = (uint16_t)(s % pl->tgt_n); }
    else *pre = *post = (uint16_t)s;
}
#endif
#endif
unsigned ps_exp_probes(const uint32_t *w, ps_coord_t here, const ps_exp_local_t *local, uint8_t npops,
                       ps_probe_t *out, unsigned max);

/* Writer, used by the built-in default experiment and by the tests. */
typedef struct { uint32_t *w; uint32_t cap, n, nrec; bool overflow; uint32_t plast_at; } ps_exp_writer_t;
/* Right after its ps_exp_pop: the population takes resets (PS_POP_RESETS). */
void ps_exp_pop_resets(ps_exp_writer_t *wr);
void ps_exp_begin(ps_exp_writer_t *wr, uint32_t *buf, uint32_t cap, uint32_t id, ps_dims_t d);
void ps_exp_pop(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint16_t n, const ps_lif_params_t *p);
void ps_exp_proj(ps_exp_writer_t *wr, ps_coord_t src, uint8_t spop, ps_coord_t tgt, uint8_t tpop,
                 ps_conn_t conn, ps_q16_t weight, uint16_t delay);
void ps_exp_stim(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint32_t step, uint32_t period, ps_q16_t weight);
/* p256: connection probability x 256 (1..255); span: extra delay 0..span per synapse */
void ps_exp_proj_prob(ps_exp_writer_t *wr, ps_coord_t src, uint8_t spop, ps_coord_t tgt, uint8_t tpop,
                      uint8_t p256, ps_q16_t weight, uint8_t delay, uint8_t span);
/* p65536: probability per neuron per step x 65536 */
void ps_exp_stim_poisson(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint32_t from, uint16_t p65536, ps_q16_t weight);
void ps_exp_proj_ramp(ps_exp_writer_t *wr, ps_coord_t src, uint8_t spop, ps_coord_t tgt, uint8_t tpop,
                      ps_q16_t weight, ps_q16_t slope, uint8_t delay);
void ps_exp_extpop(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint16_t n, uint8_t channel, uint8_t kind);
void ps_exp_env_rec(ps_exp_writer_t *wr, const uint32_t body[7]);
void ps_exp_world_rec(ps_exp_writer_t *wr, const uint32_t *body, unsigned n);
void ps_exp_salt_rec(ps_exp_writer_t *wr, uint32_t salt);
void ps_exp_data_rec(ps_exp_writer_t *wr, const uint32_t *body, unsigned n);
void ps_exp_probe(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint16_t neuron);
#if PS_EXP_VPROBE
void ps_exp_vprobe(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint16_t every);
void ps_exp_wsnap(ps_exp_writer_t *wr, ps_coord_t tgt, uint8_t tpop, uint16_t plast, uint16_t every, uint16_t per_step);
#endif
void ps_exp_model(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint8_t model, const ps_q16_t params[PS_MODEL_PARAMS]);
/* THETA: neurons first .. first + count - 1 (count 1..253; else the writer overflows) start at offsets u[0 .. count - 1] */
void ps_exp_theta(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint16_t first, uint8_t count, const ps_q16_t *u);
void ps_exp_stim_current(ps_exp_writer_t *wr, ps_coord_t at, uint8_t pop, uint32_t from, uint32_t until, ps_q16_t weight);
/* After a ps_exp_proj or ps_exp_proj_prob to the same target: that projection learns. */
void ps_exp_plast(ps_exp_writer_t *wr, ps_coord_t tgt, uint8_t tpop, uint8_t flags, uint16_t a_plus, uint16_t a_minus,
                  uint16_t d_plus, uint16_t d_minus, uint16_t g_lo, uint16_t g_hi, uint32_t until, uint16_t d_e,
                  uint32_t norm_total, uint16_t norm_every);
/* ps_exp_plast for a projection that rewires (picospinn/plast.h; it must be all-to-all): the record with
 * flags 8 and its three words more. */
void ps_exp_plast_rewire(ps_exp_writer_t *wr, ps_coord_t tgt, uint8_t tpop, uint8_t flags, uint16_t a_plus, uint16_t a_minus,
                         uint16_t d_plus, uint16_t d_minus, uint16_t g_lo, uint16_t g_hi, uint32_t until, uint16_t d_e,
                         uint16_t per_target, uint16_t every, uint16_t prune, uint16_t start, uint8_t choose);
/* Right after its ps_exp_plast or ps_exp_plast_rewire: a range (PS_PLAST_RANGE), w_min the weight at g = 0. */
void ps_exp_plast_range(ps_exp_writer_t *wr, ps_q16_t w_min);
/* After its ps_exp_plast: count (1..506) starting weights from synapse `first` on. For a projection that
 * rewires they say which synapses there are: PS_PLAST_ABSENT none, any other value one, at that weight; its
 * records must then come in order without overlapping, and leave no target more than per_target (the
 * node refuses the blob otherwise, PS_EXP_ERR_RECORD, counting with those not given still the ones rewiring
 * chose at the start; the tools write them all, in order). */
void ps_exp_weights(ps_exp_writer_t *wr, ps_coord_t tgt, uint8_t tpop, uint32_t first, uint16_t count, const uint16_t *g);
void ps_exp_wprobe(ps_exp_writer_t *wr, ps_coord_t tgt, uint8_t tpop, uint16_t plast, uint16_t pre, uint16_t post, uint16_t every);
/* Fill in length and CRC; returns the blob length in words (0 on overflow). */
uint32_t ps_exp_end(ps_exp_writer_t *wr);

/* The synfire ring as an experiment blob (the nodes' built-in default). */
uint32_t ps_exp_write_synfire(uint32_t *buf, uint32_t cap, uint32_t id, ps_dims_t d,
                              uint16_t n, ps_q16_t weight, uint16_t delay, uint8_t pop);

#ifdef __cplusplus
}
#endif
#endif
