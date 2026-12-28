/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Loading an experiment over the links (M7): flood-fill of the blob, start/stop
 * beacons, and the time alignment that lets every node start on the same
 * global step.
 *
 * Loader messages are nearest-neighbour data packets (they use credits, unlike
 * link control, opcodes 0..2), key[31:28] = opcode:
 *   FILL   (4): key[27:24] session, [23:16] pass, [15:0] word index; payload = word
 *   TIME   (5): key[15:0] beacon seq; payload = the root's step at the SYNC edge just seen
 *   START  (6): key[27:24] session, [15:0] beacon seq; payload = global start step
 *   STOP   (7): key[27:24] session, [15:0] beacon seq
 *
 * Flooding: a node forwards a FILL word on every other UP port the first time
 * it sees that word in a pass. The root repeats the whole blob with a higher
 * pass number to repair losses; complete nodes forward the repeat once more, so
 * repairs reach nodes beyond them. TIME/START/STOP are beacons the root repeats;
 * a node forwards each beacon sequence number once.
 *
 * Nodes report to the root with P2P packets on service PS_SVC_LOADER:
 *   arg[15:8] = code, arg[3:0] = session; payload = sender and a 20-bit value.
 */
#ifndef PICOSPINN_FILL_H
#define PICOSPINN_FILL_H

#include <stdbool.h>
#include <stdint.h>
#include "picospinn/packet.h"
#include "picospinn/keys.h"
#include "picospinn/coords.h"
#include "picospinn/experiment.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PS_NN_FILL  4u
#define PS_NN_TIME  5u
#define PS_NN_START 6u
#define PS_NN_STOP  7u

enum {                       /* loader report codes (P2P to the root) */
    PS_LD_LOADED  = 1,       /* blob complete and valid; payload = experiment id */
    PS_LD_RUNNING = 2,       /* running; payload = global start step */
    PS_LD_STOPPED = 3,       /* loaded, not running; payload = experiment id */
    PS_LD_ERROR   = 4,       /* payload = ps_exp_status_t (or 0x100 + reason) */
    PS_LD_EMPTY   = 5,       /* no complete blob for the beacon's session */
};
#define PS_LD_ERR_NOT_ALIGNED 0x101u   /* START before time alignment */

static inline uint32_t ps_nn_op(const ps_packet_t *p)      { return p->key >> 28; }
static inline uint8_t  ps_nn_session(const ps_packet_t *p) { return (uint8_t)((p->key >> 24) & 0xFu); }
static inline uint8_t  ps_nn_pass(const ps_packet_t *p)    { return (uint8_t)((p->key >> 16) & 0xFFu); }
static inline uint16_t ps_nn_low(const ps_packet_t *p)     { return (uint16_t)(p->key & 0xFFFFu); }
static inline bool ps_is_loader(const ps_packet_t *p) {
    return ps_pkt_type(p) == PS_PKT_NN && ps_nn_op(p) >= PS_NN_FILL && ps_nn_op(p) <= PS_NN_STOP;
}

static inline ps_packet_t ps_fill_packet(uint8_t session, uint8_t pass, uint16_t index, uint32_t word) {
    return ps_packet_make_payload(PS_PKT_NN, 0, (PS_NN_FILL << 28) | ((uint32_t)(session & 0xFu) << 24) |
                                  ((uint32_t)pass << 16) | index, word);
}
static inline ps_packet_t ps_beacon(uint32_t op, uint8_t session, uint16_t seq, uint32_t value) {
    return ps_packet_make_payload(PS_PKT_NN, 0, (op << 28) | ((uint32_t)(session & 0xFu) << 24) | seq, value);
}
/* Reports carry the sender in the payload (P2P keys hold only the destination):
 * payload = x | y << 6 | (value & 0xFFFFF) << 12. */
static inline ps_packet_t ps_ld_report(uint8_t code, uint8_t session, ps_coord_t from, uint32_t value) {
    return ps_packet_make_payload(PS_PKT_P2P, 0, ps_p2p_key(0, 0, PS_SVC_LOADER, (uint16_t)(((unsigned)code << 8) | (session & 0xFu))),
                                  (uint32_t)(from.x & 63u) | ((uint32_t)(from.y & 63u) << 6) | ((value & 0xFFFFFu) << 12));
}
static inline uint8_t  ps_ld_code(const ps_packet_t *p)    { return (uint8_t)(ps_p2p_arg(p->key) >> 8); }
static inline uint8_t  ps_ld_session(const ps_packet_t *p) { return (uint8_t)(ps_p2p_arg(p->key) & 0xFu); }
static inline ps_coord_t ps_ld_from(const ps_packet_t *p)  { return (ps_coord_t){ (uint8_t)(p->payload & 63u), (uint8_t)((p->payload >> 6) & 63u) }; }
static inline uint32_t ps_ld_value(const ps_packet_t *p)   { return p->payload >> 12; }
/* 16-bit sequence comparison: a is newer than b */
static inline bool ps_seq_newer(uint16_t a, uint16_t b) { return (int16_t)(a - b) > 0; }

/* ---- receiving a blob ---- */
/* The flood fill numbers a blob's words with 16 bits (ps_fill_packet): it carries the tile's blobs,
 * never more than 65536 words whatever the build profile allows (picospinn/profile.h). A node
 * receives into a buffer of its own capacity (PS_EXP_SRAM_WORDS without PSRAM). */
#if PS_EXP_MAX_WORDS > 65536u
#define PS_FILL_MAX_WORDS 65536u
#else
#define PS_FILL_MAX_WORDS PS_EXP_MAX_WORDS
#endif
/* bytes of the two bitmaps (which words are here, which forwarded) for a buffer of cap words */
#define PS_FILL_MAP_BYTES(cap) (2u * (((cap) + 7u) / 8u))

typedef struct {
    uint32_t *buf;                 /* cap words */
    uint32_t cap;                  /* at most PS_FILL_MAX_WORDS; a longer blob fails (PS_EXP_ERR_LENGTH) */
    uint8_t  *have_map;            /* the first half of the maps given to ps_fill_init */
    uint8_t  *fwd_map;             /* forwarded in the current pass */
    uint8_t  session, pass;
    bool     active;               /* some session has started arriving */
    uint32_t have, need;           /* words present; total once word 1 has arrived */
    bool     complete;             /* every word present and ps_exp_check passed */
    ps_exp_status_t status;        /* result of the check once every word is present */
    uint32_t dup, out_of_range, sessions;
} ps_fill_t;

enum { PS_FILL_FORWARD = 1, PS_FILL_COMPLETED = 2, PS_FILL_NEW_PASS = 4, PS_FILL_FAILED = 8 };

/* buf: cap words (at most PS_FILL_MAX_WORDS); maps: PS_FILL_MAP_BYTES(cap) bytes, both kept. */
void ps_fill_init(ps_fill_t *f, uint32_t *buf, uint32_t cap, uint8_t *maps);
/* A FILL word arrived. Returns PS_FILL_* flags: FORWARD if it should go on to
 * the other UP ports; COMPLETED the moment the blob becomes complete and valid;
 * FAILED if every word is present but the check fails; NEW_PASS when a repeat
 * pass starts (a complete node should report LOADED again, in case the root
 * missed it). A word from another session discards the old blob, and so does
 * a word that contradicts one already held (a stale blob under a reused session
 * number, e.g. after the root restarts). */
unsigned ps_fill_word(ps_fill_t *f, uint8_t session, uint8_t pass, uint16_t index, uint32_t word);
/* Install a complete blob directly (the root's copy, or the built-in default). */
ps_exp_status_t ps_fill_install(ps_fill_t *f, uint8_t session, const uint32_t *w, uint32_t nwords);

/* ---- time alignment ----
 * Every node counts the same SYNC edges, but from its own power-up, so global
 * step = local step + offset. The root sends TIME(T) just after its edge T. A
 * receiver that is less than PS_TS_WINDOW_US past its own latest edge takes
 * T - local as a candidate; two agreeing candidates in a row set the offset
 * (one stray sample can never move it). */
#define PS_TS_WINDOW_US 700u
#define PS_TS_CONFIRM   4u      /* agreeing samples needed to move an established offset */
typedef struct {
    uint32_t offset, candidate; bool aligned, have_candidate;
    uint8_t streak;             /* consecutive samples agreeing on `candidate` */
    bool trouble;               /* this node missed or gained an edge: realign on 2 samples */
    uint32_t samples, used, changes, rejected;
} ps_timesync_t;
/* Once aligned, the offset can only really change if this node missed or gained
 * a SYNC edge (every node counts the same edges). Without that, a sample that
 * disagrees is far likelier to be a TIME packet delayed past the next edge by
 * link traffic, so moving the offset takes PS_TS_CONFIRM agreeing samples in a
 * row; after ps_timesync_trouble() it takes two, as for the first alignment. */
static inline void ps_timesync_trouble(ps_timesync_t *ts) { ts->trouble = true; }
bool ps_timesync_sample(ps_timesync_t *ts, uint32_t T, uint32_t local_tick, uint32_t us_since_edge);
static inline uint32_t ps_global_step(const ps_timesync_t *ts, uint32_t local_tick) { return local_tick + ts->offset; }

#ifdef __cplusplus
}
#endif
#endif
