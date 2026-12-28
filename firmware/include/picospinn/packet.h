/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * PicoSpinn link packet format (SPEC.md §4.2).
 *
 *   40-bit packet = 8-bit control + 32-bit key
 *   72-bit packet = 8-bit control + 32-bit key + 32-bit payload
 *
 * Control byte:
 *   bit 0     parity (odd, over the whole packet including payload)
 *   bit 1     payload present
 *   bits 3:2  timestamp phase (Gray sequence 00 -> 01 -> 11 -> 10)
 *   bits 5:4  reserved (SpiNNaker: seq / emergency)
 *   bits 7:6  type: 00 MC, 01 P2P, 10 NN, 11 FR
 *
 * Two word formats:
 *   - ps_packet_to_words(): [ctrl][key]([payload]), one field per word, for
 *     queues and DMA rings in RAM;
 *   - ps_packet_to_bitstream(): the bits as sent on the wire (LSB first,
 *     control byte first), packed contiguously, for the link TX program.
 *
 * Portable C: no SDK dependencies, so it is unit-tested on the host.
 */
#ifndef PICOSPINN_PACKET_H
#define PICOSPINN_PACKET_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PS_PKT_MC  = 0, /* multicast spike, source-addressed key   */
    PS_PKT_P2P = 1, /* point-to-point, destination-addressed   */
    PS_PKT_NN  = 2, /* nearest neighbour                       */
    PS_PKT_FR  = 3  /* fixed route (towards the host)          */
} ps_pkt_type_t;

#define PS_CTRL_PARITY      0x01u
#define PS_CTRL_PAYLOAD     0x02u
#define PS_CTRL_TPHASE_SHIFT 2
#define PS_CTRL_TPHASE_MASK (0x3u << PS_CTRL_TPHASE_SHIFT)
#define PS_CTRL_TYPE_SHIFT  6
#define PS_CTRL_TYPE_MASK   (0x3u << PS_CTRL_TYPE_SHIFT)

typedef struct {
    uint8_t  ctrl;
    uint32_t key;
    uint32_t payload; /* valid only if ctrl & PS_CTRL_PAYLOAD */
} ps_packet_t;

static inline ps_pkt_type_t ps_pkt_type(const ps_packet_t *p) {
    return (ps_pkt_type_t)((p->ctrl & PS_CTRL_TYPE_MASK) >> PS_CTRL_TYPE_SHIFT);
}
static inline bool ps_pkt_has_payload(const ps_packet_t *p) {
    return (p->ctrl & PS_CTRL_PAYLOAD) != 0;
}
static inline uint8_t ps_pkt_tphase(const ps_packet_t *p) {
    return (uint8_t)((p->ctrl & PS_CTRL_TPHASE_MASK) >> PS_CTRL_TPHASE_SHIFT);
}

/* Build a packet with correct parity. */
ps_packet_t ps_packet_make(ps_pkt_type_t type, uint8_t tphase, uint32_t key);
ps_packet_t ps_packet_make_payload(ps_pkt_type_t type, uint8_t tphase,
                                   uint32_t key, uint32_t payload);

/* Recompute and set the parity bit (after editing any field). */
void ps_packet_set_parity(ps_packet_t *p);

/* True if the packet has odd parity overall. */
bool ps_packet_parity_ok(const ps_packet_t *p);

/* Number of bits on the wire: 40 or 72. */
static inline unsigned ps_packet_bits(const ps_packet_t *p) {
    return ps_pkt_has_payload(p) ? 72u : 40u;
}

/* FIFO packing. Returns the number of words written (2 or 3). */
unsigned ps_packet_to_words(const ps_packet_t *p, uint32_t words[3]);
/* Rebuild from FIFO words; n must be 2 or 3 and agree with the payload flag.
 * Returns false on a framing mismatch (n disagrees with the payload flag). */
bool ps_packet_from_words(const uint32_t *words, unsigned n, ps_packet_t *out);
/* Words a receiver must collect once it has seen word 0 (1 or 2 more). */
static inline unsigned ps_words_following(uint32_t word0) {
    return (word0 & PS_CTRL_PAYLOAD) ? 2u : 1u;
}

/* Serial bit stream (what goes on the wire, LSB first): control byte, key,
 * then payload. Packed contiguously into 32-bit words for the TX PIO program:
 * word 0 bit 0 is the first bit sent. Returns the bit count (40 or 72);
 * writes 2 or 3 words. */
unsigned ps_packet_to_bitstream(const ps_packet_t *p, uint32_t words[3]);
/* Rebuild a packet from received bits (bits[i] = i-th bit on the wire, 0/1).
 * Returns false unless n is 40 or 72 and agrees with the payload flag. */
bool ps_packet_from_bits(const uint8_t *bits, unsigned n, ps_packet_t *out);

/* Word-packed receiver output (link_rx.pio): the packet's bitstream words, the
 * last one partial (its k bits in [31:32-k], the rest zero), then the marker
 * 0xFFFFFFFF - nbits. A 40-bit packet is 3 words, a 72-bit one 4.
 * ps_rxwords_expected(word0) is how many words (marker included) to collect
 * once the first word has arrived (the payload flag is in its control byte).
 * ps_packet_from_rxwords checks the marker's bit count and the partial word,
 * and rebuilds the packet; false means a framing error. */
static inline unsigned ps_rxwords_expected(uint32_t word0) { return (word0 & PS_CTRL_PAYLOAD) ? 4u : 3u; }
static inline bool ps_rxword_is_marker(uint32_t w) { return (w >> 8) == 0xFFFFFFu; }
bool ps_packet_from_rxwords(const uint32_t *w, unsigned n, ps_packet_t *out);

/* Framer for the receiver's word stream: feed words one at a time. After a
 * framing error it discards words up to the next marker-like word (top 24 bits
 * set), which ends the damaged packet, and starts again from the one after. */
typedef struct { uint32_t w[4]; unsigned n; bool resync; } ps_rxframer_t;
typedef enum { PS_RXF_NONE, PS_RXF_PACKET, PS_RXF_FRAMING } ps_rxf_event_t;
/* *nbits gets the bit count the marker reports (or 0 if there was none). */
ps_rxf_event_t ps_rxframer_push(ps_rxframer_t *f, uint32_t word, ps_packet_t *out, unsigned *nbits);

/* Timestamp phase: Gray sequence 00 -> 01 -> 11 -> 10 -> 00. */
uint8_t ps_tphase_next(uint8_t phase);
/* The phase stamped on a spike sent in global step g: g mod 4, Gray coded. */
static inline uint8_t ps_tphase_of_step(uint32_t g) {
    uint8_t b = (uint8_t)(g & 3u);
    return (uint8_t)(b ^ (b >> 1));
}
/* How many steps ago (0..3, mod 4) a packet stamped `phase` was sent, seen in global step g. */
static inline uint32_t ps_tphase_age(uint32_t g, uint8_t phase) {
    uint8_t b = (uint8_t)((phase & 3u) ^ ((phase >> 1) & 1u));      /* Gray -> binary */
    return (g - b) & 3u;
}
/* The step a packet stamped `phase` was sent in, seen while processing global step
 * g, as an offset from g in -2..+1: two phases can only tell four steps apart, and
 * "sent next step" (a receiver that has fallen a step behind) is likelier than
 * "sent three steps ago" (a link three steps late). */
static inline int32_t ps_tphase_sent_offset(uint32_t g, uint8_t phase) {
    uint32_t a = ps_tphase_age(g, phase);
    return a == 3u ? 1 : -(int32_t)a;
}
/* A packet sent two phases ago is errant and goes to the monitor core. */
static inline bool ps_tphase_is_errant(uint8_t now, uint8_t sent) {
    return ((now ^ sent) & 0x3u) == 0x3u;
}

#ifdef __cplusplus
}
#endif
#endif
