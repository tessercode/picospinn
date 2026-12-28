/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Frames on the side channel between a node and the tile controller (docs/08 §5).
 *
 * A frame is  type (1) | payload (0..PS_FR_MAX) | CRC-16/CCITT of type+payload (2, little end),
 * COBS-encoded, with a 0x00 delimiter before and after. A receiver resynchronises at the next zero
 * byte after any error; a frame with a bad CRC is dropped and counted. The leading zero ends any
 * garbage the receiver may have collected (a sender that just rebooted, a line that glitched), so
 * the first real frame after it is not lost.
 */
#ifndef PICOSPINN_FRAME_H
#define PICOSPINN_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PS_FR_MAX 250u                                   /* payload bytes */
#define PS_FR_ENCODED_MAX (PS_FR_MAX + 3u + (PS_FR_MAX + 3u) / 254u + 3u)

enum {
    PS_FR_TEXT = 1,      /* console bytes, both ways */
    PS_FR_CTRL = 2,      /* control, both ways: op byte, then (PS_CTRL_*) */
    PS_FR_SPK_IN = 3,    /* (until experiment level 12: global step, then (pop, neuron) pairs of a byte each.
                            Nothing sends it now, and a node takes no notice of one) */
    PS_FR_SPK_OUT = 4,   /* (until level 12: global step, then (output, count) pairs of a byte each. As SPK_IN) */
    PS_FR_STATS = 5,     /* node -> controller: counters */
    PS_FR_TICK = 6,      /* node -> controller: global step g, microseconds since its SYNC edge (u16) */
    PS_FR_TEST = 7,      /* side-channel bit-rate change and throughput test, both ways (C8): op byte, then */
    PS_FR_REWARD = 8,    /* controller -> node: global step (u32), value (i32, Q16.16): a reward for every
                          * projection on the node that waits for one, applied at that step */
    PS_FR_SPK_IN2 = 9,   /* controller -> node: global step (u32), then for each spike its population (u8) and
                          * neuron (u16): spikes of external populations attached to the node, to emit at that
                          * step. One is sent every step of a world or a replay, empty or not */
    PS_FR_SPK_OUT2 = 10, /* node -> controller: global step (u32), a number of outputs (u8), then for each of the
                          * world's output populations that is on the node its number (u8) and its spikes at that
                          * step (u16, 65535: that many or more); and then, for a live world, the spikes themselves,
                          * PS_OUT_SPIKES_NODE of them at most, in the order of output and neuron: u16 each, the
                          * output's number in the top 4 bits and the neuron in the other 12 */
};

/* PS_FR_CTRL ops (all integers little-endian) */
enum {
    PS_CTRL_WHERE = 0x01,      /* node -> ctrl, at start-up: "which slot am I in?"; u32 PSRAM bytes (0: none) */
    PS_CTRL_SLOT  = 0x81,      /* ctrl -> node, the answer: u8 x, u8 y, u8 w, u8 h. The channel the question
                                  came in on is the socket's, so the wiring decides (docs/17, step 1d) */
};

#define PS_OUT_SPIKES_NODE 32u   /* output spikes a node reports for a step, at most (the rest: in its counts) */

/* Messages between an endpoint (here the tile controller) and a NIB (docs/25 §4): the type byte and payload of a
 * frame on the serial binding. An event is 3 bytes in both directions: channel (u8), neuron (u16). */
enum {
    PS_FR_NIB_HELLO   = 0x40,  /* NIB -> endpoint: version, level, its channels */
    PS_FR_NIB_CFG     = 0x41,  /* endpoint -> NIB: an input channel's encoder and its settings */
    PS_FR_NIB_ACTCFG  = 0x42,  /* endpoint -> NIB: an actuator's kind and its settings */
    PS_FR_NIB_RUN     = 0x43,  /* endpoint -> NIB: start (1) or stop (0) */
    PS_FR_NIB_EV      = 0x44,  /* NIB -> endpoint: sequence (u8), then events, to go in as soon as they can */
    PS_FR_NIB_OUT     = 0x45,  /* endpoint -> NIB, every step: step (u32), output spikes not in it (u8, 255: that many
                                * or more), then events */
    PS_FR_NIB_STATE   = 0x46,  /* NIB -> endpoint: what it measured, for the record */
    PS_FR_NIB_FAULT   = 0x47,  /* NIB -> endpoint: watchdog, end stop, a channel failed */
    PS_FR_NIB_WELCOME = 0x48,  /* endpoint -> NIB: version, step length, limits (docs/25 §4.2) */
    PS_FR_NIB_WHO     = 0x49,  /* endpoint -> NIB: stop, and say HELLO again */
    PS_FR_NIB_COUNTS  = 0x4A,  /* endpoint -> NIB, after an OUT that left spikes out: step (u32), then for each output
                                * channel that fired its number (u8) and its spikes (u16) */
};

/* PS_FR_TEST ops (all integers little-endian) */
enum {
    PS_TEST_SET_BAUD = 0x01,   /* ctrl -> node: u32 baud. The node finishes sending, switches, and reverts
                                  unless a CONFIRM arrives at the new rate within 1.5 s */
    PS_TEST_CONFIRM  = 0x02,   /* ctrl -> node: u32 baud (sent at the new rate) */
    PS_TEST_START    = 0x03,   /* ctrl -> node: u32 ms, u16 payload size, u8 send (0/1): stream DATA for ms */
    PS_TEST_DATA     = 0x10,   /* both ways: u32 seq, then pattern bytes (seq * 31 + 7 * j) & 0xFF */
    PS_TEST_ACK      = 0x82,   /* node -> ctrl: u32 requested baud, u32 actual baud */
    PS_TEST_RESULT   = 0x83,   /* node -> ctrl: u32 x 10, see side_test.c */
};
static inline uint8_t ps_test_pattern(uint32_t seq, uint32_t j) { return (uint8_t)(seq * 31u + 7u * j); }

uint16_t ps_crc16(const uint8_t *p, size_t n, uint16_t crc);

/* Encode one frame into out (at least PS_FR_ENCODED_MAX bytes); returns the bytes written,
 * both 0x00 delimiters included, or 0 if n > PS_FR_MAX. */
size_t ps_frame_encode(uint8_t type, const uint8_t *payload, size_t n, uint8_t *out);

typedef struct {
    uint8_t buf[PS_FR_MAX + 3u];
    size_t n;
    uint8_t code, left;
    bool started, overflow;
    uint32_t frames, bad_crc, bad_shape;      /* good frames; CRC errors; truncated/oversize/empty */
} ps_deframer_t;

void ps_deframer_init(ps_deframer_t *d);
/* Feed one byte. Returns true when it completed a good frame: *type, *payload, *len describe
 * it (payload points into d, valid until the next push). */
bool ps_deframe_push(ps_deframer_t *d, uint8_t byte, uint8_t *type, const uint8_t **payload, size_t *len);

#ifdef __cplusplus
}
#endif
#endif
