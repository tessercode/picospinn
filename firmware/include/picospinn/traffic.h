/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Link test traffic: a sequence-numbered packet stream whose keys are a
 * hash of (sender nonce, sequence), so the receiver can check every packet
 * without sharing state. Alternates 72-bit (payload = full sequence) and
 * 40-bit (key = seq[15:0] << 16 | hash[15:0]) MC packets.
 */
#ifndef PICOSPINN_TRAFFIC_H
#define PICOSPINN_TRAFFIC_H

#include <stdbool.h>
#include <stdint.h>
#include "picospinn/packet.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { uint32_t nonce, seq; } ps_tt_gen_t;

typedef struct {
    uint32_t nonce, expect;
    bool synced;
    uint32_t ok, lost, bad, dup, skipped;   /* skipped: 40-bit packets before the first 72-bit one */
} ps_tt_chk_t;

uint32_t ps_tt_hash(uint32_t v);
/* Per-port stream identity: node nonce mixed with the sending port. */
static inline uint32_t ps_tt_stream_nonce(uint32_t node_nonce, uint8_t port) {
    return node_nonce ^ (0x9E3779B9u * (uint32_t)(port + 1u));
}
static inline void ps_tt_gen_init(ps_tt_gen_t *g, uint32_t nonce) { g->nonce = nonce; g->seq = 0; }
/* The next packet; call ps_tt_commit() once it has actually been sent. */
ps_packet_t ps_tt_peek(const ps_tt_gen_t *g);
static inline void ps_tt_commit(ps_tt_gen_t *g) { g->seq++; }

void ps_tt_chk_init(ps_tt_chk_t *c, uint32_t nonce);
/* Check one received packet. Returns false if it is not valid test traffic. */
bool ps_tt_check(ps_tt_chk_t *c, const ps_packet_t *p);

#ifdef __cplusplus
}
#endif
#endif
