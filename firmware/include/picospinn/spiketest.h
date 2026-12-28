/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Routed test traffic (M5). Every node can source:
 *   - MC spikes: key = ps_mc_key(x, y, 0, 0, seq & 0x7FFF), payload = seq,
 *     multicast through the routing tables;
 *   - P2P test packets to each other node: key = ps_p2p_key(dst, PS_SVC_TEST,
 *     seq), payload = src x << 26 | src y << 20 | seq[19:0], XY-routed.
 * Receivers keep one sequence checker per source node, so exact-once,
 * in-order delivery is checked for every (source, destination) pair.
 */
#ifndef PICOSPINN_SPIKETEST_H
#define PICOSPINN_SPIKETEST_H

#include <stdbool.h>
#include <stdint.h>
#include "picospinn/packet.h"
#include "picospinn/coords.h"
#include "picospinn/keys.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PS_SVC_TEST 5u

typedef struct { uint32_t expect; bool synced; uint32_t ok, lost, dup; } ps_seqchk_t;

/* Check a sequence number of `bits` width (32 for MC payloads, 20 for P2P). */
void ps_seqchk(ps_seqchk_t *c, uint32_t seq, unsigned bits);

static inline ps_packet_t ps_st_mc(ps_coord_t me, uint32_t seq) {
    return ps_packet_make_payload(PS_PKT_MC, 0, ps_mc_key(me.x, me.y, 0, 0, (uint16_t)(seq & 0x7FFFu)), seq);
}
static inline ps_packet_t ps_st_p2p(ps_coord_t me, ps_coord_t dst, uint32_t seq) {
    uint32_t pl = ((uint32_t)me.x << 26) | ((uint32_t)me.y << 20) | (seq & 0xFFFFFu);
    return ps_packet_make_payload(PS_PKT_P2P, 0, ps_p2p_key(dst.x, dst.y, PS_SVC_TEST, (uint16_t)seq), pl);
}

/* Validate a received test packet and identify its source.
 * Returns false (bad) if it is not well-formed test traffic. */
bool ps_st_parse_mc(const ps_packet_t *p, ps_coord_t *src, uint32_t *seq);
bool ps_st_parse_p2p(const ps_packet_t *p, ps_coord_t me, ps_coord_t *src, uint32_t *seq);

#ifdef __cplusplus
}
#endif
#endif
