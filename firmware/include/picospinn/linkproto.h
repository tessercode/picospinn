/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Link protocol: training, keepalive and credit-based flow control for one
 * port (one bidirectional link). Portable C; host-tested in tests/.
 *
 * Link-control messages are NN packets whose key[31:28] is an opcode.
 * They never consume credits.
 *
 *   HELLO  (opcode 0, 72-bit)
 *     key[27:26] sender state (1 TRAIN, 2 UP)   key[25] sender has heard us
 *     key[24:22] sender's port (N/S/E/W)        key[21:16] sender's RX slots
 *     key[15:0]  sender's cumulative freed count (valid only when sender is UP)
 *     payload    TRAIN: sender's node nonce
 *                UP:    nonce[31:16] << 16 | sender's cumulative sent count
 *   CREDIT (opcode 1, 40-bit)
 *     key[15:0]  cumulative freed count
 *   COORD  (opcode 2, 72-bit): coordinate discovery, see disc.h
 *     key[24:22] sender's port, payload x | y<<8 | w<<16 | h<<24
 *
 * Training: each side sends HELLO every 50 ms. A side that has heard the
 * peer sets the heard bit; a side that receives heard=1 goes UP and says so
 * at once. The FIFO order of the link guarantees that the peer sees that
 * UP HELLO before any data. A HELLO from a non-UP peer while we are UP
 * means the peer restarted: we retrain.
 *
 * Credits use cumulative 16-bit counters, so a lost CREDIT message heals
 * at the next one:  credits = peer_slots - (sent_total - peer_freed).
 * Lost DATA packets would leak credits (the receiver never saw them, so
 * never frees their slots). An UP HELLO therefore also carries the
 * sender's sent count; since the link is FIFO, everything sent before that
 * HELLO has arrived or is lost, so the receiver frees exactly
 * sent - received slots and resynchronises.
 * The receiver frees a slot when the application consumes a packet (or
 * when it discards one). Every HELLO from an UP side also carries the
 * count, and HELLOs double as 100 ms keepalives. 500 ms of silence, or
 * 500 ms with zero credits and no progress, drops the link back to
 * training, which also recovers any credits leaked by a lost packet.
 */
#ifndef PICOSPINN_LINKPROTO_H
#define PICOSPINN_LINKPROTO_H

#include <stdbool.h>
#include <stdint.h>
#include "picospinn/packet.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PS_LP_OP_HELLO  0u
#define PS_LP_OP_CREDIT 1u
#define PS_LP_OP_COORD  2u

#define PS_LP_HELLO_TRAIN_MS 50u
#define PS_LP_KEEPALIVE_MS   100u
#define PS_LP_TIMEOUT_MS     500u
#define PS_LP_CREDIT_MS      2u      /* return freed credits at least this often */

typedef enum { PS_LS_TRAIN = 1, PS_LS_UP = 2 } ps_link_state_t;

typedef enum {
    PS_LP_RX_CONTROL,   /* consumed by the link protocol */
    PS_LP_RX_LINK_UP,   /* consumed; the link just came up (flush RX state, send COORD) */
    PS_LP_RX_COORD,     /* coordinate message for discovery (no credit) */
    PS_LP_RX_DATA,      /* application data: caller must later call ps_lp_rx_freed() */
    PS_LP_RX_DROPPED,   /* data discarded (link not up, or no free slot) */
} ps_lp_event_t;

typedef struct {
    /* configuration */
    uint32_t nonce;           /* this node's identity */
    uint8_t  port;            /* this port: PS_N.. PS_W */
    uint8_t  rx_slots;        /* RX packets we can hold (1..63) */
    /* session state */
    ps_link_state_t state;
    bool     heard_peer;
    uint32_t peer_nonce;
    uint8_t  peer_port, peer_slots;
    bool     looped;          /* peer_nonce == nonce: wired back to this node */
    /* TX credits */
    uint16_t sent_total, peer_freed;
    /* RX accounting */
    uint16_t freed_total, advertised_freed;
    uint16_t recv_total;      /* data packets received this session (incl. discarded) */
    uint16_t rx_occupied;
    /* timers, ms */
    uint32_t last_rx_ms, last_hello_ms, last_credit_ms, last_progress_ms;
    bool     hello_due;
    uint8_t  pending;         /* 0 none, 1 HELLO, 2 CREDIT: set by ps_lp_ctrl_next */
    /* statistics */
    uint32_t ups, downs, dropped_not_up, rx_overflow, stale_credit, ctrl_tx, ctrl_rx;
    uint32_t lost_in_transit; /* data packets the peer sent that never arrived (from HELLO sync) */
} ps_linkproto_t;

void ps_lp_init(ps_linkproto_t *lp, uint32_t nonce, uint8_t port, uint8_t rx_slots, uint32_t now_ms);
/* Advance timers; may schedule control messages or drop the link. */
void ps_lp_tick(ps_linkproto_t *lp, uint32_t now_ms);
/* If a control message is due, write it to *out and return true. It is not
 * considered sent until ps_lp_ctrl_sent() is called (the TX FIFO may be full). */
bool ps_lp_ctrl_next(ps_linkproto_t *lp, uint32_t now_ms, ps_packet_t *out);
void ps_lp_ctrl_sent(ps_linkproto_t *lp, uint32_t now_ms);
/* Classify and account for a received (parity-checked) packet.
 * If lp->ups changes across this call the link (re)started, possibly
 * implicitly on a DATA packet: reset per-link application state first. */
ps_lp_event_t ps_lp_rx(ps_linkproto_t *lp, const ps_packet_t *p, uint32_t now_ms);
/* The application consumed one DATA packet. */
void ps_lp_rx_freed(ps_linkproto_t *lp);
/* TX credit check and accounting for data packets. */
unsigned ps_lp_credits(const ps_linkproto_t *lp);
static inline bool ps_lp_can_send(const ps_linkproto_t *lp) {
    return lp->state == PS_LS_UP && ps_lp_credits(lp) > 0;
}
void ps_lp_data_sent(ps_linkproto_t *lp, uint32_t now_ms);

/* Helpers for other NN link messages. */
static inline bool ps_lp_is_link_ctrl(const ps_packet_t *p) {
    return ps_pkt_type(p) == PS_PKT_NN && (p->key >> 28) <= PS_LP_OP_COORD;
}
static inline uint8_t ps_lp_sender_port(const ps_packet_t *p) { return (uint8_t)((p->key >> 22) & 7u); }

#ifdef __cplusplus
}
#endif
#endif
