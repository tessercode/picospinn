/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The forwarding stage of a node: input queues (one per mesh port plus local
 * injection), output queues (one per mesh port), and the routing decision
 * between them. Portable C; host-tested in tests/test_fabric.c.
 *
 *   link RX --> in[port] --route--> out[port] --> link TX (within credits)
 *                    \--> local delivery (neural core / monitor)
 *
 * A packet leaves its input queue only when every output it needs has room,
 * and only then is its link credit returned (ps_sw_step reports how many
 * per port). So congestion pushes back hop by hop to the sources. A packet
 * that stays blocked for PS_SW_BLOCK_MS is dropped and counted, as in
 * SpiNNaker, so a congested torus can never deadlock.
 *
 * Timeout choice (tests/test_fabric.c, 4x4 multicast overload): at 20 ms the
 * torus deadlocks around its rings and barely moves; at 5 ms it moves but takes
 * seconds to drain once load drops; at 2 ms it recovers with zero further loss;
 * at 1 ms merely busy queues start dropping. A full 16-packet output queue drains
 * in < 1 ms at line rate, so 2 ms without progress means a genuine jam.
 * Deadlock *avoidance* (dateline / virtual channels) is future work.
 *
 * Routing by type: MC through the key/mask table, P2P by XY on the
 * destination, NN (non-link-control) and FR to the monitor.
 *
 * Down links (`up`, set by the caller from the link protocol, all up after
 * ps_sw_init): P2P takes another shortest-path port when its XY port is down
 * (ps_route_p2p_up; counted in `rerouted`). An output a packet still needs on a
 * down port goes out of the opposite port when that ring is two wide (or high):
 * both reach the same neighbour, and routing depends only on the key, so the
 * packet goes exactly where it would have (counted in `swapped`). Otherwise it is
 * dropped at once and counted in `drop_down`, and the packet goes on through its
 * other outputs. Before this a packet for a dead port waited at the
 * head of its input queue for PS_SW_BLOCK_MS, holding up everything behind it,
 * for each such packet. On longer rings MC trees, fixed at load time, are not rerouted.
 *
 * Default routing (an unmatched MC packet passes straight through) is OFF
 * unless default_route is set: an unmatched MC packet is dropped and
 * counted (drop_noroute). Default routing with nothing to stop a packet
 * that matches no entry anywhere lets it circulate forever around a ring
 * at line rate. On a 2-wide torus straight through always leads back round
 * the same ring. Seen on hardware 2026-11-12 with stray keys left from older
 * firmware. Turn it on only together with an age limit (timestamp-phase trap).
 */
#ifndef PICOSPINN_SWITCH_H
#define PICOSPINN_SWITCH_H

#include <stdbool.h>
#include <stdint.h>
#include "picospinn/packet.h"
#include "picospinn/router.h"
#include "picospinn/coords.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PS_SW_INQ   64u          /* >= the RX credits a link advertises (48) */
#define PS_SW_OUTQ  16u
#define PS_SW_LOCAL 4u           /* input index for locally injected packets */
#define PS_SW_BLOCK_MS 2u    /* see below */
#define PS_SW_BURST 8u           /* packets per input per step, for fairness */

typedef struct { ps_packet_t q[PS_SW_INQ];  uint16_t head, tail; } ps_sw_inq_t;
typedef struct { ps_packet_t q[PS_SW_OUTQ]; uint16_t head, tail; } ps_sw_outq_t;

/* Local delivery: bits is PS_OUT_NEURAL and/or PS_OUT_MONITOR. */
typedef void (*ps_sw_deliver_fn)(void *ctx, const ps_packet_t *p, uint8_t arrived, uint8_t bits);

typedef struct {
    ps_router_t *rt;
    ps_node_t node;              /* coordinate and dims, for P2P */
    bool node_known;             /* until discovery completes, routing is held */
    ps_sw_inq_t in[5];
    ps_sw_outq_t out[4];
    bool blocked[5];
    uint32_t blocked_since[5];
    uint8_t rr;
    ps_sw_deliver_fn deliver;
    void *ctx;
    bool default_route;          /* see above; false after ps_sw_init */
    uint8_t up;                  /* bit p: mesh port p is up (see above); 0x0F after ps_sw_init */
    /* statistics */
    uint32_t routed, fwd[4], to_neural, to_monitor;
    uint32_t drop_blocked, drop_noroute, drop_host, drop_unknown;
    uint32_t drop_down, rerouted;   /* outputs lost to a down port; P2P sent another shortest way */
    uint32_t swapped;               /* outputs sent over the other wire to the same neighbour (2-wide ring) */
} ps_switch_t;

void ps_sw_init(ps_switch_t *sw, ps_router_t *rt, ps_sw_deliver_fn deliver, void *ctx);
void ps_sw_set_node(ps_switch_t *sw, ps_coord_t c, ps_dims_t d);
/* Which mesh ports are up (bit p for port p), from the link protocol; call whenever it may have changed. */
static inline void ps_sw_set_up(ps_switch_t *sw, uint8_t up) { sw->up = (uint8_t)(up & 0x0Fu); }

static inline unsigned ps_sw_inq_len(const ps_sw_inq_t *q) { return (uint16_t)(q->tail - q->head); }
static inline unsigned ps_sw_outq_len(const ps_sw_outq_t *q) { return (uint16_t)(q->tail - q->head); }

/* A data packet arrived on mesh port `port` (it holds a link credit). */
bool ps_sw_input(ps_switch_t *sw, uint8_t port, const ps_packet_t *p);
/* Inject a locally sourced packet; false if the injection queue is full. */
bool ps_sw_inject(ps_switch_t *sw, const ps_packet_t *p);
static inline bool ps_sw_can_inject(const ps_switch_t *sw) { return ps_sw_inq_len(&sw->in[PS_SW_LOCAL]) < PS_SW_INQ; }

/* Route what can be routed. freed[p] += packets taken from mesh input p,
 * whose link credits the caller must now return (ps_lp_rx_freed). */
void ps_sw_step(ps_switch_t *sw, uint32_t now_ms, uint8_t freed[4]);

/* Output side, for the link transmitter. */
static inline const ps_packet_t *ps_sw_out_peek(const ps_switch_t *sw, uint8_t port) {
    const ps_sw_outq_t *q = &sw->out[port];
    return q->head == q->tail ? 0 : &q->q[q->head % PS_SW_OUTQ];
}
static inline void ps_sw_out_pop(ps_switch_t *sw, uint8_t port) { sw->out[port].head++; }

/* The routing decision alone (exposed for tests and the console). */
uint8_t ps_sw_route(ps_switch_t *sw, const ps_packet_t *p, uint8_t arrived);

#ifdef __cplusplus
}
#endif
#endif
