/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include <string.h>
#include "picospinn/switch.h"
#include "picospinn/linkproto.h"

void ps_sw_init(ps_switch_t *sw, ps_router_t *rt, ps_sw_deliver_fn deliver, void *ctx) {
    memset(sw, 0, sizeof *sw);
    sw->rt = rt;
    sw->deliver = deliver;
    sw->ctx = ctx;
    sw->up = 0x0Fu;
}

void ps_sw_set_node(ps_switch_t *sw, ps_coord_t c, ps_dims_t d) {
    sw->node.here = c;
    sw->node.dims = d;
    sw->node_known = true;
}

bool ps_sw_input(ps_switch_t *sw, uint8_t port, const ps_packet_t *p) {
    ps_sw_inq_t *q = &sw->in[port];
    if (ps_sw_inq_len(q) >= PS_SW_INQ) return false;
    q->q[q->tail % PS_SW_INQ] = *p;
    q->tail++;
    return true;
}

bool ps_sw_inject(ps_switch_t *sw, const ps_packet_t *p) { return ps_sw_input(sw, PS_SW_LOCAL, p); }

uint8_t ps_sw_route(ps_switch_t *sw, const ps_packet_t *p, uint8_t arrived) {
    switch (ps_pkt_type(p)) {
    case PS_PKT_MC: {
        uint8_t rt;
        if (ps_rt_lookup(sw->rt, p->key, &rt)) return rt;
        if (sw->default_route && arrived < 4) return (uint8_t)(1u << ps_opposite((ps_port_t)arrived));
        return 0;                                      /* unmatched: dropped and counted */
    }
    case PS_PKT_P2P: return ps_route_p2p_up(&sw->node, p->key, sw->up);
    default:         return PS_OUT_MONITOR;            /* NN (non link-control) and FR */
    }
}

static void consume(ps_switch_t *sw, unsigned i, uint8_t freed[4]) {
    sw->in[i].head++;
    sw->blocked[i] = false;
    if (i < 4) freed[i]++;
}

/* Outputs on down ports: on a ring two wide (or two high) the opposite port reaches the same neighbour over the
 * other wire, and routing there depends only on the key, so the packet is sent that way instead; elsewhere the
 * output is dropped. Returns the outputs to use (0: nothing left). */
static uint8_t around_down(ps_switch_t *sw, uint8_t v) {
    uint8_t dead = (uint8_t)(v & 0x0Fu & ~(unsigned)sw->up);
    if (!dead) return v;
    bool lost = false;
    for (uint8_t o = 0; o < 4; o++) {
        if (!(dead & (1u << o))) continue;
        v = (uint8_t)(v & ~(1u << o));
        uint8_t alt = (uint8_t)ps_opposite((ps_port_t)o);
        uint8_t ring = (o == PS_E || o == PS_W) ? sw->node.dims.w : sw->node.dims.h;
        if (ring == 2 && (sw->up & (1u << alt))) {
            if (!(v & (1u << alt))) { v |= (uint8_t)(1u << alt); sw->swapped++; }   /* else it goes there already */
        } else {
            lost = true;
        }
    }
    if (lost) sw->drop_down++;
    return v;
}

void ps_sw_step(ps_switch_t *sw, uint32_t now, uint8_t freed[4]) {
    if (!sw->node_known) return;                          /* hold until we know where we are */
    for (unsigned k = 0; k < 5; k++) {
        unsigned i = (sw->rr + k) % 5u;
        uint8_t arrived = (i == PS_SW_LOCAL) ? PS_PORT_LOCAL : (uint8_t)i;
        for (unsigned burst = 0; burst < PS_SW_BURST; burst++) {
            ps_sw_inq_t *q = &sw->in[i];
            if (q->head == q->tail) break;
            const ps_packet_t *p = &q->q[q->head % PS_SW_INQ];
            uint8_t v = ps_sw_route(sw, p, arrived);
            if (v & 0x0Fu & ~(unsigned)sw->up) {          /* never wait for a link that is down */
                v = around_down(sw, v);
                if (v == 0) { consume(sw, i, freed); continue; }
            } else if (sw->up != 0x0Fu && ps_pkt_type(p) == PS_PKT_P2P && (v & 0x0Fu) &&
                       v != ps_route_p2p(&sw->node, p->key)) {
                sw->rerouted++;
            }
            bool room = true;
            for (unsigned o = 0; o < 4; o++)
                if ((v & (1u << o)) && ps_sw_outq_len(&sw->out[o]) >= PS_SW_OUTQ) room = false;
            if (!room) {
                if (!sw->blocked[i]) { sw->blocked[i] = true; sw->blocked_since[i] = now; }
                else if (now - sw->blocked_since[i] >= PS_SW_BLOCK_MS) { sw->drop_blocked++; consume(sw, i, freed); continue; }
                break;                                    /* head-of-line: wait */
            }
            sw->routed++;
            for (unsigned o = 0; o < 4; o++) if (v & (1u << o)) {
                ps_sw_outq_t *oq = &sw->out[o];
                oq->q[oq->tail % PS_SW_OUTQ] = *p;
                oq->tail++;
                sw->fwd[o]++;
            }
            if (v & PS_OUT_H) sw->drop_host++;            /* no host port on this node */
            if (v & (PS_OUT_NEURAL | PS_OUT_MONITOR)) {
                if (v & PS_OUT_NEURAL) sw->to_neural++;
                if (v & PS_OUT_MONITOR) sw->to_monitor++;
                if (sw->deliver) sw->deliver(sw->ctx, p, arrived, (uint8_t)(v & (PS_OUT_NEURAL | PS_OUT_MONITOR)));
            }
            if (v == 0) sw->drop_noroute++;
            consume(sw, i, freed);
        }
    }
    sw->rr = (uint8_t)((sw->rr + 1u) % 5u);
}
