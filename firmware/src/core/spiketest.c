/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "picospinn/spiketest.h"

void ps_seqchk(ps_seqchk_t *c, uint32_t seq, unsigned bits) {
    uint32_t mask = bits >= 32 ? 0xFFFFFFFFu : ((1u << bits) - 1u);
    seq &= mask;
    if (!c->synced) { c->synced = true; c->expect = seq; }
    uint32_t gap = (seq - c->expect) & mask;
    if (gap == 0) { c->ok++; c->expect = (seq + 1u) & mask; }
    else if (gap < (mask >> 1)) { c->lost += gap; c->ok++; c->expect = (seq + 1u) & mask; }
    else c->dup++;                                  /* behind us: duplicate or reordered */
}

bool ps_st_parse_mc(const ps_packet_t *p, ps_coord_t *src, uint32_t *seq) {
    if (ps_pkt_type(p) != PS_PKT_MC || !ps_pkt_has_payload(p)) return false;
    if (ps_mc_core(p->key) != 0 || ps_mc_pop(p->key) != 0) return false;
    if (ps_mc_neuron(p->key) != (p->payload & 0x7FFFu)) return false;
    src->x = ps_key_x(p->key); src->y = ps_key_y(p->key);
    *seq = p->payload;
    return true;
}

bool ps_st_parse_p2p(const ps_packet_t *p, ps_coord_t me, ps_coord_t *src, uint32_t *seq) {
    if (ps_pkt_type(p) != PS_PKT_P2P || !ps_pkt_has_payload(p)) return false;
    if (ps_key_x(p->key) != me.x || ps_key_y(p->key) != me.y) return false;
    if (ps_p2p_port(p->key) != PS_SVC_TEST) return false;
    if (ps_p2p_arg(p->key) != (p->payload & 0xFFFFu)) return false;
    src->x = (uint8_t)(p->payload >> 26); src->y = (uint8_t)((p->payload >> 20) & 0x3Fu);
    *seq = p->payload & 0xFFFFFu;
    return true;
}
