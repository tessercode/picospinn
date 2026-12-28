/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "picospinn/traffic.h"

uint32_t ps_tt_hash(uint32_t v) {                 /* murmur3 finaliser */
    v ^= v >> 16; v *= 0x85EBCA6Bu;
    v ^= v >> 13; v *= 0xC2B2AE35u;
    v ^= v >> 16;
    return v;
}

ps_packet_t ps_tt_peek(const ps_tt_gen_t *g) {
    uint32_t h = ps_tt_hash(g->nonce ^ g->seq);
    if ((g->seq & 1u) == 0) return ps_packet_make_payload(PS_PKT_MC, 0, h, g->seq);
    return ps_packet_make(PS_PKT_MC, 0, (g->seq << 16) | (h & 0xFFFFu));
}

void ps_tt_chk_init(ps_tt_chk_t *c, uint32_t nonce) {
    *c = (ps_tt_chk_t){0};
    c->nonce = nonce;
}

bool ps_tt_check(ps_tt_chk_t *c, const ps_packet_t *p) {
    if (ps_pkt_type(p) != PS_PKT_MC) { c->bad++; return false; }
    uint32_t seq;
    if (ps_pkt_has_payload(p)) {
        seq = p->payload;
        if ((seq & 1u) != 0 || p->key != ps_tt_hash(c->nonce ^ seq)) { c->bad++; return false; }
    } else {
        /* Rebuild the full sequence from its low 16 bits, nearest to what we expect.
         * Until a 72-bit packet has told us the full sequence we cannot. */
        if (!c->synced) { c->skipped++; return true; }
        uint32_t lo = p->key >> 16;
        seq = (c->expect & 0xFFFF0000u) | lo;
        if ((int32_t)(seq - c->expect) > 0x8000) seq -= 0x10000u;
        else if ((int32_t)(seq - c->expect) < -0x8000) seq += 0x10000u;
        if ((seq & 1u) != 1u || (p->key & 0xFFFFu) != (ps_tt_hash(c->nonce ^ seq) & 0xFFFFu)) { c->bad++; return false; }
    }
    if (!c->synced) { c->synced = true; c->expect = seq; }
    int32_t gap = (int32_t)(seq - c->expect);
    if (gap == 0) { c->ok++; c->expect = seq + 1u; }
    else if (gap > 0) { c->lost += (uint32_t)gap; c->ok++; c->expect = seq + 1u; }
    else c->dup++;
    return true;
}
