/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "picospinn/packet.h"

static unsigned popcount32(uint32_t v) {
#if defined(__GNUC__)
    return (unsigned)__builtin_popcount(v);
#else
    unsigned c = 0;
    while (v) { v &= v - 1; c++; }
    return c;
#endif
}

static unsigned ones_excluding_parity(const ps_packet_t *p) {
    unsigned n = popcount32((uint32_t)(p->ctrl & ~PS_CTRL_PARITY)) + popcount32(p->key);
    if (ps_pkt_has_payload(p)) n += popcount32(p->payload);
    return n;
}

void ps_packet_set_parity(ps_packet_t *p) {
    /* Odd parity: total number of ones, parity bit included, is odd. */
    if (ones_excluding_parity(p) & 1u) p->ctrl &= (uint8_t)~PS_CTRL_PARITY;
    else                               p->ctrl |= PS_CTRL_PARITY;
}

bool ps_packet_parity_ok(const ps_packet_t *p) {
    unsigned n = ones_excluding_parity(p) + ((p->ctrl & PS_CTRL_PARITY) ? 1u : 0u);
    return (n & 1u) == 1u;
}

static uint8_t make_ctrl(ps_pkt_type_t type, uint8_t tphase, bool payload) {
    return (uint8_t)((((unsigned)type & 0x3u) << PS_CTRL_TYPE_SHIFT) |
                     (((unsigned)tphase & 0x3u) << PS_CTRL_TPHASE_SHIFT) |
                     (payload ? PS_CTRL_PAYLOAD : 0u));
}

ps_packet_t ps_packet_make(ps_pkt_type_t type, uint8_t tphase, uint32_t key) {
    ps_packet_t p = { make_ctrl(type, tphase, false), key, 0 };
    ps_packet_set_parity(&p);
    return p;
}

ps_packet_t ps_packet_make_payload(ps_pkt_type_t type, uint8_t tphase,
                                   uint32_t key, uint32_t payload) {
    ps_packet_t p = { make_ctrl(type, tphase, true), key, payload };
    ps_packet_set_parity(&p);
    return p;
}

unsigned ps_packet_to_words(const ps_packet_t *p, uint32_t words[3]) {
    words[0] = p->ctrl;
    words[1] = p->key;
    if (ps_pkt_has_payload(p)) { words[2] = p->payload; return 3; }
    return 2;
}

bool ps_packet_from_words(const uint32_t *words, unsigned n, ps_packet_t *out) {
    uint8_t ctrl = (uint8_t)(words[0] & 0xFFu);
    unsigned expect = 1u + ps_words_following(ctrl);
    if (n != expect) return false;
    out->ctrl = ctrl;
    out->key = words[1];
    out->payload = (n == 3) ? words[2] : 0;
    return true;
}

bool ps_packet_from_rxwords(const uint32_t *w, unsigned n, ps_packet_t *out) {
    if (n != ps_rxwords_expected(w[0])) return false;
    unsigned nbits = (n == 4u) ? 72u : 40u;
    if (w[n - 1u] != 0xFFFFFFFFu - nbits) return false;          /* exact bit count */
    uint32_t part = w[n - 2u];
    if (part & 0x00FFFFFFu) return false;                         /* exactly 8 bits in the last word */
    out->ctrl = (uint8_t)(w[0] & 0xFFu);
    if (n == 3u) {
        out->key = (w[0] >> 8) | (part & 0xFF000000u);
        out->payload = 0;
    } else {
        out->key = (w[0] >> 8) | (w[1] << 24);
        out->payload = (w[1] >> 8) | (part & 0xFF000000u);
    }
    return true;
}

/* Is word w[n-1] a real end-of-packet marker after w[0..n-2]? Its bit count must
 * fit those words, and the last of them must look like a partial word (only its
 * top k bits can be set). A data word that merely looks like a marker fails this:
 * a first word carries the control byte in its low bits, and the payload flag
 * that makes a packet four words long is one of them. */
static bool real_end(const uint32_t *w, unsigned n) {
    if (n < 2 || !ps_rxword_is_marker(w[n - 1u])) return false;
    uint32_t nbits = 0xFFFFFFFFu - w[n - 1u];
    unsigned full = n - 2u;
    if (nbits <= 32u * full || nbits > 32u * (full + 1u)) return false;
    unsigned k = nbits - 32u * full;
    uint32_t low = (k >= 32u) ? 0u : (0xFFFFFFFFu >> k);       /* bits that must be zero */
    return (w[n - 2u] & low) == 0;
}

ps_rxf_event_t ps_rxframer_push(ps_rxframer_t *f, uint32_t word, ps_packet_t *out, unsigned *nbits) {
    *nbits = 0;
    if (f->resync) {                                  /* skip to the end of the damaged packet */
        if (ps_rxword_is_marker(word)) f->resync = false;
        return PS_RXF_NONE;
    }
    f->w[f->n++] = word;
    unsigned want = ps_rxwords_expected(f->w[0]);
    if (f->n < want) {
        /* the packet ended early (fewer bits than its control byte says) */
        if (real_end(f->w, f->n)) { *nbits = 0xFFFFFFFFu - word; f->n = 0; return PS_RXF_FRAMING; }
        return PS_RXF_NONE;
    }
    unsigned n = f->n;
    f->n = 0;
    if (ps_rxword_is_marker(word)) *nbits = 0xFFFFFFFFu - word;
    if (ps_packet_from_rxwords(f->w, n, out)) return PS_RXF_PACKET;
    /* a marker here ends something, so the next word starts a packet; otherwise the
     * packet ran on past its length: skip the rest of it */
    if (!ps_rxword_is_marker(word)) f->resync = true;
    return PS_RXF_FRAMING;
}

uint8_t ps_tphase_next(uint8_t phase) {
    static const uint8_t next[4] = { 0x1, 0x3, 0x0, 0x2 }; /* 00->01->11->10->00 */
    return next[phase & 0x3u];
}

unsigned ps_packet_to_bitstream(const ps_packet_t *p, uint32_t words[3]) {
    words[0] = (uint32_t)p->ctrl | (p->key << 8);
    words[1] = p->key >> 24;
    if (ps_pkt_has_payload(p)) {
        words[1] |= p->payload << 8;
        words[2] = p->payload >> 24;
        return 72;
    }
    return 40;
}

static uint32_t bits_to_u32(const uint8_t *bits, unsigned n) {
    uint32_t v = 0;
    for (unsigned i = 0; i < n; i++) v |= (uint32_t)(bits[i] & 1u) << i;
    return v;
}

bool ps_packet_from_bits(const uint8_t *bits, unsigned n, ps_packet_t *out) {
    if (n != 40 && n != 72) return false;
    uint8_t ctrl = (uint8_t)bits_to_u32(bits, 8);
    if ((n == 72) != ((ctrl & PS_CTRL_PAYLOAD) != 0)) return false;
    out->ctrl = ctrl;
    out->key = bits_to_u32(bits + 8, 32);
    out->payload = (n == 72) ? bits_to_u32(bits + 40, 32) : 0;
    return true;
}
