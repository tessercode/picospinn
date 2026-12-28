/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "check.h"
#include "picospinn/packet.h"

static void flip_each_bit_breaks_parity(ps_packet_t p) {
    CHECK(ps_packet_parity_ok(&p));
    for (int b = 0; b < 8; b++) {
        if ((1u << b) == PS_CTRL_PAYLOAD) continue;   /* flipping this changes framing, tested below */
        ps_packet_t q = p; q.ctrl ^= (uint8_t)(1u << b); CHECK(!ps_packet_parity_ok(&q));
    }
    for (int b = 0; b < 32; b++) { ps_packet_t q = p; q.key ^= 1u << b; CHECK(!ps_packet_parity_ok(&q)); }
    if (ps_pkt_has_payload(&p))
        for (int b = 0; b < 32; b++) { ps_packet_t q = p; q.payload ^= 1u << b; CHECK(!ps_packet_parity_ok(&q)); }
}

/* What link_rx.pio pushes for a bit sequence: full words (LSB first), the
 * partial last word (k bits in [31:32-k]), then 0xFFFFFFFF - nbits. */
static unsigned rx_words(const uint8_t *bits, unsigned nb, uint32_t *out) {
    unsigned n = 0; uint32_t isr = 0; unsigned cnt = 0;
    for (unsigned i = 0; i < nb; i++) {
        isr = (isr >> 1) | ((uint32_t)bits[i] << 31); cnt++;
        if (cnt == 32) { out[n++] = isr; isr = 0; cnt = 0; }
    }
    out[n++] = isr;                       /* the partial word (empty if nb % 32 == 0) */
    out[n++] = 0xFFFFFFFFu - nb;
    return n;
}
static unsigned packet_bits(const ps_packet_t *p, uint8_t *bits) {
    uint32_t w[3]; unsigned nb = ps_packet_to_bitstream(p, w);
    for (unsigned i = 0; i < nb; i++) bits[i] = (uint8_t)((w[i / 32] >> (i % 32)) & 1u);
    return nb;
}

static void test_rxframer(void) {
    /* clean stream: every packet comes back exactly */
    ps_rxframer_t f = {0}; ps_packet_t out; unsigned nb;
    unsigned got = 0, sent = 0;
    for (int i = 0; i < 2000; i++) {
        ps_packet_t p = (rnd() & 1) ? ps_packet_make_payload((ps_pkt_type_t)(rnd() & 3), (uint8_t)(rnd() & 3), rnd(), rnd())
                                    : ps_packet_make((ps_pkt_type_t)(rnd() & 3), (uint8_t)(rnd() & 3), rnd());
        if (i % 7 == 0) p.key = 0xFFFFFFFFu, ps_packet_set_parity(&p);       /* all-ones data words */
        if (i % 11 == 0 && ps_pkt_has_payload(&p)) p.payload = 0xFFFFFFFFu, ps_packet_set_parity(&p);
        uint8_t bits[80]; unsigned n = packet_bits(&p, bits);
        uint32_t w[8]; unsigned nw = rx_words(bits, n, w);
        CHECK_EQ(nw, ps_pkt_has_payload(&p) ? 4u : 3u);
        sent++;
        for (unsigned k = 0; k < nw; k++) {
            ps_rxf_event_t ev = ps_rxframer_push(&f, w[k], &out, &nb);
            if (k + 1 < nw) CHECK_EQ(ev, PS_RXF_NONE);
            else {
                CHECK_EQ(ev, PS_RXF_PACKET); got++;
                CHECK_EQ(nb, n);
                CHECK_EQ(out.ctrl, p.ctrl); CHECK_EQ(out.key, p.key);
                CHECK_EQ(out.payload, ps_pkt_has_payload(&p) ? p.payload : 0u);
            }
        }
    }
    CHECK_EQ(got, sent);

    /* damaged packets (a bit dropped or added, a clock glitch, noise words) are
     * never delivered as packets, and the framer is back in step for the next
     * clean packet after at most one more */
    unsigned bad_delivered = 0, recovered = 0, trials = 0;
    for (int i = 0; i < 4000; i++) {
        ps_rxframer_t g = {0};
        ps_packet_t p = (rnd() & 1) ? ps_packet_make_payload(PS_PKT_P2P, 0, rnd(), rnd()) : ps_packet_make(PS_PKT_MC, 0, rnd());
        uint8_t bits[90]; unsigned n = packet_bits(&p, bits);
        uint32_t w[16]; unsigned nw;
        int kind = (int)(rnd() % 4);
        if (kind == 0) {                                   /* a bit dropped */
            unsigned at = rnd() % n; for (unsigned k = at; k + 1 < n; k++) bits[k] = bits[k + 1]; n--;
            nw = rx_words(bits, n, w);
        } else if (kind == 1) {                            /* a bit added */
            unsigned at = rnd() % n; for (unsigned k = n; k > at; k--) bits[k] = bits[k - 1]; bits[at] = (uint8_t)(rnd() & 1); n++;
            nw = rx_words(bits, n, w);
        } else if (kind == 2) {                            /* a lone clock glitch (1 bit) before the packet */
            uint8_t one = (uint8_t)(rnd() & 1); nw = rx_words(&one, 1, w);
            nw += rx_words(bits, n, w + nw);
        } else {                                           /* a few random words */
            nw = 1 + rnd() % 4; for (unsigned k = 0; k < nw; k++) w[k] = rnd();
        }
        for (unsigned k = 0; k < nw; k++) {
            ps_packet_t o; unsigned b;
            if (ps_rxframer_push(&g, w[k], &o, &b) == PS_RXF_PACKET && kind != 2) bad_delivered++;
        }
        /* then two clean packets: the second must always arrive */
        trials++;
        unsigned ok = 0;
        for (int c = 0; c < 2; c++) {
            ps_packet_t q = ps_packet_make(PS_PKT_MC, 0, rnd());
            uint8_t qb[80]; unsigned qn = packet_bits(&q, qb);
            uint32_t qw[8]; unsigned qnw = rx_words(qb, qn, qw);
            for (unsigned k = 0; k < qnw; k++) {
                ps_packet_t o; unsigned b;
                if (ps_rxframer_push(&g, qw[k], &o, &b) == PS_RXF_PACKET && o.key == q.key && c == 1) ok = 1;
            }
        }
        recovered += ok;
    }
    CHECK_EQ(bad_delivered, 0u);
    CHECK_EQ(recovered, trials);
}

int main(void) {
    /* parity over random packets of every type, with and without payload */
    for (int i = 0; i < 2000; i++) {
        ps_pkt_type_t t = (ps_pkt_type_t)(rnd() & 3u);
        uint8_t ph = (uint8_t)(rnd() & 3u);
        ps_packet_t a = ps_packet_make(t, ph, rnd());
        ps_packet_t b = ps_packet_make_payload(t, ph, rnd(), rnd());
        CHECK_EQ(ps_pkt_type(&a), t); CHECK_EQ(ps_pkt_tphase(&a), ph);
        CHECK(!ps_pkt_has_payload(&a)); CHECK(ps_pkt_has_payload(&b));
        CHECK_EQ(ps_packet_bits(&a), 40); CHECK_EQ(ps_packet_bits(&b), 72);
        if (i < 50) { flip_each_bit_breaks_parity(a); flip_each_bit_breaks_parity(b); }
        else { CHECK(ps_packet_parity_ok(&a)); CHECK(ps_packet_parity_ok(&b)); }
    }
    /* all-zero key: parity bit must be set to make the count odd */
    ps_packet_t z = ps_packet_make(PS_PKT_MC, 0, 0);
    CHECK_EQ(z.ctrl, PS_CTRL_PARITY);

    /* payload in a 40-bit packet is ignored by parity */
    ps_packet_t p = ps_packet_make(PS_PKT_MC, 1, 0x12345678u);
    p.payload = 0xFFFFFFFFu; CHECK(ps_packet_parity_ok(&p));

    /* FIFO round trip */
    uint32_t w[3];
    ps_packet_t a = ps_packet_make(PS_PKT_P2P, 2, 0xDEADBEEFu), r;
    CHECK_EQ(ps_packet_to_words(&a, w), 2);
    CHECK_EQ(ps_words_following(w[0]), 1);
    CHECK(ps_packet_from_words(w, 2, &r)); CHECK_EQ(r.ctrl, a.ctrl); CHECK_EQ(r.key, a.key);
    CHECK(!ps_packet_from_words(w, 3, &r));                /* framing mismatch */
    ps_packet_t b = ps_packet_make_payload(PS_PKT_NN, 3, 0xCAFEF00Du, 0x01020304u);
    CHECK_EQ(ps_packet_to_words(&b, w), 3);
    CHECK_EQ(ps_words_following(w[0]), 2);
    CHECK(ps_packet_from_words(w, 3, &r)); CHECK_EQ(r.payload, 0x01020304u); CHECK(ps_packet_parity_ok(&r));
    CHECK(!ps_packet_from_words(w, 2, &r));
    CHECK_EQ(w[0] & ~0xFFu, 0);                             /* control byte only in word 0 */

    /* timestamp phase: Gray cycle of length 4, one bit changes per step */
    uint8_t ph = 0, seen = 0;
    for (int i = 0; i < 4; i++) {
        uint8_t n = ps_tphase_next(ph);
        unsigned diff = (unsigned)(n ^ ph);
        CHECK(diff == 1u || diff == 2u);
        seen |= (uint8_t)(1u << n); ph = n;
    }
    CHECK_EQ(ph, 0); CHECK_EQ(seen, 0xF);
    CHECK_EQ(ps_tphase_next(0), 1); CHECK_EQ(ps_tphase_next(1), 3);
    CHECK_EQ(ps_tphase_next(3), 2); CHECK_EQ(ps_tphase_next(2), 0);
    /* errant = exactly two phases old */
    uint8_t sent = 0, now = ps_tphase_next(ps_tphase_next(sent));
    CHECK(ps_tphase_is_errant(now, sent));
    CHECK(!ps_tphase_is_errant(ps_tphase_next(sent), sent));
    CHECK(!ps_tphase_is_errant(sent, sent));
    /* wire bit stream: LSB first, control byte first, contiguous packing */
    for (int i = 0; i < 2000; i++) {
        ps_packet_t q = (i & 1) ? ps_packet_make_payload((ps_pkt_type_t)(rnd() & 3u), (uint8_t)(rnd() & 3u), rnd(), rnd())
                                : ps_packet_make((ps_pkt_type_t)(rnd() & 3u), (uint8_t)(rnd() & 3u), rnd());
        uint32_t ws[3] = {0, 0, 0};
        unsigned nb = ps_packet_to_bitstream(&q, ws);
        CHECK_EQ(nb, ps_packet_bits(&q));
        uint8_t bits[72];
        for (unsigned k = 0; k < nb; k++) bits[k] = (uint8_t)((ws[k / 32] >> (k % 32)) & 1u);
        for (unsigned k = 0; k < 8; k++)  CHECK_EQ(bits[k], (q.ctrl >> k) & 1u);       /* control byte first */
        for (unsigned k = 0; k < 32; k++) CHECK_EQ(bits[8 + k], (q.key >> k) & 1u);    /* then key, LSB first */
        if (nb == 40) CHECK_EQ(ws[1] >> 8, 0);                                         /* no stray bits */
        else CHECK_EQ(ws[2] >> 8, 0);
        ps_packet_t back;
        CHECK(ps_packet_from_bits(bits, nb, &back));
        CHECK_EQ(back.ctrl, q.ctrl); CHECK_EQ(back.key, q.key);
        if (nb == 72) CHECK_EQ(back.payload, q.payload);
        CHECK(!ps_packet_from_bits(bits, nb - 1, &back));                              /* wrong length */
        CHECK(!ps_packet_from_bits(bits, nb == 40 ? 72 : 40, &back));                  /* length vs flag */
    }
    test_rxframer();
    return CHECK_DONE();
}
