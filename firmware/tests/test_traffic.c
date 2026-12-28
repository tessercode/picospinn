/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "check.h"
#include "picospinn/traffic.h"

int main(void) {
    ps_tt_gen_t g; ps_tt_chk_t c;
    ps_tt_gen_init(&g, 0xABCD1234u);
    ps_tt_chk_init(&c, 0xABCD1234u);
    for (int i = 0; i < 300000; i++) {          /* crosses the 16-bit wrap several times */
        ps_packet_t p = ps_tt_peek(&g); ps_tt_commit(&g);
        CHECK(ps_packet_parity_ok(&p));
        CHECK(ps_tt_check(&c, &p));
    }
    CHECK_EQ(c.ok, 300000); CHECK_EQ(c.lost, 0); CHECK_EQ(c.bad, 0); CHECK_EQ(c.dup, 0);

    /* gaps are counted as lost, including gaps that end on a 40-bit packet */
    ps_tt_chk_init(&c, 0xABCD1234u);
    ps_tt_gen_init(&g, 0xABCD1234u);
    unsigned dropped = 0;
    for (int i = 0; i < 20000; i++) {
        ps_packet_t p = ps_tt_peek(&g); ps_tt_commit(&g);
        if (i > 10 && (rnd() % 100) == 0) { dropped++; continue; }
        ps_tt_check(&c, &p);
    }
    CHECK_EQ(c.lost, dropped); CHECK_EQ(c.bad, 0);

    /* a packet from another stream, or with a flipped key bit, is bad */
    ps_tt_gen_t other; ps_tt_gen_init(&other, 0x11111111u); other.seq = g.seq;
    ps_packet_t o = ps_tt_peek(&other); CHECK(!ps_tt_check(&c, &o));
    ps_packet_t q = ps_tt_peek(&g); q.key ^= 0x40u; CHECK(!ps_tt_check(&c, &q));

    /* joining mid-stream: 40-bit packets are skipped until a 72-bit one syncs */
    ps_tt_chk_init(&c, 0xABCD1234u);
    ps_tt_gen_init(&g, 0xABCD1234u); g.seq = 123457;       /* odd: a 40-bit packet first */
    for (int i = 0; i < 10; i++) { ps_packet_t p = ps_tt_peek(&g); ps_tt_commit(&g); ps_tt_check(&c, &p); }
    CHECK_EQ(c.skipped, 1); CHECK_EQ(c.ok, 9); CHECK_EQ(c.bad, 0); CHECK_EQ(c.lost, 0);

    /* duplicates */
    ps_packet_t d = ps_tt_peek(&g); ps_tt_commit(&g);
    ps_tt_check(&c, &d); ps_tt_check(&c, &d);
    CHECK_EQ(c.dup, 1);
    return CHECK_DONE();
}
