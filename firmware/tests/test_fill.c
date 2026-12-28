/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Flood-fill loading and time alignment (M7). */
#include "check.h"
#include <string.h>
#include "picospinn/fill.h"
#include "picospinn/synfire.h"
#include "picospinn/mcast.h"

static uint32_t src[PS_EXP_MAX_WORDS], buf[64][PS_EXP_MAX_WORDS];
static uint8_t maps[64][PS_FILL_MAP_BYTES(PS_EXP_MAX_WORDS)];
static ps_fill_t F[64];

static uint32_t make_blob(uint32_t id) {
    ps_synfire_cfg_t cfg = ps_synfire_defaults();
    return ps_exp_write_synfire(src, PS_EXP_MAX_WORDS, id, (ps_dims_t){4, 4}, cfg.n, cfg.weight, cfg.delay, cfg.pop_id);
}

static void test_basic(void) {
    uint32_t n = make_blob(9);
    ps_fill_t *f = &F[0];
    ps_fill_init(f, buf[0], PS_EXP_MAX_WORDS, maps[0]);
    CHECK(!f->complete);
    /* reverse order: completion is reported exactly once, on the last word */
    unsigned completed = 0;
    for (uint32_t i = n; i-- > 0;) {
        unsigned r = ps_fill_word(f, 3, 0, (uint16_t)i, src[i]);
        CHECK(r & PS_FILL_FORWARD);
        if (r & PS_FILL_COMPLETED) { completed++; CHECK_EQ(i, 0u); }
    }
    CHECK_EQ(completed, 1u);
    CHECK(f->complete);
    CHECK(memcmp(f->buf, src, n * 4) == 0);
    /* duplicates in the same pass: neither stored again nor forwarded */
    CHECK_EQ(ps_fill_word(f, 3, 0, 5, src[5]), 0u);
    CHECK_EQ(f->dup, 1u);
    /* a repeat pass: forwarded once, flags NEW_PASS once */
    unsigned r = ps_fill_word(f, 3, 1, 5, src[5]);
    CHECK(r & PS_FILL_NEW_PASS); CHECK(r & PS_FILL_FORWARD); CHECK(!(r & PS_FILL_COMPLETED));
    CHECK_EQ(ps_fill_word(f, 3, 1, 5, src[5]), 0u);
    CHECK_EQ(ps_fill_word(f, 3, 1, 6, src[6]), (unsigned)PS_FILL_FORWARD);
    /* an older pass straggling in is not forwarded */
    CHECK_EQ(ps_fill_word(f, 3, 0, 7, src[7]), 0u);
    /* pass numbers wrap */
    f->pass = 255;
    CHECK(ps_fill_word(f, 3, 0, 7, src[7]) & PS_FILL_NEW_PASS);
    /* a new session discards the old blob */
    r = ps_fill_word(f, 4, 0, 0, src[0]);
    CHECK(!f->complete); CHECK_EQ(f->have, 1u); CHECK_EQ(f->session, 4u);
    /* a contradicting word in the same session: the stale blob is discarded */
    ps_fill_install(f, 3, src, n);
    CHECK(f->complete);
    r = ps_fill_word(f, 3, 0, 9, src[9] + 1u);
    CHECK(r & PS_FILL_FORWARD); CHECK(!f->complete); CHECK_EQ(f->have, 1u);
    /* report packets round-trip */
    {
        ps_packet_t rp = ps_ld_report(PS_LD_RUNNING, 7, (ps_coord_t){5, 9}, 0x12345678u);
        CHECK_EQ(ps_pkt_type(&rp), PS_PKT_P2P); CHECK_EQ(ps_p2p_port(rp.key), PS_SVC_LOADER);
        CHECK_EQ(ps_key_x(rp.key), 0u); CHECK_EQ(ps_key_y(rp.key), 0u);
        CHECK_EQ(ps_ld_code(&rp), PS_LD_RUNNING); CHECK_EQ(ps_ld_session(&rp), 7u);
        CHECK_EQ(ps_ld_from(&rp).x, 5u); CHECK_EQ(ps_ld_from(&rp).y, 9u); CHECK_EQ(ps_ld_value(&rp), 0x45678u);
        ps_packet_t b = ps_beacon(PS_NN_START, 3, 0xBEEF, 777);
        CHECK(ps_is_loader(&b)); CHECK_EQ(ps_nn_op(&b), PS_NN_START); CHECK_EQ(ps_nn_session(&b), 3u);
        CHECK_EQ(ps_nn_low(&b), 0xBEEFu); CHECK_EQ(b.payload, 777u);
        ps_packet_t fp = ps_fill_packet(2, 9, 4095, 1);
        CHECK(ps_is_loader(&fp)); CHECK_EQ(ps_nn_pass(&fp), 9u); CHECK_EQ(ps_nn_low(&fp), 4095u);
        CHECK(ps_packet_parity_ok(&fp));
        CHECK(ps_seq_newer(1, 0xFFFF)); CHECK(!ps_seq_newer(5, 5));
    }
    /* install */
    CHECK_EQ(ps_fill_install(f, 5, src, n), PS_EXP_OK);
    CHECK(f->complete); CHECK_EQ(f->session, 5u);
    /* a corrupted word: every word present, check fails, reported once */
    ps_fill_init(f, buf[0], PS_EXP_MAX_WORDS, maps[0]);
    unsigned failed = 0;
    for (uint32_t i = 0; i < n; i++) {
        r = ps_fill_word(f, 1, 0, (uint16_t)i, i == 20 ? src[i] ^ 4u : src[i]);
        if (r & PS_FILL_FAILED) failed++;
    }
    CHECK_EQ(failed, 1u); CHECK(!f->complete); CHECK_EQ(f->status, PS_EXP_ERR_CRC);
    /* out of range: a node that holds fewer words (one without PSRAM) neither keeps nor passes on more */
    ps_fill_init(f, buf[0], PS_EXP_SRAM_WORDS, maps[0]);
    CHECK_EQ(ps_fill_word(f, 1, 0, PS_EXP_SRAM_WORDS, 0) & PS_FILL_FORWARD, 0u);
    CHECK_EQ(f->out_of_range, 1u);
    /* a lying length word cannot index past the buffer: the blob fails, once, and never completes */
    ps_fill_init(f, buf[0], PS_EXP_MAX_WORDS, maps[0]);
    CHECK(ps_fill_word(f, 2, 0, 1, 0xFFFFFFFFu) & PS_FILL_FAILED);
    CHECK_EQ(f->need, 0u); CHECK_EQ(f->status, PS_EXP_ERR_LENGTH);
    CHECK_EQ(ps_fill_word(f, 2, 0, 0, src[0]) & PS_FILL_FAILED, 0u);
    CHECK(!f->complete);
}

/* The largest blob (a node with PSRAM: 65536 words, all the 16-bit index can number) completes; on
 * a node that holds PS_EXP_SRAM_WORDS the same blob fails with its length, once, as soon as word 1
 * arrives, and is refused by ps_fill_install too. */
static void test_capacity(void) {
    static uint32_t big[PS_EXP_MAX_WORDS];
    ps_exp_writer_t wr;
    ps_exp_begin(&wr, big, PS_EXP_MAX_WORDS, 77, (ps_dims_t){ 2, 2 });
    static const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.95), 2 };
    ps_exp_pop(&wr, (ps_coord_t){ 0, 0 }, 1, 8, &lif);
    static uint32_t data[PS_EXP_MAX_WORDS];
    for (uint32_t i = 0; i < PS_EXP_MAX_WORDS; i++) data[i] = i * 2654435761u;
    while (wr.n + 1u + 200u < PS_EXP_MAX_WORDS - 8u) ps_exp_data_rec(&wr, data, 200);     /* filler: DATA records */
    uint32_t n = ps_exp_end(&wr);
    CHECK(n > PS_EXP_SRAM_WORDS && n <= PS_EXP_MAX_WORDS);
    CHECK_EQ(ps_exp_check(big, n), PS_EXP_OK);
    ps_fill_t *f = &F[1];
    ps_fill_init(f, buf[1], PS_EXP_MAX_WORDS, maps[1]);
    unsigned completed = 0;
    for (uint32_t i = 0; i < n; i++) completed += !!(ps_fill_word(f, 4, 0, (uint16_t)i, big[i]) & PS_FILL_COMPLETED);
    CHECK_EQ(completed, 1u); CHECK(f->complete); CHECK_EQ(f->need, n);
    CHECK(!memcmp(buf[1], big, n * 4u));
    ps_fill_init(f, buf[1], PS_EXP_SRAM_WORDS, maps[1]);
    unsigned failed = 0;
    for (uint32_t i = 0; i < n; i++) failed += !!(ps_fill_word(f, 4, 0, (uint16_t)i, big[i]) & PS_FILL_FAILED);
    CHECK_EQ(failed, 1u); CHECK(!f->complete); CHECK_EQ(f->status, PS_EXP_ERR_LENGTH);
    CHECK_EQ(f->out_of_range, n - PS_EXP_SRAM_WORDS);
    CHECK_EQ(ps_fill_install(f, 5, big, n), PS_EXP_ERR_LENGTH);
}

/* Flood over a torus with lossy links. The root sends every word on all four
 * ports; a node forwards per the fill flags. Packets in flight are processed
 * in random order. Returns the passes needed until every node is complete. */
typedef struct { uint16_t node; uint8_t arrived; uint8_t pass; uint16_t idx; } msg_t;
static msg_t q[1 << 20];
static unsigned flood(ps_dims_t d, uint32_t n, unsigned loss_pct, unsigned max_pass, uint8_t session) {
    unsigned nn = (unsigned)d.w * d.h;
    for (unsigned i = 1; i < nn; i++) ps_fill_init(&F[i], buf[i], PS_EXP_MAX_WORDS, maps[i]);
    for (unsigned pass = 0; pass < max_pass; pass++) {
        unsigned qn = 0;
        for (uint32_t w = 0; w < n; w++) {
            for (int p = 0; p < 4; p++) {
                if (rnd() % 100 < loss_pct) continue;
                ps_coord_t nb = ps_neighbor((ps_coord_t){0, 0}, (ps_port_t)p, d);
                q[qn++] = (msg_t){ (uint16_t)ps_node_index(nb, d), (uint8_t)ps_opposite((ps_port_t)p), (uint8_t)pass, (uint16_t)w };
            }
            /* process the queue in random order, interleaved with sending */
            while (qn > 0 && (rnd() & 1u)) {
                unsigned k = rnd() % qn; msg_t m = q[k]; q[k] = q[--qn];
                if (m.node == 0) continue;                         /* the root ignores its own flood */
                unsigned r = ps_fill_word(&F[m.node], session, m.pass, m.idx, src[m.idx]);
                if (!(r & PS_FILL_FORWARD)) continue;
                for (int p = 0; p < 4; p++) {
                    if (p == m.arrived || rnd() % 100 < loss_pct) continue;
                    ps_coord_t nb = ps_neighbor(ps_node_coord(m.node, d), (ps_port_t)p, d);
                    CHECK(qn < (1u << 20));
                    q[qn++] = (msg_t){ (uint16_t)ps_node_index(nb, d), (uint8_t)ps_opposite((ps_port_t)p), m.pass, m.idx };
                }
            }
        }
        while (qn > 0) {
            unsigned k = rnd() % qn; msg_t m = q[k]; q[k] = q[--qn];
            if (m.node == 0) continue;
            unsigned r = ps_fill_word(&F[m.node], session, m.pass, m.idx, src[m.idx]);
            if (!(r & PS_FILL_FORWARD)) continue;
            for (int p = 0; p < 4; p++) {
                if (p == m.arrived || rnd() % 100 < loss_pct) continue;
                ps_coord_t nb = ps_neighbor(ps_node_coord(m.node, d), (ps_port_t)p, d);
                q[qn++] = (msg_t){ (uint16_t)ps_node_index(nb, d), (uint8_t)ps_opposite((ps_port_t)p), m.pass, m.idx };
            }
        }
        bool all = true;
        for (unsigned i = 1; i < nn; i++) all = all && F[i].complete;
        if (all) {
            for (unsigned i = 1; i < nn; i++) CHECK(memcmp(F[i].buf, src, n * 4) == 0);
            return pass + 1;
        }
    }
    return max_pass + 1;
}

static void test_flood(void) {
    uint32_t n = make_blob(1);
    static const ps_dims_t dims[] = { {2, 2}, {4, 4}, {8, 8} };
    for (unsigned di = 0; di < 3; di++) {
        CHECK_EQ(flood(dims[di], n, 0, 1, 1), 1u);                 /* lossless: one pass */
        unsigned worst = 0;
        for (int t = 0; t < 5; t++) { unsigned p = flood(dims[di], n, 5, 5, (uint8_t)(t & 15)); if (p > worst) worst = p; }
        CHECK(worst <= 2);                                          /* 5% loss: redundancy covers it */
        worst = 0;
        for (int t = 0; t < 3; t++) { unsigned p = flood(dims[di], n, 40, 8, 2); if (p > worst) worst = p; }
        CHECK(worst <= 8);                                          /* 40% loss: repair passes converge */
        printf("flood %ux%u: 40%% loss converged in <= %u passes\n", dims[di].w, dims[di].h, worst);
    }
}

static void test_timesync(void) {
    ps_timesync_t ts = {0};
    /* one sample is only a candidate */
    CHECK(!ps_timesync_sample(&ts, 5000, 1000, 100));
    CHECK(!ts.aligned);
    /* the next TIME (256 steps later) agrees */
    CHECK(ps_timesync_sample(&ts, 5256, 1256, 300));
    CHECK(ts.aligned); CHECK_EQ(ps_global_step(&ts, 1300), 5300u);
    /* late in the step: ignored */
    CHECK(!ps_timesync_sample(&ts, 5512, 1513, 900));
    CHECK_EQ(ts.offset, 4000u);
    /* one stray (off by one) sample does not move the offset */
    CHECK(!ps_timesync_sample(&ts, 5768, 1769, 100));
    CHECK_EQ(ts.offset, 4000u);
    CHECK(ps_timesync_sample(&ts, 6024, 2024, 100));           /* agrees with the offset */
    CHECK(ps_timesync_sample(&ts, 6280, 2280, 100));
    CHECK_EQ(ts.offset, 4000u); CHECK_EQ(ts.changes, 0u);
    /* the L8 hardware case: two TIME packets in a row delayed past the next edge by
     * link traffic (each reads one step low) must not move an established offset */
    CHECK(!ps_timesync_sample(&ts, 6536, 2537, 100));
    CHECK(!ps_timesync_sample(&ts, 6792, 2793, 100));
    CHECK_EQ(ts.offset, 4000u); CHECK_EQ(ts.changes, 0u); CHECK_EQ(ts.rejected, 3u);   /* with the stray above */
    CHECK(ps_timesync_sample(&ts, 7048, 3048, 100));           /* back to normal */
    /* a persistent disagreement (4 in a row) does move it */
    for (int k = 0; k < 3; k++) CHECK(!ps_timesync_sample(&ts, 7304u + 256u * (unsigned)k, 3303u + 256u * (unsigned)k, 100));
    CHECK(ps_timesync_sample(&ts, 8072, 4071, 100));
    CHECK_EQ(ts.offset, 4001u); CHECK_EQ(ts.changes, 1u);
    /* after this board reports SYNC trouble (a missed or extra edge), two agreeing samples realign */
    ps_timesync_trouble(&ts);
    CHECK(!ps_timesync_sample(&ts, 8328, 4326, 100));
    CHECK(ps_timesync_sample(&ts, 8584, 4582, 100));
    CHECK_EQ(ts.offset, 4002u); CHECK_EQ(ts.changes, 2u); CHECK(!ts.trouble);
    /* wrap-around of the 32-bit step counters */
    ps_timesync_t w = {0};
    ps_timesync_sample(&w, 10, 0xFFFFFFF0u, 0); ps_timesync_sample(&w, 266, 0x000000F0u, 0);
    CHECK(w.aligned); CHECK_EQ(ps_global_step(&w, 0xFFFFFFF0u), 10u);
}

int main(void) {
    test_basic();
    test_capacity();
    test_flood();
    test_timesync();
    return CHECK_DONE();
}
