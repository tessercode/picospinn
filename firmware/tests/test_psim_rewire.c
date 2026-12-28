/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Rewiring (picospinn/plast.h, PS_PLAST_REWIRE), run in psim: tools/loader/examples/rewire_discovery.json,
 * whose SRC -> T keeps at most 4 synapses for each of T's 8 neurons, rewired every 50 steps.
 *
 *   test_psim_rewire BLOB_DIR      (studio/testdata/golden/blobs)
 *
 * At the start each target has exactly per_target synapses; after every step none has more, and only the
 * column the rule came to at that step (step % every) has changed which synapses it has; over the run
 * synapses are both made and taken away; and the run is the same however its steps are cut.
 */
#include "check.h"
#include <stdlib.h>
#include <string.h>
#include "picospinn/experiment.h"
#include "picospinn/plast.h"
#include "picospinn/psim.h"

#define K      4u
#define EVERY  50u
#define SRC    32u
#define TGT    8u
#define STEPS  20000u

static uint32_t blob[PS_EXP_MAX_WORDS];

static uint32_t load(const char *dir) {
    static uint8_t bytes[4 * PS_EXP_MAX_WORDS];
    char path[1024];
    snprintf(path, sizeof path, "%s/tools__loader__examples__rewire_discovery.bin", dir);
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return 0; }
    size_t nb = fread(bytes, 1, sizeof bytes, f); fclose(f);
    uint32_t nw = (uint32_t)(nb / 4);
    for (uint32_t i = 0; i < nw; i++) blob[i] = bytes[4 * i] | bytes[4 * i + 1] << 8 | bytes[4 * i + 2] << 16 | (uint32_t)bytes[4 * i + 3] << 24;
    return ps_exp_check(blob, nw) == PS_EXP_OK ? nw : 0;
}

/* The one projection that learns: which synapses there are, target by target. */
static void present(psim_t *s, uint16_t *g, unsigned *have) {
    CHECK_EQ(psim_weights(s, 0, g, SRC * TGT), SRC * TGT);
    for (unsigned j = 0; j < TGT; j++) {
        have[j] = 0;
        for (unsigned i = 0; i < SRC; i++) have[j] += g[i * TGT + j] != PS_PLAST_ABSENT;
    }
}

typedef struct { psim_spike_t *sp; size_t n; uint16_t g[SRC * TGT]; } run_t;

static run_t run(uint32_t nw, uint32_t chunk) {
    run_t r = { 0 };
    psim_error_t err;
    psim_t *s = psim_create(blob, nw, PSIM_REC_SPIKES, 0, &err);
    CHECK(s != 0);
    if (!s) return r;
    for (uint32_t t = 0; t < STEPS; ) {
        uint32_t k = STEPS - t < chunk ? STEPS - t : chunk;
        CHECK_EQ(psim_step(s, k), k);
        psim_spike_t tmp[4096]; size_t n;
        while ((n = psim_drain_spikes(s, tmp, 4096)) > 0) {
            r.sp = realloc(r.sp, (r.n + n) * sizeof *r.sp);
            memcpy(r.sp + r.n, tmp, n * sizeof *tmp);
            r.n += n;
        }
        t += k;
    }
    CHECK_EQ(psim_weights(s, 0, r.g, SRC * TGT), SRC * TGT);
    psim_destroy(s);
    return r;
}

/* A blob that ends on a PLAST record whose header claims no body: refused without reading past the blob. */
static void a_short_plast_is_refused(void) {
    static const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.95), 2 };
    static uint32_t buf[64];
    ps_exp_writer_t wr;
    ps_exp_begin(&wr, buf, 64, 5, (ps_dims_t){ 1, 1 });
    ps_exp_pop(&wr, (ps_coord_t){ 0, 0 }, 1, 4, &lif);
    uint32_t n = ps_exp_end(&wr);
    CHECK(n > 0);
    uint32_t *w = malloc((n + 1) * sizeof *w);               /* exactly as long: ASan sees a word read past it */
    memcpy(w, buf, n * sizeof *w);
    w[n] = (uint32_t)PS_REC_PLAST << 24;                     /* body 0 */
    w[1] = n + 1;
    w[3] = (w[3] & 0xFFFFu) | ((w[3] >> 16) + 1u) << 16;
    w[4] = 0;
    w[4] = ps_crc32(w, (n + 1) * 4u);
    CHECK_EQ(ps_exp_check(w, n + 1), PS_EXP_ERR_RECORD);
    free(w);
}

/* Keep weights: the weights after a run, written out as the starting ones (Studio's "Keep"), start the next
 * run with exactly those synapses, the ones made during the run among them. */
static void kept_weights_start_the_next_run(uint32_t nw) {
    psim_error_t err;
    psim_t *s = psim_create(blob, nw, 0, 0, &err);
    CHECK_EQ(psim_step(s, STEPS), STEPS);
    static uint16_t after[SRC * TGT];
    CHECK_EQ(psim_weights(s, 0, after, SRC * TGT), SRC * TGT);
    psim_destroy(s);
    static const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.951229), 2 };
    static uint32_t b2[PS_EXP_MAX_WORDS];
    ps_exp_writer_t wr;
    ps_exp_begin(&wr, b2, PS_EXP_MAX_WORDS, 420, (ps_dims_t){ 2, 2 });
    ps_exp_pop(&wr, (ps_coord_t){ 1, 0 }, 1, SRC, &lif);
    ps_exp_pop(&wr, (ps_coord_t){ 1, 1 }, 1, TGT, &lif);
    ps_exp_proj(&wr, (ps_coord_t){ 1, 0 }, 1, (ps_coord_t){ 1, 1 }, 1, PS_CONN_ALL_TO_ALL, PS_Q16(0.3), 1);
    ps_exp_plast_rewire(&wr, (ps_coord_t){ 1, 1 }, 1, 0, 983, 1180, 62259, 62259, 4915, 11469, 0xFFFFFFFFu, 0,
                        K, EVERY, 2621, 4915, PS_REWIRE_ACTIVE);
    for (uint32_t first = 0; first < SRC * TGT; first += 128)
        ps_exp_weights(&wr, (ps_coord_t){ 1, 1 }, 1, (uint16_t)first, 128, &after[first]);
    uint32_t n2 = ps_exp_end(&wr);
    CHECK(n2 > 0);
    CHECK_EQ(ps_exp_check(b2, n2), PS_EXP_OK);
    s = psim_create(b2, n2, 0, 0, &err);
    CHECK(s != 0);
    if (!s) return;
    static uint16_t start[SRC * TGT];
    CHECK_EQ(psim_weights(s, 0, start, SRC * TGT), SRC * TGT);
    CHECK(!memcmp(start, after, sizeof start));               /* the same synapses, at the same weights */
    unsigned made_in_run = 0;                                 /* (some of them not among the hash's first choice) */
    for (unsigned i = 4; i < SRC; i++) for (unsigned j = 0; j < TGT; j++) made_in_run += after[i * TGT + j] != PS_PLAST_ABSENT;
    for (unsigned i = 0; i < 4; i++) for (unsigned j = 0; j < TGT; j++) made_in_run += after[i * TGT + j] != PS_PLAST_ABSENT;
    CHECK(made_in_run > 0);
    psim_destroy(s);
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: test_psim_rewire BLOB_DIR\n"); return 2; }
    uint32_t nw = load(argv[1]);
    CHECK(nw != 0);
    if (!nw) return CHECK_DONE();
    psim_error_t err;
    psim_t *s = psim_create(blob, nw, 0, 0, &err);
    CHECK(s != 0);
    if (!s) return CHECK_DONE();
    CHECK_EQ(psim_plastic_count(s), 1);
    static uint16_t g[SRC * TGT], was[SRC * TGT];
    unsigned have[TGT];
    present(s, g, have);
    for (unsigned j = 0; j < TGT; j++) CHECK_EQ(have[j], K);         /* exactly per_target at the start */
    uint32_t made = 0, gone = 0, wrong_column = 0, over = 0;
    for (uint32_t t = 0; t < 3000; t++) {                             /* a step at a time */
        memcpy(was, g, sizeof g);
        CHECK_EQ(psim_step(s, 1), 1);
        present(s, g, have);
        for (unsigned j = 0; j < TGT; j++) {
            over += have[j] > K;
            for (unsigned i = 0; i < SRC; i++) {
                const int a = was[i * TGT + j] != PS_PLAST_ABSENT, b = g[i * TGT + j] != PS_PLAST_ABSENT;
                if (a == b) continue;
                if (j != t % EVERY) wrong_column++;                   /* only the column rewired at this step */
                made += b; gone += a;
            }
        }
    }
    CHECK_EQ(over, 0);
    CHECK_EQ(wrong_column, 0);
    CHECK(made > 0 && gone > 0);
    psim_destroy(s);

    run_t a = run(nw, 100), b = run(nw, 7);
    CHECK(a.n == b.n && a.n > 0 && !memcmp(a.sp, b.sp, a.n * sizeof *a.sp));
    CHECK(!memcmp(a.g, b.g, sizeof a.g));
    /* and they find the sources that matter: most of what stays is on SRC 0 .. 3 */
    unsigned on = 0, all = 0;
    for (unsigned i = 0; i < SRC; i++)
        for (unsigned j = 0; j < TGT; j++)
            if (a.g[i * TGT + j] != PS_PLAST_ABSENT) { all++; on += i < 4; }
    CHECK(all <= K * TGT);
    CHECK(on * 2 > all);
    printf("rewiring: %u made and %u taken away in 3000 steps; at 20000, %u of %u synapses on the 4 sources that matter\n",
           made, gone, on, all);
    free(a.sp); free(b.sp);
    a_short_plast_is_refused();
    kept_weights_start_the_next_run(nw);
    return CHECK_DONE();
}
