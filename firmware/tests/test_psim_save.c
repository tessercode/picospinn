/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* A run saved and restored (psim_save, psim_restore; picospinn/state.h): for every golden blob, a run saved
 * at step k and restored into a new simulation of the same blob (and into one stepped elsewhere first) goes
 * on exactly as the run that never stopped: the same spikes, voltages, cart-pole rows, weight samples, final
 * weights and statistics from k on. And what must be refused: another blob, a cut-short state.
 *
 *   test_psim_save BLOB_DIR      (studio/testdata/golden/blobs)
 */
#include "check.h"
#include <dirent.h>
#include <stdlib.h>
#include <string.h>
#include "picospinn/experiment.h"
#include "picospinn/psim.h"

#define FLAGS (PSIM_REC_SPIKES | PSIM_REC_VOLTS | PSIM_REC_TRAJ | PSIM_REC_WEIGHTS)

typedef struct {
    psim_spike_t *sp; size_t nsp;
    psim_volt_t *vo; size_t nvo;
    psim_cp_row_t *cp; size_t ncp;
    psim_weight_t *wt; size_t nwt;
    uint16_t *g; size_t ng;           /* every projection's weights at the end */
    psim_stats_t st;
} result_t;

static uint32_t blob[PS_EXP_MAX_WORDS];
static unsigned unexercised;      /* runs that end before step 2: nothing to save in */

static uint32_t load(const char *path, uint32_t *into) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(2); }
    static uint8_t b[4 * PS_EXP_MAX_WORDS];
    size_t nb = fread(b, 1, sizeof b, f); fclose(f);
    for (size_t i = 0; i < nb / 4; i++)
        into[i] = (uint32_t)b[4 * i] | (uint32_t)b[4 * i + 1] << 8 | (uint32_t)b[4 * i + 2] << 16 | (uint32_t)b[4 * i + 3] << 24;
    return (uint32_t)(nb / 4);
}

/* Drain the records, keeping those of steps from `from` on (arrays that double). */
static void *grow(void *p, size_t n, size_t size) {
    if (n & (n - 1)) return p;                              /* (room until the next power of two) */
    return realloc(p, (n ? 2 * n : 64) * size);
}
#define TAKE(fn, buf, arr, cnt) do { size_t n_; while ((n_ = fn(s, buf, 512)) > 0) for (size_t i_ = 0; i_ < n_; i_++)         if (buf[i_].step >= from) { r->arr = grow(r->arr, r->cnt, sizeof *r->arr); r->arr[r->cnt++] = buf[i_]; } } while (0)
static void collect(psim_t *s, result_t *r, uint32_t from) {
    static psim_spike_t sp[512]; static psim_volt_t vo[512]; static psim_cp_row_t cp[512]; static psim_weight_t wt[512];
    TAKE(psim_drain_spikes, sp, sp, nsp);
    TAKE(psim_drain_volts, vo, vo, nvo);
    TAKE(psim_drain_traj, cp, cp, ncp);
    TAKE(psim_drain_weights, wt, wt, nwt);
}

static void finish(psim_t *s, result_t *r, uint32_t from) {
    psim_finish(s);
    collect(s, r, from);
    for (uint32_t k = 0; k < psim_plastic_count(s); k++) {
        size_t n = psim_weights(s, k, NULL, 0);
        r->g = realloc(r->g, (r->ng + n + 1) * sizeof *r->g);
        r->ng += psim_weights(s, k, r->g + r->ng, n);
    }
    psim_stats(s, &r->st);
}

static int same(const result_t *a, const result_t *b) {
    int ok = a->nsp == b->nsp && (!a->nsp || !memcmp(a->sp, b->sp, a->nsp * sizeof *a->sp))
          && a->nvo == b->nvo && (!a->nvo || !memcmp(a->vo, b->vo, a->nvo * sizeof *a->vo))
          && a->ncp == b->ncp && (!a->ncp || !memcmp(a->cp, b->cp, a->ncp * sizeof *a->cp))
          && a->nwt == b->nwt && (!a->nwt || !memcmp(a->wt, b->wt, a->nwt * sizeof *a->wt))
          && a->ng == b->ng && (!a->ng || !memcmp(a->g, b->g, a->ng * sizeof *a->g))
          && a->st.steps == b->st.steps && a->st.spikes == b->st.spikes && a->st.fano == b->st.fano
          && a->st.late == b->st.late && a->st.unmatched == b->st.unmatched
          && a->st.busiest_packets == b->st.busiest_packets && a->st.cp_steps == b->st.cp_steps
          && a->st.cp_failed == b->st.cp_failed && a->st.cp_x == b->st.cp_x;
    if (!ok)
        fprintf(stderr, "  spikes %zu/%zu volts %zu/%zu traj %zu/%zu wsamples %zu/%zu weights %zu/%zu steps %u/%u spikes %llu/%llu fano %g/%g\n",
                a->nsp, b->nsp, a->nvo, b->nvo, a->ncp, b->ncp, a->nwt, b->nwt, a->ng, b->ng, a->st.steps, b->st.steps,
                (unsigned long long)a->st.spikes, (unsigned long long)b->st.spikes, a->st.fano, b->st.fano);
    return ok;
}

static void release(result_t *r) { free(r->sp); free(r->vo); free(r->cp); free(r->wt); free(r->g); memset(r, 0, sizeof *r); }

/* One blob: uninterrupted to N against saved at k and restored (fresh, and over a simulation stepped elsewhere). */
static int one(const char *name, uint32_t nw, uint32_t N, uint32_t k) {
    psim_error_t err;
    result_t whole = { 0 }, back = { 0 }, over = { 0 };
    psim_t *a = psim_create(blob, nw, FLAGS, N, &err);
    if (!a) { fprintf(stderr, "%s: %s\n", name, err.message); return 1; }
    uint32_t ran = psim_step(a, k);
    if (ran < k) {                                          /* it ended before k (a pole fell): saved before its end */
        psim_destroy(a);
        if (ran < 2) { unexercised++; return 0; }
        k = ran / 2;
        a = psim_create(blob, nw, FLAGS, N, &err);
        ran = psim_step(a, k);
    }
    collect(a, &whole, k);
    uint32_t need = psim_save(a, NULL, 0);
    CHECK(need > 0);
    uint32_t *saved = malloc((size_t)need * sizeof *saved);
    CHECK_EQ(psim_save(a, saved, need), need);
    psim_step(a, N - ran);
    finish(a, &whole, k);
    psim_destroy(a);

    psim_t *b = psim_create(blob, nw, FLAGS, N, &err);
    int bad = psim_restore(b, saved, need, &err);
    if (bad) fprintf(stderr, "%s at %u: %s\n", name, k, err.message);
    CHECK_EQ(bad, 0);
    psim_step(b, N - ran);
    finish(b, &back, k);
    psim_destroy(b);

    psim_t *c = psim_create(blob, nw, FLAGS, N, &err);
    psim_step(c, 13);                                       /* stepped elsewhere: all of it replaced */
    collect(c, &over, UINT32_MAX);
    CHECK_EQ(psim_restore(c, saved, need, &err), 0);
    psim_step(c, N - ran);
    finish(c, &over, k);
    psim_destroy(c);

    int ok = same(&whole, &back) && same(&whole, &over);
    if (!ok) fprintf(stderr, "%s: saved at %u (ran %u) and restored, it differs\n", name, k, ran);
    CHECK(ok);
    /* refused, with nothing changed: cut short; saved from another experiment. The simulation refused then runs
     * as one that was never offered it. */
    result_t fresh = { 0 }, after = { 0 };
    psim_t *d = psim_create(blob, nw, FLAGS, N, &err);
    CHECK(psim_restore(d, saved, need - 1, &err) != 0);
    saved[2] ^= 1u;                                         /* (the blob's hash) */
    CHECK(psim_restore(d, saved, need, &err) != 0);
    CHECK(strstr(err.message, "another experiment") != NULL);
    saved[2] ^= 1u;
    psim_step(d, 50);
    finish(d, &after, 0);
    psim_destroy(d);
    psim_t *u = psim_create(blob, nw, FLAGS, N, &err);
    psim_step(u, 50);
    finish(u, &fresh, 0);
    psim_destroy(u);
    CHECK(same(&fresh, &after));
    release(&fresh); release(&after);
    /* damaged: one word changed at a time, anywhere; refused, or taken and run, but never read past what it holds
     * (the sanitizers watch) */
    if (k == 137) {
        uint32_t seed = 12345u;
        for (unsigned trial = 0; trial < 60; trial++) {
            seed = seed * 1103515245u + 12345u;
            uint32_t at = (seed >> 8) % need, was = saved[at];
            saved[at] ^= 1u << ((seed >> 3) % 32u);
            psim_t *z = psim_create(blob, nw, FLAGS, N, &err);
            if (!psim_restore(z, saved, need, &err)) psim_step(z, 40);
            psim_destroy(z);
            saved[at] = was;
        }
    }
    free(saved);
    release(&whole); release(&back); release(&over);
    return !ok;
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: test_psim_save BLOB_DIR\n"); return 2; }
    DIR *dir = opendir(argv[1]);
    if (!dir) { perror(argv[1]); return 2; }
    struct dirent *e;
    unsigned blobs = 0, failed = 0;
    while ((e = readdir(dir))) {
        size_t L = strlen(e->d_name);
        if (L < 5 || strcmp(e->d_name + L - 4, ".bin")) continue;
        char path[2048]; snprintf(path, sizeof path, "%s/%s", argv[1], e->d_name);
        uint32_t nw = load(path, blob);
        if (ps_exp_check(blob, nw) != PS_EXP_OK) continue;
        static const uint32_t at[] = { 1, 137, 1000 };
        for (unsigned i = 0; i < 3; i++) failed += one(e->d_name, nw, 2000, at[i]);
        blobs++;
    }
    closedir(dir);
    printf("%u blobs, saved at 3 steps each: %u differ; %u runs ended too soon to save in\n", blobs, failed, unexercised);
    CHECK(blobs > 0);
    return CHECK_DONE();
}
