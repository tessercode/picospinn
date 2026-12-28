/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The both-layouts test for rewiring (docs/20): this program is built twice, once with rewiring's store
 * (the default) and once with PS_PLAST_REWIRE_DENSE=1 (the dense store, as before), with the dense
 * store's caps raised so that it can run what the store can. tests/rewire_layouts.py runs both on the
 * same blobs and compares their output byte for byte: every spike, every weight probe's sample and every
 * WSNAP row, a CRC of every learning projection's whole dense array after every step, and that array in
 * full at the end. With --extend, the larger BLOB2 is loaded live before step AT (psim_extend): a live load
 * that lengthens the target's ring, and counts what the node holds already.
 *
 *   rewire_layouts BLOB STEPS [--syn-pool] [--extend BLOB2 AT]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "picospinn/psim.h"
#include "picospinn/experiment.h"

static uint32_t blob[1u << 20], blob2[1u << 20];

static size_t load(const char *path, uint32_t *to) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(2); }
    const size_t nw = fread(to, 4, 1u << 20, f);
    fclose(f);
    return nw;
}

/* the learning projections now, and room for the largest one's dense array */
static uint32_t plastic(psim_t *s, uint32_t *most, uint16_t **g) {
    const uint32_t np = psim_plastic_count(s);
    *most = 0;
    for (uint32_t k = 0; k < np; k++) {
        psim_plastic_t info;
        if (psim_plastic_info(s, k, &info) == 0 && info.nsyn > *most) *most = info.nsyn;
    }
    free(*g);
    *g = malloc((*most ? *most : 1) * sizeof **g);
    return np;
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage: rewire_layouts BLOB STEPS [--syn-pool] [--extend BLOB2 AT]\n"); return 2; }
    const size_t nw = load(argv[1], blob);
    const uint32_t steps = (uint32_t)strtoul(argv[2], 0, 10);
    uint32_t flags = PSIM_REC_SPIKES | PSIM_REC_WEIGHTS, at = UINT32_MAX;
    size_t nw2 = 0;
    for (int a = 3; a < argc; a++) {
        if (!strcmp(argv[a], "--syn-pool")) flags |= PSIM_SYN_POOL;
        else if (!strcmp(argv[a], "--extend") && a + 2 < argc) { nw2 = load(argv[a + 1], blob2); at = (uint32_t)strtoul(argv[a + 2], 0, 10); a += 2; }
        else { fprintf(stderr, "rewire_layouts: what is %s?\n", argv[a]); return 2; }
    }
    psim_error_t err;
    psim_t *s = psim_create(blob, (uint32_t)nw, flags, 0, &err);
    if (!s) { fprintf(stderr, "psim_create: %s\n", err.message); return 1; }
    uint16_t *g = 0;
    uint32_t most, np = plastic(s, &most, &g);
    static psim_spike_t sp[65536];
    static psim_weight_t wr[65536];
    for (uint32_t t = 0; t < steps; t++) {
        if (t == at) {
            if (psim_extend(s, blob2, (uint32_t)nw2, &err)) { fprintf(stderr, "psim_extend: %s\n", err.message); return 1; }
            np = plastic(s, &most, &g);
            printf("extended %u\n", np);
        }
        if (psim_step(s, 1) != 1) break;
        size_t n;
        while ((n = psim_drain_spikes(s, sp, 65536)) > 0)
            for (size_t i = 0; i < n; i++) printf("s %u %u %u %u %u\n", sp[i].step, sp[i].x, sp[i].y, sp[i].pop, sp[i].neuron);
        while ((n = psim_drain_weights(s, wr, 65536)) > 0)
            for (size_t i = 0; i < n; i++)
                printf("w %u %u %u %u %u %u %u %u\n", wr[i].step, wr[i].x, wr[i].y, wr[i].pop, wr[i].proj, wr[i].pre, wr[i].post, wr[i].g);
        for (uint32_t k = 0; k < np; k++) {
            const size_t m = psim_weights(s, k, g, most);
            printf("c %u %u %08x\n", t, k, ps_crc32(g, (uint32_t)(2u * m)));
        }
    }
    for (uint32_t k = 0; k < np; k++) {
        const size_t m = psim_weights(s, k, g, most);
        printf("final %u %zu", k, m);
        for (size_t i = 0; i < m; i++) printf(" %04x", g[i]);
        printf("\n");
    }
    psim_stats_t st;
    psim_stats(s, &st);
    printf("stats steps %u spikes %llu late %u unmatched %u\n", st.steps, (unsigned long long)st.spikes, st.late, st.unmatched);
    free(g);
    psim_destroy(s);
    return 0;
}
