/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Spike records as text (recfmt.h): sparse groups as 3-digit ids, dense groups as masks. */
#include "check.h"
#include <string.h>
#include "picospinn/recfmt.h"

static char out[8192]; static size_t nout; static unsigned pieces, biggest;
static void sink(void *ctx, const char *s, size_t n) {
    (void)ctx; memcpy(out + nout, s, n); nout += n; out[nout] = 0; pieces++; if (n > biggest) biggest = (unsigned)n;
}
static const char *fmt(uint32_t step, uint8_t pop, const uint16_t *b, const uint64_t *m, unsigned n) {
    nout = 0; out[0] = 0; pieces = biggest = 0;
    ps_recfmt_step(step, pop, b, m, n, sink, 0);
    return out;
}

int main(void) {
    uint16_t b1[] = { 0 }; uint64_t m1[] = { 0x5 };                          /* neurons 0 and 2 */
    CHECK(strcmp(fmt(52, 3, b1, m1, 1), "@s 52 3 000002\n") == 0);
    uint16_t b2[] = { 0, 192, 4032 }; uint64_t m2[] = { 0, 1ull << 63 | 1, 1ull << 63 };
    CHECK(strcmp(fmt(1234567, 1, b2, m2, 3), "@s 1234567 1 0c00fffff\n") == 0);   /* 192, 255, 4095 */
    uint16_t b3[] = { 0, 64 }; uint64_t m3[] = { 0x3F, 0x1 };                /* 6 spikes: dense */
    CHECK(strcmp(fmt(9, 2, b3, m3, 2), "@r 9 2 000000000000003f\n@s 9 2 040\n") == 0);
    uint16_t b4[] = { 128 }; uint64_t m4[] = { ~0ull };
    CHECK(strcmp(fmt(0, 15, b4, m4, 1), "@r 0 15 ffffffffffffffff 128\n") == 0);
    uint64_t m5[] = { 0 };
    CHECK(strcmp(fmt(5, 1, b1, m5, 1), "") == 0);                              /* nothing: no line */
    /* the longest sparse line (64 groups x 5 spikes) comes out whole, in pieces of <= 128 bytes */
    static uint16_t b6[64]; static uint64_t m6[64];
    for (unsigned k = 0; k < 64; k++) { b6[k] = (uint16_t)(64 * k); m6[k] = 0x1Full << 10; }
    fmt(4000000000u, 7, b6, m6, 64);
    CHECK_EQ(nout, strlen("@s 4000000000 7 ") + 64 * 5 * 3 + 1);
    CHECK(biggest <= 128); CHECK(pieces > 1);
    CHECK(strncmp(out + 16, "00a00b00c00d00e04a", 18) == 0);
    printf("recfmt ok\n");
    return CHECK_DONE();
}
