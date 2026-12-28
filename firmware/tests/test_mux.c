/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* The one-port stream (src/controller/mux.h): a node's text cut into marked lines. */
#include <stdio.h>
#include <string.h>
#include "mux.h"

static int failed;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); failed++; } } while (0)

int main(void) {
    bool whole; uint8_t out[PS_MUX_PIECE + 4];
    /* a whole line, its own ending kept; what follows it waits its turn */
    const char *a = "@s 12 0 001\r\n@s 13";
    size_t n = ps_mux_next((const uint8_t *)a, strlen(a), &whole);
    CHECK(n == 13 && whole);
    size_t m = ps_mux_mark(2, (const uint8_t *)a, n, whole, out);
    CHECK(m == 16 && !memcmp(out, "~2 @s 12 0 001\r\n", 16));
    /* an unfinished line waits */
    CHECK(ps_mux_next((const uint8_t *)a + n, strlen(a) - n, &whole) == 0);
    /* an empty line is a line */
    CHECK(ps_mux_next((const uint8_t *)"\n", 1, &whole) == 1 && whole);
    /* a line longer than a piece goes in pieces, each a line of the stream */
    uint8_t big[600]; memset(big, 'x', sizeof big); big[599] = '\n';
    size_t at = 0, pieces = 0, total = 0;
    while (at < sizeof big) {
        n = ps_mux_next(big + at, sizeof big - at, &whole);
        CHECK(n > 0 && n <= PS_MUX_PIECE);
        m = ps_mux_mark(0, big + at, n, whole, out);
        CHECK(out[0] == (whole ? '~' : '^') && out[1] == '0' && out[2] == ' ' && out[m - 1] == '\n');
        CHECK(m == n + 3 + (whole ? 0 : 1));
        at += n; pieces++; total += whole ? n : n;
        if (!n) break;
    }
    CHECK(pieces == 3 && whole && total == sizeof big);
    /* a newline exactly at the end of a piece */
    big[PS_MUX_PIECE - 1] = '\n';
    CHECK(ps_mux_next(big, sizeof big, &whole) == PS_MUX_PIECE && whole);
    if (failed) return 1;
    printf("mux: ok\n");
    return 0;
}
