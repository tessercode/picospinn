/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Side-channel frames: COBS + CRC-16 round trips, resynchronisation, error detection. */
#include "check.h"
#include <stdlib.h>
#include <string.h>
#include "picospinn/frame.h"

static int roundtrip(uint8_t type, const uint8_t *p, size_t n) {
    uint8_t enc[PS_FR_ENCODED_MAX];
    size_t m = ps_frame_encode(type, p, n, enc);
    if (!m || enc[0] != 0 || enc[m - 1] != 0) return 0;
    for (size_t i = 1; i + 1 < m; i++) if (enc[i] == 0) return 0;       /* no zeros inside */
    ps_deframer_t d; ps_deframer_init(&d);
    uint8_t t; const uint8_t *q; size_t len; int got = 0;
    for (size_t i = 0; i < m; i++)
        if (ps_deframe_push(&d, enc[i], &t, &q, &len)) { got++; if (t != type || len != n || memcmp(q, p, n)) return 0; }
    return got == 1;
}

int main(void) {
    srand(7);
    uint8_t p[PS_FR_MAX];
    /* every length, random bytes; all zeros; no zeros; runs that cross COBS block boundaries */
    for (size_t n = 0; n <= PS_FR_MAX; n++) {
        for (size_t i = 0; i < n; i++) p[i] = (uint8_t)rand();
        CHECK(roundtrip((uint8_t)(n & 7u), p, n));
        memset(p, 0, n); CHECK(roundtrip(PS_FR_TEXT, p, n));
        memset(p, 0x55, n); CHECK(roundtrip(PS_FR_TEXT, p, n));
    }
    CHECK(ps_frame_encode(1, p, PS_FR_MAX + 1u, (uint8_t[PS_FR_ENCODED_MAX + 8]){ 0 }) == 0);

    /* a stream of frames with garbage, idle zeros and a corrupted frame between them */
    uint8_t stream[4096]; size_t s = 0;
    const char *msg[3] = { "hello", "!status\n", "@r 12 1 ffff\n" };
    for (int k = 0; k < 3; k++) {
        stream[s++] = 0; stream[s++] = 0;                                   /* idle */
        s += ps_frame_encode(PS_FR_TEXT, (const uint8_t *)msg[k], strlen(msg[k]), stream + s);
        if (k == 0) { stream[s++] = 0x13; stream[s++] = 0x37; stream[s++] = 0; }   /* garbage frame */
        if (k == 1) {                                                       /* a frame with one byte flipped */
            size_t at = s;
            s += ps_frame_encode(PS_FR_TEXT, (const uint8_t *)"corrupt me", 10, stream + s);
            stream[at + 4] ^= 0x40;
        }
    }
    ps_deframer_t d; ps_deframer_init(&d);
    int got = 0; uint8_t t; const uint8_t *q; size_t len;
    for (size_t i = 0; i < s; i++)
        if (ps_deframe_push(&d, stream[i], &t, &q, &len)) {
            CHECK(got < 3);
            if (got < 3) CHECK(len == strlen(msg[got]) && !memcmp(q, msg[got], len));
            got++;
        }
    CHECK_EQ(got, 3);
    CHECK_EQ(d.frames, 3u);
    CHECK_EQ(d.bad_crc + d.bad_shape, 2u);

    /* joining mid-frame: the receiver drops the partial frame and syncs on the next */
    uint8_t enc[PS_FR_ENCODED_MAX]; size_t m = ps_frame_encode(PS_FR_STATS, (const uint8_t *)"abcdef", 6, enc);
    ps_deframer_init(&d); got = 0;
    for (size_t i = 3; i < m; i++) got += ps_deframe_push(&d, enc[i], &t, &q, &len);
    for (size_t i = 0; i < m; i++) got += ps_deframe_push(&d, enc[i], &t, &q, &len);
    CHECK_EQ(got, 1);
    /* garbage with no zero in it (a sender rebooting mid-line): the leading zero saves the next frame */
    ps_deframer_init(&d); got = 0;
    for (int i = 0; i < 37; i++) got += ps_deframe_push(&d, (uint8_t)(0x41 + i), &t, &q, &len);
    for (size_t i = 0; i < m; i++) got += ps_deframe_push(&d, enc[i], &t, &q, &len);
    CHECK_EQ(got, 1);
    return CHECK_DONE();
}
