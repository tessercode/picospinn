/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * One port for the whole tile (docs/08-tile-controller.md, "One port"): with "!mux 1" the
 * controller sends what the four nodes say down its own console port, each line marked with
 * the node it came from, and takes lines for a node as "!to N text". A browser then needs
 * to be given one serial port instead of five.
 *
 *   ~N text\n      a line node N (0..3) printed, its own line ending kept
 *   ^N text\n      a piece of a line that is not finished yet (the \n here is not the node's)
 *   anything else  the controller's own console
 *
 * The host's side of this is studio/crates/ps-core/src/tile/mux.rs.
 */
#ifndef PICOSPINN_CTRL_MUX_H
#define PICOSPINN_CTRL_MUX_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PS_MUX_PIECE 240u       /* the most of a node's text sent in one marked line */

/* Of the n bytes a node has waiting, how many to send now: up to and including the first
 * newline (*whole = true), or PS_MUX_PIECE bytes of a line longer than that (*whole = false),
 * or 0 to wait for the rest of the line. */
static inline size_t ps_mux_next(const uint8_t *text, size_t n, bool *whole) {
    size_t look = n < PS_MUX_PIECE ? n : PS_MUX_PIECE;
    for (size_t k = 0; k < look; k++) if (text[k] == '\n') { *whole = true; return k + 1; }
    *whole = false;
    return n >= PS_MUX_PIECE ? PS_MUX_PIECE : 0;
}

/* Write the marked line for a piece into out (room for len + 4); returns its length. */
static inline size_t ps_mux_mark(unsigned node, const uint8_t *text, size_t len, bool whole, uint8_t *out) {
    out[0] = whole ? '~' : '^'; out[1] = (uint8_t)('0' + node); out[2] = ' ';
    for (size_t k = 0; k < len; k++) out[3 + k] = text[k];
    if (!whole) out[3 + len++] = '\n';
    return 3 + len;
}
#endif
