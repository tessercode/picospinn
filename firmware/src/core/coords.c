/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "picospinn/coords.h"

static uint8_t wrap_add(uint8_t v, int delta, uint8_t n) {
    int r = ((int)v + delta) % (int)n;
    if (r < 0) r += n;
    return (uint8_t)r;
}

ps_coord_t ps_neighbor(ps_coord_t c, ps_port_t port, ps_dims_t d) {
    switch (port) {
    case PS_E: c.x = wrap_add(c.x, +1, d.w); break;
    case PS_W: c.x = wrap_add(c.x, -1, d.w); break;
    case PS_N: c.y = wrap_add(c.y, +1, d.h); break;
    case PS_S: c.y = wrap_add(c.y, -1, d.h); break;
    default: break;
    }
    return c;
}

/* Forward distance from a to b going in the + direction around a ring of n. */
static unsigned fwd(uint8_t a, uint8_t b, uint8_t n) {
    return (unsigned)(((int)b - (int)a + (int)n) % (int)n);
}

uint8_t ps_xy_next_port_tie(ps_coord_t here, ps_coord_t dst, ps_dims_t d, bool minus) {
    unsigned dx = fwd(here.x, dst.x, d.w);
    if (dx != 0) {
        /* 2*dx < w: + is shortest; 2*dx == w: a tie, broken by `minus` */
        bool plus = 2u * dx < d.w || (2u * dx == d.w && !minus);
        return (uint8_t)(plus ? PS_E : PS_W);
    }
    unsigned dy = fwd(here.y, dst.y, d.h);
    if (dy != 0) {
        bool plus = 2u * dy < d.h || (2u * dy == d.h && !minus);
        return (uint8_t)(plus ? PS_N : PS_S);
    }
    return PS_PORT_LOCAL;
}

uint8_t ps_xy_next_port(ps_coord_t here, ps_coord_t dst, ps_dims_t d) {
    return ps_xy_next_port_tie(here, dst, d, false);     /* ties go + (East / North) */
}

/* The shortest-path ports of one ring, preferred first: + or -, or both at a tie (+ first). */
static unsigned ring_ports(uint8_t a, uint8_t b, uint8_t n, uint8_t plus, uint8_t minus, uint8_t *out) {
    unsigned f = fwd(a, b, n);
    if (f == 0) return 0;
    if (2u * f < n) { out[0] = plus; return 1; }
    if (2u * f > n) { out[0] = minus; return 1; }
    out[0] = plus; out[1] = minus; return 2;
}

uint8_t ps_xy_next_port_up(ps_coord_t here, ps_coord_t dst, ps_dims_t d, uint8_t up) {
    uint8_t c[4];
    unsigned k = ring_ports(here.x, dst.x, d.w, PS_E, PS_W, c);
    k += ring_ports(here.y, dst.y, d.h, PS_N, PS_S, c + k);
    if (k == 0) return PS_PORT_LOCAL;
    for (unsigned i = 0; i < k; i++) if (up & (1u << c[i])) return c[i];
    return c[0];
}

static unsigned ring_dist(uint8_t a, uint8_t b, uint8_t n) {
    unsigned f = fwd(a, b, n);
    unsigned r = (n - f) % n;
    return f < r ? f : r;
}

unsigned ps_torus_distance(ps_coord_t a, ps_coord_t b, ps_dims_t d) {
    return ring_dist(a.x, b.x, d.w) + ring_dist(a.y, b.y, d.h);
}
