/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* A node's report to the tile controller (picospinn/nodestats.h). */
#include "picospinn/nodestats.h"
#include <string.h>

static void put16(uint8_t *p, uint32_t v) { if (v > 65535u) v = 65535u; p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static uint32_t get16(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8; }
static uint32_t get32(const uint8_t *p) { return get16(p) | get16(p + 2) << 16; }

size_t ps_node_stats_encode(const ps_node_stats_t *s, uint8_t *out) {
    uint8_t np = s->npops > PS_NS_MAX_POPS ? (uint8_t)PS_NS_MAX_POPS : s->npops;
    out[0] = (uint8_t)PS_NS_VERSION; out[1] = s->state; out[2] = s->session; out[3] = np;
    put32(out + 4, s->exp_id); put32(out + 8, s->steps);
    put16(out + 12, s->overruns); put16(out + 14, s->busy_max); put16(out + 16, s->late); put16(out + 18, 0);
    size_t n = 20;
    for (uint8_t k = 0; k < np; k++) {
        out[n] = s->pop[k].id; put16(out + n + 1, s->pop[k].n); put32(out + n + 3, s->pop[k].spikes);
        n += 7;
    }
    return n;
}

bool ps_node_stats_decode(const uint8_t *p, size_t n, ps_node_stats_t *out) {
    if (n < 20 || p[0] != PS_NS_VERSION || p[3] > PS_NS_MAX_POPS || n < 20u + 7u * p[3]) return false;
    memset(out, 0, sizeof *out);
    out->state = p[1]; out->session = p[2]; out->npops = p[3];
    out->exp_id = get32(p + 4); out->steps = get32(p + 8);
    out->overruns = get16(p + 12); out->busy_max = get16(p + 14); out->late = get16(p + 16);
    for (uint8_t k = 0; k < out->npops; k++) {
        const uint8_t *q = p + 20 + 7 * k;
        out->pop[k].id = q[0]; out->pop[k].n = (uint16_t)get16(q + 1); out->pop[k].spikes = get32(q + 3);
    }
    return true;
}
