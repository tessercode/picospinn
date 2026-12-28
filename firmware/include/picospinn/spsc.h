/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Single-producer, single-consumer ring of 64-bit entries (a spike key plus its
 * time phase, or a plain 32-bit word), safe between the two
 * RP2350 cores (or a thread and an interrupt): one side only pushes, the other
 * only pops. Indices are free-running; release/acquire ordering makes the data
 * visible before the index that publishes it.
 */
#ifndef PICOSPINN_SPSC_H
#define PICOSPINN_SPSC_H

#include <stdbool.h>
#include <stdint.h>

#define PS_SPSC_SIZE 1024u            /* power of two */

typedef struct {
    uint32_t head;                    /* written by the consumer */
    uint32_t tail;                    /* written by the producer */
    uint64_t buf[PS_SPSC_SIZE];
    uint32_t dropped;                 /* producer side: pushes refused because full */
} ps_spsc_t;

static inline bool ps_spsc_push64(ps_spsc_t *q, uint64_t v) {
    uint32_t t = q->tail;
    if (t - __atomic_load_n(&q->head, __ATOMIC_ACQUIRE) >= PS_SPSC_SIZE) { q->dropped++; return false; }
    q->buf[t & (PS_SPSC_SIZE - 1u)] = v;
    __atomic_store_n(&q->tail, t + 1u, __ATOMIC_RELEASE);
    return true;
}

static inline bool ps_spsc_peek64(ps_spsc_t *q, uint64_t *v) {
    uint32_t h = q->head;
    if (h == __atomic_load_n(&q->tail, __ATOMIC_ACQUIRE)) return false;
    *v = q->buf[h & (PS_SPSC_SIZE - 1u)];
    return true;
}

static inline void ps_spsc_drop(ps_spsc_t *q) {
    __atomic_store_n(&q->head, q->head + 1u, __ATOMIC_RELEASE);
}

static inline bool ps_spsc_pop64(ps_spsc_t *q, uint64_t *v) {
    if (!ps_spsc_peek64(q, v)) return false;
    ps_spsc_drop(q);
    return true;
}

/* 32-bit convenience forms */
static inline bool ps_spsc_push(ps_spsc_t *q, uint32_t v) { return ps_spsc_push64(q, v); }
static inline bool ps_spsc_peek(ps_spsc_t *q, uint32_t *v) {
    uint64_t w; if (!ps_spsc_peek64(q, &w)) return false; *v = (uint32_t)w; return true;
}
static inline bool ps_spsc_pop(ps_spsc_t *q, uint32_t *v) {
    uint64_t w; if (!ps_spsc_pop64(q, &w)) return false; *v = (uint32_t)w; return true;
}

static inline uint32_t ps_spsc_len(ps_spsc_t *q) {
    return __atomic_load_n(&q->tail, __ATOMIC_ACQUIRE) - __atomic_load_n(&q->head, __ATOMIC_ACQUIRE);
}
#endif
