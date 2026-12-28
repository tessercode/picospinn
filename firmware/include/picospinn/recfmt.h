/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Spike records as text, for the console's recording stream (!rec 1).
 *
 * One step's spikes from one population arrive as masks of 64 neurons each (bit i of the
 * mask at `base` is neuron base + i), groups in ascending order. They are printed as
 *
 *   "@s <step> <pop> <ids>\n"          ids: every spiking neuron of the sparse groups, as
 *                                      exactly 3 hex digits each, run together ("00702a")
 *   "@r <step> <pop> <mask>[ <base>]\n"  a dense group: more than PS_RECFMT_DENSE spikes,
 *                                      where 16 hex digits are shorter than 3 per spike;
 *                                      " <base>" only when base > 0
 *
 * A step with a few spikes in a big population costs about 3 bytes a spike instead of a
 * 30-40 byte line per group. Neuron numbers go up to 4095 (PS_POP_MAX - 1).
 */
#ifndef PICOSPINN_RECFMT_H
#define PICOSPINN_RECFMT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PS_RECFMT_DENSE 5u

typedef void (*ps_recfmt_out_fn)(void *ctx, const char *s, size_t n);

/* Print one step of one population: n groups, base[k] (a multiple of 64) and mask[k].
 * Output goes to out() in pieces of at most 128 bytes, whole lines or parts of them. */
void ps_recfmt_step(uint32_t step, uint8_t pop, const uint16_t *base, const uint64_t *mask, unsigned n,
                    ps_recfmt_out_fn out, void *ctx);

#ifdef __cplusplus
}
#endif
#endif
