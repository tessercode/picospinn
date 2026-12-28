/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Cart-pole, the reference closed-loop environment (docs/08-tile-controller.md §7).
 *
 * The plant is the classic one (Barto, Sutton & Anderson 1983, with Florian's
 * corrected equations, as in OpenAI Gym): cart 1.0 kg, pole 0.1 kg, half-length
 * 0.5 m, g = 9.8 m/s^2, explicit Euler. One physics step per SYNC step (1 ms).
 * Everything is integer arithmetic in Q8.24, so the controller, psim and any
 * other host build produce bit-identical trajectories.
 *
 * Encoders turn the state into spike probabilities for external populations;
 * the decoder turns two output populations' spike counts into a force.
 */
#ifndef PICOSPINN_CARTPOLE_H
#define PICOSPINN_CARTPOLE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PS_CP_Q        24
#define PS_CP_ONE      (1 << PS_CP_Q)
#define PS_CP_Q24(x)   ((int32_t)((x) * 16777216.0 + ((x) >= 0 ? 0.5 : -0.5)))

enum { PS_CP_TH = 0, PS_CP_THD = 1, PS_CP_X = 2, PS_CP_XD = 3 };   /* state variable order */

typedef struct {
    int32_t v[4];                 /* theta (rad), theta-dot (rad/s), x (m), x-dot (m/s), Q8.24 */
} ps_cp_state_t;

/* Start state: each variable uniform in +-0.05 (hashed from seed), as in Gym. */
void ps_cp_init(ps_cp_state_t *s, uint32_t seed);
/* Advance 1 ms with force f (newtons, Q8.24). */
void ps_cp_step(ps_cp_state_t *s, int32_t f);
/* |theta| > 12 degrees or |x| > 2.4 m. */
bool ps_cp_failed(const ps_cp_state_t *s);

/* Fixed-point sine and cosine (Q8.24 radians in, Q8.24 out), |a| <= pi/2 accurate to ~1e-6. */
int32_t ps_cp_sin(int32_t a);
int32_t ps_cp_cos(int32_t a);

/* ---- encoders ---- */
enum { PS_CP_GAUSS = 0, PS_CP_SIGNED = 1 };
/* The range each variable is encoded over: +-range. */
extern const int32_t ps_cp_range[4];
/* Channels: GAUSS: channel = variable (0..3), n neurons with Gaussian receptive
 * fields evenly spaced over +-range, width = spacing. SIGNED: channel = 2 *
 * variable + (0 positive part, 1 negative part); all n neurons fire at
 * rmax * clamp(|v| / range, 0, 1) when v has that sign.
 * Returns neuron i's firing probability this step x 65536, given rmax (x 65536). */
uint32_t ps_cp_rate(const ps_cp_state_t *s, uint8_t scheme, uint8_t channel, uint8_t i, uint8_t n, uint32_t rmax);
/* Whether the neuron with spike key `key` fires at step t (hashed Poisson). */
static inline bool ps_cp_fires(uint32_t seed, uint32_t key, uint32_t t, uint32_t p65536) {
    uint32_t h = seed ^ (key * 0x9E3779B9u);
    h ^= t * 0x85EBCA6Bu;
    h ^= h >> 16; h *= 0x85EBCA6Bu; h ^= h >> 13; h *= 0xC2B2AE35u; h ^= h >> 16;
    return (h & 0xFFFFu) < p65536;
}

/* ---- decoder ---- */
typedef struct { int32_t a_left, a_right; uint8_t shift; } ps_cp_decoder_t;   /* filters, Q16.16 spikes/step */
static inline void ps_cp_decoder_init(ps_cp_decoder_t *d, uint8_t shift) { d->a_left = d->a_right = 0; d->shift = shift; }
/* Take in one step's spike counts from the two output populations. */
void ps_cp_decode(ps_cp_decoder_t *d, uint32_t n_left, uint32_t n_right);
/* Force (Q8.24 N): fmax * (r - l) / (r + l + 1 spike/step); fmax in Q16.16 N. */
int32_t ps_cp_force(const ps_cp_decoder_t *d, int32_t fmax_q16);

#ifdef __cplusplus
}
#endif
#endif
