/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "picospinn/cold.h"
#include <string.h>
#include "picospinn/lif.h"

PS_COLD uint16_t ps_pop_slots_for(uint32_t max_delay) {
    uint32_t need = max_delay + 4u, s = 4u;               /* 1 step early, 2 steps of skew */
    while (s < need && s < PS_DELAY_SLOTS) s <<= 1;
    return (uint16_t)s;
}

PS_COLD bool ps_pop_init(ps_pop_t *pop, uint8_t id, uint16_t n, const ps_lif_params_t *p,
                 uint16_t slots, void *mem, uint32_t bytes) {
    memset(pop, 0, sizeof *pop);
    pop->id = id;
    pop->p = *p;
    pop->model = PS_MODEL_LIF;
    pop->adapt_until = PS_ADAPT_NEVER;
    if (n == 0 || n > PS_POP_MAX || slots == 0 || slots > PS_DELAY_SLOTS || (slots & (slots - 1u)) ||
        !mem || ((uintptr_t)mem & 3u) || bytes < PS_POP_BYTES(n, slots))
        return false;
    pop->n = n;
    pop->slots = slots;
    ps_q16_t *w = mem;
    pop->in = w;   w += (uint32_t)slots * n;
    pop->v = w;    w += n;
    pop->u = w;    w += n;
    pop->refr = (uint8_t *)w;
    ps_pop_clear(pop);
    return true;
}

#define IZH_V0 PS_Q16(-65.0)
#define IZH_PEAK PS_Q16(30.0)

PS_COLD void ps_pop_clear(ps_pop_t *pop) {
    if (!pop->n) return;
    for (unsigned i = 0; i < pop->n; i++) {
        pop->refr[i] = 0;
        if (pop->model == PS_MODEL_IZHIKEVICH) { pop->v[i] = IZH_V0; pop->u[i] = ps_q16_mul(pop->mp[1], IZH_V0); }
        else { pop->v[i] = pop->p.v_rest; pop->u[i] = 0; }
    }
    memset(pop->in, 0, (size_t)pop->slots * pop->n * sizeof *pop->in);
}

PS_COLD void ps_pop_set_model(ps_pop_t *pop, uint8_t model, const ps_q16_t params[PS_MODEL_PARAMS]) {
    pop->model = (model == PS_MODEL_IZHIKEVICH || model == PS_MODEL_ALIF || model == PS_MODEL_HOMEO) ? model : PS_MODEL_LIF;
    for (unsigned k = 0; k < PS_MODEL_PARAMS; k++) pop->mp[k] = params[k];
    ps_pop_clear(pop);
}

/* One 0.5 ms half step of the Izhikevich voltage equation. */
static inline ps_q16_t izh_half(ps_q16_t v, ps_q16_t u, ps_q16_t in) {
    ps_q16_t v2 = (ps_q16_t)(((int64_t)v * v) >> 16);                   /* |v| < ~200 mV here: fits */
    int64_t dv = (int64_t)ps_q16_mul(PS_Q16(0.04), v2) + 5 * (int64_t)v + PS_Q16(140.0) - u + in;
    int64_t r = (int64_t)v + dv / 2;
    if (r > PS_Q16(200.0)) r = PS_Q16(200.0);
    if (r < PS_Q16(-200.0)) r = PS_Q16(-200.0);
    return (ps_q16_t)r;
}

static unsigned step_izh(ps_pop_t *pop, ps_q16_t *I, ps_spike_fn emit, void *ctx) {
    ps_q16_t a = pop->mp[0], b = pop->mp[1], c = pop->mp[2], d = pop->mp[3];
    unsigned spikes = 0;
    for (uint16_t i = 0; i < pop->n; i++) {
        ps_q16_t in = I[i], v = pop->v[i], u = pop->u[i];
        I[i] = 0;
        v = izh_half(v, u, in);
        if (v < IZH_PEAK) v = izh_half(v, u, in);
        u += ps_q16_mul(a, ps_q16_mul(b, v) - u);
        if (v >= IZH_PEAK) {
            v = c; u += d;
            spikes++;
            if (emit) emit(ctx, pop->id, i);
        }
        pop->v[i] = v; pop->u[i] = u;
    }
    return spikes;
}

/* LIF whose threshold keeps the neuron's own rate (PS_MODEL_HOMEO): its own loop, so the LIF loop is as it was. */
static unsigned step_homeo(ps_pop_t *pop, ps_q16_t *I, ps_spike_fn emit, void *ctx) {
    const ps_lif_params_t *p = &pop->p;
    const int32_t drift = pop->adapt_off ? 0 : pop->mp[0], up = pop->adapt_off ? 0 : pop->mp[1];
    const int32_t lo = pop->mp[2], hi = pop->mp[3];
    unsigned spikes = 0;
    for (uint16_t i = 0; i < pop->n; i++) {
        ps_q16_t in = I[i];
        I[i] = 0;
        int64_t u = (int64_t)pop->u[i] - drift;             /* Q8.24 */
        if (pop->refr[i]) { pop->refr[i]--; pop->v[i] = p->v_reset; }
        else {
            ps_q16_t v = p->v_rest + ps_q16_mul(pop->v[i] - p->v_rest, p->decay) + in;
            if (u < lo) u = lo;                             /* the threshold in force this step */
            if (v >= p->v_th + (ps_q16_t)(u >> 8)) {
                v = p->v_reset;
                pop->refr[i] = p->refrac;
                u += up;
                spikes++;
                if (emit) emit(ctx, pop->id, i);
            }
            pop->v[i] = v;
        }
        pop->u[i] = (ps_q16_t)(u < lo ? lo : u > hi ? hi : u);
    }
    return spikes;
}

#if defined(__SSE4_1__) && !defined(PS_LIF_SCALAR)
#include <smmintrin.h>
/* The plain LIF step for neurons [0, n & ~3), four at a time: the same arithmetic as the loop in
 * ps_pop_step (32-bit sums that wrap, the product's bits 16..47), the same state after, and the
 * spikes emitted in neuron order. Returns how many neurons it stepped; *spikes counts theirs. */
static uint32_t step_lif4(ps_pop_t *pop, ps_q16_t *I, ps_spike_fn emit, void *ctx, unsigned *spikes) {
    const ps_lif_params_t *p = &pop->p;
    const __m128i vrest = _mm_set1_epi32(p->v_rest), vreset = _mm_set1_epi32(p->v_reset), vth = _mm_set1_epi32(p->v_th);
    const __m128i decay = _mm_set1_epi32(p->decay), refrac = _mm_set1_epi32(p->refrac);
    const __m128i zero = _mm_setzero_si128(), ones = _mm_set1_epi32(-1);
    const __m128i pack = _mm_setr_epi8(0, 4, 8, 12, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1);
    const uint32_t n4 = pop->n & ~3u;
    unsigned fired = 0;
    for (uint32_t i = 0; i < n4; i += 4u) {
        const __m128i in = _mm_loadu_si128((const __m128i *)(const void *)(I + i));
        _mm_storeu_si128((__m128i *)(void *)(I + i), zero);            /* consumed */
        uint32_t r4;
        __builtin_memcpy(&r4, pop->refr + i, 4);
        const __m128i rb = _mm_cvtepu8_epi32(_mm_cvtsi32_si128((int)r4));
        const __m128i held = _mm_cmpgt_epi32(rb, zero);                /* refractory: v = v_reset, one step fewer */
        const __m128i a = _mm_sub_epi32(_mm_loadu_si128((const __m128i *)(const void *)(pop->v + i)), vrest);
        const __m128i pe = _mm_mul_epi32(a, decay), po = _mm_mul_epi32(_mm_srli_epi64(a, 32), decay);
        const __m128i m = _mm_blend_epi16(_mm_srli_epi64(pe, 16), _mm_slli_epi64(po, 16), 0xCC);   /* (a * decay) >> 16 */
        __m128i v = _mm_add_epi32(_mm_add_epi32(vrest, m), in);
        const __m128i fire = _mm_andnot_si128(_mm_or_si128(held, _mm_cmpgt_epi32(vth, v)), ones); /* not held, v >= v_th */
        v = _mm_blendv_epi8(v, vreset, _mm_or_si128(held, fire));
        _mm_storeu_si128((__m128i *)(void *)(pop->v + i), v);
        const __m128i rn = _mm_or_si128(_mm_and_si128(held, _mm_add_epi32(rb, ones)), _mm_and_si128(fire, refrac));
        r4 = (uint32_t)_mm_cvtsi128_si32(_mm_shuffle_epi8(rn, pack));
        __builtin_memcpy(pop->refr + i, &r4, 4);
        unsigned f = (unsigned)_mm_movemask_ps(_mm_castsi128_ps(fire));
        while (f) {
            const unsigned k = (unsigned)__builtin_ctz(f);
            f &= f - 1u;
            fired++;
            if (emit) emit(ctx, pop->id, (uint16_t)(i + k));
        }
    }
    *spikes += fired;
    return n4;
}
#endif

/* A population that takes resets (lif.h), before its step: a neuron the step's input empties is marked as one in its
 * last refractory step, which takes v_reset, drops the step's input and does not fire. (Apart from ps_pop_step, so
 * that the step of a population that takes none is compiled as it was: inside it this cost every neuron of every
 * population about a cycle on the tile.) */
static __attribute__((noinline)) void mark_resets(ps_pop_t *pop, const ps_q16_t *I) {
    for (uint32_t i = 0; i < pop->n; i++)
        if (I[i] <= PS_RESET_AT && !pop->refr[i]) pop->refr[i] = 1;
}

void ps_pop_input(ps_pop_t *pop, uint32_t now, uint16_t neuron, ps_q16_t w, uint16_t delay) {
    if (neuron >= pop->n) return;
    if (delay >= pop->slots) delay = (uint16_t)(pop->slots - 1u);
    ps_q16_t *slot = &ps_pop_row(pop, now + delay)[neuron];
    ps_q16_t r;                                           /* saturate rather than wrap */
    if (__builtin_add_overflow(*slot, w, &r)) r = (w > 0) ? INT32_MAX : INT32_MIN;
    *slot = r;
}

unsigned ps_pop_step(ps_pop_t *pop, uint32_t t, ps_spike_fn emit, void *ctx) {
    if (!pop->n) return 0;
    ps_q16_t *I = ps_pop_row(pop, t);
    const ps_lif_params_t *p = &pop->p;
    unsigned spikes = 0;
    if (pop->model == PS_MODEL_IZHIKEVICH) {
        spikes = step_izh(pop, I, emit, ctx);
        pop->spikes += spikes;
        return spikes;
    }
    if (pop->resets) mark_resets(pop, I);
    if (pop->model == PS_MODEL_HOMEO) {
        spikes = step_homeo(pop, I, emit, ctx);
        pop->spikes += spikes;
        return spikes;
    }
    const bool alif = pop->model == PS_MODEL_ALIF, adapt = alif && !pop->adapt_off;
    uint32_t i0 = 0;
#if defined(__SSE4_1__) && !defined(PS_LIF_SCALAR)
    if (!alif) i0 = step_lif4(pop, I, emit, ctx, &spikes);
#endif
    for (uint32_t i = i0; i < pop->n; i++) {
        ps_q16_t in = I[i];
        I[i] = 0;                                         /* consumed: the slot is reused `slots` steps on */
        if (adapt) pop->u[i] = ps_q16_mul(pop->u[i], pop->mp[0]);
        if (pop->refr[i]) { pop->refr[i]--; pop->v[i] = p->v_reset; continue; }
        ps_q16_t v = p->v_rest + ps_q16_mul(pop->v[i] - p->v_rest, p->decay) + in;
        if (v >= p->v_th + (alif ? pop->u[i] : 0)) {
            v = p->v_reset;
            pop->refr[i] = p->refrac;
            if (adapt) pop->u[i] += pop->mp[1];
            spikes++;
            if (emit) emit(ctx, pop->id, (uint16_t)i);
        }
        pop->v[i] = v;
    }
    pop->spikes += spikes;
    return spikes;
}
