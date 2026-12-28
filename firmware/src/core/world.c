/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include <stdio.h>
#include <string.h>
#include "picospinn/world.h"
#include "picospinn/keys.h"
#include "picospinn/net.h"          /* ps_hash32 */
#include "picospinn/wscript.h"

const char *ps_world_name(uint8_t type) {
    switch (type) {
    case PS_WORLD_CARTPOLE: return "cart-pole";
    case PS_WORLD_TRIALS:   return "trials";
    case PS_WORLD_ARENA:    return "arena";
    case PS_WORLD_PADDLE:   return "paddle";
    case PS_WORLD_PATTERNS: return "patterns";
    case PS_WORLD_SCRIPT:   return "script";
    case PS_WORLD_LIVE:     return "live";
    default: return 0;
    }
}

const char *ps_world_tag(uint8_t type) {
    return type == PS_WORLD_TRIALS ? "tr" : type == PS_WORLD_CARTPOLE ? "cp" : "wd";
}

static void snap(ps_world_t *w, uint32_t T, bool dark) {
    ps_world_snap_t *h = &w->hist[T % PS_WORLD_HIST];
    memcpy(h->s, w->st, sizeof h->s);
    h->dark = dark;
}

/* The cart-pole's state is the first four numbers of the world's. */
static void cp_begin(ps_world_t *w, uint32_t seed) {
    ps_cp_state_t s;
    ps_cp_init(&s, seed);
    memcpy(w->st, s.v, sizeof s.v);
    ps_cp_decoder_init(&w->dec, w->dec.shift);
}

/* which side should be doing more, -1 .. 1 (Q16.16): for the cart-pole, the way the pole leans,
 * as a share of the lean it falls at */
static int32_t lean(const ps_world_t *w) {
    if (w->type != PS_WORLD_CARTPOLE) return ps_kind_lean(w);
    /* the pole's lean, and as much of its speed and of the cart's place and speed as the record
     * asks for (w->p[3]: three signed bytes, in 1/16), each as a share of its range */
    int64_t v = 0;
    for (int k = 0; k < 4; k++) {
        int64_t c = k == 0 ? 16 : (int8_t)((w->p[3] >> (8 * (k - 1))) & 0xFFu);
        v += c * (((int64_t)w->st[k] << 16) / ps_cp_range[k]) / 16;
    }
    return (int32_t)(v > 65536 ? 65536 : v < -65536 ? -65536 : v);
}

static void begin(ps_world_t *w, int how) {
    if (w->type == PS_WORLD_CARTPOLE) cp_begin(w, w->episode ? ps_hash3(w->seed, w->episode, 0xE915u) : w->seed);
    else ps_kind_begin(w, how);
}

bool ps_world_init(ps_world_t *w, const uint32_t *blob) {
    memset(w, 0, sizeof *w);
    w->blob = blob;
    uint32_t salt = ps_exp_salt(blob), nbody = 0;  /* (the experiment's id, unless a SALT record says otherwise) */
    const uint32_t *b = ps_exp_world(blob, &nbody);
    if (b) {                                            /* a WORLD record: episodes, any number of outputs */
        w->type = (uint8_t)(b[0] & 0xFFu);
        w->nout = (uint8_t)((b[0] >> 8) & 0xFFu);
        w->lat_in = (uint8_t)((b[0] >> 16) & 0xFFu);
        w->lat_out = (uint8_t)(b[0] >> 24);
        w->seed = b[1];
        w->enc_seed = ps_hash32(b[1] ^ salt);
        w->episodes = true;
        w->pause = b[2] & 0xFFFFu;
        w->good = (int32_t)(int8_t)((b[2] >> 16) & 0xFFu) * 4096;       /* 1/16 -> Q16.16 */
        w->bad = (int32_t)(int8_t)(b[2] >> 24) * 4096;
        w->cap = b[3];
        w->side_every = b[4] & 0xFFFFu;
        w->side_gain = (int32_t)(int16_t)(b[4] >> 16) * 256;            /* 1/256 -> Q16.16 */
        for (unsigned k = 0; k < w->nout; k++) w->out[k] = b[PS_EXP_WORLD_HDR + k] & 0xFFFFFFu;
        const uint32_t *p = b + PS_EXP_WORLD_HDR + w->nout;
        uint32_t np = nbody - PS_EXP_WORLD_HDR - w->nout;
        for (unsigned k = 0; k < 8 && k < np; k++) w->p[k] = p[k];
        if (w->type == PS_WORLD_CARTPOLE) {             /* scheme | filter << 8 ; rate ; fmax ; what the sides' reward follows */
            w->scheme = (uint8_t)(w->p[0] & 0xFFu); w->dec.shift = (uint8_t)((w->p[0] >> 8) & 0xFFu);
            w->rate = w->p[1]; w->fmax = (int32_t)w->p[2];
        } else if (w->type == PS_WORLD_SCRIPT) {        /* its programs: found (and checked) in the experiment */
            ps_wscript_t s;
            if (!ps_wscript_find(blob, p, np, w->nout, &s)) return false;
            w->p[3] = s.first ? (uint32_t)(s.first - blob) : 0u;     /* (no code at all: nowhere) */
        } else if (w->type != PS_WORLD_ARENA && w->type != PS_WORLD_PADDLE && w->type != PS_WORLD_PATTERNS && w->type != PS_WORLD_LIVE) return false;
    } else if ((b = ps_exp_env(blob))) {                /* an ENV record: as it always was */
        w->type = (uint8_t)(b[0] >> 24);
        w->nout = 2; w->out[0] = b[2] & 0xFFFFFFu; w->out[1] = b[3] & 0xFFFFFFu;
        w->seed = b[6];
        w->enc_seed = ps_hash32(b[6] ^ salt);
        if (w->type == PS_WORLD_CARTPOLE) {
            w->scheme = (uint8_t)(b[1] & 0xFFu);
            w->lat_in = (uint8_t)((b[1] >> 8) & 0xFFu);
            w->lat_out = (uint8_t)((b[1] >> 16) & 0xFFu);
            w->dec.shift = (uint8_t)(b[1] >> 24);
            w->rate = b[4]; w->fmax = (int32_t)b[5];
        } else if (w->type == PS_WORLD_TRIALS) {
            ps_trials_init(&w->tr, b, salt);
            w->lat_out = w->tr.lat_out;
            if (w->tr.one_arm) w->nout = 1;
            w->lat_in = PS_WORLD_LAT_IN_MIN;
            return true;
        } else return false;
    } else return false;
    if (w->lat_in < PS_WORLD_LAT_IN_MIN) w->lat_in = PS_WORLD_LAT_IN_MIN;
    if (w->lat_in >= PS_WORLD_HIST) w->lat_in = PS_WORLD_HIST - 1u;
    begin(w, 0);
    for (uint32_t k = 0; k < PS_WORLD_HIST; k++) snap(w, k, false);     /* step 0's inputs show the starting state */
    return true;
}

bool ps_world_fires(ps_world_t *w, uint32_t T, const ps_ext_pop_t *x, uint8_t i) {
    if (w->type == PS_WORLD_LIVE) return false;         /* its inputs are the NIB's events (env.c), not the world's */
    if (w->type == PS_WORLD_TRIALS)                     /* the cue: every neuron of the populations on channel 0 */
        return x->channel == 0 && ps_trials_cue(&w->tr, T);
    const ps_world_snap_t *seen = &w->hist[(T >= w->lat_in ? T - w->lat_in : 0u) % PS_WORLD_HIST];
    if (seen->dark) return false;
    uint32_t p;
    if (w->type == PS_WORLD_CARTPOLE) {
        ps_cp_state_t s;
        memcpy(s.v, seen->s, sizeof s.v);
        /* channels 8..11: one population for a variable, its first half firing for the positive
         * part and its second half for the negative (the signed scheme, in half the populations) */
        if (x->channel >= 8 && x->channel < 12) p = ps_cp_rate(&s, PS_CP_SIGNED, (uint8_t)(2u * (x->channel - 8u) + (i >= ps_ext_n8(x) / 2u)), i, ps_ext_n8(x), w->rate);
        else p = ps_cp_rate(&s, w->scheme, x->channel, i, ps_ext_n8(x), w->rate);
    } else p = ps_kind_rate(w, seen, T, x, i);
    return p && ps_cp_fires(w->enc_seed, ps_mc_key(x->at.x, x->at.y, 1, x->pop, i), T, p);
}

/* one step of the cart-pole; how the episode ended, or 0 */
static int cp_step(ps_world_t *w, uint32_t T, bool have, const uint32_t *counts, ps_world_said_t *said) {
    ps_cp_state_t s;
    memcpy(s.v, w->st, sizeof s.v);
    if (have) ps_cp_decode(&w->dec, counts[0], counts[1]);
    int32_t f = ps_cp_force(&w->dec, w->fmax);
    said->has_row = true;
    said->row = (ps_world_row_t){ PS_WORLD_CARTPOLE, T, { s.v[PS_CP_X], s.v[PS_CP_XD], s.v[PS_CP_TH], s.v[PS_CP_THD], f, 0, 0 } };
    ps_cp_step(&s, f);
    memcpy(w->st, s.v, sizeof s.v);
    return ps_cp_failed(&s) ? PS_EP_BAD : 0;
}

void ps_world_step(ps_world_t *w, uint32_t T, const uint32_t *counts, ps_world_said_t *said) {
    memset(said, 0, sizeof *said);
    bool have = T >= w->lat_out;
    w->steps = T + 1u;
    if (w->type == PS_WORLD_TRIALS) {
        /* the outputs of step T - lat_out may decide a trial; its reward is for a step the nodes
         * can still be told of */
        ps_trial_t done;
        if (have && ps_trials_outputs(&w->tr, T - w->lat_out, counts[0], w->tr.one_arm ? 0 : counts[1], &done)) {
            said->has_row = true;
            said->row = (ps_world_row_t){ PS_WORLD_TRIALS, done.step, { (int32_t)done.trial, (int32_t)done.cue, done.choice, done.value, 0, 0, 0 } };
            if (done.value) { said->has_reward = true; said->reward_step = done.step; said->reward_value = done.value; }
        }
        return;
    }
    if (T < w->rest_until) {                            /* between episodes: nothing to see, nothing done */
        if (T + 1u == w->rest_until) { w->ep_start = T + 1u; snap(w, T + 1u, false); }
        else snap(w, T + 1u, true);
        return;
    }
    snap(w, T, false);
    int how = w->type == PS_WORLD_CARTPOLE ? cp_step(w, T, have, counts, said) : ps_kind_step(w, T, have, counts, said);
    snap(w, T + 1u, false);
    if (!w->episodes) {                                 /* an ENV record: a failure is the end */
        if (how == PS_EP_BAD) w->failed = said->ended = true;
        return;
    }
    if (!how && w->cap && T + 1u - w->ep_start >= w->cap) how = w->type == PS_WORLD_CARTPOLE ? PS_EP_GOOD : PS_EP_TIME;
    if (!how) {
        if (w->side_every && w->nout >= 2 && (T + 1u - w->ep_start) % w->side_every == 0) {     /* which side should do more? */
            int32_t value = (int32_t)(((int64_t)lean(w) * w->side_gain) >> 16);
            if (value) { said->has_side = true; said->side_step = T + PS_WORLD_REWARD_AFTER; said->side_value[0] = -value; said->side_value[1] = value; }
        }
        return;
    }
    int32_t value = how == PS_EP_GOOD ? w->good : how == PS_EP_BAD ? w->bad : 0;
    if (how == PS_EP_GOOD) w->n_good++; else if (how == PS_EP_BAD) w->n_bad++;
    said->has_episode = true;
    said->episode = (ps_world_row_t){ PS_WORLD_EPISODE, T, { (int32_t)w->episode, (int32_t)(T + 1u - w->ep_start), how, value, 0, 0, 0 } };
    if (value) { said->has_reward = true; said->reward_step = T + PS_WORLD_REWARD_AFTER; said->reward_value = value; }
    /* the next one: its state is ready now, and is shown from the step it begins at */
    w->episode++;
    begin(w, how);
    w->rest_until = T + 1u + w->pause;
    w->ep_start = w->rest_until;
    snap(w, T + 1u, w->pause != 0);
}

int ps_world_print(const ps_world_row_t *r, char *buf, size_t n) {
    switch (r->type) {
    case PS_WORLD_TRIALS:
        return snprintf(buf, n, "@tr %lu %lu %c %ld %lu", (unsigned long)r->v[0], (unsigned long)r->v[1],
                        r->v[2] == 1 ? 'A' : r->v[2] == 2 ? 'B' : '-', (long)r->v[3], (unsigned long)r->step);
    case PS_WORLD_CARTPOLE:
        return snprintf(buf, n, "@cp %lu %ld %ld %ld %ld %ld", (unsigned long)r->step, (long)r->v[0], (long)r->v[1], (long)r->v[2], (long)r->v[3], (long)r->v[4]);
    case PS_WORLD_EPISODE:
        return snprintf(buf, n, "@ep %ld %ld %ld %ld %lu", (long)r->v[0], (long)r->v[1], (long)r->v[2], (long)r->v[3], (unsigned long)r->step);
    default:
        return snprintf(buf, n, "@wd %lu %u %ld %ld %ld %ld %ld %ld %ld", (unsigned long)r->step, r->type, (long)r->v[0], (long)r->v[1], (long)r->v[2],
                        (long)r->v[3], (long)r->v[4], (long)r->v[5], (long)r->v[6]);
    }
}

bool ps_world_parse(const char *line, ps_world_row_t *r) {
    unsigned a, b, step, type; long v[7]; char choice;
    memset(r, 0, sizeof *r);
    if (sscanf(line, "@tr %u %u %c %ld %u", &a, &b, &choice, &v[0], &step) == 5) {
        *r = (ps_world_row_t){ PS_WORLD_TRIALS, step, { (int32_t)a, (int32_t)b, choice == 'A' ? 1 : choice == 'B' ? 2 : 0, (int32_t)v[0], 0, 0, 0 } };
        return true;
    }
    if (sscanf(line, "@cp %u %ld %ld %ld %ld %ld", &step, &v[0], &v[1], &v[2], &v[3], &v[4]) == 6) {
        *r = (ps_world_row_t){ PS_WORLD_CARTPOLE, step, { (int32_t)v[0], (int32_t)v[1], (int32_t)v[2], (int32_t)v[3], (int32_t)v[4], 0, 0 } };
        return true;
    }
    if (sscanf(line, "@ep %ld %ld %ld %ld %u", &v[0], &v[1], &v[2], &v[3], &step) == 5) {
        *r = (ps_world_row_t){ PS_WORLD_EPISODE, step, { (int32_t)v[0], (int32_t)v[1], (int32_t)v[2], (int32_t)v[3], 0, 0, 0 } };
        return true;
    }
    if (sscanf(line, "@wd %u %u %ld %ld %ld %ld %ld %ld %ld", &step, &type, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6]) == 9) {
        r->type = (uint8_t)type; r->step = step;
        for (int k = 0; k < 7; k++) r->v[k] = (int32_t)v[k];
        return true;
    }
    return false;
}
