/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include <string.h>
#include "picospinn/trials.h"
#include "picospinn/net.h"          /* ps_hash3 */

void ps_trials_init(ps_trials_t *t, const uint32_t *env, uint32_t salt) {
    memset(t, 0, sizeof *t);
    t->lat_out = (uint8_t)((env[1] >> 16) & 0xFFu);
    t->window = env[1] >> 24;
    t->one_arm = env[2] == env[3];
    t->period = env[4] & 0xFFFFu;
    t->offset = env[4] >> 16;
    t->p_a = (uint8_t)(env[5] & 0xFFu);
    t->p_b = (uint8_t)((env[5] >> 8) & 0xFFu);
    t->reward = (int32_t)(int8_t)((env[5] >> 16) & 0xFFu) * 4096;       /* 1/16 -> Q16.16 */
    t->miss = (int32_t)(int8_t)(env[5] >> 24) * 4096;
    t->seed = ps_hash32(env[6] ^ salt);
    if (!t->period) t->period = 1;
}

bool ps_trials_cue(const ps_trials_t *t, uint32_t T) {
    return T >= t->offset && (T - t->offset) % t->period == 0;
}

bool ps_trials_outputs(ps_trials_t *t, uint32_t r, uint32_t a, uint32_t b, ps_trial_t *out) {
    if (ps_trials_cue(t, r)) {                         /* a new trial opens with its cue */
        t->open = true;
        t->cue = r;
        t->choice = 0;
        t->trial = (r - t->offset) / t->period;
    }
    if (!t->open) return false;
    if (t->one_arm) b = 0;
    if (!t->choice && a != b) t->choice = a > b ? 1 : 2;
    if (r - t->cue < t->window) return false;
    t->open = false;
    int32_t value = 0;
    if (t->choice) {
        uint8_t p = t->choice == 1 ? t->p_a : t->p_b;
        value = ps_hash3(t->seed, t->trial, t->choice) % 255u < p ? t->reward : t->miss;
    }
    *out = (ps_trial_t){ t->trial, t->cue, r + t->lat_out + PS_TRIALS_REWARD_AFTER, value, t->choice };
    return true;
}
