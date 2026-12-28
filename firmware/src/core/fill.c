/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "picospinn/cold.h"
#include <string.h>
#include "picospinn/fill.h"

PS_COLD void ps_fill_init(ps_fill_t *f, uint32_t *buf, uint32_t cap, uint8_t *maps) {
    memset(f, 0, sizeof *f);
    f->buf = buf;
    f->cap = cap < PS_FILL_MAX_WORDS ? cap : PS_FILL_MAX_WORDS;
    f->have_map = maps;
    f->fwd_map = maps + (f->cap + 7u) / 8u;
    memset(maps, 0, PS_FILL_MAP_BYTES(f->cap));
    f->status = PS_EXP_ERR_SHORT;
}

static void restart(ps_fill_t *f, uint8_t session, uint8_t pass) {
    memset(f->have_map, 0, (f->cap + 7u) / 8u);
    memset(f->fwd_map, 0, (f->cap + 7u) / 8u);
    f->session = session; f->pass = pass; f->active = true;
    f->have = f->need = 0; f->complete = false; f->status = PS_EXP_ERR_SHORT;
    f->sessions++;
}

static bool bit(const uint8_t *m, uint32_t i) { return (m[i >> 3] >> (i & 7u)) & 1u; }
static void set(uint8_t *m, uint32_t i) { m[i >> 3] = (uint8_t)(m[i >> 3] | (1u << (i & 7u))); }

unsigned ps_fill_word(ps_fill_t *f, uint8_t session, uint8_t pass, uint16_t index, uint32_t word) {
    unsigned r = 0;
    session &= 0xFu;
    if (!f->active || session != f->session) restart(f, session, pass);
    else if (pass != f->pass && (uint8_t)(pass - f->pass) < 128u) {      /* a newer pass */
        f->pass = pass;
        memset(f->fwd_map, 0, (f->cap + 7u) / 8u);
        r |= PS_FILL_NEW_PASS;
    }
    /* beyond what this node holds: counted, and not passed on (with no map to say it was, it could
     * go round between two such nodes for ever); the blob fails here when its length arrives */
    if (index >= f->cap) { f->out_of_range++; return r; }
    if (pass == f->pass && !bit(f->fwd_map, index)) { set(f->fwd_map, index); r |= PS_FILL_FORWARD; }
    if (bit(f->have_map, index)) {
        if (f->buf[index] == word) { f->dup++; return r; }
        /* same session number, different content: a stale blob (the root restarted
         * its session count). Start this session again from this word. */
        restart(f, session, pass);
        r = PS_FILL_FORWARD | PS_FILL_NEW_PASS;
        set(f->fwd_map, index);
    }
    set(f->have_map, index);
    f->buf[index] = word;
    f->have++;
    if (index == 1) {
        if (word >= PS_EXP_HDR_WORDS && word <= f->cap) f->need = word;
        else if (f->status == PS_EXP_ERR_SHORT) {           /* longer than this node holds, or nonsense: */
            f->need = 0; f->status = PS_EXP_ERR_LENGTH;      /* said once, and never complete */
            return r | PS_FILL_FAILED;
        }
    }
    if (f->need && f->have >= f->need && !f->complete && f->status == PS_EXP_ERR_SHORT) {
        bool all = true;
        for (uint32_t i = 0; i < f->need && all; i++) all = bit(f->have_map, i);
        if (all) {
            f->status = ps_exp_check(f->buf, f->need);
            f->complete = (f->status == PS_EXP_OK);
            r |= f->complete ? PS_FILL_COMPLETED : PS_FILL_FAILED;
        }
    }
    return r;
}

PS_COLD ps_exp_status_t ps_fill_install(ps_fill_t *f, uint8_t session, const uint32_t *w, uint32_t nwords) {
    restart(f, session & 0xFu, 0);
    for (uint32_t i = 0; i < nwords && i < f->cap; i++) ps_fill_word(f, session, 0, (uint16_t)i, w[i]);
    if (nwords > f->cap) return PS_EXP_ERR_LENGTH;
    return f->complete ? PS_EXP_OK : (f->need ? f->status : PS_EXP_ERR_SHORT);
}

bool ps_timesync_sample(ps_timesync_t *ts, uint32_t T, uint32_t local_tick, uint32_t us_since_edge) {
    ts->samples++;
    if (us_since_edge > PS_TS_WINDOW_US) { ts->have_candidate = false; ts->streak = 0; return false; }
    uint32_t off = T - local_tick;
    if (ts->aligned && off == ts->offset) {           /* confirms what we have */
        ts->have_candidate = false; ts->streak = 0; ts->used++;
        return true;
    }
    if (ts->have_candidate && ts->candidate == off) ts->streak++;
    else { ts->candidate = off; ts->have_candidate = true; ts->streak = 1; }
    unsigned need = (!ts->aligned || ts->trouble) ? 2u : PS_TS_CONFIRM;
    if (ts->streak < need) { if (ts->aligned) ts->rejected++; return false; }
    if (ts->aligned) ts->changes++;
    ts->offset = off; ts->aligned = true; ts->used++;
    ts->trouble = false; ts->have_candidate = false; ts->streak = 0;
    return true;
}
