/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* The large profile's projections that learn past the tile's size (picospinn/profile.h): an eligibility
 * waiting for a reward on a projection that works a column at once (normalise: the eager path) is
 * forgotten in time however many synapses it has, so its 16-bit step is never mistaken for a recent one. */
#include "check.h"
#include <stdlib.h>
#include "picospinn/plast.h"

int main(void) {
    enum { SRC = 200, TGT = 100, SLOTS = 4 };                    /* 20,000 synapses: more than PS_PLAST_FORGET_SPAN */
    CHECK(PS_PLAST_EAGER_MAX_SYN >= SRC * TGT);
    static ps_pop_t pop;
    const ps_lif_params_t lif = { 0, 0, PS_Q16(1.0), PS_Q16(0.9), 2 };
    uint32_t pbytes = PS_POP_BYTES(TGT, SLOTS), bytes = PS_PLAST_BYTES_R(SRC, TGT, SLOTS, true, true);
    void *pm = calloc(1, pbytes), *mem = calloc(1, bytes);
    CHECK(ps_pop_init(&pop, 1, TGT, &lif, SLOTS, pm, pbytes));
    ps_plast_t pl;
    CHECK(ps_plast_init_reward(&pl, SRC, TGT, SLOTS, true, mem, bytes));
    pl.a_plus = pl.a_minus = 100;
    pl.d_e = 65209;
    pl.norm_total = 4u * PS_PLAST_G1; pl.norm_every = TGT;       /* (as an experiment with normalise sets it) */
    ps_plast_prepare(&pl);
    CHECK(!pl.lazy);
    for (uint32_t k = 0; k < pl.nsyn; k++) { pl.e[k] = 1000; pl.te[k] = 0; }   /* every one set at learning step 0 */
    /* past 65,536 steps: each must have been forgotten, before its age came round to look young again */
    uint32_t t = 0;
    for (; t < 70000; t++) ps_plast_step(&pl, &pop, 0, t, t);
    uint32_t left = 0;
    for (uint32_t k = 0; k < pl.nsyn; k++) left += pl.e[k] != 0;
    CHECK_EQ(left, 0);
    /* so a reward now moves nothing */
    uint16_t before = ps_plast_get(&pl, 7000 / TGT, 7000 % TGT);
    ps_plast_add_reward(&pl, PS_Q16(1.0));
    ps_plast_step(&pl, &pop, 0, t, t);
    CHECK_EQ(ps_plast_get(&pl, 7000 / TGT, 7000 % TGT), before);
    free(pm); free(mem);
    return CHECK_DONE();
}
