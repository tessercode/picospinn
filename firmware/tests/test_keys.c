/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "check.h"
#include "picospinn/keys.h"

int main(void) {
    for (int i = 0; i < 5000; i++) {
        uint8_t x = rnd() & 63, y = rnd() & 63, core = rnd() & 1, pop = rnd() & 15;
        uint16_t nrn = rnd() & 0x7FFF;
        uint32_t k = ps_mc_key(x, y, core, pop, nrn);
        CHECK_EQ(ps_key_x(k), x); CHECK_EQ(ps_key_y(k), y);
        CHECK_EQ(ps_mc_core(k), core); CHECK_EQ(ps_mc_pop(k), pop); CHECK_EQ(ps_mc_neuron(k), nrn);
        uint8_t port = rnd() & 15; uint16_t arg = rnd() & 0xFFFF;
        uint32_t q = ps_p2p_key(x, y, port, arg);
        CHECK_EQ(ps_key_x(q), x); CHECK_EQ(ps_key_y(q), y);
        CHECK_EQ(ps_p2p_port(q), port); CHECK_EQ(ps_p2p_arg(q), arg);
    }
    /* fields tile the word exactly */
    CHECK_EQ(ps_mc_key(63, 63, 1, 15, 0x7FFF), 0xFFFFFFFFu);
    CHECK_EQ(ps_p2p_key(63, 63, 15, 0xFFFF), 0xFFFFFFFFu);
    CHECK_EQ(ps_key_coord(63, 63), PS_KEY_COORD_MASK);

    /* derived masks */
    uint32_t pop_mask = ps_key_coord(63, 63) | (1u << PS_MC_CORE_SHIFT) | (PS_MC_POP_MASK << PS_MC_POP_SHIFT);
    CHECK_EQ(PS_MC_POP_KEYMASK, pop_mask);
    uint32_t tile_mask = ps_key_coord(62, 62);           /* x, y without the slot LSBs */
    CHECK_EQ(PS_MC_TILE_KEYMASK, tile_mask);

    /* one tile entry matches all four slots of that tile and nothing else */
    uint32_t entry = ps_mc_key(4, 6, 0, 0, 0) & PS_MC_TILE_KEYMASK;   /* tile (2,3) */
    for (uint8_t x = 0; x < 16; x++) for (uint8_t y = 0; y < 16; y++) {
        uint32_t k = ps_mc_key(x, y, rnd() & 1, rnd() & 15, rnd() & 0x7FFF);
        int in_tile = (ps_tile_of(x) == 2 && ps_tile_of(y) == 3);
        CHECK_EQ(((k ^ entry) & PS_MC_TILE_KEYMASK) == 0, in_tile);
    }
    CHECK_EQ(ps_tile_of(5), 2); CHECK_EQ(ps_slot_of(5), 1);
    return CHECK_DONE();
}
