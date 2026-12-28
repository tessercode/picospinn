/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Known boards (docs/05-board-inventory.md): RP2350 unique ID -> torus slot.
 * The node firmware uses this when neither the tile controller nor the carrier's
 * straps say where it is, to pick the root (slot (0,0)) and to check the
 * coordinate it discovers. A board not listed here still works; it just
 * cannot be the root and has nothing to check against.
 */
#ifndef PICOSPINN_INVENTORY_H
#define PICOSPINN_INVENTORY_H
#include <stdint.h>

/* psram: the board has the 8 MB PSRAM chip (docs/17). Its chip-select is the SY strap's pin, so
 * such a board never reads SY; one that finds no chip at start-up says so. */
typedef struct { const char *serial; uint8_t x, y, psram; } ps_inventory_entry_t;

static const ps_inventory_entry_t PS_INVENTORY[] = {
    { "21565194F9FE15E1", 0, 0, 1 },
    { "6C0DDE1E7354E500", 1, 0, 1 },  /* side channel clean to 8.5 Mbaud, not 9.375 (docs/05) */
    { "DD9423CCF3AF62A9", 0, 1, 1 },
    { "CBEFF50AF4930B7C", 1, 1, 1 },
};
#define PS_INVENTORY_DIM_W 2
#define PS_INVENTORY_DIM_H 2
#endif
