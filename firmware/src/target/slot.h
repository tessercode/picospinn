/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Where is this node? In a carrier tile the tile controller says: each node has its own side
 * channel, and the wiring fixes which channel reaches which socket (docs/17, step 1d). Without
 * an answer from a controller, two slot straps on the carrier say so: SX and SY, each 4.7 kOhm
 * to the node's own 3V (1) or to GND (0). On Phase 1 wiring the pins float, and on a board with
 * PSRAM SY is the chip's select; then the serial-number inventory (boards/inventory.h) is used.
 */
#ifndef PICOSPINN_SLOT_H
#define PICOSPINN_SLOT_H
#include <stdbool.h>

typedef enum { PS_SLOT_NONE, PS_SLOT_STRAPS, PS_SLOT_INVENTORY, PS_SLOT_SOLO, PS_SLOT_CONTROLLER } ps_slot_source_t;

typedef struct {
    int x, y;                 /* -1 if unknown */
    ps_slot_source_t source;
    int strap_x, strap_y;     /* each strap: 0, 1, or -1 when the pin floats */
    int inv_x, inv_y;         /* inventory entry for this serial, or -1 */
    bool inv_psram;           /* the inventory lists this board with PSRAM */
    bool psram;               /* the firmware looked for the chip and found it (ps_slot_psram_probed) */
    bool psram_probed;        /* the firmware looked for the chip at all (only picospinn_exp does) */
} ps_slot_t;

/* What the firmware's search for PSRAM found (exp_main.c, after ps_psram_init): call before
 * ps_slot_find. A chip found means its select is the SY strap's pin, so ps_slot_find leaves that
 * pin alone and takes the slot from the controller, else the inventory. Firmware that never looks
 * (node, router, neuro) does not call it, and so never reports a PSRAM fault. */
void ps_slot_psram_probed(bool found);
/* the same as ps_slot_psram_probed(true) */
void ps_slot_has_psram(void);

/* The tile controller's answer (exp_main.c asks it over the side channel): call before
 * ps_slot_find, which then takes this slot over the straps and the inventory. */
void ps_slot_from_controller(int x, int y);

/* Reads the straps and looks up the inventory. The controller's slot wins, then a strapped
 * slot; with neither (or only one strap, a fault) the inventory is used. SY is not read on a
 * board with PSRAM: found, built for (-DPICOSPINN_PSRAM=ON), or listed so in the inventory. */
ps_slot_t ps_slot_find(const char *serial);

/* "controller", "straps", "inventory", "solo" or "unknown" */
const char *ps_slot_source_name(ps_slot_source_t s);

/* The board should have PSRAM (built for it, or listed so in the inventory), the firmware looked,
 * and no chip answered. */
bool ps_slot_psram_fault(const ps_slot_t *s);

/* One line for the console: where the slot came from, and any disagreement. */
void ps_slot_print(const ps_slot_t *s);
#endif
