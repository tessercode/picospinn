/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Slot straps and the inventory: see slot.h. */
#include "slot.h"
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include PICOSPINN_BOARD_HEADER
#include "../../boards/inventory.h"

/* A 4.7 kOhm strap overrides the ~50 kOhm internal pulls, so a strapped pin reads
 * the same with either pull; a floating pin follows the pull. */
static int read_strap(unsigned pin) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_up(pin);
    busy_wait_us(200);
    bool up = gpio_get(pin);
    gpio_pull_down(pin);
    busy_wait_us(200);
    bool down = gpio_get(pin);
    gpio_disable_pulls(pin);
    return up == down ? (int)up : -1;
}

/* GPIO 8 is the PSRAM chip-select on a node that has the chip: then SY is never read. The build
 * says so (-DPICOSPINN_PSRAM=ON), the firmware found the chip (ps_slot_has_psram), or the
 * inventory lists the board with it: a chip that does not answer must not be read as a strap. */
#ifdef PICOSPINN_PSRAM
static const bool built_psram = true;
#else
static const bool built_psram = false;
#endif
static bool found_psram, probed_psram;
static int ctrl_x = -1, ctrl_y = -1;

void ps_slot_psram_probed(bool found) { probed_psram = true; found_psram = found; }
void ps_slot_has_psram(void) { ps_slot_psram_probed(true); }
void ps_slot_from_controller(int x, int y) { ctrl_x = x; ctrl_y = y; }

static bool no_sy(const ps_slot_t *s) { return built_psram || s->psram || s->inv_psram; }

ps_slot_t ps_slot_find(const char *serial) {
    ps_slot_t s = { -1, -1, PS_SLOT_NONE, -1, -1, -1, -1, false, found_psram, probed_psram };
#ifdef PICOSPINN_SOLO                   /* a tile of one: this is node (0,0), and no pin is a strap */
    (void)serial;
    s.x = s.y = s.inv_x = s.inv_y = 0; s.source = PS_SLOT_SOLO;   /* "solo" in !info: how a host knows the tile is 1 x 1 */
    return s;
#endif
    for (unsigned i = 0; i < sizeof PS_INVENTORY / sizeof PS_INVENTORY[0]; i++)
        if (strcmp(serial, PS_INVENTORY[i].serial) == 0) {
            s.inv_x = PS_INVENTORY[i].x; s.inv_y = PS_INVENTORY[i].y; s.inv_psram = PS_INVENTORY[i].psram != 0;
        }
    s.strap_x = read_strap(PS_PIN_SLOT_X);
    s.strap_y = no_sy(&s) ? -1 : read_strap(PS_PIN_SLOT_Y);
    if (ctrl_x >= 0 && ctrl_y >= 0) { s.x = ctrl_x; s.y = ctrl_y; s.source = PS_SLOT_CONTROLLER; }
    else if (!no_sy(&s) && s.strap_x >= 0 && s.strap_y >= 0) { s.x = s.strap_x; s.y = s.strap_y; s.source = PS_SLOT_STRAPS; }
    else if (s.inv_x >= 0) { s.x = s.inv_x; s.y = s.inv_y; s.source = PS_SLOT_INVENTORY; }
    return s;
}

bool ps_slot_psram_fault(const ps_slot_t *s) { return s->psram_probed && (built_psram || s->inv_psram) && !s->psram; }

const char *ps_slot_source_name(ps_slot_source_t src) {
    return src == PS_SLOT_STRAPS ? "straps" : src == PS_SLOT_INVENTORY ? "inventory" : src == PS_SLOT_SOLO ? "solo"
         : src == PS_SLOT_CONTROLLER ? "controller" : "unknown";
}

static char strap_char(int v) { return v < 0 ? '-' : (char)('0' + v); }

void ps_slot_print(const ps_slot_t *s) {
    printf("slot ");
    if (s->x >= 0) printf("(%d,%d)", s->x, s->y); else printf("?");
    printf(" from %s", ps_slot_source_name(s->source));
    const bool carrier = s->source == PS_SLOT_CONTROLLER || s->source == PS_SLOT_STRAPS;
    if (no_sy(s)) {
        printf(" | straps SX=%c SY=off (PSRAM on GPIO 8)", strap_char(s->strap_x));
        if (s->source == PS_SLOT_NONE) printf(" | add this board's serial to boards/inventory.h");
        else if (s->strap_x >= 0 && s->strap_x != s->x) printf(" | note: SX strap says x=%d; the %s wins", s->strap_x, ps_slot_source_name(s->source));
    } else {
        printf(" | straps SX=%c SY=%c", strap_char(s->strap_x), strap_char(s->strap_y));
        if ((s->strap_x < 0) != (s->strap_y < 0)) printf(" | STRAP FAULT: one strap floats (check the 4.7k resistors)");
        if (s->source == PS_SLOT_CONTROLLER && s->strap_x >= 0 && s->strap_y >= 0 && (s->strap_x != s->x || s->strap_y != s->y))
            printf(" | note: straps say (%d,%d); the controller wins", s->strap_x, s->strap_y);
    }
    if (carrier && s->inv_x >= 0 && (s->inv_x != s->x || s->inv_y != s->y))
        printf(" | note: inventory says (%d,%d); the carrier slot wins", s->inv_x, s->inv_y);
    if (ps_slot_psram_fault(s))
        printf(" | PSRAM FAULT: %s, and no chip answered", s->inv_psram ? "the inventory lists this board with PSRAM" : "built for PSRAM");
    printf("\n");
}
