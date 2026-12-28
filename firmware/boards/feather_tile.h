/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Board profile: Adafruit Feather RP2350 tile (Phases 1 and 2).
 * Pin map from docs/02-feather-tile-variant.md §4.2 and
 * docs/04-phase1-wiring.md. Every node uses the same map.
 *
 * SDK-free so the host tests can check it.
 */
#ifndef PICOSPINN_BOARD_FEATHER_TILE_H
#define PICOSPINN_BOARD_FEATHER_TILE_H
#include "picospinn/board.h"
#include <stdbool.h>
#include "picospinn/coords.h"

#define PS_BOARD_NAME      "feather_tile"
#define PS_HAS_PORT_H      0          /* host path is the root node's USB */
#define PS_NUM_GPIO        30         /* RP2350A */

/*                                   DO  CO  DI  CI           header pins       */
static const ps_port_pins_t PS_PORT_PINS[PS_NUM_MESH_PORTS] = {
    [PS_N] = { 26, 27, 28, 29 },  /* A0  A1  A2   A3    long 5-8   */
    [PS_S] = { 24, 25, 22, 23 },  /* D24 D25 SCK  MOSI  long 9-12  */
    [PS_E] = {  4, 11, 10,  9 },  /* D12 D11 D10  D9    short 9-12 */
    [PS_W] = {  6,  5,  3,  2 },  /* D6  D5  SCL  SDA   short 13-16 (10k pull-ups on SCL/SDA) */
};

/* Internal pull-down on unwired RX inputs; W's DI/CI are SCL/SDA, which
 * already have the Feather's 10 kOhm pull-ups. */
static const bool PS_PORT_RX_PULLDOWN[PS_NUM_MESH_PORTS] = {
    [PS_N] = true, [PS_S] = true, [PS_E] = true, [PS_W] = false,
};

#define PS_PIN_SYNC        7    /* D13, shares the red LED */
#define PS_PIN_LED         7
#define PS_PIN_NEOPIXEL    21   /* on-board, not on a header */
#define PS_PIN_UART_TX     0    /* console to the debug probe */
#define PS_PIN_UART_RX     1
#define PS_PIN_SLOT_X      20   /* MISO: Phase 2 carrier slot strap SX (4.7k to 3V = 1, to GND = 0) */
#define PS_PIN_SLOT_Y      8    /* PCS:  Phase 2 carrier slot strap SY. It is the PSRAM chip-select on a
                                   #6130 (or a #6000 with PSRAM fitted): build with -DPICOSPINN_PSRAM=ON
                                   and leave that node's SY strap resistor off */

#endif
