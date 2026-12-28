/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The 8 MB PSRAM some nodes carry (Adafruit #6130, or a #6000 with the chip fitted): its
 * chip-select is GPIO 8, and it appears at PS_PSRAM_BASE through the XIP cache. The node
 * firmware runs from RAM, so nothing else uses that 16 KB cache.
 *
 * GPIO 8 is also the carrier's SY slot strap. Asking for the chip's ID is harmless on a node
 * without one (nothing answers), so ps_psram_init() can be called on any node, before the
 * straps are read; if it finds no chip it gives the pin back.
 */
#ifndef PICOSPINN_PSRAM_H
#define PICOSPINN_PSRAM_H
#include <stdint.h>

#define PS_PSRAM_CS_PIN 8u
#define PS_PSRAM_BASE   0x11000000u            /* chip-select 1, through the cache */
#define PS_PSRAM_RAW    0x15000000u            /* the same, around the cache */

typedef struct {
    uint32_t bytes;               /* 0: no chip answered */
    uint8_t  kgd, eid;            /* what it answered (a good chip says kgd 0x5D) */
    uint32_t clkdiv, rxdelay;     /* its clock: the system clock / clkdiv */
} ps_psram_t;

/* Look for the chip and, if it is there, set it up for reading and writing at PS_PSRAM_BASE.
 * Call once, early, with nothing else using the QMI (the code must be running from RAM). */
ps_psram_t ps_psram_init(void);

#endif
