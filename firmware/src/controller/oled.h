/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* The tile controller's display (docs/21-controller-display.md): a 128x64 SSD1306 on I2C1 (the STEMMA QT
 * port, SDA GPIO2, SCL GPIO3). It must never change a run: frames go out by DMA, a frame is drawn
 * between the main loop's other work and never inside env_step, and nothing waits on the bus. */
#ifndef PICOSPINN_CTRL_OLED_H
#define PICOSPINN_CTRL_OLED_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "swd_flash.h"          /* say_t */

void oled_init(void);                                  /* once at start-up: find the display (or not) and set it up */
void oled_task(void);                                  /* every pass of the main loop: a frame now and then */
void oled_on_stats(unsigned node, const uint8_t *p, size_t n);   /* a node's PS_FR_STATS frame */
void oled_command(char *args, say_t say);              /* "!oled [on|off|test]" */

/* provided by ctrl_main.c: what the status screens show of the tile */
typedef struct {
    bool sync_on, nodes_off, host;                     /* SYNC driven; the nodes switched off; a host on the console */
    uint32_t heard[4];                                 /* bytes heard from each node since its power came on */
} oled_tile_t;
void oled_tile(oled_tile_t *t);
#endif
