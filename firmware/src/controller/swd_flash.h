/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Programming a node's flash over SWD (docs/08 §4.3), from an image the host sent to the controller. */
#ifndef PICOSPINN_CTRL_SWD_FLASH_H
#define PICOSPINN_CTRL_SWD_FLASH_H
#include <stdint.h>
#include <stdbool.h>

#define IMG_MAX (256u * 1024u)
extern uint8_t img[IMG_MAX];
extern uint32_t img_size;
uint32_t img_crc32(const uint8_t *p, uint32_t n);

/* print = the controller console's printf */
typedef void (*say_t)(const char *fmt, ...);
/* Flash the image into every node in set (bit n = node n) at once, verify and restart them.
 * Returns the set whose read-back CRC matched. */
uint8_t swd_flash_set(uint8_t set, say_t say);
/* Whole-chip reset of node n through its watchdog; debug stays off so it runs. */
void swd_reset_node(unsigned n);
#endif
