/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* Board-profile types. Each profile in firmware/boards/ fills these in. */
#ifndef PICOSPINN_BOARD_H
#define PICOSPINN_BOARD_H
#include <stdint.h>

typedef struct {
    uint8_t dout;   /* DO: data out    */
    uint8_t cout;   /* CO: clock out   */
    uint8_t din;    /* DI: data in     */
    uint8_t cin;    /* CI: clock in    */
} ps_port_pins_t;

#endif
