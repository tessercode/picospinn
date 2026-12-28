/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* The Feather pin map must be internally consistent and avoid reserved pins. */
#include "check.h"
#include "../boards/feather_tile.h"

int main(void) {
    int used[64] = {0};
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
        const uint8_t pins[4] = { PS_PORT_PINS[p].dout, PS_PORT_PINS[p].cout, PS_PORT_PINS[p].din, PS_PORT_PINS[p].cin };
        for (int i = 0; i < 4; i++) {
            CHECK(pins[i] < PS_NUM_GPIO);
            CHECK_EQ(used[pins[i]], 0);                  /* no pin used twice */
            used[pins[i]] = 1;
            CHECK(pins[i] != PS_PIN_SYNC);
            CHECK(pins[i] != PS_PIN_NEOPIXEL);
            CHECK(pins[i] != PS_PIN_UART_TX && pins[i] != PS_PIN_UART_RX);
            CHECK(pins[i] != PS_PIN_SLOT_X && pins[i] != PS_PIN_SLOT_Y);
            CHECK(!(pins[i] >= 12 && pins[i] <= 19));    /* HSTX pins are not on the headers */
        }
    }
    /* the slot straps must not share a pin with SYNC, the NeoPixel, the console/side channel or each other */
    const int other[] = { PS_PIN_SYNC, PS_PIN_NEOPIXEL, PS_PIN_UART_TX, PS_PIN_UART_RX };
    for (unsigned i = 0; i < 4; i++) { CHECK(other[i] != PS_PIN_SLOT_X); CHECK(other[i] != PS_PIN_SLOT_Y); }
    CHECK(PS_PIN_SLOT_X != PS_PIN_SLOT_Y);
    CHECK(PS_PIN_SLOT_X < PS_NUM_GPIO && PS_PIN_SLOT_Y < PS_NUM_GPIO);
    CHECK_EQ(PS_HAS_PORT_H, 0);
    return CHECK_DONE();
}
