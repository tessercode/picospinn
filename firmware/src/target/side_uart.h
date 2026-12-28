/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * The node's side channel to the tile controller (docs/08-tile-controller.md §3):
 * UART0 on the TX/RX header pins (GPIO 0/1) at 3 Mbaud, registered as a second
 * stdio driver, so the console works over USB and over the controller at once.
 *
 * Output goes through a 16 KiB ring drained by the UART interrupt, so printf
 * from the neural core costs a memory copy, not a wait on the wire; it blocks
 * only if the ring is full. RX has a pull-up, so an unconnected side channel
 * reads idle (no stray commands).
 *
 * Since C4 everything on the wire is framed (picospinn/frame.h): console text in TEXT frames
 * both ways, and binary frames (spikes, statistics, control) beside it.
 */
#ifndef PICOSPINN_SIDE_UART_H
#define PICOSPINN_SIDE_UART_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PS_SIDE_BAUD 3000000u

void ps_side_uart_init(void);
/* bytes dropped (never: output blocks when full) and RX overruns, for the report */
uint32_t ps_side_uart_rx_overruns(void);
uint32_t ps_side_uart_tx_waits(void);
/* send one frame (core 0); returns the encoded bytes queued for the wire */
size_t ps_side_send(uint8_t type, const void *payload, size_t n);
size_t ps_side_tx_free(void);                       /* room in the output ring, bytes */
uint32_t ps_side_baud(void);
uint32_t ps_side_set_baud(uint32_t baud);           /* drains output first; returns the achieved rate */
/* the C8 bit-rate and throughput test (side_test.c) */
void ps_side_test_on_frame(const uint8_t *payload, size_t n);
void ps_side_test_poll(void);
bool ps_side_test_busy(void);
/* decode received bytes now (also done whenever stdio reads); non-TEXT frames go to: */
void ps_side_poll(void);
void ps_side_on_frame(uint8_t type, const uint8_t *payload, size_t n);   /* weak; the firmware overrides */
void ps_side_frame_stats(uint32_t *good, uint32_t *bad);
#endif
