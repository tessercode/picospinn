<!--
SPDX-License-Identifier: CC-BY-4.0
Copyright 2026 Lucas S. Hindman
-->

# nib: the board's side of the NIB protocol

A Neuromorphic Interface Board (NIB) reads sensors and drives actuators for a network of spiking neurons, on a
PicoSpinn tile or a large host. It sends the network events (a channel and a neuron: a spike of an input
population) and is sent the output populations' spikes back, every step. The protocol is
`docs/25-nib-protocol.md`.

`nib_core.c` and `nib_core.h` are a board's side of it at the core level: HELLO and WELCOME, RUN, events in,
output spikes and counts back, FAULT, and the watchdog that makes the actuators safe when the network goes
quiet. Portable C99, integers only, no allocation, about 200 lines (1.6 KB of code on an RP2350, 0.6 KB of RAM for a board); nothing of the PicoSpinn firmware is
needed to build it.

## Using it

A board gives the library four things and calls three:

```c
#include "nib_core.h"

static void my_write(void *ctx, const uint8_t *bytes, size_t n) { /* send on the UART, all of it */ }
static uint32_t my_micros(void *ctx) { /* microseconds, wrapping */ }
static void my_out(void *ctx, uint32_t step, unsigned dropped, const nib_event_t *ev, unsigned n) {
    /* this step's output spikes: ev[k].channel, ev[k].neuron. Called every step, n may be 0. */
}
static void my_safe(void *ctx) { /* every actuator off, now */ }

static const nib_channel_t in[] = { { 16, 1 } }, out[] = { { 2, 1 } };   /* neurons, kind */
static const nib_desc_t desc = { .board_kind = 0, .firmware = 1, .in = in, .n_in = 1, .out = out, .n_out = 1 };
static const nib_port_t port = { .write = my_write, .micros = my_micros, .on_out = my_out, .safe = my_safe };
static nib_t nib;

void setup(void) { nib_init(&nib, &port, &desc); }
void loop(void) {
    uint8_t b;
    while (my_uart_read(&b)) nib_rx(&nib, &b, 1);           /* bytes from the link */
    nib_poll(&nib);                                          /* at least once a step (1 ms) */
    if (nib_running(&nib) && my_sensor_fired()) nib_event(&nib, 0, my_neuron());
}
```

- **The link** is a UART: 8 data bits, no parity, 1 stop bit, 1,000,000 baud, 3.3 V. Send nothing on it before
  `nib_init` (an ESP32 prints at reset on UART0: use another UART).
- **`safe` is the one call a board that moves anything must get right.** The library calls it when a run ends,
  when the endpoint asks who is there, and when no output message has come for the time the endpoint gave
  (20 ms on the tile).
- **Events** leave at the next `nib_poll`, 83 to a message. `nib_event` returns false outside a run.
- **`nib_welcome(&nib)`** gives the limits the endpoint works within: the step's length, how many events it
  takes and sends a step, and `batch` (1: a spike comes back out a few steps after it went in).

## What is tested, and what is not

`firmware/tests/nib_sim.c` puts a board made with this library on one end of a serial link and the tile
controller's own code, inside the simulator, on the other (`firmware/tests/test_nib_core.py`, in the host
suite): the framing against the firmware's, HELLO and WELCOME, versions, events in and output spikes back
against the network's, a clipped step's counts, WHO, a cut link and the watchdog, a lost frame.

Not yet: any real board. The ports (Pico SDK for a Feather RP2350, ESP-IDF for a Feather ESP32) and the
controller's UART are the next steps of `docs/25` §9. The encoders and actuator kinds of a configurable
(level 1) board are not in this library; `on_message` hands such a board the messages it would need.
