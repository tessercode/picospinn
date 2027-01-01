/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * nib_core: a Neuromorphic Interface Board's side of the NIB protocol (docs/25-nib-protocol.md), at the
 * core level (level 0): HELLO and WELCOME, RUN, events in (EV), output spikes back (OUT, COUNTS), FAULT,
 * and the watchdog. Over the serial binding: frames of type, payload and CRC-16, COBS-encoded between zeros.
 *
 * Portable C99 with integers only: no allocation, no operating system, nothing of the PicoSpinn firmware. A
 * board gives it four things (nib_port_t): a way to send bytes, a microsecond clock, and what to do with the
 * output spikes and when to make its actuators safe. It feeds it the bytes that arrive (nib_rx) and calls
 * nib_poll often, at least once a step.
 *
 *     static nib_t nib;
 *     nib_init(&nib, &port, &desc);
 *     for (;;) {
 *         while (uart_has_byte()) { uint8_t b = uart_get(); nib_rx(&nib, &b, 1); }
 *         nib_poll(&nib);
 *         if (nib_running(&nib) && the_sensor_says_so()) nib_event(&nib, channel, neuron);
 *     }
 *
 * One nib_t is used from one thread or loop; nothing here locks.
 */
#ifndef NIB_CORE_H
#define NIB_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NIB_VERSION 1u                  /* the protocol version this speaks */
#define NIB_MSG_MAX 250u                /* a message's payload, at most */
#define NIB_ENC_MAX (NIB_MSG_MAX + 3u + (NIB_MSG_MAX + 3u) / 254u + 3u)     /* a frame on the wire, at most */
#define NIB_EV_MAX ((NIB_MSG_MAX - 1u) / 3u)    /* events one EV message holds: 83 */
#define NIB_OUT_MAX ((NIB_MSG_MAX - 5u) / 3u)   /* events one OUT message holds: 81 */
#define NIB_CHANNELS_MAX 79u            /* channels a board has, inputs and outputs together (one HELLO) */

/* message types (docs/25 §4) */
enum {
    NIB_TEXT = 0x01,
    NIB_HELLO = 0x40, NIB_CFG = 0x41, NIB_ACTCFG = 0x42, NIB_RUN = 0x43, NIB_EV = 0x44, NIB_OUT = 0x45,
    NIB_STATE = 0x46, NIB_FAULT = 0x47, NIB_WELCOME = 0x48, NIB_WHO = 0x49, NIB_COUNTS = 0x4A,
};

/* FAULT codes this library sends; a board's own start at NIB_FAULT_BOARD */
enum { NIB_FAULT_WATCHDOG = 1, NIB_FAULT_VERSION = 2, NIB_FAULT_BOARD = 16 };

typedef struct { uint8_t channel; uint16_t neuron; } nib_event_t;
typedef struct { uint8_t channel; uint16_t count; } nib_count_t;
typedef struct { uint16_t neurons; uint8_t kind; } nib_channel_t;

/* What the endpoint said in WELCOME: the limits the board works within. */
typedef struct {
    uint8_t version;                    /* the version both speak */
    uint8_t endpoint;                   /* 1 the tile controller, 2 a host daemon */
    uint32_t step_us;                   /* a step's length */
    uint16_t max_in;                    /* input events it puts in a step, at most */
    uint16_t max_out;                   /* output events it sends for a step, at most */
    uint16_t batch;                     /* steps it handles at once: 1, a spike comes back out a few steps later */
    uint16_t watchdog_ms;               /* no OUT for this long while running: actuators safe */
} nib_welcome_t;

/* What the board gives the library. ctx is handed back to each call. */
typedef struct {
    void *ctx;
    /* Send these bytes on the link, all of them (required). */
    void (*write)(void *ctx, const uint8_t *bytes, size_t n);
    /* Microseconds, from any start, wrapping at 2^32 (required). */
    uint32_t (*micros)(void *ctx);
    /* A step's output spikes: once for every step while running, with or without spikes. dropped is how many
     * spikes of that step are not in ev (255: that many or more). Steps are compared by difference: the
     * number wraps (required if the board has outputs). */
    void (*on_out)(void *ctx, uint32_t step, unsigned dropped, const nib_event_t *ev, unsigned n);
    /* After an on_out that dropped any: each firing output channel's true count for that step (may be 0). */
    void (*on_counts)(void *ctx, uint32_t step, const nib_count_t *counts, unsigned n);
    /* The run began or ended (may be 0). */
    void (*on_run)(void *ctx, bool running);
    /* Put every actuator in its safe state, now: the run ended, the endpoint asked who is there, or no OUT
     * came for the watchdog's time. Called before on_run(false). (May be 0 only for a board that drives nothing.) */
    void (*safe)(void *ctx);
    /* Any other message (CFG, ACTCFG, TEXT: for a level 1 board; may be 0). */
    void (*on_message)(void *ctx, uint8_t type, const uint8_t *payload, size_t n);
} nib_port_t;

/* What the board says of itself in HELLO. The arrays must stay where they are. */
typedef struct {
    uint16_t board_kind;                /* 0 unknown, 1 the RP2350 reference, 2 the ESP32 reference, 3 an RP2040 */
    uint16_t firmware;                  /* the board firmware's own version */
    uint8_t level;                      /* 0 core, 1 configurable */
    uint16_t encoders, actuators;       /* level 1: a bit for each it has (docs/24 §5, §6.3); else 0 */
    const nib_channel_t *in; uint8_t n_in;      /* input channels: neurons, kind */
    const nib_channel_t *out; uint8_t n_out;    /* output channels: neurons it can take, kind */
} nib_desc_t;

typedef enum {
    NIB_ST_HELLO,                       /* saying HELLO once a second until a WELCOME comes */
    NIB_ST_READY,                       /* welcomed, not running */
    NIB_ST_RUNNING,
    NIB_ST_REFUSED,                     /* the endpoint speaks no version this does: silent until WHO */
} nib_state_t;

typedef struct {
    uint32_t rx_frames, rx_bad;         /* frames taken in whole; with a bad CRC or shape */
    uint32_t ev_sent, ev_refused;       /* events sent; refused by nib_event (not running, or its buffer full) */
    uint32_t out_steps, out_spikes, out_dropped, out_gaps;  /* OUT messages; their spikes; spikes they left out; steps skipped */
    uint32_t out_back;                  /* OUT messages whose step was not after the last one's */
    uint32_t watchdogs, whos;           /* times the watchdog fired; WHO messages */
} nib_stats_t;

typedef struct nib {
    nib_port_t port;
    nib_desc_t desc;
    nib_state_t state;
    nib_welcome_t welcome;
    nib_stats_t stats;
    uint32_t hello_at;                  /* micros of the last HELLO */
    uint32_t out_at;                    /* micros of the last OUT (or of RUN) */
    uint32_t last_step; bool have_step;
    uint8_t seq;                        /* the next EV message's */
    /* events waiting for the next EV message */
    uint8_t ev[1u + 3u * NIB_EV_MAX]; unsigned n_ev;
    /* the frame being received (COBS undone: type, payload, CRC) */
    uint8_t rx[NIB_MSG_MAX + 3u]; size_t rx_n;
    uint8_t rx_left; uint8_t rx_code; bool rx_started, rx_overflow;
} nib_t;

/* Start: sends the first HELLO. port.write and port.micros must be set. */
void nib_init(nib_t *nib, const nib_port_t *port, const nib_desc_t *desc);
/* Bytes that arrived on the link, in order, as many or as few at a time as they come. */
void nib_rx(nib_t *nib, const uint8_t *bytes, size_t n);
/* Call often, once a step at least: sends the events that are waiting, repeats HELLO, runs the watchdog. */
void nib_poll(nib_t *nib);
/* An event for the network: it leaves at the next nib_poll, or at once if a message's worth is waiting. False,
 * and counted, if the run is not on or NIB_EV_MAX are already waiting. */
bool nib_event(nib_t *nib, uint8_t channel, uint16_t neuron);
/* Tell the endpoint of a fault (an end stop, a sensor that failed): code from NIB_FAULT_BOARD up. */
void nib_fault(nib_t *nib, uint8_t code, uint8_t detail);
/* Up to six measurements for the endpoint's record (a level 1 message; a core endpoint logs it too). */
void nib_state(nib_t *nib, const int32_t *values, unsigned n);

static inline bool nib_running(const nib_t *nib) { return nib->state == NIB_ST_RUNNING; }
static inline const nib_welcome_t *nib_welcome(const nib_t *nib) { return nib->state == NIB_ST_HELLO ? 0 : &nib->welcome; }

/* The serial binding's framing, for a board that wants it by itself. nib_frame writes one frame (at most
 * NIB_ENC_MAX bytes) and returns its length, or 0 if n is over NIB_MSG_MAX. nib_crc16 is CRC-16/CCITT. */
size_t nib_frame(uint8_t type, const uint8_t *payload, size_t n, uint8_t *out);
uint16_t nib_crc16(const uint8_t *p, size_t n, uint16_t crc);

#ifdef __cplusplus
}
#endif
#endif
