/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Link driver: TX and RX state machines for one direction of one port.
 * TX: CPU pushes packets into the PIO TX FIFO.
 * RX: a DMA channel streams the RX FIFO into a RAM ring, so the receiver
 *     never stalls; the CPU frames whole words from the ring at its own pace
 *     (32 bits per word, then a marker carrying the bit count).
 */
#ifndef PICOSPINN_LINK_H
#define PICOSPINN_LINK_H

#include <stdbool.h>
#include <stdint.h>
#include "hardware/pio.h"
#include "picospinn/packet.h"

/* 4 KiB a port, a power of two for the DMA's ring wrap. A neighbour may send 48 packets (192 words at most)
 * before it needs credit back, and the most a ring has been seen to hold is 195 words, over the whole
 * validation set and the heaviest traffic tests (docs/06-test-log.md, 2026-12-23; "!mem" shows it). It was
 * 16 KiB a port until then: 48 KiB more of a node's SRAM.
 * - What can pass the window: packets that take no credit (HELLO, CREDIT, COORD, and the loader's words, one
 *   every 40 us at most). The ring holds 13 ms of the loader's at full rate with the router core not polling.
 * - A ring that did overflow would not show in max_backlog (it counts modulo the ring): the packets would fail
 *   their framing or parity, which the link counts. */
#define PS_LINK_RING_BITS 12u
#define PS_LINK_RING_WORDS ((1u << PS_LINK_RING_BITS) / 4u)
/* link_rx ends each packet with a marker 0xFFFFFFFF - nbits (picospinn/packet.h) */

typedef struct {
    PIO pio; uint sm; uint offset;
} ps_link_tx_t;

typedef struct {
    PIO pio; uint sm; int dma;
    uint32_t *ring;                          /* PS_LINK_RING_WORDS, aligned to its size */
    uint32_t rd;                             /* read index */
    uint32_t late;                           /* words waited for (PS_LINK_RING_EMPTY below the write index) */
    uint32_t late_matched;                   /* words still PS_LINK_RING_EMPTY after PS_LINK_RING_HOLD_US: taken as data */
    bool held;                               /* the word at rd is being waited for, since held_since */
    uint32_t held_since;                     /* (time_us_32) */
    ps_rxframer_t fr;                        /* packet being assembled */
    uint32_t max_backlog;                    /* high-water mark of unread ring words */
} ps_link_rx_t;

/* What a ring word holds once it has been read. The DMA's WRITE_ADDR can count a word as written
 * before the word is in SRAM, while other DMA traffic reaches the PSRAM: up to about 5 us later
 * (docs/06, 2026-12-02). So a word still holding this below the write index is waited for. The
 * ring starts filled with it.
 * The wait is short spins inside a poll, then later polls (the word is not consumed, so the slot
 * stays guarded and the router core serves its other ports meanwhile), up to PS_LINK_RING_HOLD_US
 * by the clock. A word still holding the value then is a packet word that really holds it (any
 * payload or key bits can): it is taken as data and counted in late_matched. Such a word delays
 * its own port by PS_LINK_RING_HOLD_US, nothing else. */
#define PS_LINK_RING_EMPTY   0x5A5AA5A5u
#define PS_LINK_RING_SPIN    32u              /* re-reads within one poll before trying again on the next */
#define PS_LINK_RING_HOLD_US 100u             /* 20 times the latest landing seen */

typedef enum { PS_RX_NONE, PS_RX_PACKET, PS_RX_FRAMING } ps_rx_event_t;

/* Load the programs once (PIO0 = TX, PIO1 = RX). */
void ps_link_load_programs(void);
void ps_link_tx_init(ps_link_tx_t *t, uint sm, uint pin_do, uint pin_co, uint32_t bitrate);
void ps_link_rx_init(ps_link_rx_t *r, uint sm, uint pin_di, uint pin_ci, uint32_t bitrate, uint32_t *ring, bool pulldown);
void ps_link_tx_enable(ps_link_tx_t *t, bool en);
void ps_link_rx_enable(ps_link_rx_t *r, bool en);

/* True when the transmitter has nothing left to send: FIFO empty and the state
 * machine waiting at its first instruction (the line is idle). */
bool ps_link_tx_idle(const ps_link_tx_t *t);

/* Queue a packet if the TX FIFO has room; returns false if it is full. */
bool ps_link_tx_try_send(ps_link_tx_t *t, const ps_packet_t *p);

/* Decode received words. Returns PS_RX_PACKET with *out filled, PS_RX_FRAMING
 * (wrong bit count; *nbits_out says how many, 0 if unknown), or PS_RX_NONE when
 * the ring is empty. */
ps_rx_event_t ps_link_rx_poll(ps_link_rx_t *r, ps_packet_t *out, unsigned *nbits_out);

/* Clock divider for the TX program at a given bit rate (3 SM cycles per bit). */
float ps_link_tx_clkdiv(uint32_t bitrate);
#endif
