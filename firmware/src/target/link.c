/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "link.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/timer.h"
#include "link_tx.pio.h"
#include "link_rx.pio.h"

static uint tx_offset, rx_offset;

void ps_link_load_programs(void) {
    tx_offset = pio_add_program(pio0, &link_tx_program);
    rx_offset = pio_add_program(pio1, &link_rx_program);
}

float ps_link_tx_clkdiv(uint32_t bitrate) {
    return (float)clock_get_hz(clk_sys) / (3.0f * (float)bitrate);
}

void ps_link_tx_init(ps_link_tx_t *t, uint sm, uint pin_do, uint pin_co, uint32_t bitrate) {
    t->pio = pio0; t->sm = sm; t->offset = tx_offset;
    pio_sm_set_enabled(t->pio, sm, false);
    link_tx_program_init(t->pio, sm, tx_offset, pin_do, pin_co, ps_link_tx_clkdiv(bitrate));
}

void ps_link_rx_init(ps_link_rx_t *r, uint sm, uint pin_di, uint pin_ci, uint32_t bitrate, uint32_t *ring, bool pulldown) {
    r->pio = pio1; r->sm = sm; r->ring = ring; r->rd = 0; r->max_backlog = 0;
    r->late = r->late_matched = 0; r->held = false;
    r->fr = (ps_rxframer_t){ .n = 0, .resync = false };
    pio_sm_set_enabled(r->pio, sm, false);
    /* Timeout = 3 bit times at the system clock; the wait loop is 2 cycles per count. */
    uint32_t loops = (uint32_t)((3ull * clock_get_hz(clk_sys)) / bitrate / 2u);
    link_rx_program_init(r->pio, sm, rx_offset, pin_di, pin_ci, loops, pulldown);

    if (r->dma < 0) r->dma = dma_claim_unused_channel(true);
    dma_channel_abort((uint)r->dma);
    for (uint32_t i = 0; i < PS_LINK_RING_WORDS; i++) ring[i] = PS_LINK_RING_EMPTY;     /* (once no DMA writes it) */
    dma_channel_config c = dma_channel_get_default_config((uint)r->dma);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_ring(&c, true, PS_LINK_RING_BITS);  /* wrap writes at the ring's size */
    channel_config_set_dreq(&c, pio_get_dreq(r->pio, sm, false));
    dma_channel_configure((uint)r->dma, &c, ring, &r->pio->rxf[sm],
                          dma_encode_endless_transfer_count(), true);
}

void ps_link_tx_enable(ps_link_tx_t *t, bool en) { pio_sm_set_enabled(t->pio, t->sm, en); }
void ps_link_rx_enable(ps_link_rx_t *r, bool en) { pio_sm_set_enabled(r->pio, r->sm, en); }

bool ps_link_tx_idle(const ps_link_tx_t *t) {
    return pio_sm_is_tx_fifo_empty(t->pio, t->sm) && pio_sm_get_pc(t->pio, t->sm) == t->offset;
}

bool ps_link_tx_try_send(ps_link_tx_t *t, const ps_packet_t *p) {
    uint32_t w[3];
    unsigned nb = ps_packet_to_bitstream(p, w);
    unsigned nw = (nb + 31u) / 32u;
    if (8u - pio_sm_get_tx_fifo_level(t->pio, t->sm) < 1u + nw) return false;
    pio_sm_put(t->pio, t->sm, nb - 1u);
    for (unsigned i = 0; i < nw; i++) pio_sm_put(t->pio, t->sm, w[i]);
    return true;
}

static inline uint32_t ring_wr(const ps_link_rx_t *r) {
    uintptr_t wa = (uintptr_t)dma_channel_hw_addr((uint)r->dma)->write_addr;
    return (uint32_t)((wa - (uintptr_t)r->ring) / 4u) & (PS_LINK_RING_WORDS - 1u);
}

ps_rx_event_t ps_link_rx_poll(ps_link_rx_t *r, ps_packet_t *out, unsigned *nbits_out) {
    uint32_t wr = ring_wr(r);
    uint32_t backlog = (wr - r->rd) & (PS_LINK_RING_WORDS - 1u);
    if (backlog > r->max_backlog) r->max_backlog = backlog;
    volatile uint32_t *ring = r->ring;
    while (r->rd != wr) {
        uint32_t w = ring[r->rd];
        if (w == PS_LINK_RING_EMPTY) {                   /* counted as written, not there yet (link.h) */
            for (uint32_t s = 0; s < PS_LINK_RING_SPIN && (w = ring[r->rd]) == PS_LINK_RING_EMPTY; s++) {}
            if (w != PS_LINK_RING_EMPTY) r->late++;
            else {
                uint32_t now = time_us_32();
                if (!r->held) { r->held = true; r->held_since = now; }
                if (now - r->held_since < PS_LINK_RING_HOLD_US) return PS_RX_NONE;   /* (rd unmoved: next poll) */
                r->late_matched++;                       /* the word really holds that value */
            }
            r->held = false;
        }
        ring[r->rd] = PS_LINK_RING_EMPTY;
        r->rd = (r->rd + 1u) & (PS_LINK_RING_WORDS - 1u);
        ps_rxf_event_t ev = ps_rxframer_push(&r->fr, w, out, nbits_out);
        if (ev == PS_RXF_PACKET) return PS_RX_PACKET;
        if (ev == PS_RXF_FRAMING) return PS_RX_FRAMING;
    }
    return PS_RX_NONE;
}
