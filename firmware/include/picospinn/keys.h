/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Key layouts (docs/02-feather-tile-variant.md §5.6).
 *
 * Coordinates are contiguous 6-bit fields with the tile slot in the LSB:
 *   x = {tx[4:0], sx},  y = {ty[4:0], sy}   -> up to 64 x 64 nodes.
 *
 * MC key (source-addressed):
 *   31:26 x | 25:20 y | 19 core | 18:15 population | 14:0 neuron
 *
 * P2P key (destination-addressed):
 *   31:26 dst x | 25:20 dst y | 19:16 service port | 15:0 sequence/argument
 *
 * Header-only; portable C.
 */
#ifndef PICOSPINN_KEYS_H
#define PICOSPINN_KEYS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PS_KEY_X_SHIFT   26
#define PS_KEY_Y_SHIFT   20
#define PS_KEY_XY_MASK   0x3Fu
#define PS_KEY_COORD_MASK 0xFFF00000u      /* x and y fields together */

#define PS_MC_CORE_SHIFT 19
#define PS_MC_POP_SHIFT  15
#define PS_MC_POP_MASK   0xFu
#define PS_MC_NEURON_MASK 0x7FFFu

#define PS_P2P_PORT_SHIFT 16
#define PS_P2P_PORT_MASK  0xFu
#define PS_P2P_ARG_MASK   0xFFFFu

#define PS_MAX_DIM 64

static inline uint32_t ps_key_coord(uint8_t x, uint8_t y) {
    return ((uint32_t)(x & PS_KEY_XY_MASK) << PS_KEY_X_SHIFT) |
           ((uint32_t)(y & PS_KEY_XY_MASK) << PS_KEY_Y_SHIFT);
}
static inline uint8_t ps_key_x(uint32_t k) { return (uint8_t)((k >> PS_KEY_X_SHIFT) & PS_KEY_XY_MASK); }
static inline uint8_t ps_key_y(uint32_t k) { return (uint8_t)((k >> PS_KEY_Y_SHIFT) & PS_KEY_XY_MASK); }

/* --- multicast ---------------------------------------------------------- */
static inline uint32_t ps_mc_key(uint8_t x, uint8_t y, uint8_t core,
                                 uint8_t pop, uint16_t neuron) {
    return ps_key_coord(x, y) |
           ((uint32_t)(core & 1u) << PS_MC_CORE_SHIFT) |
           ((uint32_t)(pop & PS_MC_POP_MASK) << PS_MC_POP_SHIFT) |
           ((uint32_t)neuron & PS_MC_NEURON_MASK);
}
static inline uint8_t  ps_mc_core(uint32_t k)   { return (uint8_t)((k >> PS_MC_CORE_SHIFT) & 1u); }
static inline uint8_t  ps_mc_pop(uint32_t k)    { return (uint8_t)((k >> PS_MC_POP_SHIFT) & PS_MC_POP_MASK); }
static inline uint16_t ps_mc_neuron(uint32_t k) { return (uint16_t)(k & PS_MC_NEURON_MASK); }

/* Mask that matches every key from one population (all neurons). */
#define PS_MC_POP_KEYMASK 0xFFFF8000u
/* Mask that matches every key from one remote tile: ignores the slot bits
 * x[0], y[0] and the low 20 bits. */
#define PS_MC_TILE_KEYMASK 0xFBE00000u

/* --- point-to-point ------------------------------------------------------ */
typedef enum {
    PS_SVC_SCP     = 0,  /* management / control       */
    PS_SVC_LOADER  = 1,  /* flood-fill and code load   */
    PS_SVC_CONSOLE = 2,  /* printf ring forwarding     */
    PS_SVC_STDP    = 3,  /* plasticity control         */
    PS_SVC_DISCOVER = 4, /* coordinate discovery       */
} ps_p2p_service_t;

static inline uint32_t ps_p2p_key(uint8_t dx, uint8_t dy, uint8_t port, uint16_t arg) {
    return ps_key_coord(dx, dy) |
           ((uint32_t)(port & PS_P2P_PORT_MASK) << PS_P2P_PORT_SHIFT) |
           ((uint32_t)arg & PS_P2P_ARG_MASK);
}
static inline uint8_t  ps_p2p_port(uint32_t k) { return (uint8_t)((k >> PS_P2P_PORT_SHIFT) & PS_P2P_PORT_MASK); }
static inline uint16_t ps_p2p_arg(uint32_t k)  { return (uint16_t)(k & PS_P2P_ARG_MASK); }

/* --- tile helpers -------------------------------------------------------- */
static inline uint8_t ps_tile_of(uint8_t c) { return (uint8_t)(c >> 1); }
static inline uint8_t ps_slot_of(uint8_t c) { return (uint8_t)(c & 1u); }

#ifdef __cplusplus
}
#endif
#endif
