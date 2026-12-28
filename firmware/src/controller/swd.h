/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * SWD host for the tile controller (docs/08-tile-controller.md §3.1, §4.3-4.4).
 * One shared SWCLK (GPIO6), one SWDIO per node (GPIO22-25), bit-banged.
 * Nodes are RP2350s: wake from dormant, select (multidrop TARGETSEL), then the
 * ADIv6 debug port; core 0's MEM-AP gives access to the node's whole memory map.
 */
#ifndef PICOSPINN_CTRL_SWD_H
#define PICOSPINN_CTRL_SWD_H
#include <stdbool.h>
#include <stdint.h>

#define SWD_NODES 4

typedef enum { SWD_OK = 0, SWD_WAIT = 1, SWD_FAULT = 2, SWD_NOACK = 3, SWD_PARITY = 4, SWD_TIMEOUT = 5 } swd_err_t;

void swd_init(void);
/* Float every SWD pin (outputs off, pulls off) while the nodes are unpowered, so nothing
 * back-feeds them; false restores normal operation. */
void swd_float(bool on);
void swd_set_khz(uint32_t khz);
uint32_t swd_khz(void);
const char *swd_err_str(swd_err_t e);

/* Wake, select and power up node n's debug port; *dpidr gets the DP's ID. */
swd_err_t swd_connect(unsigned n, uint32_t *dpidr);
/* Raw access (after swd_connect): DP register a (0,4,8,C) in the current bank; AP register
 * at full ADIv6 address (AP base + offset). */
swd_err_t swd_dp_read(unsigned n, uint8_t a, uint32_t *v);
swd_err_t swd_ap_read(unsigned n, uint32_t addr, uint32_t *v);
swd_err_t swd_ap_write(unsigned n, uint32_t addr, uint32_t v);
/* 32-bit memory access through core 0's MEM-AP. */
swd_err_t swd_mem_read(unsigned n, uint32_t addr, uint32_t *v);
swd_err_t swd_mem_write(unsigned n, uint32_t addr, uint32_t v);

#define SWD_CORE0_AP 0x2000u          /* RP2350: core 0's AHB5-AP (ADIv6 address) */
#define SWD_CORE1_AP 0x4000u

/* the same through another MEM-AP (core 1's) */
swd_err_t swd_mem_read_ap(unsigned n, uint32_t ap, uint32_t addr, uint32_t *v);
swd_err_t swd_mem_write_ap(unsigned n, uint32_t ap, uint32_t addr, uint32_t v);
/* write count words starting at addr (word aligned), auto-incrementing */
swd_err_t swd_mem_write_block(unsigned n, uint32_t addr, const uint32_t *w, uint32_t count);
/* core 0's registers while it is halted (DCRSR numbering: 0-12 r0-r12, 13 sp, 14 lr, 15 pc, 16 xpsr,
 * 20 CONTROL|FAULTMASK|BASEPRI|PRIMASK) */
swd_err_t swd_reg_write(unsigned n, uint8_t reg, uint32_t v);
swd_err_t swd_reg_read(unsigned n, uint8_t reg, uint32_t *v);

/* Broadcast: the same write to several nodes at once (set = bit n for node n), on the shared
 * SWCLK with each node's SWDIO driven alike. Each node's ACK is checked on its own pin; a node that
 * answers WAIT is retried alone, one that answers anything else drops out of the set. Returns the
 * set of nodes that took every write. Single-node calls after a broadcast start from scratch
 * (their SELECT cache is cleared). */
uint8_t swd_bcast_mem_write(uint8_t set, uint32_t addr, uint32_t v);
uint8_t swd_bcast_mem_write_block(uint8_t set, uint32_t addr, const uint32_t *w, uint32_t count);
uint8_t swd_bcast_reg_write(uint8_t set, uint8_t reg, uint32_t v);

/* Raw access for the CMSIS-DAP interface (dap.c): node n's SWDIO becomes the one in use. */
void swd_raw_pick(unsigned n);
/* one transfer, no retries: returns the ACK (1 OK, 2 WAIT, 4 FAULT, 7 no answer) or 8 (parity error) */
uint32_t swd_raw_xfer(uint32_t apndp, uint32_t rnw, uint32_t a, uint32_t *data);
void swd_raw_seq_out(const uint8_t *bits, unsigned n);
void swd_raw_seq_in(uint8_t *bits, unsigned n);
void swd_raw_targetsel(uint32_t v);
uint32_t swd_raw_pins(void);                 /* bit 0 SWCLK, bit 1 SWDIO */

/* called while waiting for a node (keeps USB alive); the controller provides it */
void swd_idle(void);
#endif
