/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* CMSIS-DAP v2 interface of the tile controller (dap.c). */
#ifndef PICOSPINN_CTRL_DAP_H
#define PICOSPINN_CTRL_DAP_H
#include <stdint.h>
void dap_task(void);                 /* serve requests from the host; call from the main loop */
void dap_select(unsigned n);         /* which node the probe drives: 0 (0,0) 1 (1,0) 2 (0,1) 3 (1,1) */
unsigned dap_selected(void);
const char *dap_node_name(void);
void dap_stats(uint32_t *packets, uint32_t *transfers);
#endif
