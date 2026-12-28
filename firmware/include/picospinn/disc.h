/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * Coordinate discovery (docs/02 §4.1). The root is (0,0) and knows the
 * torus dimensions. A node that hears a neighbour's coordinate on local
 * port P is at that neighbour's opposite side; it then tells all its other
 * neighbours. COORD messages are NN link-control packets (linkproto.h).
 */
#ifndef PICOSPINN_DISC_H
#define PICOSPINN_DISC_H

#include <stdbool.h>
#include <stdint.h>
#include "picospinn/coords.h"
#include "picospinn/packet.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool known, root;
    ps_coord_t c;
    ps_dims_t d;
    uint8_t learned_on;       /* port the coordinate came from (PS_PORT_LOCAL for the root) */
    uint32_t conflicts;       /* COORD messages that disagree with what we know */
} ps_disc_t;

void ps_disc_init(ps_disc_t *d);
void ps_disc_set_root(ps_disc_t *d, ps_dims_t dims);
/* Our COORD message for sending on `my_port` (only valid when known). */
ps_packet_t ps_disc_packet(const ps_disc_t *d, uint8_t my_port);
/* Handle a COORD received on local port `arrived`. Returns true if we just
 * learned our coordinate (the caller should send COORD on all UP ports). */
bool ps_disc_on_coord(ps_disc_t *d, uint8_t arrived, const ps_packet_t *p);

#ifdef __cplusplus
}
#endif
#endif
