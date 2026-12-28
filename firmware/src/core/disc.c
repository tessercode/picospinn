/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "picospinn/disc.h"
#include "picospinn/linkproto.h"

void ps_disc_init(ps_disc_t *d) {
    *d = (ps_disc_t){0};
    d->learned_on = PS_PORT_LOCAL;
}

void ps_disc_set_root(ps_disc_t *d, ps_dims_t dims) {
    d->known = d->root = true;
    d->c = (ps_coord_t){0, 0};
    d->d = dims;
    d->learned_on = PS_PORT_LOCAL;
}

ps_packet_t ps_disc_packet(const ps_disc_t *d, uint8_t my_port) {
    uint32_t key = (PS_LP_OP_COORD << 28) | ((uint32_t)(my_port & 7u) << 22);
    uint32_t pl = (uint32_t)d->c.x | ((uint32_t)d->c.y << 8) | ((uint32_t)d->d.w << 16) | ((uint32_t)d->d.h << 24);
    return ps_packet_make_payload(PS_PKT_NN, 0, key, pl);
}

bool ps_disc_on_coord(ps_disc_t *d, uint8_t arrived, const ps_packet_t *p) {
    ps_coord_t nb = { (uint8_t)(p->payload & 0xFFu), (uint8_t)((p->payload >> 8) & 0xFFu) };
    ps_dims_t dims = { (uint8_t)((p->payload >> 16) & 0xFFu), (uint8_t)((p->payload >> 24) & 0xFFu) };
    if (dims.w == 0 || dims.h == 0 || dims.w > 64 || dims.h > 64 || nb.x >= dims.w || nb.y >= dims.h ||
        arrived >= 4) {
        d->conflicts++;
        return false;
    }
    ps_coord_t me = ps_coord_from_neighbor(nb, (ps_port_t)arrived, dims);
    if (!d->known) {
        d->known = true; d->c = me; d->d = dims; d->learned_on = arrived;
        return true;
    }
    if (!ps_coord_eq(me, d->c) || dims.w != d->d.w || dims.h != d->d.h) d->conflicts++;
    return false;
}
