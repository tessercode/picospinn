/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "check.h"
#include "picospinn/coords.h"

static const ps_dims_t DIMS[] = { {1,1}, {2,2}, {4,4}, {4,8}, {8,4}, {8,8}, {3,5}, {6,2}, {16,16} };

static void exhaustive_xy(ps_dims_t d) {
    for (uint8_t sx = 0; sx < d.w; sx++) for (uint8_t sy = 0; sy < d.h; sy++)
    for (uint8_t tx = 0; tx < d.w; tx++) for (uint8_t ty = 0; ty < d.h; ty++) {
        ps_coord_t c = { sx, sy }, dst = { tx, ty };
        unsigned hops = 0, guard = d.w + d.h + 2;
        int seen_y = 0;
        for (;;) {
            uint8_t p = ps_xy_next_port(c, dst, d);
            if (p == PS_PORT_LOCAL) break;
            if (p == PS_N || p == PS_S) seen_y = 1;
            else CHECK(!seen_y);                  /* X fully resolved before Y */
            c = ps_neighbor(c, (ps_port_t)p, d);
            if (++hops > guard) break;
        }
        CHECK(ps_coord_eq(c, dst));
        CHECK_EQ(hops, ps_torus_distance((ps_coord_t){sx, sy}, dst, d));   /* minimal */
    }
}

int main(void) {
    for (unsigned i = 0; i < sizeof DIMS / sizeof DIMS[0]; i++) {
        ps_dims_t d = DIMS[i];
        /* neighbour / opposite are inverses */
        for (uint8_t x = 0; x < d.w; x++) for (uint8_t y = 0; y < d.h; y++)
            for (int p = 0; p < 4; p++) {
                ps_coord_t c = { x, y };
                ps_coord_t n = ps_neighbor(c, (ps_port_t)p, d);
                CHECK(ps_coord_eq(ps_neighbor(n, ps_opposite((ps_port_t)p), d), c));
                CHECK(n.x < d.w && n.y < d.h);
            }
        exhaustive_xy(d);
    }
    ps_dims_t d44 = { 4, 4 }, d22 = { 2, 2 };
    /* wrap */
    CHECK_EQ(ps_neighbor((ps_coord_t){3, 0}, PS_E, d44).x, 0);
    CHECK_EQ(ps_neighbor((ps_coord_t){0, 0}, PS_S, d44).y, 3);
    /* 2x2: E and W reach the same node */
    ps_coord_t o = { 0, 1 };
    CHECK(ps_coord_eq(ps_neighbor(o, PS_E, d22), ps_neighbor(o, PS_W, d22)));
    CHECK(ps_coord_eq(ps_neighbor(o, PS_N, d22), ps_neighbor(o, PS_S, d22)));
    /* tie-break on even rings goes + */
    CHECK_EQ(ps_xy_next_port((ps_coord_t){0, 0}, (ps_coord_t){2, 0}, d44), PS_E);
    CHECK_EQ(ps_xy_next_port((ps_coord_t){3, 0}, (ps_coord_t){1, 0}, d44), PS_E);
    CHECK_EQ(ps_xy_next_port((ps_coord_t){1, 1}, (ps_coord_t){1, 3}, d44), PS_N);
    CHECK_EQ(ps_xy_next_port((ps_coord_t){0, 0}, (ps_coord_t){1, 0}, d22), PS_E);
    /* shortest way round */
    CHECK_EQ(ps_xy_next_port((ps_coord_t){0, 0}, (ps_coord_t){3, 0}, d44), PS_W);
    CHECK_EQ(ps_xy_next_port((ps_coord_t){0, 0}, (ps_coord_t){0, 3}, d44), PS_S);
    CHECK_EQ(ps_xy_next_port((ps_coord_t){2, 2}, (ps_coord_t){2, 2}, d44), PS_PORT_LOCAL);

    /* through working links only: the XY choice when it is up, else another shortest-path port */
    {
        const uint8_t ALL = 0x0F, NO_E = 0x0F & ~(1u << PS_E), NO_N = 0x0F & ~(1u << PS_N);
        /* every pair and every mask: with all up it is plain XY; whatever is down, the choice is either up
         * or (when no shortest-path port is) the XY choice; and it never moves away from the destination */
        const ps_dims_t DS[] = { d22, d44, {3, 3}, {4, 2} };
        for (unsigned k = 0; k < 4; k++) {
            ps_dims_t d = DS[k];
            for (unsigned a = 0; a < (unsigned)d.w * d.h; a++) for (unsigned b = 0; b < (unsigned)d.w * d.h; b++) {
                ps_coord_t h = { (uint8_t)(a % d.w), (uint8_t)(a / d.w) }, t = { (uint8_t)(b % d.w), (uint8_t)(b / d.w) };
                uint8_t xy = ps_xy_next_port(h, t, d);
                CHECK_EQ(ps_xy_next_port_up(h, t, d, ALL), xy);
                for (uint8_t up = 0; up < 16; up++) {
                    uint8_t p = ps_xy_next_port_up(h, t, d, up);
                    if (a == b) { CHECK_EQ(p, PS_PORT_LOCAL); continue; }
                    CHECK(p == xy || (up & (1u << p)));
                    CHECK_EQ(ps_torus_distance(ps_neighbor(h, (ps_port_t)p, d), t, d) + 1, ps_torus_distance(h, t, d));
                }
            }
        }
        /* 2x2, the tile without one wrap link: each tie goes the other way round */
        CHECK_EQ(ps_xy_next_port_up((ps_coord_t){1, 0}, (ps_coord_t){0, 0}, d22, NO_E), PS_W);
        CHECK_EQ(ps_xy_next_port_up((ps_coord_t){0, 1}, (ps_coord_t){0, 0}, d22, NO_N), PS_S);
        CHECK_EQ(ps_xy_next_port_up((ps_coord_t){1, 1}, (ps_coord_t){0, 0}, d22, NO_E), PS_W);
        /* X blocked both ways: Y first, still shortest */
        CHECK_EQ(ps_xy_next_port_up((ps_coord_t){1, 1}, (ps_coord_t){0, 0}, d22, 0x0F & ~(1u << PS_E) & ~(1u << PS_W)), PS_N);
        /* 4x4, a non-tie step with its only port down: no shortest way round, so the XY choice */
        CHECK_EQ(ps_xy_next_port_up((ps_coord_t){1, 1}, (ps_coord_t){2, 1}, d44, NO_E), PS_E);
        /* ... but with a Y step to make as well, Y goes first */
        CHECK_EQ(ps_xy_next_port_up((ps_coord_t){1, 1}, (ps_coord_t){2, 2}, d44, NO_E), PS_N);
    }

    /* coordinate discovery: flood from root (0,0) over each torus; every node
     * derives its coordinate only from what arrives on its own ports */
    for (unsigned i = 0; i < sizeof DIMS / sizeof DIMS[0]; i++) {
        ps_dims_t d = DIMS[i];
        int known[16][16] = {{0}}; ps_coord_t got[16][16];
        known[0][0] = 1; got[0][0] = (ps_coord_t){0, 0};
        int changed = 1;
        while (changed) {
            changed = 0;
            for (uint8_t x = 0; x < d.w; x++) for (uint8_t y = 0; y < d.h; y++) {
                if (!known[x][y]) continue;
                for (int p = 0; p < 4; p++) {
                    ps_coord_t rx = ps_neighbor((ps_coord_t){x, y}, (ps_port_t)p, d); /* true receiver */
                    ps_port_t arrived = ps_opposite((ps_port_t)p);                 /* its local port */
                    if (known[rx.x][rx.y]) continue;
                    got[rx.x][rx.y] = ps_coord_from_neighbor(got[x][y], arrived, d);
                    known[rx.x][rx.y] = 1; changed = 1;
                }
            }
        }
        for (uint8_t x = 0; x < d.w; x++) for (uint8_t y = 0; y < d.h; y++) {
            CHECK(known[x][y]);
            CHECK(ps_coord_eq(got[x][y], (ps_coord_t){x, y}));
        }
    }
    return CHECK_DONE();
}
