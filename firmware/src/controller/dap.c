/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * CMSIS-DAP v2 on the tile controller (docs/08 §4.4): a vendor-class bulk interface that
 * OpenOCD (and other CMSIS-DAP hosts) use as an SWD probe. It drives the SWD wires of one
 * node at a time; `!dap N` on the controller console chooses which (default (0,0)).
 *
 * Commands: Info, HostStatus, Connect, Disconnect, TransferConfigure, Transfer,
 * TransferBlock, TransferAbort, WriteABORT, Delay, ResetTarget, SWJ_Pins, SWJ_Clock,
 * SWJ_Sequence, SWD_Configure, SWD_Sequence, ExecuteCommands. SWD only (no JTAG, SWO, UART).
 * AP reads are posted on the wire; as in ARM's reference firmware, each read returns the
 * previous one's value and a final RDBUFF read collects the last. A DP write to TARGETSEL
 * (address 0xC) is sent without checking an ACK, since multidrop targets give none.
 */
#include <string.h>
#include "pico/stdlib.h"
#include "pico/unique_id.h"
#include "tusb.h"
#include "swd.h"
#include "dap.h"

#define PKT 64u
#define ITF 0                    /* vendor interface index */

enum {
    ID_INFO = 0x00, ID_HOST_STATUS = 0x01, ID_CONNECT = 0x02, ID_DISCONNECT = 0x03, ID_TRANSFER_CONFIGURE = 0x04,
    ID_TRANSFER = 0x05, ID_TRANSFER_BLOCK = 0x06, ID_TRANSFER_ABORT = 0x07, ID_WRITE_ABORT = 0x08, ID_DELAY = 0x09,
    ID_RESET_TARGET = 0x0A, ID_SWJ_PINS = 0x10, ID_SWJ_CLOCK = 0x11, ID_SWJ_SEQUENCE = 0x12, ID_SWD_CONFIGURE = 0x13,
    ID_SWD_SEQUENCE = 0x1D, ID_EXECUTE_COMMANDS = 0x7F, ID_INVALID = 0xFF,
};
#define DAP_OK 0x00
#define DAP_ERROR 0xFF

static unsigned node;                 /* which node's SWDIO the probe drives */
static uint16_t wait_retry = 100, match_retry = 100;
static uint32_t match_mask;
static uint32_t packets, transfers;
static const char *const NODE_NAME[4] = { "(0,0)", "(1,0)", "(0,1)", "(1,1)" };

void dap_select(unsigned n) { if (n < 4) node = n; }
unsigned dap_selected(void) { return node; }
void dap_stats(uint32_t *p, uint32_t *t) { *p = packets; *t = transfers; }

static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static void wr32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

/* one transfer with WAIT retries */
static uint32_t xfer(uint32_t req, uint32_t *data) {
    uint32_t apndp = req & 1u, rnw = (req >> 1) & 1u, a = req & 0xCu, ack;
    if (!apndp && !rnw && a == 0xCu) { swd_raw_targetsel(*data); return 1u; }   /* TARGETSEL: no ACK */
    for (uint32_t t = 0;; t++) {
        ack = swd_raw_xfer(apndp, rnw, a, data);
        if (ack != 2u || t >= wait_retry) return ack;
    }
}

static int info(const uint8_t *req, uint8_t *res) {
    static const char *const str[] = { 0, "PicoSpinn", "PicoSpinn tile controller CMSIS-DAP", 0, "2.1.1", "Raspberry Pi", "RP2350",
                                       "PicoSpinn", "Breadboard tile", "C3" };
    uint8_t id = req[1];
    res[0] = ID_INFO;
    char serial[17];
    const char *s = 0;
    if (id >= 1 && id <= 9) {
        s = str[id];
        if (id == 3) { pico_get_unique_board_id_string(serial, sizeof serial); s = serial; }
        size_t n = strlen(s) + 1;
        res[1] = (uint8_t)n; memcpy(res + 2, s, n);
        return (int)(2 + n);
    }
    switch (id) {
    case 0xF0: res[1] = 1; res[2] = 0x01; return 3;                      /* capabilities: SWD */
    case 0xFE: res[1] = 1; res[2] = 1; return 3;                         /* packet count */
    case 0xFF: res[1] = 2; res[2] = PKT & 0xFF; res[3] = PKT >> 8; return 4;   /* packet size */
    default: res[1] = 0; return 2;
    }
}

/* DAP_Transfer: returns response length; *used gets the request bytes consumed */
static int transfer(const uint8_t *req, uint8_t *res, int *used) {
    unsigned count = req[2], done = 0;
    const uint8_t *q = req + 3;
    uint8_t *r = res + 3;
    uint32_t ack = 1u;
    bool post_read = false, check_write = false;
    swd_raw_pick(node);
    for (; done < count; done++) {
        uint32_t rq = *q++;
        if (rq & 0x80u) { ack = 7u; break; }                              /* timestamps: not supported */
        if (rq & 0x02u) {                                                  /* read */
            if (rq & 0x10u) {                                              /* read until it matches */
                uint32_t want = rd32(q); q += 4;
                if (post_read) { uint32_t d; ack = xfer(0x0Eu, &d); post_read = false; if (ack != 1u) break; }  /* RDBUFF */
                uint32_t v = 0; unsigned tries = 0;
                do {
                    if (rq & 1u) { ack = xfer(rq & 0x0Fu, &v); if (ack != 1u) break; }   /* AP: post */
                    ack = xfer((rq & 1u) ? 0x0Eu : (rq & 0x0Fu), &v);
                    if (ack != 1u) break;
                } while ((v & match_mask) != want && ++tries < match_retry);
                if (ack != 1u) break;
                if ((v & match_mask) != want) { ack |= 0x10u; break; }
                continue;
            }
            uint32_t v = 0;
            if (rq & 1u) {                                                 /* AP read: posted */
                if (!post_read) { ack = xfer(rq & 0x0Fu, &v); if (ack != 1u) break; post_read = true; }
                else { ack = xfer(rq & 0x0Fu, &v); if (ack != 1u) break; wr32(r, v); r += 4; }
            } else {                                                       /* DP read */
                if (post_read) { ack = xfer(0x0Eu, &v); if (ack != 1u) break; wr32(r, v); r += 4; post_read = false; }
                ack = xfer(rq & 0x0Fu, &v); if (ack != 1u) break;
                wr32(r, v); r += 4;
            }
            check_write = false;
        } else {                                                           /* write */
            if (post_read) { uint32_t v; ack = xfer(0x0Eu, &v); if (ack != 1u) break; wr32(r, v); r += 4; post_read = false; }
            uint32_t v = rd32(q); q += 4;
            if (rq & 0x20u) { match_mask = v; ack = 1u; continue; }       /* set match mask */
            ack = xfer(rq & 0x0Fu, &v);
            if (ack != 1u) break;
            check_write = true;
        }
    }
    /* skip the rest of the request on an error, so ExecuteCommands keeps its place */
    for (unsigned k = done + (done < count ? 1u : 0u); k < count; k++) {
        uint32_t rq = *q++;
        if (!(rq & 0x02u) || (rq & 0x10u)) q += 4;
    }
    if (ack == 1u && post_read) { uint32_t v; ack = xfer(0x0Eu, &v); if (ack == 1u) { wr32(r, v); r += 4; } }
    else if (ack == 1u && check_write) { uint32_t v; ack = xfer(0x0Eu, &v); }
    transfers += done;
    res[0] = ID_TRANSFER; res[1] = (uint8_t)done; res[2] = (uint8_t)ack;
    *used = (int)(q - req);
    return (int)(r - res);
}

static int transfer_block(const uint8_t *req, uint8_t *res, int *used) {
    unsigned count = (unsigned)req[2] | (unsigned)req[3] << 8, done = 0;
    uint32_t rq = req[4], ack = 1u;
    const uint8_t *q = req + 5;
    uint8_t *r = res + 4;
    swd_raw_pick(node);
    if (rq & 0x02u) {                                                      /* reads */
        uint32_t v = 0;
        if (rq & 1u) { ack = xfer(rq & 0x0Fu, &v); }                       /* AP: first read is posted */
        for (; ack == 1u && done < count; done++) {
            uint32_t a = (rq & 1u) ? ((done + 1 == count) ? 0x0Eu : (rq & 0x0Fu)) : (rq & 0x0Fu);
            ack = xfer(a, &v);
            if (ack != 1u) break;
            wr32(r, v); r += 4;
        }
        *used = 5;
    } else {
        for (; done < count; done++) {
            uint32_t v = rd32(q); q += 4;
            ack = xfer(rq & 0x0Fu, &v);
            if (ack != 1u) break;
        }
        if (ack == 1u) { uint32_t v; ack = xfer(0x0Eu, &v); }
        *used = 5 + 4 * (int)count;
    }
    transfers += done;
    res[0] = ID_TRANSFER_BLOCK; res[1] = (uint8_t)done; res[2] = (uint8_t)(done >> 8); res[3] = (uint8_t)ack;
    return (int)(r - res);
}

static int command(const uint8_t *req, int len, uint8_t *res, int *used);

static int execute(const uint8_t *req, int len, uint8_t *res, int *used) {
    unsigned n = req[1];
    int qi = 2, ri = 2;
    res[0] = ID_EXECUTE_COMMANDS; res[1] = (uint8_t)n;
    for (unsigned k = 0; k < n && qi < len; k++) {
        int u = 0;
        ri += command(req + qi, len - qi, res + ri, &u);
        qi += u;
    }
    *used = qi;
    return ri;
}

static int command(const uint8_t *req, int len, uint8_t *res, int *used) {
    *used = 1;
    switch (req[0]) {
    case ID_INFO: *used = 2; return info(req, res);
    case ID_HOST_STATUS: *used = 3; res[0] = req[0]; res[1] = DAP_OK; return 2;
    case ID_CONNECT: *used = 2; res[0] = req[0]; res[1] = (req[1] == 0 || req[1] == 1) ? 1 : 0; swd_raw_pick(node); return 2;
    case ID_DISCONNECT: res[0] = req[0]; res[1] = DAP_OK; return 2;
    case ID_TRANSFER_CONFIGURE:
        *used = 6; wait_retry = (uint16_t)(req[2] | req[3] << 8); match_retry = (uint16_t)(req[4] | req[5] << 8);
        res[0] = req[0]; res[1] = DAP_OK; return 2;
    case ID_TRANSFER: return transfer(req, res, used);
    case ID_TRANSFER_BLOCK: return transfer_block(req, res, used);
    case ID_TRANSFER_ABORT: *used = 1; return 0;                          /* no response */
    case ID_WRITE_ABORT: {
        *used = 6; uint32_t v = rd32(req + 2); swd_raw_pick(node);
        uint32_t ack = xfer(0x00u, &v);                                    /* DP write, address 0: ABORT */
        res[0] = req[0]; res[1] = ack == 1u ? DAP_OK : DAP_ERROR; return 2;
    }
    case ID_DELAY: *used = 3; busy_wait_us((uint32_t)(req[1] | req[2] << 8)); res[0] = req[0]; res[1] = DAP_OK; return 2;
    case ID_RESET_TARGET: res[0] = req[0]; res[1] = DAP_OK; res[2] = 0; return 3;   /* no device-specific reset */
    case ID_SWJ_PINS: *used = 7; swd_raw_pick(node); res[0] = req[0]; res[1] = (uint8_t)swd_raw_pins(); return 2;
    case ID_SWJ_CLOCK: *used = 5; swd_set_khz(rd32(req + 1) / 1000u); res[0] = req[0]; res[1] = DAP_OK; return 2;
    case ID_SWJ_SEQUENCE: {
        unsigned n = req[1] ? req[1] : 256u;
        *used = 2 + (int)((n + 7) / 8);
        swd_raw_pick(node); swd_raw_seq_out(req + 2, n);
        res[0] = req[0]; res[1] = DAP_OK; return 2;
    }
    case ID_SWD_CONFIGURE: *used = 2; res[0] = req[0]; res[1] = (req[1] & 0x03u) == 0 ? DAP_OK : DAP_ERROR; return 2;
    case ID_SWD_SEQUENCE: {
        unsigned nseq = req[1];
        int qi = 2, ri = 2;
        swd_raw_pick(node);
        for (unsigned k = 0; k < nseq; k++) {
            uint8_t info_b = req[qi++];
            unsigned n = (info_b & 0x3Fu) ? (info_b & 0x3Fu) : 64u, nb = (n + 7) / 8;
            if (info_b & 0x80u) { swd_raw_seq_in(res + ri, n); ri += (int)nb; }
            else { swd_raw_seq_out(req + qi, n); qi += (int)nb; }
        }
        *used = qi;
        res[0] = req[0]; res[1] = DAP_OK; return ri;
    }
    case ID_EXECUTE_COMMANDS: return execute(req, len, res, used);
    default: res[0] = ID_INVALID; return 1;
    }
}

/* ---------------------------------------------------------------- USB */
static volatile uint16_t rx_len[8];
static volatile uint8_t rx_head, rx_tail;

void tud_vendor_rx_cb(uint8_t itf, uint8_t const *buffer, uint16_t bufsize) {
    (void)itf; (void)buffer;
    if ((uint8_t)(rx_head - rx_tail) < 8) rx_len[rx_head++ & 7u] = bufsize;
}

void dap_task(void) {
    while (rx_tail != rx_head) {
        uint16_t n = rx_len[rx_tail & 7u];
        uint8_t req[PKT], res[PKT * 2];
        if (n > PKT) n = PKT;
        uint32_t got = tud_vendor_n_read(ITF, req, n);
        rx_tail++;
        if (!got) continue;
        int used = 0;
        int rl = command(req, (int)got, res, &used);
        packets++;
        if (rl > 0) {
            if (rl > (int)PKT) rl = PKT;
            tud_vendor_n_write(ITF, res, (uint32_t)rl);
            tud_vendor_n_write_flush(ITF);
        }
    }
}

const char *dap_node_name(void) { return NODE_NAME[node]; }
