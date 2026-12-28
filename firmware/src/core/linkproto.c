/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
#include "picospinn/linkproto.h"

static void reset_session(ps_linkproto_t *lp, uint32_t now) {
    lp->state = PS_LS_TRAIN;
    lp->heard_peer = false;
    lp->sent_total = lp->peer_freed = 0;
    lp->freed_total = lp->advertised_freed = 0;
    lp->recv_total = 0;
    lp->rx_occupied = 0;
    lp->hello_due = true;
    lp->pending = 0;
    lp->last_progress_ms = now;
}

static void go_up(ps_linkproto_t *lp, uint32_t now) {
    lp->state = PS_LS_UP;
    lp->ups++;
    lp->sent_total = lp->peer_freed = 0;
    lp->freed_total = lp->advertised_freed = 0;
    lp->recv_total = 0;
    lp->rx_occupied = 0;
    lp->hello_due = true;              /* announce UP immediately */
    lp->last_progress_ms = now;
}

static void go_down(ps_linkproto_t *lp, uint32_t now) {
    lp->downs++;
    reset_session(lp, now);
}

void ps_lp_init(ps_linkproto_t *lp, uint32_t nonce, uint8_t port, uint8_t rx_slots, uint32_t now) {
    *lp = (ps_linkproto_t){0};
    lp->nonce = nonce;
    lp->port = port;
    lp->rx_slots = (uint8_t)(rx_slots > 63 ? 63 : (rx_slots ? rx_slots : 1));
    lp->last_rx_ms = lp->last_hello_ms = lp->last_credit_ms = now;
    reset_session(lp, now);
}

unsigned ps_lp_credits(const ps_linkproto_t *lp) {
    if (lp->state != PS_LS_UP) return 0;
    uint16_t in_flight = (uint16_t)(lp->sent_total - lp->peer_freed);
    return in_flight >= lp->peer_slots ? 0u : (unsigned)(lp->peer_slots - in_flight);
}

void ps_lp_tick(ps_linkproto_t *lp, uint32_t now) {
    if (lp->state == PS_LS_TRAIN) {
        if (now - lp->last_hello_ms >= PS_LP_HELLO_TRAIN_MS) lp->hello_due = true;
        return;
    }
    if (now - lp->last_rx_ms >= PS_LP_TIMEOUT_MS) { go_down(lp, now); return; }
    if (ps_lp_credits(lp) > 0) lp->last_progress_ms = now;
    else if (now - lp->last_progress_ms >= PS_LP_TIMEOUT_MS) { go_down(lp, now); return; }
    if (now - lp->last_hello_ms >= PS_LP_KEEPALIVE_MS) lp->hello_due = true;
}

static ps_packet_t make_hello(const ps_linkproto_t *lp) {
    uint32_t key = (PS_LP_OP_HELLO << 28) |
                   ((uint32_t)lp->state << 26) |
                   ((uint32_t)(lp->heard_peer ? 1u : 0u) << 25) |
                   ((uint32_t)(lp->port & 7u) << 22) |
                   ((uint32_t)(lp->rx_slots & 63u) << 16) |
                   (uint32_t)lp->freed_total;
    uint32_t payload = lp->state == PS_LS_UP ? (lp->nonce & 0xFFFF0000u) | lp->sent_total : lp->nonce;
    return ps_packet_make_payload(PS_PKT_NN, 0, key, payload);
}

bool ps_lp_ctrl_next(ps_linkproto_t *lp, uint32_t now, ps_packet_t *out) {
    (void)now;
    if (lp->hello_due) {
        *out = make_hello(lp);
        lp->pending = 1;
        return true;
    }
    if (lp->state == PS_LS_UP) {
        uint16_t owed = (uint16_t)(lp->freed_total - lp->advertised_freed);
        unsigned quarter = lp->rx_slots / 4u ? lp->rx_slots / 4u : 1u;
        if (owed >= quarter || (owed > 0 && now - lp->last_credit_ms >= PS_LP_CREDIT_MS)) {
            *out = ps_packet_make(PS_PKT_NN, 0, (PS_LP_OP_CREDIT << 28) | lp->freed_total);
            lp->pending = 2;
            return true;
        }
    }
    lp->pending = 0;
    return false;
}

void ps_lp_ctrl_sent(ps_linkproto_t *lp, uint32_t now) {
    if (lp->pending == 1) {
        lp->hello_due = false;
        lp->last_hello_ms = now;
        if (lp->state == PS_LS_UP) { lp->advertised_freed = lp->freed_total; lp->last_credit_ms = now; }
    } else if (lp->pending == 2) {
        lp->advertised_freed = lp->freed_total;
        lp->last_credit_ms = now;
    }
    if (lp->pending) lp->ctrl_tx++;
    lp->pending = 0;
}

/* Accept a cumulative freed count only if it does not free more than was sent. */
static void take_freed(ps_linkproto_t *lp, uint16_t freed, uint32_t now) {
    uint16_t adv = (uint16_t)(freed - lp->peer_freed);
    uint16_t in_flight = (uint16_t)(lp->sent_total - lp->peer_freed);
    if (adv > in_flight) { lp->stale_credit++; return; }
    if (adv) { lp->peer_freed = freed; lp->last_progress_ms = now; }
}

ps_lp_event_t ps_lp_rx(ps_linkproto_t *lp, const ps_packet_t *p, uint32_t now) {
    lp->last_rx_ms = now;
    if (ps_lp_is_link_ctrl(p)) {
        uint32_t op = p->key >> 28;
        if (op == PS_LP_OP_COORD) return PS_LP_RX_COORD;
        lp->ctrl_rx++;
        if (op == PS_LP_OP_CREDIT) {
            if (lp->state == PS_LS_UP) take_freed(lp, (uint16_t)(p->key & 0xFFFFu), now);
            return PS_LP_RX_CONTROL;
        }
        /* HELLO */
        ps_link_state_t sstate = (ps_link_state_t)((p->key >> 26) & 3u);
        bool sheard = ((p->key >> 25) & 1u) != 0;
        lp->peer_port = ps_lp_sender_port(p);
        lp->peer_slots = (uint8_t)((p->key >> 16) & 63u);
        if (lp->state == PS_LS_UP && sstate == PS_LS_UP) {
            take_freed(lp, (uint16_t)(p->key & 0xFFFFu), now);
            /* resync: packets the peer sent before this HELLO that we never saw */
            uint16_t peer_sent = (uint16_t)(p->payload & 0xFFFFu);
            uint16_t missing = (uint16_t)(peer_sent - lp->recv_total);
            if (missing && missing <= 63u) {
                lp->lost_in_transit += missing;
                lp->freed_total = (uint16_t)(lp->freed_total + missing);
                lp->recv_total = peer_sent;
            }
            return PS_LP_RX_CONTROL;
        }
        if (sstate != PS_LS_UP) {           /* TRAIN HELLOs carry the full nonce */
            lp->peer_nonce = p->payload;
            lp->looped = (lp->peer_nonce == lp->nonce);
        }
        if (lp->state == PS_LS_UP) go_down(lp, now);   /* peer restarted: retrain */
        if (!lp->heard_peer) { lp->heard_peer = true; lp->hello_due = true; }
        if (sheard) { go_up(lp, now); return PS_LP_RX_LINK_UP; }
        return PS_LP_RX_CONTROL;
    }
    /* application data */
    ps_lp_event_t ev = PS_LP_RX_DATA;
    if (lp->state != PS_LS_UP) {
        if (!lp->heard_peer) { lp->dropped_not_up++; return PS_LP_RX_DROPPED; }
        go_up(lp, now);                      /* missed the peer's UP HELLO; it is clearly up */
        ev = PS_LP_RX_DATA;
    }
    lp->recv_total++;
    if (lp->rx_occupied >= lp->rx_slots) {
        lp->rx_overflow++;
        lp->freed_total++;                   /* the slot was never used: return the credit */
        return PS_LP_RX_DROPPED;
    }
    lp->rx_occupied++;
    return ev;
}

void ps_lp_rx_freed(ps_linkproto_t *lp) {
    if (lp->rx_occupied) lp->rx_occupied--;
    lp->freed_total++;
}

void ps_lp_data_sent(ps_linkproto_t *lp, uint32_t now) {
    (void)now;
    lp->sent_total++;
}
