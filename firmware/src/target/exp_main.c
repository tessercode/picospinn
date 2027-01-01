/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * PicoSpinn experiment firmware (picospinn_exp, the nodes' image): experiments as data.
 *
 *   core 1: links, discovery, routing, switch, and the loader      (router core)
 *   core 0: SYNC timestep, LIF neurons, stimuli, console, recording (neural core)
 *
 * An experiment is a blob (picospinn/experiment.h): populations, projections
 * and stimuli for the whole torus. The host sends it to the root over USB
 * (tools/loader/psload.py); the root floods it to every node over the links
 * (picospinn/fill.h). Every node builds its own populations and derives its
 * own routing entries from the same blob. The root then announces a global
 * start step; nodes align their step counters to the root's with TIME
 * beacons, so every node starts on the same SYNC edge.
 *
 * At power-up every node holds a synfire ring (picospinn/synfire.h) as a built-in experiment
 * (session 0), and the root starts it about 3 s after discovery, so with no host the
 * nodes run that.
 *
 * Host commands (one per line; responses start with '@', everything else is
 * the human-readable report). On any node:
 *   !info                 @info x y root|node serial straps|inventory|solo|unknown fw <version> exp <level>
 *   !links                @links div <the link rate's divider> N UP|-- S UP|-- E UP|-- W UP|--
 *   !linkdiv <d>          the links' bit rate, 50 MHz / d (3..250; the links train again) -> @linkdiv <d> bitrate <b>
 *   !linktest 1|0         start a stream of test packets on every port; stop it and report (@lt ...)
 *   !psram                @psram <bytes> used <bytes> ...; 0 without the chip
 *   !mem [0]              @mem rings <4: the most words a port's receive ring has held> of <size> | routes <in the
 *                         table> of <size> | stack <core 1> <core 0: the most bytes used> of <size> | free <bytes of
 *                         SRAM>; since start-up, or since the last "!mem 0" (the rings' marks only)
 *   !rec 0|1 [q]          stop/start streaming spikes (picospinn/recfmt.h): @s <global step> <pop> <ids,
 *                         3 hex digits each> and, for dense groups, @r <step> <pop> <64-bit mask> [<base>];
 *                         "!rec 1 q" keeps the load statistics but sends no spikes or voltages
 *                         and, if the experiment has PROBE records, the probed voltages every step:
 *                         @v <global step> <pop>.<neuron>:<v Q16.16, hex> ...
 *                         @w <global step> <pop>.<proj>.<pre>.<post>:<g, 4 hex> ...   weight probes due
 *                            at that step (WPROBE records): g 0..8000 hex is 0..1 of the weight
 *   !rec 2                the same lines into a log in this node's PSRAM instead (docs/19); "!rec 0" ends it
 *                         and says "@log <bytes>[ full [<step>]]"; refused without PSRAM. <step>: the first step
 *                         of the run (from its start) that the log does not hold whole
 *   !rec 1|2 ... f<a> t<b> x<mask>   (any of them, after the 1 or 2 and any q; docs/19, "A part of a run")
 *                         only the steps a <= step < b of the run (counted from its start; default: all of it),
 *                         and no spikes of the populations whose numbers are bits of <mask> (hex)
 *   !drain <off> [<bytes>]  a slice of that log, whole records, about <bytes> of text (at most 4096; only while
 *                         not recording): @drain begin <off> <n>, the records' text, @drain end <off> <n> crc <CRC-32
 *                         of the text> of <log bytes>. off and n count the log's bytes. A whole population's
 *                         voltages (a block) go out whole, as @V <global step> <pop> <first> <v hex> ... lines of
 *                         at most 256 neurons, however large the block is; a piece of a whole projection's weights
 *                         (WSNAP) as @WS <global step> <pop>.<proj> <first synapse> <targets> <g, 4 hex> ... lines of
 *                         at most 256 weights (ffff: no synapse there; synapse s is s / targets -> s % targets,
 *                         or s -> s when targets is 0, one-to-one)
 *   !pre begin <words> <crc>  input for this node's external populations, preloaded into its PSRAM (docs/19,
 *                         stage 3), after the experiment is built and before its start -> @pre ready; then
 *                         !pre <index> <w>... (hex, up to 16 words) -> @pre <next index>; !pre end -> @pre ok
 *                         <words> spikes <n> steps <m> (the CRC-32 of the words and their order checked) | @err pre:
 *                         <why>. The words, by step: 0x80000000 | step (from the start), then pop << 16 | neuron
 *                         for each spike. A start injects them. "!pre 0" drops them.
 *   !weights              every weight that learns on this node, as it is now (only while stopped):
 *                            @Winfo <proj> pop <pop> src <n> tgt <n> dense <0|1> n <synapses>
 *                            @W <proj> <first> <g, 4 hex> ...        (32 to a line; ffff: no synapse)
 *                            @Wend <proj> crc <CRC-32 of the weights as 16-bit little-endian>
 *                         then @weights <projections>
 * On the root:
 *   !load <id> <nwords>   start receiving a blob                      -> @ready
 *   !w <index> <w>...     up to 8 hex words at index (hex)            -> @ack <next index>
 *   !commit               check it and flood it to every node        -> @session <s> | @err <why>
 *   !start [delay]        start everywhere at root step now + delay (default 1000)  -> @start <s> <S>
 *   !stop                 stop everywhere                             -> @stop <s>
 *   !status               @status ... then one @node line per node, then @end
 * Console keys (humans): g stimulate this node's populations, x silence, r reset counters.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/unique_id.h"
#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "side_uart.h"
#include "picospinn/frame.h"
#include "picospinn/nodestats.h"
#include "picospinn/world.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/structs/busctrl.h"
#include "hardware/structs/m33.h"
#include "hardware/xip_cache.h"
#include "ws2812.pio.h"
#include "link.h"

/* NODE_COLD: what runs only at start-up, when an experiment is built, or when a console line has come.
 * It stays in flash and is read from there, as PS_COLD code (picospinn/cold.h), which frees its RAM:
 * the node has little SRAM left (docs/19). Never anything a step or the router calls, nor anything
 * that must run while the node's flash is written (the controller halts the node for that). */
#define NODE_COLD __attribute__((noinline, section(".flashdata.node_cold")))
#include "slot.h"
#include "psram.h"

#include "picospinn/packet.h"
#include "picospinn/keys.h"
#include "picospinn/linkproto.h"
#include "picospinn/disc.h"
#include "picospinn/router.h"
#include "picospinn/mcast.h"
#include "picospinn/switch.h"
#include "picospinn/traffic.h"
#include "picospinn/lif.h"
#include "picospinn/net.h"
#include "picospinn/synfire.h"
#include "picospinn/experiment.h"
#include "picospinn/recfmt.h"
#include "picospinn/fill.h"
#include "picospinn/spsc.h"
#include PICOSPINN_BOARD_HEADER
#include "../../boards/inventory.h"

#define RX_SLOTS 48u
#define MAX_NODES 64u
#define DEFAULT_START_DELAY 2000u       /* built-in experiment: announced this long after discovery, */
#define DEFAULT_START_LEAD  1000u       /* to start this many steps later */
#define BEACON_MS 1000u
#define PASS_TIMEOUT_MS 1000u
#define MAX_PASSES 6u
/* The root paces distribution: at most one FILL word per port every LOAD_GAP_US. Sent at the
 * full line rate, the flood saturates every link (each node forwards each new word on its
 * other three ports), forwarding queues overflow (`ldq drops`), words go missing and the root
 * has to run more passes, 1 s each. 40 us is ~40 % of a 5 Mbit/s link. */
#define LOAD_GAP_US 40u

/* ================================================================ shared */
static ps_spsc_t q_out;                 /* core 0 -> core 1: spike key | time phase << 32, to send */
static ps_spsc_t q_in;                  /* core 1 -> core 0: spike key | global step it was sent << 32 */
static volatile bool net_ready;         /* core 1: coordinate known */
static volatile ps_coord_t g_here;
static volatile ps_dims_t g_dims;
static volatile bool g_root;
/* PS_EXP_SELF_DIRECT: a node's own spikes reach its own net from core 0, at the end of the step they
 * were sent in (exactly when a spike sent at t is due: it lands at t + 1 + delay), not back through
 * core 1's switch. Through the switch they could come after the node had begun the next step when it
 * was catching up (a step over 1 ms) or when the same packet waited for a busy link: late, and a
 * projection inside the node with delay 0 then no longer matched the simulator. The switch still
 * routes them to the links; deliver() drops its copy for this node.
 * - Only the node's own neurons: an external population's spikes (SPK_IN2, preloaded input) carry the
 *   core bit and still come through the switch, as before.
 * - A spike the queue to core 1 has no room for (out_dropped) still reaches this node's own net; no
 *   other node gets it.
 * - A recording's report counts as spikes in, and times as intake, only what came through the switch:
 *   these are taken in within the time it gives to the neurons' update. */
#ifndef PS_EXP_SELF_DIRECT
#define PS_EXP_SELF_DIRECT 1
#endif
static int expect_x = -1, expect_y = -1;
static char serial[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
static ps_slot_t g_slot;                 /* where this node sits: the controller, carrier straps, else inventory */
/* The tile controller's answer to PS_CTRL_WHERE: this node's slot and the tile's size (-1: none yet).
 * Taken only while ask_controller waits for it: a late answer would come after the slot was settled. */
static volatile int ctrl_slot_x = -1, ctrl_slot_y = -1;
static volatile bool asking_ctrl;
static uint8_t tile_w = PS_INVENTORY_DIM_W, tile_h = PS_INVENTORY_DIM_H;   /* what the root starts discovery with */
static uint32_t node_nonce;

/* SYNC (written by core 0's interrupt, read by both cores) */
static volatile uint32_t tick_count;
static volatile uint64_t last_edge_us;
static volatile uint32_t edges;

/* SYNC edge counters kept by core 0's interrupt (defined with it below) */
static volatile uint32_t sync_glitches, sync_missed;
static bool sync_external(void);

/* time alignment (core 1 writes, core 0 reads) */
static volatile uint32_t g_offset;
static volatile bool g_aligned;

/* The blob buffers, blob_cap words each (place_memory: in PSRAM when the node has it, else in the
 * pool's SRAM). The experiment core 0 runs: core 1 writes exp_buf only while core 0 is stopped. */
static uint32_t *exp_buf, *host_buf, *fill_buf, blob_cap;
static uint8_t *fill_maps;
static volatile uint32_t exp_len;

/* core 1 -> core 0 mailbox */
/* C0_LOAD: build the net and arm it; C0_PREPARE: build it only (when the blob arrives, docs/18: a
 * large compile then happens before the start, not after it); C0_ARM: arm what C0_PREPARE built */
enum { C0_STOP = 1, C0_LOAD = 2, C0_PREPARE = 3, C0_ARM = 4 };
static volatile uint32_t c0_seq, c0_ack;
static volatile uint8_t c0_cmd;
static volatile uint32_t c0_arg;
static volatile int c0_result;

/* core 0 -> core 1 requests (root only) */
enum { RQ_COMMIT = 1, RQ_START = 2, RQ_STOP = 3 };
static volatile uint32_t rq_seq, rq_ack;
static volatile uint8_t rq;
static volatile uint32_t rq_arg;
/* host_buf: the blob from the host, read by core 1 on commit */

/* root's view of every node (core 1 writes, core 0 prints) */
typedef struct { uint8_t code, session; uint32_t value, ms; } node_rep_t;
static volatile node_rep_t reps[MAX_NODES];
enum { DIST_IDLE, DIST_SENDING, DIST_DONE, DIST_FAILED };
static volatile uint8_t dist_state, dist_pass;
static volatile uint8_t run_session;            /* root: current session; on, start step */
static volatile bool run_on;
static volatile uint32_t run_S;

static uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

/* ================================================================ core 1: router + loader */
typedef struct {
    ps_link_tx_t tx; ps_link_rx_t rx; ps_linkproto_t lp;
    bool coord_due;
    uint32_t tx_pkts, rx_pkts, parity, framing, dropped, inq_full;
    /* found the line idle while packets waited: with credits (the router core was
     * late) or without (the receiver had no free slots) */
    uint32_t idle_late, idle_credit;
    uint32_t errors_before_up;          /* framing/parity before the link first came up (power-on noise) */
    bool was_up;
    /* TIME beacon to send ahead of the data queues, only while fresh */
    ps_packet_t time_pkt; bool time_pending; uint32_t time_tick, time_stale;
    uint32_t rxstall;                   /* the receiver stalled on a full RX FIFO (PIO FDEBUG) */
    /* link test (!linktest): full-rate test packets with sequence numbers and checked payloads */
    uint32_t lt_seq, lt_tx, lt_rx, lt_lost, lt_bad, lt_dup, lt_next; bool lt_synced;   /* dup: unused */
    uint32_t lt_base[4];                /* framing, parity, overflow, rxstall at the start */
} port_t;

/* link clock: bit rate = 50 MHz / link_div (whole dividers of the 150 MHz system clock: no jitter) */
#define LINK_DIV_DEFAULT 10u      /* 5 Mbit/s: soaked clean (test log 2026-11-13) */
static volatile uint32_t link_div = LINK_DIV_DEFAULT, req_link_div;
static uint32_t link_bitrate(uint32_t div) { return 50000000u / div; }
/* link test control (core 0 asks, core 1 acts) */
static volatile uint8_t lt_req;          /* 1 start, 2 stop */
static volatile bool lt_on;
static volatile uint32_t lt_t0_ms, lt_t1_ms;
#define PS_NN_LINKTEST 8u
static inline uint32_t lt_payload(uint32_t seq) { return ps_hash32(seq * 0x9E3779B9u + 0x1234567u); }

/* router-core loop timing over the recording window (core 0 asks for a reset) */
static volatile bool c1_stats_reset;
static volatile uint32_t c1_loop_max, c1_loops; static volatile uint64_t c1_loop_sum;
static uint32_t port_base[PS_NUM_MESH_PORTS][7];
static uint32_t cache_base[2];                          /* router cache hits, misses at the reset */
/* !rtbench: router lookup cost on the hardware (core 1 runs it, core 0 prints) */
static volatile bool rtb_req;
static volatile uint32_t rtb_hit, rtb_miss, rtb_route, rtb_keys;       /* tx, idle_late, idle_credit, framing, parity, overflow, rxstall */

/* first in RAM (boards/rings_first.ld), where their alignment (to a ring's size) costs no padding */
static uint32_t rings[PS_NUM_MESH_PORTS][PS_LINK_RING_WORDS] __attribute__((aligned(PS_LINK_RING_WORDS * 4), section(".link_rings")));
static port_t ports[PS_NUM_MESH_PORTS];
static ps_disc_t disc;
static ps_router_t router;
static ps_switch_t sw;
static uint32_t monitor_rx, inject_full;

/* per-port loader queues: FILL words and beacons, sent after the switch's traffic */
#define LDQ 64u
typedef struct { ps_packet_t q[LDQ]; uint16_t head, tail; uint32_t drops; } ldq_t;
static ldq_t ldq[PS_NUM_MESH_PORTS];
static unsigned ldq_space(const ldq_t *q) { return LDQ - (uint16_t)(q->tail - q->head); }
static bool ldq_push(ldq_t *q, const ps_packet_t *p) {
    if (!ldq_space(q)) { q->drops++; return false; }
    q->q[q->tail++ % LDQ] = *p; return true;
}
static bool ldq_push_front(ldq_t *q, const ps_packet_t *p) {      /* beacons jump the queue */
    if (!ldq_space(q)) { q->drops++; return false; }
    q->head--; q->q[q->head % LDQ] = *p; return true;
}
static bool port_up(int p) { return ports[p].lp.state == PS_LS_UP; }

/* loader packets received, handled in the main loop (never inside service_port) */
typedef struct { ps_packet_t p; uint8_t port; uint32_t since_edge_us; } ldrx_t;
static ldrx_t ldrx[64]; static uint16_t ldrx_head, ldrx_tail; static uint32_t ldrx_drops;

/* loader state */
static ps_fill_t fill;                                   /* into fill_buf */
static ps_timesync_t ts;
static uint16_t beacon_seen; static uint32_t beacon_seen_ms; static bool beacon_any;
static bool running; static uint8_t running_session; static uint32_t running_S;  /* what core 0 runs */
static bool exp_valid;                                   /* exp_buf holds a checked blob */
static uint32_t ld_reports_sent, ld_reports_lost, starts;
/* root */
static uint16_t beacon_seq;
static uint32_t next_beacon_ms, last_time_tick = 0xFFFFFFFFu;
static uint32_t dist_cursor[PS_NUM_MESH_PORTS], dist_pass_done_ms, dist_len;
static uint64_t dist_next_us[PS_NUM_MESH_PORTS];
static bool default_pending; static uint32_t default_at;

static void deliver(void *ctx, const ps_packet_t *p, uint8_t arrived, uint8_t bits) {
    (void)ctx;
    if ((bits & PS_OUT_NEURAL) && PS_EXP_SELF_DIRECT && arrived == PS_PORT_LOCAL && ps_pkt_type(p) == PS_PKT_MC &&
        !ps_mc_core(p->key) && ps_key_x(p->key) == g_here.x && ps_key_y(p->key) == g_here.y)
        bits &= (uint8_t)~PS_OUT_NEURAL;                  /* this node's own spike: core 0 took it in already */
    if (bits & PS_OUT_NEURAL) {
        /* Decode the time phase now, on arrival, against the real current step (the
         * step the latest SYNC edge started): the spike's age is then only the
         * sender's lag plus the link delay, however far behind the neural core is. */
        uint32_t real_g = tick_count - 1u + g_offset;
        uint32_t sent_g = real_g - ps_tphase_age(real_g, ps_pkt_tphase(p));
        ps_spsc_push64(&q_in, p->key | ((uint64_t)sent_g << 32));
    }
    if (bits & PS_OUT_MONITOR) {
        monitor_rx++;
        if (ps_pkt_type(p) == PS_PKT_P2P && ps_p2p_port(p->key) == PS_SVC_LOADER && disc.known) {
            ps_coord_t f = ps_ld_from(p);
            if (f.x < disc.d.w && f.y < disc.d.h) {
                volatile node_rep_t *r = &reps[ps_node_index(f, disc.d)];
                r->code = ps_ld_code(p); r->session = ps_ld_session(p); r->value = ps_ld_value(p); r->ms = now_ms();
            }
        }
    }
}

static volatile bool routes_short;  /* the experiment needs more routes here than the table holds: exp_build refuses it */
static void build_routes(void) {   /* (in RAM: the router calls it, once, when the node learns where it is) */
    ps_rt_init(&router);
    /* (-1 with the table full: it was the table. A blob that names a node outside the torus also gives -1, which
     * is not the table's doing and is left to the build) */
    routes_short = exp_valid && disc.known && ps_exp_build_routes(exp_buf, disc.c, &router) < 0 && router.n_entries >= PS_RT_MAX_ENTRIES;
    ps_rt_compile(&router);
}

static void service_port(int p, uint32_t now) {
    port_t *pt = &ports[p]; ps_linkproto_t *lp = &pt->lp;
    uint32_t stall_bit = 1u << (PIO_FDEBUG_RXSTALL_LSB + pt->rx.sm);
    if (pt->rx.pio->fdebug & stall_bit) { pt->rxstall++; pt->rx.pio->fdebug = stall_bit; }   /* write 1 to clear */
    if (lp->state == PS_LS_UP && ps_link_tx_idle(&pt->tx) &&
        (ps_sw_out_peek(&sw, (uint8_t)p) != 0 || ldq[p].head != ldq[p].tail)) {
        if (ps_lp_can_send(lp)) pt->idle_late++; else pt->idle_credit++;
    }
    ps_lp_tick(lp, now);
    ps_packet_t pk;
    if (ps_lp_ctrl_next(lp, now, &pk) && ps_link_tx_try_send(&pt->tx, &pk)) ps_lp_ctrl_sent(lp, now);
    if (pt->coord_due && disc.known && lp->state == PS_LS_UP) {
        pk = ps_disc_packet(&disc, (uint8_t)p);
        if (ps_link_tx_try_send(&pt->tx, &pk)) pt->coord_due = false;
    }
    if (pt->time_pending) {                               /* TIME first, and only while fresh */
        if (pt->time_tick != tick_count || time_us_64() - last_edge_us > 300u || lp->state != PS_LS_UP) {
            pt->time_pending = false; pt->time_stale++;
        } else if (ps_lp_can_send(lp) && ps_link_tx_try_send(&pt->tx, &pt->time_pkt)) {
            pt->time_pending = false; ps_lp_data_sent(lp, now); pt->tx_pkts++;
        }
    }
    const ps_packet_t *op;
    while (ps_lp_can_send(lp) && (op = ps_sw_out_peek(&sw, (uint8_t)p)) != 0) {
        if (!ps_link_tx_try_send(&pt->tx, op)) break;
        ps_sw_out_pop(&sw, (uint8_t)p); ps_lp_data_sent(lp, now); pt->tx_pkts++;
    }
    ldq_t *lq = &ldq[p];
    if (lp->state != PS_LS_UP) lq->head = lq->tail;              /* nothing queues for a dead link */
    while (lq->head != lq->tail && ps_lp_can_send(lp)) {
        if (!ps_link_tx_try_send(&pt->tx, &lq->q[lq->head % LDQ])) break;
        lq->head++; ps_lp_data_sent(lp, now); pt->tx_pkts++;
    }
    while (lt_on && lp->state == PS_LS_UP && ps_lp_can_send(lp)) {     /* link test: fill the line */
        uint32_t seq = pt->lt_seq & 0xFFFFFFu;
        ps_packet_t tp = (seq & 1u) ? ps_packet_make(PS_PKT_NN, 0, (PS_NN_LINKTEST << 28) | seq)
                                    : ps_packet_make_payload(PS_PKT_NN, 0, (PS_NN_LINKTEST << 28) | seq, lt_payload(seq));
        if (!ps_link_tx_try_send(&pt->tx, &tp)) break;
        ps_lp_data_sent(lp, now); pt->lt_seq++; pt->lt_tx++;
    }
    for (unsigned got = 0; got < 8u; got++) {           /* at most 8 per pass: keep every port's TX fed */
        unsigned nb;
        ps_rx_event_t ev = ps_link_rx_poll(&pt->rx, &pk, &nb);
        if (ev == PS_RX_NONE) break;
        if (lp->state == PS_LS_UP) pt->was_up = true;
        if (ev == PS_RX_FRAMING) { if (pt->was_up) pt->framing++; else pt->errors_before_up++; continue; }
        if (!ps_packet_parity_ok(&pk)) { if (pt->was_up) pt->parity++; else pt->errors_before_up++; continue; }
        uint32_t ups = lp->ups;
        ps_lp_event_t le = ps_lp_rx(lp, &pk, now);
        if (lp->ups != ups) pt->coord_due = disc.known;
        if (le == PS_LP_RX_COORD) {
            if (ps_disc_on_coord(&disc, (uint8_t)p, &pk)) {
                build_routes();
                ps_sw_set_node(&sw, disc.c, disc.d);
                g_here = disc.c; g_dims = disc.d; g_root = disc.root;
                __atomic_store_n(&net_ready, true, __ATOMIC_RELEASE);
                for (int q = 0; q < PS_NUM_MESH_PORTS; q++) ports[q].coord_due = true;
            }
        } else if (le == PS_LP_RX_DATA) {
            pt->rx_pkts++;
            if (ps_pkt_type(&pk) == PS_PKT_NN && ps_nn_op(&pk) == PS_NN_LINKTEST) {
                uint32_t seq = pk.key & 0xFFFFFFu;
                bool want_payload = (seq & 1u) == 0;
                if (want_payload != ps_pkt_has_payload(&pk) || (want_payload && pk.payload != lt_payload(seq))) pt->lt_bad++;
                if (!pt->lt_synced) pt->lt_synced = true;
                else if (seq != pt->lt_next) {
                    uint32_t gap = (seq - pt->lt_next) & 0xFFFFFFu;
                    /* a small forward gap is lost packets; anything else is a damaged sequence
                     * number that slipped past parity (counted as bad, then resynchronised) */
                    if (gap < 64u) pt->lt_lost += gap; else pt->lt_bad++;
                }
                pt->lt_next = (seq + 1u) & 0xFFFFFFu;
                pt->lt_rx++;
                ps_lp_rx_freed(lp);
            } else if (ps_is_loader(&pk)) {
                if ((uint16_t)(ldrx_tail - ldrx_head) < 64u) {
                    ldrx[ldrx_tail % 64u] = (ldrx_t){ pk, (uint8_t)p, (uint32_t)(time_us_64() - last_edge_us) };
                    ldrx_tail++;
                }
                else ldrx_drops++;
                ps_lp_rx_freed(lp);                                  /* not queued in the switch */
            } else if (!ps_sw_input(&sw, (uint8_t)p, &pk)) { pt->inq_full++; ps_lp_rx_freed(lp); }
        } else if (le == PS_LP_RX_DROPPED) pt->dropped++;
    }
}

static void service_links(void) {
    uint32_t now = now_ms();
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) service_port(p, now);
    uint64_t sk;                                          /* spikes from the neural core, phase-stamped */
    while (sw.node_known && ps_spsc_peek64(&q_out, &sk)) {
        ps_packet_t pk = ps_packet_make(PS_PKT_MC, (uint8_t)(sk >> 32), (uint32_t)sk);
        if (!ps_sw_inject(&sw, &pk)) { inject_full++; break; }
        ps_spsc_drop(&q_out);
    }
    uint8_t freed[4] = {0, 0, 0, 0}, up = 0;
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) if (port_up(p)) up |= (uint8_t)(1u << p);
    ps_sw_set_up(&sw, up);                                /* no waiting on, or routing into, a dead link */
    ps_sw_step(&sw, now, freed);
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) while (freed[p]--) ps_lp_rx_freed(&ports[p].lp);
}

static void prep_poll(void);
/* Ask core 0 to do something and wait for it, keeping the links serviced. A command still
 * outstanding (prepare_local's) is finished first. */
static int c0_call(uint8_t cmd, uint32_t arg) {
    while (__atomic_load_n(&c0_ack, __ATOMIC_ACQUIRE) != c0_seq) service_links();
    prep_poll();
    c0_cmd = cmd; c0_arg = arg;
    uint32_t s = c0_seq + 1u;
    __atomic_store_n(&c0_seq, s, __ATOMIC_RELEASE);
    while (__atomic_load_n(&c0_ack, __ATOMIC_ACQUIRE) != s) service_links();
    return c0_result;
}

static void report(uint8_t code, uint8_t session, uint32_t value) {
    if (!disc.known) return;
    if (disc.root) {                                      /* the root's own entry */
        volatile node_rep_t *r = &reps[ps_node_index(disc.c, disc.d)];
        r->code = code; r->session = session; r->value = value; r->ms = now_ms();
        return;
    }
    ps_packet_t pk = ps_ld_report(code, session, disc.c, value);
    if (ps_sw_inject(&sw, &pk)) ld_reports_sent++; else ld_reports_lost++;
}

static void stop_local(void) {
    if (running) { c0_call(C0_STOP, 0); running = false; }
}

/* The session whose net core 0 holds built and not yet run (prepare_local), or 0xFF; and one being
 * built now (prep_session, while prep_seq is not acknowledged). */
static uint8_t prepared = 0xFFu, prep_session = 0xFFu;
static uint32_t prepared_crc, prep_crc;                  /* and which blob: its CRC (word 4), a session number being 4 bits */
static bool preparing; static uint32_t prep_seq;
static volatile bool net_ran, net_learns;               /* core 0: the net has run since it was built; it has projections that learn */
static volatile bool weights_read, prep_again;          /* core 0: its weights have been read (!weights) since it ran; so prepare now */

/* The blob of the session at hand, built now: a net with many compiled synapses takes a while
 * (docs/18), and the start must not wait for it, or the node would begin behind the others.
 * Asynchronous: core 1 goes on (links, the loader, beacons) and prep_poll says LOADED when core 0
 * has built it, so the host's wait for every node covers the build. Returns whether it began one
 * (else the caller says LOADED itself). Not while something runs, nor over a net that has run and
 * learns: its weights stay to be read (!weights) until the next start, which then builds, as before. */
static bool prepare_local(void) {
    if (running || !fill.complete) return false;
    if ((prepared == fill.session && prepared_crc == fill_buf[4]) || (preparing && prep_session == fill.session && prep_crc == fill_buf[4]))
        return preparing;
    if (net_ran && net_learns && !weights_read) return false;   /* its weights not read yet: kept (prepared once they are) */
    while (__atomic_load_n(&c0_ack, __ATOMIC_ACQUIRE) != c0_seq) service_links();
    prep_poll();
    prepared = 0xFFu;
    memcpy(exp_buf, fill_buf, fill.need * 4u);           /* (core 0 is idle: nothing runs) */
    exp_len = fill.need; exp_valid = true;
    build_routes();
    c0_cmd = C0_PREPARE; c0_arg = 0;
    prep_seq = c0_seq + 1u; prep_session = fill.session; prep_crc = fill_buf[4]; preparing = true;
    __atomic_store_n(&c0_seq, prep_seq, __ATOMIC_RELEASE);
    return true;
}
/* Core 0 has finished prepare_local's build: LOADED (a build that failed says so at the start, which
 * builds again, as before docs/18). */
static void prep_poll(void) {
    if (!preparing || __atomic_load_n(&c0_ack, __ATOMIC_ACQUIRE) != prep_seq) return;
    preparing = false;
    if (!fill.complete || fill.session != prep_session || fill_buf[4] != prep_crc) return;   /* replaced meanwhile */
    if (c0_result == PS_EXP_OK) { prepared = prep_session; prepared_crc = prep_crc; }
    report(PS_LD_LOADED, prep_session, ps_exp_id(fill_buf));
}

/* Run the blob of `session` from global step S (stop whatever runs now). */
static void start_local(uint8_t session, uint32_t S) {
    if (running && running_session == session && running_S == S) { report(PS_LD_RUNNING, session, S); return; }
    if (!fill.complete || fill.session != session) { report(PS_LD_EMPTY, session, 0); return; }
    if (!ts.aligned) { report(PS_LD_ERROR, session, PS_LD_ERR_NOT_ALIGNED); return; }
    if (preparing) {                                       /* being built: wait for it */
        while (__atomic_load_n(&c0_ack, __ATOMIC_ACQUIRE) != prep_seq) service_links();
        prep_poll();
    }
    if (!running && prepared == session && prepared_crc == fill_buf[4]) {   /* built when it arrived: only to arm */
        prepared = 0xFFu;
        c0_call(C0_ARM, S);
        running = true; running_session = session; running_S = S; starts++;
        report(PS_LD_RUNNING, session, S);
        return;
    }
    prepared = 0xFFu;
    c0_call(C0_STOP, 0); running = false;
    memcpy(exp_buf, fill_buf, fill.need * 4u);
    exp_len = fill.need; exp_valid = true;
    build_routes();
    int r = c0_call(C0_LOAD, S);
    if (r != PS_EXP_OK) { report(PS_LD_ERROR, session, (uint32_t)r); return; }
    running = true; running_session = session; running_S = S; starts++;
    report(PS_LD_RUNNING, session, S);
}

static void flood_except(const ps_packet_t *pk, int except, bool front) {
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++)
        if (p != except && port_up(p)) { if (front) ldq_push_front(&ldq[p], pk); else ldq_push(&ldq[p], pk); }
}

static uint32_t us_since_edge(void) { return (uint32_t)(time_us_64() - last_edge_us); }

static void time_send_except(const ps_packet_t *pk, int except) {
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++)
        if (p != except && port_up(p)) { ports[p].time_pkt = *pk; ports[p].time_pending = true; ports[p].time_tick = tick_count; }
}
static uint32_t seen_missed, seen_glitches;

static bool beacon_new(uint16_t seq, uint32_t now) {
    if (beacon_any && !ps_seq_newer(seq, beacon_seen) && now - beacon_seen_ms < 3000u) return false;
    beacon_any = true; beacon_seen = seq; beacon_seen_ms = now;
    return true;
}

/* A node's handling of loader packets (the root ignores its own flood). */
static uint32_t arrived_since_edge;       /* for the packet loader_rx is handling */
static void loader_rx(const ps_packet_t *pk, int port) {
    if (disc.root) return;
    uint32_t now = now_ms();
    switch (ps_nn_op(pk)) {
    case PS_NN_FILL: {
        bool was_running_other = running && running_session != ps_nn_session(pk);
        if (was_running_other && (!fill.active || fill.session != ps_nn_session(pk))) stop_local();  /* replaced */
        unsigned r = ps_fill_word(&fill, ps_nn_session(pk), ps_nn_pass(pk), (uint16_t)(pk->key & 0xFFFFu), pk->payload);
        if (r & PS_FILL_FORWARD) {
            ps_packet_t f = *pk;
            flood_except(&f, port, false);
        }
        bool building = (r & PS_FILL_COMPLETED) && prepare_local();      /* prep_poll says LOADED */
        if (!building && !preparing && ((r & PS_FILL_COMPLETED) || ((r & PS_FILL_NEW_PASS) && fill.complete)))
            report(PS_LD_LOADED, fill.session, ps_exp_id(fill_buf));
        if (r & PS_FILL_FAILED) report(PS_LD_ERROR, fill.session, fill.status);
        break;
    }
    case PS_NN_TIME:
        if (!beacon_new(ps_nn_low(pk), now)) break;
        {
            uint32_t since = arrived_since_edge, tick = tick_count;
            if (us_since_edge() < 250u && since < 250u) time_send_except(pk, port);   /* forward only while fresh */
            /* a missed or extra SYNC edge here, or running on the local timer: the
             * offset may really have changed, so allow a quick realignment */
            if (sync_missed != seen_missed || sync_glitches != seen_glitches || !sync_external()) {
                seen_missed = sync_missed; seen_glitches = sync_glitches; ps_timesync_trouble(&ts);
            }
            /* the sample is taken against the step count when the packet arrived */
            ps_timesync_sample(&ts, pk->payload, tick - (us_since_edge() < since ? 1u : 0u), since);
            g_offset = ts.offset; g_aligned = ts.aligned;
        }
        break;
    case PS_NN_START:
        if (!beacon_new(ps_nn_low(pk), now)) break;
        flood_except(pk, port, true);
        start_local(ps_nn_session(pk), pk->payload);
        break;
    case PS_NN_STOP:
        if (!beacon_new(ps_nn_low(pk), now)) break;
        flood_except(pk, port, true);
        stop_local();
        if (fill.complete && fill.session == ps_nn_session(pk)) {
            if (!prepare_local() && !preparing) report(PS_LD_LOADED, fill.session, ps_exp_id(fill_buf));   /* (ready again for a start) */
        } else report(PS_LD_EMPTY, ps_nn_session(pk), 0);
        break;
    }
}

/* ---- root ---- */
static void root_beacon(void) {
    ps_packet_t b = run_on ? ps_beacon(PS_NN_START, run_session, ++beacon_seq, run_S)
                           : ps_beacon(PS_NN_STOP, run_session, ++beacon_seq, 0);
    flood_except(&b, -1, true);
    next_beacon_ms = now_ms() + BEACON_MS;
    /* the root's own status entry, refreshed as every other node refreshes its own on this beacon */
    if (run_on) start_local(run_session, run_S);
    else if (fill.complete && fill.session == run_session && !preparing) report(PS_LD_LOADED, fill.session, ps_exp_id(fill_buf));
}

static void root_start(uint32_t S) {
    run_on = true; run_S = S;
    start_local(run_session, S);
    root_beacon();
}

static void root_requests(void) {
    uint32_t s = __atomic_load_n(&rq_seq, __ATOMIC_ACQUIRE);
    if (s == rq_ack) return;
    switch (rq) {
    case RQ_COMMIT: {
        stop_local();
        uint8_t session = (uint8_t)(run_session % 15u + 1u);    /* 1..15; 0 is the built-in */
        run_session = session; run_on = false; default_pending = false;
        ps_fill_install(&fill, session, host_buf, rq_arg);
        for (unsigned i = 0; i < MAX_NODES; i++) reps[i].code = 0;
        if (!prepare_local()) report(PS_LD_LOADED, session, ps_exp_id(fill_buf));
        dist_len = fill.need; dist_pass = 0; dist_state = DIST_SENDING;
        for (int p = 0; p < PS_NUM_MESH_PORTS; p++) dist_cursor[p] = 0;
        dist_pass_done_ms = 0;
        root_beacon();                                          /* STOP(new session) */
        break;
    }
    case RQ_START: root_start(tick_count + rq_arg); break;
    case RQ_STOP:
        run_on = false; stop_local(); root_beacon();
        if (!prepare_local() && !preparing) report(PS_LD_LOADED, run_session, ps_exp_id(fill_buf));
        break;
    }
    __atomic_store_n(&rq_ack, s, __ATOMIC_RELEASE);
}

static bool all_loaded(void) {
    unsigned n = (unsigned)disc.d.w * disc.d.h;
    for (unsigned i = 0; i < n; i++)
        if (reps[i].session != run_session || (reps[i].code != PS_LD_LOADED && reps[i].code != PS_LD_RUNNING)) return false;
    return true;
}

static void root_work(void) {
    uint32_t now = now_ms();
    root_requests();
    /* TIME just after every 256th edge */
    uint32_t tc = tick_count;
    if ((tc & 255u) == 0 && tc != last_time_tick && us_since_edge() < 200u) {
        last_time_tick = tc;
        ps_packet_t t = ps_beacon(PS_NN_TIME, 0, ++beacon_seq, tc);
        time_send_except(&t, -1);
    }
    if (default_pending && (int32_t)(tick_count - default_at) >= 0) {
        default_pending = false; run_session = 0; root_start(tick_count + DEFAULT_START_LEAD);
    }
    if ((int32_t)(now - next_beacon_ms) >= 0 && (run_on || run_session != 0)) root_beacon();
    /* distribution: every word on every UP port, then wait for the reports */
    if (dist_state == DIST_SENDING) {
        bool sent_all = true;
        for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
            if (!port_up(p)) continue;
            uint64_t tnow = time_us_64();
            while (dist_cursor[p] < dist_len && ldq_space(&ldq[p]) > 8u && tnow >= dist_next_us[p]) {
                ps_packet_t f = ps_fill_packet(fill.session, dist_pass, (uint16_t)dist_cursor[p], fill_buf[dist_cursor[p]]);
                ldq_push(&ldq[p], &f); dist_cursor[p]++;
                dist_next_us[p] = (tnow - dist_next_us[p] > 1000u ? tnow : dist_next_us[p]) + LOAD_GAP_US;
            }
            if (dist_cursor[p] < dist_len) sent_all = false;
        }
        if (sent_all && !dist_pass_done_ms) dist_pass_done_ms = now ? now : 1;
        if (all_loaded()) dist_state = DIST_DONE;
        else if (dist_pass_done_ms && now - dist_pass_done_ms > PASS_TIMEOUT_MS) {
            if (dist_pass + 1u >= MAX_PASSES) dist_state = DIST_FAILED;
            else {
                dist_pass++; dist_pass_done_ms = 0;
                for (int p = 0; p < PS_NUM_MESH_PORTS; p++) dist_cursor[p] = 0;
            }
        }
    }
}

static NODE_COLD void on_discovered(void) {
    /* the built-in experiment: the synfire ring, for this torus */
    ps_synfire_cfg_t cfg = ps_synfire_defaults();
    if (!fill.active && !running) {                 /* core 0 is idle, so exp_buf is free */
        uint32_t n = ps_exp_write_synfire(exp_buf, blob_cap, 0, disc.d, cfg.n, cfg.weight, cfg.delay, cfg.pop_id);
        ps_fill_install(&fill, 0, exp_buf, n);
    }
    if (disc.root) {
        ts.aligned = true; ts.offset = 0; g_offset = 0; g_aligned = true;
        if (!run_on && run_session == 0) { default_pending = true; default_at = tick_count + DEFAULT_START_DELAY; }
        else if (run_on) { running = false; start_local(run_session, run_S); }   /* rediscovered: rejoin */
    }
}

/* (Re)start every port's transmitter and receiver at the current link_div; the
 * link protocol retrains (HELLO) and errors count as power-on noise until each
 * link is up again. */
static void links_start(bool first) {
    uint32_t now = now_ms(), rate = link_bitrate(link_div);
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
        if (!first) { ps_link_rx_enable(&ports[p].rx, false); ps_link_tx_enable(&ports[p].tx, false); }
        const ps_port_pins_t *pp = &PS_PORT_PINS[p];
        ps_link_tx_init(&ports[p].tx, (uint)p, pp->dout, pp->cout, rate);
        ps_link_tx_enable(&ports[p].tx, true);
    }
    sleep_ms(2);
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
        const ps_port_pins_t *pp = &PS_PORT_PINS[p];
        ps_link_rx_init(&ports[p].rx, (uint)p, pp->din, pp->cin, rate, rings[p], PS_PORT_RX_PULLDOWN[p]);
        ps_link_rx_enable(&ports[p].rx, true);
        ps_lp_init(&ports[p].lp, node_nonce, (uint8_t)p, RX_SLOTS, now);
        ports[p].was_up = false; ports[p].time_pending = false; ports[p].lt_synced = false;
        ldq[p].head = ldq[p].tail;
    }
}

/* Time router lookups with the Cortex-M33 cycle counter, on keys from this node's
 * own table (one key per entry, a few neuron numbers each): a cached hit, a miss
 * (bucketed table + cache fill), and a full switch routing decision. */
static void rt_bench(void) {
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    static uint32_t keys[256];
    unsigned n = 0;
    for (unsigned e = 0; e < router.n_entries && n < 256u; e++)
        for (uint16_t k = 0; k < 4u && n < 256u; k++) keys[n++] = router.entries[e].key | (uint32_t)(k * 7u);
    rtb_keys = n;
    if (!n) { rtb_hit = rtb_miss = rtb_route = 0; return; }
    uint8_t r; uint32_t sum_hit = 0, sum_miss = 0, sum_route = 0;
    uint32_t saved_hits = router.cache_hits, saved_misses = router.cache_misses;
    for (unsigned i = 0; i < n; i++) {
        ps_rt_cache_invalidate(&router);                    /* a cold cache: the miss path */
        uint32_t t0 = m33_hw->dwt_cyccnt;
        (void)ps_rt_lookup(&router, keys[i], &r);
        uint32_t t1 = m33_hw->dwt_cyccnt;
        (void)ps_rt_lookup(&router, keys[i], &r);           /* now cached: the hit path */
        uint32_t t2 = m33_hw->dwt_cyccnt;
        ps_packet_t pk = ps_packet_make(PS_PKT_MC, 0, keys[i]);
        (void)ps_sw_route(&sw, &pk, PS_PORT_LOCAL);         /* the switch's full decision (cached) */
        uint32_t t3 = m33_hw->dwt_cyccnt;
        sum_miss += t1 - t0; sum_hit += t2 - t1; sum_route += t3 - t2;
    }
    router.cache_hits = saved_hits; router.cache_misses = saved_misses;
    rtb_hit = sum_hit / n; rtb_miss = sum_miss / n; rtb_route = sum_route / n;
}

static void core1_main(void) {
    ps_sw_init(&sw, &router, deliver, 0);
    ps_fill_init(&fill, fill_buf, blob_cap, fill_maps);
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++) ports[p].rx.dma = -1;
    ps_link_load_programs();
    links_start(true);
    ps_disc_init(&disc);
#ifdef PICOSPINN_SOLO
    if (expect_x == 0 && expect_y == 0) ps_disc_set_root(&disc, (ps_dims_t){ 1, 1 });       /* a tile of one */
#else
    if (expect_x == 0 && expect_y == 0) ps_disc_set_root(&disc, (ps_dims_t){ tile_w, tile_h });
#endif
    bool discovered = false;
    if (disc.known) {
        build_routes(); ps_sw_set_node(&sw, disc.c, disc.d);
        g_here = disc.c; g_dims = disc.d; g_root = disc.root;
        __atomic_store_n(&net_ready, true, __ATOMIC_RELEASE);
    }
    uint32_t loop_t0 = time_us_32();
    for (;;) {
        uint32_t t1 = time_us_32(), dt = t1 - loop_t0; loop_t0 = t1;
        if (c1_stats_reset) {
            c1_stats_reset = false; c1_loop_max = 0; c1_loops = 0; c1_loop_sum = 0;
            for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
                port_base[p][0] = ports[p].tx_pkts; port_base[p][1] = ports[p].idle_late; port_base[p][2] = ports[p].idle_credit;
                port_base[p][3] = ports[p].framing; port_base[p][4] = ports[p].parity;
                port_base[p][5] = ports[p].lp.rx_overflow; port_base[p][6] = ports[p].rxstall;
                cache_base[0] = router.cache_hits; cache_base[1] = router.cache_misses;
            }
        } else { c1_loops++; c1_loop_sum += dt; if (dt > c1_loop_max) c1_loop_max = dt; }
        if (rtb_req) { rt_bench(); rtb_req = false; }
        uint32_t rd = req_link_div;                       /* acknowledge only a request we saw */
        if (rd) { if (rd != link_div) { link_div = rd; links_start(false); } req_link_div = 0; }
        if (lt_req == 1) {
            for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
                port_t *pt = &ports[p];
                pt->lt_tx = pt->lt_rx = pt->lt_lost = pt->lt_bad = pt->lt_dup = 0; pt->lt_synced = false;
                pt->lt_base[0] = pt->framing; pt->lt_base[1] = pt->parity; pt->lt_base[2] = pt->lp.rx_overflow; pt->lt_base[3] = pt->rxstall;
            }
            lt_t0_ms = now_ms(); lt_on = true; lt_req = 0;
        } else if (lt_req == 2) { lt_on = false; lt_t1_ms = now_ms(); lt_req = 0; }
        service_links();
        if (disc.known && !discovered) { discovered = true; on_discovered(); }
        while (ldrx_head != ldrx_tail) { ldrx_t m = ldrx[ldrx_head % 64u]; ldrx_head++; arrived_since_edge = m.since_edge_us; loader_rx(&m.p, m.port); }
        prep_poll();
        if (prep_again) { prep_again = false; if (!running) (void)prepare_local(); }   /* weights read: the blob waiting is built now */
        if (disc.known && disc.root) root_work();
    }
}

/* ================================================================ core 0: SYNC + neurons */
static struct repeating_timer local_timer;
static bool sync_external(void) { return time_us_64() - last_edge_us < 5000; }

/* SYNC diagnostics: edges closer than 500 us to the previous one are glitches
 * (ignored); gaps of 1.5 to 5 ms are missed edges (counted in, so the step count
 * stays right). On the root, pin_edges counts what the SYNC pin itself reads back,
 * for comparison with the PWM wraps that now drive its steps. */
static volatile uint32_t pin_edges, pin_glitches;
static volatile uint64_t first_edge_us, last_pin_us;
static uint pwm_slice;

static void count_edge(uint64_t now) {
    uint64_t dt = now - last_edge_us;
    if (first_edge_us == 0) first_edge_us = now;
    else if (dt < 500u) { sync_glitches++; return; }
    else if (dt >= 1500u && dt < 5000u) {
        uint32_t extra = (uint32_t)((dt + 500u) / 1000u) - 1u;
        sync_missed += extra; tick_count += extra; edges += extra;
    }
    last_edge_us = now;
    edges++;
    tick_count++;
}

/* non-root: rising edges of the root's SYNC pulse */
static void sync_isr(uint gpio, uint32_t events) {
    (void)gpio; (void)events;
    count_edge(time_us_64());
}
/* root: diagnostics only (the root's steps come from the PWM wrap) */
static void pin_isr(uint gpio, uint32_t events) {
    (void)gpio; (void)events;
    uint64_t now = time_us_64();
    if (last_pin_us && now - last_pin_us < 500u) pin_glitches++;
    last_pin_us = now;
    pin_edges++;
}
/* root: the counter wraps exactly once per 1 ms period, at the rising edge */
static void pwm_wrap_isr(void) {
    pwm_clear_irq(pwm_slice);
    count_edge(time_us_64());
}
static bool local_tick(struct repeating_timer *t) {
    (void)t;
    if (!sync_external()) { tick_count++; last_edge_us = time_us_64() - 5000u; }
    return true;
}

/* Is SYNC already being driven (by a tile controller)? Watch the pin for up to
 * 1.5 s for 15 rising edges each 0.9-1.1 ms after the last; a floating pin does
 * not produce that. Used by the root at boot, which then listens instead of
 * driving. The wait is long enough for a controller that held off (because this
 * root was driving before a reset) to notice the quiet line and take over. */
static bool g_sync_ctrl;
static bool sync_driven_elsewhere(void) {
    gpio_init(PS_PIN_SYNC);
    gpio_set_dir(PS_PIN_SYNC, GPIO_IN);
    gpio_disable_pulls(PS_PIN_SYNC);
    uint64_t end = time_us_64() + 1500000, last = 0;
    bool prev = gpio_get(PS_PIN_SYNC);
    unsigned good = 0;
    while (time_us_64() < end) {
        bool v = gpio_get(PS_PIN_SYNC);
        if (v && !prev) {
            uint64_t now = time_us_64();
            if (last && now - last >= 900u && now - last <= 1100u) good++;
            last = now;
        }
        prev = v;
        if (good >= 15) return true;
    }
    return false;
}

static void sync_setup(bool root) {
    if (root) {                                 /* 1 kHz, 10 % duty: rising edge = start of a step */
        gpio_set_function(PS_PIN_SYNC, GPIO_FUNC_PWM);
        pwm_slice = pwm_gpio_to_slice_num(PS_PIN_SYNC);
        pwm_config c = pwm_get_default_config();
        pwm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / 1000000.0f);   /* 1 MHz count */
        pwm_config_set_wrap(&c, 999);
        pwm_init(pwm_slice, &c, false);
        pwm_set_gpio_level(PS_PIN_SYNC, 100);
        pwm_clear_irq(pwm_slice);
        pwm_set_irq0_enabled(pwm_slice, true);
        irq_set_exclusive_handler(PWM_IRQ_WRAP_0, pwm_wrap_isr);
        irq_set_enabled(PWM_IRQ_WRAP_0, true);
        pwm_set_enabled(pwm_slice, true);
        gpio_set_irq_enabled_with_callback(PS_PIN_SYNC, GPIO_IRQ_EDGE_RISE, true, pin_isr);
    } else {
        gpio_init(PS_PIN_SYNC);
        gpio_set_dir(PS_PIN_SYNC, GPIO_IN);
        gpio_disable_pulls(PS_PIN_SYNC);
        gpio_set_irq_enabled_with_callback(PS_PIN_SYNC, GPIO_IRQ_EDGE_RISE, true, sync_isr);
    }
    add_repeating_timer_us(-1000, local_tick, 0, &local_timer);
}

static PIO np_pio = pio2; static uint np_sm = 0;
static void neopixel(uint8_t r, uint8_t g, uint8_t b) {
    pio_sm_put(np_pio, np_sm, (((uint32_t)g << 16) | ((uint32_t)r << 8) | b) << 8u);
}
static const uint8_t COL[4][3] = { {24,0,0}, {0,24,0}, {0,0,24}, {16,12,0} };
static unsigned slot_i(void) { return (unsigned)(g_here.x & 1u) + 2u * (unsigned)(g_here.y & 1u); }
static void show_dim(void) {
    if (!net_ready) { neopixel(3, 3, 3); return; }
    const uint8_t *c = COL[slot_i()]; neopixel(c[0] / 8, c[1] / 8, c[2] / 8);
}
static void show_flash(void) { const uint8_t *c = COL[slot_i()]; neopixel(c[0] * 4, c[1] * 4, c[2] * 4); }

/* the running experiment */
static ps_net_t net;
static ps_pop_t pops[PS_EXP_MAX_POPS_PER_NODE];
/* Every population's state and delay ring, and the blob buffers (docs/17, step 1c). One pool of SRAM:
 * a node with PSRAM keeps the three blob buffers and the fill's maps in PSRAM, at full size
 * (PS_EXP_MAX_WORDS), and the whole pool holds neurons (PS_EXP_NEURON_BYTES); a node without
 * takes the buffers from the pool's start (PS_EXP_SRAM_WORDS each) and has PS_EXP_SRAM_NEURON_BYTES
 * for neurons. The same firmware does either: place_memory decides at start-up. */
#define BUF_SRAM_BYTES (3u * 4u * PS_EXP_SRAM_WORDS + PS_FILL_MAP_BYTES(PS_EXP_SRAM_WORDS))
#define POOL_BYTES (BUF_SRAM_BYTES + PS_EXP_SRAM_NEURON_BYTES)
#define BUF_PSRAM_BYTES (3u * 4u * PS_EXP_MAX_WORDS + PS_FILL_MAP_BYTES(PS_EXP_MAX_WORDS))
_Static_assert(POOL_BYTES >= PS_EXP_NEURON_BYTES, "a node with PSRAM gives the pool to its neurons");
_Static_assert(BUF_SRAM_BYTES % 4u == 0 && BUF_PSRAM_BYTES % 4u == 0, "word-aligned");
static uint32_t pool[POOL_BYTES / 4u];
static ps_psram_t g_psram;                               /* found at start-up, or not */
static ps_exp_local_t loc = { .pops = pops };

/* Where the blob buffers and the neurons go, once the PSRAM is known (before core 1 starts). The
 * buffers take the top of the PSRAM. The weights that learn are in SRAM first (syn_first: room for 16,384 plain
 * synapses; rewarded and rewiring projections take more a synapse), because the PSRAM is read through a 16 KB cache, and a node whose weights outgrew it took 0.17 to
 * 0.20 us to deliver a synapse where 0.133 is the loop's (docs/06, 2026-12-31). The rest of the PSRAM from its
 * base is for what does not fit there, the compiled synapses and the log. */
static uint32_t syn_first[PS_EXP_SYN_FIRST_BYTES / 4u];
static uint32_t psram_usable;                            /* what @info and the controller are told: 0 if too small to use */
static NODE_COLD void place_memory(void) {
    if (g_psram.bytes >= BUF_PSRAM_BYTES + (1u << 20)) {
        psram_usable = g_psram.bytes;
        uint8_t *top = (uint8_t *)PS_PSRAM_BASE + g_psram.bytes - BUF_PSRAM_BYTES;
        exp_buf = (uint32_t *)top; host_buf = exp_buf + PS_EXP_MAX_WORDS; fill_buf = host_buf + PS_EXP_MAX_WORDS;
        fill_maps = (uint8_t *)(fill_buf + PS_EXP_MAX_WORDS);
        blob_cap = PS_EXP_MAX_WORDS;
        loc.mem = pool; loc.mem_bytes = PS_EXP_NEURON_BYTES;
        loc.syn_mem = (void *)PS_PSRAM_BASE; loc.syn_bytes = g_psram.bytes - BUF_PSRAM_BYTES;
        loc.syn_first = syn_first; loc.syn_first_bytes = sizeof syn_first;
    } else {
        exp_buf = pool; host_buf = exp_buf + PS_EXP_SRAM_WORDS; fill_buf = host_buf + PS_EXP_SRAM_WORDS;
        fill_maps = (uint8_t *)(fill_buf + PS_EXP_SRAM_WORDS);
        blob_cap = PS_EXP_SRAM_WORDS;
        loc.mem = pool + BUF_SRAM_BYTES / 4u; loc.mem_bytes = PS_EXP_SRAM_NEURON_BYTES;
        loc.plast_syn_max = PS_EXP_SRAM_PLAST_SYN;           /* the tile's limits (the tools see no PSRAM: psram_usable 0) */
        if (g_psram.bytes) { loc.syn_mem = (void *)PS_PSRAM_BASE; loc.syn_bytes = g_psram.bytes; }   /* a chip too small for the
                                                               * buffers still holds the weights, as before docs/17 1c */
    }
}
/* "@psram <bytes> used <bytes> ..." : 0 bytes on a node without the chip */
static NODE_COLD void print_psram(void) {
    printf("@psram %lu used %lu kgd %02x eid %02x clkdiv %lu\n", (unsigned long)g_psram.bytes, (unsigned long)loc.syn_used,
           g_psram.kgd, g_psram.eid, (unsigned long)g_psram.clkdiv);
}
enum { EXP_IDLE, EXP_ARMED, EXP_RUNNING };
static int exp_state;
static uint32_t exp_S, exp_id;
static uint32_t out_dropped;

/* per-population statistics and the current step's spikes */
typedef struct { uint32_t spikes, volleys, last_volley, period, last_size, spread; bool active_prev; } popstat_t;
static popstat_t pst[PS_EXP_MAX_POPS_PER_NODE];
#define MASK_GROUPS (PS_POP_MAX / 64u)             /* a step's spikes: one bit per neuron, 64 to a group */
static uint64_t step_mask[PS_EXP_MAX_POPS_PER_NODE][MASK_GROUPS];
static uint64_t step_groups[PS_EXP_MAX_POPS_PER_NODE];   /* bit g: group g has spikes this step */
static unsigned step_count[PS_EXP_MAX_POPS_PER_NODE];
#if PS_EXP_SELF_DIRECT
/* Which of this node's populations the switch would hand back to it: those with a projection here
 * (ps_exp_build_routes: a population's route includes this node if any projection from it targets
 * here). Worked out once, when the net is built. */
static bool self_k[PS_EXP_MAX_POPS_PER_NODE];
#endif

/* recording: (global step, pop, mask) records drained by the main loop */
static bool recording, rec_quiet;      /* rec_quiet: statistics only, no @s/@r/@v output */
static uint64_t rec_t0_us;
/* neural-core load over the current recording window (reset by !rec 1) */
static uint32_t rec_busy_max, rec_overruns, rec_lag_max; static uint64_t rec_busy_sum, rec_steps;
/* where the neural core's time goes (recording window) */
static uint64_t rec_intake_us, rec_stim_us, rec_lif_us, rec_spikes_in; static uint32_t t_lif_start;
typedef struct { uint32_t g; uint8_t pop; uint16_t base; uint64_t mask; } rec_t;   /* neurons base..base+63 */
static rec_t recq[512]; static uint16_t rec_head, rec_tail; static uint32_t rec_drops;
/* voltage probes (PROBE records): every probed neuron's v after every step, while recording */
static ps_probe_t probes[PS_EXP_MAX_PROBES]; static unsigned nprobe;
typedef struct { uint32_t g; ps_q16_t v[PS_EXP_MAX_PROBES]; } vrec_t;
static vrec_t vq[256]; static uint16_t vq_head, vq_tail;
/* Recording locally (!rec 2, docs/19): the same lines into a log in the PSRAM the net does not use,
 * collected afterwards with !drain. Placed by exp_build. The log is written and read around the
 * cache, through the PSRAM's uncached alias (log_raw), so no line of it is ever in the cache. Its records:
 *   text, a line at a time ('@' ... '\n'; never the bytes below);
 *   LOG_BLOCK: a population's voltages: LOG_BLOCK, key number, n (16 bits), global step (32 bits),
 *              0 (32 bits), then n Q16.16 values;
 *   LOG_WSNAP: up to 256 weights of a piece of a projection's (a piece is as many of these as it needs, so that
 *              a slice of the log stays small): LOG_WSNAP, its target's key number, n (16 bits), global step
 *              (32 bits), the projection's number among the blob's PLAST records (16 bits), its targets (16 bits;
 *              0: one-to-one), its first synapse (32 bits), then n 16-bit weights, and 2 bytes of 0 if n is odd;
 *   LOG_PAD:   a byte to skip, so that a block's values are word-aligned. */
#define LOG_BLOCK 0xFFu
#define LOG_PAD   0xFEu
#define LOG_WSNAP 0xFDu
#define LOG_BLOCK_HDR 12u
#define LOG_WSNAP_HDR 16u
static uint8_t *log_base, *log_raw; static uint32_t log_cap, log_len, log_line_start; static bool rec_local, log_full;
/* A part of a run (docs/19): the steps recorded, rec_from <= step < rec_to from the run's start (rec_S, its
 * global step), and the populations (bits, by number) whose spikes are left out. */
static uint32_t rec_from, rec_to = UINT32_MAX, rec_skip, rec_S;
/* The global step of the record being written (the queues are written some steps after their step), and the
 * earliest step of which a record found no room: the log holds every step before it whole. Records of later
 * steps may be in the log all the same (a block is written at its step, a queued line later). */
static uint32_t rec_g, log_lost_g;
static void log_lose(uint32_t g) {
    if (!log_full || (int32_t)(g - log_lost_g) < 0) log_lost_g = g;
    log_full = true;
}
static void rec_put(const char *s, size_t n) {
    if (!rec_local) { printf("%.*s", (int)n, s); return; }
    if (log_full) { log_lose(rec_g); return; }
    if (n > log_cap - log_len) {                         /* full: it ends at a whole record (a piece may be part of a line) */
        log_lose(rec_g);
        log_len = log_line_start;
        return;
    }
    memcpy(log_raw + log_len, s, n);
    log_len += (uint32_t)n;
    for (size_t k = n; k; k--) if (s[k - 1u] == '\n') { log_line_start = log_len - (uint32_t)(n - k); break; }
}
/* Whole populations' voltages (VPROBE): the node's probes. A block is copied by the core, not by DMA:
 * a DMA writing into the PSRAM while the links' DMA takes words from their PIO costs the links
 * framing and parity errors (docs/06, 2026-12-02), and the core's copy costs about 0.1 us a neuron. */
static ps_vprobe_t vprobes[PS_EXP_MAX_POPS_PER_NODE]; static unsigned nvprobe;
/* A block of population k's voltages after step g, into the log (or the log is full). */
static void vp_block(unsigned k, uint32_t g) {
    const ps_pop_t *pop = &pops[vprobes[k].pop_index];
    uint32_t pad = (4u - (log_len & 3u)) & 3u, need = pad + LOG_BLOCK_HDR + 4u * pop->n;
    if (log_full || need > log_cap - log_len) { log_lose(g); return; }
    for (uint32_t i = 0; i < pad; i++) log_raw[log_len++] = LOG_PAD;
    uint8_t *h = log_raw + log_len;
    h[0] = LOG_BLOCK; h[1] = vprobes[k].pop_id; h[2] = (uint8_t)pop->n; h[3] = (uint8_t)(pop->n >> 8);
    memcpy(h + 4, &g, 4); memset(h + 8, 0, 4);
    memcpy(h + LOG_BLOCK_HDR, pop->v, 4u * pop->n);
    log_len += LOG_BLOCK_HDR + 4u * pop->n;
    log_line_start = log_len;
}
#if PS_NET_PLASTIC
/* Whole projections' weights (WSNAP): a piece a step, copied by the core between steps, so that it is of
 * one step (learning writes the weights during the next) and sees what learning wrote through the cache. */
static ps_wsnap_t wsnaps[PS_EXP_MAX_PLAST]; static unsigned nwsnap;
/* The piece of snapshot k due at step r (piece r % every, if there is one), after step g, into the log. */
static void ws_block(unsigned k, uint32_t g, uint32_t r) {
    const ps_wsnap_t *ws = &wsnaps[k];
    ps_plast_t *pl = &loc.plast[ws->plast];
    const uint64_t first64 = (uint64_t)(r % ws->every) * ws->per_step;
    if (first64 >= pl->nsyn) return;
    const uint32_t first = (uint32_t)first64, n = pl->nsyn - first < ws->per_step ? pl->nsyn - first : ws->per_step;
    const uint32_t records = (n + 255u) / 256u;           /* (a whole piece or none: its records are word-sized) */
    uint32_t pad = (4u - (log_len & 3u)) & 3u, need = pad + records * LOG_WSNAP_HDR + 4u * ((n + 1u) / 2u) + 2u * records;
    if (log_full || need > log_cap - log_len) { log_lose(g); return; }
    for (uint32_t i = 0; i < pad; i++) log_raw[log_len++] = LOG_PAD;
    const uint16_t targets = pl->dense ? pl->tgt_n : 0u;
    for (uint32_t s = first; s < first + n; s += 256u) {
        const uint32_t m = first + n - s < 256u ? first + n - s : 256u;
        uint8_t *h = log_raw + log_len;
        h[0] = LOG_WSNAP; h[1] = ws->pop_id; h[2] = (uint8_t)m; h[3] = (uint8_t)(m >> 8);
        memcpy(h + 4, &g, 4); h[8] = (uint8_t)ws->ordinal; h[9] = (uint8_t)(ws->ordinal >> 8);
        h[10] = (uint8_t)targets; h[11] = (uint8_t)(targets >> 8);
        memcpy(h + 12, &s, 4);
        (void)ps_plast_read(pl, s, (uint16_t *)(void *)(h + LOG_WSNAP_HDR), m);   /* (a lazy row brought up to date first;
                                                            * rewiring's store made dense) */
        if (m & 1u) memset(h + LOG_WSNAP_HDR + 2u * m, 0, 2);
        log_len += LOG_WSNAP_HDR + 4u * ((m + 1u) / 2u);
    }
    log_line_start = log_len;
}
#endif
static void rec_out(void *ctx, const char *s, size_t n) { (void)ctx; rec_put(s, n); }
/* Print the records at the head of the queue that share its step and population (one step of
 * one population, groups in order) as @s/@r lines; returns false if the queue is empty. */
static bool print_rec_step(void) {
    if (rec_head == rec_tail) return false;
    static uint16_t base[MASK_GROUPS]; static uint64_t mask[MASK_GROUPS];
    const rec_t *first = &recq[rec_head % 512u];
    uint32_t g = first->g; uint8_t pop = first->pop; unsigned n = 0;
    while (rec_head != rec_tail && n < MASK_GROUPS) {
        const rec_t *rc = &recq[rec_head % 512u];
        if (rc->g != g || rc->pop != pop) break;
        base[n] = rc->base; mask[n] = rc->mask; n++;
        rec_head++;
    }
    rec_g = g;
    ps_recfmt_step(g, pop, base, mask, n, rec_out, 0);
    return true;
}
/* weight probes (WPROBE records): each one's weight on the steps it is due, while recording */
typedef struct { uint32_t g; uint16_t which; uint16_t v[PS_EXP_MAX_WPROBES]; } wrec_t;
static wrec_t wq[32]; static uint8_t wq_head, wq_tail;
static void print_wrec(const wrec_t *wr) {
    char line[24 + 32 * PS_EXP_MAX_WPROBES]; int n = snprintf(line, sizeof line, "@w %lu", (unsigned long)wr->g);
    for (unsigned k = 0; k < loc.nwprobe; k++)
        if (wr->which & (1u << k))
            n += snprintf(line + n, sizeof line - (size_t)n, " %u.%u.%u.%u:%04x", loc.wprobe[k].pop_id, loc.wprobe[k].ordinal,
                          loc.wprobe[k].pre, loc.wprobe[k].post, wr->v[k]);
    n += snprintf(line + n, sizeof line - (size_t)n, "\n");
    rec_g = wr->g;
    rec_put(line, (size_t)n);
}
static void print_weights(void) {
    for (unsigned k = 0; k < loc.nplast; k++) {
        ps_plast_t *pl = &loc.plast[k];
        unsigned ord = loc.plast_ordinal[k];
        printf("@Winfo %u pop %u src %u tgt %u dense %d n %lu\n", ord, loc.plast_pop[k], pl->src_n, pl->tgt_n, pl->dense, (unsigned long)pl->nsyn);
        uint32_t crc = 0;
        for (uint32_t s = 0; s < pl->nsyn; s += 32u) {
            uint16_t v[32];                                 /* the dense array, 32 at a time (lazy rows brought up to date) */
            const size_t m = ps_plast_read(pl, s, v, 32u);
            printf("@W %u %lu", ord, (unsigned long)s);
            for (size_t j = 0; j < m; j++) printf(" %04x", v[j]);
            printf("\n");
            crc = ps_crc32_more(crc, v, (uint32_t)(2u * m));
        }
        printf("@Wend %u crc %08lx\n", ord, (unsigned long)crc);
    }
    printf("@weights %u\n", loc.nplast);
}

static void print_vrec(const vrec_t *vr) {
    char line[24 + 24 * PS_EXP_MAX_PROBES]; int n = snprintf(line, sizeof line, "@v %lu", (unsigned long)vr->g);
    for (unsigned k = 0; k < nprobe; k++)
        n += snprintf(line + n, sizeof line - (size_t)n, " %u.%u:%08lx", probes[k].pop_id, probes[k].neuron, (unsigned long)(uint32_t)vr->v[k]);
    n += snprintf(line + n, sizeof line - (size_t)n, "\n");
    rec_g = vr->g;
    rec_put(line, (size_t)n);
}

static int pop_index(uint32_t key) {
    if (ps_mc_core(key)) return -1;                         /* an external population's key */
    uint8_t id = ps_mc_pop(key);
    for (uint8_t k = 0; k < net.npops; k++) if (loc.pop_ids[k] == id) return k;
    return -1;
}
static uint32_t cur_g;                  /* global step being processed: stamped on every spike sent */
static void emit(void *ctx, uint32_t key) {
    (void)ctx;
    if (!ps_spsc_push64(&q_out, key | ((uint64_t)ps_tphase_of_step(cur_g) << 32))) out_dropped++;
    int k = pop_index(key);
    if (k >= 0) {
        uint32_t nn = ps_mc_neuron(key), grp = (nn >> 6) & (MASK_GROUPS - 1u);
        step_mask[k][grp] |= 1ull << (nn & 63u); step_groups[k] |= 1ull << grp; step_count[k]++;
    }
}

/* ---- external spikes and environment outputs (docs/08 §6; C4-C7) ---- */
/* SPK_IN2 frames from the tile controller: spikes of external populations attached here, each
 * emitted at its global step exactly like a local spike (psim does the same). */
/* A waiting spike is 2 bytes: its population (4 bits, as a key holds) and neuron (12 bits: PS_POP_MAX). Its step
 * is kept once for the frame it came in (injf: the step, and where the frame's spikes end in injq), since a
 * frame's spikes are all of one step: 4.6 KiB for 2,048 waiting spikes, where a step and a key each took 16. */
typedef uint16_t inj_t;
_Static_assert(PS_POP_MAX <= 4096u, "an injected spike's neuron in 12 bits");
#define INJF 64u                        /* frames with spikes waiting (frames of one step share an entry) */
static struct { uint32_t g, end; } injf[INJF]; static uint32_t injf_head, injf_tail;
#define INJQ 2048u
static inj_t injq[INJQ]; static uint32_t inj_head, inj_tail, inj_late, inj_drops, inj_total;
static uint32_t rec_inj_late0, rec_inj_drops0;        /* (as they were when the recording began) */
/* Input preloaded into this node's PSRAM (!pre, docs/19 stage 3): at the top of the PSRAM the net leaves,
 * below the blob buffers, read and written around the cache. It is for the load it was given in
 * (pre_session): only a run of that load injects it, and it is dropped when another blob is built where
 * it lies. pre_ok once a whole upload has been checked; the CRC and the order are checked as the words
 * come (pre_run_crc, pre_last, pre_steps, pre_spikes, pre_bad), so "end" only compares. pre_at: the
 * next word to inject from. */
static uint32_t *pre_raw; static uint32_t pre_words, pre_n, pre_crc, pre_blob, pre_at; static bool pre_ok;
static uint32_t pre_run_crc, pre_last, pre_steps, pre_spikes, pre_bad; static uint8_t pre_session;
static uintptr_t free_at, free_end;                    /* the PSRAM the net leaves (exp_build): log, then input */
/* outputs the controller decodes (ENV left/right populations that live here) */
static int8_t env_out_k[PS_EXP_WORLD_OUT] = { [0 ... PS_EXP_WORLD_OUT - 1u] = -1 };   /* the world's output populations that are here (-1: not) */
static bool env_out_spikes;                                         /* a live world: the outputs' spikes are reported, not only counted */
/* While the controller drives this node (an environment or a replay: SPK_IN2 frames arrive every
 * step, empty or not), the run is on a deadline: its spikes must reach the controller and the
 * network within a step or two. The 2 s report (a few ms of printf) is held back meanwhile. */
static uint64_t last_spk_in_us;
static bool controller_driving(void) { return last_spk_in_us && time_us_64() - last_spk_in_us < 200000u; }

/* REWARD frames from the tile controller: a reward for every projection here that waits for one,
 * applied at its global step, before that step's inputs (psim does the same). */
static struct { uint32_t g; int32_t value; } rwq[4]; static uint8_t rw_n;

static void reward_due(uint32_t g) {
    for (uint8_t k = 0; k < rw_n; ) {
        if ((int32_t)(rwq[k].g - g) > 0) { k++; continue; }
        if (rwq[k].g == g) { for (uint8_t j = 0; j < loc.nplast; j++) if (loc.plast[j].e) ps_plast_add_reward(&loc.plast[j], rwq[k].value); }
        else inj_late++;                                 /* it came after its step: not applied, and counted */
        rwq[k] = rwq[--rw_n];
    }
}

void ps_side_on_frame(uint8_t type, const uint8_t *p, size_t n) {
    if (type == PS_FR_TEST) { ps_side_test_on_frame(p, n); return; }
    if (type == PS_FR_CTRL) {
        if (asking_ctrl && n >= 5 && p[0] == PS_CTRL_SLOT && p[3] && p[4] && p[1] < p[3] && p[2] < p[4] && ctrl_slot_x < 0) {
            tile_w = p[3]; tile_h = p[4];
            ctrl_slot_y = p[2]; __atomic_store_n(&ctrl_slot_x, p[1], __ATOMIC_RELEASE);
        }
        return;
    }
    if (type == PS_FR_REWARD && n >= 8) {
        if (rw_n < 4) {
            rwq[rw_n].g = (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
            rwq[rw_n++].value = (int32_t)((uint32_t)p[4] | (uint32_t)p[5] << 8 | (uint32_t)p[6] << 16 | (uint32_t)p[7] << 24);
        } else inj_drops++;
        return;
    }
    if (type != PS_FR_SPK_IN2 || n < 4) return;
    last_spk_in_us = time_us_64();
    uint32_t g = (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
    if (n < 7) return;                                   /* (an empty frame: the run is live, nothing to keep) */
    if (injf_tail == injf_head || injf[(injf_tail - 1u) % INJF].g != g) {
        if (injf_tail - injf_head >= INJF) { inj_drops += (uint32_t)((n - 4) / 3); return; }
        injf[injf_tail++ % INJF].g = g;
    }
    for (size_t i = 4; i + 2 < n; i += 3) {
        const uint32_t neuron = (uint32_t)p[i + 1] | (uint32_t)p[i + 2] << 8;
        if (neuron >= PS_POP_MAX || inj_tail - inj_head >= INJQ) { inj_drops++; continue; }
        injq[inj_tail++ % INJQ] = (inj_t)((p[i] & PS_MC_POP_MASK) << 12 | neuron);
    }
    injf[(injf_tail - 1u) % INJF].end = inj_tail;
}

static void inject_due(uint32_t g) {
    while (injf_head != injf_tail) {
        const uint32_t fg = injf[injf_head % INJF].g, end = injf[injf_head % INJF].end;
        if ((int32_t)(fg - g) > 0) break;
        for (; inj_head != end; inj_head++) {
            const inj_t pn = injq[inj_head % INJQ];
            if (fg == g) { emit(0, ps_mc_key(g_here.x, g_here.y, 1, (uint8_t)(pn >> 12), pn & 0xFFFu)); inj_total++; } else inj_late++;
        }
        injf_head++;
    }
}

/* (emit, not inlined again: SRAM) */
static __attribute__((noinline)) void emit_ext(uint32_t key) { emit(0, key); }
/* the preloaded input's spikes for step r (from the start), emitted as SPK_IN2's are */
static __attribute__((noinline)) void preload_due(uint32_t r) {
    if (!pre_ok) return;
    while (pre_at < pre_words) {
        uint32_t w = pre_raw[pre_at];
        if ((w & 0x7FFFFFFFu) > r) break;                /* (a step word: checked at !pre end) */
        const bool now = (w & 0x7FFFFFFFu) == r;
        for (pre_at++; pre_at < pre_words && !((w = pre_raw[pre_at]) >> 31); pre_at++) {
            if (now) { emit_ext(ps_mc_key(g_here.x, g_here.y, 1, (uint8_t)(w >> 16), (uint16_t)w)); inj_total++; }
            else inj_late++;                             /* a step behind the run: not injected, and counted */
        }
    }
}

/* This step's spikes of the world's output populations that are here, to the controller (SPK_OUT2, picospinn/
 * frame.h): each one's count, and for a live world the spikes themselves, read from the step's masks before the
 * recording takes them. */
static void env_outputs(uint32_t g) {
    uint8_t f[5 + 3 * PS_EXP_WORLD_OUT + 2 * PS_OUT_SPIKES_NODE]; size_t n = 5;
    f[0] = (uint8_t)g; f[1] = (uint8_t)(g >> 8); f[2] = (uint8_t)(g >> 16); f[3] = (uint8_t)(g >> 24); f[4] = 0;
    for (uint8_t side = 0; side < PS_EXP_WORLD_OUT; side++)
        if (env_out_k[side] >= 0) {
            const unsigned c = step_count[env_out_k[side]] > 65535u ? 65535u : step_count[env_out_k[side]];
            f[n++] = side; f[n++] = (uint8_t)c; f[n++] = (uint8_t)(c >> 8); f[4]++;
        }
    if (!f[4]) return;
    if (env_out_spikes) {
        unsigned left = PS_OUT_SPIKES_NODE;
        for (uint8_t side = 0; side < PS_EXP_WORLD_OUT && left; side++) {
            if (env_out_k[side] < 0) continue;
            const unsigned k = (unsigned)env_out_k[side];
            for (uint64_t gm = step_groups[k]; gm && left; gm &= gm - 1u) {
                const unsigned grp = (unsigned)__builtin_ctzll(gm);
                for (uint64_t m = step_mask[k][grp]; m && left; m &= m - 1u, left--) {
                    const unsigned pn = (unsigned)side << 12 | (grp * 64u + (unsigned)__builtin_ctzll(m));
                    f[n++] = (uint8_t)pn; f[n++] = (uint8_t)(pn >> 8);
                }
            }
        }
    }
    ps_side_send(PS_FR_SPK_OUT2, f, n);
}

static uint32_t build_ms;                                /* the last build, its compiled synapses included (docs/18) */
static NODE_COLD int exp_build(void) {
    exp_state = EXP_IDLE; net_ran = false;
    exp_S = 0;                                           /* (armed later; 0 until then) */
    /* the last run's counters stay until the next is armed (a stop builds again at once, and the
     * console's report and "!rec 0" still tell of the run) */
    const uint32_t c_in = net.spikes_in, c_unm = net.spikes_unmatched, c_out = net.spikes_out, c_last = net.last_step_spikes,
                   c_late = net.spikes_late, c_early = net.spikes_early;
    ps_net_init(&net, g_here, emit, 0);
    net.spikes_in = c_in; net.spikes_unmatched = c_unm; net.spikes_out = c_out; net.last_step_spikes = c_last;
    net.spikes_late = c_late; net.spikes_early = c_early;
    const uint64_t built_from = time_us_64();
    /* (build_routes ran first, in prepare_local and start_local: more routes than the table holds is refused here) */
    ps_exp_status_t st = routes_short ? PS_EXP_ERR_ROUTES : ps_exp_build_net(exp_buf, g_here, &net, &loc);
    build_ms = (uint32_t)((time_us_64() - built_from) / 1000u);
    if (st != PS_EXP_OK) {                                /* (what was there may have been written over) */
        log_base = 0; log_cap = 0; log_len = 0; log_full = false; free_at = free_end = 0; pre_ok = false; pre_words = 0;
        return (int)st;
    }
#if PS_EXP_SELF_DIRECT
    for (uint8_t k = 0; k < net.npops; k++) {
        uint32_t key = ps_mc_key(net.here.x, net.here.y, 0, loc.pop_ids[k], 0);
        self_k[k] = false;
        for (unsigned j = 0; j < net.nproj && !self_k[k]; j++)
            self_k[k] = ((key ^ net.proj[j].key) & net.proj[j].mask & PS_MC_POP_KEYMASK) == 0;
    }
#endif
    /* the log for recording locally (docs/19): the PSRAM after the weights and the compiled synapses.
     * What it holds is kept while it stays where it was: the same blob built again (a stop prepares it
     * again, before the host drains) lays its weights and lists out the same, below it */
    {
        uint8_t *base = 0; uint32_t cap = 0;
        if (loc.syn_mem && loc.syn_bytes > loc.syn_used) {
            uintptr_t at = (uintptr_t)loc.syn_mem + loc.syn_used, end = (uintptr_t)loc.syn_mem + loc.syn_bytes;
            if (net.ext.syn && (uintptr_t)(net.ext.syn + net.ext_nsyn) > at) at = (uintptr_t)(net.ext.syn + net.ext_nsyn);
            at = (at + 63u) & ~(uintptr_t)63u;           /* a cache line of its own: the weights' lines are written back */
            if (end > at + 4096u) { base = (uint8_t *)at; cap = (uint32_t)(end - at); }
            free_at = at; free_end = end;
        } else free_at = free_end = 0;
        /* the preloaded input stays only above the net, for the blob it was given for; the log ends below it */
        if (pre_words && (!base || exp_buf[4] != pre_blob || (uintptr_t)pre_raw - PS_PSRAM_RAW + PS_PSRAM_BASE < free_at + 4096u ||
                          (uintptr_t)pre_raw - PS_PSRAM_RAW + PS_PSRAM_BASE + 4u * pre_words > free_end)) { pre_ok = false; pre_words = 0; }
        if (base && pre_words) cap = (uint32_t)((uintptr_t)pre_raw - PS_PSRAM_RAW + PS_PSRAM_BASE - (uintptr_t)base);
        if (base != log_base || cap < log_len) { log_len = 0; log_line_start = 0; log_full = false; }
        log_base = base; log_cap = cap;
        log_raw = base ? (uint8_t *)((uintptr_t)base - PS_PSRAM_BASE + PS_PSRAM_RAW) : 0;
    }
#if PS_NET_PLASTIC
    net_learns = loc.nplast > 0;
#else
    net_learns = false;
#endif
    nprobe = ps_exp_probes(exp_buf, g_here, &loc, net.npops, probes, PS_EXP_MAX_PROBES);
    nvprobe = ps_exp_vprobes(exp_buf, g_here, &loc, net.npops, vprobes, PS_EXP_MAX_POPS_PER_NODE);
#if PS_NET_PLASTIC
    nwsnap = ps_exp_wsnaps(exp_buf, g_here, &loc, wsnaps, PS_EXP_MAX_PLAST);
#endif
    exp_id = ps_exp_id(exp_buf);
    uint32_t outs[PS_EXP_WORLD_OUT];
    unsigned nouts = ps_exp_outputs(exp_buf, outs);
    { uint32_t nw; const uint32_t *wb = ps_exp_world(exp_buf, &nw); env_out_spikes = wb && (wb[0] & 0xFFu) == PS_WORLD_LIVE; }
    for (uint8_t side = 0; side < PS_EXP_WORLD_OUT; side++) {
        env_out_k[side] = -1;
        if (side >= nouts) continue;
        uint32_t w = outs[side];
        if ((w & 0xFFu) == g_here.x && ((w >> 8) & 0xFFu) == g_here.y)
            for (uint8_t k = 0; k < net.npops; k++) if (loc.pop_ids[k] == ((w >> 16) & 0xFFu)) env_out_k[side] = (int8_t)k;
    }
    return PS_EXP_OK;
}
/* the net exp_build made, to start at global step S */
static void exp_arm(uint32_t S) {
    weights_read = false;                                /* this run's weights, once it has run, are kept until read */
    memset(pst, 0, sizeof pst);                          /* a new run's counters */
    net.spikes_in = net.spikes_unmatched = net.spikes_out = net.last_step_spikes = net.spikes_late = net.spikes_early = 0;
    vq_head = vq_tail; wq_head = wq_tail;
    inj_head = inj_tail; injf_head = injf_tail; rw_n = 0; pre_at = 0;
    exp_S = S;
    exp_state = EXP_ARMED;
}
static int exp_load(uint32_t S) {
    int r = exp_build();
    if (r != PS_EXP_OK) return r;
    exp_arm(S);
    return PS_EXP_OK;
}

static void mailbox(void) {
    uint32_t s = __atomic_load_n(&c0_seq, __ATOMIC_ACQUIRE);
    if (s == c0_ack) return;
    if (c0_cmd == C0_STOP) { exp_state = EXP_IDLE; c0_result = 0; }
    else if (c0_cmd == C0_LOAD) c0_result = exp_load(c0_arg);
    else if (c0_cmd == C0_PREPARE) c0_result = exp_build();
    else if (c0_cmd == C0_ARM) { exp_arm(c0_arg); c0_result = PS_EXP_OK; }
    __atomic_store_n(&c0_ack, s, __ATOMIC_RELEASE);
    show_dim();
}

static void stimulate_all(uint32_t t) {
    for (uint8_t k = 0; k < net.npops; k++)
        for (uint16_t i = 0; i < pops[k].n; i++) ps_pop_input(&pops[k], t, i, pops[k].p.v_th * 2, 0);
}

/* ---- console ---- */
static char line[160]; static unsigned line_n;
static uint32_t host_len, host_expect, host_id;

static void root_request(uint8_t r, uint32_t arg) {
    rq = r; rq_arg = arg;
    __atomic_store_n(&rq_seq, rq_seq + 1u, __ATOMIC_RELEASE);
}

static const char *code_name(uint8_t c) {
    switch (c) {
    case PS_LD_LOADED: return "loaded"; case PS_LD_RUNNING: return "running"; case PS_LD_STOPPED: return "stopped";
    case PS_LD_ERROR: return "error"; case PS_LD_EMPTY: return "empty";
    }
    return "none";
}

/* CRC-32 (as ps_crc32), a piece at a time: crc starts at 0xFFFFFFFF and is inverted at the end. */
static NODE_COLD uint32_t crc_add(uint32_t crc, const uint8_t *p, uint32_t n) {
    while (n--) { crc ^= *p++; for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u))); }
    return crc;
}
/* The log's next record from at: its length in log bytes (0: none left) */
static NODE_COLD uint32_t log_record(uint32_t at) {
    if (at >= log_len) return 0;
    uint8_t b = log_raw[at];
    if (b == LOG_PAD) return 1;
    if (b == LOG_BLOCK) return LOG_BLOCK_HDR + 4u * ((uint32_t)log_raw[at + 2] | (uint32_t)log_raw[at + 3] << 8);
    if (b == LOG_WSNAP) return LOG_WSNAP_HDR + 4u * ((((uint32_t)log_raw[at + 2] | (uint32_t)log_raw[at + 3] << 8) + 1u) / 2u);
    uint32_t e = at;
    while (e < log_len && log_raw[e] != '\n') e++;
    return e < log_len ? e + 1u - at : log_len - at;
}
/* !drain: whole records from off, until at least `want` bytes have been sent; a block goes as @V lines
 * of at most 256 neurons, a piece of weights as @WS lines of at most 256 weights. off and n count the
 * log's bytes; the CRC is of the text sent. */
static NODE_COLD void drain(uint32_t off, uint32_t want) {
    uint32_t n = 0, sent = 0;
    for (uint32_t at = off, r; (r = log_record(at)) && (n == 0 || sent < want); at += r) {
        n += r;
        uint8_t b = log_raw[at];
        sent += b == LOG_PAD ? 0u : b == LOG_BLOCK ? 30u + 9u * (r - LOG_BLOCK_HDR) / 4u
              : b == LOG_WSNAP ? 40u + 5u * (r - LOG_WSNAP_HDR) / 2u : r;                         /* (about) */
    }
    printf("@drain begin %lu %lu\n", (unsigned long)off, (unsigned long)n);
    uint32_t crc = 0xFFFFFFFFu;
    char piece[48];                                       /* (core 0's stack is small: a line goes out in pieces; the longest, an @WS head, is 41) */
    for (uint32_t at = off, r; at < off + n && (r = log_record(at)); at += r) {
        const uint8_t *q = log_raw + at;
        if (q[0] == LOG_PAD) continue;
        if (q[0] == LOG_WSNAP) {                          /* a piece of weights */
            uint32_t pn = (uint32_t)q[2] | (uint32_t)q[3] << 8, g, s0;
            memcpy(&g, q + 4, 4); memcpy(&s0, q + 12, 4);
            unsigned ord = (unsigned)q[8] | (unsigned)q[9] << 8, targets = (unsigned)q[10] | (unsigned)q[11] << 8;
            for (uint32_t first = 0; first < pn; first += 256u) {
                int len = snprintf(piece, sizeof piece, "@WS %lu %u.%u %lu %u", (unsigned long)g, q[1], ord, (unsigned long)(s0 + first), targets);
                printf("%.*s", len, piece); crc = crc_add(crc, (const uint8_t *)piece, (uint32_t)len);
                for (uint32_t j = first; j < pn && j < first + 256u; j++) {
                    uint16_t v; memcpy(&v, q + LOG_WSNAP_HDR + 2u * j, 2);
                    len = snprintf(piece, sizeof piece, " %04x", (unsigned)v);
                    printf("%.*s", len, piece); crc = crc_add(crc, (const uint8_t *)piece, (uint32_t)len);
                }
                printf("\n"); crc = crc_add(crc, (const uint8_t *)"\n", 1);
            }
            continue;
        }
        if (q[0] != LOG_BLOCK) {                          /* a line, as recorded */
            printf("%.*s", (int)r, (const char *)q);
            crc = crc_add(crc, q, r);
            continue;
        }
        uint32_t pn = (uint32_t)q[2] | (uint32_t)q[3] << 8, g;
        memcpy(&g, q + 4, 4);
        for (uint32_t first = 0; first < pn; first += 256u) {
            int len = snprintf(piece, sizeof piece, "@V %lu %u %lu", (unsigned long)g, q[1], (unsigned long)first);
            printf("%.*s", len, piece); crc = crc_add(crc, (const uint8_t *)piece, (uint32_t)len);
            for (uint32_t j = first; j < pn && j < first + 256u; j++) {
                uint32_t v; memcpy(&v, q + LOG_BLOCK_HDR + 4u * j, 4);
                len = snprintf(piece, sizeof piece, " %08lx", (unsigned long)v);
                printf("%.*s", len, piece); crc = crc_add(crc, (const uint8_t *)piece, (uint32_t)len);
            }
            printf("\n"); crc = crc_add(crc, (const uint8_t *)"\n", 1);
        }
    }
    printf("@drain end %lu %lu crc %08lx of %lu\n", (unsigned long)off, (unsigned long)n, (unsigned long)~crc, (unsigned long)log_len);
}

/* The two stacks' high-water marks, for "!mem". Each core's stack has a 4 KiB region of its own above the
 * main RAM (the SDK's two scratch regions: core 0's 0x20081000 to 0x20082000, core 1's 0x20080000 to
 * 0x20081000), of which the SDK calls the top 2 KiB the stack. Painted at start-up, before core 1 starts. */
#define STACK_REGION 4096u
#define STACK_PAINT 0x5AC0FFEEu
/* (from the end of whatever the linker put at the start of a region: nothing today) */
static uint32_t *stack_base(int core) { extern uint32_t __scratch_x_end__, __scratch_y_end__; return core ? &__scratch_x_end__ : &__scratch_y_end__; }
static uint32_t *stack_top(int core) { extern uint32_t __StackOneTop, __StackTop; return core ? &__StackOneTop : &__StackTop; }
static NODE_COLD void stack_paint(void) {
    uint32_t here;                                         /* (core 0's stack, in use from here up) */
    for (uint32_t *w = stack_base(1); w < stack_top(1); w++) *w = STACK_PAINT;
    for (uint32_t *w = stack_base(0); w < &here - 32; w++) *w = STACK_PAINT;
}
static NODE_COLD uint32_t stack_used(int core) {
    const uint32_t *w = stack_base(core), *top = stack_top(core);
    while (w < top && *w == STACK_PAINT) w++;
    return (uint32_t)((const char *)top - (const char *)w);
}

/* A console command (it runs only when a line has come: NODE_COLD) */
static NODE_COLD void command(char *s) {
    char *argv[20]; int argc = 0;                         /* (!pre: an index and 16 words) */
    for (char *tok = strtok(s, " \t"); tok && argc < 20; tok = strtok(0, " \t")) argv[argc++] = tok;
    if (argc == 0) return;
    const char *c = argv[0];
    if (!strcmp(c, "!info")) {
        printf("@info %u %u %s %s %s fw %s exp %u psram %lu%s\n", g_here.x, g_here.y, g_root ? "root" : "node", serial,
               ps_slot_source_name(g_slot.source), PICOSPINN_VERSION, (unsigned)PS_EXP_LEVEL, (unsigned long)psram_usable,
               ps_slot_psram_fault(&g_slot) ? " psram_fault" : "");
        return;
    }
    if (!strcmp(c, "!linkdiv") && argc > 1) {                /* link bit rate = 50 MHz / div */
        uint32_t d = (uint32_t)strtoul(argv[1], 0, 0);
        if (d < 3u || d > 250u) { printf("@err linkdiv 3..250\n"); return; }
        req_link_div = d;
        while (req_link_div) mailbox();
        printf("@linkdiv %lu bitrate %lu\n", (unsigned long)link_div, (unsigned long)link_bitrate(link_div));
        return;
    }
    if (!strcmp(c, "!rtbench")) {
        rtb_req = true;
        while (rtb_req) mailbox();
        printf("@rtbench keys %lu entries %u hit_cycles %lu miss_cycles %lu switch_route_cycles %lu cache %lu/%lu\n",
               (unsigned long)rtb_keys, router.n_entries, (unsigned long)rtb_hit, (unsigned long)rtb_miss,
               (unsigned long)rtb_route, (unsigned long)router.cache_hits, (unsigned long)router.cache_misses);
        return;
    }
    if (!strcmp(c, "!links")) {
        printf("@links div %lu", (unsigned long)link_div);
        for (int p = 0; p < PS_NUM_MESH_PORTS; p++) printf(" %c %s", "NSEW"[p], ports[p].lp.state == PS_LS_UP ? "UP" : "--");
        printf("\n");
        return;
    }
    if (!strcmp(c, "!linktest") && argc > 1) {
        bool on = argv[1][0] == '1';
        lt_req = on ? 1u : 2u;
        while (lt_req) mailbox();
        if (on) { printf("@linktest 1\n"); return; }
        uint32_t ms = lt_t1_ms - lt_t0_ms; if (!ms) ms = 1;
        printf("@lt div %lu bitrate %lu ms %lu", (unsigned long)link_div, (unsigned long)link_bitrate(link_div), (unsigned long)ms);
        for (int p = 0; p < PS_NUM_MESH_PORTS; p++) {
            port_t *pt = &ports[p];
            printf(" | %c %s tx %lu rx %lu lost %lu bad %lu dup %lu fr %lu par %lu ovf %lu stall %lu", "NSEW"[p],
                   pt->lp.state == PS_LS_UP ? "UP" : "--",
                   (unsigned long)pt->lt_tx, (unsigned long)pt->lt_rx, (unsigned long)pt->lt_lost,
                   (unsigned long)pt->lt_bad, (unsigned long)pt->lt_dup,
                   (unsigned long)(pt->framing - pt->lt_base[0]), (unsigned long)(pt->parity - pt->lt_base[1]),
                   (unsigned long)(pt->lp.rx_overflow - pt->lt_base[2]), (unsigned long)(pt->rxstall - pt->lt_base[3]));
        }
        printf("\n");
        return;
    }
    if (!strcmp(c, "!dmapri")) {                           /* DMA ahead of both cores on the bus fabric */
        bool on = argc > 1 && argv[1][0] == '1';
        busctrl_hw->priority = on ? (BUSCTRL_BUS_PRIORITY_DMA_W_BITS | BUSCTRL_BUS_PRIORITY_DMA_R_BITS) : 0u;
        printf("@dmapri %d\n", on);
        return;
    }
    if (!strcmp(c, "!pre")) {                             /* input preloaded into this node's PSRAM (docs/19, stage 3) */
        if (argc == 2 && !strcmp(argv[1], "0")) {            /* (a line of words at index 0 has words after it) */
            pre_ok = false; pre_words = 0;
            if (log_base && !recording) log_cap = (uint32_t)(free_end - free_at);
            printf("@pre 0\n"); return;
        }
        if (exp_state == EXP_ARMED || exp_state == EXP_RUNNING) { printf("@err pre: not while a run is armed or running\n"); return; }
        if (argc > 3 && !strcmp(argv[1], "begin")) {
            const uint32_t words = (uint32_t)strtoul(argv[2], 0, 0);
            if (!log_base || !free_end || !fill.complete) { printf("@err pre: no PSRAM for it (or no experiment built)\n"); return; }
            if (!words || (uint64_t)words * 4u + 4096u > free_end - free_at) {
                printf("@err pre: no room for %lu words beside the experiment (%lu at most)\n", (unsigned long)words,
                       (unsigned long)((free_end - free_at - 4096u) / 4u));
                return;
            }
            const uintptr_t at = (free_end - 4u * words) & ~(uintptr_t)63u;
            pre_raw = (uint32_t *)(at - PS_PSRAM_BASE + PS_PSRAM_RAW);
            xip_cache_clean_all();                       /* (as !rec 2: no dirty line of what lay there written back over it later) */
            pre_words = words; pre_n = 0; pre_crc = (uint32_t)strtoul(argv[3], 0, 16); pre_blob = exp_buf[4]; pre_ok = false;
            pre_session = fill.session; pre_run_crc = 0xFFFFFFFFu; pre_last = pre_steps = pre_spikes = 0; pre_bad = UINT32_MAX;
            log_cap = (uint32_t)(at - free_at);              /* the log ends below it */
            if (log_len > log_cap) { log_len = 0; log_line_start = 0; log_full = false; }
            printf("@pre ready\n"); return;
        }
        if (argc > 1 && !strcmp(argv[1], "end")) {
            if (!pre_words || pre_n != pre_words) { printf("@err pre: %lu of %lu words came\n", (unsigned long)pre_n, (unsigned long)pre_words); return; }
            if (~pre_run_crc != pre_crc) { printf("@err pre: the words are damaged (CRC)\n"); return; }
            if (pre_bad != UINT32_MAX) {
                printf("@err pre: word %lu is no step after the one before, nor a spike of an external population after a step\n", (unsigned long)pre_bad);
                return;
            }
            pre_ok = true; pre_at = 0;
            printf("@pre ok %lu spikes %lu steps %lu\n", (unsigned long)pre_words, (unsigned long)pre_spikes, (unsigned long)pre_steps);
            return;
        }
        if (argc > 2 && pre_words && !pre_ok) {
            uint32_t at = (uint32_t)strtoul(argv[1], 0, 16);
            if (at != pre_n) { printf("@err pre: word %lx expected, not %lx\n", (unsigned long)pre_n, (unsigned long)at); return; }
            for (int k = 2; k < argc && pre_n < pre_words; k++) {
                const uint32_t w = (uint32_t)strtoul(argv[k], 0, 16);
                pre_run_crc = crc_add(pre_run_crc, (const uint8_t *)&w, 4);    /* (little-endian, as the host's) */
                const bool ok = (w >> 31) ? (!pre_steps || (w & 0x7FFFFFFFu) > pre_last)
                                          : (pre_steps && (w >> 16) <= PS_MC_POP_MASK && (w & 0xFFFFu) <= PS_MC_NEURON_MASK);
                if (!ok && pre_bad == UINT32_MAX) pre_bad = pre_n;
                if (w >> 31) { pre_last = w & 0x7FFFFFFFu; pre_steps++; } else pre_spikes++;
                pre_raw[pre_n++] = w;
            }
            printf("@pre %lx\n", (unsigned long)pre_n); return;
        }
        printf("@err pre: begin <words> <crc> | <index> <words...> | end | 0\n"); return;
    }
    if (!strcmp(c, "!rec")) {
        bool on = argc > 1 && (argv[1][0] == '1' || argv[1][0] == '2'), local = on && argv[1][0] == '2';
        if (local && !log_cap) { printf("@err rec: no PSRAM to record into (or no experiment loaded)\n"); return; }
#if PS_NET_PLASTIC
        const bool whole = nvprobe || nwsnap;
#else
        const bool whole = nvprobe;
#endif
        if (on && !local && whole) { printf("@err rec: this experiment records whole populations or projections, which only a recording into PSRAM can hold (!rec 2)\n"); return; }
        if (on && recording && local != rec_local) { printf("@err rec: already recording %s\n", rec_local ? "locally" : "to the console"); return; }
        if (on && !recording) {
            rec_local = local; log_len = 0; log_line_start = 0; log_full = false;
            rec_from = 0; rec_to = UINT32_MAX; rec_skip = 0;
            for (int i = 2; i < argc; i++) {             /* a part of the run (docs/19); "q" is read below */
                if (argv[i][0] == 'f') rec_from = (uint32_t)strtoul(argv[i] + 1, 0, 10);
                else if (argv[i][0] == 't') rec_to = (uint32_t)strtoul(argv[i] + 1, 0, 10);
                else if (argv[i][0] == 'x') rec_skip = (uint32_t)strtoul(argv[i] + 1, 0, 16);
            }
            /* the log is written around the cache: a dirty line of what lay there before (an earlier
             * experiment's weights) must not be written back over it later. Clean only: an invalidate
             * would drop what core 1 writes meanwhile, and a clean line of the log's range is never read */
            if (local) xip_cache_clean_all();
            rec_drops = 0; rec_busy_max = rec_overruns = rec_lag_max = 0; rec_busy_sum = rec_steps = 0;
            rec_intake_us = rec_stim_us = rec_lif_us = rec_spikes_in = 0;
            c1_stats_reset = true; rec_t0_us = time_us_64();
            rec_inj_late0 = inj_late; rec_inj_drops0 = inj_drops;
        }
        if (!on) while (vq_head != vq_tail) print_vrec(&vq[vq_head++ % 256u]);
        if (!on) while (wq_head != wq_tail) print_wrec(&wq[wq_head++ % 32u]);
        if (!on) while (print_rec_step()) {}                     /* flush what is queued */
        recording = on;
        if (on) rec_quiet = argc > 2 && argv[2][0] == 'q';
        /* in_late, in_lost: spikes from the controller for external populations that came after their
         * step, or found no room, since the recording began */
        printf("@rec %d drops %lu late %lu early %lu busy_avg %lu busy_max %lu overruns %lu lag_max %lu steps %llu in_late %lu in_lost %lu\n", recording,
               (unsigned long)rec_drops, (unsigned long)net.spikes_late, (unsigned long)net.spikes_early,
               (unsigned long)(rec_steps ? rec_busy_sum / rec_steps : 0), (unsigned long)rec_busy_max,
               (unsigned long)rec_overruns, (unsigned long)rec_lag_max, (unsigned long long)rec_steps,
               (unsigned long)(inj_late - rec_inj_late0), (unsigned long)(inj_drops - rec_inj_drops0));
        if (rec_local && log_cap && log_full) printf("@log %lu full %lu\n", (unsigned long)log_len, (unsigned long)(log_lost_g - rec_S));
        else if (rec_local) printf("@log %lu%s\n", (unsigned long)log_len, !log_cap ? " none" : "");
        if (!on) {
            uint64_t ns = rec_steps ? rec_steps : 1;
            printf("@neural intake_avg %lu stim_avg %lu lif_avg %lu spikes_per_step_x10 %lu intake_ns_per_spike %lu\n",
                   (unsigned long)(rec_intake_us / ns), (unsigned long)(rec_stim_us / ns), (unsigned long)(rec_lif_us / ns),
                   (unsigned long)(rec_spikes_in * 10u / ns),
                   (unsigned long)(rec_spikes_in ? rec_intake_us * 1000u / rec_spikes_in : 0));
            uint64_t span = time_us_64() - rec_t0_us; if (!span) span = 1;
            printf("@cache hits %lu misses %lu\n", (unsigned long)(router.cache_hits - cache_base[0]),
                   (unsigned long)(router.cache_misses - cache_base[1]));
            printf("@links loop_avg %lu loop_max %lu", (unsigned long)(c1_loops ? c1_loop_sum / c1_loops : 0),
                   (unsigned long)c1_loop_max);
            for (int p = 0; p < PS_NUM_MESH_PORTS; p++)
                printf(" %c %lu %lu %lu %lu/%lu/%lu/%lu", "NSEW"[p],
                       (unsigned long)((uint64_t)(ports[p].tx_pkts - port_base[p][0]) * 1000000ull / span),
                       (unsigned long)(ports[p].idle_late - port_base[p][1]), (unsigned long)(ports[p].idle_credit - port_base[p][2]),
                       (unsigned long)(ports[p].framing - port_base[p][3]), (unsigned long)(ports[p].parity - port_base[p][4]),
                       (unsigned long)(ports[p].lp.rx_overflow - port_base[p][5]), (unsigned long)(ports[p].rxstall - port_base[p][6]));
            printf("\n");
        }
        return;
    }
    if (!strcmp(c, "!psram")) { print_psram(); return; }
    if (!strcmp(c, "!mem")) {                             /* how full the node's memory has been ("!mem 0": from now) */
        if (argc > 1 && !strcmp(argv[1], "0")) for (int p = 0; p < PS_NUM_MESH_PORTS; p++) ports[p].rx.max_backlog = 0;
        extern char __end__, __HeapLimit;
        printf("@mem rings %lu %lu %lu %lu of %u | routes %u of %u | stack %lu %lu of %u | free %lu\n",
               (unsigned long)ports[0].rx.max_backlog, (unsigned long)ports[1].rx.max_backlog,
               (unsigned long)ports[2].rx.max_backlog, (unsigned long)ports[3].rx.max_backlog, (unsigned)PS_LINK_RING_WORDS,
               router.n_entries, (unsigned)PS_RT_MAX_ENTRIES, (unsigned long)stack_used(1), (unsigned long)stack_used(0),
               (unsigned)STACK_REGION, (unsigned long)(&__HeapLimit - &__end__));
        return;
    }
    if (!strcmp(c, "!drain")) {                           /* a slice of the local recording's log (docs/19) */
        if (recording) { printf("@err drain: stop recording first (!rec 0)\n"); return; }
        uint32_t off = argc > 1 ? (uint32_t)strtoul(argv[1], 0, 0) : 0u, want = argc > 2 ? (uint32_t)strtoul(argv[2], 0, 0) : 2048u;
        if (want > 4096u) want = 4096u;
        drain(off, want);
        return;
    }
    if (!strcmp(c, "!weights")) {
        if (exp_state == EXP_RUNNING) printf("@err weights: stop the run first\n");
        else { print_weights(); if (net_ran && !weights_read) { weights_read = true; prep_again = true; } }
        return;
    }
    if (!g_root) { printf("@err not the root\n"); return; }
    bool busy = rq_seq != __atomic_load_n(&rq_ack, __ATOMIC_ACQUIRE);
    if (!strcmp(c, "!load") && argc == 3) {
        host_id = (uint32_t)strtoul(argv[1], 0, 0); host_expect = (uint32_t)strtoul(argv[2], 0, 0); host_len = 0;
        if (busy || dist_state == DIST_SENDING) { printf("@err busy\n"); host_expect = 0; return; }
        if (host_expect < PS_EXP_HDR_WORDS || host_expect > blob_cap) { printf("@err size: this node holds at most %lu words\n", (unsigned long)blob_cap); host_expect = 0; return; }
        printf("@ready\n");
    } else if (!strcmp(c, "!w") && argc >= 3) {
        uint32_t i = (uint32_t)strtoul(argv[1], 0, 16);
        if (!host_expect || i != host_len || i + (uint32_t)(argc - 2) > host_expect) { printf("@err index %lu\n", (unsigned long)host_len); return; }
        for (int k = 2; k < argc; k++) host_buf[host_len++] = (uint32_t)strtoul(argv[k], 0, 16);
        printf("@ack %lx\n", (unsigned long)host_len);
    } else if (!strcmp(c, "!commit")) {
        if (!host_expect || host_len != host_expect) { printf("@err incomplete %lu/%lu\n", (unsigned long)host_len, (unsigned long)host_expect); return; }
        ps_exp_status_t st = ps_exp_check(host_buf, host_len);
        if (st != PS_EXP_OK) { printf("@err %s\n", ps_exp_status_str(st)); return; }
        ps_dims_t d = ps_exp_dims(host_buf);
        if (d.w != g_dims.w || d.h != g_dims.h) { printf("@err blob is for %ux%u, torus is %ux%u\n", d.w, d.h, g_dims.w, g_dims.h); return; }
        if (busy) { printf("@err busy\n"); return; }
        root_request(RQ_COMMIT, host_len);
        while (rq_seq != __atomic_load_n(&rq_ack, __ATOMIC_ACQUIRE)) mailbox();   /* core 1 may stop us */
        host_expect = 0;
        printf("@session %u\n", run_session);
    } else if (!strcmp(c, "!start")) {
        uint32_t delay = argc > 1 ? (uint32_t)strtoul(argv[1], 0, 0) : 1000u;
        if (delay < 300u) delay = 300u;                    /* time for the beacon to reach every node */
        if (busy) { printf("@err busy\n"); return; }
        root_request(RQ_START, delay);
        while (rq_seq != __atomic_load_n(&rq_ack, __ATOMIC_ACQUIRE)) mailbox();
        printf("@start %u %lu\n", run_session, (unsigned long)run_S);
    } else if (!strcmp(c, "!stop")) {
        if (busy) { printf("@err busy\n"); return; }
        root_request(RQ_STOP, 0);
        while (rq_seq != __atomic_load_n(&rq_ack, __ATOMIC_ACQUIRE)) mailbox();
        printf("@stop %u\n", run_session);
    } else if (!strcmp(c, "!status")) {
        static const char *DS[] = { "idle", "sending", "done", "failed" };
        uint32_t now = now_ms();
        printf("@status session %u dist %s pass %u step %lu run %d S %lu nodes %u\n", run_session, DS[dist_state & 3u],
               dist_pass, (unsigned long)tick_count, run_on, (unsigned long)run_S, (unsigned)(g_dims.w * g_dims.h));
        for (unsigned i = 0; i < (unsigned)g_dims.w * g_dims.h && i < MAX_NODES; i++) {
            ps_coord_t c2 = ps_node_coord(i, g_dims);
            /* reports carry 20 bits of value: a running node's start step is the one nearest run_S */
            uint32_t v = reps[i].value;
            if (reps[i].code == PS_LD_RUNNING && v <= 0xFFFFFu) v = run_S - ((run_S - v) & 0xFFFFFu);
            printf("@node %u %u %s %u %lu %lu\n", c2.x, c2.y, code_name(reps[i].code), reps[i].session,
                   (unsigned long)v, (unsigned long)(reps[i].code ? now - reps[i].ms : 0));
        }
        printf("@end\n");
    } else printf("@err unknown command\n");
}

/* Step 1d (docs/17): in a carrier tile the controller knows which socket this node is in, from the
 * channel it hears it on. Ask it, for up to half a second; without a controller the straps and the
 * inventory decide, as before. The question also tells the controller whether the node has PSRAM. */
static NODE_COLD void ask_controller(uint32_t psram_bytes) {
#ifndef PICOSPINN_SOLO
    const uint8_t f[5] = { PS_CTRL_WHERE, (uint8_t)psram_bytes, (uint8_t)(psram_bytes >> 8), (uint8_t)(psram_bytes >> 16),
                           (uint8_t)(psram_bytes >> 24) };
    asking_ctrl = true;
    for (int k = 0; k < 10 && __atomic_load_n(&ctrl_slot_x, __ATOMIC_ACQUIRE) < 0; k++) {
        ps_side_send(PS_FR_CTRL, f, sizeof f);
        for (uint64_t until = time_us_64() + 50000u; time_us_64() < until && __atomic_load_n(&ctrl_slot_x, __ATOMIC_ACQUIRE) < 0; )
            ps_side_poll();
    }
    asking_ctrl = false;                             /* the handler runs on this core only, from ps_side_poll */
    if (ctrl_slot_x >= 0) ps_slot_from_controller(ctrl_slot_x, ctrl_slot_y);
#else
    (void)psram_bytes;
#endif
}

static void console(void) {
    for (int n = 0; n < 256; n++) {
        int c = getchar_timeout_us(0);
        if (c < 0) return;
        if (line_n == 0 && c != '!') {                     /* single keys, for humans */
            if (c == 'g' && exp_state == EXP_RUNNING) stimulate_all(tick_count);
            else if (c == 'x') net.silenced = !net.silenced;
            else if (c == 'r') memset(pst, 0, sizeof pst);
            continue;
        }
        if (c == '\r' || c == '\n') { line[line_n] = 0; command(line); line_n = 0; return; }
        if (line_n < sizeof line - 1) line[line_n++] = (char)c;
    }
}

/* The 2 s report runs from RAM, during a run too, so its text must be in RAM. The compiler keeps one copy of a
 * literal that a console command (NODE_COLD: its strings are in flash, boards/cold_strings.ld) uses as well, and
 * may put it with either: these the report shares with one are arrays of its own. boards/check_cold_strings.py
 * fails the build if code in RAM points at a string in flash. */
static const char REP_NSEW[] = "NSEW", REP_UP[] = "UP", REP_DOWN[] = "--", REP_NONE[] = "", REP_PORT[] = " %c %s";

int main(void) {
    stack_paint();
    stdio_init_all();
    ps_side_uart_init();                         /* console over the tile controller too */
    ws2812_program_init(np_pio, np_sm, pio_add_program(np_pio, &ws2812_program), PS_PIN_NEOPIXEL, 800000.0f);
    neopixel(3, 3, 3);

    pico_get_unique_board_id_string(serial, sizeof serial);
    pico_unique_board_id_t uid; pico_get_unique_board_id(&uid);
    uint32_t lo, hi; memcpy(&lo, uid.id, 4); memcpy(&hi, uid.id + 4, 4);
    node_nonce = ps_tt_hash(lo ^ ps_tt_hash(hi));
    g_psram = ps_psram_init();                       /* before the straps: the chip's select pin is the SY strap's */
    ps_slot_psram_probed(g_psram.bytes != 0);
    place_memory();                                  /* blob buffers, neurons, and the weights that learn (picospinn/experiment.h) */
    const uint64_t asked_from = time_us_64();
    ask_controller(psram_usable);
    const uint32_t asked_ms = (uint32_t)((time_us_64() - asked_from) / 1000u);
    g_slot = ps_slot_find(serial);
    expect_x = g_slot.x; expect_y = g_slot.y;

    bool is_root = expect_x == 0 && expect_y == 0;
    if (is_root && sync_driven_elsewhere()) g_sync_ctrl = true;      /* a tile controller drives SYNC */
    sync_setup(is_root && !g_sync_ctrl);
    multicore_launch_core1(core1_main);

    sleep_ms(asked_ms < 1000u ? 1000u - asked_ms : 0u);   /* the banner a second after start-up, as before the question */
    printf("\nPicoSpinn exp (M7) | serial %s | %s | keys: g stimulate, x silence, r reset; host: tools/loader/psload.py\n",
           serial, !is_root ? "SYNC input" : g_sync_ctrl ? "ROOT, SYNC from the tile controller" : "ROOT, driving SYNC");
    ps_slot_print(&g_slot);
    print_psram();

    uint32_t processed = tick_count, overruns = 0, busy_max = 0, flash_until = 0, last_edges = 0;
    uint64_t busy_sum = 0, steps = 0, next_report = time_us_64() + 2000000;
    bool shown = false;

    for (;;) {
        mailbox();
        ps_side_test_poll();
        if (!shown && net_ready) { shown = true; show_dim(); }

        /* Catch up at most a few steps, then service the mailbox and console, so an
         * overloaded node still answers (and can be stopped). */
        for (unsigned burst = 0; processed != tick_count && burst < 4u; burst++) {
            uint64_t t0 = time_us_64();
            uint32_t t = processed;
            uint32_t g = t + g_offset;
            if (exp_state == EXP_ARMED && g_aligned && (int32_t)(g - exp_S) >= 0) { exp_state = EXP_RUNNING; net_ran = true; }
            if (exp_state == EXP_RUNNING) {
                /* each spike lands at (step it was sent) + 1 + delay, whenever it arrived */
                uint64_t sk; uint32_t nin = 0;
                uint32_t ta = time_us_32();
                while (ps_spsc_pop64(&q_in, &sk)) {
                    ps_net_on_spike_sent(&net, (uint32_t)sk, (uint32_t)(sk >> 32) - g_offset, t);
                    nin++;
                }
                uint32_t tb = time_us_32();
                uint32_t r = g - exp_S;
                if (rw_n || loc.nplast) { ps_side_poll(); reward_due(g); }   /* a reward for this step may only just have come */
                ps_exp_apply_stim(&loc, r, t);           /* the same code as the host simulator */
                uint32_t tc2 = time_us_32();
                if (recording) { rec_intake_us += tb - ta; rec_stim_us += tc2 - tb; rec_spikes_in += nin; t_lif_start = tc2; rec_S = exp_S; }
                /* what this step writes down: nothing outside the part of the run asked for */
                const bool rec_now = recording && !rec_quiet && r >= rec_from && r < rec_to;
                memset(step_count, 0, sizeof step_count);            /* step_mask: cleared as it is recorded */
                cur_g = g;
                ps_net_step_at(&net, t, r);
                if (rec_now && rec_local)
                    for (unsigned k = 0; k < nvprobe; k++) if (r % vprobes[k].every == 0) vp_block(k, g);
#if PS_NET_PLASTIC
                if (rec_now && rec_local)
                    for (unsigned k = 0; k < nwsnap; k++) ws_block(k, g, r);
#endif
                if (rec_now && loc.nwprobe) {
                    uint16_t which = 0;
                    for (unsigned k = 0; k < loc.nwprobe; k++) if (r % loc.wprobe[k].every == 0) which |= (uint16_t)(1u << k);
                    if (which) {
                        if ((uint8_t)(wq_tail - wq_head) < 32u) {
                            wrec_t *wr = &wq[wq_tail++ % 32u];
                            wr->g = g; wr->which = which;
                            for (unsigned k = 0; k < loc.nwprobe; k++)
                                wr->v[k] = ps_plast_get(&loc.plast[loc.wprobe[k].plast], loc.wprobe[k].pre, loc.wprobe[k].post);
                        } else rec_drops++;
                    }
                }
                if (rec_now && nprobe) {
                    if ((uint16_t)(vq_tail - vq_head) < 256u) {
                        vrec_t *vr = &vq[vq_tail++ % 256u];
                        vr->g = g;
                        for (unsigned k = 0; k < nprobe; k++) vr->v[k] = pops[probes[k].pop_index].v[probes[k].neuron];
                    } else rec_drops++;
                }
                ps_side_poll();                              /* SPK_IN2 frames that arrived meanwhile */
                inject_due(g);
                if (pre_ok && pre_session == running_session) preload_due(r);   /* (input for this load only) */
                env_outputs(g);
                bool any = false;
                for (uint8_t k = 0; k < net.npops; k++) {
                    popstat_t *ps = &pst[k];
                    if (step_count[k]) {
                        any = true;
                        ps->spikes += step_count[k];
                        if (!ps->active_prev) {                      /* a new volley */
                            if (ps->volleys) ps->period = r - ps->last_volley;
                            ps->last_volley = r; ps->volleys++; ps->last_size = step_count[k]; ps->spread = 1;
                        } else { ps->last_size += step_count[k]; ps->spread++; }
                        for (uint64_t gm = step_groups[k]; gm; gm &= gm - 1u) {
                            unsigned grp = (unsigned)__builtin_ctzll(gm);
                            if (rec_now && !(rec_skip >> (loc.pop_ids[k] & 31u) & 1u)) {
                                if ((uint16_t)(rec_tail - rec_head) < 512u)
                                    recq[rec_tail++ % 512u] = (rec_t){ g, loc.pop_ids[k], (uint16_t)(grp * 64u), step_mask[k][grp] };
                                else rec_drops++;
                            }
#if PS_EXP_SELF_DIRECT
                            if (self_k[k])                   /* taken in as at the start of step t + 1 */
                                for (uint64_t m = step_mask[k][grp]; m; m &= m - 1u)
                                    ps_net_on_spike_sent(&net, ps_mc_key(net.here.x, net.here.y, 0, loc.pop_ids[k],
                                                         (uint16_t)(grp * 64u + (unsigned)__builtin_ctzll(m))), t, t + 1u);
#endif
                            step_mask[k][grp] = 0;
                        }
                        step_groups[k] = 0;
                    }
                    ps->active_prev = step_count[k] != 0;
                }
                if (any) { show_flash(); flash_until = to_ms_since_boot(get_absolute_time()) + 60; }
            } else {
                uint32_t key;
                while (ps_spsc_pop(&q_in, &key)) {}                 /* not running: discard */
            }
            processed++;
            uint32_t busy = (uint32_t)(time_us_64() - t0);
            busy_sum += busy; steps++;
            if (busy > busy_max) busy_max = busy;
            uint32_t lag = tick_count - processed;
            if (lag > 1) overruns++;
            if (recording) {
                if (exp_state == EXP_RUNNING) rec_lif_us += (uint32_t)(time_us_32() - t_lif_start);
                rec_busy_sum += busy; rec_steps++;
                if (busy > rec_busy_max) rec_busy_max = busy;
                if (lag > 1) rec_overruns++;
                if (lag > rec_lag_max) rec_lag_max = lag;
            }
        }

        /* tell the controller which global step this is, every 256 steps (it maps its own count) */
        {
            static uint32_t last_tick_sent;
            uint32_t tc = tick_count;
            if (g_aligned && (tc >> 8) != (last_tick_sent >> 8)) {
                last_tick_sent = tc;
                uint32_t gg = tc + g_offset, d = (uint32_t)(time_us_64() - last_edge_us);
                uint8_t f[6] = { (uint8_t)gg, (uint8_t)(gg >> 8), (uint8_t)(gg >> 16), (uint8_t)(gg >> 24),
                                 (uint8_t)(d > 65535u ? 65535u : d), (uint8_t)((d > 65535u ? 65535u : d) >> 8) };
                ps_side_send(PS_FR_TICK, f, sizeof f);
            }
        }
        /* tell the controller how this node is doing, about once a second and at once when its
         * state changes (PS_FR_STATS, include/picospinn/nodestats.h): the controller supervises a
         * standalone run with these and keeps its summary from them. When a run ends, what it came
         * to is sent once more as PS_NS_FINAL, before the new state. */
        {
            static uint32_t last_stats_sent; static uint16_t last_key = 0xFFFFu;
            static ps_node_stats_t live;                       /* the run in progress */
            uint32_t tc = tick_count;
            ps_node_stats_t st = { 0 };
            st.state = exp_state == EXP_RUNNING ? PS_NS_RUNNING : exp_state == EXP_ARMED ? PS_NS_ARMED : fill.complete ? PS_NS_LOADED : PS_NS_IDLE;
            st.session = fill.session;
            st.exp_id = fill.complete ? ps_exp_id(fill_buf) : 0;
            st.overruns = overruns; st.busy_max = busy_max; st.late = net.spikes_late;
            if (exp_state == EXP_RUNNING) {
                st.steps = tc + g_offset - exp_S;
                st.npops = net.npops;
                for (uint8_t k = 0; k < st.npops && k < PS_NS_MAX_POPS; k++) {
                    st.pop[k].id = loc.pop_ids[k]; st.pop[k].n = pops[k].n; st.pop[k].spikes = pst[k].spikes;
                }
                live = st;
            }
            uint16_t key = (uint16_t)(st.state << 8 | st.session);
            uint8_t f[PS_NS_MAX_BYTES];
            if (key != last_key && (last_key >> 8) == PS_NS_RUNNING) {
                live.state = PS_NS_FINAL;
                ps_side_send(PS_FR_STATS, f, ps_node_stats_encode(&live, f));
            }
            if ((tc >> 10) != (last_stats_sent >> 10) || key != last_key) {
                last_stats_sent = tc; last_key = key;
                ps_side_send(PS_FR_STATS, f, ps_node_stats_encode(&st, f));
            }
        }
        uint32_t nowms = to_ms_since_boot(get_absolute_time());
        if (flash_until && (int32_t)(nowms - flash_until) >= 0) { flash_until = 0; show_dim(); }
        {   /* a local recording is a memory copy: drain more each time round (docs/19) */
            const int m = rec_local && recording ? 8 : 1;
            for (int n = 0; n < 8 * m && print_rec_step(); n++) {}
            for (int n = 0; n < 4 * m && vq_head != vq_tail; n++) print_vrec(&vq[vq_head++ % 256u]);
            for (int n = 0; n < 2 * m && wq_head != wq_tail; n++) print_wrec(&wq[wq_head++ % 32u]);
        }
        console();

        if (time_us_64() >= next_report && (recording || controller_driving() || ps_side_test_busy())) next_report = time_us_64() + 2000000;
        if (!recording && !controller_driving() && !ps_side_test_busy() && time_us_64() >= next_report) {
            next_report += 2000000;
            if (time_us_64() > next_report) next_report = time_us_64() + 2000000;
            uint32_t e = edges; last_edges = e;
            uint64_t span = last_edge_us - first_edge_us;
            uint32_t mhz = span ? (uint32_t)((uint64_t)(e - 1u) * 1000000000ull / span) : 0;   /* edges/s x 1000 */
            static const char *ST[] = { "idle", "armed", "running" };
            printf("\nexp %s (%u,%u)%s | SYNC %s %lu.%03lu Hz | step %lu global %lu%s | busy avg %lu us max %lu us | overruns %lu\n",
                   serial, g_here.x, g_here.y, g_root ? " ROOT" : REP_NONE, sync_external() ? "ext" : "LOCAL",
                   (unsigned long)(mhz / 1000u), (unsigned long)(mhz % 1000u), (unsigned long)processed, (unsigned long)(processed + g_offset),
                   g_aligned ? REP_NONE : " (not aligned)",
                   (unsigned long)(steps ? busy_sum / steps : 0), (unsigned long)busy_max, (unsigned long)overruns);
            unsigned hashed = 0;
            for (uint8_t j = 0; j < net.nproj; j++)
                hashed += net.proj[j].conn == PS_CONN_FIXED_PROB && !net.proj[j].plast && !net.proj[j].syn_index && !net.proj[j].ext_index;
            printf("  experiment %lu: %s%s | start %lu | %u pop(s), %u proj, %u stim | neuron memory %lu/%lu | loaded session %u%s\n",
                   (unsigned long)exp_id, ST[exp_state], net.silenced ? " SILENCED" : REP_NONE, (unsigned long)exp_S,
                   net.npops, net.nproj, loc.nstim, (unsigned long)loc.mem_used, (unsigned long)loc.mem_bytes,
                   fill.session, fill.complete ? REP_NONE : " (incomplete)");
            printf("  built in %lu ms | compiled synapses %u here, %lu in PSRAM | %u projection(s) hashed\n", (unsigned long)build_ms,
                   (unsigned)net.nsyn, (unsigned long)net.ext_nsyn, hashed);
            if (loc.syn_first) printf("  weights that learn: %lu bytes in SRAM, %lu in PSRAM\n", (unsigned long)loc.syn_first_used, (unsigned long)loc.syn_used);
            for (uint8_t k = 0; k < net.npops; k++)
                printf("  pop %u (%u neurons, %u delay slots): spikes %lu | volleys %lu | last %lu spikes over %lu step(s) at %lu | period %lu\n",
                       loc.pop_ids[k], pops[k].n, pops[k].slots, (unsigned long)pst[k].spikes, (unsigned long)pst[k].volleys,
                       (unsigned long)pst[k].last_size, (unsigned long)pst[k].spread, (unsigned long)pst[k].last_volley,
                       (unsigned long)pst[k].period);
            printf("  spikes in %lu out %lu unmatched %lu late %lu | queue drops in %lu out %lu | routed %lu noroute %lu blocked %lu down %lu rerouted %lu swapped %lu\n",
                   (unsigned long)net.spikes_in, (unsigned long)net.spikes_out, (unsigned long)net.spikes_unmatched,
                   (unsigned long)net.spikes_late, (unsigned long)q_in.dropped, (unsigned long)(q_out.dropped + out_dropped),
                   (unsigned long)sw.routed, (unsigned long)sw.drop_noroute, (unsigned long)sw.drop_blocked,
                   (unsigned long)sw.drop_down, (unsigned long)sw.rerouted, (unsigned long)sw.swapped);
            if (g_root && !g_sync_ctrl) printf("  sync: steps %lu | pin edges %lu (glitches %lu) | missed %lu\n", (unsigned long)edges,
                               (unsigned long)pin_edges, (unsigned long)pin_glitches, (unsigned long)sync_missed);
            else printf("  sync: edges %lu | glitches %lu | missed %lu | offset %ld (changes %lu, rejected %lu)\n", (unsigned long)edges,
                        (unsigned long)sync_glitches, (unsigned long)sync_missed, (long)(int32_t)g_offset, (unsigned long)ts.changes, (unsigned long)ts.rejected);
            printf("  loader: time %s (%lu used) | reports %lu lost %lu | starts %lu | ldq drops %lu | rx drops %lu\n",
                   g_aligned ? "aligned" : REP_DOWN, (unsigned long)ts.used, (unsigned long)ld_reports_sent,
                   (unsigned long)ld_reports_lost, (unsigned long)starts,
                   (unsigned long)(ldq[0].drops + ldq[1].drops + ldq[2].drops + ldq[3].drops), (unsigned long)ldrx_drops);
            { uint32_t fg, fb; ps_side_frame_stats(&fg, &fb);
            printf("  side channel: rx overruns %lu | tx waits %lu | frames in %lu, bad %lu | injected %lu late %lu dropped %lu\n",
                   (unsigned long)ps_side_uart_rx_overruns(), (unsigned long)ps_side_uart_tx_waits(),
                   (unsigned long)fg, (unsigned long)fb, (unsigned long)inj_total, (unsigned long)inj_late,
                   (unsigned long)inj_drops); }
            printf("  links:");
            for (int p = 0; p < PS_NUM_MESH_PORTS; p++)
                printf(REP_PORT, REP_NSEW[p], ports[p].lp.state == PS_LS_UP ? REP_UP : REP_DOWN);
            uint32_t le = 0;
            for (int p = 0; p < PS_NUM_MESH_PORTS; p++) le += ports[p].parity + ports[p].framing + ports[p].lp.rx_overflow;
            uint32_t eb = 0;
            for (int p = 0; p < PS_NUM_MESH_PORTS; p++) eb += ports[p].errors_before_up;
            printf(" | link errors %lu (%lu at power-on, before the links came up)\n", (unsigned long)le, (unsigned long)eb);
            printf("  link errors by port, framing/parity/overflow/rx-FIFO stalls:");
            for (int p = 0; p < PS_NUM_MESH_PORTS; p++)
                printf(" %c %lu/%lu/%lu/%lu", REP_NSEW[p], (unsigned long)ports[p].framing, (unsigned long)ports[p].parity,
                       (unsigned long)ports[p].lp.rx_overflow, (unsigned long)ports[p].rxstall);
            printf("\n  link ring words waited for (their DMA write late) / that really held the ring's empty value:");
            for (int p = 0; p < PS_NUM_MESH_PORTS; p++)
                printf(" %c %lu/%lu", REP_NSEW[p], (unsigned long)ports[p].rx.late, (unsigned long)ports[p].rx.late_matched);
            printf("\n");
        }
    }
}
