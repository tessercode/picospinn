/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * picospinn_ctrl: the tile controller.
 *
 *   - drives SYNC (1 kHz, 10 % duty, rising edge = start of a step); refuses to
 *     drive while something else already does
 *   - one USB cable, six CDC ports: 0 = this console, 1-4 = transparent
 *     consoles of nodes (0,0) (1,0) (0,1) (1,1) over their 3 Mbaud side channels,
 *     5 = the chat (below)
 *
 * Node channels (controller pins):
 *   (0,0) UART0  TX GPIO0  RX GPIO1      (1,0) UART1  TX GPIO4  RX GPIO5
 *   (0,1) PIO    TX GPIO9  RX GPIO10     (1,1) PIO    TX GPIO11 RX GPIO20
 * Every received byte lands in a 4 KiB DMA ring per node, so nothing is lost
 * while USB is busy; the main loop moves it to the node's CDC port.
 *
 * Standalone runs (docs/12-standalone.md): !sa (what is deployed and what it is doing), !sa begin|d|end
 * (deploy), !sa auto 0|1, !sa run, !sa stop, !sa clear [log], !sa log [N], !sa src. A jumper from A0 to
 * GND at power-up holds a deployment from starting.
 *
 * Chat (chat.h): CDC 5 takes plain words ("power cycle the nodes", "are the links up?") and turns them
 * into the console commands below, asking before anything that changes the tile.
 *
 * The chat's model (chat_model.h) lives in flash at 4 MiB (MODEL_OFF: tools/chat/model/export.py writes it,
 * tools/flash/flash_all.py --controller --model chat_model.bin puts it there) and runs on core 1. With no model there, the chat
 * uses its phrase matcher. Console: !chat (model status, timing), !chat parse TEXT (what a request becomes, run
 * nothing: for checking the controller against the host, tools/chat/model/device_eval.py), !chat flashtest N
 * (write a scratch sector at 7 MiB N times while core 1 runs the model: flash writes must not disturb it),
 * !chat math int8|float (the matrix products: int8, the default, or float, for comparing).
 *
 * One port (mux.h): !mux 1 sends the nodes' lines down this console, marked ~N; !to N TEXT types a line
 * to node N. For a browser, which is given serial ports one at a time. Off again when the port closes.
 *
 * Console commands (CDC 0): !ctrl (status), !sync on|off, and SWD:
 *   !swd scan                   connect to every node: DP ID, AP ID, chip ID, core state
 *   !swd read N ADDR [COUNT]    32-bit words from node N's memory (N = 0..3 or x,y)
 *   !swd write N ADDR VALUE
 *   !swd halt N | run N | reset N
 *   !swd ap N ADDR | dp N A     raw debug-port access (ADIv6 AP address / DP register)
 *   !swd khz F                  SWD clock (default 1000)
 *   !img begin SIZE CRC | !img d OFFSET HEX | !img end      receive a flash image (tools/flash/flash_all.py --swd)
 *   !swd flash N|all            program the image into node N (or all four), verify, restart
 *   !dap [N]                    which node the CMSIS-DAP interface (OpenOCD, gdb) debugs
 *   !exp begin WORDS CRC | d OFF HEX | end    the experiment blob (for its environment)
 *   !env start S [STEPS] | !env stop | !env     run the environment from global step S (env.c)
 *   !inj begin N CRC | d HEX | end | start S | stop   replay a spike list into external populations
 *   !link baud B                set every side channel to B bit/s (both ends; nodes fall back on their own
 *                               if the new rate does not work)
 *   !power                      node power state (Phase 2 carrier) and which nodes have spoken since power-on
 *   !power off | on | cycle [MS]   switch the nodes' 5 V (NODE_PWR_EN, GPIO8 = PCS); cycle waits MS. Only with the
 *                                  Phase 2 carrier's switch (the default build); with -DPICOSPINN_NODE_POWER_SWITCH=OFF, @err ("force")
 *                               (default 500) off, then reports which nodes answer
 *   !oled [on|off|test]         the display on the STEMMA QT port (oled.c, docs/21): found or not, frames sent;
 *                               off and on; a test pattern that lights every pixel (until the next !oled)
 *   !link test SECONDS [SIZE [MASK [DIR]]]   stream test frames (payload SIZE, nodes in MASK, DIR both|up|down)
 *                               and report throughput and errors per node (tools/loader/psload.py sidesweep)
 * A 1200-baud open of
 * CDC 0 reboots into the USB bootloader, so tools/flash/flash_all.py works here too.
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/bootrom.h"
#include "pico/unique_id.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/uart.h"
#include "tusb.h"
#include "uart_pio.pio.h"
#include "ws2812.pio.h"
#include "swd.h"
#include "swd_flash.h"
#include "dap.h"
#include "picospinn/experiment.h"
#include "picospinn/frame.h"
#include "picospinn/nodestats.h"
#include "env.h"
#include "standalone.h"
#include "oled.h"
#include "mux.h"
#ifndef PICOSPINN_CHAT
#define PICOSPINN_CHAT 1                /* CMake: -DPICOSPINN_CHAT=OFF builds without the chat (CDC 5 stays, says so) */
#endif
#ifndef PICOSPINN_CHAT_MODEL
#define PICOSPINN_CHAT_MODEL PICOSPINN_CHAT   /* -DPICOSPINN_CHAT_MODEL=OFF: the chat, phrase matching only */
#endif
#if PICOSPINN_CHAT_MODEL && !PICOSPINN_CHAT
#error "the chat's model needs the chat (PICOSPINN_CHAT)"
#endif
#if PICOSPINN_CHAT
#include "chat.h"
#include "chat_model.h"                 /* its answer's type, which the chat reads (the engine only with the model) */
#endif
#if PICOSPINN_CHAT_MODEL
#include "pico/multicore.h"
#endif
#include "pico/flash.h"
#include <stdlib.h>

#define BAUD       3000000u
#define PIN_SYNC   7
#define PIN_HOLD   26          /* A0: a jumper to GND at power-up holds a standalone deployment from starting */
#define PIN_LIGHT  PICO_DEFAULT_WS2812_PIN      /* the Feather's own NeoPixel: what a standalone run is doing */
#define PIN_PWR_EN 8           /* PCS -> NODE_PWR_EN on the Phase 2 carrier (10k pull-up there: nodes on by default) */
#define NCH        4
#define CHAT_ITF   5           /* the chat port */
#define RING_BITS  12
#define RING       (1u << RING_BITS)

typedef struct {
    const char *name;
    uart_inst_t *uart;          /* or 0: PIO */
    uint tx, rx;
    uint sm_tx, sm_rx;
    int dma;
    uint32_t tail;              /* ring read position (bytes consumed, free-running) */
    uint32_t to_usb, to_node, dropped, lost;
    ps_deframer_t dfr;                      /* frames from the node */
    uint8_t text[4096]; uint32_t text_head, text_tail;   /* decoded console text waiting for USB */
    uint32_t text_overflow;                              /* text dropped: the host did not read */
    uint8_t txb[1024];  volatile uint32_t tx_head, tx_tail;   /* encoded frames waiting for the wire */
    int tx_dma; volatile uint32_t tx_fly;                /* a DMA channel takes them there: tx_fly bytes from tx_tail are on their way
                                                          * (volatile, the three: the DMA's interrupt reads the first and moves the others) */
} chan_t;

static chan_t ch[NCH] = {
    { "(0,0)", uart0, 0, 1, 0, 0, -1, 0, 0, 0, 0, 0 },
    { "(1,0)", uart1, 4, 5, 0, 0, -1, 0, 0, 0, 0, 0 },
    { "(0,1)", 0, 9, 10, 0, 1, -1, 0, 0, 0, 0, 0 },
    { "(1,1)", 0, 11, 20, 2, 3, -1, 0, 0, 0, 0, 0 },
};
static uint8_t ring[NCH][RING] __attribute__((aligned(RING)));
static uint32_t chan_baud[NCH] = { BAUD, BAUD, BAUD, BAUD };     /* achieved bit rates (!link baud) */
static PIO const pio = pio0;

/* ---------------------------------------------------------------- node channels */
static void chan_init(chan_t *c, unsigned i, uint off_tx, uint off_rx) {
    const volatile void *src;
    uint dreq;
    if (c->uart) {
        chan_baud[i] = uart_init(c->uart, BAUD);
        uart_set_fifo_enabled(c->uart, true);
        gpio_set_function(c->tx, UART_FUNCSEL_NUM(c->uart, c->tx));
        gpio_set_function(c->rx, UART_FUNCSEL_NUM(c->uart, c->rx));
        gpio_pull_up(c->rx);
        src = &uart_get_hw(c->uart)->dr;
        dreq = uart_get_dreq(c->uart, false);
    } else {
        ps_uart_tx_init(pio, c->sm_tx, off_tx, c->tx, BAUD);
        ps_uart_rx_init(pio, c->sm_rx, off_rx, c->rx, BAUD);
        src = (const volatile uint8_t *)&pio->rxf[c->sm_rx] + 3;     /* the byte is in bits 31:24 */
        dreq = pio_get_dreq(pio, c->sm_rx, false);
    }
    ps_deframer_init(&c->dfr);
    c->dma = dma_claim_unused_channel(true);
    dma_channel_config cfg = dma_channel_get_default_config((uint)c->dma);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_8);
    channel_config_set_read_increment(&cfg, false);
    channel_config_set_write_increment(&cfg, true);
    channel_config_set_ring(&cfg, true, RING_BITS);
    channel_config_set_dreq(&cfg, dreq);
    dma_channel_configure((uint)c->dma, &cfg, ring[i], src, dma_encode_endless_transfer_count(), true);
    /* and out: bytes from the queue to the UART's data register or the PIO's TX FIFO, as fast as it takes them */
    c->tx_dma = dma_claim_unused_channel(true);
    dma_channel_config tcfg = dma_channel_get_default_config((uint)c->tx_dma);
    channel_config_set_transfer_data_size(&tcfg, DMA_SIZE_8);
    channel_config_set_read_increment(&tcfg, true);
    channel_config_set_write_increment(&tcfg, false);
    channel_config_set_dreq(&tcfg, c->uart ? uart_get_dreq(c->uart, true) : pio_get_dreq(pio, c->sm_tx, true));
    dma_channel_configure((uint)c->tx_dma, &tcfg, c->uart ? (volatile void *)&uart_get_hw(c->uart)->dr : (volatile void *)&pio->txf[c->sm_tx],
                          c->txb, 0, false);
    dma_channel_set_irq0_enabled((uint)c->tx_dma, true);
}

/* bytes the DMA has written so far, free-running (wraps with the ring position) */
static uint32_t chan_head(const chan_t *c, unsigned i, uint32_t prev_head) {
    uint32_t w = (uint32_t)(dma_channel_hw_addr((uint)c->dma)->write_addr - (uintptr_t)ring[i]);
    uint32_t base = prev_head & ~(RING - 1u);
    uint32_t h = base | w;
    if (h < prev_head) h += RING;
    return h;
}
static uint32_t heads[NCH];
static bool nodes_off;                  /* !power off: node pins floated, queued output dropped */

/* What is queued for a node goes out by DMA: a transfer feeds the UART or the PIO at the wire's own speed, so a
 * frame leaves in the time its bytes take whatever the main loop is doing (a step's inputs must be with their nodes
 * before the step: docs/06, 2026-12-24).
 * - One stretch of the queue at a time, up to its wrap. When a stretch has gone, the DMA's interrupt starts the next
 *   (chan_tx_irq), so a frame split by the wrap, or queued behind another, follows on at once.
 * - chan_send starts a frame as it queues it (chan_tx_kick), if nothing is on its way.
 * - tx_tail moves when a stretch has gone; tx_fly bytes from it are on their way. chan_tx_room counts what the DMA
 *   has already taken of them as free, so the queue's room is neither overstated nor held back for a stretch's length.
 * The interrupt and the main loop both start stretches: the main loop does it with the interrupt held off. */
static void chan_tx_start(chan_t *c) {                 /* (in the interrupt, or with it held off) */
    if (nodes_off || dma_channel_is_busy((uint)c->tx_dma)) return;      /* (power off: never drive; the pump drops the queue) */
    c->tx_tail += c->tx_fly; c->tx_fly = 0;
    uint32_t n = c->tx_head - c->tx_tail;
    const uint32_t at = c->tx_tail % sizeof c->txb;
    if (!n) return;
    if (n > sizeof c->txb - at) n = (uint32_t)sizeof c->txb - at;
    c->tx_fly = n;
    dma_channel_transfer_from_buffer_now((uint)c->tx_dma, c->txb + at, n);
}
static void chan_tx_kick(chan_t *c) {
    const uint32_t s = save_and_disable_interrupts();
    chan_tx_start(c);
    restore_interrupts(s);
}
static void nib_tx_irq(void);                          /* (the NIB's link, below: the same interrupt) */
static void chan_tx_irq(void) {
    for (unsigned i = 0; i < NCH; i++)
        if (dma_channel_get_irq0_status((uint)ch[i].tx_dma)) { dma_channel_acknowledge_irq0((uint)ch[i].tx_dma); chan_tx_start(&ch[i]); }
    nib_tx_irq();
}
/* bytes the queue has room for */
static uint32_t chan_tx_room(chan_t *c) {
    const uint32_t s = save_and_disable_interrupts();
    uint32_t used = c->tx_head - c->tx_tail;
    if (c->tx_fly) used -= c->tx_fly - dma_channel_hw_addr((uint)c->tx_dma)->transfer_count;   /* (what has left already) */
    restore_interrupts(s);
    return (uint32_t)sizeof c->txb - used;
}
/* nothing more for a node whose power is off: what is queued, and what is on its way (RP2350-E5: a channel's
 * enable bit is cleared before it is aborted, or it may be triggered again; the next start sets it) */
static void chan_tx_drop(chan_t *c) {
    const uint32_t s = save_and_disable_interrupts();
    if (c->tx_fly || dma_channel_is_busy((uint)c->tx_dma)) {
        hw_clear_bits(&dma_hw->ch[c->tx_dma].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
        dma_channel_abort((uint)c->tx_dma);
        dma_channel_acknowledge_irq0((uint)c->tx_dma);
        hw_set_bits(&dma_hw->ch[c->tx_dma].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
    }
    c->tx_fly = 0; c->tx_tail = c->tx_head;
    restore_interrupts(s);
}

/* a frame from node i that is not console text (spikes, statistics: C4 onwards) */
static uint32_t other_frames[NCH];
static uint32_t root_exp_id; static bool root_exp_known;    /* what the root says it has loaded (its stats) */
#if PICOSPINN_CHAT
/* The chat's tile.start sends !start to the root, as a host would. A host then starts the experiment's world
 * itself (psload: !env start S); the chat cannot, so the controller does it from the root's "@start s S", as a
 * standalone run does: only if the world it holds belongs to the experiment the root has loaded. */
static bool chat_start_pending; static uint32_t chat_start_ms;
static void chat_start_reply(const uint8_t *p, size_t n);
#endif
static volatile uint32_t sync_steps, wrap_us;
static void link_on_frame(unsigned i, const uint8_t *p, size_t n);
/* What each node said when it asked where it is (PS_CTRL_WHERE): its PSRAM, and whether it asked */
static uint32_t node_psram[NCH], node_asked[NCH];
static size_t chan_send(chan_t *c, uint8_t type, const uint8_t *p, size_t n);
static void on_node_frame(unsigned i, uint8_t type, const uint8_t *p, size_t n) {
    other_frames[i]++;
    if (type == PS_FR_TEST) { link_on_frame(i, p, n); return; }
    if (type == PS_FR_CTRL) {
        if (n >= 5 && p[0] == PS_CTRL_WHERE) {           /* channel i is the socket of node (i & 1, i >> 1) */
            node_psram[i] = (uint32_t)p[1] | (uint32_t)p[2] << 8 | (uint32_t)p[3] << 16 | (uint32_t)p[4] << 24;
            node_asked[i]++;
            const uint8_t a[5] = { PS_CTRL_SLOT, (uint8_t)(i & 1u), (uint8_t)(i >> 1), 2, 2 };
            chan_send(&ch[i], PS_FR_CTRL, a, sizeof a);
        }
        return;
    }
    if (type == PS_FR_TICK) env_on_tick(i, p, n, sync_steps, time_us_32() - wrap_us);
    else if (type == PS_FR_SPK_OUT2) env_on_spk_out(i, p, n);
    else if (type == PS_FR_STATS) {
        sa_on_stats(i, p, n);
        oled_on_stats(i, p, n);
        ps_node_stats_t s;
        if (i == 0 && ps_node_stats_decode(p, n, &s)) { root_exp_id = s.exp_id; root_exp_known = s.state != PS_NS_IDLE; }
    }
}

/* queue one frame for node i; returns its encoded size, or 0 if there is no room now */
static size_t chan_send(chan_t *c, uint8_t type, const uint8_t *p, size_t n) {
    if (chan_tx_room(c) < PS_FR_ENCODED_MAX) return 0;
    uint8_t enc[PS_FR_ENCODED_MAX];
    size_t m = ps_frame_encode(type, p, n, enc);
    uint32_t h = c->tx_head;
    for (size_t k = 0; k < m; k++) c->txb[h++ % sizeof c->txb] = enc[k];
    c->tx_head = h;                                    /* (whole: the interrupt sends up to tx_head) */
    chan_tx_kick(c);                                   /* on its way now, if nothing else is */
    return m;
}

uint32_t env_controller_step(void) { return sync_steps; }
uint32_t env_now_us(void) { return time_us_32(); }
bool env_has_clock(void) { return true; }
static uint32_t env_tx_full;
/* (Without a board the host stands in for it with `!nib ev`: tools/nib/fake.py.) */
/* ---------------------------------------------------------------- the NIB's link (docs/25 §3, step P3)
 * A UART at 1,000,000 baud on two more PIO state machines: the NIB's TX on A0 (GPIO26), its RX on A1 (GPIO27). The
 * frames are the side channels' (picospinn/frame.h). Received bytes land in a DMA ring, as the nodes' do, and the pump
 * takes messages out of it for env_nib_message. Messages out go by DMA, one frame at a time from a buffer of its
 * own, as the nodes' do (a step's OUT is the NIB's clock: it must not wait for the main loop); the frames behind it
 * wait in a queue, and the DMA's interrupt starts the next.
 * - A0 is also the hold jumper (read once at start-up, before this takes the pin). A NIB's TX idles high, so a NIB
 *   that is powered does not hold a deployment; one that is wired but unpowered may pull A0 low at start-up and hold it.
 * - The link carries 100 bytes a millisecond, and env.c keeps a step's OUT and COUNTS to 96 (env.h), so each step's
 *   has left before the next is ready. The messages that come now and then (WELCOME, RUN, WHO: 26 bytes at most
 *   together) are not in that count: in steps that are full they put the output a quarter of a millisecond behind
 *   for a few steps. Should the link fall a whole step behind, or stall, output must not wait
 *   behind it (docs/25 §5): when a new OUT is queued, an OUT still waiting whole behind the frame being sent is
 *   dropped and counted, and so is every waiting COUNTS but the newest (a clipped step's true counts are what a
 *   board that counts needs most, and it is short). `!nib link` says how many of each were dropped.
 * - A ring the loop did not empty for longer than it holds (10 ms of a full link) has been overwritten, and what is
 *   read from it then is not what came. The DMA does not say so; the pump goes by the time since it last ran. */
static void cprintf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
#define NIB_BAUD 1000000u
_Static_assert((uint64_t)NIB_BAUD / 10u * ENV_STEP_US / 1000000u == ENV_NIB_LINK_BYTES, "env.h's limit for a step's messages is this link's");
#define NIB_PIN_RX 26
#define NIB_PIN_TX 27
#define NIB_SM_TX 1u
#define NIB_SM_RX 2u
#define NIB_RING_BITS 10
#define NIB_RING (1u << NIB_RING_BITS)
#define NIB_TXQ 768u
static uint8_t nib_ring[NIB_RING] __attribute__((aligned(NIB_RING)));
static int nib_dma = -1;
static uint32_t nib_head, nib_tail;                    /* the ring: bytes written and read, free-running */
static ps_deframer_t nib_dfr;
/* the queue out: frames one after another, each behind its type and length (3 bytes), waiting; and the one on its
 * way, which the DMA reads (nib_flying: it is). The interrupt takes the next from the queue, so the main loop touches
 * the queue with interrupts off. */
static uint8_t nib_txq[NIB_TXQ]; static volatile uint32_t nib_txn;
static uint8_t nib_fly[PS_FR_ENCODED_MAX]; static volatile bool nib_flying;
static int nib_tx_dma = -1;
static uint32_t nib_rx_msgs, nib_rx_late, nib_tx_msgs, nib_tx_dropped;
static uint32_t nib_tx_drop_out, nib_tx_drop_counts;      /* of the dropped: OUT and COUNTS overtaken while they waited */
static bool nib_up;

static void nib_link_init(void) {
    ps_uart_tx_init(pio1, NIB_SM_TX, pio_add_program(pio1, &ps_uart_tx_program), NIB_PIN_TX, NIB_BAUD);
    ps_uart_rx_init(pio1, NIB_SM_RX, pio_add_program(pio1, &ps_uart_rx_program), NIB_PIN_RX, NIB_BAUD);
    ps_deframer_init(&nib_dfr);
    nib_dma = dma_claim_unused_channel(true);
    dma_channel_config cfg = dma_channel_get_default_config((uint)nib_dma);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_8);
    channel_config_set_read_increment(&cfg, false);
    channel_config_set_write_increment(&cfg, true);
    channel_config_set_ring(&cfg, true, NIB_RING_BITS);
    channel_config_set_dreq(&cfg, pio_get_dreq(pio1, NIB_SM_RX, false));
    dma_channel_configure((uint)nib_dma, &cfg, nib_ring, (const volatile uint8_t *)&pio1->rxf[NIB_SM_RX] + 3,
                          dma_encode_endless_transfer_count(), true);
    nib_tx_dma = dma_claim_unused_channel(true);
    dma_channel_config tcfg = dma_channel_get_default_config((uint)nib_tx_dma);
    channel_config_set_transfer_data_size(&tcfg, DMA_SIZE_8);
    channel_config_set_read_increment(&tcfg, true);
    channel_config_set_write_increment(&tcfg, false);
    channel_config_set_dreq(&tcfg, pio_get_dreq(pio1, NIB_SM_TX, true));
    dma_channel_configure((uint)nib_tx_dma, &tcfg, &pio1->txf[NIB_SM_TX], nib_fly, 0, false);
    dma_channel_set_irq0_enabled((uint)nib_tx_dma, true);    /* (DMA_IRQ_0: chan_tx_irq, with the nodes' channels) */
    nib_up = true;
}

static void nib_tx_next(void);
static void nib_tx_irq(void) {
    if (nib_tx_dma >= 0 && dma_channel_get_irq0_status((uint)nib_tx_dma)) { dma_channel_acknowledge_irq0((uint)nib_tx_dma); nib_tx_next(); }
}
/* The next waiting frame on its way, if none is (in the interrupt, or with it held off). */
static void nib_tx_next(void) {
    if (nib_tx_dma < 0 || dma_channel_is_busy((uint)nib_tx_dma)) return;
    nib_flying = false;
    if (!nib_txn) return;
    const uint32_t m = (uint32_t)nib_txq[1] | (uint32_t)nib_txq[2] << 8;
    memcpy(nib_fly, nib_txq + 3, m);
    memmove(nib_txq, nib_txq + 3u + m, nib_txn - 3u - m); nib_txn -= 3u + m;
    nib_flying = true;
    dma_channel_transfer_from_buffer_now((uint)nib_tx_dma, nib_fly, m);
}

bool env_send_nib(uint8_t type, const uint8_t *p, size_t n) {
    if (!nib_up) return false;
    uint8_t enc[PS_FR_ENCODED_MAX];
    const size_t m = ps_frame_encode(type, p, n, enc);
    const uint32_t irq = save_and_disable_interrupts();
    if (type == PS_FR_NIB_OUT) {                        /* older output still waiting: it is late already */
        uint32_t at = 0, keep = 0, last_counts = UINT32_MAX;
        for (; at < nib_txn; at += 3u + ((uint32_t)nib_txq[at + 1] | (uint32_t)nib_txq[at + 2] << 8))
            if (nib_txq[at] == PS_FR_NIB_COUNTS) last_counts = at;
        at = 0;
        while (at < nib_txn) {
            const uint32_t len = 3u + ((uint32_t)nib_txq[at + 1] | (uint32_t)nib_txq[at + 2] << 8);
            if (nib_txq[at] == PS_FR_NIB_OUT) { nib_tx_dropped++; nib_tx_drop_out++; }
            else if (nib_txq[at] == PS_FR_NIB_COUNTS && at != last_counts) { nib_tx_dropped++; nib_tx_drop_counts++; }
            else { if (keep != at) memmove(nib_txq + keep, nib_txq + at, len); keep += len; }
            at += len;
        }
        nib_txn = keep;
    }
    const bool fits = m && nib_txn + 3u + m <= NIB_TXQ;
    if (fits) {
        nib_txq[nib_txn] = type; nib_txq[nib_txn + 1] = (uint8_t)m; nib_txq[nib_txn + 2] = (uint8_t)(m >> 8);
        memcpy(nib_txq + nib_txn + 3, enc, m);
        nib_txn += 3u + (uint32_t)m;
        nib_tx_msgs++;
        nib_tx_next();                                  /* on its way now, if nothing else is */
    } else nib_tx_dropped++;
    restore_interrupts(irq);
    return fits;
}

static void nib_link_pump(void) {
    if (!nib_up) return;
    /* (out: env_send_nib starts a message on its way, and the DMA's interrupt the one behind it) */
    /* in: whole messages to env.c. Not from inside one being handled: its print can wait, and the wait pumps. */
    static bool busy;
    if (busy) return;
    busy = true;
    const uint32_t w = (uint32_t)(dma_channel_hw_addr((uint)nib_dma)->write_addr - (uintptr_t)nib_ring);
    nib_head = (nib_head & ~(NIB_RING - 1u)) | w;
    if (nib_head < nib_tail) nib_head += NIB_RING;
    /* (the ring holds NIB_RING bytes, 10.24 ms of a full link: bytes read later than that may not be what came) */
    static uint32_t pumped_us; static bool pumped;
    const uint32_t now_us = time_us_32();
    if (pumped && nib_head != nib_tail && now_us - pumped_us > NIB_RING * 10u - 500u) nib_rx_late++;
    pumped_us = now_us; pumped = true;
    while (nib_tail != nib_head) {
        uint8_t type; const uint8_t *p; size_t n;
        if (!ps_deframe_push(&nib_dfr, nib_ring[nib_tail++ & (NIB_RING - 1u)], &type, &p, &n)) continue;
        nib_rx_msgs++;
        env_nib_message(type, p, n, cprintf);
    }
    busy = false;
}

static void nib_link_status(void) {
    cprintf("@nib link %s: %lu baud, RX A0 TX A1 | in %lu messages (bad CRC %lu, bad shape %lu, read late %lu) | out %lu messages (dropped %lu: OUT %lu, COUNTS %lu; waiting %lu bytes)\r\n",
            nib_up ? "up" : "down", (unsigned long)NIB_BAUD, (unsigned long)nib_rx_msgs, (unsigned long)nib_dfr.bad_crc, (unsigned long)nib_dfr.bad_shape,
            (unsigned long)nib_rx_late, (unsigned long)nib_tx_msgs, (unsigned long)nib_tx_dropped, (unsigned long)nib_tx_drop_out, (unsigned long)nib_tx_drop_counts, (unsigned long)nib_txn);
    (void)nib_flying;
}
bool env_send_frame(unsigned node, uint8_t type, const uint8_t *p, size_t n) {
    if (node >= NCH || !chan_send(&ch[node], type, p, n)) { env_tx_full++; return false; }
    return true;
}

/* What a host types to the root: if it loads or starts something itself, a standalone run
 * stands aside rather than fight it. */
static void cprintf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void host_to_root(const uint8_t *p, uint32_t n) {
    static char line[10]; static unsigned len;
    for (uint32_t k = 0; k < n; k++) {
        char c = (char)p[k];
        if (c == '\r' || c == '\n' || c == ' ') {
            line[len] = 0;
            if (!strcmp(line, "!load") || !strcmp(line, "!commit") || !strcmp(line, "!start") || !strcmp(line, "!stop")) sa_host_took_over();
            if (!strcmp(line, "!stop") && env_active()) env_stop(cprintf);   /* the nodes stop: so does their world */
            len = c == ' ' ? (unsigned)sizeof line : 0;         /* only the first word of a line counts */
        } else if (len < sizeof line - 1) line[len++] = c;
    }
}

/* One port (mux.h): the nodes' lines go down the controller's own port, marked. */
static bool mux_on;
static bool cons_mid, cons_cut, cons_busy;      /* the console's own line: unfinished; cut short; being written now */
static uint32_t cons_mid_us;
static void mux_out(unsigned i, chan_t *c) {
    if (cons_busy) return;                                  /* never in the middle of a line of the controller's own, */
    if (cons_mid && !cons_cut) {                            /* unless it has been left unfinished */
        if (time_us_32() - cons_mid_us < 50000u) return;
        cons_cut = true;
    }
    bool wrote = false;
    for (;;) {
        uint32_t tn = c->text_head - c->text_tail;
        uint8_t piece[PS_MUX_PIECE], line[PS_MUX_PIECE + 4];
        uint32_t n = tn < PS_MUX_PIECE ? tn : PS_MUX_PIECE;
        for (uint32_t k = 0; k < n; k++) piece[k] = c->text[(c->text_tail + k) % sizeof c->text];
        bool whole; size_t len = ps_mux_next(piece, n, &whole);
        if (!len) break;
        size_t total = ps_mux_mark(i, piece, len, whole, line);
        if (tud_cdc_n_write_available(0) < total + 1u) break;
        if (cons_cut) { tud_cdc_n_write(0, "\n", 1); cons_cut = cons_mid = false; }     /* end the line that was cut short */
        tud_cdc_n_write(0, line, (uint32_t)total);
        c->text_tail += (uint32_t)len; c->to_usb += (uint32_t)len; wrote = true;
    }
    if (wrote) tud_cdc_n_write_flush(0);
}

/* Start every queued frame on its way now (env.h). Here chan_send has done so for each as it was queued, and the
 * DMA's interrupt does for what follows, so this has nothing left to do: it is the hook env.c calls, kept for an
 * env_send_frame that only queues. (Frames queued while the nodes' power is off are dropped by the pump, not sent
 * later.) */
void env_flush(void) {
    for (unsigned i = 0; i < NCH; i++) chan_tx_kick(&ch[i]);
}
static void nib_link_pump(void);
static void pump(void) {
    nib_link_pump();
    for (unsigned i = 0; i < NCH; i++) {
        chan_t *c = &ch[i];
        unsigned itf = i + 1;
        /* node -> USB: decode frames from the DMA ring while there is room for their text */
        heads[i] = chan_head(c, i, heads[i]);
        uint32_t avail = heads[i] - c->tail;
        if (avail > RING) { c->lost += avail - RING; c->tail = heads[i] - RING; avail = RING; }  /* overwritten */
        /* Always decode everything: binary frames (spike counts for a running environment) must
         * never wait behind console text that a host holding the port open is not reading. */
        while (avail) {
            uint8_t b = ring[i][c->tail & (RING - 1u)];
            c->tail++; avail--;
            uint8_t type; const uint8_t *p; size_t n;
            if (!ps_deframe_push(&c->dfr, b, &type, &p, &n)) continue;
            if (type == PS_FR_TEXT) {
                if (i == 0) sa_on_root_text(p, n);              /* a standalone run reads the root's answers */
#if PICOSPINN_CHAT
                if (i == 0 && chat_start_pending) chat_start_reply(p, n);   /* the chat started it: its world too */
#endif
#if PICOSPINN_CHAT
                chat_on_node_text(i, p, n);                     /* and the chat, answers it is waiting for */
#endif
                for (size_t k = 0; k < n; k++) {
                    if (c->text_head - c->text_tail < sizeof c->text) c->text[c->text_head++ % sizeof c->text] = p[k];
                    else c->text_overflow++;
                }
            } else on_node_frame(i, type, p, n);
        }
        uint32_t tn = c->text_head - c->text_tail;
        if (tn) {
            if (mux_on) mux_out(i, c);
            else if (!tud_cdc_n_connected(itf)) { c->dropped += tn; c->text_tail = c->text_head; }
            else {
                uint32_t room = tud_cdc_n_write_available(itf), pos = c->text_tail % sizeof c->text;
                uint32_t n = tn < room ? tn : room;
                if (n > sizeof c->text - pos) n = (uint32_t)sizeof c->text - pos;
                if (n) { tud_cdc_n_write(itf, &c->text[pos], n); c->text_tail += n; c->to_usb += n; tud_cdc_n_write_flush(itf); }
            }
        }
        if (nodes_off) { chan_tx_drop(c); continue; }              /* nobody to talk to: drop, never drive */
        /* USB -> node: console bytes in TEXT frames (USB holds them back while the queue is full) */
        while (tud_cdc_n_available(itf)) {
            uint8_t buf[64];
            if (chan_tx_room(c) < PS_FR_ENCODED_MAX) break;
            uint32_t n = tud_cdc_n_read(itf, buf, sizeof buf);
            if (!n) break;
            if (i == 0) host_to_root(buf, n);
            chan_send(c, PS_FR_TEXT, buf, n);
            c->to_node += n;
        }
        chan_tx_kick(c);
    }
}

/* ---------------------------------------------------------------- SYNC */
static uint sync_slice;
static bool sync_on, sync_blocked;
static void sync_wrap_isr(void) { pwm_clear_irq(sync_slice); wrap_us = time_us_32(); sync_steps++; }

/* Something else toggling SYNC (a node still running Phase 1 firmware as root)? */
static bool sync_busy(void) {
    gpio_init(PIN_SYNC);
    gpio_set_dir(PIN_SYNC, GPIO_IN);
    gpio_disable_pulls(PIN_SYNC);
    uint64_t end = time_us_64() + 25000;
    bool prev = gpio_get(PIN_SYNC);
    unsigned rises = 0;
    while (time_us_64() < end) { bool v = gpio_get(PIN_SYNC); if (v && !prev) rises++; prev = v; }
    return rises >= 5;
}

static void sync_start(void) {
    if (sync_on) return;
    if (sync_busy()) { sync_blocked = true; return; }
    sync_blocked = false;
    gpio_set_function(PIN_SYNC, GPIO_FUNC_PWM);
    sync_slice = pwm_gpio_to_slice_num(PIN_SYNC);
    pwm_config c = pwm_get_default_config();
    pwm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / 1000000.0f);   /* 1 MHz count */
    pwm_config_set_wrap(&c, 999);
    pwm_init(sync_slice, &c, false);
    pwm_set_gpio_level(PIN_SYNC, 100);                                      /* 100 us high */
    pwm_clear_irq(sync_slice);
    pwm_set_irq0_enabled(sync_slice, true);
    irq_set_exclusive_handler(PWM_IRQ_WRAP_0, sync_wrap_isr);
    irq_set_enabled(PWM_IRQ_WRAP_0, true);
    pwm_set_enabled(sync_slice, true);
    sync_on = true;
}
static void sync_stop(void) {
    if (!sync_on) return;
    pwm_set_enabled(sync_slice, false);
    gpio_init(PIN_SYNC);
    gpio_set_dir(PIN_SYNC, GPIO_IN);
    sync_on = false;
}

/* ---------------------------------------------------------------- console (CDC 0) */
static void cprintf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void cprintf(const char *fmt, ...) {
    char buf[256];
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n > (int)sizeof buf - 1) n = (int)sizeof buf - 1;
#if PICOSPINN_CHAT
    if (chat_capturing()) { chat_on_ctrl_text(buf, (size_t)n); return; }     /* a command the chat ran */
#endif
    if (!tud_cdc_n_connected(0)) return;
    /* A host that holds the port open and does not read must not stop the controller: after
     * 2 ms with no room, the rest of the line is dropped. */
    uint64_t give_up = time_us_64() + 2000;
    int k = 0;
    cons_busy = true;
    while (k < n) {
        uint32_t w = tud_cdc_n_write(0, buf + k, (uint32_t)(n - k));
        k += (int)w;
        tud_cdc_n_write_flush(0);
        if (w) give_up = time_us_64() + 2000;
        else { if (time_us_64() > give_up) break; tud_task(); pump(); }
    }
    cons_busy = false;
    if (k) { cons_mid = buf[k - 1] != '\n'; cons_mid_us = time_us_32(); }
    if (k < n) cons_cut = cons_mid = true;
}

static char serial[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];

static void status(void) {
    cprintf("@ctrl serial %s sync %s steps %lu nodes %s fw %s exp %u\r\n", serial, sync_on ? "on" : sync_blocked ? "BLOCKED" : "off",
            (unsigned long)sync_steps, nodes_off ? "OFF" : "on", PICOSPINN_VERSION, (unsigned)PS_EXP_LEVEL);
    for (unsigned i = 0; i < NCH; i++)
        cprintf("@chan %s port %u %s to_usb %lu to_node %lu dropped %lu lost %lu unread %lu | frames %lu bad %lu other %lu | asked %lu psram %lu\r\n",
                ch[i].name, i + 1, tud_cdc_n_connected(i + 1) ? "open" : "closed", (unsigned long)ch[i].to_usb, (unsigned long)ch[i].to_node,
                (unsigned long)ch[i].dropped, (unsigned long)ch[i].lost, (unsigned long)ch[i].text_overflow, (unsigned long)ch[i].dfr.frames,
                (unsigned long)(ch[i].dfr.bad_crc + ch[i].dfr.bad_shape), (unsigned long)other_frames[i], (unsigned long)node_asked[i],
                (unsigned long)node_psram[i]);
}

/* ---------------------------------------------------------------- node power (Phase 2 carrier) */
/* The carrier's TPS2553 feeds the nodes; its EN is NODE_PWR_EN, pulled up to 3V by 10k, so the
 * nodes are on unless this pin pulls it low. Before switching off, every pin that reaches a node
 * (side-channel TX and RX, SWCLK, SWDIO) is floated, so nothing back-feeds an unpowered node
 * through its 100R resistor; the SYNC buffer floats by itself (its OE is NODE_PWR_EN). The
 * TPS2553's FAULT pin only lights the carrier's FAULT LED, so the firmware cannot see an
 * over-current directly: it reports which nodes have spoken since power-on instead. */
static uint32_t pwr_change_ms, pwr_heads[NCH];
/* The carrier's node switch is there (CMake PICOSPINN_NODE_POWER_SWITCH, ON by default). The pin cannot tell: a floating
 * RP2350 pad reads high even against its pull-down (erratum E9), so the breadboard tile looks like the carrier. */
#ifndef PICOSPINN_NODE_POWER_SWITCH
#define PICOSPINN_NODE_POWER_SWITCH 1
#endif
static const bool pwr_switch = PICOSPINN_NODE_POWER_SWITCH;
static uint32_t pwr_now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

static void power_init(void) {
    gpio_init(PIN_PWR_EN);                      /* input, no pull: the carrier's 10k holds EN high */
    gpio_set_dir(PIN_PWR_EN, GPIO_IN);
    gpio_disable_pulls(PIN_PWR_EN);             /* erratum E9: no pull-down */
    pwr_change_ms = pwr_now_ms();
}

static void float_node_pins(bool on) {
    for (unsigned i = 0; i < NCH; i++) {
        gpio_set_oeover(ch[i].tx, on ? GPIO_OVERRIDE_LOW : GPIO_OVERRIDE_NORMAL);
        gpio_set_inover(ch[i].rx, on ? GPIO_OVERRIDE_HIGH : GPIO_OVERRIDE_NORMAL);   /* receivers see an idle line */
        if (on) gpio_disable_pulls(ch[i].rx); else gpio_pull_up(ch[i].rx);
    }
    swd_float(on);
}

static void power_set(bool on) {
    if (on == !nodes_off) return;
    if (!on) {
        nodes_off = true;
        float_node_pins(true);
        gpio_put(PIN_PWR_EN, 0);
        gpio_set_dir(PIN_PWR_EN, GPIO_OUT);
    } else {
        gpio_set_dir(PIN_PWR_EN, GPIO_IN);      /* release: the pull-up turns the switch on (soft start ~1 ms) */
        busy_wait_ms(5);
        float_node_pins(false);
        nodes_off = false;
    }
    pwr_change_ms = pwr_now_ms();
    for (unsigned i = 0; i < NCH; i++) pwr_heads[i] = heads[i];
}

/* what the display's status screen shows of the tile (oled.h) */
void oled_tile(oled_tile_t *t) {
    t->sync_on = sync_on; t->nodes_off = nodes_off; t->host = tud_cdc_n_connected(0);
    for (unsigned i = 0; i < NCH && i < 4u; i++) t->heard[i] = heads[i] - pwr_heads[i];
}

/* keep USB and the channels moving while we wait */
static void wait_pumping(uint32_t ms) {
    uint32_t end = pwr_now_ms() + ms;
    while ((int32_t)(pwr_now_ms() - end) < 0) { tud_task(); pump(); }
}

static void power_status(void) {
    uint32_t age = pwr_now_ms() - pwr_change_ms;
    cprintf("@power %s for %lu ms (NODE_PWR_EN %s%s)\r\n", nodes_off ? "off" : "on", (unsigned long)age,
            gpio_get(PIN_PWR_EN) ? "high" : "low", pwr_switch ? "" : ", no switch: built for the breadboard tile");
    if (nodes_off) return;
    unsigned spoke = 0;
    for (unsigned i = 0; i < NCH; i++) {
        uint32_t n = heads[i] - pwr_heads[i];
        if (n) spoke++;
        cprintf("@power node %s %s (%lu bytes since power-on)\r\n", ch[i].name, n ? "answered" : "silent", (unsigned long)n);
    }
    if (spoke == 0 && age > 2500u)
        cprintf("@power no node has answered: is the FAULT LED lit (over-current; the switch retries) or OVP (input above 5.7 V)? "
                "With power from the controller's USB only, check NODES ON\r\n");
    else if (spoke < NCH && age > 2500u)
        cprintf("@power some nodes are silent: check they sit fully in their sockets and run picospinn_exp\r\n");
}

static void power_command(char *args) {
    while (*args == ' ') args++;
    /* Without the carrier's switch, pulling the pin low does nothing but float the pins the controller hears
     * the nodes on: they keep running, unheard. So say so, unless told to drive the pin anyway ("force":
     * a switch wired to GPIO8 by hand, with no pull-up for the test to see). */
    size_t al = strlen(args);
    bool force = al >= 6 && !strcmp(args + al - 6, " force");
    if (force) args[al - 6] = 0;
    if (!pwr_switch && !force && (!strcmp(args, "off") || !strncmp(args, "cycle", 5))) {
        cprintf("@err power: this firmware is built for a tile with no node power switch (the breadboard, built with "
                "-DPICOSPINN_NODE_POWER_SWITCH=OFF; the default build is for the Phase 2 carrier), so the nodes stay on. '!power %s force' drives "
                "GPIO8 anyway\r\n", args);
        return;
    }
    if (!strcmp(args, "off")) { power_set(false); power_status(); return; }
    if (!strcmp(args, "on"))  { power_set(true);  power_status(); return; }
    if (!strncmp(args, "cycle", 5) && (args[5] == ' ' || !args[5])) {
        uint32_t ms = args[5] ? (uint32_t)strtoul(args + 6, 0, 0) : 500u;
        if (ms < 50u) ms = 50u;
        if (ms > 10000u) ms = 10000u;
        power_set(false);
        cprintf("@power off for %lu ms\r\n", (unsigned long)ms);
        wait_pumping(ms);
        power_set(true);
        wait_pumping(3000);                     /* a node prints its banner about 1 s after reset */
        power_status();
        return;
    }
    if (!*args) { power_status(); return; }
    cprintf("@err power: off | on | cycle [MS], then 'force' to drive the pin with no switch seen\r\n");
}

/* node number from "0".."3" or "x,y" */
static int node_arg(const char *s) {
    if (!s) return -1;
    if (s[0] >= '0' && s[0] <= '1' && s[1] == ',' && s[2] >= '0' && s[2] <= '1' && !s[3]) return (s[0] - '0') + 2 * (s[2] - '0');
    if (s[0] >= '0' && s[0] <= '3' && !s[1]) return s[0] - '0';
    return -1;
}
static const char *const NODE_NAME[4] = { "(0,0)", "(1,0)", "(0,1)", "(1,1)" };

static void swd_scan_one(unsigned n) {
    uint32_t dpidr = 0, apidr = 0, chip = 0, dhcsr = 0;
    swd_err_t e = swd_connect(n, &dpidr);
    if (e != SWD_OK) { cprintf("@swd %s connect: %s\r\n", NODE_NAME[n], swd_err_str(e)); return; }
    swd_err_t e1 = swd_ap_read(n, SWD_CORE0_AP + 0xDFCu, &apidr);
    swd_err_t e2 = swd_mem_read(n, 0x40000000u, &chip);          /* SYSINFO CHIP_ID */
    swd_err_t e3 = swd_mem_read(n, 0xE000EDF0u, &dhcsr);         /* DHCSR */
    cprintf("@swd %s dpidr %08lx ap_idr %08lx%s chip_id %08lx%s dhcsr %08lx%s%s\r\n", NODE_NAME[n], (unsigned long)dpidr,
            (unsigned long)apidr, e1 ? " (err)" : "", (unsigned long)chip, e2 ? " (err)" : "", (unsigned long)dhcsr,
            e3 ? " (err)" : "", !e3 ? ((dhcsr & (1u << 17)) ? " halted" : " running") : "");
}

static void swd_command(char *args) {
    char *argv[6] = { 0 }; int argc = 0;
    for (char *t = strtok(args, " "); t && argc < 6; t = strtok(0, " ")) argv[argc++] = t;
    if (!argc) { cprintf("@err swd: scan | read N ADDR [COUNT] | write N ADDR VALUE | halt N | run N | reset N | ap N ADDR | dp N A | khz F\r\n"); return; }
    if (!strcmp(argv[0], "scan")) { for (unsigned n = 0; n < 4; n++) swd_scan_one(n); return; }
    if (!strcmp(argv[0], "flash") && argc == 2) {
        int only = !strcmp(argv[1], "all") ? -1 : node_arg(argv[1]);
        if (only < -1 || (only == -1 && strcmp(argv[1], "all"))) { cprintf("@err swd flash: N (0-3 or x,y) or all\r\n"); return; }
        uint8_t set = only < 0 ? 0xF : (uint8_t)(1u << only);
        uint8_t ok = swd_flash_set(set, cprintf);
        cprintf("@swd flash done: %u of %u ok\r\n", (unsigned)__builtin_popcount(ok), (unsigned)__builtin_popcount(set));
        return;
    }
    if (!strcmp(argv[0], "khz") && argc == 2) { swd_set_khz((uint32_t)strtoul(argv[1], 0, 0)); cprintf("@swd khz %lu\r\n", (unsigned long)swd_khz()); return; }
    int n = node_arg(argc > 1 ? argv[1] : 0);
    if (n < 0) { cprintf("@err swd: node must be 0-3 or x,y\r\n"); return; }
    uint32_t dpidr; swd_err_t e = swd_connect((unsigned)n, &dpidr);
    if (e != SWD_OK) { cprintf("@swd %s connect: %s\r\n", NODE_NAME[n], swd_err_str(e)); return; }
    uint32_t a = argc > 2 ? (uint32_t)strtoul(argv[2], 0, 16) : 0, v = 0;
    if (!strcmp(argv[0], "read") && argc >= 3) {
        unsigned cnt = argc > 3 ? (unsigned)strtoul(argv[3], 0, 0) : 1;
        if (cnt > 64) cnt = 64;
        for (unsigned i = 0; i < cnt; i++) {
            e = swd_mem_read((unsigned)n, a + 4 * i, &v);
            if (e) { cprintf("@swd %s read %08lx: %s\r\n", NODE_NAME[n], (unsigned long)(a + 4 * i), swd_err_str(e)); return; }
            cprintf("@swd %s %08lx: %08lx\r\n", NODE_NAME[n], (unsigned long)(a + 4 * i), (unsigned long)v);
        }
    } else if (!strcmp(argv[0], "write") && argc == 4) {
        v = (uint32_t)strtoul(argv[3], 0, 16);
        e = swd_mem_write((unsigned)n, a, v);
        cprintf("@swd %s write %08lx = %08lx: %s\r\n", NODE_NAME[n], (unsigned long)a, (unsigned long)v, swd_err_str(e));
    } else if (!strcmp(argv[0], "halt") || !strcmp(argv[0], "run")) {
        e = swd_mem_write((unsigned)n, 0xE000EDF0u, argv[0][0] == 'h' ? 0xA05F0003u : 0xA05F0001u);
        uint32_t d = 0; swd_mem_read((unsigned)n, 0xE000EDF0u, &d);
        cprintf("@swd %s %s: %s, dhcsr %08lx (%s)\r\n", NODE_NAME[n], argv[0], swd_err_str(e), (unsigned long)d,
                (d & (1u << 17)) ? "halted" : "running");
    } else if (!strcmp(argv[0], "reset")) {
        swd_reset_node((unsigned)n);                                 /* whole chip, through the watchdog */
        cprintf("@swd %s reset (watchdog)\r\n", NODE_NAME[n]);
    } else if (!strcmp(argv[0], "ap") && argc == 3) {
        e = swd_ap_read((unsigned)n, a, &v);
        cprintf("@swd %s ap %08lx = %08lx (%s)\r\n", NODE_NAME[n], (unsigned long)a, (unsigned long)v, swd_err_str(e));
    } else if (!strcmp(argv[0], "dp") && argc == 3) {
        e = swd_dp_read((unsigned)n, (uint8_t)a, &v);
        cprintf("@swd %s dp %lx = %08lx (%s)\r\n", NODE_NAME[n], (unsigned long)a, (unsigned long)v, swd_err_str(e));
    } else cprintf("@err swd: bad arguments\r\n");
}

/* img, the 256 KiB SWD image buffer (swd_flash.c), has one user at a time (docs/17, step 3a): a node
 * image for !swd flash, a standalone deployment being read or written (sa_scratch), or the blob an
 * experiment's world reads as it runs (env.c, up to PS_EXP_MAX_WORDS for a tile with PSRAM). Taking
 * it tells the user before; while a world runs, or a deployment's world is loaded and starting
 * (sa_world_held: not yet env_active), nothing else may have it. */
enum { IMG_NONE, IMG_FLASH, IMG_SA, IMG_ENV };
static uint8_t img_owner;
static uint32_t img_expect, img_want_crc, img_got;
static uint8_t *img_take(uint8_t who) {
    if (img_owner == IMG_ENV && who != IMG_ENV && (env_active() || sa_world_held())) return 0;
    if (img_owner != who) {
        if (img_owner == IMG_FLASH) { img_size = 0; img_expect = 0; }
        else if (img_owner == IMG_SA) sa_scratch_lost();
        else if (img_owner == IMG_ENV) env_blob_lost();
        img_owner = who;
    }
    return img;
}
uint32_t env_blob_cap(void) { return IMG_MAX / 4u; }
uint32_t *env_blob_take(void) { return (uint32_t *)img_take(IMG_ENV); }   /* (the world's own: never refused) */

/* !img: the host sends a flash image as hex lines; it stays in RAM for !swd flash */
static int hexval(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }
static void img_command(char *args) {
    char *cmd = strtok(args, " ");
    if (!cmd) { cprintf("@err img: begin SIZE CRC | d OFFSET HEX | end\r\n"); return; }
    if (!strcmp(cmd, "begin")) {
        char *a = strtok(0, " "), *b = strtok(0, " ");
        if (!a || !b) { cprintf("@err img begin SIZE CRC\r\n"); return; }
        img_expect = (uint32_t)strtoul(a, 0, 0); img_want_crc = (uint32_t)strtoul(b, 0, 16);
        if (img_expect == 0 || img_expect > IMG_MAX) { cprintf("@err img: size must be 1..%u\r\n", IMG_MAX); img_expect = 0; return; }
        uint32_t want = img_expect;
        if (!img_take(IMG_FLASH)) { cprintf("@err img: not while an experiment's world is running or starting (!stop)\r\n"); img_expect = 0; return; }
        img_expect = want;
        memset(img, 0xFF, IMG_MAX); img_size = 0; img_got = 0;
        cprintf("@img ready %lu\r\n", (unsigned long)img_expect);
    } else if (!strcmp(cmd, "d")) {
        char *a = strtok(0, " "), *h = strtok(0, " ");
        if (!a || !h || !img_expect || img_owner != IMG_FLASH) { cprintf("@err img d\r\n"); return; }
        uint32_t off = (uint32_t)strtoul(a, 0, 16), n = (uint32_t)strlen(h) / 2;
        if (off + n > img_expect) { cprintf("@err img d: past the end\r\n"); return; }
        for (uint32_t i = 0; i < n; i++) {
            int hi = hexval(h[2 * i]), lo = hexval(h[2 * i + 1]);
            if (hi < 0 || lo < 0) { cprintf("@err img d: bad hex\r\n"); return; }
            img[off + i] = (uint8_t)(hi << 4 | lo);
        }
        img_got += n;
    } else if (!strcmp(cmd, "end")) {
        uint32_t crc = img_crc32(img, img_expect);
        if (crc != img_want_crc) { cprintf("@err img: crc %08lx, expected %08lx (%lu bytes received)\r\n", (unsigned long)crc, (unsigned long)img_want_crc, (unsigned long)img_got); img_size = 0; return; }
        img_size = img_expect;
        cprintf("@img ok %lu bytes crc %08lx\r\n", (unsigned long)img_size, (unsigned long)crc);
    } else cprintf("@err img: begin | d | end\r\n");
}

/* keep USB and the node channels moving while SWD waits on a node */
void swd_idle(void) { tud_task(); pump(); }

/* ---------------------------------------------------------------- !link: bit rate and throughput (C8) */
static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static void wr32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

static uint32_t chan_set_baud(chan_t *c, unsigned i, uint32_t baud) {
    if (c->uart) chan_baud[i] = uart_set_baudrate(c->uart, baud);
    else {
        uint32_t clk = clock_get_hz(clk_sys);
        uint32_t d = (uint32_t)(((uint64_t)clk * 256u + 4u * baud) / (8u * (uint64_t)baud));   /* 1/256 steps */
        if (d < 256u) d = 256u;
        pio_sm_set_clkdiv_int_frac(pio, c->sm_tx, (uint16_t)(d >> 8), (uint8_t)d);
        pio_sm_set_clkdiv_int_frac(pio, c->sm_rx, (uint16_t)(d >> 8), (uint8_t)d);
        pio_sm_clkdiv_restart(pio, c->sm_tx);
        pio_sm_clkdiv_restart(pio, c->sm_rx);
        chan_baud[i] = (uint32_t)((uint64_t)clk * 256u / (8u * (uint64_t)d));
    }
    return chan_baud[i];
}

static void pump_for_us(uint32_t us) {
    uint64_t end = time_us_64() + us;
    while (time_us_64() < end) { tud_task(); pump(); }
}

/* everything queued for the nodes is on the wire */
static void chan_drain_all(void) {
    uint64_t give_up = time_us_64() + 500000;
    for (bool busy = true; busy && time_us_64() < give_up;) {
        tud_task(); pump();
        busy = false;
        for (unsigned i = 0; i < NCH; i++) if (ch[i].tx_tail != ch[i].tx_head) busy = true;
    }
    for (unsigned i = 0; i < NCH; i++) {
        if (ch[i].uart) uart_tx_wait_blocking(ch[i].uart);
        else while (!pio_sm_is_tx_fifo_empty(pio, ch[i].sm_tx)) tight_loop_contents();
    }
    busy_wait_us(50);                                     /* the last byte leaves the PIO shift register */
}

static volatile bool ack_seen[NCH];
static volatile uint32_t ack_actual[NCH];

static void link_baud(uint32_t baud) {
    uint32_t maxb = clock_get_hz(clk_peri) / 16u;
    if (baud < 9600u || baud > maxb) { cprintf("@err link baud: 9600..%lu\r\n", (unsigned long)maxb); return; }
    uint32_t old[NCH];
    for (unsigned i = 0; i < NCH; i++) old[i] = chan_baud[i];
    uint8_t f[5] = { PS_TEST_SET_BAUD }; wr32(f + 1, baud);
    for (unsigned i = 0; i < NCH; i++) while (!chan_send(&ch[i], PS_FR_TEST, f, sizeof f)) { tud_task(); pump(); }
    chan_drain_all();
    pump_for_us(100000);                                  /* the nodes finish what they were sending and switch */
    uint32_t got[NCH];
    for (unsigned i = 0; i < NCH; i++) { got[i] = chan_set_baud(&ch[i], i, baud); ack_seen[i] = false; }
    uint64_t switched = time_us_64();
    pump_for_us(20000);
    f[0] = PS_TEST_CONFIRM;
    for (unsigned i = 0; i < NCH; i++) chan_send(&ch[i], PS_FR_TEST, f, sizeof f);
    uint64_t end = time_us_64() + 500000;
    for (bool all = false; !all && time_us_64() < end;) {
        tud_task(); pump();
        all = true;
        for (unsigned i = 0; i < NCH; i++) if (!ack_seen[i]) all = false;
    }
    bool any_failed = false;
    for (unsigned i = 0; i < NCH; i++) {
        if (ack_seen[i]) cprintf("@link %s baud %lu ok | controller %lu node %lu\r\n", ch[i].name, (unsigned long)baud,
                                 (unsigned long)got[i], (unsigned long)ack_actual[i]);
        else { cprintf("@link %s baud %lu FAILED: no answer at the new rate; back to %lu\r\n", ch[i].name, (unsigned long)baud, (unsigned long)old[i]); any_failed = true; }
    }
    if (any_failed) {                                     /* the node reverts 1.5 s after it switched */
        while (time_us_64() < switched + 1700000) { tud_task(); pump(); }
        for (unsigned i = 0; i < NCH; i++) if (!ack_seen[i]) chan_set_baud(&ch[i], i, old[i]);
    }
    cprintf("@link baud done\r\n");
}

/* the throughput test */
static struct {
    bool on, ended;
    uint8_t mask; bool up, down;                          /* up: node -> controller */
    uint16_t size;
    uint64_t t0, t_end, t_give_up;
    uint32_t seq[NCH], tx_frames[NCH], tx_payload[NCH], tx_line[NCH];
    uint32_t rx_ok[NCH], rx_gaps[NCH], rx_pattern[NCH], rx_line[NCH], rx_expect[NCH];
    bool rx_started[NCH], have[NCH];
    uint32_t good0[NCH], bad0[NCH], lost0[NCH], ring0[NCH];
    uint32_t res[NCH][10];
} lt;

static void link_on_frame(unsigned i, const uint8_t *p, size_t n) {
    if (!n) return;
    if (p[0] == PS_TEST_ACK && n >= 9) { ack_actual[i] = rd32(p + 5); ack_seen[i] = true; return; }
    if (p[0] == PS_TEST_RESULT && n >= 41) { for (unsigned k = 0; k < 10; k++) lt.res[i][k] = rd32(p + 1 + 4 * k); lt.have[i] = true; return; }
    if (p[0] == PS_TEST_DATA && lt.on && n >= 5) {
        uint32_t s = rd32(p + 1);
        for (size_t j = 5; j < n; j++) if (p[j] != ps_test_pattern(s, (uint32_t)(j - 5))) { lt.rx_pattern[i]++; return; }
        if (lt.rx_started[i] && s > lt.rx_expect[i]) lt.rx_gaps[i] += s - lt.rx_expect[i];
        lt.rx_started[i] = true; lt.rx_expect[i] = s + 1;
        lt.rx_ok[i]++;
    }
}

static void link_test_start(char *args) {
    char *a[4] = { 0 }; int k = 0;
    for (char *t = strtok(args, " "); t && k < 4; t = strtok(0, " ")) a[k++] = t;
    if (!k || lt.on) { cprintf("@err link test SECONDS [SIZE [MASK [both|up|down]]]%s\r\n", lt.on ? " (one is running)" : ""); return; }
    float secs = strtof(a[0], 0);
    if (secs <= 0 || secs > 600) { cprintf("@err link test: 0 < SECONDS <= 600\r\n"); return; }
    memset(&lt, 0, sizeof lt);
    lt.size = (uint16_t)(k > 1 ? strtoul(a[1], 0, 0) : 200);
    if (lt.size < 5) lt.size = 5;
    if (lt.size > PS_FR_MAX) lt.size = PS_FR_MAX;
    lt.mask = (uint8_t)(k > 2 ? strtoul(a[2], 0, 0) & 0xF : 0xF);
    const char *dir = k > 3 ? a[3] : "both";
    lt.up = strcmp(dir, "down") != 0; lt.down = strcmp(dir, "up") != 0;
    uint32_t ms = (uint32_t)(secs * 1000.0f);
    uint8_t f[8] = { PS_TEST_START };
    wr32(f + 1, ms); f[5] = (uint8_t)lt.size; f[6] = (uint8_t)(lt.size >> 8); f[7] = lt.up;
    for (unsigned i = 0; i < NCH; i++) {
        if (!(lt.mask & (1u << i))) continue;
        lt.good0[i] = ch[i].dfr.frames; lt.bad0[i] = ch[i].dfr.bad_crc + ch[i].dfr.bad_shape; lt.lost0[i] = ch[i].lost; lt.ring0[i] = ch[i].tail;
        while (!chan_send(&ch[i], PS_FR_TEST, f, sizeof f)) { tud_task(); pump(); }
    }
    lt.t0 = time_us_64(); lt.t_end = lt.t0 + 1000ull * ms; lt.t_give_up = lt.t_end + 3000000;
    lt.on = true;
    cprintf("@link test running %lu ms, payload %u, nodes 0x%x, %s\r\n", (unsigned long)ms, lt.size, lt.mask, dir);
}

static void link_report(void) {
    double secs = (double)(lt.t_end - lt.t0) / 1e6;
    for (unsigned i = 0; i < NCH; i++) {
        if (!(lt.mask & (1u << i))) continue;
        uint32_t *r = lt.res[i];
        double b = (double)chan_baud[i];
        double down_util = lt.down ? 100.0 * 10.0 * lt.tx_line[i] / (b * secs) : 0.0;
        double up_secs = lt.have[i] && r[9] ? r[9] / 1e6 : secs;
        double up_util = lt.have[i] && lt.up ? 100.0 * 10.0 * r[2] / (b * up_secs) : 0.0;
        uint32_t bad = ch[i].dfr.bad_crc + ch[i].dfr.bad_shape - lt.bad0[i], lost = ch[i].lost - lt.lost0[i];
        cprintf("@link down %s baud %lu secs %.2f size %u frames %lu mbps %.3f util %.1f rx_ok %lu gaps %lu pattern %lu bad %lu overruns %lu%s\r\n",
                ch[i].name, (unsigned long)chan_baud[i], secs, lt.size,
                (unsigned long)lt.tx_frames[i], lt.down ? 8.0 * lt.tx_payload[i] / secs / 1e6 : 0.0, down_util,
                (unsigned long)r[3], (unsigned long)r[4], (unsigned long)r[5], (unsigned long)r[7], (unsigned long)r[8],
                lt.have[i] ? "" : " NO_RESULT");
        cprintf("@link up %s baud %lu secs %.2f size %u frames %lu mbps %.3f util %.1f rx_ok %lu gaps %lu pattern %lu bad %lu lost %lu%s\r\n",
                ch[i].name, (unsigned long)chan_baud[i], up_secs, lt.size,
                (unsigned long)r[0], lt.up && lt.have[i] ? 8.0 * r[1] / up_secs / 1e6 : 0.0, up_util,
                (unsigned long)lt.rx_ok[i], (unsigned long)lt.rx_gaps[i], (unsigned long)lt.rx_pattern[i], (unsigned long)bad, (unsigned long)lost,
                lt.have[i] ? "" : " NO_RESULT");
    }
    cprintf("@link test done\r\n");
}

/* main loop: keep each link's queue full of DATA frames, then collect the nodes' results */
static void link_task(void) {
    if (!lt.on) return;
    uint64_t now = time_us_64();
    if (now < lt.t_end) {
        if (!lt.down) return;
        uint8_t f[PS_FR_MAX];
        for (unsigned i = 0; i < NCH; i++) {
            if (!(lt.mask & (1u << i))) continue;
            for (;;) {
                f[0] = PS_TEST_DATA; wr32(f + 1, lt.seq[i]);
                for (uint32_t j = 0; j + 5u < lt.size; j++) f[5 + j] = ps_test_pattern(lt.seq[i], j);
                size_t m = chan_send(&ch[i], PS_FR_TEST, f, lt.size);
                if (!m) break;
                lt.tx_line[i] += (uint32_t)m; lt.tx_frames[i]++; lt.tx_payload[i] += lt.size; lt.seq[i]++;
            }
        }
        return;
    }
    bool all = true;
    for (unsigned i = 0; i < NCH; i++) if ((lt.mask & (1u << i)) && !lt.have[i]) all = false;
    if (all || now >= lt.t_give_up) { link_report(); lt.on = false; }
}

static void link_command(char *args) {
    while (*args == ' ') args++;
    if (!strncmp(args, "baud ", 5)) { link_baud((uint32_t)strtoul(args + 5, 0, 0)); return; }
    if (!strncmp(args, "test ", 5)) { link_test_start(args + 5); return; }
    if (!*args) {
        for (unsigned i = 0; i < NCH; i++) cprintf("@link %s baud %lu\r\n", ch[i].name, (unsigned long)chan_baud[i]);
        return;
    }
    cprintf("@err link: baud B | test SECONDS [SIZE [MASK [both|up|down]]]\r\n");
}

/* ---------------------------------------------------------------- standalone runs: what standalone.c needs */
/* The deployment and the log live in the last 512 KiB of the flash, far above the firmware. */
#define SA_BASE (PICO_FLASH_SIZE_BYTES - 512u * 1024u)
_Static_assert(SA_REGION_BYTES <= 512u * 1024u, "the standalone region fits its place");

bool sa_send_root(const char *line) { return !nodes_off && chan_send(&ch[0], PS_FR_TEXT, (const uint8_t *)line, strlen(line)) > 0; }
void sa_flash_read(uint32_t off, void *buf, uint32_t n) { memcpy(buf, (const void *)(XIP_BASE + SA_BASE + off), n); }
/* Writing flash: nothing may read it meanwhile. With core 1 running the chat's model (which reads its weights
 * from flash), core 1 is locked out first (flash_safe_execute); otherwise interrupts off is enough. */
static bool core1_on;
typedef struct { uint32_t off, n; const void *p; bool erase; } flash_job_t;
static void flash_cb(void *a) {
    const flash_job_t *j = a;
    if (j->erase) flash_range_erase(j->off, j->n); else flash_range_program(j->off, j->p, j->n);
}
static void flash_do(flash_job_t *j) {
    if (core1_on) {
        while (flash_safe_execute(flash_cb, j, 1000) != PICO_OK) { tud_task(); pump(); }   /* never write while core 1 reads */
        return;
    }
    uint32_t irq = save_and_disable_interrupts();
    flash_cb(j);
    restore_interrupts(irq);
}
void sa_flash_erase(uint32_t off, uint32_t n) {
    /* a sector at a time (about 45 ms each): USB and the channels get a turn between */
    for (uint32_t k = 0; k < n; k += FLASH_SECTOR_SIZE) {
        flash_job_t j = { SA_BASE + off + k, FLASH_SECTOR_SIZE, 0, true };
        flash_do(&j);
        tud_task(); pump();
    }
}
void sa_flash_program(uint32_t off, const void *p, uint32_t n) {
    flash_job_t j = { SA_BASE + off, n, p, false };
    flash_do(&j);
}

#if PICOSPINN_CHAT_MODEL
/* ---------------------------------------------------------------- the chat's model, on core 1 */
#define MODEL_OFF (4u * 1024u * 1024u)                  /* far above the firmware, below the standalone region */
#define MODEL_MAX (PICO_FLASH_SIZE_BYTES - 512u * 1024u - MODEL_OFF)
_Static_assert(MODEL_OFF + 2u * 1024u * 1024u <= PICO_FLASH_SIZE_BYTES - 512u * 1024u, "room for a 2 MiB model");
static chat_model_t model;
static chat_model_ws_t model_ws;                        /* CM_MAXT tokens (16 here: see CMakeLists.txt) */
static bool model_ok;
static cm_err_t model_err = CM_ERR_MAGIC;
static chat_lex_t job_lx;
static chat_model_out_t job_out, console_out;
static volatile uint32_t job_state;                     /* 0 idle, 1 asked, 2 answered (core 1 to core 0) */
static volatile uint32_t job_us;
static uint8_t job_owner;                               /* 1 the chat port, 2 the console's !chat parse */
static bool console_done;
static uint32_t model_runs, model_us_sum, model_us_max, model_us_last;

static void core1_main(void) {
    flash_safe_execute_core_init();                     /* core 0 can hold us still while it writes flash */
    for (;;) {
        while (job_state != 1u) __wfe();
        __dmb();
        uint32_t t0 = time_us_32();
        chat_model_run(&model, &job_lx, &model_ws, &job_out);
        job_us = time_us_32() - t0;
        __dmb();
        job_state = 2u;
        __sev();
    }
}

static bool job_start(const chat_lex_t *lx, uint8_t owner) {
    if (!model_ok || job_state != 0u) return false;
    job_lx = *lx; job_owner = owner;
    __dmb();
    job_state = 1u;
    __sev();
    return true;
}
bool chat_model_start(const chat_lex_t *lx) { return job_start(lx, 1); }

static void model_task(void) {
    if (job_state != 2u) return;
    __dmb();
    chat_model_out_t o = job_out;
    uint8_t owner = job_owner;
    uint32_t us = job_us;
    model_runs++; model_us_sum += us; model_us_last = us;
    if (us > model_us_max) model_us_max = us;
    job_state = 0u;
    if (owner == 1) chat_model_answer(&o);
    else { console_out = o; console_done = true; }
}

static void model_init(void) {
    char note[96];
    /* read through the uncached alias: streaming 0.5 MB of weights must not evict core 0's code from the cache */
    model_err = chat_model_open(&model, (const void *)(XIP_NOCACHE_NOALLOC_BASE + MODEL_OFF), MODEL_MAX, chat_registry_hash());
    if (model_err == CM_OK) {
        model_ok = true;
        model.int8 = true;                              /* integer products: same scores, faster (tools/chat/model/README.md) */
        snprintf(note, sizeof note, "language model: %u words, %u classes, up to %u words a request", (unsigned)model.h.nwords,
                 (unsigned)model.h.nclasses, (unsigned)CM_MAXT);
        multicore_launch_core1(core1_main);
        core1_on = true;
    } else snprintf(note, sizeof note, "no language model (%s): phrase matching", chat_model_err_str(model_err));
    chat_model_available(model_ok, model.h.t_change, model.h.danger_alone, note);
}

#elif PICOSPINN_CHAT
/* built without the model: the chat matches phrases */
bool chat_model_start(const chat_lex_t *lx) { (void)lx; return false; }
static void model_task(void) {}
static void model_init(void) { chat_model_available(false, 1.0f, 1.0f, "phrase matching (this firmware was built without the language model)"); }
#endif

#if PICOSPINN_CHAT
static void chat_console(char *args) {
    while (*args == ' ') args++;
#if !PICOSPINN_CHAT_MODEL
    if (!*args) { cprintf("@chat model none built without it (PICOSPINN_CHAT_MODEL=OFF) registry %08lx\r\n", (unsigned long)chat_registry_hash()); return; }
    if (strncmp(args, "parse ", 6)) { cprintf("@err chat: (status) | parse TEXT\r\n"); return; }
    const float t_change = 1.0f, danger_alone = 1.0f;
#else
    if (!*args) {
        cprintf("@chat model %s%s%s registry %08lx maxt %u math %s runs %lu avg_us %lu max_us %lu last_us %lu\r\n", model_ok ? "ok" : "none",
                model_ok ? "" : " ", model_ok ? "" : chat_model_err_str(model_err), (unsigned long)chat_registry_hash(), (unsigned)CM_MAXT,
                !model_ok ? "-" : model.int8 ? "int8" : "float", (unsigned long)model_runs, (unsigned long)(model_runs ? model_us_sum / model_runs : 0), (unsigned long)model_us_max,
                (unsigned long)model_us_last);
        return;
    }
    if (!strncmp(args, "flashtest", 9)) {
        /* core 0 erases and programs a scratch sector while core 1 runs the model on a long request, again and
         * again: the sector must read back right, and every answer must equal the first */
        enum { SCRATCH = 7u * 1024u * 1024u };
        _Static_assert(SCRATCH >= MODEL_OFF + 2u * 1024u * 1024u && SCRATCH + FLASH_SECTOR_SIZE <= SA_BASE, "scratch: unused flash");
        unsigned n = (unsigned)strtoul(args + 9, 0, 0);
        if (!n) n = 20;
        if (!model_ok) { cprintf("@err chat flashtest: no model\r\n"); return; }
        chat_lex_t lx;
        chat_lex("is the standalone experiment currently running and what are the boards reporting to the root right now", &lx);
        static uint8_t page[FLASH_PAGE_SIZE];
        chat_model_out_t first; bool have_first = false;
        unsigned bad_data = 0, bad_answer = 0, overlapped = 0;
        for (unsigned i = 0; i < n; i++) {
            console_done = false;
            while (!job_start(&lx, 2)) { tud_task(); pump(); model_task(); }
            for (unsigned k = 0; k < FLASH_PAGE_SIZE; k++) page[k] = (uint8_t)(i * 31u + k);
            flash_job_t e = { SCRATCH, FLASH_SECTOR_SIZE, 0, true }, w = { SCRATCH, FLASH_PAGE_SIZE, page, false };
            flash_do(&e);
            flash_do(&w);
            if (job_state == 1u) overlapped++;                  /* the model was still running when the writes ended */
            if (memcmp((const void *)(XIP_NOCACHE_NOALLOC_BASE + SCRATCH), page, FLASH_PAGE_SIZE)) bad_data++;
            uint64_t give_up = time_us_64() + 3000000;
            while (!console_done && time_us_64() < give_up) { tud_task(); pump(); model_task(); }
            if (!console_done) { bad_answer++; continue; }
            if (!have_first) { first = console_out; have_first = true; }
            else if (first.cls != console_out.cls || first.p != console_out.p || memcmp(first.tags, console_out.tags, sizeof first.tags)) bad_answer++;
        }
        flash_job_t e = { SCRATCH, FLASH_SECTOR_SIZE, 0, true };
        flash_do(&e);                                           /* leave it erased */
        cprintf("@chat flashtest %u rounds: wrote flash while the model ran in %u, bad reads %u, changed answers %u\r\n", n, overlapped,
                bad_data, bad_answer);
        return;
    }
    if (!strncmp(args, "math ", 5)) {                   /* the matrix products: int8 (SMLAD) or float, for comparing */
        if (job_state != 0u) { cprintf("@err chat: the model is busy\r\n"); return; }
        if (!strcmp(args + 5, "int8")) model.int8 = true;
        else if (!strcmp(args + 5, "float")) model.int8 = false;
        else { cprintf("@err chat math: int8 | float\r\n"); return; }
        model_runs = model_us_sum = model_us_max = 0;
        cprintf("@chat math %s\r\n", model.int8 ? "int8" : "float");
        return;
    }
    if (strncmp(args, "parse ", 6)) { cprintf("@err chat: (status) | parse TEXT | flashtest N | math int8|float\r\n"); return; }
    const float t_change = model.h.t_change, danger_alone = model.h.danger_alone;
#endif
    const char *text = args + 6;
    chat_lex_t lx; chat_lex(text, &lx);
    const struct chat_model_out *o = 0;
    uint32_t us = 0;
#if PICOSPINN_CHAT_MODEL
    if (model_ok) {
        console_done = false;
        uint64_t give_up = time_us_64() + 3000000;
        while (!job_start(&lx, 2)) { if (time_us_64() > give_up) { cprintf("@err chat: the model is busy\r\n"); return; } tud_task(); pump(); model_task(); }
        while (!console_done) { if (time_us_64() > give_up) { cprintf("@err chat: the model did not answer\r\n"); return; } tud_task(); pump(); model_task(); }
        o = &console_out; us = model_us_last;
    }
#endif
    chat_call_t c; const char *via;
    chat_decide(text, &lx, o, t_change, danger_alone, &c, &via);
    char miss[64]; size_t k = 0;
    for (const char *s = c.missing[0] ? c.missing : "-"; *s && k < sizeof miss - 1; s++) miss[k++] = *s == ' ' ? '_' : *s;
    miss[k] = 0;
    char argv[100]; size_t an = 0; argv[0] = 0;
    for (int i = 0; i < c.nargs && an < sizeof argv - 30; i++) an += (size_t)snprintf(argv + an, sizeof argv - an, "%s%s", i ? "," : "", c.arg[i][0] ? c.arg[i] : "_");
    char choices[100]; size_t cn = 0; choices[0] = 0;
    for (int i = 0; i < c.nchoices && cn < sizeof choices - 20; i++)
        cn += (size_t)snprintf(choices + cn, sizeof choices - cn, "%s%s", i ? "," : "", c.choices[i] >= 0 ? chat_tools[c.choices[i]].name : "none");
    cprintf("@chat parse via %s tool %s p %.6f us %lu nodes %u missing %s choices %s args %s\r\n", via[5] == ',' ? "model_unsure" : via,
            c.tool >= 0 ? chat_tools[c.tool].name : c.tool == -2 ? "ambiguous" : "none", o ? (double)o->p : 0.0, (unsigned long)us,
            c.nodes, miss, cn ? choices : "-", an ? argv : "-");
}
#endif
static bool hold_at_boot;
bool sa_hold_jumper(void) { return hold_at_boot; }
uint8_t *sa_scratch(uint32_t *cap) { uint8_t *p = img_take(IMG_SA); *cap = p ? IMG_MAX : 0; return p; }   /* a firmware image is sent again */
uint32_t sa_crc32(const uint8_t *p, uint32_t n) { return env_crc32(p, n); }

/* a line (ending in '\n') for node k's console; false if the node cannot take it now */
static bool node_line(unsigned k, const char *text, size_t n) {
    if (nodes_off || k >= NCH) return false;
    if (k == 0) host_to_root((const uint8_t *)text, (uint32_t)n);
    chan_t *c = &ch[k];
    for (size_t at = 0; at < n;) {
        size_t m = n - at < 64u ? n - at : 64u;
        uint64_t give_up = time_us_64() + 20000;
        while (chan_tx_room(c) < PS_FR_ENCODED_MAX) {
            if (time_us_64() > give_up) return false;
            tud_task(); pump();
        }
        chan_send(c, PS_FR_TEXT, (const uint8_t *)text + at, m);
        c->to_node += (uint32_t)m; at += m;
    }
    return true;
}

/* ---------------------------------------------------------------- chat (CDC 5): what chat.c needs */
static void command(char *line);
#if PICOSPINN_CHAT
void chat_run_ctrl(char *line) { command(line); }
bool chat_send_node(unsigned node, const char *line) {
    if (node == 0 && !strncmp(line, "!start", 6) && (line[6] == ' ' || !line[6])) {
        chat_start_pending = true; chat_start_ms = to_ms_since_boot(get_absolute_time());
    }
    char b[200];
    int n = snprintf(b, sizeof b, "%s\n", line);
    return n > 0 && n < (int)sizeof b && node_line(node, b, (size_t)n);
}
void chat_out(const char *s, size_t n) {
    if (!tud_cdc_n_connected(CHAT_ITF)) return;
    uint64_t give_up = time_us_64() + 2000;            /* never stuck on a host that does not read */
    while (n) {
        uint32_t w = tud_cdc_n_write(CHAT_ITF, s, (uint32_t)n);
        tud_cdc_n_write_flush(CHAT_ITF);
        s += w; n -= w;
        if (w) give_up = time_us_64() + 2000;
        else { if (time_us_64() > give_up) return; tud_task(); pump(); }
    }
}
static void chat_start_reply(const uint8_t *p, size_t n) {
    static char l[48]; static size_t ln;
    if (to_ms_since_boot(get_absolute_time()) - chat_start_ms > 3000u) { chat_start_pending = false; ln = 0; return; }
    for (size_t k = 0; k < n; k++) {
        char c = (char)p[k];
        if (c == '\r') continue;
        if (c != '\n') { if (ln < sizeof l - 1) l[ln++] = c; continue; }
        l[ln] = 0; ln = 0;
        if (!strncmp(l, "@err", 4)) { chat_start_pending = false; return; }
        unsigned session; unsigned long S;
        if (sscanf(l, "@start %u %lu", &session, &S) != 2) continue;
        chat_start_pending = false;
        char m[200]; int mn;
        uint32_t id = env_world_id();
        if (!id) return;                                            /* no world held: nothing to start */
        if (!root_exp_known || root_exp_id != id)
            mn = snprintf(m, sizeof m, "  (the controller's environment belongs to another experiment (id %lu, the root has %lu): not started)\r\n",
                          (unsigned long)id, (unsigned long)root_exp_id);
        else if (env_start((uint32_t)S, 0xFFFFFFF0u))
            mn = snprintf(m, sizeof m, "  The environment starts with the nodes, at global step %lu.\r\n", S);
        else mn = snprintf(m, sizeof m, "  (could not start the environment: the global step is not known yet)\r\n");
        if (mn > 0) chat_out(m, (size_t)mn < sizeof m ? (size_t)mn : sizeof m - 1);
        return;
    }
}

static void chat_port(void) {
    static bool open, greeted;
    static uint32_t opened_ms;
    uint32_t ms = to_ms_since_boot(get_absolute_time());
    if (tud_cdc_n_connected(CHAT_ITF)) {
        if (!open) { open = true; greeted = false; opened_ms = ms; }
        /* a greeting sent the moment DTR rises is lost on macOS: the host is not reading yet */
        if (!greeted && ms - opened_ms >= 200u) { greeted = true; chat_connected(); }
        uint8_t b[64];
        while (tud_cdc_n_available(CHAT_ITF)) {
            uint32_t n = tud_cdc_n_read(CHAT_ITF, b, sizeof b);
            if (!n) break;
            chat_input(b, n);
        }
    } else open = false;
    chat_task(to_ms_since_boot(get_absolute_time()));
}
#else
/* built without the chat: the port stays (the other ports and CMSIS-DAP keep their numbers) and says so */
static void chat_port(void) {
    static bool open, greeted;
    static uint32_t opened_ms;
    uint32_t ms = to_ms_since_boot(get_absolute_time());
    if (!tud_cdc_n_connected(CHAT_ITF)) { open = false; return; }
    if (!open) { open = true; greeted = false; opened_ms = ms; }
    if (!greeted && ms - opened_ms >= 200u) {
        static const char msg[] = "\r\nThis controller firmware was built without the chat (PICOSPINN_CHAT=OFF). "
                                  "Use the console port.\r\n";
        greeted = true;
        tud_cdc_n_write(CHAT_ITF, msg, sizeof msg - 1); tud_cdc_n_write_flush(CHAT_ITF);
    }
    uint8_t b[64];
    while (tud_cdc_n_available(CHAT_ITF) && tud_cdc_n_read(CHAT_ITF, b, sizeof b)) {}
}
#endif

static void to_node(char *args);
static void command(char *line) {
    if (!strcmp(line, "!ctrl") || !strcmp(line, "?")) status();
    else if (!strcmp(line, "!sync on")) { sync_start(); status(); }
    else if (!strcmp(line, "!sync off")) { sync_stop(); status(); }
    else if (!strncmp(line, "!power", 6) && (line[6] == ' ' || !line[6])) power_command(line + 6);
    else if (nodes_off && (!strncmp(line, "!swd", 4) || !strncmp(line, "!link", 5) || !strncmp(line, "!env start", 10)))
        cprintf("@err the nodes are powered off (!power on)\r\n");
    else if (!strncmp(line, "!sa", 3) && (line[3] == ' ' || !line[3])) sa_command(line + 3, cprintf);
    else if (!strncmp(line, "!oled", 5) && (line[5] == ' ' || !line[5])) oled_command(line + 5, cprintf);
    else if (!strncmp(line, "!swd", 4) && (line[4] == ' ' || !line[4])) {
        if (!strncmp(line, "!swd flash", 10)) sa_host_took_over();       /* the nodes are about to restart */
        swd_command(line + 4);
    }
    else if (!strncmp(line, "!img ", 5)) img_command(line + 5);
    else if (!strncmp(line, "!exp ", 5)) { sa_host_took_over(); env_exp_command(line + 5, cprintf); }
    else if (!strncmp(line, "!env start ", 11)) { sa_host_took_over(); env_start_command(line + 11, cprintf); }
    else if (!strcmp(line, "!env stop")) env_stop(cprintf);
    else if (!strcmp(line, "!env")) env_status(cprintf);
    else if (!strcmp(line, "!nib link")) nib_link_status();
    else if (!strncmp(line, "!nib ", 5)) env_nib_command(line + 5, cprintf);
    else if (!strncmp(line, "!inj ", 5)) { if (strncmp(line, "!inj stop", 9)) sa_host_took_over(); env_inj_command(line + 5, cprintf); }
    else if (!strncmp(line, "!link", 5) && (line[5] == ' ' || !line[5])) link_command(line + 5);
    else if (!strncmp(line, "!dap", 4) && (line[4] == ' ' || !line[4])) {
        char *a = line + 4; while (*a == ' ') a++;
        if (*a) { int k = node_arg(a); if (k < 0) { cprintf("@err dap: node 0-3 or x,y\r\n"); return; } dap_select((unsigned)k); }
        uint32_t p, t; dap_stats(&p, &t);
        cprintf("@dap node %s | packets %lu transfers %lu\r\n", dap_node_name(), (unsigned long)p, (unsigned long)t);
    }
    else if (!strncmp(line, "!to ", 4)) to_node(line + 4);
    else if (!strncmp(line, "!mux", 4) && (line[4] == ' ' || !line[4])) {
        if (line[4]) mux_on = line[5] == '1';
        cprintf("@mux %d\r\n", mux_on);
    }
#if PICOSPINN_CHAT
    else if (!strncmp(line, "!chat", 5) && (line[5] == ' ' || !line[5])) chat_console(line + 5);
#else
    else if (!strncmp(line, "!chat", 5) && (line[5] == ' ' || !line[5])) cprintf("@err chat: built without the chat (PICOSPINN_CHAT=OFF)\r\n");
#endif
    else if (!strncmp(line, "!info", 5)) cprintf("@err this is the tile controller; the nodes are on ports 1-4\r\n");
    else if (line[0]) cprintf("@err unknown command (try !ctrl, !sync on, !sync off, !power, !swd, !dap, !sa)\r\n");
}

/* "!to N text": a line for node N's console, as if typed on its own port */
static void to_node(char *args) {
    int k = args[0] - '0';
    if (k < 0 || k >= (int)NCH || (args[1] != ' ' && args[1])) { cprintf("@err to: N (0-3) and a line for that node\r\n"); return; }
    if (nodes_off) { cprintf("@err the nodes are powered off (!power on)\r\n"); return; }
    char *text = args[1] ? args + 2 : args + 1;
    size_t n = strlen(text);
    text[n++] = '\n';                                   /* over the line's own terminator: the line is used up here */
    if (!node_line((unsigned)k, text, n)) cprintf("@err to: node %d is not taking its input\r\n", k);
}

static void console(void) {
    static char line[700 + 1]; static unsigned n;        /* (to_node puts a newline where the terminator is) */
    while (tud_cdc_n_available(0)) {
        char c;
        if (tud_cdc_n_read(0, &c, 1) != 1) break;
        if (c == '\r' || c == '\n') { line[n] = 0; command(line); n = 0; }
        else if (n < sizeof line - 2) line[n++] = c;
    }
}

/* 1200 baud on the controller's own port: reboot to the USB bootloader (flash_all) */
void tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const *coding) {
    if (itf == 0 && coding->bit_rate == 1200) reset_usb_boot(0, 0);
}

int main(void) {
    pico_get_unique_board_id_string(serial, sizeof serial);
    uint off_tx = pio_add_program(pio, &ps_uart_tx_program);
    uint off_rx = pio_add_program(pio, &ps_uart_rx_program);
    for (unsigned i = 0; i < NCH; i++) chan_init(&ch[i], i, off_tx, off_rx);
    irq_set_exclusive_handler(DMA_IRQ_0, chan_tx_irq);  /* (the channels' transmit: each stretch starts the next) */
    irq_set_enabled(DMA_IRQ_0, true);
    swd_init();
    power_init();
    gpio_init(PIN_HOLD); gpio_set_dir(PIN_HOLD, GPIO_IN); gpio_pull_up(PIN_HOLD);
    tusb_init();
    sync_start();
    busy_wait_ms(2);                                    /* the pull-up settles */
    hold_at_boot = !gpio_get(PIN_HOLD);
    nib_link_init();                                    /* (after the jumper is read: A0 is the NIB's line in from here on) */
    sa_init(to_ms_since_boot(get_absolute_time()));
#if PICOSPINN_CHAT
    chat_init();
    model_init();
#endif
    ws2812_program_init(pio1, 0, pio_add_program(pio1, &ws2812_program), PIN_LIGHT, 800000.0f);
    uint32_t light = 0xFFFFFFFFu, light_at = 0;
    oled_init();                                        /* the display, if there is one (docs/21) */

    uint64_t next_retry = time_us_64() + 200000;
    bool greeted = false;
    for (;;) {
        tud_task();
        pump();
        console();
#if PICOSPINN_CHAT
        model_task();
#endif
        chat_port();
        dap_task();
        link_task();
        sa_task(to_ms_since_boot(get_absolute_time()), cprintf);
        { uint32_t ms = to_ms_since_boot(get_absolute_time()), c = sa_light(ms);     /* the pixel keeps what it was last sent */
          if (c != light && ms - light_at >= 20u) {
              light = c; light_at = ms;
              pio_sm_put(pio1, 0, ((c & 0xFF00u) << 8 | (c & 0xFF0000u) >> 8 | (c & 0xFFu)) << 8);     /* green, red, blue */
          } }
        { static uint32_t seen_step; uint32_t st = sync_steps;     /* every step, even if the loop was held up */
          for (unsigned k = 0; seen_step != st && k < 8u; k++) { seen_step++; env_step(seen_step, cprintf); }
          seen_step = st; }
        oled_task();                                     /* after the step, so a step never waits behind a frame */
        if (tud_cdc_n_connected(0)) {
            if (!greeted) { greeted = true; cprintf("\r\nPicoSpinn tile controller | serial %s | commands: !ctrl, !sync on|off, !power, !swd, !dap%s\r\n", serial,
                                            PICOSPINN_CHAT ? " | plain words: the chat port" : ""); status(); }
        } else { greeted = false; mux_on = false; }     /* the port was closed: the nodes' own ports work as before */
        if (!sync_on && sync_blocked && time_us_64() >= next_retry) {     /* retry: a root still driving SYNC may have been reset */
            next_retry = time_us_64() + 200000;
            sync_start();
        }
    }
}
