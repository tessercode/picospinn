/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/*
 * PicoSpinn bring-up firmware (Phase 1, milestone M1).
 *
 * - USB serial console (and UART0 on TX/RX for the debug probe)
 * - prints board ID, the USB serial number and the link pin map
 * - red LED heartbeat on D13, NeoPixel colour cycle
 * - core 1 runs a router self-test loop on the portable core
 *
 * Arrival-day use: flash each Feather, read its serial number from the
 * console (or `picotool info`), and label the board with its torus slot.
 */
#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/unique_id.h"
#include "hardware/pio.h"
#include "ws2812.pio.h"

#include "picospinn/packet.h"
#include "picospinn/keys.h"
#include "picospinn/router.h"
#include PICOSPINN_BOARD_HEADER

static const char *PORT_NAME[] = { "N", "S", "E", "W" };

static ps_router_t router;            /* static: ~12 kB, too big for a stack */

static void neopixel_put(PIO pio, uint sm, uint8_t r, uint8_t g, uint8_t b) {
    uint32_t grb = ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;
    pio_sm_put_blocking(pio, sm, grb << 8u);
}

/* Core 1: exercise the router on target and report cycles per lookup.
 * This is the first real number for docs/02 §5.4. */
static void core1_router_selftest(void) {
    ps_rt_init(&router);
    for (uint16_t i = 0; i < 1000 && i < PS_RT_MAX_ENTRIES; i++)   /* (1000 when these figures were taken: a node holds 512 now) */
        ps_rt_add(&router, ps_mc_key((uint8_t)(i & 63), (uint8_t)((i >> 6) & 63), 0, 0, 0),
                  PS_MC_POP_KEYMASK, PS_OUT_E);
    ps_rt_compile(&router);
    for (;;) {
        uint8_t rt;
        uint32_t key = ps_mc_key(5, 3, 0, 0, 17);
        uint64_t t0 = time_us_64();
        for (int i = 0; i < 10000; i++) (void)ps_rt_lookup_linear(&router, key ^ (uint32_t)i, &rt);
        uint64_t t1 = time_us_64();
        router.cache_hits = router.cache_misses = 0;
        for (int i = 0; i < 10000; i++) (void)ps_rt_lookup(&router, key ^ (uint32_t)(i & 7), &rt);
        uint64_t t2 = time_us_64();
        uint32_t hz = clock_get_hz(clk_sys);
        printf("[core1] lookup: linear %.0f cycles, cached %.0f cycles (hits %lu / misses %lu)\n",
               (double)(t1 - t0) * hz / 1e6 / 10000.0, (double)(t2 - t1) * hz / 1e6 / 10000.0,
               (unsigned long)router.cache_hits, (unsigned long)router.cache_misses);
        sleep_ms(5000);
    }
}

/* Board identity and pin map. Printed at boot and again every 10 s, so a
 * console opened after boot still sees the serial number. */
static void print_banner(void) {
    char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
    pico_get_unique_board_id_string(id, sizeof id);
    printf("\nPicoSpinn bring-up | board %s | serial %s | sys %lu MHz\n",
           PS_BOARD_NAME, id, (unsigned long)(clock_get_hz(clk_sys) / 1000000));
    for (int p = 0; p < PS_NUM_MESH_PORTS; p++)
        printf("  port %s: DO=GP%u CO=GP%u DI=GP%u CI=GP%u\n", PORT_NAME[p],
               PS_PORT_PINS[p].dout, PS_PORT_PINS[p].cout, PS_PORT_PINS[p].din, PS_PORT_PINS[p].cin);
    ps_packet_t pk = ps_packet_make(PS_PKT_MC, 0, ps_mc_key(0, 0, 0, 0, 1));
    printf("  packet self-test: parity %s\n", ps_packet_parity_ok(&pk) ? "ok" : "FAIL");
}

int main(void) {
    stdio_init_all();
    gpio_init(PS_PIN_LED);
    gpio_set_dir(PS_PIN_LED, GPIO_OUT);

    PIO pio = pio2;                     /* PIO0/PIO1 are reserved for the link TX/RX */
    uint sm = 0;
    uint offset = pio_add_program(pio, &ws2812_program);
    ws2812_program_init(pio, sm, offset, PS_PIN_NEOPIXEL, 800000.0f);

    sleep_ms(1500);                     /* give the USB console time to enumerate */
    print_banner();
    multicore_launch_core1(core1_router_selftest);

    static const uint8_t wheel[6][3] = { {16,0,0}, {16,8,0}, {0,16,0}, {0,8,16}, {0,0,16}, {8,0,16} };
    for (uint32_t t = 0;; t++) {
        gpio_put(PS_PIN_LED, (t & 1u) != 0);
        const uint8_t *c = wheel[t % 6];
        neopixel_put(pio, sm, c[0], c[1], c[2]);
        if ((t % 20) == 0) print_banner();
        else if ((t % 10) == 0) printf("heartbeat %lu\n", (unsigned long)(t / 2));
        sleep_ms(500);
    }
}
