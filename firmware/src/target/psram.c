/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* The node's PSRAM: see psram.h. The set-up follows the Pico SDK examples for this chip family. */
#include "psram.h"
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "hardware/structs/qmi.h"
#include "hardware/structs/xip_ctrl.h"

static ps_psram_t found;

/* Ask the chip who it is (SPI command 0x9F), having first told it to leave quad mode in case an
 * earlier run left it there. Returns its size in bytes, or 0. */
static uint32_t __no_inline_not_in_flash_func(psram_detect)(void) {
    qmi_hw->direct_csr = 30u << QMI_DIRECT_CSR_CLKDIV_LSB | QMI_DIRECT_CSR_EN_BITS;
    while (qmi_hw->direct_csr & QMI_DIRECT_CSR_BUSY_BITS) {}
    qmi_hw->direct_csr |= QMI_DIRECT_CSR_ASSERT_CS1N_BITS;
    qmi_hw->direct_tx = QMI_DIRECT_TX_OE_BITS | QMI_DIRECT_TX_IWIDTH_VALUE_Q << QMI_DIRECT_TX_IWIDTH_LSB | 0xF5u;
    while (qmi_hw->direct_csr & QMI_DIRECT_CSR_BUSY_BITS) {}
    (void)qmi_hw->direct_rx;
    qmi_hw->direct_csr &= ~QMI_DIRECT_CSR_ASSERT_CS1N_BITS;

    qmi_hw->direct_csr |= QMI_DIRECT_CSR_ASSERT_CS1N_BITS;
    uint8_t kgd = 0, eid = 0;
    for (unsigned i = 0; i < 7; i++) {
        qmi_hw->direct_tx = i == 0 ? 0x9Fu : 0xFFu;
        while (!(qmi_hw->direct_csr & QMI_DIRECT_CSR_TXEMPTY_BITS)) {}
        while (qmi_hw->direct_csr & QMI_DIRECT_CSR_BUSY_BITS) {}
        uint8_t b = (uint8_t)qmi_hw->direct_rx;
        if (i == 5) kgd = b;
        if (i == 6) eid = b;
    }
    qmi_hw->direct_csr &= ~(QMI_DIRECT_CSR_ASSERT_CS1N_BITS | QMI_DIRECT_CSR_EN_BITS);
    found.kgd = kgd; found.eid = eid;
    if (kgd != 0x5Du) return 0;
    uint32_t size = 1024u * 1024u, id = eid >> 5;
    if (eid == 0x26u || id == 2u) size *= 8u;
    else if (id == 0u) size *= 2u;
    else if (id == 1u) size *= 4u;
    return size;
}

/* Put the chip in quad mode and tell the QMI how to read (0xEB) and write (0x38) it. */
static uint32_t __no_inline_not_in_flash_func(psram_setup)(void) {
    uint32_t irq = save_and_disable_interrupts();
    uint32_t size = psram_detect();
    if (!size) { restore_interrupts(irq); return 0; }

    qmi_hw->direct_csr = 10u << QMI_DIRECT_CSR_CLKDIV_LSB | QMI_DIRECT_CSR_EN_BITS | QMI_DIRECT_CSR_AUTO_CS1N_BITS;
    while (qmi_hw->direct_csr & QMI_DIRECT_CSR_BUSY_BITS) {}
    qmi_hw->direct_tx = QMI_DIRECT_TX_NOPUSH_BITS | 0x35u;              /* enter quad mode */
    while (qmi_hw->direct_csr & QMI_DIRECT_CSR_BUSY_BITS) {}

    const uint32_t max_hz = 133000000u, hz = clock_get_hz(clk_sys);
    uint32_t div = (hz + max_hz - 1u) / max_hz;
    if (div == 1u && hz > 100000000u) div = 2u;
    uint32_t rxdelay = div;
    if (hz / div > 100000000u) rxdelay += 1u;
    const uint64_t period_fs = 1000000000000000ull / hz;
    const uint32_t max_select = (uint32_t)((125ull * 1000000ull) / period_fs);            /* at most 8 us selected, in 64 clocks */
    const uint32_t min_deselect = (uint32_t)((18ull * 1000000ull + period_fs - 1u) / period_fs) - (div + 1u) / 2u;
    found.clkdiv = div; found.rxdelay = rxdelay;

    qmi_hw->m[1].timing = 1u << QMI_M1_TIMING_COOLDOWN_LSB |
                          QMI_M1_TIMING_PAGEBREAK_VALUE_1024 << QMI_M1_TIMING_PAGEBREAK_LSB |
                          max_select << QMI_M1_TIMING_MAX_SELECT_LSB |
                          min_deselect << QMI_M1_TIMING_MIN_DESELECT_LSB |
                          rxdelay << QMI_M1_TIMING_RXDELAY_LSB |
                          div << QMI_M1_TIMING_CLKDIV_LSB;
    qmi_hw->m[1].rfmt = QMI_M1_RFMT_PREFIX_WIDTH_VALUE_Q << QMI_M1_RFMT_PREFIX_WIDTH_LSB |
                        QMI_M1_RFMT_ADDR_WIDTH_VALUE_Q << QMI_M1_RFMT_ADDR_WIDTH_LSB |
                        QMI_M1_RFMT_SUFFIX_WIDTH_VALUE_Q << QMI_M1_RFMT_SUFFIX_WIDTH_LSB |
                        QMI_M1_RFMT_DUMMY_WIDTH_VALUE_Q << QMI_M1_RFMT_DUMMY_WIDTH_LSB |
                        QMI_M1_RFMT_DATA_WIDTH_VALUE_Q << QMI_M1_RFMT_DATA_WIDTH_LSB |
                        QMI_M1_RFMT_PREFIX_LEN_VALUE_8 << QMI_M1_RFMT_PREFIX_LEN_LSB |
                        QMI_M1_RFMT_DUMMY_LEN_VALUE_24 << QMI_M1_RFMT_DUMMY_LEN_LSB;
    qmi_hw->m[1].rcmd = 0xEBu;
    qmi_hw->m[1].wfmt = QMI_M1_WFMT_PREFIX_WIDTH_VALUE_Q << QMI_M1_WFMT_PREFIX_WIDTH_LSB |
                        QMI_M1_WFMT_ADDR_WIDTH_VALUE_Q << QMI_M1_WFMT_ADDR_WIDTH_LSB |
                        QMI_M1_WFMT_SUFFIX_WIDTH_VALUE_Q << QMI_M1_WFMT_SUFFIX_WIDTH_LSB |
                        QMI_M1_WFMT_DUMMY_WIDTH_VALUE_Q << QMI_M1_WFMT_DUMMY_WIDTH_LSB |
                        QMI_M1_WFMT_DATA_WIDTH_VALUE_Q << QMI_M1_WFMT_DATA_WIDTH_LSB |
                        QMI_M1_WFMT_PREFIX_LEN_VALUE_8 << QMI_M1_WFMT_PREFIX_LEN_LSB;
    qmi_hw->m[1].wcmd = 0x38u;
    qmi_hw->direct_csr = 0;
    hw_set_bits(&xip_ctrl_hw->ctrl, XIP_CTRL_WRITABLE_M1_BITS);
    restore_interrupts(irq);
    return size;
}

ps_psram_t ps_psram_init(void) {
    found = (ps_psram_t){ 0 };
    gpio_set_function(PS_PSRAM_CS_PIN, GPIO_FUNC_XIP_CS1);
    found.bytes = psram_setup();
    if (!found.bytes) gpio_deinit(PS_PSRAM_CS_PIN);          /* no chip: the pin is the SY strap again */
    return found;
}
