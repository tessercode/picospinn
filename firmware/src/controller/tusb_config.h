/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* TinyUSB configuration for the tile controller: six CDC ports and CMSIS-DAP v2 (docs/08 §4.2). */
#ifndef PICOSPINN_CTRL_TUSB_CONFIG_H
#define PICOSPINN_CTRL_TUSB_CONFIG_H

#define CFG_TUSB_RHPORT0_MODE   (OPT_MODE_DEVICE)
#define CFG_TUD_ENDPOINT0_SIZE  64

#define CFG_TUD_CDC             6      /* 0: controller console, 1-4: nodes (0,0) (1,0) (0,1) (1,1), 5: chat */
#define CFG_TUD_CDC_RX_BUFSIZE  512
#define CFG_TUD_CDC_TX_BUFSIZE  4096
#define CFG_TUD_CDC_EP_BUFSIZE  64

#define CFG_TUD_MSC     0
#define CFG_TUD_HID     0
#define CFG_TUD_MIDI    0
#define CFG_TUD_VENDOR  1      /* CMSIS-DAP v2 */
#define CFG_TUD_VENDOR_RX_BUFSIZE 256
#define CFG_TUD_VENDOR_TX_BUFSIZE 256
#define CFG_TUD_VENDOR_EPSIZE 64

#endif
