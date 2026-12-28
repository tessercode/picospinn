/* SPDX-License-Identifier: Apache-2.0
 * Copyright 2026 Lucas S. Hindman */
/* USB descriptors for the tile controller: one composite device, six CDC ACM ports (the sixth, the chat
 * port, comes last so ports 0-4 keep their interface numbers).
 * Interface strings name each port, so it is clear which node a port reaches. */
#include <string.h>
#include "tusb.h"
#include "pico/unique_id.h"

#define USB_VID 0x2E8A            /* Raspberry Pi */
#define USB_PID 0x4C50            /* unofficial: PicoSpinn tile controller ("LP") */

static const tusb_desc_device_t dev = {
    .bLength = sizeof(tusb_desc_device_t), .bDescriptorType = TUSB_DESC_DEVICE, .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC, .bDeviceSubClass = MISC_SUBCLASS_COMMON, .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE, .idVendor = USB_VID, .idProduct = USB_PID, .bcdDevice = 0x0100,
    .iManufacturer = 1, .iProduct = 2, .iSerialNumber = 3, .bNumConfigurations = 1,
};
const uint8_t *tud_descriptor_device_cb(void) { return (const uint8_t *)&dev; }

#define ITF_NUM_TOTAL (2 * CFG_TUD_CDC + 1)          /* + CMSIS-DAP (vendor) */
#define CONFIG_LEN (TUD_CONFIG_DESC_LEN + CFG_TUD_CDC * TUD_CDC_DESC_LEN + TUD_VENDOR_DESC_LEN)
/* CDC i: interfaces 2i, 2i+1; notification EP 0x81+2i, data EPs 0x02+2i / 0x82+2i; string 4+i */
#define CDC(i) TUD_CDC_DESCRIPTOR(2 * (i), 4 + (i), 0x81 + 2 * (i), 8, 0x02 + 2 * (i), 0x82 + 2 * (i), 64)
static const uint8_t config[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_LEN, 0x00, 250),
    CDC(0), CDC(1), CDC(2), CDC(3), CDC(4), CDC(5),
    /* CMSIS-DAP v2: hosts find it by "CMSIS-DAP" in the interface string */
    TUD_VENDOR_DESCRIPTOR(2 * CFG_TUD_CDC, 10, 0x0D, 0x8D, 64),
};
const uint8_t *tud_descriptor_configuration_cb(uint8_t index) { (void)index; return config; }

static const char *const strings[] = {
    "", "PicoSpinn", "PicoSpinn tile controller", 0 /* serial */,
    "PicoSpinn controller", "PicoSpinn node (0,0)", "PicoSpinn node (1,0)", "PicoSpinn node (0,1)", "PicoSpinn node (1,1)",
    "PicoSpinn chat", "PicoSpinn CMSIS-DAP",
};
static uint16_t desc_str[40];
const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void)langid;
    char serial[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
    const char *s;
    uint8_t n;
    if (index == 0) { desc_str[1] = 0x0409; n = 1; goto done; }
    if (index >= sizeof strings / sizeof strings[0]) return 0;
    s = strings[index];
    if (index == 3) { pico_get_unique_board_id_string(serial, sizeof serial); s = serial; }
    n = (uint8_t)strlen(s);
    if (n > 39) n = 39;
    for (uint8_t i = 0; i < n; i++) desc_str[1 + i] = (uint8_t)s[i];
done:
    desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * n + 2));
    return desc_str;
}
