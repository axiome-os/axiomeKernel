#ifndef AXIOME_HID_H
#define AXIOME_HID_H

#include <stdint.h>

/* HID boot-protocol report delivery from the xHCI driver to the HID layer.
   proto: 1 = keyboard boot protocol, 2 = mouse boot protocol.
   report: raw report bytes (DMA'd by xHCI into the report buffer). length:
   byte count of the report to parse.
   The HID layer parses the report and emits input events (keyboard/mouse)
   into the unified GUI input queue / TTY. xHCI knows nothing about HID
   report formats or keycodes; it only delivers bytes here. */
void hid_input_report(uint8_t proto, const uint8_t *report, uint32_t length);

/* Report-protocol mouse layout, built from the HID report descriptor.
   Offsets and sizes are in bits and exclude the report ID byte. */
struct hid_mouse_layout {
    uint8_t report_id; /* 0 = device uses no report IDs */
    uint8_t btn_count, x_size, y_size, wheel_size;
    uint16_t btn_off, x_off, y_off, wheel_off;
    uint16_t report_bytes; /* largest input report, including the ID byte */
};

/* Returns 0 if the descriptor describes a usable relative mouse. */
int hid_parse_mouse(const uint8_t *desc, uint32_t length,
                    struct hid_mouse_layout *out);
void hid_mouse_report(const struct hid_mouse_layout *l, const uint8_t *report,
                      uint32_t length);

/* Keyboard LED output report: bit0 Num, bit1 Caps, bit2 Scroll. */
uint8_t hid_led_state(void);

#endif
