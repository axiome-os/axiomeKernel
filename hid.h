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

#endif
