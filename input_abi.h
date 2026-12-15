#ifndef AXIOME_INPUT_ABI_H
#define AXIOME_INPUT_ABI_H

/* Unified GUI input ABI for /Devices/input0.
   Freestanding (stdint only); included by kernel/input.c AND userspace GUI
   programs (axdisplay-server, axterm). Transport: read() returns a whole
   number of struct axinput_event (non-blocking, 0 = queue empty); write()
   of one uint32_t sets GUI takeover (1 = grab, 0 = release), owned by the
   grabbing pid (other processes cannot release or read while grabbed).
   While grabbed, the PS/2 + USB-HID keyboard paths feed this queue
   instead of the TTY line discipline, so keystrokes go to the compositor
   rather than the text console. Mouse motion is always queued in addition
   to the legacy mouse_read_event() buffer.

   v2: key events carry press/release flags and a modifier snapshot, so
   Ctrl/Alt chords and key releases (needed for shortcuts and terminal
   control bytes) survive the trip to userspace. Modifier keys themselves
   are reported with AXINPUT_KEY_LCTRL etc. codes. */

#include <stdint.h>

#define AXINPUT_TYPE_KEY   1u
#define AXINPUT_TYPE_MOUSE 2u

/* Key codes: printable ASCII passes through as-is; special keys reuse the
   TTY key-code range so GUI programs and the console share one namespace. */
#define AXINPUT_KEY_UP     0x100u
#define AXINPUT_KEY_DOWN   0x101u
#define AXINPUT_KEY_LEFT   0x102u
#define AXINPUT_KEY_RIGHT  0x103u
#define AXINPUT_KEY_HOME   0x104u
#define AXINPUT_KEY_END    0x105u
#define AXINPUT_KEY_PGUP   0x106u
#define AXINPUT_KEY_PGDN   0x107u
#define AXINPUT_KEY_INSERT 0x108u
#define AXINPUT_KEY_DELETE 0x109u
/* Modifier keys (press/release reported like other keys). */
#define AXINPUT_KEY_LCTRL  0x110u
#define AXINPUT_KEY_LSHIFT 0x111u
#define AXINPUT_KEY_LALT   0x112u
#define AXINPUT_KEY_RCTRL  0x113u
#define AXINPUT_KEY_RSHIFT 0x114u
#define AXINPUT_KEY_RALT   0x115u
#define AXINPUT_KEY_CAPS   0x116u
#define AXINPUT_KEY_META   0x117u

/* Event flags (keys; mouse events carry button state in code instead). */
#define AXINPUT_FLAG_PRESS   0x1u
#define AXINPUT_FLAG_RELEASE 0x2u

/* Modifier snapshot bits, valid on every key event. */
#define AXINPUT_MOD_SHIFT 0x01u
#define AXINPUT_MOD_CTRL  0x02u
#define AXINPUT_MOD_ALT   0x04u
#define AXINPUT_MOD_META  0x08u
#define AXINPUT_MOD_CAPS  0x10u

/* Mouse buttons bitmask (PS/2 + HID unified). */
#define AXINPUT_BTN_LEFT   0x01u
#define AXINPUT_BTN_RIGHT  0x02u
#define AXINPUT_BTN_MIDDLE 0x04u
/* Wheel steps (transient, only set on the packet that carried them;
   bits 3/4 repurposed from PS/2 buttons 4/5, which the GUI queue does
   not otherwise expose). Positive wheel rotation (away from user)
   sets WHEEL_UP, toward sets WHEEL_DOWN, one bit per packet. */
#define AXINPUT_BTN_WHEEL_UP   0x08u
#define AXINPUT_BTN_WHEEL_DOWN 0x10u

struct axinput_event {
    uint32_t type;  /* AXINPUT_TYPE_* */
    uint32_t code;  /* key: key code; mouse: button bitmask */
    int32_t dx;     /* mouse: relative motion (0 for keys) */
    int32_t dy;     /* mouse: relative motion, +down in screen coords */
    uint32_t flags; /* keys: AXINPUT_FLAG_*; mouse: 0 */
    uint32_t mods;  /* keys: AXINPUT_MOD_* snapshot; mouse: 0 */
};

#define AXINPUT_EVENT_SIZE 24u

#endif
