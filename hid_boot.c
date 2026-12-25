#include "keyboard.h"
#include "mouse.h"
#include "tty.h"
#include "hid.h"
#include "input.h"
#include "printk.h"
#include "spinlock.h"

static uint8_t previous[6];
static uint8_t prev_modifiers;
static int hid_caps; /* CapsLock latch (usage 0x39 toggles on press) */
static int hid_num = 1; /* NumLock latch (usage 0x53), on at boot */
static int hid_scroll;  /* ScrollLock latch (usage 0x47) */
/* Code sent at press time, so the release matches it even if Shift,
   CapsLock or NumLock changed while the key was held. */
static int sent_code[256];
/* Serializes the diff-vs-previous state machine: reports arrive from
   both the kmain poll and the xHC IRQ/command-wait inline paths, and
   interleaving produced duplicate/lost presses and double CapsLock
   toggles. Trylock: dropping a report beats blocking IRQ context. */
static spinlock_t hid_report_lock = SPINLOCK_INIT;

static int key_present(const uint8_t keys[6], uint8_t key)
{
    for (int i = 0; i < 6; i++)
        if (keys[i] == key)
            return 1;
    return 0;
}

static uint32_t hid_mods(uint8_t modifiers, int caps)
{
    uint32_t m = 0;
    if (modifiers & 0x22) m |= AXINPUT_MOD_SHIFT;
    if (modifiers & 0x11) m |= AXINPUT_MOD_CTRL;
    if (modifiers & 0x44) m |= AXINPUT_MOD_ALT;
    if (modifiers & 0x88) m |= AXINPUT_MOD_META;
    if (caps) m |= AXINPUT_MOD_CAPS;
    return m;
}

uint8_t hid_led_state(void)
{
    return (uint8_t)((hid_num ? 1 : 0) | (hid_caps ? 2 : 0) |
                     (hid_scroll ? 4 : 0));
}

/* Keypad usages 0x54..0x63. */
static int hid_keypad(uint8_t key)
{
    static const char ops[] = "/*-+\n";
    static const char nums[] = "1234567890.";
    static const int nav[] = {
        TTY_KEY_END, TTY_KEY_DOWN, TTY_KEY_PGDN, TTY_KEY_LEFT, 0,
        TTY_KEY_RIGHT, TTY_KEY_HOME, TTY_KEY_UP, TTY_KEY_PGUP,
        TTY_KEY_INSERT, TTY_KEY_DELETE,
    };
    if (key <= 0x58)
        return ops[key - 0x54];
    return hid_num ? nums[key - 0x59] : nav[key - 0x59];
}

static int hid_key(uint8_t key, int shift, int caps)
{
    static const char digits[] = "1234567890";
    static const char shifted_digits[] = "!@#$%^&*()";

    if (key >= 0x04 && key <= 0x1d)
        return ((shift ^ caps) ? 'A' : 'a') + key - 0x04;
    if (key >= 0x1e && key <= 0x27)
        return (shift ? shifted_digits : digits)[key - 0x1e];
    if (key >= 0x54 && key <= 0x63)
        return hid_keypad(key);

    switch (key) {
    case 0x28: return '\n';
    case 0x29: return 27;
    case 0x2a: return '\b';
    case 0x2b: return '\t';
    case 0x2c: return ' ';
    case 0x2d: return shift ? '_' : '-';
    case 0x2e: return shift ? '+' : '=';
    case 0x2f: return shift ? '{' : '[';
    case 0x30: return shift ? '}' : ']';
    case 0x31: return shift ? '|' : '\\';
    case 0x33: return shift ? ':' : ';';
    case 0x34: return shift ? '"' : '\'';
    case 0x35: return shift ? '~' : '`';
    case 0x36: return shift ? '<' : ',';
    case 0x37: return shift ? '>' : '.';
    case 0x38: return shift ? '?' : '/';
    case 0x49: return TTY_KEY_INSERT;
    case 0x4a: return TTY_KEY_HOME;
    case 0x4b: return TTY_KEY_PGUP;
    case 0x4c: return TTY_KEY_DELETE;
    case 0x4d: return TTY_KEY_END;
    case 0x4e: return TTY_KEY_PGDN;
    case 0x4f: return TTY_KEY_RIGHT;
    case 0x50: return TTY_KEY_LEFT;
    case 0x51: return TTY_KEY_DOWN;
    case 0x52: return TTY_KEY_UP;
    default: return 0;
    }
}

void keyboard_hid_boot_report(uint8_t modifiers, const uint8_t keys[6])
{
    static const struct { uint8_t bit; uint32_t code; } modkeys[] = {
        { 0x01, AXINPUT_KEY_LCTRL }, { 0x10, AXINPUT_KEY_RCTRL },
        { 0x02, AXINPUT_KEY_LSHIFT }, { 0x20, AXINPUT_KEY_RSHIFT },
        { 0x04, AXINPUT_KEY_LALT }, { 0x40, AXINPUT_KEY_RALT },
        { 0x08, AXINPUT_KEY_META }, { 0x80, AXINPUT_KEY_META },
    };
    int i;
    /* Raw builtin instead of spin_trylock: that calls the lockdebug
       hook, which host tests linking this file alone don't provide. */
    if (__sync_lock_test_and_set(&hid_report_lock.locked, 1))
        return;
    for (i = 0; i < 6; i++)
        if (keys[i] >= 1 && keys[i] <= 3)
        {
            __sync_lock_release(&hid_report_lock.locked);
            return;
        }

    {
        int shift = (modifiers & 0x22) != 0;
        uint32_t mods = hid_mods(modifiers, hid_caps);
        /* Modifier bit transitions -> dedicated events. */
        for (i = 0; i < (int)(sizeof(modkeys) / sizeof(modkeys[0])); i++)
        {
            int now = (modifiers & modkeys[i].bit) != 0;
            int was = (prev_modifiers & modkeys[i].bit) != 0;
            if (now != was)
                input_push_key(modkeys[i].code,
                               now ? AXINPUT_FLAG_PRESS : AXINPUT_FLAG_RELEASE,
                               mods);
        }
        /* Presses: newly present usages. */
        for (i = 0; i < 6; i++) {
            uint8_t key = keys[i];
            if (key == 0x39) /* CapsLock */
            {
                if (!key_present(previous, key))
                {
                    hid_caps = !hid_caps;
                    input_push_key(AXINPUT_KEY_CAPS, AXINPUT_FLAG_PRESS,
                                   hid_mods(modifiers, hid_caps));
                }
                continue;
            }
            if (key && !key_present(previous, key)) {
                if (key == 0x53 || key == 0x47) /* NumLock, ScrollLock */
                {
                    if (key == 0x53)
                        hid_num = !hid_num;
                    else
                        hid_scroll = !hid_scroll;
                    continue;
                }
                int c = hid_key(key, shift, hid_caps);
                sent_code[key] = c;
                if (c)
                {
                    input_push_key((uint32_t)c, AXINPUT_FLAG_PRESS, mods);
                    if (!input_gui_grabbed())
                    {
                        int tc = c;
                        if (mods & AXINPUT_MOD_CTRL)
                        {
                            if (tc >= 'a' && tc <= 'z') tc &= 0x1F;
                            else if (tc >= 'A' && tc <= 'Z') tc &= 0x1F;
                            else if (tc >= '@' && tc <= '_') tc &= 0x1F;
                            else if (tc == '?') tc = 127;
                        }
                        tty_input_char(tc);
                    }
                }
            }
        }
        /* Releases: usages that vanished since the previous report. */
        for (i = 0; i < 6; i++) {
            uint8_t key = previous[i];
            if (key && !key_present(keys, key)) {
                int c = sent_code[key];
                sent_code[key] = 0;
                if (c)
                    input_push_key((uint32_t)c, AXINPUT_FLAG_RELEASE,
                                   hid_mods(prev_modifiers, hid_caps));
            }
        }
    }
    prev_modifiers = modifiers;
    for (i = 0; i < 6; i++)
        previous[i] = keys[i];
    __sync_lock_release(&hid_report_lock.locked);
}

/* HID layer entry point: xHCI delivers raw boot-protocol reports here.
   Proto 1 (keyboard) -> keyboard_hid_boot_report; proto 2 (mouse) ->
   mouse_submit_event. xHCI itself knows nothing about HID report formats
   or keycodes - it only delivers bytes to this function. */
void hid_input_report(uint8_t proto, const uint8_t *report, uint32_t length)
{
    if (proto == 1 && length >= 8)
        keyboard_hid_boot_report(report[0], &report[2]);
    else if (proto == 2 && length >= 3)
        mouse_submit_event((int)(int8_t)report[1],
                           (int)(int8_t)report[2], report[0] & 7);
}

/* ---- Report protocol mouse ---- */

int hid_parse_mouse(const uint8_t *desc, uint32_t length,
                    struct hid_mouse_layout *out)
{
    struct hid_mouse_layout m = {0};
    uint32_t page = 0, size = 0, count = 0;
    uint32_t usages[16], nusages = 0, umin = 0, umax = 0;
    uint32_t off = 0, max_bits = 0;
    int has_ids = 0, locked = 0;

    for (uint32_t i = 0; i < length;) {
        uint8_t prefix = desc[i++];
        if (prefix == 0xfe) { /* long item */
            if (i >= length)
                break;
            i += 2u + desc[i];
            continue;
        }
        uint32_t n = (prefix & 3) == 3 ? 4 : (prefix & 3);
        if (i + n > length)
            break;
        uint32_t v = 0;
        for (uint32_t k = 0; k < n; k++)
            v |= (uint32_t)desc[i + k] << (8 * k);
        i += n;

        switch (prefix & 0xfc) {
        case 0x04: page = v; break;
        case 0x74: size = v; break;
        case 0x94: count = v; break;
        case 0x84: /* Report ID */
            has_ids = 1;
            off = 0;
            if (m.x_size && m.y_size) {
                locked = 1; /* mouse report found, ignore the others */
            } else if (!locked) {
                struct hid_mouse_layout empty = {0};
                m = empty;
                m.report_id = (uint8_t)v;
            }
            break;
        case 0x08: /* Usage */
            if (nusages < 16)
                usages[nusages++] = n == 4 ? v : (page << 16) | v;
            break;
        case 0x18: umin = n == 4 ? v : (page << 16) | v; break;
        case 0x28: umax = n == 4 ? v : (page << 16) | v; break;
        case 0x80: /* Input */
            if (size > 32 || count > 1024 || off + size * count > 8192)
                return -1;
            for (uint32_t f = 0; f < count; f++, off += size) {
                if (locked || (v & 1) || !(v & 2)) /* constant or array */
                    continue;
                uint32_t u = 0;
                if (nusages)
                    u = usages[f < nusages ? f : nusages - 1];
                else if (umin)
                    u = umin + f <= umax ? umin + f : umax;
                if (u >= 0x90001 && u <= 0x90003 && size == 1) {
                    if (u == 0x90001)
                        m.btn_off = (uint16_t)off;
                    m.btn_count = (uint8_t)(u - 0x90000);
                } else if (u == 0x10030 && (v & 4)) { /* relative X */
                    m.x_off = (uint16_t)off;
                    m.x_size = (uint8_t)size;
                } else if (u == 0x10031 && (v & 4)) { /* relative Y */
                    m.y_off = (uint16_t)off;
                    m.y_size = (uint8_t)size;
                } else if (u == 0x10038) {            /* wheel */
                    m.wheel_off = (uint16_t)off;
                    m.wheel_size = (uint8_t)size;
                }
            }
            if (off > max_bits)
                max_bits = off;
            break;
        }
        if ((prefix & 0x0c) == 0) /* any Main item clears local state */
            nusages = umin = umax = 0;
    }

    if (!m.x_size || !m.y_size)
        return -1;
    m.report_bytes = (uint16_t)((max_bits + 7) / 8 + (has_ids ? 1 : 0));
    *out = m;
    return 0;
}

/* Sign-extended bit field; 0 if absent or beyond the report. */
static int hid_field(const uint8_t *r, uint32_t length, uint32_t off,
                     uint32_t size)
{
    uint32_t v = 0;
    if (!size || off + size > length * 8)
        return 0;
    for (uint32_t i = 0; i < size; i++)
        v |= (uint32_t)((r[(off + i) / 8] >> ((off + i) % 8)) & 1) << i;
    if (size < 32 && (v & (1u << (size - 1))))
        v |= ~0u << size;
    return (int)v;
}

void hid_mouse_report(const struct hid_mouse_layout *l, const uint8_t *report,
                      uint32_t length)
{
    if (l->report_id) {
        if (!length || report[0] != l->report_id)
            return;
        report++;
        length--;
    }
    /* Too short to hold X and Y: ignore. */
    if ((uint32_t)l->x_off + l->x_size > length * 8 ||
        (uint32_t)l->y_off + l->y_size > length * 8)
        return;

    uint8_t btn = 0;
    for (uint32_t i = 0; i < l->btn_count; i++)
        if (hid_field(report, length, l->btn_off + i, 1))
            btn |= (uint8_t)(1u << i);

    int wheel = hid_field(report, length, l->wheel_off, l->wheel_size);
    if (wheel > 0) /* HID: positive = away from the user */
        btn |= AXINPUT_BTN_WHEEL_UP;
    else if (wheel < 0)
        btn |= AXINPUT_BTN_WHEEL_DOWN;

    mouse_submit_event(hid_field(report, length, l->x_off, l->x_size),
                       hid_field(report, length, l->y_off, l->y_size), btn);
    /* One event per wheel notch (capped). */
    int extra = (wheel < 0 ? -wheel : wheel) - 1;
    for (int i = 0; i < extra && i < 7; i++)
        mouse_submit_event(0, 0, btn);
}
