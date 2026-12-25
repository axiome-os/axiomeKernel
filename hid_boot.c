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

static int hid_key(uint8_t key, int shift, int caps)
{
    static const char digits[] = "1234567890";
    static const char shifted_digits[] = "!@#$%^&*()";

    if (key >= 0x04 && key <= 0x1d)
        return ((shift ^ caps) ? 'A' : 'a') + key - 0x04;
    if (key >= 0x1e && key <= 0x27)
        return (shift ? shifted_digits : digits)[key - 0x1e];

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
        int prev_shift = (prev_modifiers & 0x22) != 0;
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
                int c = hid_key(key, shift, hid_caps);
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
                int c = hid_key(key, prev_shift, hid_caps);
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
