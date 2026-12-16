#include "keyboard.h"
#include "printk.h"
#include "tty.h"
#include "io.h"
#include "input.h"
#include "hal/cshim.h"

#define KEYBOARD_IRQ 1

static const char scancode_ansi[128] = {
    [0x00] = 0, [0x01] = 27,
    [0x02] = '1', [0x03] = '2', [0x04] = '3', [0x05] = '4', [0x06] = '5',
    [0x07] = '6', [0x08] = '7', [0x09] = '8', [0x0A] = '9', [0x0B] = '0',
    [0x0C] = '-', [0x0D] = '=', [0x0E] = '\b', [0x0F] = '\t',
    [0x10] = 'q', [0x11] = 'w', [0x12] = 'e', [0x13] = 'r', [0x14] = 't',
    [0x15] = 'y', [0x16] = 'u', [0x17] = 'i', [0x18] = 'o', [0x19] = 'p',
    [0x1A] = '[', [0x1B] = ']', [0x1C] = '\n',
    [0x1E] = 'a', [0x1F] = 's', [0x20] = 'd', [0x21] = 'f', [0x22] = 'g',
    [0x23] = 'h', [0x24] = 'j', [0x25] = 'k', [0x26] = 'l',
    [0x27] = ';', [0x28] = '\'', [0x29] = '`',
    [0x2B] = '\\',
    [0x2C] = 'z', [0x2D] = 'x', [0x2E] = 'c', [0x2F] = 'v',
    [0x30] = 'b', [0x31] = 'n', [0x32] = 'm', [0x33] = ',', [0x34] = '.',
    [0x35] = '/',
    [0x37] = '*', [0x39] = ' ',
    [0x4A] = '-', [0x4E] = '+',
};

/* Escape sequence state machine */
#define ESC_STATE_IDLE  0
#define ESC_STATE_ESC   1
#define ESC_STATE_BRACK 2
#define ESC_STATE_CSI   3

static int esc_state = ESC_STATE_IDLE;
static int esc_buf[4];
static int esc_idx = 0;

/* PS/2 set-1 modifier state + extended (0xE0) prefix. Releases arrive
   with bit 7 set and are reported to the GUI queue (the TTY stays
   press-only). */
static int kbd_shift;
static int kbd_ctrl;
static int kbd_alt;
static int kbd_meta;
static int kbd_caps;
static int kbd_e0;

static uint32_t kbd_mods(void)
{
    uint32_t m = 0;
    if (kbd_shift) m |= AXINPUT_MOD_SHIFT;
    if (kbd_ctrl) m |= AXINPUT_MOD_CTRL;
    if (kbd_alt) m |= AXINPUT_MOD_ALT;
    if (kbd_meta) m |= AXINPUT_MOD_META;
    if (kbd_caps) m |= AXINPUT_MOD_CAPS;
    return m;
}

/* Report a key press/release to the GUI queue only. */
static void kbd_push(int code, int pressed)
{
    input_push_key((uint32_t)code,
                   pressed ? AXINPUT_FLAG_PRESS : AXINPUT_FLAG_RELEASE,
                   kbd_mods());
}

/* Ctrl+key -> traditional control byte for the TTY line discipline
   (Ctrl-C = 3, Ctrl-D = 4, ...). GUI consumers get the plain key plus
   the MOD_CTRL bit and translate themselves. */
static int tty_translate(int c, uint32_t mods)
{
    if (!(mods & AXINPUT_MOD_CTRL))
        return c;
    if (c >= 'a' && c <= 'z') return c & 0x1F;
    if (c >= 'A' && c <= 'Z') return c & 0x1F;
    if (c >= '@' && c <= '_') return c & 0x1F;
    if (c == '?') return 127;
    return c;
}

/* Route one decoded key press: always into the GUI input queue, and into
   the TTY line discipline only while no desktop holds the grab. */
static void kbd_emit(int c, uint32_t mods)
{
    input_push_key((uint32_t)c, AXINPUT_FLAG_PRESS, mods);
    if (!input_gui_grabbed())
        tty_input_char(tty_translate(c, mods));
}

/* Shifted symbol for a scancode whose unshifted char is `base`. Letters are
   uppercased by the caller; this covers digits and punctuation. */
static char kbd_shifted(uint8_t sc, char base)
{
    switch (sc)
    {
        case 0x02: return '!';
        case 0x03: return '@';
        case 0x04: return '#';
        case 0x05: return '$';
        case 0x06: return '%';
        case 0x07: return '^';
        case 0x08: return '&';
        case 0x09: return '*';
        case 0x0A: return '(';
        case 0x0B: return ')';
        case 0x0C: return '_';
        case 0x0D: return '+';
        case 0x1A: return '{';
        case 0x1B: return '}';
        case 0x27: return ':';
        case 0x28: return '"';
        case 0x29: return '~';
        case 0x2B: return '|';
        case 0x33: return '<';
        case 0x34: return '>';
        case 0x35: return '?';
        default: break;
    }
    if (base >= 'a' && base <= 'z')
        return (char)(base - 'a' + 'A');
    return base;
}

static void handle_escape(int c, uint32_t mods)
{
    switch (esc_state) {
    case ESC_STATE_IDLE:
        if (c == 27) {
            esc_state = ESC_STATE_ESC;
            esc_idx = 0;
        } else {
            kbd_emit(c, mods);
        }
        break;
        
    case ESC_STATE_ESC:
        if (c == '[') {
            esc_state = ESC_STATE_BRACK;
            esc_idx = 0;
        } else {
            esc_state = ESC_STATE_IDLE;
            kbd_emit(27, mods);
            if (c >= 32 && c < 127) kbd_emit(c, mods);
        }
        break;
        
    case ESC_STATE_BRACK:
        if (c >= '0' && c <= '9') {
            esc_buf[esc_idx++] = c;
            if (esc_idx >= 4) {
                esc_state = ESC_STATE_IDLE;
                kbd_emit(27, mods);
            }
        } else if (c >= 'A' && c <= 'D') {
            /* Arrow keys: [A, [B, [C, [D */
            esc_state = ESC_STATE_IDLE;
            if (c == 'A') kbd_emit(TTY_KEY_UP, mods);
            else if (c == 'B') kbd_emit(TTY_KEY_DOWN, mods);
            else if (c == 'C') kbd_emit(TTY_KEY_RIGHT, mods);
            else if (c == 'D') kbd_emit(TTY_KEY_LEFT, mods);
        } else if (c == 'H') {
            esc_state = ESC_STATE_IDLE;
            kbd_emit(TTY_KEY_HOME, mods);
        } else if (c == 'F') {
            esc_state = ESC_STATE_IDLE;
            kbd_emit(TTY_KEY_END, mods);
        } else if (c == '~') {
            /* Handle [1~, [3~, [4~, etc */
            esc_state = ESC_STATE_IDLE;
            if (esc_idx == 1 && esc_buf[0] == '1') {
                kbd_emit(TTY_KEY_HOME, mods);
            } else if (esc_idx == 1 && esc_buf[0] == '3') {
                kbd_emit(TTY_KEY_DELETE, mods);
            } else if (esc_idx == 1 && esc_buf[0] == '4') {
                kbd_emit(TTY_KEY_END, mods);
            } else if (esc_idx == 1 && esc_buf[0] == '5') {
                kbd_emit(TTY_KEY_PGUP, mods);
            } else if (esc_idx == 1 && esc_buf[0] == '6') {
                kbd_emit(TTY_KEY_PGDN, mods);
            }
        } else {
            esc_state = ESC_STATE_IDLE;
            kbd_emit(27, mods);
            kbd_emit('[', mods);
            for (int i = 0; i < esc_idx; i++)
                kbd_emit(esc_buf[i], mods);
            if (c >= 32 && c < 127) kbd_emit((char)c, mods);
        }
        break;
    }
}

static void keyboard_irq_handle_one(void)
{
    uint8_t status = inb(0x64);
    if (status & 1)
    {
        uint8_t scancode = inb(0x60);
        /* Extended prefix: the next byte is an E0 code. */
        if (scancode == 0xE0)
        {
            kbd_e0 = 1;
            return;
        }
        {
            int pressed = !(scancode & 0x80);
            uint8_t code = (uint8_t)(scancode & 0x7F);
            int e0 = kbd_e0;
            kbd_e0 = 0;
            if (e0)
            {
                /* E0-prefixed keys: navigation cluster + right-side
                   modifiers. Modifier state updates before the event so
                   the snapshot reflects the new state on presses. */
                switch (code)
                {
                    case 0x1D: /* Right Ctrl */
                        kbd_ctrl = pressed;
                        kbd_push(AXINPUT_KEY_RCTRL, pressed);
                        break;
                    case 0x38: /* Right Alt */
                        kbd_alt = pressed;
                        kbd_push(AXINPUT_KEY_RALT, pressed);
                        break;
                    case 0x5B: case 0x5C: /* Meta keys */
                        kbd_meta = pressed;
                        kbd_push(AXINPUT_KEY_META, pressed);
                        break;
                    case 0x48:
                        if (pressed) kbd_emit(TTY_KEY_UP, kbd_mods());
                        else kbd_push(TTY_KEY_UP, 0);
                        break;
                    case 0x50:
                        if (pressed) kbd_emit(TTY_KEY_DOWN, kbd_mods());
                        else kbd_push(TTY_KEY_DOWN, 0);
                        break;
                    case 0x4B:
                        if (pressed) kbd_emit(TTY_KEY_LEFT, kbd_mods());
                        else kbd_push(TTY_KEY_LEFT, 0);
                        break;
                    case 0x4D:
                        if (pressed) kbd_emit(TTY_KEY_RIGHT, kbd_mods());
                        else kbd_push(TTY_KEY_RIGHT, 0);
                        break;
                    case 0x47:
                        if (pressed) kbd_emit(TTY_KEY_HOME, kbd_mods());
                        else kbd_push(TTY_KEY_HOME, 0);
                        break;
                    case 0x4F:
                        if (pressed) kbd_emit(TTY_KEY_END, kbd_mods());
                        else kbd_push(TTY_KEY_END, 0);
                        break;
                    case 0x49:
                        if (pressed) kbd_emit(TTY_KEY_PGUP, kbd_mods());
                        else kbd_push(TTY_KEY_PGUP, 0);
                        break;
                    case 0x51:
                        if (pressed) kbd_emit(TTY_KEY_PGDN, kbd_mods());
                        else kbd_push(TTY_KEY_PGDN, 0);
                        break;
                    case 0x52:
                        if (pressed) kbd_emit(TTY_KEY_INSERT, kbd_mods());
                        else kbd_push(TTY_KEY_INSERT, 0);
                        break;
                    case 0x53:
                        if (pressed) kbd_emit(TTY_KEY_DELETE, kbd_mods());
                        else kbd_push(TTY_KEY_DELETE, 0);
                        break;
                    default: break;
                }
                return;
            }
            /* Non-extended modifiers (state first, then the event). */
            if (code == 0x2A || code == 0x36) /* L/R Shift */
            {
                kbd_shift = pressed;
                kbd_push(code == 0x2A ? AXINPUT_KEY_LSHIFT : AXINPUT_KEY_RSHIFT,
                         pressed);
                return;
            }
            if (code == 0x1D) /* Left Ctrl */
            {
                kbd_ctrl = pressed;
                kbd_push(AXINPUT_KEY_LCTRL, pressed);
                return;
            }
            if (code == 0x38) /* Left Alt */
            {
                kbd_alt = pressed;
                kbd_push(AXINPUT_KEY_LALT, pressed);
                return;
            }
            if (code == 0x3A) /* Caps Lock: toggle on press only */
            {
                if (pressed)
                    kbd_caps = !kbd_caps;
                kbd_push(AXINPUT_KEY_CAPS, pressed);
                return;
            }
            {
                char c = scancode_ansi[code];
                if (!c)
                    return;
                if (kbd_shift)
                    c = kbd_shifted(code, c);
                else if (kbd_caps && c >= 'a' && c <= 'z')
                    c = (char)(c - 'a' + 'A');
                if (!pressed)
                {
                    /* Releases go to the GUI queue only; the TTY line
                       discipline never sees them. */
                    kbd_push((unsigned char)c, 0);
                    return;
                }
                if (c == 27) {
                    /* Swallowed until the next char disambiguates a
                       leading escape sequence (existing TTY behaviour);
                       the release still reaches the GUI queue above. */
                    esc_state = ESC_STATE_ESC;
                    esc_idx = 0;
                } else if (esc_state != ESC_STATE_IDLE) {
                    handle_escape((unsigned char)c, kbd_mods());
                } else {
                    kbd_emit((unsigned char)c, kbd_mods());
                }
            }
        }
    }
}

/* Drain every queued byte per IRQ (bounded): reading a single byte
   left a second queued byte with no new IRQ edge - it stuck in the
   controller buffer until the next keypress. */
void keyboard_irq_handler(void)
{
    for (int i = 0; i < 16; i++)
    {
        if (!(inb(0x64) & 1))
            break;
        keyboard_irq_handle_one();
    }
}

static int keyboard_self_test(void)
{
    outb(0x64, 0xAA);
    for (int i = 0; i < 10000; i++)
    {
        if (inb(0x64) & 1)
            return inb(0x60) == 0x55;
    }
    return 0;
}

void keyboard_init(void)
{
    printk("Keyboard: probing PS/2 controller...\n");

    if (!keyboard_self_test())
    {
        printk("Keyboard: self-test failed (no PS/2 controller?)\n");
        return;
    }

    outb(0x64, 0x60);
    outb(0x60, 0x47);

    outb(0x60, 0xF4);
    for (int i = 0; i < 1000; i++)
    {
        if (inb(0x64) & 1)
            break;
    }
    if (inb(0x64) & 1)
        inb(0x60);

    hal_irq_mask(KEYBOARD_IRQ, 0);
    printk("Keyboard: ready\n");
}
