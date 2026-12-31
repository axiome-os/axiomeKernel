/* Unified GUI input queue + /Devices/input0.
   Producers (PS/2 keyboard, USB-HID keyboard/mouse, PS/2 mouse) run in IRQ
   or poll context, so the queue is a fixed ring with no allocation and no
   sleeping. Consumers are GUI programs (axwm, axterm): read() drains whole
   events, non-blocking (0 when empty) so a compositor can poll each frame.
   The GUI grab flag (write 1/0) tells the keyboard paths to skip the TTY
   line discipline while a desktop holds the screen. */

#include "input.h"
#include "input_abi.h"
#include "driver.h"
#include "slab.h"
#include "printk.h"
#include "string.h"
#include "spinlock.h"
#include "sched.h"
#include "framebuffer.h"
#include <stddef.h>

#define INPUT_DEPTH 1024

static struct axinput_event g_queue[INPUT_DEPTH];
static volatile int g_head, g_tail;
static spinlock_t g_lock = SPINLOCK_INIT;
static volatile int g_grabbed;
static volatile int g_grab_owner_pid; /* pid holding the grab, 0 = none */

static void input_push(struct axinput_event ev)
{
    unsigned long flags = spin_lock_irq(&g_lock);
    int next = (g_head + 1) % INPUT_DEPTH;
    if (next != g_tail)
    {
        g_queue[g_head] = ev;
        g_head = next;
    }
    spin_unlock_irq(&g_lock, flags);
}

void input_push_key(uint32_t code, uint32_t flags, uint32_t mods)
{
    struct axinput_event ev;
    ev.type = AXINPUT_TYPE_KEY;
    ev.code = code;
    ev.dx = 0;
    ev.dy = 0;
    ev.flags = flags;
    ev.mods = mods;
    input_push(ev);
}

void input_push_mouse(int dx, int dy, uint32_t buttons)
{
    struct axinput_event ev;
    ev.type = AXINPUT_TYPE_MOUSE;
    ev.code = buttons;
    ev.dx = dx;
    ev.dy = dy;
    ev.flags = 0;
    ev.mods = 0;
    input_push(ev);
}

/* True when a grab owner pid is set and that process still exists. */
static int grab_owner_alive(void)
{
    int pid = g_grab_owner_pid;
    if (pid <= 0)
        return 0;
    return sched_find_by_pid(pid) != 0;
}

static int current_pid(void)
{
    struct thread *t = sched_current();
    return t ? t->pid : 0;
}

int input_gui_grabbed(void)
{
    return g_grabbed;
}

int input_pending(void)
{
    int pending;
    unsigned long flags = spin_lock_irq(&g_lock);
    pending = (g_head != g_tail);
    spin_unlock_irq(&g_lock, flags);
    return pending;
}

static long input_read(struct device *d, uint64_t off, void *buf, size_t len)
{
    (void)d;
    (void)off;
    if (len < sizeof(struct axinput_event))
        return 0;
    /* While grabbed, only the owner reads the queue (a stray reader
       would steal compositor events). A dead owner's grab lapses.
       Snapshot under g_lock and revalidate before clearing: unlocked
       check-then-clear raced two readers/writers (one could clear a
       fresh owner's grab). */
    {
        int grabbed, owner;
        unsigned long flags = spin_lock_irq(&g_lock);
        grabbed = g_grabbed;
        owner = g_grab_owner_pid;
        spin_unlock_irq(&g_lock, flags);
        if (grabbed && owner > 0 && current_pid() != owner)
        {
            if (grab_owner_alive())
                return 0;
            flags = spin_lock_irq(&g_lock);
            if (g_grab_owner_pid == owner)
            {
                g_grabbed = 0;
                g_grab_owner_pid = 0;
            }
            spin_unlock_irq(&g_lock, flags);
        }
    }
    size_t max = len / sizeof(struct axinput_event);
    struct axinput_event *out = (struct axinput_event *)buf;
    size_t got = 0;
    unsigned long flags = spin_lock_irq(&g_lock);
    while (got < max && g_tail != g_head)
    {
        out[got++] = g_queue[g_tail];
        g_tail = (g_tail + 1) % INPUT_DEPTH;
    }
    spin_unlock_irq(&g_lock, flags);
    return (long)(got * sizeof(struct axinput_event));
}

static long input_write(struct device *d, uint64_t off, const void *buf,
                        size_t len)
{
    (void)d;
    (void)off;
    if (len < sizeof(uint32_t) || !buf)
        return -1;
    uint32_t v = *(const volatile uint32_t *)buf;
    int pid = current_pid();
    /* Grab state machine under g_lock with alive-revalidation on the
       snapshot (sched_find_by_pid runs unlocked - it takes the sched
       lock; holding g_lock across it would invert lock order vs any
       sched->input path). */
    int was = 0;
    for (int attempt = 0; attempt < 4; attempt++)
    {
        int grabbed, owner;
        unsigned long flags = spin_lock_irq(&g_lock);
        grabbed = g_grabbed;
        owner = g_grab_owner_pid;
        spin_unlock_irq(&g_lock, flags);
        if (grabbed && owner > 0 && owner != pid && grab_owner_alive())
            return -1;
        flags = spin_lock_irq(&g_lock);
        if (g_grab_owner_pid != owner || g_grabbed != grabbed)
        {
            spin_unlock_irq(&g_lock, flags);
            continue; /* changed under us: re-snapshot */
        }
        was = grabbed;
        if (v != 0)
        {
            g_grabbed = 1;
            g_grab_owner_pid = pid;
        }
        else
        {
            g_grabbed = 0;
            g_grab_owner_pid = 0;
        }
        spin_unlock_irq(&g_lock, flags);
        if (v != 0)
            return (long)len;
        break;
    }
    if (v != 0)
        return -1; /* contended */
    if (was)
    {
        /* Hand a clean text console back: the desktop's pixels are still in
           the staging buffer, and any stray glyphs queued mid-frame would
           otherwise linger as glitch artefacts. */
        fb_clear();
    }
    return (long)len;
}

static struct dev_ops input_ops = {
    .read = input_read,
    .write = input_write,
};

void input_init(void)
{
    if (device_find("input0"))
        return;
    struct device *d = (struct device *)kmalloc(sizeof(struct device));
    if (!d)
        return;
    __builtin_memset(d, 0, sizeof(*d));
    const char *n = "input0";
    for (int i = 0; n[i] && i < 31; i++)
        d->name[i] = n[i];
    d->major = 227;
    d->minor = 0;
    d->type = DEV_CHAR;
    d->ops = input_ops;
    device_register(d);
    printk("DRV: input0 -> /Devices/input0 (GUI keyboard+mouse)\n");
}
