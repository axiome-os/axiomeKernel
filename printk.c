#include <stdarg.h>
#include "serial.h"
#include "framebuffer.h"
#include "printk.h"
#include "debugmode.h"
#include "splash.h"
#include "vfs.h"
#include "spinlock.h"
#include "sched.h"
#include "hal/cshim.h"
#include "bugcheck/bugcheck.h"

/* In-memory ring buffer of every byte emitted by the kernel (both printk and
   klog). Serves as the early-boot buffer (before VFS is up) and is replayed to
   /var/log/kernel.log once the root filesystem is mounted. */
#define KLOG_RING 65536
static char klog_ring[KLOG_RING];
static size_t klog_prod;
static size_t klog_flushed;
static struct vnode *klog_file;
static size_t klog_off;
static int klog_ready;
static spinlock_t klog_lock = SPINLOCK_INIT;
/* Serializes whole printk/klog lines (and the ring buffer appends) across
   CPUs and interrupt contexts. IRQ-safe variant: printk is called from
   exception handlers with IF already off. Never held across fb_flush()
   or file writes, which happen after the release below. */
static spinlock_t s_printk_lock = SPINLOCK_INIT;

static void ring_append(char c)
{
    /* console_putchar (tty echo from IRQ) appends without s_printk_lock;
       serialize the prod-index update on klog_lock (flush snapshots
       under it and never holds it across writes or takes s_printk_lock). */
    unsigned long flags = spin_lock_irq(&klog_lock);
    klog_ring[klog_prod & (KLOG_RING - 1)] = c;
    klog_prod++;
    spin_unlock_irq(&klog_lock, flags);
}

static char klog_snapshot[KLOG_RING];
static int klog_flushing;

/* Flush pending ring content to the log file. The lock is held only to
   snapshot the ring and to commit offsets afterwards - never across the
   write itself: the write can block for seconds on a wedged USB stick,
   and holding a spinlock (with IRQs off) across it both stalls the whole
   kernel and made concurrent transfers on the same stick corrupt each
   other. A second caller while a flush is in flight returns immediately;
   the next flush picks up whatever arrived meanwhile. */
static void flush_to_file(void)
{
    unsigned long flags = spin_lock_irq(&klog_lock);
    if (!klog_ready || !klog_file || klog_flushing)
    {
        spin_unlock_irq(&klog_lock, flags);
        return;
    }
    /* Read-only filesystems (e.g. axfs2 root) have no write op: never call
       through it. The log simply stays in the ring buffer. */
    if (!klog_file->sb || !klog_file->sb->ops || !klog_file->sb->ops->write)
    {
        spin_unlock_irq(&klog_lock, flags);
        return;
    }

    size_t pending = klog_prod - klog_flushed;
    if (pending > KLOG_RING)
    {
        klog_flushed = klog_prod - KLOG_RING;
        pending = KLOG_RING;
    }
    if (pending == 0)
    {
        spin_unlock_irq(&klog_lock, flags);
        return;
    }

    size_t start = klog_flushed & (KLOG_RING - 1);
    size_t first = (start + pending > KLOG_RING) ? (KLOG_RING - start)
                                                   : pending;
    for (size_t i = 0; i < first; i++)
        klog_snapshot[i] = klog_ring[start + i];
    for (size_t i = first; i < pending; i++)
        klog_snapshot[i] = klog_ring[i - first];
    klog_flushing = 1;
    struct vnode *file = klog_file;
    size_t off = klog_off;
    spin_unlock_irq(&klog_lock, flags);

    /* Take the VFS mutex for the write itself: this path bypasses the
       VFS layer, so without it a klog append can interleave with a
       user write on /boot at the FAT level (lock order VFS -> blk,
       matching every other filesystem operation). Callers (boot,
       idle loop, panic) never hold the VFS mutex. */
    vfs_lock();
    size_t written = file->sb->ops->write(file->sb, file, off,
                                          klog_snapshot, pending);
    vfs_unlock();
    if (written > pending)
        written = pending;

    flags = spin_lock_irq(&klog_lock);
    /* Advance only past bytes actually written: a failing underlying
       write must not silently drop ring content - the next flush retries
       it once the device recovers. */
    klog_off += written;
    klog_flushed += written;
    klog_flushing = 0;
    spin_unlock_irq(&klog_lock, flags);
}

/* Write a character to every active console device. */
void console_putchar(char c)
{
    serial_putchar(COM1, c);
    ring_append(c);
    if (fb_active())
        fb_putchar(c);
}

void console_write(const char *s)
{
    while (*s)
        console_putchar(*s++);
}

static void print_hex(unsigned long val, int upper, void (*putch)(char));

static void emit(const char *fmt, va_list ap, void (*putch)(char))
{
    for (const char *p = fmt; *p; p++)
    {
        if (*p != '%')
        {
            putch(*p);
            continue;
        }
        p++;

        /* Flags */
        int zero_pad = 0;
        if (*p == '0') { zero_pad = 1; p++; }

        /* Width */
        int width = 0;
        while (*p >= '0' && *p <= '9')
        {
            width = width * 10 + (*p - '0');
            p++;
        }

        int long_mod = 0;
        while (*p == 'l')
        {
            long_mod = 1;
            p++;
        }

        switch (*p)
        {
            case 'd':
            case 'i':
            case 'u':
            {
                unsigned long val;
                int is_signed = (*p == 'd' || *p == 'i');
                long sval = 0;
                if (long_mod)
                    val = va_arg(ap, unsigned long);
                else if (is_signed)
                    val = (unsigned long)(sval = (long)(int)va_arg(ap, int));
                else
                    val = (unsigned long)(unsigned int)va_arg(ap, unsigned int);

                /* Handle negative signed values */
                int neg = (is_signed && (long)val < 0);
                if (neg) val = (unsigned long)(-(long)val);

                /* Render digits into a small buffer */
                char buf[24];
                int  len = 0;
                if (val == 0) { buf[len++] = '0'; }
                else {
                    unsigned long tmp = val;
                    while (tmp) { buf[len++] = (char)('0' + tmp % 10); tmp /= 10; }
                    /* reverse */
                    for (int i = 0, j = len-1; i < j; i++, j--)
                    { char t = buf[i]; buf[i] = buf[j]; buf[j] = t; }
                }

                int total = len + (neg ? 1 : 0);
                if (neg && zero_pad) putch('-');
                for (int i = total; i < width; i++)
                    putch(zero_pad ? '0' : ' ');
                if (neg && !zero_pad) putch('-');
                for (int i = 0; i < len; i++) putch(buf[i]);
                break;
            }
            case 'x':
            case 'X':
            {
                unsigned long val = long_mod
                    ? va_arg(ap, unsigned long)
                    : (unsigned long)(unsigned int)va_arg(ap, unsigned int);

                char buf[18];
                int  len = 0;
                const char *digits = (*p == 'X') ? "0123456789ABCDEF"
                                                  : "0123456789abcdef";
                if (val == 0) { buf[len++] = '0'; }
                else {
                    unsigned long tmp = val;
                    while (tmp) { buf[len++] = digits[tmp & 0xF]; tmp >>= 4; }
                    for (int i = 0, j = len-1; i < j; i++, j--)
                    { char t = buf[i]; buf[i] = buf[j]; buf[j] = t; }
                }
                for (int i = len; i < width; i++) putch(zero_pad ? '0' : ' ');
                for (int i = 0; i < len; i++) putch(buf[i]);
                break;
            }
            case 'p':
                putch('0'); putch('x');
                print_hex(va_arg(ap, unsigned long), 0, putch);
                break;
            case 's':
            {
                const char *s = va_arg(ap, const char *);
                if (!s) s = "(null)";
                int len = 0;
                for (const char *q = s; *q; q++) len++;
                for (int i = len; i < width; i++) putch(' ');
                while (*s) putch(*s++);
                break;
            }
            case 'c':
                putch((char)va_arg(ap, int));
                break;
            case '%':
                putch('%');
                break;
            default:
                putch('%');
                putch(*p);
                break;
        }
    }
}

static void put_serial(char c)
{
    serial_putchar(COM1, c);
    ring_append(c);
}

/* printk's pixel sink: the framebuffer is only a kernel-log console in
   debug mode (axboot.cfg debug=1).  When it is off, boot logs stay on the
   serial port and in the kernel log, while the splash stays on screen. */
static void put_printk(char c)
{
    serial_putchar(COM1, c);
    ring_append(c);
    if (fb_active() && kernel_debug_fb())
        fb_putchar(c);
}

void printk(const char *fmt, ...)
{
    unsigned long flags = spin_lock_irq(&s_printk_lock);
    va_list ap;
    va_start(ap, fmt);
    emit(fmt, ap, put_printk);
    va_end(ap);
    spin_unlock_irq(&s_printk_lock, flags);
    if (kernel_debug_fb())
        fb_flush();
    else
        splash_note_log();
}

void klog(const char *fmt, ...)
{
    unsigned long flags = spin_lock_irq(&s_printk_lock);
    va_list ap;
    va_start(ap, fmt);
    emit(fmt, ap, put_serial);
    va_end(ap);
    spin_unlock_irq(&s_printk_lock, flags);
}

static void print_hex(unsigned long val, int upper, void (*putch)(char))
{
    char buf[22];
    int i = sizeof(buf) - 1;
    buf[i] = '\0';
    if (val == 0)
        buf[--i] = '0';
    while (val)
    {
        int d = val & 0xF;
        if (d < 10)
            buf[--i] = '0' + d;
        else if (upper)
            buf[--i] = 'A' + d - 10;
        else
            buf[--i] = 'a' + d - 10;
        val >>= 4;
    }
    while (*(buf + i))
        putch(buf[i++]);
}

void klog_init_late(void)
{
    /* Prefer /boot/kernel.log on the FAT32 ESP: it persists across reboots
       and is readable from any PC. Fall back to the manifest-created
       /var/log/kernel.log on the root fs. Done WITHOUT holding klog_lock
       because the VFS path may itself call printk, and printk re-enters the
       ring buffer which takes that same lock (self-deadlock). */
    struct vnode *n = vfs_lookup("/boot/kernel.log", "/");
    if (!n) {
        vfs_create("/boot/kernel.log", VFS_FILE, "/");
        n = vfs_lookup("/boot/kernel.log", "/");
    }
    if (!n)
        n = vfs_lookup("/var/log/kernel.log", "/");

    unsigned long flags = spin_lock_irq(&klog_lock);
    if (!klog_file && n)
    {
        klog_file = n;
        klog_off = n->size;     /* append after any existing log content */
        klog_ready = 1;
    }
    spin_unlock_irq(&klog_lock, flags);
    flush_to_file();            /* replay early-boot ring buffer */
}

void klog_flush(void)
{
    flush_to_file();
}

/* ---- klog flush thread ----
   The main loop used to call klog_flush() inline every few passes:
   a wedged/slow disk (seconds of polling under the VFS mutex) stalled
   the heartbeat-supervised loop and false-tripped the watchdog. The
   flush now runs on its own thread (mirroring fbflush); the watchdog
   supervises it via klog_progress_seq/zombie respawn. flush_to_file
   self-guards concurrency (klog_flushing flag), so the early-boot
   synchronous replay in klog_init remains safe. */
static struct thread *s_klog_thread;
static volatile uint64_t s_klog_seq;

static void klog_thread_main(void *arg)
{
    (void)arg;
    for (;;)
    {
        sched_sleep_ns(200000000ULL);
        __atomic_add_fetch(&s_klog_seq, 1, __ATOMIC_RELAXED);
        klog_flush();
    }
}

void klog_start_thread(void)
{
    if (s_klog_thread)
        return;
    struct thread *t = sched_spawn(klog_thread_main, 0, "klogd");
    if (!t)
        return;
    unsigned long flags = spin_lock_irq(&klog_lock);
    s_klog_thread = t;
    spin_unlock_irq(&klog_lock, flags);
}

struct thread *klog_thread(void)
{
    unsigned long flags = spin_lock_irq(&klog_lock);
    struct thread *t = s_klog_thread;
    spin_unlock_irq(&klog_lock, flags);
    return t;
}

void klog_restart_if_dead(void)
{
    unsigned long flags = spin_lock_irq(&klog_lock);
    if (s_klog_thread && s_klog_thread->state == THREAD_ZOMBIE)
        s_klog_thread = 0;
    spin_unlock_irq(&klog_lock, flags);
    klog_start_thread();
}

uint64_t klog_progress_seq(void)
{
    return __atomic_load_n(&s_klog_seq, __ATOMIC_RELAXED);
}

int klog_is_ready(void)
{
    return klog_ready;
}

void klog_ring_snapshot(char *dst, size_t cap, size_t *len_out)
{
    if (!dst || cap == 0) {
        if (len_out)
            *len_out = 0;
        return;
    }
    /* Lockless: bugcheck calls this after other CPUs are stopped (or
     * solo), and tolerates a torn tail. */
    size_t prod = klog_prod;
    size_t avail = prod > KLOG_RING ? KLOG_RING : prod;
    size_t n = avail < cap ? avail : cap;
    size_t start = prod - n;
    for (size_t i = 0; i < n; i++)
        dst[i] = klog_ring[(start + i) & (KLOG_RING - 1)];
    if (len_out)
        *len_out = n;
}

void kernel_panic(const char *msg)
{
    /* The bugcheck subsystem owns the terminal sequence now: capture,
     * serial report (bypassing the printk lock below), screen, halt.
     * The old body printed twice and flushed the ring to the log file
     * under the VFS mutex -- both unsafe from arbitrary fault contexts. */
    bugcheck_fatal(AX_BUGCHECK_PANIC, msg ? msg : "(no message)", "kernel",
                   "kernel_panic");
}
