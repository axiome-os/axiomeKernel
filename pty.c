/* kernel/pty.c — pseudoterminal pairs (/devices/ptmx + /devices/ptsN).
 *
 * A master fd (terminal emulator side) talks to a slave fd (child
 * stdin/stdout side). The slave behaves like a TTY: canonical mode with
 * echo/backspace/Ctrl-C->SIGINT by default, raw pass-through when
 * ICANON is cleared via PTY_IOC_SETTERM. Output post-processing maps
 * NL to CR-NL. Routing happens in syscall.c (fd priv encoding in
 * pty.h); the dev_ops here are stubs like axw_dev's.
 *
 * Blocking reads follow the pipe pattern: one waiter per direction,
 * woken on enqueue/close, EINTR when a signal is pending. Writes never
 * block: a full queue yields a short count and callers retry. */

#include "pty.h"
#include "pty_abi.h"
#include "driver.h"
#include "slab.h"
#include "printk.h"
#include "string.h"
#include "spinlock.h"
#include "sched.h"
#include "syscall.h"
#include "signal.h"
#include <stddef.h>

#define PTY_IN_CAP   4096
#define PTY_OUT_CAP  8192
#define PTY_LINE_MAX 512

struct pty_slot {
    int allocated;    /* claimed by a ptmx open */
    int master_refs;  /* open master fds (fork copies count) */
    int slave_refs;   /* open slave fds (fork/dup copies count) */
    spinlock_t lock;
    uint8_t in[PTY_IN_CAP];     /* master -> slave (post-line-discipline) */
    int in_head, in_count;
    uint8_t out[PTY_OUT_CAP];   /* slave -> master */
    int out_head, out_count;
    char line[PTY_LINE_MAX];    /* canonical assembly buffer */
    int line_len;
    int last_out_cr;
    uint32_t iflag, oflag;
    uint16_t rows, cols;
    int fg_pid;    /* current foreground pid for ISIG (^C) routing */
    int shell_pid; /* session leader set via PTY_IOC_SETFG (master side) */
    struct thread *wait_slave_reader;
    struct thread *wait_master_reader;
};

static struct pty_slot g_ptys[PTY_MAX_SLOTS];

static void slot_reset(struct pty_slot *s)
{
    memset(s->in, 0, sizeof(s->in));
    memset(s->out, 0, sizeof(s->out));
    memset(s->line, 0, sizeof(s->line));
    s->in_head = s->in_count = 0;
    s->out_head = s->out_count = 0;
    s->line_len = 0;
    s->last_out_cr = 0;
    s->iflag = PTY_DEFAULT_IFLAG;
    s->oflag = PTY_DEFAULT_OFLAG;
    s->rows = 24;
    s->cols = 80;
    s->fg_pid = 0;
    s->shell_pid = 0;
    s->wait_slave_reader = 0;
    s->wait_master_reader = 0;
}

int pty_alloc_master(void)
{
    for (int i = 0; i < PTY_MAX_SLOTS; i++)
    {
        struct pty_slot *s = &g_ptys[i];
        unsigned long f = spin_lock_irq(&s->lock);
        if (!s->allocated)
        {
            slot_reset(s);
            s->allocated = 1;
            s->master_refs = 1;
            s->slave_refs = 0;
            spin_unlock_irq(&s->lock, f);
            return i;
        }
        spin_unlock_irq(&s->lock, f);
    }
    return -1;
}

void pty_ref(int idx, int is_master)
{
    struct pty_slot *s;
    if (idx < 0 || idx >= PTY_MAX_SLOTS)
        return;
    s = &g_ptys[idx];
    {
        unsigned long f = spin_lock_irq(&s->lock);
        if (is_master)
            s->master_refs++;
        else
            s->slave_refs++;
        spin_unlock_irq(&s->lock, f);
    }
}

void pty_close_master(int idx)
{
    struct pty_slot *s;
    struct thread *wake = 0;
    if (idx < 0 || idx >= PTY_MAX_SLOTS)
        return;
    s = &g_ptys[idx];
    {
        unsigned long f = spin_lock_irq(&s->lock);
        if (s->master_refs > 0)
            s->master_refs--;
        if (s->master_refs == 0)
        {
            wake = s->wait_slave_reader;
            s->wait_slave_reader = 0;
            if (s->slave_refs == 0)
                s->allocated = 0;
        }
        spin_unlock_irq(&s->lock, f);
    }
    if (wake)
        sched_wake(wake);
}

int pty_open_slave(int idx)
{
    struct pty_slot *s;
    int ok;
    if (idx < 0 || idx >= PTY_MAX_SLOTS)
        return -1;
    s = &g_ptys[idx];
    {
        unsigned long f = spin_lock_irq(&s->lock);
        ok = s->allocated;
        if (ok)
            s->slave_refs++;
        spin_unlock_irq(&s->lock, f);
    }
    return ok ? 0 : -1;
}

void pty_close_slave(int idx)
{
    struct pty_slot *s;
    struct thread *wake = 0;
    if (idx < 0 || idx >= PTY_MAX_SLOTS)
        return;
    s = &g_ptys[idx];
    {
        unsigned long f = spin_lock_irq(&s->lock);
        if (s->slave_refs > 0)
            s->slave_refs--;
        if (s->slave_refs == 0)
        {
            wake = s->wait_master_reader;
            s->wait_master_reader = 0;
            if (s->master_refs == 0)
                s->allocated = 0;
        }
        spin_unlock_irq(&s->lock, f);
    }
    if (wake)
        sched_wake(wake);
}

/* Enqueue one byte into a ring; caller holds the slot lock. */
static int ring_put(uint8_t *ring, int cap, int *head, int *count, uint8_t b)
{
    if (*count >= cap)
        return 0;
    ring[(*head + *count) % cap] = b;
    (*count)++;
    return 1;
}

static size_t ring_get(uint8_t *ring, int cap, int *head, int *count,
                       uint8_t *dst, size_t len)
{
    size_t n = 0;
    while (n < len && *count > 0)
    {
        dst[n++] = ring[*head];
        *head = (*head + 1) % cap;
        (*count)--;
    }
    return n;
}

/* Blocking-reader core shared by both directions. peer_open is a
 * snapshot taken under lock by the caller loop. */
int pty_pending(int idx, int is_master)
{
    if (idx < 0 || idx >= PTY_MAX_SLOTS)
        return 0;
    struct pty_slot *s = &g_ptys[idx];
    unsigned long f = spin_lock_irq(&s->lock);
    int pending = is_master ? (s->out_count > 0 || s->slave_refs == 0)
                            : (s->in_count > 0 || s->master_refs == 0);
    spin_unlock_irq(&s->lock, f);
    return pending;
}

long pty_read_master(int idx, void *buf, size_t len, int nonblock)
{
    struct pty_slot *s;
    struct thread *me;
    if (idx < 0 || idx >= PTY_MAX_SLOTS || !buf)
        return -1;
    s = &g_ptys[idx];
    me = sched_current();
    for (;;)
    {
        unsigned long f;
        if (me && (me->sig_pending & ~me->sig_mask))
        {
            /* EINTR: drop our waiter registration first. Leaving it
               behind made a later wake dereference this thread after
               it exited (sched_wake page fault from axterm cleanup). */
            f = spin_lock_irq(&s->lock);
            if (s->wait_master_reader == me)
                s->wait_master_reader = 0;
            spin_unlock_irq(&s->lock, f);
            return -4;
        }
        f = spin_lock_irq(&s->lock);
        if (s->out_count > 0)
        {
            size_t n = ring_get(s->out, PTY_OUT_CAP, &s->out_head,
                                &s->out_count, (uint8_t *)buf, len);
            spin_unlock_irq(&s->lock, f);
            return (long)n;
        }
        if (s->slave_refs == 0)
        {
            if (s->wait_master_reader == me)
                s->wait_master_reader = 0;
            spin_unlock_irq(&s->lock, f);
            return 0; /* EOF: slave gone */
        }
        if (nonblock)
        {
            spin_unlock_irq(&s->lock, f);
            return -11; /* EAGAIN */
        }
        s->wait_master_reader = me;
        me->blocked_on = "pty";
        sched_prepare_block();
        spin_unlock_irq(&s->lock, f);
        sched_suspend_preblocked();
    }
}

long pty_read_slave(int idx, void *buf, size_t len, int nonblock)
{
    struct pty_slot *s;
    struct thread *me;
    if (idx < 0 || idx >= PTY_MAX_SLOTS || !buf)
        return -1;
    s = &g_ptys[idx];
    me = sched_current();
    for (;;)
    {
        unsigned long f;
        if (me && (me->sig_pending & ~me->sig_mask))
        {
            /* EINTR: drop our waiter registration (see master side). */
            f = spin_lock_irq(&s->lock);
            if (s->wait_slave_reader == me)
                s->wait_slave_reader = 0;
            spin_unlock_irq(&s->lock, f);
            return -4;
        }
        f = spin_lock_irq(&s->lock);
        if (s->in_count > 0)
        {
            size_t n = ring_get(s->in, PTY_IN_CAP, &s->in_head,
                                &s->in_count, (uint8_t *)buf, len);
            spin_unlock_irq(&s->lock, f);
            return (long)n;
        }
        if (s->master_refs == 0)
        {
            if (s->wait_slave_reader == me)
                s->wait_slave_reader = 0;
            spin_unlock_irq(&s->lock, f);
            return 0; /* EOF: master gone */
        }
        if (nonblock)
        {
            spin_unlock_irq(&s->lock, f);
            return -11; /* EAGAIN */
        }
        s->wait_slave_reader = me;
        me->blocked_on = "pty";
        sched_prepare_block();
        spin_unlock_irq(&s->lock, f);
        sched_suspend_preblocked();
    }
}

/* Caller holds slot lock. Echo goes through the output ring. */
static void pty_echo_locked(struct pty_slot *s, uint8_t b)
{
    ring_put(s->out, PTY_OUT_CAP, &s->out_head, &s->out_count, b);
}

static void pty_flush_line_locked(struct pty_slot *s, struct thread **wake)
{
    for (int i = 0; i < s->line_len; i++)
        ring_put(s->in, PTY_IN_CAP, &s->in_head, &s->in_count,
                 (uint8_t)s->line[i]);
    s->line_len = 0;
    *wake = s->wait_slave_reader;
    s->wait_slave_reader = 0;
}

long pty_write_master(int idx, const void *buf, size_t len)
{
    struct pty_slot *s;
    const uint8_t *p = (const uint8_t *)buf;
    size_t done = 0;
    struct thread *wake_reader = 0;
    struct thread *sig_target = 0;
    if (idx < 0 || idx >= PTY_MAX_SLOTS || !buf)
        return -1;
    s = &g_ptys[idx];
    {
        unsigned long f = spin_lock_irq(&s->lock);
        for (size_t i = 0; i < len; i++)
        {
            uint8_t b = p[i];
            done++;
            /* ISIG is independent of canonical mode (POSIX): Ctrl-C
               raises SIGINT on the foreground pid (or the blocked slave
               reader) and is never delivered as a byte. Terminals run
               raw+ISIG and do their own echo/editing. */
            if (b == 3 && (s->iflag & PTY_IFLAG_ISIG))
            {
                if (s->fg_pid > 0)
                    sig_target = sched_find_by_pid_held(s->fg_pid);
                if (!sig_target)
                {
                    sig_target = s->wait_slave_reader;
                    if (sig_target)
                        sched_thread_get(sig_target);
                    s->wait_slave_reader = 0;
                }
                else if (s->wait_slave_reader == sig_target)
                {
                    /* fg reader woken for the signal: unregister it now
                       (mirrors tty.c Ctrl-C handling) so no later wake
                       can dereference it after it EINTRs out and exits. */
                    s->wait_slave_reader = 0;
                }
                s->line_len = 0;
                continue;
            }
            if (s->iflag & PTY_IFLAG_ICANON)
            {
                if (b == '\r' && (s->iflag & PTY_IFLAG_ICRNL))
                    b = '\n';
                if (b == '\n')
                {
                    if (s->line_len < PTY_LINE_MAX - 1)
                        s->line[s->line_len++] = '\n';
                    if (s->iflag & PTY_IFLAG_ECHO)
                        pty_echo_locked(s, '\n');
                    pty_flush_line_locked(s, &wake_reader);
                }
                else if (b == '\b' || b == 0x7F)
                {
                    if (s->line_len > 0)
                    {
                        s->line_len--;
                        if (s->iflag & PTY_IFLAG_ECHO)
                        {
                            pty_echo_locked(s, '\b');
                            pty_echo_locked(s, ' ');
                            pty_echo_locked(s, '\b');
                        }
                    }
                }
                else if (b == 4) /* Ctrl-D: flush partial line (EOF-ish) */
                {
                    if (s->line_len > 0)
                        pty_flush_line_locked(s, &wake_reader);
                }
                else if (b >= 0x20 || b == '\t')
                {
                    if (s->line_len < PTY_LINE_MAX - 1)
                    {
                        s->line[s->line_len++] = (char)b;
                        if (s->iflag & PTY_IFLAG_ECHO)
                            pty_echo_locked(s, b);
                    }
                }
                /* other control bytes dropped in canonical mode */
            }
            else
            {
                if (ring_put(s->in, PTY_IN_CAP, &s->in_head, &s->in_count, b))
                {
                    wake_reader = s->wait_slave_reader;
                    s->wait_slave_reader = 0;
                }
            }
        }
        spin_unlock_irq(&s->lock, f);
    }
    if (sig_target)
    {
        __atomic_fetch_or(&sig_target->sig_pending, (1ULL << SIGINT),
                          __ATOMIC_RELEASE);
        sched_wake(sig_target);
        sched_thread_put(sig_target);
    }
    if (wake_reader)
        sched_wake(wake_reader);
    /* Master-reader wake for echo bytes queued during input. */
    {
        struct thread *wm;
        unsigned long f = spin_lock_irq(&s->lock);
        wm = s->wait_master_reader;
        s->wait_master_reader = 0;
        spin_unlock_irq(&s->lock, f);
        if (wm)
            sched_wake(wm);
    }
    return (long)done;
}

long pty_write_slave(int idx, const void *buf, size_t len)
{
    struct pty_slot *s;
    const uint8_t *p = (const uint8_t *)buf;
    size_t done = 0;
    struct thread *wake = 0;
    if (idx < 0 || idx >= PTY_MAX_SLOTS || !buf)
        return -1;
    s = &g_ptys[idx];
    {
        unsigned long f = spin_lock_irq(&s->lock);
        for (size_t i = 0; i < len; i++)
        {
            uint8_t b = p[i];
            if ((s->oflag & PTY_OFLAG_OPOST) && (s->oflag & PTY_OFLAG_ONLCR) &&
                b == '\n' && !s->last_out_cr)
            {
                if (!ring_put(s->out, PTY_OUT_CAP, &s->out_head,
                              &s->out_count, '\r'))
                    break;
            }
            if (!ring_put(s->out, PTY_OUT_CAP, &s->out_head, &s->out_count, b))
                break;
            s->last_out_cr = (b == '\r');
            done++;
        }
        if (done > 0)
        {
            wake = s->wait_master_reader;
            s->wait_master_reader = 0;
        }
        spin_unlock_irq(&s->lock, f);
    }
    if (wake)
        sched_wake(wake);
    return (long)done;
}

long pty_ioctl(int idx, int is_master, uint32_t op, void *arg)
{
    struct pty_slot *s;
    (void)is_master;
    if (idx < 0 || idx >= PTY_MAX_SLOTS)
        return -1;
    s = &g_ptys[idx];
    switch (op)
    {
    case 0x5401:; /* TCGETS: isatty probe passes arg == NULL */
    {
        struct pty_termios t;
        if (!arg)
            return 0;
        {
            unsigned long f = spin_lock_irq(&s->lock);
            t.iflag = s->iflag;
            t.oflag = s->oflag;
            t.rows = s->rows;
            t.cols = s->cols;
            t.pad = 0;
            spin_unlock_irq(&s->lock, f);
        }
        return copy_to_user(arg, &t, sizeof(t)) < 0 ? -14 : 0;
    }
    case PTY_IOC_GETTERM:
    {
        struct pty_termios t;
        unsigned long f = spin_lock_irq(&s->lock);
        t.iflag = s->iflag;
        t.oflag = s->oflag;
        t.rows = s->rows;
        t.cols = s->cols;
        t.pad = 0;
        spin_unlock_irq(&s->lock, f);
        if (!arg)
            return -14;
        return copy_to_user(arg, &t, sizeof(t)) < 0 ? -14 : 0;
    }
    case PTY_IOC_SETTERM:
    {
        struct pty_termios t;
        if (!arg || copy_from_user(&t, arg, sizeof(t)) < 0)
            return -14;
        {
            unsigned long f = spin_lock_irq(&s->lock);
            s->iflag = t.iflag;
            s->oflag = t.oflag;
            if (t.rows) s->rows = t.rows;
            if (t.cols) s->cols = t.cols;
            spin_unlock_irq(&s->lock, f);
        }
        return 0;
    }
    case TIOCGWINSZ_AX:
    {
        struct pty_winsz w;
        unsigned long f = spin_lock_irq(&s->lock);
        w.rows = s->rows;
        w.cols = s->cols;
        w.x = 0;
        w.y = 0;
        spin_unlock_irq(&s->lock, f);
        if (!arg)
            return -14;
        return copy_to_user(arg, &w, sizeof(w)) < 0 ? -14 : 0;
    }
    case TIOCSWINSZ_AX:
    {
        struct pty_winsz w;
        if (!arg || copy_from_user(&w, arg, sizeof(w)) < 0)
            return -14;
        if (w.rows == 0 || w.cols == 0)
            return -22;
        {
            unsigned long f = spin_lock_irq(&s->lock);
            s->rows = w.rows;
            s->cols = w.cols;
            spin_unlock_irq(&s->lock, f);
        }
        return 0;
    }
    case PTY_IOC_GETIDX:
    {
        int v = idx;
        if (!arg)
            return -14;
        return copy_to_user(arg, &v, sizeof(v)) < 0 ? -14 : 0;
    }
    case PTY_IOC_SETFG:
        /* Foreground routing is a master-side operation: any holder
           of the (world-openable) slave fd could otherwise redirect
           Ctrl-C SIGINT delivery for the session. */
        if (!is_master)
            return -1;
        {
            unsigned long f = spin_lock_irq(&s->lock);
            s->fg_pid = (int)(uintptr_t)arg;
            s->shell_pid = (int)(uintptr_t)arg;
            spin_unlock_irq(&s->lock, f);
        }
        return 0;
    default:
        return -22;
    }
}

/* SYS_SETFG routing: a shell calls sys_setfg(child) around waitpid and
 * sys_setfg(0) afterwards. If the caller is a PTY session leader (its
 * pid was recorded via PTY_IOC_SETFG from the master side), mirror the
 * foreground into its slot so ISIG ^C reaches the right process.
 * Returns 1 when a slot matched. */
int pty_setfg_from_shell(int caller_pid, int fg_pid)
{
    if (caller_pid <= 0)
        return 0;
    for (int i = 0; i < PTY_MAX_SLOTS; i++)
    {
        struct pty_slot *s = &g_ptys[i];
        unsigned long f = spin_lock_irq(&s->lock);
        if (s->shell_pid == caller_pid)
        {
            s->fg_pid = fg_pid > 0 ? fg_pid : caller_pid;
            spin_unlock_irq(&s->lock, f);
            return 1;
        }
        spin_unlock_irq(&s->lock, f);
    }
    return 0;
}

/* ---- device registration (/devices/ptmx, /devices/pts0..3) ---- */

static long pty_dev_read_stub(struct device *d, uint64_t off, void *buf, size_t len)
{
    (void)d; (void)off; (void)buf; (void)len;
    return -1; /* routing is done in sys_read/sys_write via fd priv */
}

static long pty_dev_write_stub(struct device *d, uint64_t off, const void *buf, size_t len)
{
    (void)d; (void)off; (void)buf; (void)len;
    return -1;
}

static struct dev_ops pty_ops = { .read = pty_dev_read_stub, .write = pty_dev_write_stub };

static void pty_register(const char *name, uint32_t minor)
{
    struct device *d;
    size_t i;
    if (device_find(name))
        return;
    d = (struct device *)kmalloc(sizeof(struct device));
    if (!d)
        return;
    memset(d, 0, sizeof(*d));
    for (i = 0; name[i] && i < 31; i++)
        d->name[i] = name[i];
    d->major = PTY_MAJOR;
    d->minor = minor;
    d->type = DEV_CHAR;
    d->ops = pty_ops;
    device_register(d);
}

void pty_init(void)
{
    static const char *slave_names[PTY_MAX_SLOTS] = {
        "pts0", "pts1", "pts2", "pts3"
    };
    for (int i = 0; i < PTY_MAX_SLOTS; i++)
    {
        g_ptys[i].lock.locked = 0;
        slot_reset(&g_ptys[i]);
        g_ptys[i].allocated = 0;
        g_ptys[i].master_refs = 0;
        g_ptys[i].slave_refs = 0;
    }
    pty_register("ptmx", 0);
    for (int i = 0; i < PTY_MAX_SLOTS; i++)
        pty_register(slave_names[i], (uint32_t)(i + 1));
    printk("DRV: ptmx -> /devices/ptmx (pseudoterminals)\n");
}
