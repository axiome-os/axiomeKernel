#include "tty.h"
#include "serial.h"
#include "framebuffer.h"
#include "printk.h"
#include "spinlock.h"
#include "sched.h"
#include "signal.h"
#include "security.h"

#define TTY_LINE_MAX 512
#define TTY_CTRL_C   3

static spinlock_t tty_lock = SPINLOCK_INIT;
static char tty_line[TTY_LINE_MAX];
static int  tty_len;
static int  tty_pos;
static int  tty_ready;

/* Thread blocked in tty_read_char_blocked() waiting for input. Woken when a
   line completes or when Ctrl-C arrives (issue #28 / #30). */
static struct thread *tty_wait_read;

/* Foreground child pid set by the shell around waitpid: Ctrl-C signals
   it instead of the (nonexistent) blocked reader, so a foreground
   command like `cat /dev/urandom` can be interrupted. */
static int tty_fg_pid;

void tty_set_fg(int pid)
{
    tty_fg_pid = pid;
}

/* Escape sequence buffer for arrow keys - we send them as raw bytes to userspace */
static char esc_buffer[16];
static int esc_pos = 0;

void tty_init(void)
{
    tty_len = 0;
    tty_pos = 0;
    tty_ready = 0;
    esc_pos = 0;
}

static void tty_echo(char c)
{
    console_putchar(c);
}

/* Send an escape sequence to userspace */
static void send_escape(const char *seq)
{
    while (*seq) {
        if (tty_len < TTY_LINE_MAX - 1) {
            tty_line[tty_len++] = *seq;
        }
        seq++;
    }
    tty_ready = 1;
}

void tty_input_char(int c)
{
    unsigned long flags = spin_lock_irq(&tty_lock);

    /* Ctrl-C: raise SIGINT on the blocked reader (and any process waiting on
       this tty) instead of buffering the byte (issue #30). */
    if (c == TTY_CTRL_C)
    {
        /* Prefer the shell's foreground child (set around waitpid);
           fall back to the blocked tty reader (shell at prompt). */
        struct thread *r = 0;
        int held = 0;
        if (tty_fg_pid > 0)
        {
            r = sched_find_by_pid_held(tty_fg_pid);
            held = r != 0;
        }
        if (!r && tty_wait_read)
        {
            r = tty_wait_read;
            sched_thread_get(r);
            held = 1;
        }
        if (r && r != (struct thread *)0)
            sched_kill_thread(r, SIGINT);   /* pending + wake + IPI */
        if (r == tty_wait_read)
            tty_wait_read = 0;
        spin_unlock_irq(&tty_lock, flags);
        if (held)
            sched_thread_put(r);
        return;
    }

    /* Handle special key codes */
    if (c >= 0x100) {
        /* Arrow keys and special keys - send as escape sequences */
        switch (c) {
        case TTY_KEY_UP:    send_escape("\033[A"); break;
        case TTY_KEY_DOWN:  send_escape("\033[B"); break;
        case TTY_KEY_RIGHT: send_escape("\033[C"); break;
        case TTY_KEY_LEFT:  send_escape("\033[D"); break;
        case TTY_KEY_HOME:  send_escape("\033[H"); break;
        case TTY_KEY_END:   send_escape("\033[F"); break;
        case TTY_KEY_PGUP:  send_escape("\033[5~"); break;
        case TTY_KEY_PGDN:  send_escape("\033[6~"); break;
        case TTY_KEY_INSERT: send_escape("\033[2~"); break;
        case TTY_KEY_DELETE: send_escape("\033[3~"); break;
        default: break;
        }
        /* Escape sequences set tty_ready in send_escape but never woke
           the reader (the newline path does): an arrow key at a blocked
           prompt hung the reader until the next Enter. */
        if (tty_wait_read)
        {
            sched_wake(tty_wait_read);
            tty_wait_read = 0;
        }
        spin_unlock_irq(&tty_lock, flags);
        return;
    }

    if (c == '\r' || c == '\n')
    {
        if (tty_len < TTY_LINE_MAX - 1)
            tty_line[tty_len++] = '\n';
        tty_echo('\n');
        tty_ready = 1;
        if (tty_wait_read)
        {
            sched_wake(tty_wait_read);
            tty_wait_read = 0;
        }
    }
    else if (c == '\b' || c == 0x7F)
    {
        if (tty_len > 0 && tty_line[tty_len - 1] != '\n')
        {
            /* Delete the whole last UTF-8 sequence (one cell in the
               fixed-width phase-1 font), not just one byte. Walk back
               over continuation bytes to find the sequence's lead byte. */
            int start = tty_len - 1;
            while (start > 0 &&
                   (unsigned char)tty_line[start] >= 0x80 &&
                   (unsigned char)tty_line[start] <= 0xBF)
                start--;
            tty_len = start;
            tty_echo('\b');
            tty_echo(' ');
            tty_echo('\b');
        }
    }
    /* Accept any printable-range byte (ASCII 0x20-0x7E and UTF-8 lead /
       continuation bytes 0x80-0xFF) so multibyte input is buffered and
       echoed transparently. DEL is not stored. */
    else if (c >= 0x20 && c != 0x7F)
    {
        if (tty_len < TTY_LINE_MAX - 1)
        {
            tty_line[tty_len++] = c;
            tty_echo(c);
        }
    }

    spin_unlock_irq(&tty_lock, flags);
}

int tty_input_pending(void)
{
    int r;
    unsigned long flags = spin_lock_irq(&tty_lock);
    r = tty_ready;
    spin_unlock_irq(&tty_lock, flags);
    return r;
}

int tty_read_char(char *c)
{
    unsigned long flags = spin_lock_irq(&tty_lock);
    if (!tty_ready)
    {
        spin_unlock_irq(&tty_lock, flags);
        return 0;
    }
    *c = tty_line[tty_pos++];
    if (tty_pos >= tty_len)
    {
        tty_ready = 0;
        tty_len = 0;
        tty_pos = 0;
    }
    spin_unlock_irq(&tty_lock, flags);
    return 1;
}

/* Blocking line read (issue #28). Suspends the current thread until a full
   line is available. Returns 1 for a byte read, -EINTR if Ctrl-C pending.
   The null thread guard means kernel threads never block here. */
int tty_read_char_blocked(char *c)
{
    struct thread *self = sched_current();
    if (!self)
        return 0;

    for (;;)
    {
        if (self->sig_pending & (1ULL << SIGINT))
        {
            /* EINTR: unregister before returning, or a later tty wake
               dereferences this thread after it has exited. */
            unsigned long flags = spin_lock_irq(&tty_lock);
            if (tty_wait_read == self)
                tty_wait_read = 0;
            spin_unlock_irq(&tty_lock, flags);
            return -EINTR;   /* signal delivered; let the syscall path handle it */
        }

        unsigned long flags = spin_lock_irq(&tty_lock);
        if (tty_ready)
        {
            *c = tty_line[tty_pos++];
            if (tty_pos >= tty_len)
            {
                tty_ready = 0;
                tty_len = 0;
                tty_pos = 0;
            }
            spin_unlock_irq(&tty_lock, flags);
            return 1;
        }
        tty_wait_read = self;
        /* Mark BLOCKED while still holding tty_lock (lock order
           tty -> rq, matching tty_input_char's wake path), then drop
           the lock and suspend: if input raced in during the window,
           the waker flips us READY under the rq lock and
           sched_suspend_preblocked() returns immediately instead of
           sleeping through a completed line. */
        if (self)
            self->blocked_on = "tty-read";
        sched_prepare_block();
        spin_unlock_irq(&tty_lock, flags);
        sched_suspend_preblocked();
    }
}
