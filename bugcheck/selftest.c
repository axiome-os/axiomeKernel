#include "bugcheck.h"
#include "sched.h"
#include "string.h"
#include "printk.h"
#include "mutex.h"

/* Deliberate-fault trigger for QEMU/manual bugcheck verification:
 *
 *   bugtest=panic   bugcheck_fatal(AX_BUGCHECK_PANIC, ...)
 *   bugtest=div0    kernel divide-by-zero (#DE in ring 0)
 *
 * The token's presence is the opt-in (boot config is trusted). Spawns a
 * thread that waits a few seconds -- long enough for
 * the boot splash/desktop to come up -- then faults. The thread is a
 * kernel thread, so div0 exercises the kernel-exception bugcheck path
 * (vector 0, code 0x1000) rather than the user-signal path. */

enum bugtest_mode { BUGTEST_NONE = 0, BUGTEST_PANIC, BUGTEST_DIV0, BUGTEST_WARN,
                    BUGTEST_HUNG, BUGTEST_LOCKCYCLE };

static enum bugtest_mode parse_mode(const char *cmdline)
{
    if (!cmdline)
        return BUGTEST_NONE;
    const char *p = cmdline;
    while (*p) {
        while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')
            p++;
        const char *start = p;
        while (*p && *p != ' ' && *p != '\t' && *p != '\n' && *p != '\r')
            p++;
        size_t len = (size_t)(p - start);
        const char *prefix = "bugtest=";
        size_t plen = 8;
        if (len > plen && strncmp(start, prefix, plen) == 0) {
            const char *v = start + plen;
            size_t vlen = len - plen;
            if (vlen == 5 && strncmp(v, "panic", 5) == 0)
                return BUGTEST_PANIC;
            if (vlen == 4 && strncmp(v, "div0", 4) == 0)
                return BUGTEST_DIV0;
            if (vlen == 4 && strncmp(v, "warn", 4) == 0)
                return BUGTEST_WARN;
            if (vlen == 4 && strncmp(v, "hung", 4) == 0)
                return BUGTEST_HUNG;
            if (vlen == 9 && strncmp(v, "lockcycle", 9) == 0)
                return BUGTEST_LOCKCYCLE;
            return BUGTEST_NONE;
        }
    }
    return BUGTEST_NONE;
}

static void bugtest_main(void *arg)
{
    enum bugtest_mode mode = (enum bugtest_mode)(uintptr_t)arg;
    sched_sleep_ns(3000000000ULL);
    if (mode == BUGTEST_LOCKCYCLE) {
        /* Deliberate lock-order inversion (debug=1 lockdep-lite):
         * A->B then B->A. The second nesting must warn about the cycle.
         * Everything is released again; the boot otherwise continues. */
        static spinlock_t lock_a = SPINLOCK_INIT;
        static spinlock_t lock_b = SPINLOCK_INIT;
        spin_lock(&lock_a);
        spin_lock(&lock_b);
        spin_unlock(&lock_b);
        spin_unlock(&lock_a);
        spin_lock(&lock_b);
        spin_lock(&lock_a);
        spin_unlock(&lock_a);
        spin_unlock(&lock_b);
        printk("bugtest: lockcycle sequences done\n");
        sched_exit(0);
    }
    if (mode == BUGTEST_HUNG) {
        /* Deliberate self-deadlock: blocks on its own mutex forever.
         * The hung-task detector (warn-only by default) should flag
         * this thread after hungtask.timeout; boot otherwise continues. */
        static mutex_t self_deadlock = MUTEX_INIT;
        mutex_lock(&self_deadlock);
        mutex_lock(&self_deadlock);
        sched_exit(0);
    }
    if (mode == BUGTEST_WARN) {
        WARN_ON(1); /* deliberate: prints WARNING + trace, boot continues */
        sched_exit(0);
    }
    if (mode == BUGTEST_DIV0) {
        __asm__ volatile("mov $7, %%eax; xor %%ecx, %%ecx; div %%ecx"
                         ::: "rax", "rcx", "rdx");
    }
    bugcheck_fatal(AX_BUGCHECK_PANIC, "deliberate bugtest=panic",
                   "bugcheck", "selftest");
}

void bugcheck_selftest_start(const char *cmdline)
{
    enum bugtest_mode mode = parse_mode(cmdline);
    if (mode == BUGTEST_NONE)
        return;
    sched_spawn(bugtest_main, (void *)(uintptr_t)mode, "bugtest");
}
