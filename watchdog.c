#include "watchdog.h"
#include "debugmode.h"
#include "clock.h"
#include "cpu.h"
#include "sched.h"
#include "printk.h"
#include "string.h"
#include "arch_mmu.h"
#include "pmm.h"
#include "oom_policy.h"
#include "signal.h"
#include "bugcheck/bugcheck.h"
#include "lockdebug.h"
#include "framebuffer.h"

/* Watchdog thread: heartbeat stall, per-CPU tick stall, hung-task scan.
 * Warn-only unless the matching *.panic=1 knob is set -- a false
 * positive that bugchecks a healthy box is worse than a missed warning.
 * This thread itself must never block indefinitely on the things it
 * checks: it only reads atomics/thread snapshots and sleeps on a timer. */

static volatile uint64_t s_hb_seq;
static unsigned long s_stall_warnings;
static unsigned long s_hung_warnings;
static unsigned long s_oom_kills;
static unsigned long s_wd_timeouts;

void watchdog_heartbeat(void)
{
    __atomic_add_fetch(&s_hb_seq, 1, __ATOMIC_RELAXED);
}

unsigned long watchdog_stall_warnings(void)
{
    return s_stall_warnings;
}

unsigned long watchdog_hung_warnings(void)
{
    return s_hung_warnings;
}

unsigned long watchdog_oom_kills(void)
{
    return s_oom_kills;
}

unsigned long watchdog_timeouts(void)
{
    return s_wd_timeouts;
}

uint64_t watchdog_heartbeat_seq(void)
{
    return __atomic_load_n(&s_hb_seq, __ATOMIC_RELAXED);
}

/* ---- helpers ---- */

static int reason_is(const char *r, const char *want)
{
    return r && strcmp(r, want) == 0;
}

static int name_is(const struct thread *t, const char *want)
{
    size_t i = 0;
    while (want[i] && t->name[i] == want[i])
        i++;
    return want[i] == '\0' && t->name[i] == '\0';
}

static int is_kernel_thread(const struct thread *t)
{
    return t->mmu != 0 && t->mmu == mmu_kernel_root();
}

/* Interruptible I/O waits legitimately block forever (a daemon reading
 * a tty/pipe). Only uninterruptible kernel waits are hung candidates:
 * mutex contention (any thread), and generic kernel waits by kernel
 * threads. User threads parked in kernel-suspend on IPC/pipes are
 * normal and excluded. */
static int hung_candidate(const struct thread *t, uint64_t now,
                          uint64_t timeout_ns)
{
    if (t->state != THREAD_BLOCKED)
        return 0;
    if (t->sleep_deadline_ns != 0)
        return 0; /* timed sleep, not hung */
    uint64_t since = t->blocked_since_ns;
    if (since == 0 || since > now || now - since < timeout_ns)
        return 0;
    if (t->blocked_warned_since == since)
        return 0; /* already warned for this blocking episode */
    if (name_is(t, "fbflush") || name_is(t, "watchdog") ||
        name_is(t, "idle"))
        return 0;
    const char *r = t->blocked_on;
    if (!r)
        return 0;
    if (reason_is(r, "sleep") || reason_is(r, "tty-read") ||
        reason_is(r, "pty") || reason_is(r, "pipe-read") ||
        reason_is(r, "pipe-write") || reason_is(r, "fbflush"))
        return 0;
    if (reason_is(r, "mutex"))
        return 1;
    if ((reason_is(r, "kernel-suspend") || reason_is(r, "kernel-wait")) &&
        is_kernel_thread(t))
        return 1;
    return 0;
}

struct hung_hit {
    struct thread *t;
    int pid;
    char name[16];
    const char *reason;
    uint64_t since;
    uint64_t rsp;
    uint64_t stack_base;
};

static void hung_scan_cb(struct thread *t, void *arg)
{
    struct hung_hit *hit = (struct hung_hit *)arg;
    if (hit->t)
        return; /* one per scan; the warned_since stamp rotates the rest */
    /* Re-read the clock per thread: the scan itself may take a while on
     * a loaded system, and stale `now` only delays detection by one cycle. */
    if (!hung_candidate(t, clock_mono_ns(),
                        (uint64_t)kernel_hungtask_timeout_sec() * 1000000000ULL))
        return;
    hit->t = t;
    hit->pid = t->pid;
    size_t i = 0;
    while (i < sizeof(hit->name) - 1 && t->name[i]) {
        hit->name[i] = t->name[i];
        i++;
    }
    hit->name[i] = '\0';
    hit->reason = t->blocked_on;
    hit->since = t->blocked_since_ns;
    hit->rsp = t->rsp;
    hit->stack_base = (uint64_t)(uintptr_t)t->stack_base;
}

struct msg_sink {
    char *buf;
    size_t cap;
    size_t len;
};

static void msg_putc(void *arg, char c)
{
    struct msg_sink *s = (struct msg_sink *)arg;
    if (s->len + 1 < s->cap) {
        s->buf[s->len++] = c;
        s->buf[s->len] = '\0';
    }
}

static void hung_report(struct hung_hit *hit, uint64_t now)
{
    unsigned long secs = (unsigned long)((now - hit->since) / 1000000000ULL);
    hit->t->blocked_warned_since = hit->since;
    s_hung_warnings++;
    printk("\nWARNING: hung task '%s' pid=%d blocked on %s for %lu s\n",
           hit->name, hit->pid, hit->reason ? hit->reason : "?", secs);

    if (hit->stack_base && hit->rsp) {
        uint64_t frames[BUGCHECK_MAX_FRAMES];
        int n = bugcheck_walk_stack_window(
            0, 0, hit->rsp, hit->stack_base,
            hit->stack_base + THREAD_STACK_SIZE, frames,
            BUGCHECK_MAX_FRAMES);
        for (int i = 0; i < n; i++) {
            uint64_t off = 0;
            const char *sym = bugcheck_symbol_at(frames[i], &off);
            if (sym)
                printk("  #%d %p %s+0x%lx\n", i,
                       (void *)(uintptr_t)frames[i], sym, (unsigned long)off);
            else
                printk("  #%d %p\n", i, (void *)(uintptr_t)frames[i]);
        }
    }

    if (kernel_hungtask_panic()) {
        char msg[112];
        struct msg_sink sink = { msg, sizeof(msg), 0 };
        msg[0] = '\0';
        bc_format(msg_putc, &sink, "hung task '%s' pid=%d on %s for %lu s",
                  hit->name, hit->pid,
                  hit->reason ? hit->reason : "?", secs);
        bugcheck_fatal(AX_BUGCHECK_HUNG_TASK, msg, "watchdog", "hungtask");
    }
}

/* ---- OOM scan ----
 * Runs only under pressure (allocations failing and/or free frames
 * below 10%). No swap exists, so the only reclaim beyond the TLB
 * quarantine reap (done in the slab big-alloc path) is killing the
 * largest eligible user thread (oom_policy.h). One victim per scan;
 * if pressure persists the next scan picks the next largest. */

struct oom_scan {
    struct thread *best_t;
    struct oom_candidate best;
    char best_name[16];
};

static void oom_scan_cb(struct thread *t, void *arg)
{
    struct oom_scan *scan = (struct oom_scan *)arg;
    struct oom_candidate c;
    c.pid = t->pid;
    c.rss_frames = t->mmu ? mmu_user_frame_count(t->mmu) : 0;
    c.is_kernel_thread = (t->mmu == 0 || t->mmu == mmu_kernel_root());
    c.is_protected = sched_is_protected(t);
    c.is_system_role = (t->role == ROLE_SYSTEM);
    if (!oom_eligible(&c))
        return;
    if (scan->best_t && c.rss_frames <= scan->best.rss_frames)
        return;
    scan->best_t = t;
    scan->best = c;
    size_t i = 0;
    while (i < sizeof(scan->best_name) - 1 && t->name[i]) {
        scan->best_name[i] = t->name[i];
        i++;
    }
    scan->best_name[i] = '\0';
}

static void oom_scan(void)
{
    if (!kernel_oom_enabled())
        return;
    uint64_t total = pmm_total_frames();
    uint64_t free_frames = pmm_free_count();
    if (total == 0)
        return;
    int pending = pmm_oom_pending();
    int critical = free_frames * 100 < total * 2;
    int low = free_frames * 100 < total * 10;
    static int s_no_victim_warned;
    if (!pending && !critical) {
        s_no_victim_warned = 0; /* pressure episode over: re-arm warning */
        return;
    }
    if (pending && !low) {
        /* Transient (likely contiguous-run) failure above the low-water
         * mark: one quarantine reap is the cheap reclaim. */
        mmu_tlb_reap();
        pmm_oom_clear();
        return;
    }

    struct oom_scan scan;
    memset(&scan, 0, sizeof(scan));
    sched_foreach(oom_scan_cb, &scan);
    if (!scan.best_t) {
        if (!s_no_victim_warned) {
            s_no_victim_warned = 1;
            printk("\nWARNING: oom: pressure (free %lu/%lu frames) but no "
                   "eligible victim\n",
                   (unsigned long)free_frames, (unsigned long)total);
        }
        pmm_oom_clear();
        if (critical && kernel_oom_panic())
            bugcheck_fatal(AX_BUGCHECK_OOM_KERNEL,
                           "oom with no eligible victim", "watchdog", "oom");
        return;
    }
    printk("\nWARNING: oom: killing '%s' pid=%d rss=%lu KiB "
           "(free %lu/%lu frames)\n",
           scan.best_name, scan.best.pid,
           (unsigned long)(scan.best.rss_frames * 4),
           (unsigned long)free_frames, (unsigned long)total);
    /* Re-resolve by pid with a held ref instead of trusting the
       snapshot pointer. */
    struct thread *victim = sched_find_by_pid_held(scan.best.pid);
    int r = victim ? sched_kill_thread(victim, SIGKILL) : -1;
    if (victim)
        sched_thread_put(victim);
    if (r == 0) {
        s_oom_kills++;
        pmm_oom_clear();
    } else {
        printk("oom: kill of pid=%d failed (%d)\n", scan.best.pid, r);
    }
}

/* ---- heartbeat-registered threads (sys_watchdog_*) + fbflush liveness ----
 * User threads that armed a watchdog period and stopped pinging are
 * SIGKILLed (init's restart policy then applies as for any crash).
 * Kernel-thread liveness uses zombie detection: the fbflush thread
 * legitimately blocks idle for long stretches, so a heartbeat would
 * false-positive; a zombie flush thread is respawned instead. */

static void wd_scan_cb(struct thread *t, void *arg)
{
    uint64_t now = *(uint64_t *)arg;
    if (t->wd_period_ns == 0 || t->wd_deadline_ns == 0)
        return;
    /* Load the deadline ONCE: re-reading it at stamp/kill time let a
       thread that pinged in time (deadline extended) still be killed
       against the fresh deadline. */
    uint64_t dl = t->wd_deadline_ns;
    if (now <= dl)
        return;
    if (t->wd_warned_deadline == dl)
        return; /* already acted on this deadline */
    t->wd_warned_deadline = dl;
    s_wd_timeouts++;
    printk("\nWARNING: watchdog: '%s' pid=%d missed heartbeat deadline "
           "(%lu ms period) -> SIGKILL\n",
           t->name, t->pid, (unsigned long)(t->wd_period_ns / 1000000ULL));
    if (t->wd_deadline_ns != dl)
        return; /* pinged meanwhile */
    if (!sched_thread_registered(t, t->pid))
        return; /* exited/reaped since the snapshot */
    sched_kill_thread(t, SIGKILL);
}

static void supervision_scan(uint64_t now)
{
    sched_foreach(wd_scan_cb, &now);

    struct thread *ft = fb_flush_thread();
    if (ft && ft->state == THREAD_ZOMBIE) {
        printk("\nWARNING: watchdog: fbflush thread died; respawning\n");
        fb_restart_flush_thread_if_dead();
    }

    struct thread *kt = klog_thread();
    if (kt && kt->state == THREAD_ZOMBIE) {
        printk("\nWARNING: watchdog: klogd thread died; respawning\n");
        klog_restart_if_dead();
    }
}

/* ---- main loop ---- */

static uint64_t s_prev_ticks[AX_MAX_CPUS];
static uint64_t s_cpu_progress_ns[AX_MAX_CPUS];
static int s_cpu_stalled[AX_MAX_CPUS];
static int s_cpu_init_done;

static void check_cpu_ticks(uint64_t now, uint64_t timeout_ns)
{
    uint32_t n = cpu_count();
    if (!s_cpu_init_done) {
        for (uint32_t i = 0; i < n && i < AX_MAX_CPUS; i++) {
            s_prev_ticks[i] = g_cpus[i].ticks;
            s_cpu_progress_ns[i] = now;
        }
        s_cpu_init_done = 1;
        return;
    }
    for (uint32_t i = 0; i < n && i < AX_MAX_CPUS; i++) {
        if (!cpu_is_online(i))
            continue;
        uint64_t ticks = g_cpus[i].ticks;
        if (ticks != s_prev_ticks[i]) {
            s_prev_ticks[i] = ticks;
            s_cpu_progress_ns[i] = now;
            s_cpu_stalled[i] = 0;
            continue;
        }
        if (!s_cpu_stalled[i] && now - s_cpu_progress_ns[i] >= timeout_ns) {
            s_cpu_stalled[i] = 1;
            s_stall_warnings++;
            printk("\nWARNING: watchdog: cpu%u timer ticks stalled "
                   "(no tick for %lu s)\n",
                   (unsigned)i,
                   (unsigned long)((now - s_cpu_progress_ns[i]) / 1000000000ULL));
            if (kernel_watchdog_panic())
                bugcheck_fatal(AX_BUGCHECK_WATCHDOG,
                               "per-CPU tick stall", "watchdog", "cpu-tick");
        }
    }
}

static void watchdog_main(void *arg)
{
    (void)arg;
    uint64_t timeout_ns =
        (uint64_t)kernel_watchdog_timeout_sec() * 1000000000ULL;
    if (timeout_ns == 0)
        timeout_ns = 30000000000ULL;

    uint64_t last_hb_seq = watchdog_heartbeat_seq();
    uint64_t hb_change_ns = clock_mono_ns();
    int hb_stalled = 0;
    /* klogd progress: the flush thread increments its seq each loop
       iteration BEFORE flushing, so a wedge inside the disk write
       stalls the seq - a true positive for a stuck log disk, warn
       only (never panics: log loss must not hang the machine). */
    uint64_t last_klog_seq = klog_progress_seq();
    uint64_t klog_change_ns = clock_mono_ns();
    int klog_stalled = 0;
    unsigned scans = 0;

    for (;;) {
        sched_sleep_ns(500000000ULL);
        uint64_t now = clock_mono_ns();

        uint64_t seq = watchdog_heartbeat_seq();
        if (seq != last_hb_seq) {
            last_hb_seq = seq;
            hb_change_ns = now;
            hb_stalled = 0;
        } else if (!hb_stalled && now - hb_change_ns >= timeout_ns) {
            hb_stalled = 1;
            s_stall_warnings++;
            printk("\nWARNING: watchdog: main-loop heartbeat stalled "
                   "(seq %lu unchanged for %lu s)\n",
                   (unsigned long)seq,
                   (unsigned long)((now - hb_change_ns) / 1000000000ULL));
            if (kernel_watchdog_panic())
                bugcheck_fatal(AX_BUGCHECK_WATCHDOG,
                               "main-loop heartbeat stall", "watchdog",
                               "heartbeat");
        }

        {
            uint64_t kseq = klog_progress_seq();
            if (kseq != last_klog_seq) {
                last_klog_seq = kseq;
                klog_change_ns = now;
                klog_stalled = 0;
            } else if (!klog_stalled && now - klog_change_ns >= timeout_ns) {
                klog_stalled = 1;
                printk("\nWARNING: watchdog: klogd flush stalled "
                       "(seq %lu unchanged for %lu s; disk wedge?)\n",
                       (unsigned long)kseq,
                       (unsigned long)((now - klog_change_ns) / 1000000000ULL));
            }
        }

        check_cpu_ticks(now, timeout_ns);

        if ((++scans % 10) == 0) { /* hung + OOM scans every ~5 s */
            struct hung_hit hit;
            memset(&hit, 0, sizeof(hit));
            sched_foreach(hung_scan_cb, &hit);
            if (hit.t) {
                /* Re-acquire a held ref for the report (foreach's
                   refs were dropped): identity must still match. */
                struct thread *held = sched_find_by_pid_held(hit.pid);
                if (held && held == hit.t) {
                    lockdebug_check_mutex_cycle(held);
                    hung_report(&hit, clock_mono_ns());
                }
                if (held)
                    sched_thread_put(held);
            }
            lockdebug_check(clock_mono_ns());
            oom_scan();
            supervision_scan(clock_mono_ns());
        }
    }
}

void watchdog_start(void)
{
    if (!kernel_watchdog_enabled()) {
        printk("watchdog: disabled via cmdline\n");
        return;
    }
    if (!sched_spawn(watchdog_main, 0, "watchdog")) {
        printk("watchdog: failed to spawn thread\n");
        return;
    }
    printk("watchdog: heartbeat %ds, hungtask %ds (warn-only unless .panic=1)\n",
           kernel_watchdog_timeout_sec(), kernel_hungtask_timeout_sec());
}
