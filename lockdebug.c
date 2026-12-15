#include "lockdebug.h"
#include "debugmode.h"
#include "clock.h"
#include "printk.h"
#include "string.h"
#include "mutex.h"
#include "bugcheck/bugcheck.h"

/* Lockdep-lite implementation (debug=1 only).
 *
 * Registry: every spinlock ever acquired while debug is on gets an id
 * (bounded table). Per-thread held stacks record nesting; acquiring B
 * while holding A records edge A->B in a bitmask graph and checks for
 * a cycle back to A (lockdep_would_cycle). The watchdog thread warns
 * about locks held >5 s. Mutex wait cycles are walked from the hung
 * thread's blocked_lock chain.
 *
 * All registry manipulation uses a try-lock with a bounded spin: this
 * code runs inside real spinlock acquisitions (possibly IRQ-off), so
 * contending here must degrade to "skip instrumentation", never to a
 * secondary deadlock. Skipped acquisitions still get owner stamps. */

#define LD_MAX_LOCKS 64
#define LD_MAX_THREADS 64
#define LD_MAX_DEPTH 16
#define LD_HELD_WARN_NS 5000000000ULL

struct ld_lock_entry {
    spinlock_t *lock;
    struct thread *owner;
    uint64_t held_at_ns;
    uint64_t last_warned_ns;
};

struct ld_thread_entry {
    struct thread *t;
    spinlock_t *held[LD_MAX_DEPTH];
    int depth;
};

static struct ld_lock_entry s_locks[LD_MAX_LOCKS];
static int s_nlocks;
static struct ld_thread_entry s_threads[LD_MAX_THREADS];
static uint64_t s_edges[LD_MAX_LOCKS];
static volatile int s_registry_busy;

static int registry_trylock(void)
{
    for (int i = 0; i < 1000; i++) {
        if (!__sync_lock_test_and_set(&s_registry_busy, 1))
            return 1;
        hal_cpu_pause();
    }
    return 0;
}

static void registry_unlock(void)
{
    __sync_lock_release(&s_registry_busy);
}

static struct thread *ld_current(void)
{
    return sched_current();
}

/* Caller holds the registry lock. */
static int register_lock(spinlock_t *lock)
{
    for (int i = 0; i < s_nlocks; i++)
        if (s_locks[i].lock == lock)
            return i;
    if (s_nlocks >= LD_MAX_LOCKS)
        return -1;
    s_locks[s_nlocks].lock = lock;
    s_locks[s_nlocks].last_warned_ns = 0;
    return s_nlocks++;
}

/* Caller holds the registry lock. */
static struct ld_thread_entry *thread_entry(struct thread *t, int create)
{
    for (int i = 0; i < LD_MAX_THREADS; i++)
        if (s_threads[i].t == t)
            return &s_threads[i];
    if (!create)
        return 0;
    for (int i = 0; i < LD_MAX_THREADS; i++) {
        if (!s_threads[i].t) {
            s_threads[i].t = t;
            s_threads[i].depth = 0;
            return &s_threads[i];
        }
    }
    return 0;
}

void lockdebug_acquired(spinlock_t *lock)
{
    if (!kernel_debug_mode())
        return;
    if (!registry_trylock())
        return;
    int warn_cycle = 0;
    int id = register_lock(lock);
    if (id >= 0) {
        s_locks[id].owner = ld_current();
        s_locks[id].held_at_ns = clock_mono_ns();
    }
    struct ld_thread_entry *e = thread_entry(ld_current(), 1);
    if (e && e->depth > 0 && id >= 0) {
        int top_id = -1;
        for (int i = 0; i < s_nlocks; i++)
            if (s_locks[i].lock == e->held[e->depth - 1])
                top_id = i;
        if (top_id >= 0 && top_id != id) {
            if (lockdep_would_cycle(s_edges, s_nlocks, top_id, id))
                warn_cycle = 1;
            s_edges[top_id] |= 1ULL << id;
        }
    }
    if (e && e->depth < LD_MAX_DEPTH)
        e->held[e->depth++] = lock;
    registry_unlock();

    if (warn_cycle)
        ax_warn_on(1, "lockdep-lite: circular lock ordering detected");
}

void lockdebug_releasing(spinlock_t *lock)
{
    if (!kernel_debug_mode())
        return;
    if (!registry_trylock())
        return;
    for (int i = 0; i < s_nlocks; i++) {
        if (s_locks[i].lock == lock) {
            s_locks[i].owner = 0;
            s_locks[i].held_at_ns = 0;
            break;
        }
    }
    struct ld_thread_entry *e = thread_entry(ld_current(), 0);
    if (e) {
        for (int i = e->depth - 1; i >= 0; i--) {
            if (e->held[i] == lock) {
                for (int j = i; j + 1 < e->depth; j++)
                    e->held[j] = e->held[j + 1];
                e->depth--;
                break;
            }
        }
    }
    registry_unlock();
}

void lockdebug_thread_exit(struct thread *t)
{
    if (!kernel_debug_mode() || !t)
        return;
    if (!registry_trylock())
        return;
    struct ld_thread_entry *e = thread_entry(t, 0);
    if (e) {
        e->t = 0;
        e->depth = 0;
    }
    registry_unlock();
}

void lockdebug_check(uint64_t now_ns)
{
    if (!kernel_debug_mode())
        return;
    struct ld_lock_entry snapshot[LD_MAX_LOCKS];
    struct thread *owners[LD_MAX_LOCKS];
    uint64_t held_at[LD_MAX_LOCKS];
    int n = 0;
    if (!registry_trylock())
        return;
    n = s_nlocks;
    for (int i = 0; i < n; i++) {
        snapshot[i] = s_locks[i];
        owners[i] = s_locks[i].owner;
        held_at[i] = s_locks[i].held_at_ns;
    }
    registry_unlock();

    for (int i = 0; i < n; i++) {
        spinlock_t *lock = snapshot[i].lock;
        struct thread *owner = (struct thread *)owners[i];
        if (!lock->locked || !owner || !held_at[i])
            continue;
        if (now_ns - held_at[i] < LD_HELD_WARN_NS)
            continue;
        if (snapshot[i].last_warned_ns &&
            now_ns - snapshot[i].last_warned_ns < LD_HELD_WARN_NS)
            continue;
        printk("\nWARNING: lockdep-lite: spinlock %p held by '%s' pid=%d "
               "for %lu s\n",
               (void *)lock, owner->name, owner->pid,
               (unsigned long)((now_ns - held_at[i]) / 1000000000ULL));
        if (registry_trylock()) {
            for (int j = 0; j < s_nlocks; j++)
                if (s_locks[j].lock == lock)
                    s_locks[j].last_warned_ns = now_ns;
            registry_unlock();
        }
    }
}

int lockdebug_check_mutex_cycle(struct thread *t)
{
    if (!kernel_debug_mode() || !t)
        return 0;
    struct thread *chain[16];
    int n = 0;
    struct thread *cur = t;
    while (cur && n < 16) {
        for (int i = 0; i < n; i++) {
            if (chain[i] == cur) {
                printk("\nWARNING: lockdep-lite: mutex deadlock cycle:");
                for (int j = 0; j < n; j++)
                    printk(" '%s'(pid=%d) ->", chain[j]->name, chain[j]->pid);
                printk(" '%s'(pid=%d)\n", cur->name, cur->pid);
                return 1;
            }
        }
        chain[n++] = cur;
        mutex_t *m = (mutex_t *)cur->blocked_lock;
        if (!m)
            break;
        cur = m->owner;
    }
    return 0;
}
