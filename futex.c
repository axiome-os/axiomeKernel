#include "futex.h"
#include "sched.h"
#include "spinlock.h"
#include "string.h"
#include "printk.h"
#include "arch_mmu.h"
#include "syscall.h"

/* Owner-aware userspace locks on a physical futex word (§8). The word
 * is the owner pid; waiting donors stay queued on their runqueue (the
 * scheduler resolves their context to the owner) while the owner can
 * run. Lock order: g_futex_lock -> s_sched_lock (pid lookup) and
 * g_futex_lock -> rq (prepare_block), matching the kernel mutex
 * convention <their lock> -> rq. */

#define FUTEX_SLOTS 64

struct futex_entry {
    uint64_t key;          /* physical address of the futex word */
    int used;
    struct thread *wait_head;
    struct thread *wait_tail;
};

static struct futex_entry g_futex[FUTEX_SLOTS];
static spinlock_t g_futex_lock = SPINLOCK_INIT;

/* Physical identity of the 4-byte word: shared mappings (shm) are the
 * same physical word even when virtual addresses differ per process. */
static int futex_key_of(uint32_t *uaddr, uint64_t *out)
{
    struct thread *me = sched_current();
    if (!me || !me->mmu)
        return -EFAULT;
    uint64_t phys = mmu_virt_to_phys(me->mmu, (uint64_t)(uintptr_t)uaddr);
    if (!phys)
        return -EFAULT;
    *out = (phys & ~0xFFFULL) | ((uint64_t)(uintptr_t)uaddr & 0xFFFULL);
    return 0;
}

static struct futex_entry *futex_find_locked(uint64_t key)
{
    for (int i = 0; i < FUTEX_SLOTS; i++)
    {
        if (g_futex[i].used && g_futex[i].key == key)
            return &g_futex[i];
    }
    return 0;
}

static struct futex_entry *futex_get_locked(uint64_t key)
{
    struct futex_entry *e = futex_find_locked(key);
    if (e)
        return e;
    for (int i = 0; i < FUTEX_SLOTS; i++)
    {
        if (!g_futex[i].used)
        {
            g_futex[i].used = 1;
            g_futex[i].key = key;
            g_futex[i].wait_head = 0;
            g_futex[i].wait_tail = 0;
            return &g_futex[i];
        }
    }
    return 0;
}

static void futex_release_if_empty_locked(struct futex_entry *e)
{
    if (e && e->used && !e->wait_head)
    {
        e->used = 0;
        e->key = 0;
    }
}

/* Owner thread of the lock, or NULL if the pid is stale. Caller holds
 * g_futex_lock (s_sched_lock nesting is futex -> sched, allowed). */
static struct thread *futex_owner_thread(int owner_pid)
{
    if (owner_pid <= 0)
        return 0;
    return sched_find_by_pid(owner_pid);
}

int futex_lock(uint32_t *uaddr)
{
    struct thread *me = sched_current();
    if (!me || !uaddr)
        return -EINVAL;
    uint64_t key;
    if (futex_key_of(uaddr, &key) < 0)
        return -EFAULT;

    for (;;)
    {
        uint32_t word = 0;
        if (copy_from_user(&word, uaddr, sizeof(word)) < 0)
            return -EFAULT;
        unsigned long flags = spin_lock_irq(&g_futex_lock);
        if (word == 0)
        {
            uint32_t mine = (uint32_t)me->pid;
            if (copy_to_user(uaddr, &mine, sizeof(mine)) < 0)
            {
                spin_unlock_irq(&g_futex_lock, flags);
                return -EFAULT;
            }
            /* Acquired: no donation needed. Any entry for this key is
             * kept until its last waiter leaves. */
            spin_unlock_irq(&g_futex_lock, flags);
            me->blocked_lock = 0;
            return 0;
        }
        struct futex_entry *e = futex_get_locked(key);
        if (!e)
        {
            spin_unlock_irq(&g_futex_lock, flags);
            return -ENOMEM;
        }
        struct thread *owner = futex_owner_thread((int)word);
        if (!owner)
        {
            /* Stale owner pid (exited): repair the word to free. */
            uint32_t zero = 0;
            copy_to_user(uaddr, &zero, sizeof(zero));
            spin_unlock_irq(&g_futex_lock, flags);
            continue;
        }
        /* Enqueue once (a signal wake leaves us linked). */
        if (me->blocked_lock != (void *)e)
        {
            me->wait_next = 0;
            if (e->wait_tail)
                e->wait_tail->wait_next = me;
            else
                e->wait_head = me;
            e->wait_tail = me;
            me->blocked_lock = (void *)e;
            me->blocked_on = "futex";
        }
        sched_prepare_block();
        spin_unlock_irq(&g_futex_lock, flags);

        /* Lend this thread's context to the owner while it waits (§8). */
        if (me->blocked_lock == (void *)e)
            sched_donate_block(me, owner);
        sched_suspend_preblocked();

        /* Woken (unlock or signal): unlink if still queued. */
        flags = spin_lock_irq(&g_futex_lock);
        if (me->blocked_lock == (void *)e)
        {
            struct thread **pp = &e->wait_head;
            struct thread *prev = 0;
            while (*pp && *pp != me)
            {
                prev = *pp;
                pp = &(*pp)->wait_next;
            }
            if (*pp == me)
            {
                *pp = me->wait_next;
                if (e->wait_tail == me)
                    e->wait_tail = prev;
                me->wait_next = 0;
            }
            me->blocked_lock = 0;
        }
        futex_release_if_empty_locked(e);
        spin_unlock_irq(&g_futex_lock, flags);
    }
}

int futex_unlock(uint32_t *uaddr)
{
    struct thread *me = sched_current();
    if (!me || !uaddr)
        return -EINVAL;
    uint64_t key;
    if (futex_key_of(uaddr, &key) < 0)
        return -EFAULT;

    unsigned long flags = spin_lock_irq(&g_futex_lock);
    uint32_t word = 0;
    if (copy_from_user(&word, uaddr, sizeof(word)) < 0)
    {
        spin_unlock_irq(&g_futex_lock, flags);
        return -EFAULT;
    }
    if (word != (uint32_t)me->pid)
    {
        spin_unlock_irq(&g_futex_lock, flags);
        return -EPERM;
    }
    uint32_t zero = 0;
    copy_to_user(uaddr, &zero, sizeof(zero));
    struct futex_entry *e = futex_find_locked(key);
    struct thread *next = 0;
    struct thread *rest = 0;
    if (e && e->wait_head)
    {
        next = e->wait_head;
        e->wait_head = next->wait_next;
        if (!e->wait_head)
            e->wait_tail = 0;
        next->wait_next = 0;
        rest = e->wait_head;
    }
    futex_release_if_empty_locked(e);
    spin_unlock_irq(&g_futex_lock, flags);

    /* Donation retarget (§8): the next owner is the woken waiter. */
    sched_donate_unlock(me, next, rest);
    if (next)
        sched_wake(next);
    return 0;
}

/* An exiting thread stops being a donation target: clear waiters that
 * lend to it. Their futex word is left stale; the next lock attempt
 * sees a dead owner pid and repairs it to free. */
void futex_thread_exit(struct thread *t)
{
    if (!t)
        return;
    unsigned long flags = spin_lock_irq(&g_futex_lock);
    for (int i = 0; i < FUTEX_SLOTS; i++)
    {
        struct futex_entry *e = &g_futex[i];
        if (!e->used)
            continue;
        for (struct thread *w = e->wait_head; w; w = w->wait_next)
        {
            if (w->donate_to == t)
                w->donate_to = 0;
        }
    }
    t->blocked_lock = 0;
    spin_unlock_irq(&g_futex_lock, flags);
}
