#include "mutex.h"

void mutex_lock(mutex_t *m)
{
    struct thread *me = sched_current();
    /* Pre-scheduler boot is single-threaded: lock is always free, and a
       sentinel owner keeps the invariants without a wait queue. */
    if (!me)
        me = (struct thread *)(uintptr_t)1;

    for (;;)
    {
        unsigned long flags = spin_lock_irq(&m->lock);
        if (!m->owner)
        {
            m->owner = me;
            me->blocked_lock = 0;
            spin_unlock_irq(&m->lock, flags);
            return;
        }
        if (me != (struct thread *)(uintptr_t)1)
        {
            /* Enqueue FIFO (wait_next is the thread's list link here),
               but only if a signal wake didn't leave us linked from a
               previous round: blocked_lock marks queue membership. */
            if (me->blocked_lock != m)
            {
                me->wait_next = 0;
                if (m->wait_tail)
                    m->wait_tail->wait_next = me;
                else
                    m->wait_head = me;
                m->wait_tail = me;
                me->blocked_on = "mutex";
                me->blocked_lock = m;
            }
            /* Prepare the block BEFORE dropping m->lock: a racing
               unlock+wake must find us BLOCKED (and flips us READY,
               which suspend_preblocked then observes). Preparing after
               the unlock lost the wake and slept forever on a free
               mutex. */
            sched_prepare_block();
        }
        spin_unlock_irq(&m->lock, flags);

        if (me == (struct thread *)(uintptr_t)1)
            continue; /* unreachable pre-scheduler; never block */

        sched_suspend_preblocked();

        /* Woken (by unlock or by a signal): if still linked in the
           queue (signal path doesn't dequeue), unlink before the next
           iteration re-evaluates, or re-appending self-links the list. */
        flags = spin_lock_irq(&m->lock);
        if (me->blocked_lock == m)
        {
            struct thread **pp = &m->wait_head;
            struct thread *prev = 0;
            while (*pp && *pp != me)
            {
                prev = *pp;
                pp = &(*pp)->wait_next;
            }
            if (*pp == me)
            {
                *pp = me->wait_next;
                if (m->wait_tail == me)
                    m->wait_tail = prev;
                me->wait_next = 0;
            }
            me->blocked_lock = 0;
        }
        spin_unlock_irq(&m->lock, flags);
    }
}

void mutex_unlock(mutex_t *m)
{
    struct thread *me = sched_current();
    if (!me)
        me = (struct thread *)(uintptr_t)1;
    unsigned long flags = spin_lock_irq(&m->lock);
    /* Only the owner releases: clearing a stranger's ownership and
       waking a waiter mid-critical-section corrupted the queue. The
       pre-scheduler sentinel counts as owner for boot-time pairs. */
    if (m->owner && m->owner != me &&
        m->owner != (struct thread *)(uintptr_t)1)
    {
        spin_unlock_irq(&m->lock, flags);
        return;
    }
    m->owner = 0;
    struct thread *next = m->wait_head;
    if (next)
    {
        m->wait_head = next->wait_next;
        if (!m->wait_head)
            m->wait_tail = 0;
        next->wait_next = 0;
    }
    spin_unlock_irq(&m->lock, flags);
    if (next)
        sched_wake(next);
}

int mutex_trylock(mutex_t *m)
{
    unsigned long flags = spin_lock_irq(&m->lock);
    if (m->owner)
    {
        spin_unlock_irq(&m->lock, flags);
        return 0;
    }
    struct thread *me = sched_current();
    m->owner = me ? me : (struct thread *)(uintptr_t)1;
    spin_unlock_irq(&m->lock, flags);
    return 1;
}
