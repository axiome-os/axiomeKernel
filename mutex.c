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
        /* Enqueue FIFO (wait_next is the thread's list link here). */
        me->wait_next = 0;
        if (m->wait_tail)
            m->wait_tail->wait_next = me;
        else
            m->wait_head = me;
        m->wait_tail = me;
        spin_unlock_irq(&m->lock, flags);

        if (me == (struct thread *)(uintptr_t)1)
            continue; /* unreachable pre-scheduler; never block */

        me->blocked_on = "mutex";
        me->blocked_lock = m;
        sched_prepare_block();
        sched_suspend_preblocked();
    }
}

void mutex_unlock(mutex_t *m)
{
    unsigned long flags = spin_lock_irq(&m->lock);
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
