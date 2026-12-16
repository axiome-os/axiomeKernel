#ifndef AXIOME_MUTEX_H
#define AXIOME_MUTEX_H

#include "spinlock.h"
#include "sched.h"

/* Sleepable mutex for sections that can block (filesystem operations:
   disk IO polls, yields). Contenders register on a FIFO wait queue and
   suspend via the scheduler's prepare/preblocked pair, so a racing
   unlock+wake can never be lost. The internal spinlock is held only
   for queue bookkeeping (never across blocking calls). Lock order vs
   other primitives: mutex -> (spinlock) -> rq, consistent with the
   waker side in mutex_unlock (queue lock dropped before sched_wake).
   Not recursive: a holder re-locking deadlocks by design. */
typedef struct mutex {
    spinlock_t lock;
    struct thread *owner;
    struct thread *wait_head;
    struct thread *wait_tail;
    struct mutex *next_held;  /* linkage on owner's held list */
} mutex_t;

#define MUTEX_INIT { SPINLOCK_INIT, 0, 0, 0, 0 }

void mutex_lock(mutex_t *m);
void mutex_unlock(mutex_t *m);
/* Release every mutex held by `me` (thread exit): waiters must not
   sleep forever on a dead owner. Called from sched_exit. */
void mutex_release_all_held(struct thread *me);
int mutex_trylock(mutex_t *m);

#endif
