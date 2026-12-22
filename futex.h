#ifndef AXIOME_FUTEX_H
#define AXIOME_FUTEX_H

#include <stdint.h>

struct thread;

/* Owner-aware userspace locks (synthesis_scheduler.md §8): a futex word
 * holds the owner's pid (0 = free). The kernel resolves the physical
 * address of the word, so locks in shm work across processes with
 * different virtual addresses, tracks the owner thread, and lends the
 * waiter's scheduling context to the owner (work donation) while it
 * waits. The userspace fast path is a plain CAS on the word; these
 * entry points run only on the slow (contended) path. */

#define FUTEX_LOCK   0 /* block until the calling thread owns the lock */
#define FUTEX_UNLOCK 1 /* release (must be owner); wake one waiter       */

int futex_lock(uint32_t *uaddr);
int futex_unlock(uint32_t *uaddr);
/* Drop every futex wait/ownership of an exiting thread (waiters wake). */
void futex_thread_exit(struct thread *t);

#endif
