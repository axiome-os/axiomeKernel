#ifndef AXIOME_LOCKDEBUG_H
#define AXIOME_LOCKDEBUG_H

#include <stdint.h>
#include "spinlock.h"
#include "sched.h"
#include "lockdep_graph.h"

/* Lockdep-lite (active only under debug=1): spinlock owner + held-since
 * stamps, a lock-ordering graph with cycle detection, held-too-long
 * warnings from the watchdog thread, and mutex wait-cycle walks.
 * Deliberately NOT full lockdep: no lock classes, no proof, bounded
 * static tables. When debug=0 every hook is a single global branch. */

void lockdebug_acquired(spinlock_t *lock);
void lockdebug_releasing(spinlock_t *lock);
void lockdebug_thread_exit(struct thread *t);
/* Watchdog-thread check (deferred cycle reports and held-too-long locks).
 * No-op unless debug=1. */
void lockdebug_check(uint64_t now_ns);
/* Walk mutex owner chains from `t`; prints the cycle and returns 1 if a
 * wait cycle exists. No-op (returns 0) unless debug=1. */
int lockdebug_check_mutex_cycle(struct thread *t);

#endif /* AXIOME_LOCKDEBUG_H */
