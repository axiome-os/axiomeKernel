#ifndef AXIOME_SPINLOCK_H
#define AXIOME_SPINLOCK_H

#include "hal/cshim.h"
#include "debugmode.h"
#include "clock.h"

struct thread;

/* NOTE: size is load-bearing (struct cpu layout asserts TSS offsets
 * through its embedded runqueue lock). Lockdebug owner/held stamps
 * live in the lockdebug registry side-table, not here. */
typedef struct spinlock {
    volatile int locked;
} spinlock_t;

#define SPINLOCK_INIT {0}

/* Lockdebug-lite hooks (kernel/lockdebug.c; no-ops unless debug=1).
 * Declared here, not via lockdebug.h, to avoid an include cycle. */
void lockdebug_acquired(spinlock_t *lock);
void lockdebug_releasing(spinlock_t *lock);

static inline void spin_lock(spinlock_t *lock)
{
    while (__sync_lock_test_and_set(&lock->locked, 1))
        while (lock->locked)
            hal_cpu_pause();
    lockdebug_acquired(lock);
}

static inline void spin_unlock(spinlock_t *lock)
{
    lockdebug_releasing(lock);
    __sync_lock_release(&lock->locked);
}

static inline int spin_trylock(spinlock_t *lock)
{
    if (__sync_lock_test_and_set(&lock->locked, 1))
        return 0;
    lockdebug_acquired(lock);
    return 1;
}

/* Critical sections: save/restore the interrupt state through the HAL so the
   headr stays architecture-neutral (x86: pushfq/cli + popfq; ARM64: DAIF). */
static inline unsigned long spin_lock_irq(spinlock_t *lock)
{
    unsigned long flags = hal_cpu_save_irq();
    spin_lock(lock);
    return flags;
}

static inline void spin_unlock_irq(spinlock_t *lock, unsigned long flags)
{
    spin_unlock(lock);
    hal_cpu_restore_irq(flags);
}

#endif
