#ifndef AXIOME_TSC_TIMER_H
#define AXIOME_TSC_TIMER_H

#include <stdint.h>

/* TSC-deadline APIC timer state machine (one-shot, re-armed on every
 * interrupt). Pure logic shared by kernel/apic.c and the host test
 * tests/tsc_timer_test.c: the scheduler arms an early wake for the
 * earliest sleeper (§11.3 "a high-resolution timer fires"), while the
 * 1 ms periodic tick keeps its phase. */

struct tsc_timer {
    uint64_t per_tick;        /* TSC cycles per 1 ms tick (0 = periodic mode) */
    uint64_t next_deadline;   /* next periodic tick */
    uint64_t oneshot_deadline; /* armed early wake (0 = none) */
};

/* Nanoseconds -> TSC cycles without overflowing u64 for realistic
 * durations (splits the seconds part). */
static inline uint64_t tsc_cycles_from_ns(uint64_t ns, uint64_t hz)
{
    return (ns / 1000000000ULL) * hz +
           (ns % 1000000000ULL) * hz / 1000000000ULL;
}

/* Arm an early wake at absolute TSC `want`. Never later than the next
 * periodic tick and never later than an already-armed wake; a wake in
 * the past is clamped just ahead of `now`. Returns 1 and stores the
 * value to write into IA32_TSC_DEADLINE when arming is needed. */
static inline int tsc_timer_arm(struct tsc_timer *t, uint64_t now,
                                uint64_t want, uint64_t *out)
{
    if (!t->per_tick)
        return 0;
    if (want < now + 1000)
        want = now + 1000;
    if (want >= t->next_deadline)
        return 0;
    if (t->oneshot_deadline && want >= t->oneshot_deadline)
        return 0;
    t->oneshot_deadline = want;
    if (out)
        *out = want;
    return 1;
}

/* Handle one timer interrupt at `now`; returns the deadline to write.
 * An early one-shot re-arms the unchanged periodic deadline (phase is
 * preserved); a periodic tick advances it, clamped so a late handler
 * cannot leave the deadline in the past and storm. */
static inline uint64_t tsc_timer_tick(struct tsc_timer *t, uint64_t now)
{
    if (!t->per_tick)
        return 0;
    if (t->oneshot_deadline && now < t->next_deadline)
    {
        t->oneshot_deadline = 0;
        return t->next_deadline;
    }
    uint64_t next = t->next_deadline + t->per_tick;
    if (next <= now + 10000)
        next = now + t->per_tick;
    t->next_deadline = next;
    t->oneshot_deadline = 0;
    return next;
}

/* Idle defer: an idle CPU has no runnable work, so the 1 ms tick only
 * wakes it from HLT. Push the periodic deadline out to at least `gap`
 * from `now`, leaving an armed early wake (a sleeper's deadline) alone.
 * Returns 1 and stores the deadline to write when the timer moved; the
 * next interrupt re-establishes the 1 ms phase from the new deadline. */
static inline int tsc_timer_idle_defer(struct tsc_timer *t, uint64_t now,
                                      uint64_t gap, uint64_t *out)
{
    if (!t->per_tick || t->oneshot_deadline)
        return 0; /* periodic mode, or a sleeper is waiting for its wake */
    uint64_t want = now + gap;
    if (want <= t->next_deadline)
        return 0;
    t->next_deadline = want;
    if (out)
        *out = want;
    return 1;
}

#endif
