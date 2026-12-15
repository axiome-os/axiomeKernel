#ifndef AXIOME_WATCHDOG_H
#define AXIOME_WATCHDOG_H

#include <stdint.h>

/* Kernel watchdog thread (warn-only by default).
 *
 * Detects, from a dedicated kernel thread:
 *  - main-loop heartbeat stalls (watchdog_heartbeat() from kmain's loop)
 *  - per-CPU timer-tick stalls (a CPU whose ticks stop advancing)
 *  - hung tasks: threads BLOCKED in uninterruptible kernel waits
 *    (mutex / kernel-suspend) past hungtask.timeout
 *
 * All detections WARN (printk + trace) by default. Escalation to a
 * bugcheck is opt-in per detector: watchdog.panic=1, hungtask.panic=1.
 * See kernel/watchdog.c and docs/bugcheck.md. */

/* Spawn the watchdog thread if enabled (watchdog= cmdline). Call after
 * clock_init so monotonic timestamps are on the final epoch. */
void watchdog_start(void);

/* Main-loop heartbeat: cheap atomic increment, callable every iteration. */
void watchdog_heartbeat(void);

/* /proc/watchdog counters. */
unsigned long watchdog_stall_warnings(void);
unsigned long watchdog_hung_warnings(void);
unsigned long watchdog_oom_kills(void);
unsigned long watchdog_timeouts(void);
uint64_t      watchdog_heartbeat_seq(void);

#endif /* AXIOME_WATCHDOG_H */
