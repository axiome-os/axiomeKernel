#ifndef AXIOME_PRINTK_H
#define AXIOME_PRINTK_H

#include <stddef.h>
#include <stdint.h>

void printk(const char *fmt, ...);

/* Unrecoverable fatal error: enters the bugcheck subsystem (serial
 * report, screen, halt). Never returns. */
void kernel_panic(const char *msg) __attribute__((noreturn));

/* Like printk, but suppressed on the framebuffer (serial + kernel log only).
   Use for noisy chatter (e.g. scheduler bookkeeping) that must not disturb the
   visible console. */
void klog(const char *fmt, ...);

void console_putchar(char c);
void console_write(const char *s);

/* Open /var/log/kernel.log under the mounted root and replay the in-memory
   log buffer captured during early boot. Call once after the root FS is mounted. */
void klog_init_late(void);

/* Flush any ring-buffered log bytes that have not yet reached the file. */
void klog_flush(void);
/* Dedicated klog flush thread (started from kernel.c): keeps blocking
   disk writes off the heartbeat-supervised main loop. */
void klog_start_thread(void);
void klog_restart_if_dead(void);
struct thread *klog_thread(void);
uint64_t klog_progress_seq(void);

/* Copy the most recent bytes of the in-memory log ring into dst (oldest
 * first), for the bugcheck post-mortem dump. Lockless by design: the
 * caller is in a fatal context where s_printk_lock may be held. A torn
 * tail under concurrent writes is acceptable there. */
void klog_ring_snapshot(char *dst, size_t cap, size_t *len_out);
int  klog_is_ready(void); /* root fs mounted + log file open */

#endif
