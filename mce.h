#ifndef AXIOME_MCE_H
#define AXIOME_MCE_H

#include <stdint.h>
#include "idt.h"
#include "cpu.h"

/* x86-64 machine-check (MCA) support: per-CPU enable at APIC init,
 * #MC bank decode in the handler, bad-page offlining via the PMM, and
 * SIGBUS delivery to the owning user thread for uncorrectable errors
 * in user pages. Kernel-owned uncorrectable errors bugcheck.
 * PCIe AER / ACPI CPER reporting are out of scope (see docs). */

enum mce_result {
    MCE_RESUME = 0,   /* safe to iret (corrected, poisoned-free, or owner signalled) */
    MCE_BUGCHECK,     /* uncorrectable, kernel-owned or unknown: caller bugchecks */
};

void mce_cpu_init(struct cpu *cpu);
int  mce_enabled(void);
enum mce_result mce_handle(struct isr_frame *frame);
/* Drain this CPU's deferred MCE work (thread context, from sched_yield
   housekeeping): unmap poisoned frames everywhere, SIGBUS owners,
   bugcheck kernel-owned poisoned frames. */
void mce_process_pending(void);

unsigned long mce_corrected_count(void);
unsigned long mce_poisoned_count(void);
unsigned long mce_uncorrectable_count(void);

#endif /* AXIOME_MCE_H */
