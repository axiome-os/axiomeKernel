#ifndef AXIOME_SMP_H
#define AXIOME_SMP_H

#include <stdint.h>
#include "cpu.h"

/* IPI vectors (see isr.S stubs and isr_init registrations). */
#define IPI_VECTOR_RESCHEDULE 0xE0
#define IPI_VECTOR_TLB        0xE1
#define IPI_VECTOR_CALL       0xE2
#define IPI_VECTOR_STOP       0xE3

/* BSP-side bring-up: discover CPUs, start every AP serially with a
   bounded wait each. A failed AP is marked CPU_FAILED and skipped. */
void smp_init(void);

/* AP entry point called from the trampoline (arg = struct cpu* in RDI).
   Never returns on APs in the parked bring-up loop; after the scheduler
   conversion it switches to the per-CPU idle thread and never returns. */
void smp_ap_entry(struct cpu *cpu);

/* Ask another CPU to reschedule at its next opportunity (also wakes it
   from HLT: the IPI is delivered as an interrupt). */
void smp_send_reschedule(uint32_t cpu_id);

/* Synchronous call-function IPI: run fn(arg) on the target CPU and wait
   for completion. Calling the current CPU runs fn inline. */
typedef void (*smp_call_fn_t)(void *arg);
void smp_call_function(uint32_t cpu_id, smp_call_fn_t fn, void *arg);

/* Asynchronous TLB shootdown: bump the shared generation, publish it to
   every online CPU, and broadcast the TLB IPI. Returns the new
   generation; callers that free frames stamp them with it and reclaim
   once smp_tlb_min_seen_gen() reaches it (see mmu.c quarantine). */
uint64_t smp_tlb_shootdown(void);
void smp_tlb_flush_local(void);
uint64_t smp_tlb_min_seen_gen(void);

/* IPI vector handlers, registered in isr_init. Each sends EOI. */
void smp_ipi_reschedule_handler(void *ctx, void *frame);
void smp_ipi_tlb_handler(void *ctx, void *frame);
void smp_ipi_call_handler(void *ctx, void *frame);
void smp_ipi_stop_handler(void *ctx, void *frame);

#endif
