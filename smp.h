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
   for completion. Returns -1 if target does not respond before the bound.
   The caller must keep arg valid until completion even after timeout. */
typedef void (*smp_call_fn_t)(void *arg);
int smp_call_function(uint32_t cpu_id, smp_call_fn_t fn, void *arg);

/* Asynchronous TLB shootdown: bump the shared generation, publish it
   to the CPUs that must ack (all online CPUs for the kernel root;
   only CPUs currently running the root for user roots), and IPI them.
   Returns the new generation and the ack mask via ack_mask_out;
   callers that free frames stamp them with both and reclaim once
   every masked CPU has acked (see mmu.c quarantine). The caller must
   have flushed/invalidated its own TLB first (self acks immediately).
   npages==~0ULL means full flush on targets; small ranges use invlpg. */
uint64_t smp_tlb_shootdown_for(void *root, uint64_t virt, uint64_t npages,
                               uint64_t *ack_mask_out);
uint64_t smp_tlb_shootdown(void);
/* Total shootdown generations issued (diagnostic counter for /proc/smp). */
uint64_t smp_tlb_shootdown_count(void);
/* Mask of online CPUs whose loaded CR3 root is `root`
   (all online CPUs for the kernel root / NULL). */
uint64_t smp_cpus_with_root(void *root);
uint64_t smp_tlb_seen(uint32_t cpu_id);
void smp_tlb_flush_local(void);
uint64_t smp_tlb_min_seen_gen(void);

/* IPI vector handlers, registered in isr_init. Each sends EOI. */
void smp_ipi_reschedule_handler(void *ctx, void *frame);
void smp_ipi_tlb_handler(void *ctx, void *frame);
void smp_ipi_call_handler(void *ctx, void *frame);
void smp_ipi_stop_handler(void *ctx, void *frame);

#endif
