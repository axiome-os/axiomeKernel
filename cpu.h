#ifndef AXIOME_CPU_H
#define AXIOME_CPU_H

#include <stdint.h>
#include <stdbool.h>
#include "spinlock.h"
#include "tss.h"

struct thread;
struct mmu_root;

/* Logical CPUs are indexed 0..cpu_count()-1; index 0 is always the BSP.
   64 entries match the width of the online mask (see the AXMP plan). */
#define AX_MAX_CPUS 64

enum cpu_state {
    CPU_OFFLINE = 0,
    CPU_STARTING,
    CPU_ONLINE,
    CPU_STOPPING,
    CPU_FAILED,
};

#define CPU_FEAT_APIC          (1u << 0)
#define CPU_FEAT_X2APIC        (1u << 1)
#define CPU_FEAT_TSC_DEADLINE  (1u << 2)
#define CPU_FEAT_INVARIANT_TSC (1u << 3)
#define CPU_FEAT_FSGSBASE      (1u << 4)

/* Saved user registers of the in-flight syscall, filled by syscall_entry.
   Lives at a fixed offset in struct cpu so the entry path can store to it
   through the GS base without a scratch register. */
struct cpu_syscall_regs {
    uint64_t rip;
    uint64_t rsp;
    uint64_t rflags;
    uint64_t rbx;
    uint64_t rbp;
    uint64_t r12;
    uint64_t r13;
    uint64_t r14;
    uint64_t r15;
};

/* Per-CPU runqueue: circular list (thread next/prev) of every thread
   assigned to this CPU, including the running one. The idle thread is not
   on the list; it is the fallback when no listed thread is READY. */
struct runqueue {
    struct thread *head;
    volatile int nr_running;
    spinlock_t lock;
};

/* Per-CPU state, pointed to by the GS base (GS:[0] == &cpu->self).
   Layout is load-bearing: syscall.S and switch.S use the byte offsets
   below directly (16 = kstack_top, 24 = syscall_user_rsp,
   32 = uregs, 196 = tss.rsp[0]); cpu.c static-asserts them. */
struct cpu {
    struct cpu *self;                 /* offset 0: GS:[0] fast path */
    struct thread *current;           /* offset 8 */
    uint64_t kstack_top;              /* offset 16: syscall entry stack */
    uint64_t syscall_user_rsp;        /* offset 24 */
    struct cpu_syscall_regs uregs;    /* offset 32 */

    uint32_t id;                      /* logical id (0 = BSP) */
    uint32_t apic_id;
    uint32_t state;                   /* enum cpu_state, atomic */
    uint32_t features;                /* CPU_FEAT_* bits */

    volatile int need_reschedule;
    int preempt_count;

    uint64_t ticks;
    uint64_t context_switches;
    uint64_t migrations;
    uint64_t boot_stack_top;          /* AP startup stack (trampoline RSP) */
    uint64_t boot_rsp;                /* parked AP-entry context slot */

    struct runqueue rq;
    uint64_t pad0;

    struct tss tss;                   /* offset 192; rsp[0] at 196 */
    uint64_t gdt[16];                 /* mirrors the boot GDT layout */
    uint8_t df_stack[4096] __attribute__((aligned(16)));

    /* Synchronous call-function slot (see smp_call_function). */
    void (*call_fn)(void *arg);
    void *call_arg;
    volatile uint64_t call_gen;
    volatile uint64_t call_done;
    volatile uint64_t tlb_seen_gen;   /* last TLB shootdown generation done */
    volatile uint64_t tlb_pending_gen; /* generation the next IPI must ack */
    uint64_t stats_ipi_resched;
    uint64_t stats_ipi_call;
    uint64_t stats_ipi_tlb;

    uint32_t phys_core_id;
    uint32_t package_id;
    /* Scheduler capacity (§10): 1024 = fastest core, 0 treated as 1024.
       Filled per CPU from CPUID hybrid topology (leaf 7 + 0x1A, Intel);
       homogeneous machines report 1024 for every CPU. */
    uint32_t capacity;
    uint32_t core_type; /* 0 = performance/unknown, 1 = efficiency */
    int32_t numa_node;
    uint64_t tsc_hz;
    uint64_t tsc_deadline_per_tick; /* TSC deadline for the APIC timer (0 = periodic) */
    uint64_t next_deadline;        /* next periodic TSC deadline (TSC-deadline mode) */
    uint64_t oneshot_deadline;     /* armed early sleeper deadline (0 = none) */
    struct thread *idle;
    struct mmu_root *loaded_root;   /* address space currently in CR3 */
    volatile uint64_t tlb_pending_addr;
    volatile uint64_t tlb_pending_len; /* pages; ~0 = full flush */
    volatile uint64_t tlb_seq;      /* seqlock for the pending tuple */
    struct thread *fpu_owner;       /* thread whose FPU state is live */
    volatile uint64_t bugcheck_ack; /* set by the IPI stop handler (bugcheck) */
    uint64_t quota_last_ns;         /* sched_tick quota charging cursor */

    /* MCE deferred work (per-CPU ring: #MC producer on this CPU,
       thread-context consumer on this CPU). Top bit of an entry marks
       "frame was free when poisoned". The ring is SPSC and accessed
       with atomic acquire/release ops only: the producer stores the
       payload then publishes head (release); the consumer reads the
       payload (acquire) then advances tail (release). */
    uint64_t mce_pending[4];
    uint32_t mce_pend_head;
    uint32_t mce_pend_tail;
    uint32_t mce_dropped;
    uint32_t x2apic_mode;            /* cached IA32_APIC_BASE_MSR bit 10 */
} __attribute__((aligned(64)));

/* Make the GDT/TSS load path in tss.c and the trampoline agree: the TSS
   descriptor lives at GDT index 7, i.e. selector 7 * 8. */
#define CPU_TSS_SELECTOR 0x38

extern struct cpu g_cpus[AX_MAX_CPUS];

/* Set up the BSP's per-CPU storage and GS base. Runs first in kmain,
   before serial/HAL init, from the raw axboot command line. */
void cpu_init_early(const char *cmdline);

/* Build the logical CPU table from ACPI MADT (+ CPUID topology).
   Call once APIC init has mapped the LAPIC (needs the BSP APIC id). */
int cpu_discover(void);

/* Current CPU via the GS base; falls back to the BSP slot before GS is
   programmed (early boot). Never returns NULL. */
struct cpu *cpu_current(void);
struct cpu *cpu_by_id(uint32_t id);
uint32_t cpu_count(void);
uint32_t cpu_online_count(void);
uint64_t cpu_online_mask(void);
bool cpu_is_online(uint32_t id);

/* Atomic state transition; maintains the online mask for CPU_ONLINE. */
void cpu_update_state(struct cpu *cpu, uint32_t state);

bool cpu_want_x2apic(void);

/* Per-CPU GDT/TSS construction (BSP tss_init and AP startup share this). */
void cpu_gdt_init(struct cpu *cpu);
void cpu_gdt_load(struct cpu *cpu);

/* Scheduler capacity/core type of the CALLING CPU from CPUID hybrid
 * topology (§10): must run on the CPU it describes (AP entry / BSP).
 * Performance core = 1024; efficiency cores get a smaller starting
 * value to tune per hardware. Homogeneous parts stay at 1024. */
void cpu_probe_capacity(struct cpu *cpu);

/* Scheduler bring-up switches (cmdline, default on): tscdeadline=0
   forces the periodic APIC timer, hybrid=0 disables core-type
   placement, schedfg=0 disables foreground weighting. Used to bisect
   responsiveness reports on real hardware. */
bool cpu_tsc_deadline_disabled(void);
bool cpu_hybrid_disabled(void);
bool cpu_schedfg_disabled(void);

/* Preemption control (per-CPU count; the scheduler checks it before
   switching away from the current thread). */
void cpu_preempt_disable(void);
void cpu_preempt_enable(void);
bool cpu_preempt_disabled(void);

#endif
