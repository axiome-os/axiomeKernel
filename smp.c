#include "smp.h"
#include "apic.h"
#include "cpu.h"
#include "idt.h"
#include "pmm.h"
#include "printk.h"
#include "string.h"
#include "syscall.h"
#include "sched.h"
#include "arch/x86_64/mmu.h"
#include "arch_mmu.h"
#include "hal/cshim.h"
#ifndef PAGE_SIZE
#define PAGE_SIZE 4096
#endif

extern char trampoline_start;
extern char trampoline_end;
extern char tramp_gdtr_temp;
extern char tramp_gdt_temp;
extern char tramp_cr3;
extern char tramp_cr0;
extern char tramp_cr4;
extern char tramp_gdtr;
extern char tramp_idtr;
extern char tramp_stack;
extern char tramp_cpu;
extern char tramp_entry;
extern char tramp_lm64;
extern char tramp_lm64_off;
extern struct idt_entry idt_table[256];


/* Per-AP trampoline pages: logical CPU i uses page
   TRAMPOLINE_BASE + i * PAGE_SIZE (SIPI vector = page >> 12), all
   inside the PMM-reserved low 1 MiB. */
#define TRAMPOLINE_BASE 0x8000ULL

static uint64_t smp_trampoline_phys(struct cpu *cpu)
{
    return TRAMPOLINE_BASE + (uint64_t)cpu->id * PAGE_SIZE;
}

static uint64_t desc_with_base(uint64_t templ, uint64_t base)
{
    return (templ & ~(0xFFULL << 56 | 0xFFFFFFULL << 16)) |
           ((base & 0xFFFFFFULL) << 16) | ((base >> 24) << 56);
}

struct gdtr_rec {
    uint16_t limit;
    uint64_t base;
} __attribute__((packed));

static uint64_t s_tlb_generation;
static spinlock_t s_tlb_lock = SPINLOCK_INIT; /* serializes publishing */
static volatile uint64_t s_call_generation;
static spinlock_t s_call_lock = SPINLOCK_INIT;

static uint64_t smp_rdtsc(void)
{
    uint32_t lo, hi;
    __asm__ volatile("rdtsc" : "=a"(lo), "=d"(hi));
    return ((uint64_t)hi << 32) | lo;
}

static uint64_t smp_tsc_hz(void)
{
    uint64_t hz = g_cpus[0].tsc_hz;
    return hz ? hz : 2000000000ULL;
}

/* Approximate busy delays for INIT/SIPI settling (before clock.c's TSC
   calibration exists). Bounded rdtsc waits - accuracy only needs to be
   "at least" the requested interval, and pauses yield the bus. */
static void smp_delay_us(uint64_t us)
{
    uint64_t cycles = us * (smp_tsc_hz() / 1000000ULL);
    uint64_t end = smp_rdtsc() + cycles;
    while ((int64_t)(smp_rdtsc() - end) < 0)
        hal_cpu_pause();
}

static void smp_delay_ms(uint64_t ms)
{
    smp_delay_us(ms * 1000ULL);
}

static void smp_barrier(void)
{
    __asm__ volatile("mfence" ::: "memory");
}

static uintptr_t tramp_off(char *sym)
{
    return (uintptr_t)(sym - &trampoline_start);
}

static void smp_prepare_trampoline(struct cpu *cpu)
{
    uint64_t page_phys = smp_trampoline_phys(cpu);
    uint8_t *page = (uint8_t *)(uintptr_t)page_phys;
    size_t blob = (size_t)(&trampoline_end - &trampoline_start);
    struct gdtr_rec *gdtr_temp = (struct gdtr_rec *)(page + tramp_off(&tramp_gdtr_temp));
    struct gdtr_rec *gdtr = (struct gdtr_rec *)(page + tramp_off(&tramp_gdtr));
    struct gdtr_rec *idtr = (struct gdtr_rec *)(page + tramp_off(&tramp_idtr));
    uint64_t cr3;

    if (blob > 4096)
    {
        printk("SMP: trampoline blob %lu bytes exceeds one page!\n",
               (unsigned long)blob);
        return;
    }

    __builtin_memcpy(page, &trampoline_start, blob);

    /* Temp GDT (null + 4 entries) used until the per-CPU GDT loads.
       code32/data32 bases are this AP's page (the 16/32-bit stages are
       page-relative); code64/data64 keep base 0. */
    gdtr_temp->limit = 5 * 8 - 1;
    gdtr_temp->base = page_phys + tramp_off(&tramp_gdt_temp);
    {
        uint64_t *gdt = (uint64_t *)(page + tramp_off(&tramp_gdt_temp));
        gdt[1] = desc_with_base(0x00CF9A000000FFFFULL, page_phys);
        gdt[2] = desc_with_base(0x00CF92000000FFFFULL, page_phys);
    }
    /* Long-mode far-jump offset is a linear address (code64 base 0). */
    *(uint32_t *)(page + tramp_off(&tramp_lm64_off)) =
        (uint32_t)(page_phys + tramp_off(&tramp_lm64));

    /* CR3 takes the physical root: the kernel tables are shared, so the
       AP runs on identical mappings (identity + higher-half alias). */
    __asm__ volatile("mov %%cr3, %0" : "=r"(cr3));
    cr3 &= 0x000FFFFFFFFFF000ULL;
    *(uint64_t *)(page + tramp_off(&tramp_cr3)) = cr3;

    /* CR0/CR4 wholesale from the BSP (see trampoline.S): INIT reset
       values would leave caches disabled and SSE unavailable. */
    {
        uint64_t cr0, cr4;
        __asm__ volatile("mov %%cr0, %0" : "=r"(cr0));
        __asm__ volatile("mov %%cr4, %0" : "=r"(cr4));
        *(uint64_t *)(page + tramp_off(&tramp_cr0)) = cr0;
        *(uint64_t *)(page + tramp_off(&tramp_cr4)) = cr4;
    }

    gdtr->limit = 16 * 8 - 1;
    gdtr->base = (uint64_t)(uintptr_t)cpu->gdt;

    /* The per-AP IDTR points at the shared idt_table: every gate
       installed by isr_init is visible to every AP, including
       vector 0xFE (the APIC error vector). */
    idtr->limit = 256 * 16 - 1;
    idtr->base = (uint64_t)(uintptr_t)idt_table;

    *(uint64_t *)(page + tramp_off(&tramp_stack)) = cpu->boot_stack_top;
    *(uint64_t *)(page + tramp_off(&tramp_cpu)) = (uint64_t)(uintptr_t)cpu;
    *(uint64_t *)(page + tramp_off(&tramp_entry)) =
        (uint64_t)(uintptr_t)&smp_ap_entry;

    smp_barrier();
}

static int smp_wait_online(struct cpu *cpu, uint64_t timeout_ms)
{
    uint64_t cycles = timeout_ms * (smp_tsc_hz() / 1000ULL);
    uint64_t end = smp_rdtsc() + cycles;
    while (__atomic_load_n(&cpu->state, __ATOMIC_ACQUIRE) != CPU_ONLINE)
    {
        if ((int64_t)(smp_rdtsc() - end) >= 0)
            return -1;
        hal_cpu_pause();
    }
    return 0;
}

static void smp_test_call(void *arg)
{
    struct cpu *cpu = (struct cpu *)arg;
    cpu->stats_ipi_call++;
}

/* Prepare one AP (stack, GDT, trampoline page). Returns 0 on success;
   the INIT/SIPI sends happen for all APs together in smp_init so the
   per-AP settle delays overlap instead of serializing. */
static int smp_prepare_ap(struct cpu *cpu)
{
    uint64_t stack_frames = 8; /* 32 KiB boot stack */
    void *stack = pmm_alloc_frames(stack_frames);

    if (!stack)
    {
        printk("SMP: cpu%u: no boot stack, skipping\n", cpu->id);
        cpu_update_state(cpu, CPU_FAILED);
        return -1;
    }
    cpu->boot_stack_top = (uint64_t)(uintptr_t)stack + stack_frames * PAGE_SIZE;
    cpu->kstack_top = cpu->boot_stack_top;

    cpu_gdt_init(cpu);
    cpu_update_state(cpu, CPU_STARTING);
    smp_prepare_trampoline(cpu);
    return 0;
}

void smp_init(void)
{
    uint32_t n = (uint32_t)cpu_discover();

    if (n <= 1)
    {
        printk("SMP: single CPU (apic %u)\n", g_cpus[0].apic_id);
        return;
    }

    uint64_t prepared_mask = 0;
    for (uint32_t i = 1; i < n; i++)
    {
        if (smp_prepare_ap(&g_cpus[i]) == 0)
            prepared_mask |= (1ULL << i);
    }

    /* Parallel bring-up: INIT assert all, one 10 ms settle (per the
       Intel MP spec, between INIT assert and deassert), INIT deassert
       all, then SIPI all (twice, 200 us apart), then collect
       acknowledgements (already-online APs return instantly; a dead
       AP costs one 2 s wait total, not per AP in sequence). */
    uint32_t started = 0;
    for (uint32_t i = 1; i < n; i++)
    {
        if (prepared_mask & (1ULL << i))
            started++;
    }
    printk("SMP: starting %u AP(s) in parallel\n", started);
    for (uint32_t i = 1; i < n; i++)
    {
        if (prepared_mask & (1ULL << i))
            apic_send_init_assert(g_cpus[i].apic_id);
    }
    smp_delay_ms(10);
    for (uint32_t i = 1; i < n; i++)
    {
        if (prepared_mask & (1ULL << i))
            apic_send_init_deassert(g_cpus[i].apic_id);
    }
    for (uint32_t i = 1; i < n; i++)
    {
        if (prepared_mask & (1ULL << i))
            apic_send_sipi(g_cpus[i].apic_id,
                           (uint8_t)(smp_trampoline_phys(&g_cpus[i]) >> 12));
    }
    smp_delay_us(200);
    for (uint32_t i = 1; i < n; i++)
    {
        if (prepared_mask & (1ULL << i))
            apic_send_sipi(g_cpus[i].apic_id,
                           (uint8_t)(smp_trampoline_phys(&g_cpus[i]) >> 12));
    }
    for (uint32_t i = 1; i < n; i++)
    {
        struct cpu *cpu = &g_cpus[i];
        if (!(prepared_mask & (1ULL << i)))
            continue;
        if (smp_wait_online(cpu, 2000) != 0)
        {
            printk("SMP: cpu%u (apic %u) did not come online, continuing without it\n",
                   cpu->id, cpu->apic_id);
            cpu_update_state(cpu, CPU_FAILED);
            continue;
        }
        printk("SMP: cpu%u (apic %u) online\n", cpu->id, cpu->apic_id);
    }

    /* Phase-2 acceptance check: a synchronous call-function IPI to every
       AP that came online must execute exactly once per AP. */
    for (uint32_t i = 1; i < n; i++)
    {
        struct cpu *cpu = &g_cpus[i];
        if (!cpu_is_online(i))
            continue;
        printk("SMP: call-function IPI -> cpu%u\n", i);
        if (smp_call_function(i, smp_test_call, cpu) != 0)
            printk("SMP: cpu%u failed call-function self-test\n", i);
        printk("SMP: call-function IPI <- cpu%u\n", i);
        if (cpu->stats_ipi_call != 1)
            printk("SMP: WARNING cpu%u call-function self-test ran %lu times\n",
                   i, (unsigned long)cpu->stats_ipi_call);
    }

    printk("SMP: %u CPU(s) online of %u discovered\n",
           cpu_online_count(), n);
}

void smp_ap_entry(struct cpu *cpu)
{
    printk("SMP: cpu%u entry (apic %u)\n", cpu->id, cpu->apic_id);
    /* Mirror the BSP's early control-register state (CET off, SCE on). */
    __asm__ volatile(
        "mov %%cr4, %%rax\n"
        "btr $20, %%rax\n"
        "btr $21, %%rax\n"
        "btr $22, %%rax\n"
        "mov %%rax, %%cr4\n"
        ::: "rax", "memory");
    {
        uint32_t lo, hi;
        __asm__ volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(0xC0000080u));
        lo |= 1u;
        __asm__ volatile("wrmsr" : : "a"(lo), "d"(hi), "c"(0xC0000080u));
    }

    syscall_cpu_init();
    mmu_pat_init(); /* IA32_PAT is a per-CPU MSR */
    cpu_probe_capacity(cpu); /* heterogeneous-core capacity (§10) */
    apic_cpu_init(cpu);
    /* x2APIC mode (IA32_APIC_BASE_MSR bit 10) is switched after the
       SMP INIT/SIPI sequence: in x2APIC mode the MMIO ICR registers
       are reserved, so ICR traffic has to use the x2APIC ICR MSRs. */
    apic_switch_x2apic();

    /* Scheduler hook: creates this CPU's idle thread, marks the CPU
       online, and switches to the idle thread (never returns). */
    sched_ap_start(cpu);

    printk("SMP: cpu%u: sched_ap_start returned (BUG)\n", cpu->id);
    for (;;)
        hal_cpu_halt();
}

void smp_send_reschedule(uint32_t cpu_id)
{
    struct cpu *target = cpu_by_id(cpu_id);
    if (!target || target == cpu_current() || !cpu_is_online(cpu_id))
        return;
    apic_send_ipi(target->apic_id, IPI_VECTOR_RESCHEDULE);
}

int smp_call_function(uint32_t cpu_id, smp_call_fn_t fn, void *arg)
{
    struct cpu *target = cpu_by_id(cpu_id);
    if (!target || !fn)
        return -1;
    if (target == cpu_current())
    {
        fn(arg);
        return 0;
    }
    if (!cpu_is_online(cpu_id))
        return -1;

    unsigned long call_flags = spin_lock_irq(&s_call_lock);
    uint64_t gen = __atomic_add_fetch(&s_call_generation, 1, __ATOMIC_ACQ_REL);
    target->call_fn = fn;
    target->call_arg = arg;
    __atomic_store_n(&target->call_gen, gen, __ATOMIC_RELEASE);
    apic_send_ipi(target->apic_id, IPI_VECTOR_CALL);
    uint64_t spins = 100000000ULL;
    while (__atomic_load_n(&target->call_done, __ATOMIC_ACQUIRE) != gen &&
           spins--)
        hal_cpu_pause();
    int rc = __atomic_load_n(&target->call_done, __ATOMIC_ACQUIRE) == gen
                 ? 0 : -1;
    if (rc != 0)
    {
        /* Stop routing future work to an AP that failed to service this IPI. */
        cpu_update_state(target, CPU_FAILED);
        printk("SMP: call-function timeout on cpu%u\n", cpu_id);
    }
    spin_unlock_irq(&s_call_lock, call_flags);
    return rc;
}

void smp_tlb_flush_local(void)
{
    uint64_t cr3;
    __asm__ volatile("mov %%cr3, %0" : "=r"(cr3) : : "memory");
    __asm__ volatile("mov %0, %%cr3" : : "r"(cr3) : "memory");
}

uint64_t smp_cpus_with_root(void *root)
{
    uint64_t online = cpu_online_mask();
    if (!root || root == (void *)mmu_kernel_root())
        return online;
    uint64_t mask = 0;
    uint32_t n = cpu_count();
    for (uint32_t i = 0; i < n; i++)
    {
        if (cpu_is_online(i) &&
            (void *)__atomic_load_n(&g_cpus[i].loaded_root,
                                    __ATOMIC_ACQUIRE) == root)
            mask |= (1ULL << i);
    }
    return mask;
}

uint64_t smp_tlb_seen(uint32_t cpu_id)
{
    if (cpu_id >= AX_MAX_CPUS || !cpu_is_online(cpu_id))
        return UINT64_MAX;
    return __atomic_load_n(&g_cpus[cpu_id].tlb_seen_gen, __ATOMIC_ACQUIRE);
}

/* Publish one shootdown tuple to a target CPU under its seqlock:
   odd seq = write in progress, addr/len/gen store in between, even =
   ready. The handler retries on odd/torn reads. */
static void tlb_publish(struct cpu *c, uint64_t gen, uint64_t virt, uint64_t npages)
{
    __atomic_add_fetch(&c->tlb_seq, 1, __ATOMIC_ACQ_REL); /* -> odd */
    __atomic_store_n(&c->tlb_pending_addr, virt, __ATOMIC_RELAXED);
    __atomic_store_n(&c->tlb_pending_len, npages, __ATOMIC_RELAXED);
    __atomic_store_n(&c->tlb_pending_gen, gen, __ATOMIC_RELEASE);
    __atomic_add_fetch(&c->tlb_seq, 1, __ATOMIC_RELEASE); /* -> even */
}

uint64_t smp_tlb_shootdown_for(void *root, uint64_t virt, uint64_t npages,
                               uint64_t *ack_mask_out)
{
    struct cpu *me = cpu_current();

    unsigned long tlb_flags = spin_lock_irq(&s_tlb_lock);
    uint64_t gen = __atomic_add_fetch(&s_tlb_generation, 1, __ATOMIC_ACQ_REL);
    __atomic_store_n(&me->tlb_seen_gen, gen, __ATOMIC_RELEASE);

    /* Snapshot targets under the publishing lock, after the generation
       bump: mmu_switch publishes loaded_root (release) before writing
       CR3, so a CPU that starts running this root after the snapshot
       can only walk page tables already cleared by the unmap path
       that precedes this call - it cannot cache a stale entry. */
    uint64_t online = cpu_online_mask();
    uint64_t targets = smp_cpus_with_root(root);

    uint64_t others = targets & online & ~(1ULL << me->id);
    uint32_t n = cpu_count();
    for (uint32_t i = 0; i < n; i++)
    {
        if (others & (1ULL << i))
        {
            /* Single mailbox slot: if the target hasn't drained the
               previous shootdown yet, this publish would overwrite
               its range while both generations get acked. Merge to a
               full flush, which covers the overwritten range too. */
            uint64_t pg = __atomic_load_n(&g_cpus[i].tlb_pending_gen,
                                          __ATOMIC_ACQUIRE);
            uint64_t seen = __atomic_load_n(&g_cpus[i].tlb_seen_gen,
                                            __ATOMIC_ACQUIRE);
            if (pg != 0 && pg > seen)
                tlb_publish(&g_cpus[i], gen, ~0ULL, ~0ULL);
            else
                tlb_publish(&g_cpus[i], gen, virt, npages);
        }
    }
    if (others)
    {
        if (others == (online & ~(1ULL << me->id)))
            apic_send_ipi_all_but_self(IPI_VECTOR_TLB);
        else
        {
            for (uint32_t i = 0; i < n; i++)
            {
                if (others & (1ULL << i))
                    apic_send_ipi(g_cpus[i].apic_id, IPI_VECTOR_TLB);
            }
        }
    }
    spin_unlock_irq(&s_tlb_lock, tlb_flags);

    if (ack_mask_out)
        *ack_mask_out = targets;
    return gen;
}

uint64_t smp_tlb_shootdown(void)
{
    uint64_t mask;
    return smp_tlb_shootdown_for((void *)mmu_kernel_root(), ~0ULL, ~0ULL, &mask);
}

uint64_t smp_tlb_min_seen_gen(void)
{
    uint64_t min = UINT64_MAX;
    uint32_t count = cpu_count();
    int any = 0;
    for (uint32_t i = 0; i < count; i++)
    {
        if (!cpu_is_online(i))
            continue;
        uint64_t seen = __atomic_load_n(&g_cpus[i].tlb_seen_gen,
                                        __ATOMIC_ACQUIRE);
        if (!any || seen < min)
            min = seen;
        any = 1;
    }
    return any ? min : 0;
}

void smp_ipi_reschedule_handler(void *ctx, void *frame)
{
    (void)ctx;
    (void)frame;
    struct cpu *c = cpu_current();
    c->need_reschedule = 1;
    c->stats_ipi_resched++;
    apic_eoi();
    /* Yield right here if allowed (same pattern as the timer tick):
       the flag is also re-checked on every tick for preempt-off CPUs. */
    sched_reschedule_check();
}

uint64_t smp_tlb_shootdown_count(void)
{
    return __atomic_load_n(&s_tlb_generation, __ATOMIC_ACQUIRE);
}

void smp_ipi_tlb_handler(void *ctx, void *frame)
{
    (void)ctx;
    (void)frame;
    struct cpu *c = cpu_current();
    c->stats_ipi_tlb++;
    /* Drain loop: a newer publish can land while we flush. Re-read the
       mailbox after each flush; anything beyond the generation we
       just flushed gets a full flush (its range may have overwritten
       the tuple we read). Terminates when pending == flushed. */
    uint64_t flushed = 0;
    for (;;)
    {
        uint64_t gen, addr, len;
        for (;;)
        {
            uint64_t s1 = __atomic_load_n(&c->tlb_seq, __ATOMIC_ACQUIRE);
            if (s1 & 1)
            {
                hal_cpu_pause();
                continue;
            }
            gen = __atomic_load_n(&c->tlb_pending_gen, __ATOMIC_RELAXED);
            addr = __atomic_load_n(&c->tlb_pending_addr, __ATOMIC_RELAXED);
            len = __atomic_load_n(&c->tlb_pending_len, __ATOMIC_RELAXED);
            uint64_t s2 = __atomic_load_n(&c->tlb_seq, __ATOMIC_ACQUIRE);
            if (s1 == s2)
                break;
        }
        if (gen == flushed)
            break;
        if (flushed != 0 || len == ~0ULL || len > 64)
        {
            smp_tlb_flush_local();
        }
        else
        {
            uint64_t base = addr & ~0xFFFULL;
            for (uint64_t i = 0; i < len; i++)
            {
                uint64_t va = base + i * PAGE_SIZE;
                __asm__ volatile("invlpg (%0)" : : "r"(va) : "memory");
            }
        }
        flushed = gen;
        __atomic_store_n(&c->tlb_seen_gen, gen, __ATOMIC_RELEASE);
    }
    apic_eoi();
}

void smp_ipi_call_handler(void *ctx, void *frame)
{
    (void)ctx;
    (void)frame;
    struct cpu *c = cpu_current();
    uint64_t gen = __atomic_load_n(&c->call_gen, __ATOMIC_ACQUIRE);
    if (gen && gen != __atomic_load_n(&c->call_done, __ATOMIC_ACQUIRE))
    {
        if (c->call_fn)
            c->call_fn(c->call_arg);
        __atomic_store_n(&c->call_done, gen, __ATOMIC_RELEASE);
    }
    apic_eoi();
}

void smp_ipi_stop_handler(void *ctx, void *frame)
{
    (void)ctx;
    (void)frame;
    __atomic_store_n(&cpu_current()->bugcheck_ack, 1, __ATOMIC_RELEASE);
    apic_eoi();
    __asm__ volatile("cli");
    for (;;)
        hal_cpu_halt();
}
