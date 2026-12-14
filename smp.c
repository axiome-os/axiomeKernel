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
#include "hal/cshim.h"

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
extern struct idt_entry idt_table[256];


#define TRAMPOLINE_PHYS 0x8000ULL
#define TRAMPOLINE_VECTOR 0x08

struct gdtr_rec {
    uint16_t limit;
    uint64_t base;
} __attribute__((packed));

static uint64_t s_tlb_generation;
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
    uint8_t *page = (uint8_t *)(uintptr_t)TRAMPOLINE_PHYS;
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

    /* Temp GDT (null + 4 entries) used until the per-CPU GDT loads. */
    gdtr_temp->limit = 5 * 8 - 1;
    gdtr_temp->base = TRAMPOLINE_PHYS + tramp_off(&tramp_gdt_temp);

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

static void smp_start_ap(struct cpu *cpu)
{
    uint64_t stack_frames = 8; /* 32 KiB boot stack, also the idle stack */
    void *stack = pmm_alloc_frames(stack_frames);

    if (!stack)
    {
        printk("SMP: cpu%u: no boot stack, skipping\n", cpu->id);
        cpu_update_state(cpu, CPU_FAILED);
        return;
    }
    cpu->boot_stack_top = (uint64_t)(uintptr_t)stack + stack_frames * PAGE_SIZE;
    cpu->kstack_top = cpu->boot_stack_top;

    cpu_gdt_init(cpu);
    cpu_update_state(cpu, CPU_STARTING);
    smp_prepare_trampoline(cpu);

    printk("SMP: cpu%u (apic %u) sending INIT/SIPI\n", cpu->id, cpu->apic_id);
    apic_send_init(cpu->apic_id);
    smp_delay_ms(10);
    apic_send_sipi(cpu->apic_id, TRAMPOLINE_VECTOR);
    smp_delay_us(200);
    apic_send_sipi(cpu->apic_id, TRAMPOLINE_VECTOR);

    if (smp_wait_online(cpu, 2000) != 0)
    {
        printk("SMP: cpu%u (apic %u) did not come online, continuing without it\n",
               cpu->id, cpu->apic_id);
        cpu_update_state(cpu, CPU_FAILED);
        return;
    }
    printk("SMP: cpu%u (apic %u) online\n", cpu->id, cpu->apic_id);
}

void smp_init(void)
{
    uint32_t n = (uint32_t)cpu_discover();

    if (n <= 1)
    {
        printk("SMP: single CPU (apic %u)\n", g_cpus[0].apic_id);
        return;
    }

    for (uint32_t i = 1; i < n; i++)
        smp_start_ap(&g_cpus[i]);

    /* Phase-2 acceptance check: a synchronous call-function IPI to every
       AP that came online must execute exactly once per AP. */
    for (uint32_t i = 1; i < n; i++)
    {
        struct cpu *cpu = &g_cpus[i];
        if (!cpu_is_online(i))
            continue;
        smp_call_function(i, smp_test_call, cpu);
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
    apic_cpu_init(cpu);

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

void smp_call_function(uint32_t cpu_id, smp_call_fn_t fn, void *arg)
{
    struct cpu *target = cpu_by_id(cpu_id);
    if (!target || !fn)
        return;
    if (target == cpu_current())
    {
        fn(arg);
        return;
    }
    if (!cpu_is_online(cpu_id))
        return;

    spin_lock(&s_call_lock);
    uint64_t gen = __atomic_add_fetch(&s_call_generation, 1, __ATOMIC_ACQ_REL);
    target->call_fn = fn;
    target->call_arg = arg;
    __atomic_store_n(&target->call_gen, gen, __ATOMIC_RELEASE);
    apic_send_ipi(target->apic_id, IPI_VECTOR_CALL);
    while (__atomic_load_n(&target->call_done, __ATOMIC_ACQUIRE) != gen)
        hal_cpu_pause();
    spin_unlock(&s_call_lock);
}

void smp_tlb_flush_local(void)
{
    uint64_t cr3;
    __asm__ volatile("mov %%cr3, %0" : "=r"(cr3) : : "memory");
    __asm__ volatile("mov %0, %%cr3" : : "r"(cr3) : "memory");
}

uint64_t smp_tlb_shootdown(void)
{
    uint64_t gen = __atomic_add_fetch(&s_tlb_generation, 1, __ATOMIC_ACQ_REL);
    uint32_t count = cpu_count();
    int others = 0;

    __atomic_store_n(&cpu_current()->tlb_seen_gen, gen, __ATOMIC_RELEASE);
    for (uint32_t i = 0; i < count; i++)
    {
        struct cpu *c = &g_cpus[i];
        if (c == cpu_current() || !cpu_is_online(i))
            continue;
        __atomic_store_n(&c->tlb_pending_gen, gen, __ATOMIC_RELEASE);
        others = 1;
    }
    if (others)
        apic_send_ipi_all_but_self(IPI_VECTOR_TLB);
    return gen;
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

void smp_ipi_tlb_handler(void *ctx, void *frame)
{
    (void)ctx;
    (void)frame;
    struct cpu *c = cpu_current();
    uint64_t gen = __atomic_load_n(&c->tlb_pending_gen, __ATOMIC_ACQUIRE);
    smp_tlb_flush_local();
    __atomic_store_n(&c->tlb_seen_gen, gen, __ATOMIC_RELEASE);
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
    apic_eoi();
    __asm__ volatile("cli");
    for (;;)
        hal_cpu_halt();
}
