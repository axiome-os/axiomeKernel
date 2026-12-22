#include "cpu.h"
#include "acpi.h"
#include "apic.h"
#include "printk.h"
#include "string.h"
#include "hal/cshim.h"

extern char bootstrap_stack_top;

/* The asm fast paths (syscall.S, switch.S) hardcode these offsets. */
_Static_assert(offsetof(struct cpu, self) == 0, "GS:[0] must hold self");
_Static_assert(offsetof(struct cpu, current) == 8, "cpu.current offset");
_Static_assert(offsetof(struct cpu, kstack_top) == 16, "cpu.kstack_top offset");
_Static_assert(offsetof(struct cpu, syscall_user_rsp) == 24, "cpu.syscall_user_rsp offset");
_Static_assert(offsetof(struct cpu, uregs) == 32, "cpu.uregs offset");
_Static_assert(offsetof(struct cpu, tss) + 4 == 196, "cpu.tss.rsp[0] offset");

struct cpu g_cpus[AX_MAX_CPUS];

static uint32_t s_cpu_count = 1;
static volatile uint64_t s_online_mask; /* bit i set iff CPU i is ONLINE */
static int s_want_x2apic;
static uint32_t s_max_cpus = AX_MAX_CPUS;
static int s_smp_disabled;
static int s_no_tsc_deadline;
static int s_no_hybrid;
static int s_no_schedfg;

bool cpu_tsc_deadline_disabled(void)
{
    return s_no_tsc_deadline != 0;
}

bool cpu_hybrid_disabled(void)
{
    return s_no_hybrid != 0;
}

bool cpu_schedfg_disabled(void)
{
    return s_no_schedfg != 0;
}

static void cpu_wrmsr(uint32_t msr, uint64_t value)
{
    uint32_t lo = (uint32_t)value;
    uint32_t hi = (uint32_t)(value >> 32);
    __asm__ volatile("wrmsr" : : "a"(lo), "d"(hi), "c"(msr) : "memory");
}

static void cpu_cpuid(uint32_t leaf, uint32_t subleaf, uint32_t *eax,
                      uint32_t *ebx, uint32_t *ecx, uint32_t *edx)
{
    __asm__ volatile("cpuid"
                     : "=a"(*eax), "=b"(*ebx), "=c"(*ecx), "=d"(*edx)
                     : "a"(leaf), "c"(subleaf));
}

static uint32_t cpu_max_leaf(void)
{
    uint32_t eax, ebx, ecx, edx;
    cpu_cpuid(0, 0, &eax, &ebx, &ecx, &edx);
    return eax;
}

/* TSC frequency from CPUID leaves 0x15/0x16 (Intel SDM). Intel defines
   leaf 0x15 as TSC = crystal(ECX) * EBX / EAX; parts that report EBX=0
   for leaf 0x15 (AMD) or ECX=0 (no crystal info) yield nothing here.
   Such a part is calibrated against the PIT later (apic_calibrate_tsc).
   Returning 0 means "unknown: calibrate" - never guess a nominal rate,
   a wrong tsc_hz turns the TSC-deadline APIC timer into an interrupt
   storm (the deadline falls in the past before the handler returns). */
static uint64_t cpu_tsc_hz_probe(void)
{
    uint32_t eax, ebx, ecx, edx;
    uint32_t max = cpu_max_leaf();

    if (max >= 0x15)
    {
        cpu_cpuid(0x15, 0, &eax, &ebx, &ecx, &edx);
        if (eax && ebx && ecx)
            return (uint64_t)ecx * ebx / eax;
    }
    if (max >= 0x16)
    {
        cpu_cpuid(0x16, 0, &eax, &ebx, &ecx, &edx);
        if (eax & 0xFFFFu)
            return (uint64_t)(eax & 0xFFFFu) * 1000000ULL;
    }
    return 0;
}

static void cpu_fill_features(struct cpu *cpu)
{
    uint32_t eax, ebx, ecx, edx;
    uint32_t feats = 0;

    cpu_cpuid(1, 0, &eax, &ebx, &ecx, &edx);
    if (edx & (1u << 9))
        feats |= CPU_FEAT_APIC;
    if (ecx & (1u << 21))
        feats |= CPU_FEAT_X2APIC;
    if (ecx & (1u << 24))
        feats |= CPU_FEAT_TSC_DEADLINE;
    if (ecx & (1u << 0))
        feats |= CPU_FEAT_FSGSBASE;

    if (cpu_max_leaf() >= 0x80000000u)
    {
        uint32_t eax2, ebx2, ecx2, edx2;
        cpu_cpuid(0x80000000u, 0, &eax2, &ebx2, &ecx2, &edx2);
        if (eax2 >= 0x80000007u)
        {
            cpu_cpuid(0x80000007u, 0, &eax2, &ebx2, &ecx2, &edx2);
            if (edx2 & (1u << 8))
                feats |= CPU_FEAT_INVARIANT_TSC;
        }
    }

    cpu->features = feats;
    cpu->tsc_hz = cpu_tsc_hz_probe();
}

/* Topology from CPUID leaf 0xB/0x1F on the BSP (homogeneous-SMP assumption):
   threads-per-core and cores-per-package shifts applied to the APIC id.
   QEMU/KVM and firmware enumerate APIC ids consistently with these masks,
   which is all the scheduler's SMT-aware placement needs. */
static void cpu_fill_topology(struct cpu *cpu)
{
    uint32_t eax, ebx, ecx, edx;
    uint32_t tpc_shift = 0, cpp_shift = 0;

    if (cpu_max_leaf() >= 0xB)
    {
        cpu_cpuid(0xB, 0, &eax, &ebx, &ecx, &edx);
        uint32_t mask = eax & 0x1F;
        while (mask && (mask & 1) == 0)
        {
            mask >>= 1;
            tpc_shift++;
        }
        uint32_t level = (ecx >> 8) & 0xFF;
        (void)level;
        cpu_cpuid(0xB, 1, &eax, &ebx, &ecx, &edx);
        uint32_t cmask = eax & 0x1F;
        while (cmask && (cmask & 1) == 0)
        {
            cmask >>= 1;
            cpp_shift++;
        }
        /* Leaf 0xB subleaf 1 reports cores-per-package mask; the package
           shift is that mask's bit width, already counted above minus the
           threads shift when both levels are present. */
        if (cpp_shift < tpc_shift)
            cpp_shift = tpc_shift;
    }

    cpu->phys_core_id = cpu->apic_id >> tpc_shift;
    cpu->package_id = cpp_shift ? cpu->apic_id >> cpp_shift : 0;
    cpu->numa_node = -1;
}

/* Starting capacity of an efficiency core, per mille of a performance
 * core (1024). A conservative tune point from the design's "every
 * numeric value is a starting point": E-cores are roughly 70% of a
 * P-core on current Intel parts. Per-family calibration is future work. */
#define SCHED_EFF_CAPACITY 704

void cpu_probe_capacity(struct cpu *cpu)
{
    if (!cpu)
        return;
    cpu->capacity = 1024;
    cpu->core_type = 0;
    uint32_t eax, ebx, ecx, edx;
    uint32_t max = cpu_max_leaf();
    if (max < 7)
        return;
    cpu_cpuid(7, 0, &eax, &ebx, &ecx, &edx);
    if (!(edx & (1u << 15)))
        return; /* not a hybrid part */
    if (max < 0x1A)
        return;
    cpu_cpuid(0x1A, 0, &eax, &ebx, &ecx, &edx);
    uint32_t core_type = (eax >> 24) & 0xFF;
    /* 0x20 = Intel Atom (efficiency), 0x40 = Intel Core (performance). */
    if (core_type == 0x20)
    {
        cpu->core_type = 1;
        cpu->capacity = SCHED_EFF_CAPACITY;
    }
}

static const char *cpu_cmdline_find(const char *cmdline, const char *key)
{
    size_t klen = __builtin_strlen(key);
    const char *p = cmdline;
    while (p && *p)
    {
        if (__builtin_strncmp(p, key, klen) == 0)
            return p + klen;
        p++;
    }
    return 0;
}

void cpu_init_early(const char *cmdline)
{
    struct cpu *bsp = &g_cpus[0];

    memset(bsp, 0, sizeof(*bsp));
    bsp->self = bsp;
    bsp->id = 0;
    bsp->capacity = 1024;
    bsp->state = CPU_ONLINE;
    bsp->numa_node = -1;
    bsp->kstack_top = (uint64_t)&bootstrap_stack_top;
    cpu_fill_features(bsp);
    cpu_fill_topology(bsp);
    cpu_probe_capacity(bsp);

    s_cpu_count = 1;
    __atomic_store_n(&s_online_mask, 1ULL, __ATOMIC_RELEASE);

    if (cmdline)
    {
        const char *v;
        if (cpu_cmdline_find(cmdline, "smp=0"))
            s_smp_disabled = 1;
        if ((v = cpu_cmdline_find(cmdline, "maxcpus=")) != 0)
        {
            uint32_t n = 0;
            while (*v >= '0' && *v <= '9')
            {
                n = n * 10 + (uint32_t)(*v - '0');
                v++;
            }
            if (n >= 1)
                s_max_cpus = n < AX_MAX_CPUS ? n : AX_MAX_CPUS;
        }
        if (cpu_cmdline_find(cmdline, "x2apic=1"))
            s_want_x2apic = 1;
        if (cpu_cmdline_find(cmdline, "tscdeadline=0"))
            s_no_tsc_deadline = 1;
        if (cpu_cmdline_find(cmdline, "hybrid=0"))
            s_no_hybrid = 1;
        if (cpu_cmdline_find(cmdline, "schedfg=0"))
            s_no_schedfg = 1;
    }

    /* GS base = &cpu: kernel-mode %gs:0 reads reach this CPU's storage.
       Userspace never writes the GS base (libc TLS uses FS descriptors)
       and WRGSBASE is not enabled by the kernel, so the kernel GS base
       stays valid across ring transitions without SWAPGS (see docs/smp.md). */
    cpu_wrmsr(0xC0000101u, (uint64_t)(uintptr_t)bsp);
}

int cpu_discover(void)
{
    uint32_t bsp_apic = apic_get_id();
    int madts = acpi_cpu_count();
    uint32_t count = 0;
    int bsp_idx = -1;
    int i;

    for (i = 0; i < madts; i++)
    {
        uint32_t id, flags;
        int is_x2;
        if (acpi_cpu_info(i, &id, &flags, &is_x2) != 0)
            continue;
        if (!(flags & 1u))
            continue; /* MADT enabled bit clear: not a usable CPU */
        if (id == bsp_apic)
            bsp_idx = i;
    }

    if (s_smp_disabled || madts == 0 || bsp_idx < 0)
    {
        if (s_smp_disabled)
            printk("SMP: disabled by cmdline, single CPU\n");
        else if (madts == 0)
            printk("SMP: no MADT CPU entries, assuming BSP only (apic %u)\n",
                   bsp_apic);
        else
            printk("SMP: BSP apic id %u not in MADT, BSP only\n", bsp_apic);
        g_cpus[0].apic_id = bsp_apic;
        cpu_fill_topology(&g_cpus[0]);
        s_cpu_count = 1;
        return 1;
    }

    /* BSP first (logical id 0), then the remaining enabled entries in
       MADT order. */
    for (int pass = 0; pass < 2; pass++)
    {
        for (i = 0; i < madts; i++)
        {
            uint32_t id, flags;
            int is_x2;
            if (acpi_cpu_info(i, &id, &flags, &is_x2) != 0)
                continue;
            if (!(flags & 1u))
                continue;
            if (pass == 0 && i != bsp_idx)
                continue;
            if (pass == 1 && i == bsp_idx)
                continue;
            if (count >= s_max_cpus || count >= AX_MAX_CPUS)
                break;

            struct cpu *cpu = &g_cpus[count];
            if (count == 0)
            {
                /* BSP slot is live: its GDT/TSS are loaded and its GS base
                   points here, and tss_init() already ran. Never memset
                   it - zeroing the GDT descriptors makes the next
                   interrupt return's CS reload #GP (selector 0x18). */
                cpu->id = 0;
                cpu->apic_id = id;
                cpu->numa_node = -1;
                cpu->state = CPU_ONLINE;
            }
            else
            {
                memset(cpu, 0, sizeof(*cpu));
                cpu->self = cpu;
                cpu->id = count;
                cpu->apic_id = id;
                cpu->capacity = 1024;
                cpu->numa_node = -1;
                cpu->features = g_cpus[0].features;
                cpu->tsc_hz = g_cpus[0].tsc_hz;
                cpu->state = CPU_OFFLINE;
            }
            cpu_fill_topology(cpu);
            count++;
        }
    }

    s_cpu_count = count;
    __atomic_store_n(&s_online_mask, count ? 1ULL : 0ULL, __ATOMIC_RELEASE);

    printk("SMP: %u logical CPU(s) from MADT (bsp apic %u, x2apic %s)\n",
           count, bsp_apic,
           (g_cpus[0].features & CPU_FEAT_X2APIC) ? "cpuid" : "none");
    for (uint32_t n = 0; n < count; n++)
    {
        struct cpu *c = &g_cpus[n];
        printk("SMP: cpu%u apic=%u core=%u pkg=%u feats=0x%x tsc=%lu MHz\n",
               c->id, c->apic_id, c->phys_core_id, c->package_id,
               c->features, (unsigned long)(c->tsc_hz / 1000000ULL));
    }
    return (int)count;
}

struct cpu *cpu_current(void)
{
    struct cpu *c;
    __asm__ volatile("mov %%gs:0, %0" : "=r"(c));
    /* Before cpu_init_early programs the GS base, %gs:0 reads phys 0.
       Validate by range before dereferencing so garbage cannot fault. */
    uintptr_t addr = (uintptr_t)c;
    uintptr_t base = (uintptr_t)&g_cpus[0];
    if (addr < base || addr - base >= sizeof(g_cpus) || c->self != c)
        return &g_cpus[0];
    return c;
}

struct cpu *cpu_by_id(uint32_t id)
{
    if (id >= s_cpu_count)
        return 0;
    return &g_cpus[id];
}

uint32_t cpu_count(void)
{
    return s_cpu_count;
}

bool cpu_is_online(uint32_t id)
{
    uint64_t mask = __atomic_load_n(&s_online_mask, __ATOMIC_ACQUIRE);
    return id < 64 && (mask & (1ULL << id)) != 0;
}

uint64_t cpu_online_mask(void)
{
    return __atomic_load_n(&s_online_mask, __ATOMIC_ACQUIRE);
}

uint32_t cpu_online_count(void)
{
    uint64_t mask = cpu_online_mask();
    uint32_t n = 0;
    while (mask)
    {
        n += (uint32_t)(mask & 1ULL);
        mask >>= 1;
    }
    return n;
}

void cpu_update_state(struct cpu *cpu, uint32_t state)
{
    __atomic_store_n(&cpu->state, state, __ATOMIC_RELEASE);
    if (state == CPU_ONLINE)
        __atomic_fetch_or(&s_online_mask, 1ULL << cpu->id, __ATOMIC_ACQ_REL);
    else if (state == CPU_OFFLINE || state == CPU_FAILED)
        __atomic_fetch_and(&s_online_mask, ~(1ULL << cpu->id),
                           __ATOMIC_ACQ_REL);
}

bool cpu_want_x2apic(void)
{
    return s_want_x2apic && (g_cpus[0].features & CPU_FEAT_X2APIC) != 0;
}

/* GDT layout must mirror boot.S exactly (selectors are ABI: IDT gates use
   0x18, STAR encodes 0x18/0x10, TSS is index 7). APs load this same shape
   from their own per-CPU storage; only the TSS descriptor differs. */
void cpu_gdt_init(struct cpu *cpu)
{
    static const uint64_t tmpl[7] = {
        0x0000000000000000ULL,
        0x00CF9A000000FFFFULL,
        0x00CF92000000FFFFULL,
        0x00AF9A000000FFFFULL,
        0x00CF92000000FFFFULL,
        0x00AFFA000000FFFFULL,
        0x00CFF2000000FFFFULL,
    };
    uint64_t tss_base;
    uint64_t limit;

    memset(cpu->gdt, 0, sizeof(cpu->gdt));
    for (int i = 0; i < 7; i++)
        cpu->gdt[i] = tmpl[i];

    memset(&cpu->tss, 0, sizeof(cpu->tss));
    cpu->tss.ist[0] = (uint64_t)(uintptr_t)(cpu->df_stack + sizeof(cpu->df_stack));
    cpu->tss.iomap_base = sizeof(cpu->tss);

    tss_base = (uint64_t)(uintptr_t)&cpu->tss;
    limit = sizeof(cpu->tss) - 1;
    cpu->gdt[7] = (limit & 0xFFFF)
                | ((tss_base & 0xFFFF) << 16)
                | (((tss_base >> 16) & 0xFF) << 32)
                | ((uint64_t)0x89 << 40)
                | ((((uint64_t)limit >> 16) & 0x0F) << 48)
                | (((uint64_t)(tss_base >> 24) & 0xFF) << 56);
    cpu->gdt[8] = tss_base >> 32;
}

void cpu_gdt_load(struct cpu *cpu)
{
    struct {
        uint16_t limit;
        uint64_t base;
    } __attribute__((packed)) gdtr;

    gdtr.limit = (uint16_t)(sizeof(cpu->gdt) - 1);
    gdtr.base = (uint64_t)(uintptr_t)cpu->gdt;
    __asm__ volatile("lgdt %0" : : "m"(gdtr) : "memory");
    __asm__ volatile("ltr %%ax" : : "a"((uint16_t)CPU_TSS_SELECTOR) : "memory");
}

void cpu_preempt_disable(void)
{
    cpu_current()->preempt_count++;
}

void cpu_preempt_enable(void)
{
    struct cpu *c = cpu_current();
    if (c->preempt_count > 0)
        c->preempt_count--;
}

bool cpu_preempt_disabled(void)
{
    return cpu_current()->preempt_count > 0;
}
