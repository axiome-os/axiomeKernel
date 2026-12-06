#include "cpu.h"
#include "acpi.h"
#include "printk.h"

/* Static registry. Bounded for now; the MADT bounds the CPU count and
   this is documented in docs/smp.md. */
static struct cpu_info g_cpus[CPU_MAX];
static int g_cpu_total;

/* Phase 8: simple topology (NUMA) node table. */
static struct numa_node g_numa_nodes[CPU_NUMA_MAX];
static uint32_t g_numa_total;

/* Forward declaration for cpu_init's use. */
static void cpu_build_numa(void);

/* CPUID query helpers. */
static void cpuid_query(uint32_t leaf, uint32_t subleaf,
                         uint32_t *eax, uint32_t *ebx,
                         uint32_t *ecx, uint32_t *edx)
{
    __asm__ volatile("cpuid"
                     : "=a"(*eax), "=b"(*ebx), "=c"(*ecx), "=d"(*edx)
                     : "a"(leaf), "c"(subleaf));
}

/* Collect the CPUID feature bits we track. Only the BSP can be queried in
   Phase 1 (other CPUs run their own CPUID during AP startup). */
static void cpuid_discover_features(struct cpu_info *ci)
{
    uint32_t a, b, c, d;
    cpuid_query(0, 0, &a, &b, &c, &d);
    if (a < 1)
        return;
    cpuid_query(1, 0, &a, &b, &c, &d);
    uint32_t f = 0;
    if (d & (1u << 9))    f |= CPUF_APIC;   /* EDX bit 9: APIC on-chip */
    if (c & (1u << 21)) f |= CPUF_X2APIC;  /* ECX bit 21: x2APIC */
    if (c & (1u << 26)) f |= CPUF_XSAVE;  /* ECX bit 26: XSAVE */
    if (d & (1u << 25)) f |= CPUF_SSE;    /* EDX bit 25: SSE */
    if (d & (1u << 0))  f |= CPUF_FPU;   /* EDX bit 0: FPU */
    ci->features = f;
}

/* Register one MADT cpu entry as a logical CPU. UID is the ACPI processor
   UID; apic_id is the hardware APIC ID (0xFF when the CPU only has an
   x2APIC). */
static void cpu_add_entry(const struct acpi_cpu_entry *e)
{
    if (g_cpu_total >= CPU_MAX)
    {
        printk("[ SMP ] too many logical processors (max %d)\n", CPU_MAX);
        return;
    }
    struct cpu_info ci;
    ci.irq_enabled = 0;
    ci.irq_pending = 0;
    ci.irq_nesting = 0;
    ci.numa_node = 0;
    ci.logical_id = (cpu_id_t)g_cpu_total;
    ci.apic_id = e->apic_id;
    ci.is_bsp = (ci.logical_id == 0);
    if (e->apic_id != 0xFF)
        ci.enabled = (e->flags & 1u) != 0;
    else
        ci.enabled = (e->x2apic && (e->flags & 1u)) != 0;
    ci.online = ci.enabled;
    ci.features = 0;
    ci.x2apic = e->x2apic;
    ci.x2apic_id = e->x2apic_id;
    ci.state = ci.online ? CPU_ONLINE : CPU_DISCOVERED;
    g_cpus[g_cpu_total++] = ci;
}

void cpu_init(void)
{
    int n = acpi_cpu_count();
    if (n <= 0)
    {
        /* Single-CPU mode: synthesize the BSP. */
        struct acpi_cpu_entry e;
        e.uid = 0;
        e.apic_id = 0;
        e.flags = 1;
        e.x2apic_id = 0;
        e.x2apic = false;
        cpu_add_entry(&e);
    }
    else
    {
        for (int i = 0; i < n; i++)
        {
            struct acpi_cpu_entry e;
            if (acpi_cpu_get(i, &e) != 0)
                break;
            cpu_add_entry(&e);
        }
    }

    /* CPUID feature discovery on the BSP only (Phase 1). */
    if (g_cpu_total > 0)
    {
        cpuid_discover_features(&g_cpus[0]);
        printk("[ SMP ] BSP CPUID features=0x%x\n", g_cpus[0].features);
    }

    printk("[ SMP ] ACPI MADT discovered %d logical processors\n", g_cpu_total);
    for (int i = 0; i < g_cpu_total; i++)
    {
        struct cpu_info *ci = &g_cpus[i];
        printk("[ SMP ] CPU %u (apic_id=%u) online=%d\n",
               (unsigned)ci->logical_id, ci->apic_id,
               ci->online ? 1 : 0);
    }
    {
        int online = 0;
        for (int i = 0; i < g_cpu_total; i++)
            if (g_cpus[i].online)
                online++;
        printk("[ SMP ] %d/%d processors online\n",
               online, g_cpu_total);
    }

    /* Phase 8: build the topology table. */
    cpu_build_numa();

    /* Install the GS base for the current CPU so the GS base
       resolves to the current CPU's record (see cpu_local()). */
    cpu_gs_install();
}

/* ---- Phase 4: current-CPU access via the GS base ---- */

#define IA32_GS_BASE_MSR 0xE9

/* Set the IA32_GS_BASE MSR (index 0xE9): EAX = low, EDX = high. */
static void cpu_set_gs_base(uint64_t base)
{
    uint32_t lo = (uint32_t)base;
    uint32_t hi = (uint32_t)(base >> 32);
    __asm__ volatile("wrmsr"
                     :
                     : "a"(lo), "d"(hi), "c"(IA32_GS_BASE_MSR));
}

/* The record of the current CPU (the GS base is installed to
   point at this CPU's slot). */
static struct cpu_info *g_current_cpu;

/* Point the GS base at the slot of logical CPU `id`. */
void cpu_gs_set(uint32_t id)
{
    if (id >= (uint32_t)g_cpu_total)
        return;
    cpu_set_gs_base((uint64_t)&g_cpus[id]);
    g_current_cpu = &g_cpus[id];
}

/* Install the GS base for the current CPU (logical 0 for now). */
void cpu_gs_install(void)
{
    cpu_gs_set(0);
}

/* Return the current CPU's record. */
struct cpu_info *cpu_local(void)
{
    return g_current_cpu;
}

/* ---- Phase 4: per-CPU interrupt state accessors ---- */

static struct cpu_info *cpu_irq_target(struct cpu_info *ci)
{
    if (!ci)
        ci = cpu_local();
    return ci;
}

bool cpu_irq_enable(struct cpu_info *ci)
{
    struct cpu_info *c = cpu_irq_target(ci);
    if (!c)
        return false;
    c->irq_enabled |= 1u;
    return true;
}

bool cpu_irq_disable(struct cpu_info *ci)
{
    struct cpu_info *c = cpu_irq_target(ci);
    if (!c)
        return false;
    c->irq_enabled &= ~1u;
    return true;
}

uint32_t cpu_irq_get_enabled(const struct cpu_info *ci)
{
    if (!ci)
    {
        struct cpu_info *c = cpu_local();
        return c ? (c->irq_enabled & 1u) : 0u;
    }
    return ci->irq_enabled & 1u;
}

void cpu_irq_set_pending(struct cpu_info *ci, uint32_t count)
{
    struct cpu_info *c = cpu_irq_target(ci);
    if (c)
        c->irq_pending = count;
}

uint32_t cpu_irq_get_pending(const struct cpu_info *ci)
{
    if (!ci)
    {
        struct cpu_info *c = cpu_local();
        return c ? c->irq_pending : 0u;
    }
    return ci->irq_pending;
}

void cpu_irq_nest_enter(struct cpu_info *ci)
{
    struct cpu_info *c = cpu_irq_target(ci);
    if (c && c->irq_nesting < 0xFFFFu)
        c->irq_nesting++;
}

void cpu_irq_nest_leave(struct cpu_info *ci)
{
    struct cpu_info *c = cpu_irq_target(ci);
    if (c && c->irq_nesting > 0)
        c->irq_nesting--;
}

uint32_t cpu_irq_nesting(const struct cpu_info *ci)
{
    if (!ci)
    {
        struct cpu_info *c = cpu_local();
        return c ? c->irq_nesting : 0u;
    }
    return ci->irq_nesting;
}

/* Phase 8: build the simple topology table from the registry.
   All CPUs currently share node 0 until NUMA information is
   available. */
static void cpu_build_numa(void)
{
    if (g_cpu_total > 0 && g_numa_total < CPU_NUMA_MAX)
    {
        g_numa_nodes[g_numa_total].first_cpu = 0;
        g_numa_nodes[g_numa_total].cpu_count = (uint32_t)g_cpu_total;
        g_numa_total++;
    }
    for (int i = 0; i < g_cpu_total; i++)
        g_cpus[i].numa_node = numa_node_of((uint32_t)i);
}

uint32_t numa_node_count(void)
{
    return g_numa_total;
}

const struct numa_node *numa_node_get(uint32_t node)
{
    if (node >= g_numa_total)
        return 0;
    return &g_numa_nodes[node];
}

uint32_t numa_node_of(uint32_t logical_id)
{
    for (uint32_t i = 0; i < g_numa_total; i++)
    {
        uint32_t first = g_numa_nodes[i].first_cpu;
        uint32_t end = first + g_numa_nodes[i].cpu_count;
        if (logical_id >= first && logical_id < end)
            return i;
    }
    return 0;
}

cpu_id_t cpu_count(void)
{
    return (cpu_id_t)g_cpu_total;
}

struct cpu_info *cpu_get(cpu_id_t logical_id)
{
    if ((uint32_t)logical_id >= (uint32_t)g_cpu_total)
        return 0;
    return &g_cpus[logical_id];
}

struct cpu_info *cpu_by_apic_id(uint32_t apic_id)
{
    for (int i = 0; i < g_cpu_total; i++)
        if (g_cpus[i].apic_id == apic_id)
            return &g_cpus[i];
    return 0;
}

struct cpu_info *cpu_first(void)
{
    if (g_cpu_total == 0)
        return 0;
    return &g_cpus[0];
}
