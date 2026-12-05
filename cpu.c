#include "cpu.h"
#include "acpi.h"
#include "printk.h"

/* Static registry. Bounded for now; the MADT bounds the CPU count and
   this is documented in docs/smp.md. */
#define CPU_MAX 64

static struct cpu_info g_cpus[CPU_MAX];
static int g_cpu_total;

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
