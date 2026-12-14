#include "tss.h"
#include "cpu.h"
#include "printk.h"

/* BSP TSS/GDT now live in cpu0's per-CPU storage (see cpu.c). APs build
   the same shape in their own storage during SMP bring-up. */
void tss_init(void)
{
    struct cpu *cpu = cpu_current();

    cpu_gdt_init(cpu);
    cpu_gdt_load(cpu);

    printk("TSS: loaded (base=0x%lx df_stack=0x%lx)\n",
           (unsigned long)(uintptr_t)&cpu->tss,
           (unsigned long)cpu->tss.ist[0]);
}

void tss_set_rsp0(uint64_t rsp0)
{
    cpu_current()->tss.rsp[0] = rsp0;
}
