#include "bugcheck.h"
#include "kallsyms.h"
#include "string.h"

extern const struct ksym_entry __kallsyms_start[];
extern const struct ksym_entry __kallsyms_end[];

const char *bugcheck_symbol_at(uint64_t pc, uint64_t *offset_out)
{
    size_t count = (size_t)(__kallsyms_end - __kallsyms_start);
    const struct ksym_entry *e =
        ksym_find(__kallsyms_start, count, pc, offset_out);
    return e ? e->name : 0;
}

int bugcheck_addr_in_text(uint64_t addr)
{
    size_t count = (size_t)(__kallsyms_end - __kallsyms_start);
    if (count == 0)
        return 0;
    return addr >= __kallsyms_start[0].addr &&
           addr < __kallsyms_end[-1].addr + 0x100000ULL;
}

/* Map a kernel symbol name to a coarse subsystem tag for reports.
 * Prefix conventions are the kernel's own (sched_, vmm_, pmm_, ...). */
const char *bugcheck_subsystem_of(const char *symbol)
{
    if (!symbol)
        return "kernel";
    static const struct {
        const char *prefix;
        const char *subsys;
    } map[] = {
        { "sched_", "sched" },   { "vmm_", "mmu" },    { "mmu_", "mmu" },
        { "pmm_", "pmm" },       { "slab", "slab" },   { "kmalloc", "slab" },
        { "kfree", "slab" },     { "xhci_", "xhci" },  { "virtio", "virtio" },
        { "tcp_", "net" },       { "udp_", "net" },    { "netdev", "net" },
        { "net_", "net" },       { "vfs_", "fs" },     { "axfs", "fs" },
        { "fat32", "fs" },       { "apic_", "apic" },  { "ioapic", "apic" },
        { "printk", "printk" },  { "klog", "printk" }, { "console_", "printk" },
        { "syscall", "syscall" },{ "sys_", "syscall" },{ "isr_", "arch" },
        { "idt_", "arch" },      { "bugcheck", "bugcheck" },
        { "gfx_", "gfx" },       { "drm_", "gfx" },    { "fb_", "fb" },
        { "pci_", "pci" },       { "acpi_", "acpi" },  { "drv", "driver" },
        { "driver_", "driver" }, { "device_", "driver" },
    };
    for (size_t i = 0; i < sizeof(map) / sizeof(map[0]); i++) {
        size_t n = 0;
        while (map[i].prefix[n])
            n++;
        if (strncmp(symbol, map[i].prefix, n) == 0)
            return map[i].subsys;
    }
    return "kernel";
}
