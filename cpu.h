#ifndef AXIOME_CPU_H
#define AXIOME_CPU_H

#include <stdint.h>
#include <stdbool.h>

typedef uint32_t cpu_id_t;

/* Bound on the logical CPU count for now. The MADT bounds the entry count;
   this is documented in docs/smp.md and will be replaced by a dynamic
   registry in a later phase. */
#define CPU_MAX 64

/* Lifecycle state of a logical processor (docs/smp.md). */
enum cpu_state {
    CPU_DISCOVERED,
    CPU_STARTING,
    CPU_INITIALIZING,
    CPU_ONLINE,
    CPU_SCHEDULABLE,
    CPU_STOPPING,
    CPU_OFFLINE,
    CPU_FAILED
};

/* Feature bits gathered from CPUID (CPUID.01H). */
#define CPUF_APIC    (1u << 0)
#define CPUF_X2APIC  (1u << 1)
#define CPUF_XSAVE   (1u << 2)
#define CPUF_SSE     (1u << 3)
#define CPUF_FPU     (1u << 4)

/* Per-CPU record. logical_id is a kernel-assigned contiguous ID (the BSP
   always has logical_id 0); apic_id is the hardware APIC ID and must not
   be used as an array index. */
struct cpu_info {
    cpu_id_t logical_id;
    uint32_t apic_id;

    bool is_bsp;
    bool enabled;
    bool online;

    uint32_t features;

    /* Additional SMP state (see docs/smp.md). */
    uint32_t x2apic_id;
    bool x2apic;
    enum cpu_state state;
};

void cpu_init(void);
cpu_id_t cpu_count(void);
struct cpu_info *cpu_get(cpu_id_t logical_id);
struct cpu_info *cpu_by_apic_id(uint32_t apic_id);
struct cpu_info *cpu_first(void);

#endif
