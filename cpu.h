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

    /* Phase 4: per-CPU interrupt state. */
    uint32_t irq_enabled;  /* bit 0: IF set (interrupts enabled on this CPU) */
    uint32_t irq_pending;  /* count of pending (asserted) interrupts */
    uint32_t irq_nesting;  /* IRQ nesting depth on this CPU */

    /* Phase 8: NUMA node index for this CPU. */
    uint32_t numa_node;
};

void cpu_init(void);
cpu_id_t cpu_count(void);
struct cpu_info *cpu_get(cpu_id_t logical_id);
struct cpu_info *cpu_by_apic_id(uint32_t apic_id);
struct cpu_info *cpu_first(void);

/* Phase 4: current-CPU access via the GS base. */
struct cpu_info *cpu_local(void);
void cpu_gs_install(void);
void cpu_gs_set(uint32_t logical_id);

/* Per-CPU interrupt state accessors (ci may be NULL for the current CPU). */
bool cpu_irq_enable(struct cpu_info *ci);
bool cpu_irq_disable(struct cpu_info *ci);
uint32_t cpu_irq_get_enabled(const struct cpu_info *ci);
void cpu_irq_set_pending(struct cpu_info *ci, uint32_t count);
uint32_t cpu_irq_get_pending(const struct cpu_info *ci);
void cpu_irq_nest_enter(struct cpu_info *ci);
void cpu_irq_nest_leave(struct cpu_info *ci);
uint32_t cpu_irq_nesting(const struct cpu_info *ci);

/* Phase 8: simple topology (NUMA) structures. */
#define CPU_NUMA_MAX 8

struct numa_node {
    uint32_t first_cpu;
    uint32_t cpu_count;
};

uint32_t numa_node_count(void);
const struct numa_node *numa_node_get(uint32_t node);
uint32_t numa_node_of(uint32_t logical_id);

#endif
