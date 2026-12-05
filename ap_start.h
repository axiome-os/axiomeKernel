#ifndef AXIOME_AP_START_H
#define AXIOME_AP_START_H

#include <stdint.h>
#include "cpu.h"

/* Per-AP startup state machine (Phase 3). Transitions use explicit
   memory ordering: release store when advancing, acquire load when
   waiting. */
enum ap_state {
    AP_OFFLINE,
    AP_STARTING,
    AP_INITIALIZING,
    AP_ONLINE,
    AP_FAILED
};

/* Startup data for one application processor. */
struct ap_startup_data {
    cpu_id_t logical_id;
    uint32_t apic_id;
    enum ap_state state;
    uint64_t stack_top;   /* per-AP low-memory stack top (Phase 3) */
};

/* BSP entry: start every non-BSP CPU discovered in the inventory. */
void ap_start_bsp(void);

/* Long-mode C entry executed on each AP after the real-mode
   trampoline handoff. `startup` points at the per-AP record. */
void ap_entry(struct ap_startup_data *startup);

/* Entry used by the long-mode trampoline continuation: determine the
   current CPU (CPUID leaf 1 EBX[31:24] = initial APIC ID) and
   dispatch to its startup record. */
void ap_ap_entry(void);

/* Trampoline image (linked into the kernel; copied to a low physical
   page before the SIPI). */
extern const uint8_t ap_trampoline[];
extern const uint8_t ap_trampoline_end[];

#endif
