#ifndef AXIOME_APIC_H
#define AXIOME_APIC_H

#include <stdint.h>
#include "cpu.h"

#ifdef __cplusplus
extern "C" {
#endif

/* BSP bring-up: map the LAPIC, pick xAPIC/x2APIC mode, calibrate the
   timer against PIT channel 2, then initialize the BSP's LAPIC. */
void apic_init(void);
/* Per-CPU LAPIC + timer initialization. Call on the BSP (via apic_init)
   and on every AP from its entry path. */
void apic_cpu_init(struct cpu *cpu);
/* Switch this CPU's LAPIC into x2APIC mode (IA32_APIC_BASE_MSR
   bit 10). Call after the SMP INIT/SIPI sequence: in x2APIC mode
   the MMIO ICR registers are reserved. */
void apic_switch_x2apic(void);
void apic_timer_start(uint32_t count);
void apic_eoi(void);
uint32_t apic_get_id(void);
int apic_use_x2apic(void);

/* Inter-processor interrupts (fixed delivery, physical destination). */
void apic_send_ipi(uint32_t apic_id, uint8_t vector);
void apic_send_ipi_all_but_self(uint8_t vector);
void apic_send_init_assert(uint32_t apic_id);
void apic_send_init_deassert(uint32_t apic_id);
void apic_send_sipi(uint32_t apic_id, uint8_t vector);
/* LVT error interrupt (vector 0xFE): read ESR twice, then EOI. */
void apic_error_handler(void);

void apic_timer_tick(void);
/* Arm a one-shot TSC-deadline wake ns from now (never later than the
 * next periodic tick). No-op unless the CPU is in TSC-deadline mode;
 * runs on the CPU it programs. */
void apic_timer_wake_at_ns(uint64_t ns);
/* Idle CPUs: push the 1 ms tick out to the balance cadence (IRQs off). */
void apic_timer_idle_defer(void);
uint64_t apic_get_ticks(void);
uint64_t apic_get_ticks_per_ms(void);
uint64_t apic_ticks_to_ns(uint64_t ticks);
void apic_calibrate_post_irq(void);

#ifdef __cplusplus
}
#endif

#endif
