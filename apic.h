#ifndef AXIOME_APIC_H
#define AXIOME_APIC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* xAPIC ICR register byte offsets (within the local APIC page). */
#define APIC_OFFSET_ICR_LO 0x300
#define APIC_OFFSET_ICR_HI 0x310

/* IPI vector numbers reserved for the SMP IPI subsystem (docs/smp.md).
   Vectors 0x00-0x1F are exceptions, 0x20-0x2F legacy IOAPIC IRQs,
   0x30-0x33 xHCI, 0x40-0x43 virtio-net MSI-X; these are free. */
#define IPI_VECTOR_RESCHEDULE    0x34
#define IPI_VECTOR_TLB_SHOOTDOWN 0x35
#define IPI_VECTOR_GENERIC      0x36

void apic_init(void);
void apic_timer_start(uint32_t count);
void apic_send_eoi(void);
void apic_timer_tick(void);
uint64_t apic_get_ticks(void);
uint64_t apic_get_ticks_per_ms(void);
uint64_t apic_ticks_to_ns(uint64_t ticks);
void apic_calibrate_post_irq(void);

/* SMP APIC abstraction API (spec section 4.3). These work in xAPIC
   (MMIO) mode and, when the local APIC has been switched to x2APIC
   mode, through the x2APIC MSR interface. */
uint32_t apic_get_id(void);
void apic_send_ipi(uint32_t destination, uint8_t vector);
void apic_send_init(uint32_t destination);
void apic_send_startup(uint32_t destination, uint8_t vector);
void apic_send_tlb_shootdown(void);
int apic_x2apic_mode(void);
void apic_enable_x2apic(void);

#ifdef __cplusplus
}
#endif

#endif
