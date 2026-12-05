#ifndef AXIOME_ACPI_H
#define AXIOME_ACPI_H

#include <stdint.h>
#include <stdbool.h>

struct acpi_rsdp {
    char     signature[8];
    uint8_t  checksum;
    char     oem[6];
    uint8_t  revision;
    uint32_t rsdt_addr;
    uint32_t length;
    uint64_t xsdt_addr;
    uint8_t  ext_checksum;
    uint8_t  reserved[3];
} __attribute__((packed));

struct acpi_sdt_header {
    char     signature[4];
    uint32_t length;
    uint8_t  revision;
    uint8_t  checksum;
    char     oem[6];
    char     oem_table[8];
    uint32_t oem_revision;
    uint32_t creator_id;
    uint32_t creator_revision;
} __attribute__((packed));

struct acpi_madt {
    struct acpi_sdt_header header;
    uint32_t local_apic_addr;
    uint32_t flags;
    uint8_t  entries[];
} __attribute__((packed));

/* 12-byte ACPI Generic Address Structure (registers in the FACP). */
struct acpi_generic_address {
    uint8_t  space_id;   /* 0 = SystemMemory, 1 = SystemIO */
    uint8_t  bit_width;
    uint8_t  bit_offset;
    uint8_t  access_size;
    uint64_t address;
} __attribute__((packed));

/* FACP fields used for power control. Packed so the pm1_* and reset_reg
   members land on the offsets ACPI mandates (pm1a_cnt_blk = 64,
   pm1b_cnt_blk = 68, reset_reg = 116). */
struct acpi_fadt {
    struct acpi_sdt_header header;
    uint32_t firmware_ctrl;
    uint32_t dsdt;
    uint8_t  reserved1;
    uint8_t  preferred_pm_profile;
    uint16_t sci_int;
    uint32_t smi_cmd;
    uint8_t  acpi_enable;
    uint8_t  acpi_disable;
    uint8_t  s4bios_req;
    uint8_t  pstate_cnt;
    uint32_t pm1a_evt_blk;
    uint32_t pm1b_evt_blk;
    uint32_t pm1a_cnt_blk;
    uint32_t pm1b_cnt_blk;
    uint32_t pm2_cnt_blk;
    uint32_t pm_tmr_blk;
    uint32_t gpe0_blk;
    uint32_t gpe1_blk;
    uint8_t  pm1_evt_len;
    uint8_t  pm1_cnt_len;
    uint8_t  pm2_cnt_len;
    uint8_t  pm_tmr_len;
    uint8_t  gpe0_blk_len;
    uint8_t  gpe1_blk_len;
    uint8_t  gpe1_base;
    uint8_t  cst_cnt;
    uint16_t p_lvl2_lat;
    uint16_t p_lvl3_lat;
    uint16_t flush_size;
    uint16_t flush_stride;
    uint8_t  duty_offset;
    uint8_t  duty_width;
    uint8_t  day_alrm;
    uint8_t  mon_alrm;
    uint8_t  century;
    uint16_t iapc_boot_arch;
    uint8_t  reserved2;
    uint32_t flags;
    struct acpi_generic_address reset_reg;
    uint8_t  reset_value;
} __attribute__((packed));

/* MADT interrupt controller structure types (ACPI 6.x Table 5.21).
   Unknown types must be skipped using their declared length. */
#define MADT_TYPE_LOCAL_APIC                0x00
#define MADT_TYPE_IO_APIC                   0x01
#define MADT_TYPE_INTERRUPT_SOURCE_OVERRIDE 0x02
#define MADT_TYPE_NMI_SOURCE                0x03
#define MADT_TYPE_LOCAL_APIC_NMI            0x04
#define MADT_TYPE_LOCAL_APIC_ADDRESS_OVERRIDE 0x05
#define MADT_TYPE_IO_SAPIC                  0x06
#define MADT_TYPE_LOCAL_SAPIC               0x07
#define MADT_TYPE_PLATFORM_INTERRUPT_SOURCES 0x08
#define MADT_TYPE_PROCESSOR_LOCAL_X2APIC    0x09
#define MADT_TYPE_LOCAL_X2APIC_NMI          0x0A

struct madt_io_apic {
    uint8_t  type;
    uint8_t  length;
    uint8_t  ioapic_id;
    uint8_t  reserved;
    uint32_t ioapic_addr;
    uint32_t gsi_base;
} __attribute__((packed));

/* Processor Local APIC Structure (length 8). */
struct madt_processor_local_apic {
    uint8_t  type;
    uint8_t  length;
    uint8_t  uid;       /* ACPI processor UID (_UID / Processor()) */
    uint8_t  apic_id;   /* legacy xAPIC ID */
    uint32_t flags;     /* bit 0 = enabled */
} __attribute__((packed));

/* Processor Local x2APIC Structure (length 16). */
struct madt_processor_local_x2apic {
    uint8_t  type;
    uint8_t  length;
    uint16_t reserved;
    uint32_t x2apic_id;
    uint32_t flags;     /* bit 0 = enabled */
    uint32_t uid;
} __attribute__((packed));

/* Interrupt Source Override Structure (length 10). Used to remap legacy
   ISA IRQ numbers to Global System Interrupts. */
struct madt_interrupt_source_override {
    uint8_t  type;
    uint8_t  length;
    uint8_t  bus;      /* must be 0 (ISA) */
    uint8_t  source;   /* bus-relative IRQ */
    uint32_t gsi;
    uint16_t flags;
} __attribute__((packed));

/* Local APIC NMI Structure (length 6). */
struct madt_local_apic_nmi {
    uint8_t  type;
    uint8_t  length;
    uint8_t  uid;
    uint16_t flags;
    uint8_t  lint;
} __attribute__((packed));

/* Local x2APIC NMI Structure (length 12). */
struct madt_local_x2apic_nmi {
    uint8_t  type;
    uint8_t  length;
    uint16_t flags;
    uint32_t uid;
    uint8_t  lint;
    uint8_t  reserved[3];
} __attribute__((packed));

/* Local APIC Address Override Structure (length 12). Only one is allowed;
   overrides the MADT header's local_apic_addr. */
struct madt_local_apic_address_override {
    uint8_t  type;
    uint8_t  length;
    uint16_t reserved;
    uint64_t address;
} __attribute__((packed));

/* One logical processor collected from the MADT. UID is the ACPI
   processor UID; it is not assumed to equal the APIC ID. */
struct acpi_cpu_entry {
    uint32_t uid;
    uint8_t  apic_id;
    uint32_t flags;
    uint32_t x2apic_id;
    bool     x2apic;
};

int  acpi_cpu_count(void);
int  acpi_cpu_get(int idx, struct acpi_cpu_entry *out);

void acpi_init(void *rsdp_addr);
int  acpi_ioapic_count(void);
int  acpi_ioapic_info(int idx, uint64_t *addr, uint32_t *gsi_base);
int  acpi_iso_lookup(uint8_t irq, uint32_t *gsi, uint16_t *flags);
int  acpi_lapic_addr_override(uint64_t *addr);

/* System power control (called from sys_reboot / sys_poweroff). Best-effort
   on bare metal; reliable on QEMU. acpi_poweroff() falls back to a reset if
   ACPI S5 hardware is unavailable. */
void acpi_reboot(void);
void acpi_poweroff(void);

#endif