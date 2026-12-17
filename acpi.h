#ifndef AXIOME_ACPI_H
#define AXIOME_ACPI_H

#include <stddef.h>
#include <stdint.h>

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

/* Generic Address Structure space IDs. PM1_CNT blocks are normally
   SystemIO, but modern firmware may describe them (and RESET_REG) in
   SystemMemory instead: the space_id selects the accessor, a bare
   port-number cast would be wrong there. */
#define ACPI_GAS_SYSTEM_MEMORY  0
#define ACPI_GAS_SYSTEM_IO      1
#define ACPI_GAS_PCI_CONFIG     2

/* FADT flags (offset 112) bits that gate the optional fields below. */
#define ACPI_FADT_RESET_REG_SUP    (1u << 10)
#define ACPI_FADT_HW_REDUCED_ACPI  (1u << 20)

/* FACP fields used for power control. Packed so the pm1_* and reset_reg
   members land on the offsets ACPI mandates (dsdt = 40, pm1a_cnt_blk = 64,
   pm1b_cnt_blk = 68, reset_reg = 116, x_dsdt = 140, x_pm1a_cnt_blk = 172).
   The x_* GAS fields only exist in ACPI 2.0+ tables (FADT length >= 148);
   callers must bounds-check offsetof(field) + sizeof(field) against
   header.length before touching them, exactly like the legacy fields. */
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
    /* Offset 129: ACPI 2.0+ calls these arm_boot_arch (2 bytes) +
       fadt_minor_version (1 byte); older revisions reserved the same
       3 bytes, so the x_* offsets below are identical either way. */
    uint16_t arm_boot_arch;
    uint8_t  fadt_minor_version;
    uint64_t x_firmware_ctrl;                          /* offset 132 */
    uint64_t x_dsdt;                                   /* offset 140 */
    struct acpi_generic_address x_pm1a_evt_blk;        /* offset 148 */
    struct acpi_generic_address x_pm1b_evt_blk;        /* offset 160 */
    struct acpi_generic_address x_pm1a_cnt_blk;        /* offset 172 */
    struct acpi_generic_address x_pm1b_cnt_blk;        /* offset 184 */
    struct acpi_generic_address x_pm2_cnt_blk;         /* offset 196 */
    struct acpi_generic_address x_pm_tmr_blk;          /* offset 208 */
    struct acpi_generic_address x_gpe0_blk;            /* offset 220 */
    struct acpi_generic_address x_gpe1_blk;            /* offset 232 */
    struct acpi_generic_address sleep_control_reg;     /* offset 244 */
    struct acpi_generic_address sleep_status_reg;      /* offset 256 */
    uint64_t hypervisor_vendor_identity;               /* offset 268 */
} __attribute__((packed));

/* Spec-mandated FADT offsets the power-off path depends on. */
_Static_assert(offsetof(struct acpi_fadt, dsdt) == 40, "FADT dsdt offset");
_Static_assert(offsetof(struct acpi_fadt, pm1a_cnt_blk) == 64, "FADT pm1a_cnt_blk offset");
_Static_assert(offsetof(struct acpi_fadt, pm1b_cnt_blk) == 68, "FADT pm1b_cnt_blk offset");
_Static_assert(offsetof(struct acpi_fadt, flags) == 112, "FADT flags offset");
_Static_assert(offsetof(struct acpi_fadt, reset_reg) == 116, "FADT reset_reg offset");
_Static_assert(offsetof(struct acpi_fadt, x_dsdt) == 140, "FADT x_dsdt offset");
_Static_assert(offsetof(struct acpi_fadt, x_pm1a_cnt_blk) == 172, "FADT x_pm1a_cnt_blk offset");
_Static_assert(offsetof(struct acpi_fadt, x_pm1b_cnt_blk) == 184, "FADT x_pm1b_cnt_blk offset");
_Static_assert(offsetof(struct acpi_fadt, sleep_control_reg) == 244,
               "FADT sleep_control_reg offset");

#define MADT_TYPE_LOCAL_APIC      0
#define MADT_TYPE_IO_APIC         1
#define MADT_TYPE_ISO             2
#define MADT_TYPE_NMI             4

struct madt_io_apic {
    uint8_t  type;
    uint8_t  length;
    uint8_t  ioapic_id;
    uint8_t  reserved;
    uint32_t ioapic_addr;
    uint32_t gsi_base;
} __attribute__((packed));

struct madt_iso {
    uint8_t  type;
    uint8_t  length;
    uint8_t  bus_src;
    uint8_t  irq_src;
    uint32_t gsi;
    uint16_t flags;
} __attribute__((packed));

/* Local APIC entries from the MADT (type 0) and x2APIC entries (type 9),
   in table order. flags bit 0 is the MADT "enabled" bit. */
int acpi_cpu_count(void);
int acpi_cpu_info(int idx, uint32_t *apic_id, uint32_t *flags, int *is_x2apic);

void acpi_init(void *rsdp_addr);
int  acpi_ioapic_count(void);
int  acpi_ioapic_info(int idx, uint64_t *addr, uint32_t *gsi_base);
int  acpi_iso_lookup(uint8_t irq, uint32_t *gsi, uint16_t *flags);

/* Intel DMAR units reported by firmware. Discovery does not imply that
   translation is enabled or that DMA is isolated. */
struct acpi_dmar_unit {
    uint64_t register_base;
    uint16_t segment;
    uint8_t include_all;
};
int acpi_dmar_unit_count(void);
int acpi_dmar_unit_info(int idx, struct acpi_dmar_unit *out);

/* System power control (called from sys_reboot / sys_poweroff). Best-effort
   on bare metal; reliable on QEMU. acpi_poweroff() falls back to a reset if
   ACPI S5 hardware is unavailable. */
void acpi_reboot(void);
void acpi_poweroff(void);

#endif
