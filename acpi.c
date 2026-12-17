#include "acpi.h"
#include "acpi_s5.h"
#include "printk.h"
#include "string.h"
#include "io.h"
#include "pci.h"

#include <stddef.h>

/* Sanity bound for an SDT length taken from firmware. Real tables are at
   most a few MiB (large server DSDTs); a larger claim means a bogus
   pointer/length and scanning it would walk off the mapped table. */
#define ACPI_MAX_TABLE_LENGTH  (64u << 20)

/* Bound on RSDT/XSDT entries walked (firmware installs a few dozen). */
#define ACPI_MAX_ROOT_ENTRIES  256

static struct acpi_rsdp *g_rsdp;
static int g_revision;
static struct acpi_madt *g_madt;

/* Power-control state cached from the FACP during acpi_init(), so
   sys_reboot / sys_poweroff do not need to re-walk the RSDT/XSDT.
   PM1_CNT registers are cached as GAS descriptors (space_id + address):
   on real hardware they may be SystemIO ports or SystemMemory (MMIO),
   and treating the address as a port unconditionally is exactly what
   made the old code a no-op on such boards. */
static struct acpi_generic_address g_pm1a_cnt_gas;
static int g_pm1a_cnt_present;
static struct acpi_generic_address g_pm1b_cnt_gas;
static int g_pm1b_cnt_present;
static struct acpi_generic_address g_sleep_control_gas;
static int g_sleep_control_present;
static int g_hw_reduced;
static struct acpi_generic_address g_reset_reg;
static int g_reset_present;
static uint8_t g_reset_value;
/* ACPI enable: smi_cmd port + acpi_enable byte (FACP offsets 56 / 57). */
static uint32_t g_smi_cmd;
static uint8_t  g_acpi_enable;
static int g_acpi_enable_present;
/* SLP_TYP values decoded from the firmware's \_S5_ package. */
static uint8_t g_slp_typa;
static uint8_t g_slp_typb;
static int g_s5_found;

struct ioapic_info {
    uint64_t addr;
    uint32_t gsi_base;
};
static struct ioapic_info g_ioapics[8];
static int g_ioapic_count;

struct iso_info {
    uint8_t  irq;
    uint32_t gsi;
    uint16_t flags;
};
static struct iso_info g_isos[16];
static int g_iso_count;

struct madt_cpu_info {
    uint32_t id;
    uint32_t flags;
    uint8_t is_x2;
};
static struct madt_cpu_info g_madt_cpus[64];
static int g_madt_cpu_count;

#define ACPI_DMAR_MAX_UNITS 8
static struct acpi_dmar_unit g_dmar_units[ACPI_DMAR_MAX_UNITS];
static int g_dmar_unit_count;

static uint8_t acpi_checksum(const void *table, uint32_t length)
{
    uint8_t sum = 0;
    const uint8_t *p = (const uint8_t *)table;
    for (uint32_t i = 0; i < length; i++)
        sum += p[i];
    return sum;
}

/* True iff [offset, offset + size) lies inside a table of the given
   length. off + size cannot overflow: both come from our fixed struct. */
static int acpi_field_present(uint32_t table_len, uint32_t offset,
                              uint32_t size)
{
    return table_len >= offset + size;
}

/* ---- RSDT/XSDT walk -------------------------------------------------
   The callback returns nonzero to stop the walk early (e.g. found). */

typedef int (*acpi_table_cb_t)(void *ctx, struct acpi_sdt_header *hdr,
                               uint64_t phys);

static void acpi_for_each_table(acpi_table_cb_t cb, void *ctx)
{
    struct acpi_sdt_header *root;
    uint32_t entry_count;
    uint32_t i;
    int use_x;

    if (!g_rsdp || !cb)
        return;

    use_x = (g_revision > 0 && g_rsdp->xsdt_addr != 0);
    root = (struct acpi_sdt_header *)(uintptr_t)
           (use_x ? g_rsdp->xsdt_addr : g_rsdp->rsdt_addr);
    if (!root)
        return;
    if (__builtin_memcmp(root->signature, use_x ? "XSDT" : "RSDT", 4) != 0)
    {
        printk("ACPI: bad root table signature %c%c%c%c (want %s)\n",
               root->signature[0], root->signature[1],
               root->signature[2], root->signature[3],
               use_x ? "XSDT" : "RSDT");
        return;
    }
    /* Guard the entry-count computation: a length smaller than the
       header would underflow into a huge count and walk off the table
       (and off the mapped RAM) on buggy firmware. */
    if (root->length < sizeof(*root) ||
        root->length > ACPI_MAX_TABLE_LENGTH)
    {
        printk("ACPI: bogus %s length %u, ignoring\n",
               use_x ? "XSDT" : "RSDT", root->length);
        return;
    }
    if (acpi_checksum(root, root->length) != 0)
        printk("ACPI: %s checksum mismatch (continuing)\n",
               use_x ? "XSDT" : "RSDT");

    entry_count = (root->length - (uint32_t)sizeof(*root)) /
                  (use_x ? 8u : 4u);
    if (entry_count > ACPI_MAX_ROOT_ENTRIES)
    {
        printk("ACPI: %s claims %u entries, truncating to %u\n",
               use_x ? "XSDT" : "RSDT", entry_count,
               ACPI_MAX_ROOT_ENTRIES);
        entry_count = ACPI_MAX_ROOT_ENTRIES;
    }

    for (i = 0; i < entry_count; i++)
    {
        uint64_t phys;
        struct acpi_sdt_header *hdr;

        if (use_x)
            phys = ((uint64_t *)((uintptr_t)root + sizeof(*root)))[i];
        else
            phys = ((uint32_t *)((uintptr_t)root + sizeof(*root)))[i];
        if (!phys)
            continue;
        hdr = (struct acpi_sdt_header *)(uintptr_t)phys;
        if (cb(ctx, hdr, phys) != 0)
            return;
    }
}

struct find_table_ctx {
    const char *signature;
    struct acpi_sdt_header *found;
};

static int acpi_find_table_cb(void *vctx, struct acpi_sdt_header *hdr,
                              uint64_t phys)
{
    struct find_table_ctx *ctx = (struct find_table_ctx *)vctx;
    (void)phys;
    if (__builtin_memcmp(hdr->signature, ctx->signature, 4) == 0)
    {
        ctx->found = hdr;
        return 1;
    }
    return 0;
}

static struct acpi_sdt_header *acpi_find_table(const char *signature)
{
    struct find_table_ctx ctx;

    ctx.signature = signature;
    ctx.found = 0;
    acpi_for_each_table(acpi_find_table_cb, &ctx);
    return ctx.found;
}

struct dmar_subtable_header {
    uint16_t type;
    uint16_t length;
} __attribute__((packed));

struct dmar_drhd_prefix {
    uint16_t type;
    uint16_t length;
    uint8_t flags;
    uint8_t reserved;
    uint16_t segment;
    uint64_t register_base;
} __attribute__((packed));

/* Parse DRHD topology for diagnostics and future initialization. This does
   not map registers or enable translation. */
static void acpi_init_dmar(struct acpi_sdt_header *hdr)
{
    g_dmar_unit_count = 0;
    if (!hdr)
        return;
    if (hdr->length < sizeof(*hdr) + 12 ||
        hdr->length > ACPI_MAX_TABLE_LENGTH ||
        acpi_checksum(hdr, hdr->length) != 0)
    {
        printk("ACPI: invalid DMAR table; IOMMU discovery ignored\n");
        return;
    }

    uint8_t *p = (uint8_t *)hdr + sizeof(*hdr) + 12;
    uint8_t *end = (uint8_t *)hdr + hdr->length;
    while ((size_t)(end - p) >= sizeof(struct dmar_subtable_header))
    {
        struct dmar_subtable_header *sub =
            (struct dmar_subtable_header *)p;
        if (sub->length < sizeof(*sub) || (size_t)(end - p) < sub->length)
        {
            g_dmar_unit_count = 0;
            printk("ACPI: malformed DMAR structure; IOMMU discovery ignored\n");
            return;
        }
        if (sub->type == 0) /* DRHD */
        {
            if (sub->length < sizeof(struct dmar_drhd_prefix) ||
                g_dmar_unit_count >= ACPI_DMAR_MAX_UNITS)
            {
                g_dmar_unit_count = 0;
                printk("ACPI: invalid/excessive DMAR remapping units\n");
                return;
            }
            struct dmar_drhd_prefix *drhd = (struct dmar_drhd_prefix *)p;
            if (!drhd->register_base || (drhd->register_base & 0xFFF))
            {
                g_dmar_unit_count = 0;
                printk("ACPI: invalid DMAR register base\n");
                return;
            }
            struct acpi_dmar_unit *unit =
                &g_dmar_units[g_dmar_unit_count++];
            unit->register_base = drhd->register_base;
            unit->segment = drhd->segment;
            unit->include_all = drhd->flags & 1;
        }
        p += sub->length;
    }
    if (p != end)
    {
        g_dmar_unit_count = 0;
        printk("ACPI: truncated DMAR structure header\n");
        return;
    }
}

int acpi_dmar_unit_count(void)
{
    return g_dmar_unit_count;
}

int acpi_dmar_unit_info(int idx, struct acpi_dmar_unit *out)
{
    if (!out || idx < 0 || idx >= g_dmar_unit_count)
        return -1;
    *out = g_dmar_units[idx];
    return 0;
}

/* ---- \_S5_ lookup ----------------------------------------------------
   Primary source is the DSDT named by the FACP (x_dsdt, falling back to
   the 32-bit dsdt). Some firmware puts sleep-state packages in an SSDT,
   so those are scanned as a fallback, mirroring how an AML interpreter
   would resolve \_S5_ in the loaded namespace. */

struct s5_search_ctx {
    int found;
    uint8_t slp_typa;
    uint8_t slp_typb;
};

static void acpi_scan_s5_in_table(struct acpi_sdt_header *hdr,
                                  const char *what,
                                  struct s5_search_ctx *ctx)
{
    const uint8_t *aml;
    uint32_t aml_len;

    if (ctx->found)
        return;
    if (hdr->length < sizeof(*hdr) || hdr->length > ACPI_MAX_TABLE_LENGTH)
    {
        printk("ACPI: %s length %u looks bogus, not scanning for _S5_\n",
               what, hdr->length);
        return;
    }
    if (acpi_checksum(hdr, hdr->length) != 0)
        printk("ACPI: %s checksum mismatch (scanning anyway)\n", what);

    aml = (const uint8_t *)hdr + sizeof(*hdr);
    aml_len = hdr->length - (uint32_t)sizeof(*hdr);
    if (acpi_aml_find_s5(aml, aml_len, &ctx->slp_typa,
                         &ctx->slp_typb) == 0)
    {
        ctx->found = 1;
        printk("ACPI: _S5_ found in %s: SLP_TYPa=%u SLP_TYPb=%u\n",
               what, ctx->slp_typa, ctx->slp_typb);
    }
}

static int acpi_scan_ssdt_cb(void *vctx, struct acpi_sdt_header *hdr,
                             uint64_t phys)
{
    struct s5_search_ctx *ctx = (struct s5_search_ctx *)vctx;
    (void)phys;

    if (__builtin_memcmp(hdr->signature, "SSDT", 4) == 0 ||
        __builtin_memcmp(hdr->signature, "PSDT", 4) == 0)
    {
        char what[24];
        what[0] = 'S';
        what[1] = hdr->signature[1];
        what[2] = hdr->signature[2];
        what[3] = hdr->signature[3];
        what[4] = '\0';
        /* e.g. "SSDT@0x1234" is overkill; the signature suffices. */
        acpi_scan_s5_in_table(hdr, what, ctx);
    }
    return ctx->found ? 1 : 0;
}

/* ---- GAS access ------------------------------------------------------
   PM1_CNT and RESET_REG live behind Generic Address Structures. The
   space_id selects the accessor (this is where the old port-only code
   failed on MMIO-described hardware):
     0 SystemMemory : map with hal_mmio_map_phys, volatile access;
     1 SystemIO     : in/out at the (16-bit) port;
     2 PCI config   : bus 0, dev/func/offset packed into the address
                      (the encoding uACPI and the spec use for GAS).
   bit_width must cover the whole access (0 = unspecified, tolerated)
   and bit_offset must be byte-aligned; anything else is rejected
   rather than silently programmed wrong. */

static int acpi_gas_check(const struct acpi_generic_address *gas,
                          uint32_t access_bits)
{
    if (!gas || !gas->address)
        return -1;
    if (gas->space_id != ACPI_GAS_SYSTEM_MEMORY &&
        gas->space_id != ACPI_GAS_SYSTEM_IO &&
        gas->space_id != ACPI_GAS_PCI_CONFIG)
        return -1;
    if (gas->bit_width != 0 && gas->bit_width < access_bits)
        return -1;
    if ((gas->bit_offset % 8) != 0)
        return -1;
    if (gas->space_id == ACPI_GAS_SYSTEM_IO &&
        gas->address + gas->bit_offset / 8 > 0xFFFFu)
        return -1;
    if (gas->space_id == ACPI_GAS_PCI_CONFIG &&
        (gas->address & 0xFFFFu) + gas->bit_offset / 8 > 0xFFu)
        return -1;
    return 0;
}

static uint64_t acpi_gas_pci_offset(const struct acpi_generic_address *gas)
{
    return (gas->address & 0xFFFFu) + gas->bit_offset / 8;
}

static int acpi_gas_read16(const struct acpi_generic_address *gas,
                           uint16_t *out)
{
    uint8_t *mmio;

    if (acpi_gas_check(gas, 16) != 0 || !out)
        return -1;
    switch (gas->space_id)
    {
    case ACPI_GAS_SYSTEM_IO:
        *out = inw((uint16_t)(gas->address + gas->bit_offset / 8));
        return 0;
    case ACPI_GAS_SYSTEM_MEMORY:
        mmio = (uint8_t *)hal_mmio_map_phys(gas->address, 0x1000);
        if (!mmio)
            return -1;
        *out = *(volatile uint16_t *)(mmio + gas->bit_offset / 8);
        hal_cpu_memory_barrier();
        return 0;
    case ACPI_GAS_PCI_CONFIG:
        *out = pci_read16(0,
                          (uint8_t)((gas->address >> 32) & 0xFF),
                          (uint8_t)((gas->address >> 16) & 0xFF),
                          (uint8_t)acpi_gas_pci_offset(gas));
        return 0;
    default:
        return -1;
    }
}

static int acpi_gas_write16(const struct acpi_generic_address *gas,
                            uint16_t value)
{
    uint8_t *mmio;

    if (acpi_gas_check(gas, 16) != 0)
        return -1;
    switch (gas->space_id)
    {
    case ACPI_GAS_SYSTEM_IO:
        outw((uint16_t)(gas->address + gas->bit_offset / 8), value);
        return 0;
    case ACPI_GAS_SYSTEM_MEMORY:
        mmio = (uint8_t *)hal_mmio_map_phys(gas->address, 0x1000);
        if (!mmio)
            return -1;
        *(volatile uint16_t *)(mmio + gas->bit_offset / 8) = value;
        hal_cpu_memory_barrier();
        return 0;
    case ACPI_GAS_PCI_CONFIG:
        pci_write16(0,
                    (uint8_t)((gas->address >> 32) & 0xFF),
                    (uint8_t)((gas->address >> 16) & 0xFF),
                    (uint8_t)acpi_gas_pci_offset(gas), value);
        return 0;
    default:
        return -1;
    }
}

static int acpi_gas_read8(const struct acpi_generic_address *gas,
                          uint8_t *out)
{
    uint8_t *mmio;

    if (acpi_gas_check(gas, 8) != 0 || !out)
        return -1;
    switch (gas->space_id)
    {
    case ACPI_GAS_SYSTEM_IO:
        *out = inb((uint16_t)(gas->address + gas->bit_offset / 8));
        return 0;
    case ACPI_GAS_SYSTEM_MEMORY:
        mmio = (uint8_t *)hal_mmio_map_phys(gas->address, 0x1000);
        if (!mmio)
            return -1;
        *out = *(volatile uint8_t *)(mmio + gas->bit_offset / 8);
        hal_cpu_memory_barrier();
        return 0;
    case ACPI_GAS_PCI_CONFIG:
        *out = pci_read8(0,
                         (uint8_t)((gas->address >> 32) & 0xFF),
                         (uint8_t)((gas->address >> 16) & 0xFF),
                         (uint8_t)acpi_gas_pci_offset(gas));
        return 0;
    default:
        return -1;
    }
}

static int acpi_gas_write8(const struct acpi_generic_address *gas,
                           uint8_t value)
{
    uint8_t *mmio;

    if (acpi_gas_check(gas, 8) != 0)
        return -1;
    switch (gas->space_id)
    {
    case ACPI_GAS_SYSTEM_IO:
        outb((uint16_t)(gas->address + gas->bit_offset / 8), value);
        return 0;
    case ACPI_GAS_SYSTEM_MEMORY:
        mmio = (uint8_t *)hal_mmio_map_phys(gas->address, 0x1000);
        if (!mmio)
            return -1;
        *(volatile uint8_t *)(mmio + gas->bit_offset / 8) = value;
        hal_cpu_memory_barrier();
        return 0;
    case ACPI_GAS_PCI_CONFIG:
        pci_write8(0,
                   (uint8_t)((gas->address >> 32) & 0xFF),
                   (uint8_t)((gas->address >> 16) & 0xFF),
                   (uint8_t)acpi_gas_pci_offset(gas), value);
        return 0;
    default:
        return -1;
    }
}

/* Short I/O pause so the write hits the chipset before we continue. */
static void acpi_pause(void)
{
    for (volatile int i = 0; i < 100000; i++)
        ;
}

/* Bounded stall after asserting SLP_EN: firmware SMI handlers can take
   a noticeable fraction of a second (occasionally seconds) to cut the
   power rails. Prefer the calibrated 1 ms timer tick when it is
   running, but always terminate on the pause count if it is not. */
static void acpi_stall_after_slp_en(void)
{
    uint64_t start = hal_timer_ticks();
    int i;

    for (i = 0; i < 20000; i++)
    {
        uint64_t now;

        acpi_pause();
        now = hal_timer_ticks();
        if (start != 0 && now > start && now - start >= 2000)
            return;
        if (start == 0 && i >= 2000)
            return;
    }
}

static int acpi_rsdp_checksum_ok(struct acpi_rsdp *rsdp)
{
    if (acpi_checksum(rsdp, 20) != 0)
        return 0;
    /* ACPI 2.0+: the extended checksum covers the whole structure.
       Bound it tightly: an RSDP is 36 bytes today, and this also runs
       on unverified scan candidates, so never checksum a firmware-
       claimed multi-megabyte "RSDP". */
    if (rsdp->revision > 0 && rsdp->length >= 36 &&
        rsdp->length <= 4096 &&
        acpi_checksum(rsdp, rsdp->length) != 0)
        return 0;
    return 1;
}

static void acpi_init_madt(struct acpi_sdt_header *hdr)
{
    uint32_t remaining;
    uint8_t *ptr;

    g_madt = (struct acpi_madt *)hdr;
    if (!g_madt)
    {
        printk("ACPI: MADT not found\n");
        return;
    }
    if (g_madt->header.length < sizeof(*g_madt) ||
        g_madt->header.length > ACPI_MAX_TABLE_LENGTH)
    {
        printk("ACPI: MADT length %u looks bogus, skipping entries\n",
               g_madt->header.length);
        g_madt = 0;
        return;
    }
    if (acpi_checksum(g_madt, g_madt->header.length) != 0)
    {
        /* Warn like uACPI does by default, but do not make a bad MADT
           checksum fatal to the rest of ACPI (the old code returned
           here and FACP/DSDT were then never parsed at all). */
        printk("ACPI: MADT checksum mismatch (continuing)\n");
    }
    printk("ACPI: MADT lapic=0x%x flags=%u\n",
           g_madt->local_apic_addr, g_madt->flags);

    remaining = g_madt->header.length - (uint32_t)sizeof(*g_madt);
    ptr = g_madt->entries;
    while (remaining >= 2)
    {
        uint8_t type = ptr[0];
        uint8_t len  = ptr[1];
        if (len < 2 || len > remaining)
            break;
        switch (type)
        {
        case MADT_TYPE_LOCAL_APIC:
        {
            /* type, length, acpi_id, apic_id, flags(u32) */
            if (len >= 8 && g_madt_cpu_count < 64)
            {
                uint32_t flags;
                __builtin_memcpy(&flags, ptr + 4, 4);
                g_madt_cpus[g_madt_cpu_count].id = ptr[3];
                g_madt_cpus[g_madt_cpu_count].flags = flags;
                g_madt_cpus[g_madt_cpu_count].is_x2 = 0;
                g_madt_cpu_count++;
            }
            break;
        }
        case 9: /* x2APIC: type, length, reserved(u16), id(u32), flags(u32), acpi_id(u32) */
        {
            if (len >= 16 && g_madt_cpu_count < 64)
            {
                uint32_t id, flags;
                __builtin_memcpy(&id, ptr + 4, 4);
                __builtin_memcpy(&flags, ptr + 8, 4);
                g_madt_cpus[g_madt_cpu_count].id = id;
                g_madt_cpus[g_madt_cpu_count].flags = flags;
                g_madt_cpus[g_madt_cpu_count].is_x2 = 1;
                g_madt_cpu_count++;
            }
            break;
        }
        case MADT_TYPE_IO_APIC:
        {
            struct madt_io_apic *ioapic = (struct madt_io_apic *)ptr;
            if (len >= sizeof(*ioapic) && g_ioapic_count < 8)
            {
                g_ioapics[g_ioapic_count].addr = ioapic->ioapic_addr;
                g_ioapics[g_ioapic_count].gsi_base = ioapic->gsi_base;
                g_ioapic_count++;
                printk("ACPI: IOAPIC id=%u addr=0x%x gsi_base=%u\n",
                       ioapic->ioapic_id, ioapic->ioapic_addr,
                       ioapic->gsi_base);
            }
            break;
        }
        case MADT_TYPE_ISO:
        {
            struct madt_iso *iso = (struct madt_iso *)ptr;
            if (len >= sizeof(*iso) && g_iso_count < 16)
            {
                g_isos[g_iso_count].irq = iso->irq_src;
                g_isos[g_iso_count].gsi = iso->gsi;
                g_isos[g_iso_count].flags = iso->flags;
                g_iso_count++;
                printk("ACPI: ISO IRQ%u -> GSI%u flags=0x%x\n",
                       iso->irq_src, iso->gsi, iso->flags);
            }
            break;
        }
        }
        ptr += len;
        remaining -= len;
    }

    if (g_ioapic_count == 0)
        printk("ACPI: no IOAPICs found in MADT\n");
    else
        printk("ACPI: %d IOAPIC(s), %d ISO(s)\n",
               g_ioapic_count, g_iso_count);
    printk("ACPI: %d local APIC CPU entrie(s) in MADT\n", g_madt_cpu_count);
}

/* Pick the GAS for one PM1_CNT block: the ACPI 2.0+ X_ field when the
   table is long enough and it names a nonzero IO/memory address,
   otherwise the legacy 32-bit block synthesised as a 16-bit SystemIO
   GAS (skipped entirely on HW-reduced tables, where the legacy fields
   are reserved-zero and only the X_ fields are meaningful). */
static void acpi_cache_pm1_cnt(struct acpi_fadt *fadt, int is_b,
                               struct acpi_generic_address *out,
                               int *present)
{
    uint32_t len = fadt->header.length;
    const struct acpi_generic_address *x =
        is_b ? &fadt->x_pm1b_cnt_blk : &fadt->x_pm1a_cnt_blk;
    uint32_t x_off = (uint32_t)(is_b
        ? offsetof(struct acpi_fadt, x_pm1b_cnt_blk)
        : offsetof(struct acpi_fadt, x_pm1a_cnt_blk));
    uint32_t legacy_off = (uint32_t)(is_b
        ? offsetof(struct acpi_fadt, pm1b_cnt_blk)
        : offsetof(struct acpi_fadt, pm1a_cnt_blk));

    *present = 0;
    memset(out, 0, sizeof(*out));

    if (acpi_field_present(len, x_off,
                           (uint32_t)sizeof(*x)) && x->address != 0 &&
        (x->space_id == ACPI_GAS_SYSTEM_MEMORY ||
         x->space_id == ACPI_GAS_SYSTEM_IO))
    {
        *out = *x;
        *present = 1;
        return;
    }
    if (g_hw_reduced)
        return;
    if (acpi_field_present(len, legacy_off, 4))
    {
        uint32_t addr = is_b ? fadt->pm1b_cnt_blk : fadt->pm1a_cnt_blk;
        if (addr != 0)
        {
            out->space_id = ACPI_GAS_SYSTEM_IO;
            out->bit_width = 16;
            out->bit_offset = 0;
            out->access_size = 2;   /* word access */
            out->address = addr;
            *present = 1;
        }
    }
}

static void acpi_init_fadt(void)
{
    struct acpi_fadt *fadt;
    struct s5_search_ctx s5ctx;
    uint32_t flags = 0;
    uint64_t dsdt_phys = 0;

    fadt = (struct acpi_fadt *)acpi_find_table("FACP");
    if (!fadt)
    {
        printk("ACPI: FACP not found - power-off via ACPI S5 unavailable\n");
        return;
    }
    if (fadt->header.length < sizeof(fadt->header) ||
        fadt->header.length > ACPI_MAX_TABLE_LENGTH)
    {
        printk("ACPI: FACP length %u looks bogus, ignoring\n",
               fadt->header.length);
        return;
    }
    if (acpi_checksum(fadt, fadt->header.length) != 0)
        printk("ACPI: FACP checksum mismatch (continuing)\n");

    if (acpi_field_present(fadt->header.length,
                           offsetof(struct acpi_fadt, flags), 4))
        flags = fadt->flags;
    g_hw_reduced = (flags & ACPI_FADT_HW_REDUCED_ACPI) ? 1 : 0;

    /* pm1a_cnt_blk (off 64) + pm1b_cnt_blk (off 68), via X_ GAS first. */
    acpi_cache_pm1_cnt(fadt, 0, &g_pm1a_cnt_gas, &g_pm1a_cnt_present);
    acpi_cache_pm1_cnt(fadt, 1, &g_pm1b_cnt_gas, &g_pm1b_cnt_present);

    /* smi_cmd (off 56, 4 bytes) + acpi_enable (off 57, 1 byte). */
    if (acpi_field_present(fadt->header.length,
                           offsetof(struct acpi_fadt, acpi_enable), 1))
    {
        g_smi_cmd = fadt->smi_cmd;
        g_acpi_enable = fadt->acpi_enable;
        g_acpi_enable_present = 1;
    }

    /* RESET_REG is only described as supported when RESET_REG_SUP is
       set; without the flag its contents are reserved and must not be
       written to (uACPI checks the same bit). */
    if ((flags & ACPI_FADT_RESET_REG_SUP) &&
        acpi_field_present(fadt->header.length,
                           offsetof(struct acpi_fadt, reset_reg),
                           (uint32_t)sizeof(struct acpi_generic_address)) &&
        fadt->reset_reg.address != 0)
    {
        g_reset_reg = fadt->reset_reg;
        g_reset_present = 1;
        if (acpi_field_present(fadt->header.length,
                               offsetof(struct acpi_fadt, reset_value), 1))
            g_reset_value = fadt->reset_value;
    }

    /* HW-reduced sleep control register (ACPI 5.0+ FADT + GAS). */
    if (acpi_field_present(fadt->header.length,
                           offsetof(struct acpi_fadt,
                                    sleep_control_reg),
                           (uint32_t)sizeof(struct acpi_generic_address)) &&
        fadt->sleep_control_reg.address != 0)
    {
        g_sleep_control_gas = fadt->sleep_control_reg;
        g_sleep_control_present = 1;
    }

    printk("ACPI: FACP pm1a_cnt=%s space=%u addr=0x%lx "
           "pm1b_cnt=%s space=%u addr=0x%lx smi_cmd=0x%x "
           "acpi_enable=0x%x%s%s\n",
           g_pm1a_cnt_present ? "yes" : "no",
           g_pm1a_cnt_gas.space_id,
           (unsigned long)g_pm1a_cnt_gas.address,
           g_pm1b_cnt_present ? "yes" : "no",
           g_pm1b_cnt_gas.space_id,
           (unsigned long)g_pm1b_cnt_gas.address,
           g_smi_cmd, g_acpi_enable,
           g_reset_present ? " reset_reg=yes" : "",
           g_hw_reduced ? " hw_reduced=yes" : "");

    /* Locate the DSDT: prefer the 64-bit x_dsdt (offset 140), fall back
       to the 32-bit dsdt (offset 40) like ACPICA/uACPI do. */
    if (acpi_field_present(fadt->header.length,
                           offsetof(struct acpi_fadt, x_dsdt), 8) &&
        fadt->x_dsdt != 0)
        dsdt_phys = fadt->x_dsdt;
    else if (acpi_field_present(fadt->header.length,
                                offsetof(struct acpi_fadt, dsdt), 4))
        dsdt_phys = fadt->dsdt;

    memset(&s5ctx, 0, sizeof(s5ctx));
    if (dsdt_phys != 0)
    {
        struct acpi_sdt_header *dsdt =
            (struct acpi_sdt_header *)(uintptr_t)dsdt_phys;

        if (__builtin_memcmp(dsdt->signature, "DSDT", 4) == 0)
            acpi_scan_s5_in_table(dsdt, "DSDT", &s5ctx);
        else
            printk("ACPI: FACP DSDT pointer 0x%lx has signature "
                   "%c%c%c%c, not DSDT\n",
                   (unsigned long)dsdt_phys,
                   dsdt->signature[0], dsdt->signature[1],
                   dsdt->signature[2], dsdt->signature[3]);
    }
    else
    {
        printk("ACPI: FACP names no DSDT\n");
    }

    if (!s5ctx.found)
        acpi_for_each_table(acpi_scan_ssdt_cb, &s5ctx);

    if (s5ctx.found)
    {
        g_s5_found = 1;
        g_slp_typa = s5ctx.slp_typa;
        g_slp_typb = s5ctx.slp_typb;
    }
    else
    {
        printk("ACPI: no valid _S5_ package found - "
               "ACPI S5 power-off unavailable\n");
    }
}

int acpi_cpu_count(void) { return g_madt_cpu_count; }

int acpi_cpu_info(int idx, uint32_t *apic_id, uint32_t *flags, int *is_x2apic)
{
    if (idx < 0 || idx >= g_madt_cpu_count)
        return -1;
    if (apic_id) *apic_id = g_madt_cpus[idx].id;
    if (flags) *flags = g_madt_cpus[idx].flags;
    if (is_x2apic) *is_x2apic = g_madt_cpus[idx].is_x2;
    return 0;
}

void acpi_init(void *rsdp_addr)
{
    if (!rsdp_addr)
    {
        printk("ACPI: no RSDP\n");
        return;
    }
    g_rsdp = (struct acpi_rsdp *)rsdp_addr;
    if (__builtin_memcmp(g_rsdp->signature, "RSD PTR ", 8) != 0)
    {
        printk("ACPI: bad RSDP signature at %p, scanning memory...\n",
               rsdp_addr);
        /* Scan low memory (the traditional RSDP location on real PCs)
           for a valid RSDP, in case the bootloader could not provide
           one. A signature match alone is not enough: candidate RSDPs
           must also pass the checksum, or stray "RSD PTR " bytes in
           RAM would be accepted as a table pointer. */
        struct acpi_rsdp *found = 0;
        for (uintptr_t base = 0; base < 0x100000; base += 16)
        {
            struct acpi_rsdp *cand = (struct acpi_rsdp *)(uintptr_t)base;
            if (__builtin_memcmp(cand->signature, "RSD PTR ", 8) == 0 &&
                acpi_rsdp_checksum_ok(cand))
            {
                found = cand;
                break;
            }
        }
        if (!found)
        {
            printk("ACPI: no valid RSDP found\n");
            g_rsdp = 0;
            return;
        }
        printk("ACPI: found RSDP at %p\n", found);
        g_rsdp = found;
        rsdp_addr = found;
    }
    if (!acpi_rsdp_checksum_ok(g_rsdp))
    {
        printk("ACPI: RSDP checksum failed\n");
        g_rsdp = 0;
        return;
    }
    g_revision = g_rsdp->revision;
    printk("ACPI: RSDP v%u oem=%c%c%c%c%c%c\n", g_revision,
           g_rsdp->oem[0], g_rsdp->oem[1], g_rsdp->oem[2],
           g_rsdp->oem[3], g_rsdp->oem[4], g_rsdp->oem[5]);

    if (g_revision > 0 && g_rsdp->xsdt_addr == 0 &&
        g_rsdp->rsdt_addr == 0)
    {
        printk("ACPI: both XSDT and RSDT addresses are zero\n");
        g_rsdp = 0;
        return;
    }

    /* MADT first for the log order, but its absence or a bad checksum
       must not abort init: the FACP/DSDT parsing below is what power
       control needs, and it is independent of the MADT. */
    acpi_init_madt((struct acpi_sdt_header *)acpi_find_table("APIC"));
    acpi_init_dmar(acpi_find_table("DMAR"));
    acpi_init_fadt();
}

/* Cold reboot. Tries the ACPI reset register first, then the 8042
   keyboard-controller reset pulse and a final triple fault as a last
   resort. The reset register is only used when the FACP advertises it
   via RESET_REG_SUP (see acpi_init_fadt). */
void acpi_reboot(void)
{
    printk("ACPI: reboot requested\n");

    if (g_reset_present && acpi_gas_write8(&g_reset_reg,
                                           g_reset_value) == 0)
    {
        int i;
        for (i = 0; i < 100; i++)
            acpi_pause();
    }

    /* 8042 "pulse reset line" (works on QEMU and most PCs). */
    outb(0x64, 0xFE);
    acpi_pause();

    /* Last resort: triple fault via a null write. */
    *(volatile uint8_t *)0 = 0;
    for (;;)
        hal_cpu_halt();
}

/* Program one PM1x_CNT register for S5 in a single read-modify-write:
   clear SLP_TYP + SLP_EN, set SLP_TYP to the firmware's \_S5_ value for
   this register, set SLP_EN - preserving SCI_EN and every other bit.
   (Writing a guessed/iterated SLP_TYP, as the old code did, can enter
   S1/S3-style states or nothing at all on real chipsets; the only
   correct value is the one in \_S5_.) */
static int acpi_program_pm1_s5(const struct acpi_generic_address *gas,
                               uint8_t slp_typ)
{
    uint16_t current;
    uint16_t value;

    if (slp_typ > ACPI_SLP_TYP_MAX)
        return -1;
    if (acpi_gas_read16(gas, &current) != 0)
        return -1;
    value = acpi_pm1_cnt_s5_value(current, slp_typ);
    return acpi_gas_write16(gas, value);
}

/* Enable ACPI mode before asserting SLP_EN if firmware has not already:
   if SCI_EN is not set, write acpi_enable to smi_cmd, poll SCI_EN with
   a bounded wait, and set it directly as a fallback. Never touched on
   HW-reduced hardware (there is no PM1 block / SCI_EN there) and never
   via a truncated port number: the register goes through its GAS, so
   MMIO-described PM1 blocks work too. */
static void acpi_enable_acpi(void)
{
    const struct acpi_generic_address *gas;
    uint16_t value;
    int i;

    if (g_hw_reduced)
        return;
    gas = g_pm1a_cnt_present ? &g_pm1a_cnt_gas
        : g_pm1b_cnt_present ? &g_pm1b_cnt_gas
        : 0;
    if (!gas)
        return;
    if (acpi_gas_read16(gas, &value) != 0)
        return;
    if (value & ACPI_PM1_CNT_SCI_EN_MASK)
        return;                     /* already in ACPI mode */

    if (g_acpi_enable_present && g_smi_cmd != 0 &&
        g_smi_cmd <= 0xFFFFu)
        outb((uint16_t)g_smi_cmd, g_acpi_enable);
    acpi_pause();

    for (i = 0; i < 100; i++)
    {
        if (acpi_gas_read16(gas, &value) != 0)
            break;
        if (value & ACPI_PM1_CNT_SCI_EN_MASK)
            return;
        acpi_pause();
    }
    if (value & ACPI_PM1_CNT_SCI_EN_MASK)
        return;
    acpi_gas_write16(gas, (uint16_t)(value | ACPI_PM1_CNT_SCI_EN_MASK));
    acpi_pause();
}

void acpi_poweroff(void)
{
    int attempt;

    printk("ACPI: power-off requested\n");

    if (!g_s5_found)
    {
        printk("ACPI: no _S5_ SLP_TYP known, cannot power off via ACPI\n");
    }
    else if (g_hw_reduced)
    {
        /* HW-reduced: no PM1 blocks; program SLEEP_CONTROL_REG. */
        if (!g_sleep_control_present)
        {
            printk("ACPI: HW-reduced FACP has no sleep control register\n");
        }
        else
        {
            uint8_t current = 0;

            if (acpi_gas_read8(&g_sleep_control_gas, &current) == 0 &&
                acpi_gas_write8(&g_sleep_control_gas,
                                acpi_sleep_control_s5_value(current,
                                                            g_slp_typa)) == 0)
            {
                acpi_stall_after_slp_en();
            }
            printk("ACPI: S5 via sleep control register ignored\n");
        }
    }
    else if (!g_pm1a_cnt_present && !g_pm1b_cnt_present)
    {
        printk("ACPI: FACP provides no PM1_CNT register\n");
    }
    else
    {
        acpi_enable_acpi();

        /* One retry, mirroring uACPI: some firmware is slow to act on
           the first SLP_EN, and re-asserting the identical correct
           value is harmless (unlike guessing new SLP_TYP values). */
        for (attempt = 0; attempt < 2; attempt++)
        {
            if (g_pm1a_cnt_present)
                acpi_program_pm1_s5(&g_pm1a_cnt_gas, g_slp_typa);
            acpi_pause();

            /* PM1b only when present, distinct from PM1a (some
               firmware aliases both blocks to one register) and with
               a decodable SLP_TYPb. */
            if (g_pm1b_cnt_present &&
                !(g_pm1b_cnt_gas.space_id == g_pm1a_cnt_gas.space_id &&
                  g_pm1b_cnt_gas.address == g_pm1a_cnt_gas.address))
            {
                if (g_slp_typb <= ACPI_SLP_TYP_MAX)
                    acpi_program_pm1_s5(&g_pm1b_cnt_gas, g_slp_typb);
                else
                    printk("ACPI: SLP_TYPb=%u invalid, "
                           "skipping PM1b_CNT\n", g_slp_typb);
            }
            acpi_stall_after_slp_en();
            /* Still running: loop retries once, then falls through. */
        }
    }

    /* No (working) ACPI power control: degrade to a reset rather than
       hanging with a live machine or poking guessed-at I/O ports. */
    printk("ACPI: S5 unavailable/ignored, resetting instead\n");
    acpi_reboot();
    for (;;)
        hal_cpu_halt();
}

int acpi_ioapic_count(void) { return g_ioapic_count; }

int acpi_ioapic_info(int idx, uint64_t *addr, uint32_t *gsi_base)
{
    if (idx < 0 || idx >= g_ioapic_count)
        return -1;
    if (addr) *addr = g_ioapics[idx].addr;
    if (gsi_base) *gsi_base = g_ioapics[idx].gsi_base;
    return 0;
}

int acpi_iso_lookup(uint8_t irq, uint32_t *gsi, uint16_t *flags)
{
    for (int i = 0; i < g_iso_count; i++)
    {
        if (g_isos[i].irq == irq)
        {
            if (gsi) *gsi = g_isos[i].gsi;
            if (flags) *flags = g_isos[i].flags;
            return 0;
        }
    }
    return -1;
}
