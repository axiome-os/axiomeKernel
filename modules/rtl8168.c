/*
 * Realtek RTL8111/RTL8168 PCI Express Gigabit Ethernet driver.
 *
 * Register programming follows the RTL8111B/RTL8168B Registers Datasheet
 * (Rev 1.0) and the RTL8169SC/8110SC Registers Datasheet (Rev 1.0). Where
 * those documents are silent about a chip revision, the r8169 reference
 * driver's behavior is cited inline and the difference is confined to one
 * helper. The chip revision is identified from TxConfig[29:20] and drives
 * every revision-dependent decision through rtl8168_chip_info /
 * rtl8168_family_caps.
 *
 * axiomeOS integration:
 *   - PCI discovery through kernel/pci.h + the axdrivers device model
 *   - DMA through pmm_alloc_frames_dma32() + vmm_mmap_phys()
 *   - interrupts through the HAL (hal_irq_register/route) on a dedicated
 *     IDT vector per controller instance
 *   - packet path through struct netdev and the mbuf pool
 *
 * The driver is built into the kernel (AXIOME_BUILTIN_DRIVER) so the NIC is
 * available before userspace starts and so it can own a private IDT vector.
 */

#include "rtl8168.h"

#include "pci.h"
#include "pmm.h"
#include "vmm.h"
#include "netdev.h"
#include "net_buf.h"
#include "ethernet.h"
#include "dhcp.h"
#include "hal/cshim.h"
#include "idt.h"
#include "ioapic.h"
#include "slab.h"
#include "string.h"
#include "printk.h"
#include "spinlock.h"
#include "clock.h"
#include "driver.h"
#include "module.h"
#include <axdrivers/axdrv.h>
#include <axdrivers/kernel.h>

/* ---------------------------------------------------------------- *
 * Configuration                                                     *
 * ---------------------------------------------------------------- */

#define RTL8168_MAX_INSTANCES  4

/* 128 Rx descriptors keep half of the 256-entry mbuf pool available
   for the Tx path and the protocol stack (the e1000 driver makes the
   same trade-off). */
#define RTL8168_RX_DESC_COUNT  128
#define RTL8168_TX_DESC_COUNT  128

#define RTL8168_RX_BUF_SIZE    2048u   /* <= MBUF_DATA_SIZE, multiple of 8 */
#define RTL8168_RX_BUDGET      64
#define RTL8168_MAX_TX_LEN     1536u   /* must fit the programmed MTPS */
#define RTL8168_RMS_VALUE      0x0600u /* max accepted Rx frame (1536) */

/* One private IDT vector per controller instance. Vectors 0x50-0x53 are
   not used elsewhere (0x20-0x24 PIC devices, 0x30-0x33 xHCI, 0x40-0x43
   virtio-net, 0xE0-0xE3 IPIs, 0xFE APIC error). */
#define RTL8168_VECTOR_BASE   0x50

/* MADT ISO encoding used by ioapic_set_entry_flags(): bits 1:0 = polarity
   (3 = active-low), bits 3:2 = trigger (3 = level). PCI INTx is
   level-triggered and active-low. */
#define RTL8168_INTX_IOAPIC_FLAGS 0x000Fu

#define RTL8168_MTPS_8168     0x0Cu   /* 128-byte units: > 1518 (datasheet) */
#define RTL8168_EARLYTX_8169  0x3Fu   /* no early transmit (r8169 reference) */

/* Timeouts, in polling iterations of the given delay. */
#define RTL8168_RESET_DELAY_US   100
#define RTL8168_RESET_TRIES     1000
#define RTL8168_MDIO_DELAY_US   25
#define RTL8168_MDIO_TRIES      100
#define RTL8168_PHY_RESET_TRIES 200

#define RTL8168_ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

/* ---------------------------------------------------------------- *
 * Software state                                                    *
 * ---------------------------------------------------------------- */

struct rtl8168_softc {
    int in_use;                 /* slot claimed (guarded by s_probe_lock) */
    int bound;                  /* fully initialised and registered */

    struct pci_device *pdev;
    uint16_t pci_cmd_orig;

    volatile uint8_t *mmio;     /* register window (BAR + page offset) */
    volatile uint8_t *mmio_base; /* mapped page, for unmapping */
    uint64_t mmio_pages;

    const struct rtl8168_chip_info *chip;
    const struct rtl8168_family_caps *caps;
    int dma_64bit;
    uint32_t ocp_base;          /* GPHY OCP page (8168G+) */

    uint8_t mac[6];
    uint8_t irq;                /* PCI interrupt line / IOAPIC GSI */
    uint8_t vector;
    int irq_registered;

    struct netdev netdev;
    int netdev_registered;

    /* Rx ring. */
    struct rtl8168_desc *rx_ring;
    uint64_t rx_ring_phys;
    struct mbuf *rx_mbufs[RTL8168_RX_DESC_COUNT];
    uint32_t rx_head;
    spinlock_t rx_lock;

    /* Tx ring. */
    struct rtl8168_desc *tx_ring;
    uint64_t tx_ring_phys;
    struct mbuf *tx_mbufs[RTL8168_TX_DESC_COUNT];
    uint32_t tx_head;           /* first descriptor the NIC may still own */
    uint32_t tx_tail;           /* next descriptor to hand out */
    spinlock_t tx_lock;
    int tx_stopped;

    /* Bottom-half state (set by the ISR, consumed by the poll). */
    volatile int link_check;
    uint32_t poll_count;

    int link_up;
    uint32_t link_speed;
    int full_duplex;
    int dhcp_started;

    /* Statistics. */
    uint64_t rx_packets;
    uint64_t rx_errors;
    uint64_t rx_dropped;
    uint64_t tx_packets;
    uint64_t tx_errors;
    uint64_t tx_dropped;
};

static struct rtl8168_softc s_rtl8168[RTL8168_MAX_INSTANCES];
static spinlock_t s_rtl8168_probe_lock = SPINLOCK_INIT;

extern void isr_rtl8168_0(void);
extern void isr_rtl8168_1(void);
extern void isr_rtl8168_2(void);
extern void isr_rtl8168_3(void);

static const uintptr_t s_rtl8168_isr[RTL8168_MAX_INSTANCES] = {
    (uintptr_t)&isr_rtl8168_0,
    (uintptr_t)&isr_rtl8168_1,
    (uintptr_t)&isr_rtl8168_2,
    (uintptr_t)&isr_rtl8168_3,
};

/* ---------------------------------------------------------------- *
 * Low-level helpers                                                 *
 * ---------------------------------------------------------------- */

static inline uint8_t rtl_r8(const struct rtl8168_softc *sc, uint16_t reg)
{
    return *(volatile uint8_t *)(sc->mmio + reg);
}

static inline uint16_t rtl_r16(const struct rtl8168_softc *sc, uint16_t reg)
{
    return *(volatile uint16_t *)(sc->mmio + reg);
}

static inline uint32_t rtl_r32(const struct rtl8168_softc *sc, uint16_t reg)
{
    return *(volatile uint32_t *)(sc->mmio + reg);
}

static inline void rtl_w8(const struct rtl8168_softc *sc, uint16_t reg,
                          uint8_t val)
{
    *(volatile uint8_t *)(sc->mmio + reg) = val;
}

static inline void rtl_w16(const struct rtl8168_softc *sc, uint16_t reg,
                           uint16_t val)
{
    *(volatile uint16_t *)(sc->mmio + reg) = val;
}

static inline void rtl_w32(const struct rtl8168_softc *sc, uint16_t reg,
                           uint32_t val)
{
    *(volatile uint32_t *)(sc->mmio + reg) = val;
}

/* Compiler barrier between descriptor writes and the ownership handoff.
   x86 is TSO: stores stay ordered, so no CPU fence is needed here. */
static inline void rtl_barrier(void)
{
    __asm__ __volatile__("" ::: "memory");
}

/* The ownership word is shared with the device: acquire when reading the
   NIC's completion, release when handing the descriptor over. */
static inline uint32_t rtl_desc_load_opts1(const struct rtl8168_desc *d)
{
    return __atomic_load_n(&d->opts1, __ATOMIC_ACQUIRE);
}

static inline void rtl_desc_store_opts1(struct rtl8168_desc *d, uint32_t v)
{
    __atomic_store_n(&d->opts1, v, __ATOMIC_RELEASE);
}

/* Busy-wait using the monotonic clock (TSC-based, lock-free and therefore
   safe in interrupt context). */
static void rtl_delay_us(uint32_t us)
{
    uint64_t start = clock_mono_ns();
    uint64_t wait = (uint64_t)us * 1000ull;
    while (clock_mono_ns() - start < wait)
    {
        hal_cpu_pause();
    }
}

/* Read back a register to flush a posted MMIO write. */
static inline void rtl_commit(const struct rtl8168_softc *sc)
{
    (void)rtl_r8(sc, RTL8168_REG_CHIPCMD);
}

/* ---------------------------------------------------------------- *
 * Extended register access (8168C+): ERI and GPHY OCP               *
 * ---------------------------------------------------------------- */

/* ERI indirect access (ERIAR/ERIDR). r8169 reference, _rtl_eri_read. */
static uint32_t rtl_eri_read(struct rtl8168_softc *sc, uint16_t addr)
{
    rtl_w32(sc, RTL8168_REG_ERIAR,
            RTL8168_ERIAR_EXGMAC | RTL8168_ERIAR_MASK_1111 | addr);
    for (int i = 0; i < RTL8168_MDIO_TRIES; i++)
    {
        if (rtl_r32(sc, RTL8168_REG_ERIAR) & RTL8168_ERIAR_FLAG)
        {
            return rtl_r32(sc, RTL8168_REG_ERIDR);
        }
        rtl_delay_us(RTL8168_MDIO_DELAY_US);
    }
    return 0xFFFFFFFFu;
}

static int rtl_eri_write(struct rtl8168_softc *sc, uint16_t addr, uint32_t mask,
                         uint32_t val)
{
    rtl_w32(sc, RTL8168_REG_ERIDR, val);
    rtl_w32(sc, RTL8168_REG_ERIAR,
            RTL8168_ERIAR_WRITE | RTL8168_ERIAR_EXGMAC | mask | addr);
    for (int i = 0; i < RTL8168_MDIO_TRIES; i++)
    {
        if (!(rtl_r32(sc, RTL8168_REG_ERIAR) & RTL8168_ERIAR_FLAG))
        {
            return 0;
        }
        rtl_delay_us(RTL8168_MDIO_DELAY_US);
    }
    return -1;
}

/* GPHY OCP access (8168G+). r8169 reference, r8168_phy_ocp_read/write. */
static int rtl_ocp_phy_read(struct rtl8168_softc *sc, uint32_t reg)
{
    rtl_w32(sc, RTL8168_REG_GPHY_OCP,
            (uint32_t)reg << RTL8168_GPHY_OCP_REG_SHIFT);
    for (int i = 0; i < 10; i++)
    {
        uint32_t v = rtl_r32(sc, RTL8168_REG_GPHY_OCP);
        if (v & RTL8168_GPHY_OCP_FLAG)
        {
            return (int)(v & RTL8168_GPHY_OCP_DATA_MASK);
        }
        rtl_delay_us(RTL8168_MDIO_DELAY_US);
    }
    return -1;
}

static int rtl_ocp_phy_write(struct rtl8168_softc *sc, uint32_t reg,
                             uint16_t data)
{
    rtl_w32(sc, RTL8168_REG_GPHY_OCP,
            RTL8168_GPHY_OCP_FLAG |
                ((uint32_t)reg << RTL8168_GPHY_OCP_REG_SHIFT) |
                (uint32_t)data);
    for (int i = 0; i < 10; i++)
    {
        if (!(rtl_r32(sc, RTL8168_REG_GPHY_OCP) & RTL8168_GPHY_OCP_FLAG))
        {
            return 0;
        }
        rtl_delay_us(RTL8168_MDIO_DELAY_US);
    }
    return -1;
}

/* ---------------------------------------------------------------- *
 * MDIO                                                              *
 * ---------------------------------------------------------------- */

/* 8168G: disable PHY MCU interrupts before a PHY reset or power change
   (r8169 reference, rtl8168g_phy_suspend_quirk). */
static void rtl_phy_suspend_quirk(struct rtl8168_softc *sc, uint16_t val)
{
    if (!(sc->chip->quirks & RTL8168_QUIRK_PHY_SUSPEND_8168G))
    {
        return;
    }
    uint32_t v = rtl_eri_read(sc, 0x1A8);
    if (v == 0xFFFFFFFFu)
    {
        return;
    }
    if ((val & RTL8168_BMCR_RESET) || !(val & RTL8168_BMCR_PDOWN))
        v |= 0xFC000000u;
    else
        v &= ~0xFC000000u;
    (void)rtl_eri_write(sc, 0x1A8, RTL8168_ERIAR_MASK_1111, v);
}

/* MII register access. Older chips use the PHYAR window; 8168G+ reach the
   PHY through GPHY OCP with a page selector in register 0x1f. */
static int rtl_mdio_read(struct rtl8168_softc *sc, uint8_t reg)
{
    int val = -1;

    if (sc->caps->mdio_ocp)
    {
        if (reg == 0x1F)
        {
            return (sc->ocp_base == RTL8168_GPHY_OCP_STD_BASE)
                       ? 0
                       : (int)(sc->ocp_base >> 4);
        }
        if (sc->ocp_base != RTL8168_GPHY_OCP_STD_BASE)
        {
            reg -= 0x10;
        }
        return rtl_ocp_phy_read(
            sc, sc->ocp_base + reg * 2u);
    }

    if (sc->chip->quirks & RTL8168_QUIRK_MDIO_8168DP)
    {
        rtl_w32(sc, RTL8168_REG_DLLPR,
                rtl_r32(sc, RTL8168_REG_DLLPR) & ~RTL8168_DP_MDIO_ACCESS);
    }

    rtl_w32(sc, RTL8168_REG_PHYAR,
            ((uint32_t)reg << RTL8168_PHYAR_REG_SHIFT) & RTL8168_PHYAR_REG_MASK);
    for (int i = 0; i < RTL8168_MDIO_TRIES; i++)
    {
        uint32_t v = rtl_r32(sc, RTL8168_REG_PHYAR);
        if (v & RTL8168_PHYAR_FLAG)
        {
            val = (int)(v & RTL8168_PHYAR_DATA_MASK);
            break;
        }
        rtl_delay_us(RTL8168_MDIO_DELAY_US);
    }

    if (sc->chip->quirks & RTL8168_QUIRK_MDIO_8168DP)
    {
        rtl_w32(sc, RTL8168_REG_DLLPR,
                rtl_r32(sc, RTL8168_REG_DLLPR) | RTL8168_DP_MDIO_ACCESS);
    }

    /* The PHY needs 20us after the completion flag before the next
       command (r8169 reference, datasheet timing note). */
    rtl_delay_us(20);
    return val;
}

static int rtl_mdio_write(struct rtl8168_softc *sc, uint8_t reg, uint16_t val)
{
    int rc = -1;

    if (sc->caps->mdio_ocp)
    {
        if (reg == 0x1F)
        {
            sc->ocp_base = val ? ((uint32_t)val << 4)
                               : RTL8168_GPHY_OCP_STD_BASE;
            return 0;
        }
        if (sc->ocp_base != RTL8168_GPHY_OCP_STD_BASE)
        {
            reg -= 0x10;
        }
        if (sc->ocp_base == RTL8168_GPHY_OCP_STD_BASE &&
            reg == RTL8168_MII_BMCR)
            rtl_phy_suspend_quirk(sc, val);
        return rtl_ocp_phy_write(
            sc, sc->ocp_base + reg * 2u, val);
    }

    if (sc->chip->quirks & RTL8168_QUIRK_MDIO_8168DP)
    {
        rtl_w32(sc, RTL8168_REG_DLLPR,
                rtl_r32(sc, RTL8168_REG_DLLPR) & ~RTL8168_DP_MDIO_ACCESS);
    }

    rtl_w32(sc, RTL8168_REG_PHYAR,
            RTL8168_PHYAR_FLAG |
                (((uint32_t)reg << RTL8168_PHYAR_REG_SHIFT) &
                 RTL8168_PHYAR_REG_MASK) |
                (uint32_t)val);
    for (int i = 0; i < RTL8168_MDIO_TRIES; i++)
    {
        if (!(rtl_r32(sc, RTL8168_REG_PHYAR) & RTL8168_PHYAR_FLAG))
        {
            rc = 0;
            break;
        }
        rtl_delay_us(RTL8168_MDIO_DELAY_US);
    }

    if (sc->chip->quirks & RTL8168_QUIRK_MDIO_8168DP)
    {
        rtl_w32(sc, RTL8168_REG_DLLPR,
                rtl_r32(sc, RTL8168_REG_DLLPR) | RTL8168_DP_MDIO_ACCESS);
    }

    rtl_delay_us(20);
    return rc;
}

/* ---------------------------------------------------------------- *
 * PHY                                                               *
 * ---------------------------------------------------------------- */

/* Bring the integrated PHY out of reset and start auto-negotiation.
   Returns 0 when the PHY answered; a missing PHY is a hard probe error. */
static int rtl_phy_init(struct rtl8168_softc *sc)
{
    int i;

    /* Some boards leave the PHY page selector dirty across firmware
       handoff (r8169 reference, MDIO_VER_25/26). */
    if (sc->chip->quirks & RTL8168_QUIRK_PHY_PAGE_RST)
    {
        (void)rtl_mdio_write(sc, 0x1F, 0);
    }

    int bmcr = rtl_mdio_read(sc, RTL8168_MII_BMCR);
    if (bmcr < 0)
    {
        printk("RTL8168: PHY does not respond (BMCR read failed)\n");
        return -1;
    }

    if (rtl_mdio_write(sc, RTL8168_MII_BMCR,
                       (uint16_t)(bmcr | RTL8168_BMCR_RESET)) < 0)
    {
        printk("RTL8168: PHY reset write failed\n");
        return -1;
    }
    for (i = 0; i < RTL8168_PHY_RESET_TRIES; i++)
    {
        int v = rtl_mdio_read(sc, RTL8168_MII_BMCR);
        if (v >= 0 && !(v & RTL8168_BMCR_RESET))
        {
            break;
        }
        rtl_delay_us(1000);
    }
    if (i == RTL8168_PHY_RESET_TRIES)
    {
        printk("RTL8168: PHY reset timed out\n");
        return -1;
    }

    /* Advertise 10/100 full+half duplex and symmetric pause; gigabit
       ability lives in the 1000Base-T control register. */
    if (rtl_mdio_write(sc, RTL8168_MII_ANAR,
                       RTL8168_ANAR_SELECTOR_8023 | RTL8168_ANAR_100FD |
                           RTL8168_ANAR_100HD | RTL8168_ANAR_10FD |
                           RTL8168_ANAR_10HD | RTL8168_ANAR_PAUSE) < 0)
    {
        printk("RTL8168: PHY ANAR write failed\n");
        return -1;
    }
    (void)rtl_mdio_write(sc, RTL8168_MII_GBCR, RTL8168_GBCR_1000FD);

    if (rtl_mdio_write(sc, RTL8168_MII_BMCR,
                       RTL8168_BMCR_ANENABLE | RTL8168_BMCR_ANRESTART) < 0)
    {
        printk("RTL8168: PHY auto-negotiation start failed\n");
        return -1;
    }

    /* Auto-negotiation completes asynchronously; link state is picked up
       later from PHYstatus by the interrupt/poll path. */
    return 0;
}

/* Read the continuously-updated PHY status register and publish link
   state. Called from probe, the interrupt bottom half and the poll. */
static void rtl_link_update(struct rtl8168_softc *sc)
{
    uint8_t st = rtl_r8(sc, RTL8168_REG_PHYSTATUS);
    int up = (st & RTL8168_PHYSTS_LINK) != 0;
    uint32_t speed = 0;
    int full = (st & RTL8168_PHYSTS_FULLDUP) != 0;

    if (st & RTL8168_PHYSTS_1000F)
        speed = 1000;
    else if (st & RTL8168_PHYSTS_100)
        speed = 100;
    else if (st & RTL8168_PHYSTS_10)
        speed = 10;

    if (up != sc->link_up || speed != sc->link_speed ||
        full != sc->full_duplex)
    {
        printk("RTL8168: %s link %s", sc->netdev.name,
               up ? "up" : "down");
        if (up)
        {
            printk(" %u Mbps %s duplex", (unsigned)speed,
                   full ? "full" : "half");
        }
        printk("\n");
        sc->link_up = up;
        sc->link_speed = speed;
        sc->full_duplex = full;
    }

    if (up && !sc->dhcp_started)
    {
        sc->dhcp_started = 1;
        dhcp_start(&sc->netdev);
    }
}

/* ---------------------------------------------------------------- *
 * DMA memory                                                        *
 * ---------------------------------------------------------------- */

/* Physically contiguous DMA memory below 4 GiB, mapped into the kernel
   window. Returns the virtual address, or NULL; *phys_out receives the
   bus address. */
static void *rtl_dma_alloc(size_t bytes, uint64_t *phys_out)
{
    size_t pages = (bytes + PAGE_SIZE - 1) / PAGE_SIZE;
    void *phys = pmm_alloc_frames_dma32((uint64_t)pages);
    if (!phys)
    {
        return 0;
    }
    void *virt = vmm_mmap_phys((uint64_t)(uintptr_t)phys, pages, MMU_WRITE);
    if (!virt)
    {
        pmm_free_frames(phys, (uint64_t)pages);
        return 0;
    }
    memset(virt, 0, pages * PAGE_SIZE);
    *phys_out = (uint64_t)(uintptr_t)phys;
    return virt;
}

static void rtl_dma_free(void *virt, size_t bytes, uint64_t phys)
{
    if (!virt)
    {
        return;
    }
    size_t pages = (bytes + PAGE_SIZE - 1) / PAGE_SIZE;
    vmm_unmap_range((uint64_t)(uintptr_t)virt, pages);
    pmm_free_frames((void *)(uintptr_t)phys, (uint64_t)pages);
}

/* ---------------------------------------------------------------- *
 * Controller reset / initialisation                                 *
 * ---------------------------------------------------------------- */

static int rtl_reset(struct rtl8168_softc *sc)
{
    rtl_w8(sc, RTL8168_REG_CHIPCMD, RTL8168_CHIPCMD_RST);
    for (int i = 0; i < RTL8168_RESET_TRIES; i++)
    {
        if (!(rtl_r8(sc, RTL8168_REG_CHIPCMD) & RTL8168_CHIPCMD_RST))
        {
            return 0;
        }
        rtl_delay_us(RTL8168_RESET_DELAY_US);
    }
    printk("RTL8168: controller reset timed out\n");
    return -1;
}

/* Ethernet address: the ID registers are autoloaded from the EEPROM.
   Newer chips keep a backup in ERI 0xe0/0xe4 when no EEPROM is strapped
   (r8169 reference, rtl_read_mac_address). */
static int rtl_read_mac(struct rtl8168_softc *sc)
{
    uint32_t lo = rtl_r32(sc, RTL8168_REG_MAC0);
    uint32_t hi = rtl_r32(sc, RTL8168_REG_MAC4);
    uint8_t mac[6] = {
        (uint8_t)(lo), (uint8_t)(lo >> 8), (uint8_t)(lo >> 16),
        (uint8_t)(lo >> 24), (uint8_t)(hi), (uint8_t)(hi >> 8),
    };

    if (!rtl8168_mac_is_valid(mac) &&
        (sc->chip->family == RTL8168_FAMILY_8168E ||
         sc->chip->family == RTL8168_FAMILY_8168F ||
         sc->chip->family == RTL8168_FAMILY_8168G ||
         sc->chip->family == RTL8168_FAMILY_8168H))
    {
        uint32_t v = rtl_eri_read(sc, 0xE0);
        mac[0] = (uint8_t)(v);
        mac[1] = (uint8_t)(v >> 8);
        mac[2] = (uint8_t)(v >> 16);
        mac[3] = (uint8_t)(v >> 24);
        v = rtl_eri_read(sc, 0xE4);
        mac[4] = (uint8_t)(v);
        mac[5] = (uint8_t)(v >> 8);
    }

    if (!rtl8168_mac_is_valid(mac))
    {
        printk("RTL8168: no valid Ethernet address "
               "(IDR=%02x:%02x:%02x:%02x:%02x:%02x)\n",
               mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        return -1;
    }
    memcpy(sc->mac, mac, sizeof(sc->mac));
    return 0;
}

/* Program the station address into the receive address registers. The
   ID registers only accept 32-bit writes (datasheet section 2.1).
   The caller must hold the configuration registers unlocked. */
static void rtl_write_mac(struct rtl8168_softc *sc, const uint8_t *mac)
{
    rtl_w32(sc, RTL8168_REG_MAC4, (uint32_t)mac[4] | ((uint32_t)mac[5] << 8));
    rtl_commit(sc);
    rtl_w32(sc, RTL8168_REG_MAC0,
            (uint32_t)mac[0] | ((uint32_t)mac[1] << 8) |
                ((uint32_t)mac[2] << 16) | ((uint32_t)mac[3] << 24));
    rtl_commit(sc);
}

static int rtl_rings_alloc(struct rtl8168_softc *sc)
{
    sc->rx_ring = (struct rtl8168_desc *)rtl_dma_alloc(
        RTL8168_RX_DESC_COUNT * sizeof(struct rtl8168_desc), &sc->rx_ring_phys);
    if (!sc->rx_ring)
    {
        printk("RTL8168: out of DMA memory for the Rx ring\n");
        return -1;
    }
    sc->tx_ring = (struct rtl8168_desc *)rtl_dma_alloc(
        RTL8168_TX_DESC_COUNT * sizeof(struct rtl8168_desc), &sc->tx_ring_phys);
    if (!sc->tx_ring)
    {
        printk("RTL8168: out of DMA memory for the Tx ring\n");
        return -1;
    }

    /* Ring base addresses must be 256-byte aligned (datasheet 6.1). */
    if ((sc->rx_ring_phys & (RTL8168_RING_ALIGN - 1)) ||
        (sc->tx_ring_phys & (RTL8168_RING_ALIGN - 1)))
    {
        printk("RTL8168: descriptor ring alignment error\n");
        return -1;
    }

    for (uint32_t i = 0; i < RTL8168_RX_DESC_COUNT; i++)
    {
        struct mbuf *m = mbuf_alloc();
        if (!m)
        {
            printk("RTL8168: mbuf pool exhausted at Rx descriptor %u\n",
                   (unsigned)i);
            return -1;
        }
        if (!rtl8168_dma_addr_ok(m->phys, sc->dma_64bit))
        {
            printk("RTL8168: Rx buffer above the DMA address limit "
                   "(0x%lx), DAC=%d\n", (unsigned long)m->phys,
                   sc->dma_64bit);
            mbuf_free(m);
            return -1;
        }
        sc->rx_mbufs[i] = m;
        struct rtl8168_desc *d = &sc->rx_ring[i];
        d->opts2 = 0;
        d->addr_lo = (uint32_t)m->phys;
        d->addr_hi = (uint32_t)(m->phys >> 32);
        rtl_barrier();
        rtl_desc_store_opts1(d, rtl8168_rx_opts1(
                                    RTL8168_RX_BUF_SIZE,
                                    i == RTL8168_RX_DESC_COUNT - 1));
    }
    sc->rx_head = 0;
    sc->tx_head = 0;
    sc->tx_tail = 0;
    return 0;
}

static void rtl_rings_free(struct rtl8168_softc *sc)
{
    for (uint32_t i = 0; i < RTL8168_RX_DESC_COUNT; i++)
    {
        if (sc->rx_mbufs[i])
        {
            mbuf_free(sc->rx_mbufs[i]);
            sc->rx_mbufs[i] = 0;
        }
    }
    for (uint32_t i = 0; i < RTL8168_TX_DESC_COUNT; i++)
    {
        if (sc->tx_mbufs[i])
        {
            mbuf_free(sc->tx_mbufs[i]);
            sc->tx_mbufs[i] = 0;
        }
    }
    if (sc->rx_ring)
    {
        rtl_dma_free(sc->rx_ring,
                     RTL8168_RX_DESC_COUNT * sizeof(struct rtl8168_desc),
                     sc->rx_ring_phys);
        sc->rx_ring = 0;
    }
    if (sc->tx_ring)
    {
        rtl_dma_free(sc->tx_ring,
                     RTL8168_TX_DESC_COUNT * sizeof(struct rtl8168_desc),
                     sc->tx_ring_phys);
        sc->tx_ring = 0;
    }
}

/* Program the MAC for operation. The sequence follows the driver
   programming note (RTL8111B datasheet appendix A-1): C+ Command first,
   then Command, then the remaining registers. */
static int rtl_hw_init(struct rtl8168_softc *sc)
{
    /* C+ Command carries the EEPROM-autoloaded DAC setting; read it
       before the reset so the value can be preserved. */
    uint16_t cp = rtl_r16(sc, RTL8168_REG_CPLUSCMD);

    /* Mask and acknowledge all interrupts before touching anything. */
    rtl_w16(sc, RTL8168_REG_IMR, 0);
    rtl_w16(sc, RTL8168_REG_ISR, 0xFFFF);

    if (rtl_reset(sc) < 0)
    {
        return -1;
    }

    if (rtl_read_mac(sc) < 0)
    {
        return -1;
    }

    /* Descriptor addresses are 64-bit; whether the chip drives all 64 bits
       depends on the EEPROM-configured DAC bit (PCI parts) or is native
       (PCIe parts). */
    sc->dma_64bit = sc->caps->dma_64bit &&
                    (sc->chip->family != RTL8168_FAMILY_8169 ||
                     (cp & RTL8168_CPLUS_DAC));

    /* C+ Command is the configuration key and is word-access only.
       Preserve the EEPROM-autoloaded DAC setting, disable the offloads
       and features this driver does not implement. */
    cp &= (uint16_t)~(RTL8168_CPLUS_ENDIAN | RTL8168_CPLUS_RXVLAN |
                      RTL8168_CPLUS_RXCHKSUM);
    if (sc->chip->family == RTL8168_FAMILY_8169)
    {
        cp |= RTL8168_CPLUS_MULRW;      /* multiple read/write (r8169) */
    if (sc->chip->quirks & RTL8168_QUIRK_ANA_PLL)
        cp |= RTL8168_CPLUS_ANAPLL;     /* 8169S/8110S analog PLL (r8169) */
    rtl_w16(sc, RTL8168_REG_CPLUSCMD, cp);
    }

    /* Command: transmitter and receiver stay disabled until the rings
       are programmed and the PHY is ready. */
    rtl_w8(sc, RTL8168_REG_CHIPCMD, 0);

    /* Configuration registers are write-protected until 9346CR = 0xc0.
       Everything below up to the final lock depends on this. */
    rtl_w8(sc, RTL8168_REG_9346CR, RTL8168_9346_UNLOCK);

    /* Wake-on-LAN stays off; MSI is disabled because this driver uses
       INTx through the IOAPIC. */
    uint8_t cfg2 = rtl_r8(sc, RTL8168_REG_CONFIG2);
    if (sc->chip->family >= RTL8168_FAMILY_8168E)
    {
        cfg2 &= (uint8_t)~0x80u; /* ClkReqEn: no clock request without ASPM */
    rtl_w8(sc, RTL8168_REG_CONFIG2,
           (uint8_t)(cfg2 & ~RTL8168_CONFIG2_MSIEN));
    }

    uint8_t cfg3 = rtl_r8(sc, RTL8168_REG_CONFIG3);
    cfg3 &= (uint8_t)~(RTL8168_CONFIG3_MAGIC | RTL8168_CONFIG3_LINKUP |
                       RTL8168_CONFIG3_BEACON | RTL8168_CONFIG3_JUMBO0);
    /* G+ may lock up if a PCI reset happens while the link is in L2/L3
       (r8169 reference, rtl_pcie_state_l2l3_disable). */
    if (sc->chip->family == RTL8168_FAMILY_8168G ||
        sc->chip->family == RTL8168_FAMILY_8168H)
        cfg3 &= (uint8_t)~RTL8168_CONFIG3_RDY_L23;
    rtl_w8(sc, RTL8168_REG_CONFIG3, cfg3);

    uint8_t cfg5 = rtl_r8(sc, RTL8168_REG_CONFIG5);
    rtl_w8(sc, RTL8168_REG_CONFIG5,
           (uint8_t)(cfg5 & ~(RTL8168_CONFIG5_BWF | RTL8168_CONFIG5_MWF |
                              RTL8168_CONFIG5_UWF | RTL8168_CONFIG5_LANWAKE)));

    /* Jumbo frames are not supported (MTU is fixed at 1500): clear the
       per-revision jumbo enable bits so oversized frames are rejected by
       RMS instead of being fragmented across descriptors. */
    if (sc->chip->family != RTL8168_FAMILY_8169)
    {
        rtl_w8(sc, RTL8168_REG_CONFIG4,
               (uint8_t)(rtl_r8(sc, RTL8168_REG_CONFIG4) &
                         ~(RTL8168_CONFIG4_JUMBO1 | 0x01u)));
    }

    /* Tx configuration: shortest inter-frame gap and unlimited DMA burst.
       Never clobber the chip-version bits read back from this register.
       Written in rtl_start(): the datasheet notes TxConfig can only be
       changed while TE is set. */

    /* Maximum accepted Rx frame size; must never be zero or the
       receiver is dead (datasheet section 2.18). */
    rtl_w16(sc, RTL8168_REG_RMS, RTL8168_RMS_VALUE);

    /* Max Tx packet size (8168, unit 128 bytes) / early Tx threshold
       (8169, unit 32 bytes). */
    if (sc->chip->family == RTL8168_FAMILY_8169)
        rtl_w8(sc, RTL8168_REG_MTPS, RTL8168_EARLYTX_8169);
    else
        rtl_w8(sc, RTL8168_REG_MTPS, RTL8168_MTPS_8168);

    /* Accept all multicast hashes: the stack has no multicast filter
       programming interface yet. MAR0-7 span 8 bytes and are 32-bit
       access only (datasheet section 2.1). */
    rtl_w32(sc, RTL8168_REG_MAR0, 0xFFFFFFFFu);
    rtl_w32(sc, (uint16_t)(RTL8168_REG_MAR0 + 4), 0xFFFFFFFFu);

    rtl_write_mac(sc, sc->mac);

    /* Quirks that newer chips need before the data path works. Each is
       gated on the revision that documents it (r8169 reference). */
    if (sc->caps->rxdv_gate_disable)
    {
        rtl_w32(sc, RTL8168_REG_MISC,
                rtl_r32(sc, RTL8168_REG_MISC) & ~RTL8168_MISC_RXDV_GATED);
    }
    if (sc->caps->eri_packet_filter)
    {
        /* Read-modify-write: ERI 0xdc carries other state bits
           (r8169 reference, rtl_reset_packet_filter). */
        uint32_t pf = rtl_eri_read(sc, 0xDC);
        if (pf != 0xFFFFFFFFu)
        {
            (void)rtl_eri_write(sc, 0xDC, RTL8168_ERIAR_MASK_1111,
                                pf & ~1u);
            (void)rtl_eri_write(sc, 0xDC, RTL8168_ERIAR_MASK_1111,
                                (pf & ~1u) | 1u);
        }
    }

    if (rtl_phy_init(sc) < 0)
    {
        return -1;
    }

    /* Interrupt mitigation off: one interrupt per event, like the
       reference driver's initial configuration. */
    rtl_w16(sc, RTL8168_REG_INTRMITIGATE, 0);

    rtl_w8(sc, RTL8168_REG_9346CR, RTL8168_9346_LOCK);
    return 0;
}

/* Hand the descriptor rings to the controller and enable the data path.
   Called once the rings and the PHY are ready. */
static void rtl_start(struct rtl8168_softc *sc)
{
    /* Rx/Tx descriptor start addresses (64-bit, 256-byte aligned).
       High dword first, as in the reference driver. */
    rtl_w32(sc, (uint16_t)(RTL8168_REG_TNPDS + 4),
            (uint32_t)(sc->tx_ring_phys >> 32));
    rtl_w32(sc, RTL8168_REG_TNPDS, (uint32_t)sc->tx_ring_phys);
    rtl_w32(sc, (uint16_t)(RTL8168_REG_RDSAR + 4),
            (uint32_t)(sc->rx_ring_phys >> 32));
    rtl_w32(sc, RTL8168_REG_RDSAR, (uint32_t)sc->rx_ring_phys);

    rtl_w8(sc, RTL8168_REG_CHIPCMD,
           RTL8168_CHIPCMD_RE | RTL8168_CHIPCMD_TE);

    /* TxConfig is only writable while TE is set (datasheet section 2.7).
       Preserve the chip-version bits. */
    uint32_t txcfg = rtl_r32(sc, RTL8168_REG_TCR);
    txcfg &= RTL8168_TCR_XID_MASK;
    txcfg |= RTL8168_TCR_IFG_DEFAULT | RTL8168_TCR_DMA_UNLIMITED;
    rtl_w32(sc, RTL8168_REG_TCR, txcfg);

    /* Rx configuration: accept broadcast, multicast and our address;
       drop bad CRC / runt frames. */
    uint32_t rxcfg = sc->chip->rx_config_init | RTL8168_RCR_AB |
                     RTL8168_RCR_AM | RTL8168_RCR_APM;
    rtl_w32(sc, RTL8168_REG_RCR, rxcfg);
}

/* ---------------------------------------------------------------- *
 * Rx path                                                           *
 * ---------------------------------------------------------------- */

/* Hand one completed descriptor's buffer to the network stack and re-arm
   the slot with a fresh buffer. The descriptor lock is held only for the
   ring manipulation, never across the protocol stack. */
static void rtl_rx_drain(struct rtl8168_softc *sc, int budget)
{
    int done = 0;

    while (done < budget)
    {
        struct mbuf *m = 0;
        uint32_t status = 0;
        int eor;
        unsigned long flags = spin_lock_irq(&sc->rx_lock);

        struct rtl8168_desc *d = &sc->rx_ring[sc->rx_head];
        uint32_t opts1 = rtl_desc_load_opts1(d);
        if (rtl8168_desc_owned(opts1))
        {
            spin_unlock_irq(&sc->rx_lock, flags);
            break;
        }
        status = opts1;
        m = sc->rx_mbufs[sc->rx_head];
        eor = sc->rx_head == RTL8168_RX_DESC_COUNT - 1;

        struct mbuf *nm = mbuf_alloc();
        if (nm && rtl8168_dma_addr_ok(nm->phys, sc->dma_64bit))
        {
            sc->rx_mbufs[sc->rx_head] = nm;
            d->addr_lo = (uint32_t)nm->phys;
            d->addr_hi = (uint32_t)(nm->phys >> 32);
            d->opts2 = 0;
            rtl_barrier();
            rtl_desc_store_opts1(d, rtl8168_rx_opts1(RTL8168_RX_BUF_SIZE, eor));
        }
        else
        {
            if (nm)
            {
                mbuf_free(nm);
            }
            /* No replacement: keep the buffer, drop the frame. */
            m = 0;
            d->opts2 = 0;
            rtl_barrier();
            rtl_desc_store_opts1(d, rtl8168_rx_opts1(RTL8168_RX_BUF_SIZE, eor));
            sc->rx_dropped++;
        }
        sc->rx_head = rtl8168_ring_next(sc->rx_head, RTL8168_RX_DESC_COUNT);
        spin_unlock_irq(&sc->rx_lock, flags);

        if (m)
        {
            uint32_t len = rtl8168_rx_frame_len(status);

            if (!rtl8168_rx_is_complete(status) ||
                rtl8168_rx_has_error(status))
            {
                sc->rx_errors++;
                mbuf_free(m);
            }
            else if (len < ETH_HDR_LEN + 4)
            {
                sc->rx_dropped++;
                mbuf_free(m);
            }
            else
            {
                /* The descriptor reports the length including the
                   4-byte FCS; the stack wants the frame without it. */
                len -= 4;
                if (len > MBUF_DATA_SIZE)
                {
                    len = MBUF_DATA_SIZE;
                }
                m->data_off = 0;
                m->len = len;
                sc->rx_packets++;
                netdev_rx_poll(&sc->netdev, m);
            }
        }
        done++;
    }
}

/* ---------------------------------------------------------------- *
 * Tx path                                                           *
 * ---------------------------------------------------------------- */

static void rtl_tx_reclaim(struct rtl8168_softc *sc)
{
    int wake = 0;
    int reclaimed = 0;
    unsigned long flags = spin_lock_irq(&sc->tx_lock);

    while (sc->tx_head != sc->tx_tail)
    {
        struct rtl8168_desc *d = &sc->tx_ring[sc->tx_head];
        if (rtl8168_desc_owned(rtl_desc_load_opts1(d)))
        {
            break;
        }
        if (sc->tx_mbufs[sc->tx_head])
        {
            mbuf_free(sc->tx_mbufs[sc->tx_head]);
            sc->tx_mbufs[sc->tx_head] = 0;
        }
        d->opts1 = 0;
        d->opts2 = 0;
        sc->tx_head = rtl8168_ring_next(sc->tx_head, RTL8168_TX_DESC_COUNT);
        sc->tx_packets++;
        reclaimed = 1;
    }
    /* 8168 erratum: TxPoll requests can be lost when packets are queued
       back-to-back. Re-kick the queue from the completion path when work
       is still pending (r8169 reference, rtl_tx). */
    if (reclaimed && sc->tx_head != sc->tx_tail)
    {
        rtl_w8(sc, RTL8168_REG_TPPOLL, RTL8168_TPPOLL_NPQ);
    }

    if (sc->tx_stopped &&
        rtl8168_ring_used(sc->tx_head, sc->tx_tail,
                          RTL8168_TX_DESC_COUNT) <
            RTL8168_TX_DESC_COUNT / 2)
    {
        sc->tx_stopped = 0;
        wake = 1;
    }

    spin_unlock_irq(&sc->tx_lock, flags);

    if (wake)
    {
        netdev_wake_queue(&sc->netdev);
    }
}

/* netdev Tx callback: takes ownership of `m`. */
static int rtl8168_tx(struct netdev *dev, struct mbuf *m)
{
    struct rtl8168_softc *sc = (struct rtl8168_softc *)dev->priv;
    if (!sc || !sc->bound)
    {
        mbuf_free(m);
        return -1;
    }

    size_t total = mbuf_total_len(m);
    if (total == 0 || total > RTL8168_MAX_TX_LEN || total > 0xFFFF)
    {
        sc->tx_dropped++;
        mbuf_free(m);
        return -1;
    }

    /* One descriptor per packet: copy the chain into a DMA buffer. */
    struct mbuf *txm = mbuf_alloc();
    if (!txm)
    {
        sc->tx_dropped++;
        mbuf_free(m);
        return -1;
    }
    if (!rtl8168_dma_addr_ok(txm->phys, sc->dma_64bit))
    {
        printk("RTL8168: Tx buffer above the DMA address limit\n");
        sc->tx_dropped++;
        mbuf_free(txm);
        mbuf_free(m);
        return -1;
    }
    size_t off = 0;
    for (struct mbuf *seg = m; seg && off < total; seg = seg->next_seg)
    {
        size_t n = seg->len;
        if (n > total - off)
        {
            n = total - off;
        }
        memcpy(txm->data + off, seg->data + seg->data_off, n);
        off += n;
    }
    if (off != total)
    {
        sc->tx_dropped++;
        mbuf_free(txm);
        mbuf_free(m);
        return -1;
    }
    txm->data_off = 0;
    txm->len = total;

    int need_stop = 0;
    unsigned long flags = spin_lock_irq(&sc->tx_lock);
    uint32_t next = rtl8168_ring_next(sc->tx_tail, RTL8168_TX_DESC_COUNT);
    if (next == sc->tx_head)
    {
        if (!sc->tx_stopped)
        {
            sc->tx_stopped = 1;
            need_stop = 1;
        }
        spin_unlock_irq(&sc->tx_lock, flags);
        sc->tx_dropped++;
        mbuf_free(txm);
        mbuf_free(m);
        if (need_stop)
        {
            netdev_stop_queue(dev);
        }
        return -1;
    }

    struct rtl8168_desc *d = &sc->tx_ring[sc->tx_tail];
    d->opts2 = 0;
    d->addr_lo = (uint32_t)txm->phys;
    d->addr_hi = (uint32_t)(txm->phys >> 32);
    rtl_barrier();
    rtl_desc_store_opts1(d, rtl8168_tx_opts1((uint32_t)total, 1, 1,
                                             sc->tx_tail ==
                                                 RTL8168_TX_DESC_COUNT - 1));
    sc->tx_mbufs[sc->tx_tail] = txm;
    sc->tx_tail = next;

    /* Kick the normal-priority queue (datasheet 2.4). */
    rtl_w8(sc, RTL8168_REG_TPPOLL, RTL8168_TPPOLL_NPQ);
    spin_unlock_irq(&sc->tx_lock, flags);

    mbuf_free(m);
    return 0;
}

/* ---------------------------------------------------------------- *
 * Interrupt handling                                                *
 * ---------------------------------------------------------------- */

/* Top half: acknowledge the device and record events. Packet processing
   happens in the polled bottom half (rtl_poll_all), which runs in thread
   context in the kernel main loop, so the protocol stack is never entered
   from the interrupt handler. */
static void rtl_irq(void *ctx, void *frame)
{
    struct rtl8168_softc *sc = (struct rtl8168_softc *)ctx;
    (void)frame;

    uint16_t status = rtl_r16(sc, RTL8168_REG_ISR);
    if (!status)
    {
        hal_irq_eoi();
        return;
    }
    /* Write-one-to-clear (datasheet 2.6). */
    rtl_w16(sc, RTL8168_REG_ISR, status);

    if (status & RTL8168_INT_LINKCHG)
    {
        sc->link_check = 1;
    }
    if (status & RTL8168_INT_TER)
    {
        sc->tx_errors++;
    }
    if (status & RTL8168_INT_RER)
    {
        sc->rx_errors++;
    }

    hal_irq_eoi();
}

/* Registered with netdev_register_poll: the main loop calls this every
   iteration. Drains Rx and completed Tx descriptors and services link
   changes flagged by the ISR (or detected periodically when the controller
   has no usable interrupt line). */
static void rtl_poll_all(void)
{
    for (int i = 0; i < RTL8168_MAX_INSTANCES; i++)
    {
        struct rtl8168_softc *sc = &s_rtl8168[i];
        if (!sc->bound)
        {
            continue;
        }
        rtl_rx_drain(sc, RTL8168_RX_BUDGET);
        rtl_tx_reclaim(sc);
        if (sc->link_check || (++sc->poll_count & 1023u) == 0)
        {
            sc->link_check = 0;
            rtl_link_update(sc);
        }
    }
}

/* ---------------------------------------------------------------- *
 * Probe / release                                                   *
 * ---------------------------------------------------------------- */

/* Find the first memory BAR of the function. The register window lives in
   MMIO space on every supported chip (the I/O BAR is optional). */
static uint64_t rtl_find_mmio_bar(const struct pci_device *pdev, int *bar_idx)
{
    for (int i = 0; i < 6; i++)
    {
        if (pdev->bar[i] == 0)
        {
            continue;
        }
        if (pdev->bar[i] & 1u)
        {
            continue; /* I/O space */
        }
        uint64_t a = pci_bar_addr(pdev, i);
        if (a)
        {
            *bar_idx = i;
            return a;
        }
    }
    return 0;
}

/* Configure the PCI function for operation: force the power state to D0
   (firmware may leave the function in D3) and disable ASPM L0s/L1. The
   r8169 reference does the same (pcim_enable_device +
   pci_disable_link_state(PCIE_LINK_STATE_L1)) because these controllers are
   known to stop responding with ASPM L1 enabled. Standard PCI/PCIe
   capability accesses only; a no-op on the PCI-only RTL8169/8110 parts. */
static void rtl_pci_configure(struct pci_device *pdev)
{
    uint8_t cap = pci_read8(pdev->bus, pdev->dev, pdev->func, 0x34) & 0xFCu;

    for (int guard = 0; cap && guard < 48; guard++)
    {
        uint8_t id = pci_read8(pdev->bus, pdev->dev, pdev->func, cap);
        if (id == 0x01u) /* PCI Power Management */
        {
            uint8_t off = (uint8_t)(cap + 4); /* PMCSR */
            uint16_t pmcsr =
                pci_read16(pdev->bus, pdev->dev, pdev->func, off);
            if ((pmcsr & 0x0003u) != 0)
            {
                pci_write16(pdev->bus, pdev->dev, pdev->func, off,
                            (uint16_t)(pmcsr & ~0x0003u));
                (void)pci_read16(pdev->bus, pdev->dev, pdev->func, off);
                /* PCI PM: wait 10 ms after D3hot -> D0 before any access. */
                rtl_delay_us(10000);
            }
        }
        else if (id == 0x10u) /* PCI Express */
        {
            uint8_t off = (uint8_t)(cap + 0x10); /* Link Control */
            uint16_t lnkctl =
                pci_read16(pdev->bus, pdev->dev, pdev->func, off);
            lnkctl &= (uint16_t)~0x0003u;        /* ASPM Control: L0s/L1 */
            pci_write16(pdev->bus, pdev->dev, pdev->func, off, lnkctl);
        }
        else if (id == 0x05u) /* MSI: never leave it enabled (we use INTx) */
        {
            uint8_t off = (uint8_t)(cap + 2); /* Message Control */
            uint16_t mc =
                pci_read16(pdev->bus, pdev->dev, pdev->func, off);
            if (mc & 0x0001u)
            {
                pci_write16(pdev->bus, pdev->dev, pdev->func, off,
                            (uint16_t)(mc & ~0x0001u));
            }
        }
        cap = pci_read8(pdev->bus, pdev->dev, pdev->func,
                        (uint8_t)(cap + 1)) & 0xFCu;
    }
}

static void rtl_release(struct rtl8168_softc *sc)
{
    if (!sc->in_use)
    {
        return;
    }
    sc->bound = 0;

    if (sc->irq_registered)
    {
        /* Mask the line before dropping the handler so a dispatched
           interrupt cannot run against freed state. */
        ioapic_set_entry_flags(sc->irq, sc->vector, 0, 1,
                               RTL8168_INTX_IOAPIC_FLAGS);
        hal_irq_unregister(sc->vector);
        sc->irq_registered = 0;
    }

    if (sc->mmio)
    {
        rtl_w16(sc, RTL8168_REG_IMR, 0);
        rtl_w16(sc, RTL8168_REG_ISR, 0xFFFF);
        rtl_w8(sc, RTL8168_REG_CHIPCMD, 0);
        (void)rtl_reset(sc);
    }

    if (sc->netdev_registered)
    {
        netdev_unregister(&sc->netdev);
        sc->netdev_registered = 0;
    }

    /* Drain any in-flight ring user before freeing the rings. */
    {
        unsigned long f = spin_lock_irq(&sc->rx_lock);
        spin_unlock_irq(&sc->rx_lock, f);
        f = spin_lock_irq(&sc->tx_lock);
        spin_unlock_irq(&sc->tx_lock, f);
    }

    rtl_rings_free(sc);

    if (sc->mmio_base)
    {
        /* The BAR belongs to the device: unmap the kernel view but never
           hand its frames back to the page allocator. */
        for (uint64_t i = 0; i < sc->mmio_pages; i++)
        {
            vmm_unmap_page((uint64_t)(uintptr_t)sc->mmio_base + i * PAGE_SIZE);
        }
        sc->mmio_base = 0;
        sc->mmio = 0;
    }

    /* Leave the function as it was found. */
    if (sc->pdev)
    {
        pci_write16(sc->pdev->bus, sc->pdev->dev, sc->pdev->func, 0x04,
                    sc->pci_cmd_orig);
        sc->pdev = 0;
    }

    sc->in_use = 0;
}

static int rtl_probe(struct pci_device *pdev)
{
    struct rtl8168_softc *sc = 0;
    int slot = -1;
    int bar = -1;

    unsigned long flags = spin_lock_irq(&s_rtl8168_probe_lock);
    for (int i = 0; i < RTL8168_MAX_INSTANCES; i++)
    {
        if (!s_rtl8168[i].in_use)
        {
            memset(&s_rtl8168[i], 0, sizeof(s_rtl8168[i]));
            s_rtl8168[i].in_use = 1;
            slot = i;
            break;
        }
    }
    spin_unlock_irq(&s_rtl8168_probe_lock, flags);
    if (slot < 0)
    {
        printk("RTL8168: no free controller slot\n");
        return -1;
    }

    sc = &s_rtl8168[slot];
    sc->ocp_base = RTL8168_GPHY_OCP_STD_BASE;

    /* Enable memory space and bus mastering before touching the BAR. */
    sc->pdev = pdev;
    uint16_t cmd = pci_read16(pdev->bus, pdev->dev, pdev->func, 0x04);
    sc->pci_cmd_orig = cmd;
    cmd |= 0x0006u;          /* MEMEN | BMEN */
    cmd &= (uint16_t)~0x0400u; /* clear INTx disable */
    pci_write16(pdev->bus, pdev->dev, pdev->func, 0x04, cmd);

    rtl_pci_configure(pdev);

    uint64_t mmio_phys = rtl_find_mmio_bar(pdev, &bar);
    if (!mmio_phys)
    {
        printk("RTL8168: no MMIO BAR\n");
        rtl_release(sc);
        return -1;
    }
    /* vmm_mmap_phys() maps whole pages, and a BAR is only aligned to its
       own size: keep the offset inside the page and add it to the mapped
       base. A 256-byte window at a 256-byte-aligned address never crosses
       the page boundary. */
    uint64_t mmio_page = mmio_phys & ~(uint64_t)(PAGE_SIZE - 1);
    uint32_t mmio_off = (uint32_t)(mmio_phys - mmio_page);
    sc->mmio_pages = 1;
    sc->mmio_base = (volatile uint8_t *)vmm_mmap_phys(
        mmio_page, sc->mmio_pages, MMU_WRITE | MMU_UNCACHED);
    if (!sc->mmio_base)
    {
        printk("RTL8168: cannot map MMIO BAR%d at 0x%lx\n", bar,
               (unsigned long)mmio_phys);
        rtl_release(sc);
        return -1;
    }
    sc->mmio = sc->mmio_base + mmio_off;

    /* Identify the revision from TxConfig before any register writes. */
    uint32_t txconfig = rtl_r32(sc, RTL8168_REG_TCR);
    if (txconfig == 0xFFFFFFFFu || txconfig == 0)
    {
        printk("RTL8168: device does not respond (TxConfig=0x%x)\n",
               txconfig);
        rtl_release(sc);
        return -1;
    }
    sc->chip = rtl8168_identify(txconfig);
    sc->caps = rtl8168_family_caps(
        (enum rtl8168_family)sc->chip->family);
    uint32_t xid = rtl8168_xid_from_txconfig(txconfig);
    if (sc->chip->family == RTL8168_FAMILY_UNKNOWN)
    {
        printk("RTL8168: unsupported chip revision XID 0x%x "
               "(vendor %x device %x)\n", (unsigned)xid,
               (int)pdev->vendor, (int)pdev->device);
        rtl_release(sc);
        return -1;
    }
    printk("RTL8168: %s (XID 0x%x) at %x:%x.%x\n", sc->chip->name,
           (unsigned)xid, (int)pdev->bus, (int)pdev->dev,
           (int)pdev->func);

    sc->irq = pdev->irq;
    sc->vector = (uint8_t)(RTL8168_VECTOR_BASE + slot);

    if (rtl_hw_init(sc) < 0)
    {
        printk("RTL8168: controller initialisation failed\n");
        rtl_release(sc);
        return -1;
    }

    if (rtl_rings_alloc(sc) < 0)
    {
        rtl_release(sc);
        return -1;
    }

    /* Generic netdev. Pick the first free ethN name so several NICs can
       coexist. */
    struct netdev *nd = &sc->netdev;
    memset(nd, 0, sizeof(*nd));
    int eth = 0;
    char name[16];
    for (; eth < 16; eth++)
    {
        int k = 0;
        const char *pre = "eth";
        while (*pre)
        {
            name[k++] = *pre++;
        }
        if (eth >= 10)
        {
            name[k++] = (char)('0' + eth / 10);
        }
        name[k++] = (char)('0' + eth % 10);
        name[k] = 0;
        if (!netdev_find(name))
        {
            break;
        }
    }
    if (eth == 16)
    {
        printk("RTL8168: no free ethN interface name\n");
        rtl_release(sc);
        return -1;
    }
    strcpy(nd->name, name);
    memcpy(nd->mac, sc->mac, sizeof(sc->mac));
    nd->mtu = 1500;
    nd->tx = rtl8168_tx;
    nd->priv = sc;

    /* Interrupt line: install the private vector while the line is
       masked, register the handler, then unmask. */
    if (sc->irq && sc->irq != 0xFF)
    {
        idt_set_gate(sc->vector, s_rtl8168_isr[slot], 0x8E, 0);
        ioapic_set_entry_flags(sc->irq, sc->vector, 0, 1,
                               RTL8168_INTX_IOAPIC_FLAGS);
        if (hal_irq_register(sc->vector, rtl_irq, sc) != 0)
        {
            printk("RTL8168: cannot register IRQ %d\n", (int)sc->irq);
            rtl_release(sc);
            return -1;
        }
        sc->irq_registered = 1;
    }
    else
    {
        printk("RTL8168: no PCI interrupt line; running in polled mode\n");
    }

    netdev_register(nd);
    sc->netdev_registered = 1;

    /* Start the data path, then enable interrupts and unmask the line. */
    rtl_start(sc);
    rtl_w16(sc, RTL8168_REG_IMR, RTL8168_INT_ENABLED);
    if (sc->irq_registered)
    {
        ioapic_set_entry_flags(sc->irq, sc->vector, 0, 0,
                               RTL8168_INTX_IOAPIC_FLAGS);
    }

    sc->bound = 1;

    rtl_link_update(sc);

    printk("RTL8168: %s bound (IRQ %d, vector 0x%x, MAC "
           "%02x:%02x:%02x:%02x:%02x:%02x)\n",
           nd->name, (int)sc->irq, (int)sc->vector, sc->mac[0], sc->mac[1],
           sc->mac[2], sc->mac[3], sc->mac[4], sc->mac[5]);
    return 0;
}

/* axdrivers ops adapter: the legacy probe takes a struct pci_device*. */
static int rtl_probe_axdrv(struct axdrv_device *dev)
{
    if (!dev || !dev->bus_device)
    {
        return -1;
    }
    return rtl_probe((struct pci_device *)dev->bus_device);
}

static const struct axdrv_id s_rtl8168_ids[] = {
    { .vendor_id = RTL8168_PCI_VENDOR_REALTEK,
      .device_id = RTL8168_PCI_DEV_8168,
      .match_flags = AXDRV_MATCH_VENDOR | AXDRV_MATCH_DEVICE },
    { .vendor_id = RTL8168_PCI_VENDOR_REALTEK,
      .device_id = RTL8168_PCI_DEV_8169,
      .match_flags = AXDRV_MATCH_VENDOR | AXDRV_MATCH_DEVICE },
    { .vendor_id = RTL8168_PCI_VENDOR_REALTEK,
      .device_id = RTL8168_PCI_DEV_8167,
      .match_flags = AXDRV_MATCH_VENDOR | AXDRV_MATCH_DEVICE },
    { .vendor_id = RTL8168_PCI_VENDOR_REALTEK,
      .device_id = RTL8168_PCI_DEV_8129,
      .match_flags = AXDRV_MATCH_VENDOR | AXDRV_MATCH_DEVICE },
};

static struct axdrv_driver_ops s_rtl8168_ops = {
    .probe = rtl_probe_axdrv,
};

AXDRV_KERNEL_DRIVER(rtl8168, s_rtl8168_ids,
                    RTL8168_ARRAY_SIZE(s_rtl8168_ids), &s_rtl8168_ops);

void rtl8168_driver_init(void)
{
    netdev_register_poll(rtl_poll_all);
    axdrv_driver_register(&rtl8168);
}
