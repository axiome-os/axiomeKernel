#ifndef AXIOME_MODULES_RTL8168_H
#define AXIOME_MODULES_RTL8168_H

#include <stdint.h>
#include <stddef.h>

/*
 * Realtek RTL8111/RTL8168 Gigabit Ethernet controller definitions.
 *
 * Sources of truth, in order of preference:
 *   1. RTL8111B/RTL8168B Registers Datasheet (Rev 1.0, 2006)
 *   2. RTL8169SC(L)/RTL8110SC(L) Registers Datasheet (Rev 1.0)
 *   3. RTL8111E / RTL8111F product datasheets
 *   4. The r8169 reference driver (for revision-specific behavior the
 *      register datasheets do not document)
 *
 * This header is deliberately free of kernel dependencies so the
 * hardware-independent logic in rtl8168_hw.c can be unit-tested on the
 * host.
 */

/* ---------------------------------------------------------------- *
 * PCI identification                                               *
 * ---------------------------------------------------------------- */

#define RTL8168_PCI_VENDOR_REALTEK 0x10ECu

/* Device IDs handled by this driver (r8169 reference id table). */
#define RTL8168_PCI_DEV_8129 0x8129u    /* no-EEPROM default id */
#define RTL8168_PCI_DEV_8167 0x8167u    /* RTL8110SC/8169SC */
#define RTL8168_PCI_DEV_8168 0x8168u    /* RTL8111/8168 PCIe */
#define RTL8168_PCI_DEV_8169 0x8169u    /* RTL8169/8110 */

/* ---------------------------------------------------------------- *
 * MAC registers (RTL8111B registers datasheet, section 2.1)        *
 * ---------------------------------------------------------------- */

#define RTL8168_REG_MAC0        0x00u    /* IDR0..IDR5: Ethernet address */
#define RTL8168_REG_MAC4        0x04u
#define RTL8168_REG_MAR0        0x08u    /* MAR0..MAR7: multicast hash */
#define RTL8168_REG_DTCCR       0x10u    /* tally counter dump command */
#define RTL8168_REG_TNPDS       0x20u    /* Tx normal-priority descriptor start */
#define RTL8168_REG_THPDS       0x28u    /* Tx high-priority descriptor start */
#define RTL8168_REG_CHIPCMD     0x37u
#define RTL8168_REG_TPPOLL      0x38u
#define RTL8168_REG_IMR         0x3Cu
#define RTL8168_REG_ISR         0x3Eu
#define RTL8168_REG_TCR         0x40u
#define RTL8168_REG_RCR         0x44u
#define RTL8168_REG_TCTR        0x48u
#define RTL8168_REG_9346CR      0x50u
#define RTL8168_REG_CONFIG0     0x51u
#define RTL8168_REG_CONFIG1     0x52u
#define RTL8168_REG_CONFIG2     0x53u
#define RTL8168_REG_CONFIG3     0x54u
#define RTL8168_REG_CONFIG4     0x55u
#define RTL8168_REG_CONFIG5     0x56u
#define RTL8168_REG_PHYAR       0x60u
#define RTL8168_REG_PHYSTATUS   0x6Cu
#define RTL8168_REG_RMS         0xDAu    /* Rx packet maximum size */
#define RTL8168_REG_CPLUSCMD    0xE0u
#define RTL8168_REG_INTRMITIGATE 0xE2u
#define RTL8168_REG_RDSAR       0xE4u    /* Rx descriptor start address */
#define RTL8168_REG_MTPS        0xECu    /* max Tx packet size / early Tx */

/* Registers present on RTL8168C and newer (r8169 reference). */
#define RTL8168_REG_CSIDR       0x64u
#define RTL8168_REG_CSIAR       0x68u
#define RTL8168_REG_ERIDR       0x70u
#define RTL8168_REG_ERIAR       0x74u
#define RTL8168_REG_EPHYAR      0x80u
#define RTL8168_REG_OCPDR       0xB0u
#define RTL8168_REG_OCPAR       0xB4u
#define RTL8168_REG_GPHY_OCP    0xB8u
#define RTL8168_REG_DLLPR       0xD0u
#define RTL8168_REG_MCU         0xD3u
#define RTL8168_REG_MISC        0xF0u

/* ---------------------------------------------------------------- *
 * Register bits                                                    *
 * ---------------------------------------------------------------- */

/* ChipCmd (0x37). Datasheet table 3. */
#define RTL8168_CHIPCMD_STOPREQ (1u << 7)   /* r8169 reference */
#define RTL8168_CHIPCMD_RST     (1u << 4)
#define RTL8168_CHIPCMD_RE      (1u << 3)
#define RTL8168_CHIPCMD_TE      (1u << 2)
#define RTL8168_CHIPCMD_RXBUFEMPTY (1u << 0) /* read-only */

/* TxPoll (0x38). Datasheet table 4. */
#define RTL8168_TPPOLL_HPQ      (1u << 7)
#define RTL8168_TPPOLL_NPQ      (1u << 6)
#define RTL8168_TPPOLL_FSWINT   (1u << 0)

/* Interrupt mask/status (0x3c/0x3e). Datasheet tables 5 and 6.
   The status bits are write-one-to-clear. */
#define RTL8168_INT_SERR        (1u << 15)  /* 8169SC only */
#define RTL8168_INT_TIMEOUT     (1u << 14)
#define RTL8168_INT_FEMP        (1u << 9)
#define RTL8168_INT_SWINT       (1u << 8)
#define RTL8168_INT_TDU         (1u << 7)
#define RTL8168_INT_FOVW        (1u << 6)
#define RTL8168_INT_LINKCHG     (1u << 5)
#define RTL8168_INT_RDU         (1u << 4)
#define RTL8168_INT_TER         (1u << 3)
#define RTL8168_INT_TOK         (1u << 2)
#define RTL8168_INT_RER         (1u << 1)
#define RTL8168_INT_ROK         (1u << 0)

/* Interrupts this driver services. */
#define RTL8168_INT_ENABLED                                                   \
    (RTL8168_INT_ROK | RTL8168_INT_RER | RTL8168_INT_TOK | RTL8168_INT_TER |    \
     RTL8168_INT_LINKCHG | RTL8168_INT_RDU | RTL8168_INT_FOVW)

/* TxConfig (0x40). Datasheet table 7. */
#define RTL8168_TCR_IFG_SHIFT   24
#define RTL8168_TCR_IFG_MASK    0x03080000u  /* IFG[1:0] at 25:24, IFG2 at 19 */
#define RTL8168_TCR_DMA_SHIFT   8
#define RTL8168_TCR_DMA_MASK    0x00000700u
#define RTL8168_TCR_XID_MASK    0xFCF00000u  /* HWVERID + version bits */
#define RTL8168_TCR_IFG_DEFAULT 0x03000000u  /* shortest inter-frame gap */
#define RTL8168_TCR_DMA_UNLIMITED 0x00000700u

/* RxConfig (0x44). Datasheet table 8. */
#define RTL8168_RCR_RER8        (1u << 16)
#define RTL8168_RCR_FIFO_SHIFT  13
#define RTL8168_RCR_FIFO_MASK   0x0000E000u
#define RTL8168_RCR_DMA_SHIFT   8
#define RTL8168_RCR_DMA_MASK    0x00000700u
#define RTL8168_RCR_9356SEL     (1u << 6)
#define RTL8168_RCR_AER         (1u << 5)
#define RTL8168_RCR_AR          (1u << 4)
#define RTL8168_RCR_AB          (1u << 3)
#define RTL8168_RCR_AM          (1u << 2)
#define RTL8168_RCR_APM         (1u << 1)
#define RTL8168_RCR_AAP         (1u << 0)

/* RxConfig bits not covered by the register datasheet; values from the
   r8169 reference (rtl_init_rxcfg). Bit 15/14 gate 128-byte interrupt
   behavior, bit 11 disables early Rx. */
#define RTL8168_RXCFG_FIFO_THRESH (7u << 13)
#define RTL8168_RXCFG_DMA_BURST   (7u << 8)
#define RTL8168_RXCFG_128INT_EN   (1u << 15)
#define RTL8168_RXCFG_MULTI_EN    (1u << 14)
#define RTL8168_RXCFG_EARLY_OFF   (1u << 11)
/* Legacy parts program the Rx FIFO threshold; bit 15 doubles as the
   128-byte interrupt enable on newer parts, so the two are mutually
   exclusive by revision. */
#define RTL8168_RXCFG_BASE       (RTL8168_RXCFG_DMA_BURST)
#define RTL8168_RXCFG_LEGACY     (RTL8168_RXCFG_FIFO_THRESH | RTL8168_RXCFG_DMA_BURST)

/* 9346CR (0x50). Datasheet table 9. */
#define RTL8168_9346_MODE_MASK  0xC0u
#define RTL8168_9346_LOCK      0x00u
#define RTL8168_9346_AUTOLOAD  0x40u
#define RTL8168_9346_PROGRAM   0x80u
#define RTL8168_9346_UNLOCK    0xC0u

/* Config1 (0x52). Datasheet table 11. */
#define RTL8168_CONFIG1_LEDS1  (1u << 7)
#define RTL8168_CONFIG1_LEDS0  (1u << 6)
#define RTL8168_CONFIG1_MEMMAP (1u << 3)
#define RTL8168_CONFIG1_IOMAP  (1u << 2)
#define RTL8168_CONFIG1_VPD    (1u << 1)
#define RTL8168_CONFIG1_PMEN   (1u << 0)

/* Config2 (0x53). Datasheet table 12 (plus MSI enable from r8169). */
#define RTL8168_CONFIG2_MSIEN  (1u << 5)
#define RTL8168_CONFIG2_AUX    (1u << 4)

/* Config3 (0x54). Datasheet table 13 (plus r8169 definitions). */
#define RTL8168_CONFIG3_MAGIC  (1u << 5)
#define RTL8168_CONFIG3_LINKUP (1u << 4)
#define RTL8168_CONFIG3_JUMBO0 (1u << 2)
#define RTL8168_CONFIG3_RDY_L23 (1u << 1)
#define RTL8168_CONFIG3_BEACON (1u << 0)

/* Config4 (0x55). */
#define RTL8168_CONFIG4_JUMBO1 (1u << 1)

/* Config5 (0x56). Datasheet table 15. */
#define RTL8168_CONFIG5_BWF    (1u << 6)
#define RTL8168_CONFIG5_MWF    (1u << 5)
#define RTL8168_CONFIG5_UWF    (1u << 4)
#define RTL8168_CONFIG5_SPIEN  (1u << 3)
#define RTL8168_CONFIG5_LANWAKE (1u << 1)
#define RTL8168_CONFIG5_PMESTATUS (1u << 0)

/* PHYAR (0x60). Datasheet table 16. */
#define RTL8168_PHYAR_FLAG     (1u << 31)
#define RTL8168_PHYAR_REG_SHIFT 16
#define RTL8168_PHYAR_REG_MASK 0x001F0000u
#define RTL8168_PHYAR_DATA_MASK 0x0000FFFFu

/* PHYstatus (0x6c). Datasheet table 17. */
#define RTL8168_PHYSTS_TXFLOW  (1u << 6)
#define RTL8168_PHYSTS_RXFLOW  (1u << 5)
#define RTL8168_PHYSTS_1000F   (1u << 4)
#define RTL8168_PHYSTS_100     (1u << 3)
#define RTL8168_PHYSTS_10      (1u << 2)
#define RTL8168_PHYSTS_LINK    (1u << 1)
#define RTL8168_PHYSTS_FULLDUP (1u << 0)
#define RTL8168_PHYSTS_SPEED_MASK                                             \
    (RTL8168_PHYSTS_1000F | RTL8168_PHYSTS_100 | RTL8168_PHYSTS_10)

/* C+ Command (0xe0). Datasheet table 19; word access only. */
#define RTL8168_CPLUS_ANAPLL   (1u << 14)  /* 8169S: enable analog PLL */
#define RTL8168_CPLUS_ENDIAN   (1u << 9)
#define RTL8168_CPLUS_RXVLAN   (1u << 6)
#define RTL8168_CPLUS_RXCHKSUM (1u << 5)
#define RTL8168_CPLUS_DAC      (1u << 4)
#define RTL8168_CPLUS_MULRW    (1u << 3)

/* ERIAR/ERIDR (0x74/0x70) - r8169 reference. */
#define RTL8168_ERIAR_FLAG     (1u << 31)
#define RTL8168_ERIAR_WRITE    (1u << 31)
#define RTL8168_ERIAR_TYPE_SHIFT 16
#define RTL8168_ERIAR_MASK_SHIFT 12
#define RTL8168_ERIAR_MASK_1111 (0xFu << RTL8168_ERIAR_MASK_SHIFT)
#define RTL8168_ERIAR_ADDR_MASK 0x0FFFu
#define RTL8168_ERIAR_EXGMAC    (0x00u << RTL8168_ERIAR_TYPE_SHIFT)

/* GPHY OCP (0xb8) - r8169 reference. */
#define RTL8168_GPHY_OCP_FLAG  (1u << 31)
#define RTL8168_GPHY_OCP_REG_SHIFT 15
#define RTL8168_GPHY_OCP_DATA_MASK 0x0000FFFFu
#define RTL8168_GPHY_OCP_STD_BASE 0xA400u

/* MISC (0xf0) - r8169 reference. */
#define RTL8168_MISC_RXDV_GATED (1u << 19)
#define RTL8168_MISC_TXPLA_RST  (1u << 29)

/* DLLPR (0xd0) - r8169 reference. */
#define RTL8168_DLLPR_PFM_EN   (1u << 6)
#define RTL8168_DLLPR_TX10M_PS (1u << 7)

/* OCPAR (0xb4) - r8169 reference. */
#define RTL8168_OCPAR_FLAG     (1u << 31)

/* RTL8168DP requires MDIO bit 17 of 0xd0 to be toggled around PHY
   accesses (r8169 reference, r8168dp_2_mdio_start/stop). */
#define RTL8168_DP_MDIO_ACCESS (1u << 17)

/* ---------------------------------------------------------------- *
 * PHY (IEEE 802.3 clause 22) registers                             *
 * ---------------------------------------------------------------- */

#define RTL8168_MII_BMCR       0x00
#define RTL8168_MII_BMSR       0x01
#define RTL8168_MII_PHYID1     0x02
#define RTL8168_MII_PHYID2     0x03
#define RTL8168_MII_ANAR       0x04
#define RTL8168_MII_ANLPAR     0x05
#define RTL8168_MII_ANER       0x06
#define RTL8168_MII_GBCR       0x09
#define RTL8168_MII_GBSR       0x0A

#define RTL8168_BMCR_RESET     (1u << 15)
#define RTL8168_BMCR_LOOPBACK  (1u << 14)
#define RTL8168_BMCR_SPEED0    (1u << 13)
#define RTL8168_BMCR_ANENABLE  (1u << 12)
#define RTL8168_BMCR_PDOWN     (1u << 11)
#define RTL8168_BMCR_ISOLATE   (1u << 10)
#define RTL8168_BMCR_ANRESTART (1u << 9)
#define RTL8168_BMCR_FULLDPLX  (1u << 8)
#define RTL8168_BMCR_SPEED1    (1u << 6)

#define RTL8168_BMSR_ANEGCOMPLETE (1u << 5)
#define RTL8168_BMSR_LSTATUS     (1u << 2)

#define RTL8168_ANAR_100FD     (1u << 8)
#define RTL8168_ANAR_100HD     (1u << 7)
#define RTL8168_ANAR_10FD      (1u << 6)
#define RTL8168_ANAR_10HD      (1u << 5)
#define RTL8168_ANAR_PAUSE     (1u << 10)
#define RTL8168_ANAR_ASYM_PAUSE (1u << 11)
#define RTL8168_ANAR_SELECTOR_8023 0x0001u

#define RTL8168_GBCR_1000FD    (1u << 9)
#define RTL8168_GBCR_1000HD    (1u << 8)

/* ---------------------------------------------------------------- *
 * Descriptors (RTL8111B registers datasheet tables 51-58)           *
 * ---------------------------------------------------------------- */

struct rtl8168_desc {
    uint32_t opts1;
    uint32_t opts2;
    uint32_t addr_lo;
    uint32_t addr_hi;
};

/* Descriptor ring geometry: 256-byte aligned start, 16-byte entries,
   up to 1024 entries (section 6.1). */
#define RTL8168_DESC_SIZE      16u
#define RTL8168_RING_ALIGN     256u
#define RTL8168_RING_MAX_DESC  1024u

_Static_assert(sizeof(struct rtl8168_desc) == RTL8168_DESC_SIZE,
               "RTL8168 descriptor must be 16 bytes");

/* Common first-dword bits. */
#define RTL8168_DESC_OWN      0x80000000u  /* owned by NIC */
#define RTL8168_DESC_EOR      0x40000000u  /* end of descriptor ring */
#define RTL8168_DESC_FS       0x20000000u  /* first segment */
#define RTL8168_DESC_LS       0x10000000u  /* last segment */
#define RTL8168_DESC_LEN_MASK 0x0000FFFFu
#define RTL8168_RX_DESC_BUFSZ_MASK 0x00003FFFu
#define RTL8168_RX_DESC_MAX_BUFSZ  0x1FF8u

/* Rx status bits (datasheet table 58). */
#define RTL8168_RXSTAT_MAR   0x08000000u
#define RTL8168_RXSTAT_PAM   0x04000000u
#define RTL8168_RXSTAT_BAR   0x02000000u
#define RTL8168_RXSTAT_RWT   0x00400000u
#define RTL8168_RXSTAT_RES   0x00200000u
#define RTL8168_RXSTAT_RUNT  0x00100000u
#define RTL8168_RXSTAT_CRC   0x00080000u
#define RTL8168_RXSTAT_PID   0x00060000u
#define RTL8168_RXSTAT_IPF   0x00010000u
#define RTL8168_RXSTAT_UDPF  0x00008000u
#define RTL8168_RXSTAT_TCPF  0x00004000u

/* Fatal Rx errors: the frame is dropped, the descriptor re-armed. */
#define RTL8168_RXSTAT_FATAL                                                  \
    (RTL8168_RXSTAT_RES | RTL8168_RXSTAT_RWT | RTL8168_RXSTAT_CRC |           \
     RTL8168_RXSTAT_RUNT)

/* ---------------------------------------------------------------- *
 * Chip identification                                              *
 * ---------------------------------------------------------------- */

/* Hardware families this driver distinguishes. Grouping follows the
   register/quirk differences, not marketing names. */
enum rtl8168_family {
    RTL8168_FAMILY_UNKNOWN = 0,
    RTL8168_FAMILY_8169,   /* RTL8169/8110 PCI family */
    RTL8168_FAMILY_8168B,  /* RTL8111B/8168B */
    RTL8168_FAMILY_8168C,  /* RTL8111C/8168C/CP */
    RTL8168_FAMILY_8168D,  /* RTL8111D/8168D/DP */
    RTL8168_FAMILY_8168E,  /* RTL8111E/8168E/EVL */
    RTL8168_FAMILY_8168F,  /* RTL8111F/8168F/8411 */
    RTL8168_FAMILY_8168G,  /* RTL8111G/8168G/8411b */
    RTL8168_FAMILY_8168H,  /* RTL8111H/8168H/8168M */
};

/* Per-chip quirks. Kept here so board/chip-specific behavior never
   leaks into the data path. */
#define RTL8168_QUIRK_MDIO_8168DP   (1u << 0) /* toggle 0xd0 bit17 around MDIO */
#define RTL8168_QUIRK_PHY_PAGE_RST (1u << 1) /* reset PHY page selector first */
#define RTL8168_QUIRK_PHY_SUSPEND_8168G (1u << 2) /* PHY MCU irq workaround */
#define RTL8168_QUIRK_ANA_PLL      (1u << 3) /* 8169S: enable analog PLL */

struct rtl8168_chip_info {
    uint16_t id_mask;
    uint16_t id_val;
    uint8_t  family;
    uint8_t  quirks;
    uint32_t rx_config_init; /* initial Receive Configuration value */
    const char *name;
};

/* Revision capabilities derived from the family. */
struct rtl8168_family_caps {
    int mdio_ocp;           /* PHY reached through GPHY OCP (0xb8) */
    int rxdv_gate_disable;   /* clear MISC.RXDV_GATED during init */
    int eri_packet_filter;  /* packet filter reset through ERI */
    int dma_64bit;          /* descriptor addresses may exceed 32 bits */
};

/* TxConfig (0x40) carries the chip version in bits [29:20]; the
   reference driver selects bits 29,28,27,26,23,22,21,20 (0xfcf). */
uint32_t rtl8168_xid_from_txconfig(uint32_t txconfig);

/* Return the chip table entry for `txconfig`, or the catch-all entry
   (family UNKNOWN) when the revision is not known. Never NULL. */
const struct rtl8168_chip_info *rtl8168_identify(uint32_t txconfig);

/* Caps for a family; UNKNOWN gets the conservative 8168B set. */
const struct rtl8168_family_caps *rtl8168_family_caps(enum rtl8168_family f);

/* ---------------------------------------------------------------- *
 * Small hardware-independent helpers (unit-tested on the host)     *
 * ---------------------------------------------------------------- */

/* Advance a ring index with wraparound. */
static inline uint32_t rtl8168_ring_next(uint32_t idx, uint32_t count)
{
    return (idx + 1u == count) ? 0u : idx + 1u;
}

/* Number of occupied slots in a producer/consumer ring. */
static inline uint32_t rtl8168_ring_used(uint32_t head, uint32_t tail,
                                         uint32_t count)
{
    return (tail + count - head) % count;
}

/* Tx command dword: ownership, segmentation and frame length. */
static inline uint32_t rtl8168_tx_opts1(uint32_t len, int first, int last,
                                       int eor)
{
    uint32_t v = RTL8168_DESC_OWN | (len & RTL8168_DESC_LEN_MASK);
    if (first)
    {
        v |= RTL8168_DESC_FS;
    }
    if (last)
    {
        v |= RTL8168_DESC_LS;
    }
    if (eor)
    {
        v |= RTL8168_DESC_EOR;
    }
    return v;
}

/* Rx command dword: hand a buffer to the NIC. */
static inline uint32_t rtl8168_rx_opts1(uint32_t buf_size, int eor)
{
    uint32_t v = RTL8168_DESC_OWN | (buf_size & RTL8168_RX_DESC_BUFSZ_MASK);
    if (eor)
    {
        v |= RTL8168_DESC_EOR;
    }
    return v;
}

/* Rx status dword: frame length including the 4-byte FCS. */
static inline uint32_t rtl8168_rx_frame_len(uint32_t opts1)
{
    return opts1 & RTL8168_RX_DESC_BUFSZ_MASK;
}

/* True when the NIC wrote an error summary or a CRC/short/long error. */
static inline int rtl8168_rx_has_error(uint32_t opts1)
{
    return (opts1 & RTL8168_RXSTAT_FATAL) != 0;
}

/* A complete, single-descriptor frame: first and last segment. */
static inline int rtl8168_rx_is_complete(uint32_t opts1)
{
    return (opts1 & (RTL8168_DESC_FS | RTL8168_DESC_LS)) ==
           (RTL8168_DESC_FS | RTL8168_DESC_LS);
}

/* True when the NIC still owns the descriptor. */
static inline int rtl8168_desc_owned(uint32_t opts1)
{
    return (opts1 & RTL8168_DESC_OWN) != 0;
}

/* Ethernet address sanity: unicast, not all-zero, not broadcast. */
int rtl8168_mac_is_valid(const uint8_t mac[6]);

/* A DMA address is usable when it fits the address width the chip has
   been configured for (32-bit unless DAC is enabled). */
int rtl8168_dma_addr_ok(uint64_t addr, int dac_enabled);

#endif
