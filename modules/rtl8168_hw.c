/*
 * Realtek RTL8111/RTL8168 hardware identification and small pure helpers.
 *
 * Kept free of kernel dependencies so the same source is compiled into the
 * kernel driver and into the host-side unit test.
 *
 * The chip table mirrors the r8169 reference's rtl_chip_infos[]: the chip
 * version is read from TxConfig bits [29:20] and matched against
 * (mask, value) pairs. Entries are ordered most-specific first.
 */

#include "rtl8168.h"

uint32_t rtl8168_xid_from_txconfig(uint32_t txconfig)
{
    return (txconfig >> 20) & 0xFCFu;
}

static const struct rtl8168_chip_info s_chip_table[] = {
    /* RTL8168H family. */
    { 0x7CF, 0x541, RTL8168_FAMILY_8168H, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN |
          RTL8168_RXCFG_EARLY_OFF,
      "RTL8168h/8111h" },
    { 0x7CF, 0x6C0, RTL8168_FAMILY_8168H, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN |
          RTL8168_RXCFG_EARLY_OFF,
      "RTL8168M" },

    /* RTL8168G family. */
    { 0x7CF, 0x5C8, RTL8168_FAMILY_8168G, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN |
          RTL8168_RXCFG_EARLY_OFF,
      "RTL8411b" },
    { 0x7CF, 0x509, RTL8168_FAMILY_8168G, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN |
          RTL8168_RXCFG_EARLY_OFF,
      "RTL8168gu/8111gu" },
    { 0x7CF, 0x4C0, RTL8168_FAMILY_8168G, RTL8168_QUIRK_PHY_SUSPEND_8168G,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN |
          RTL8168_RXCFG_EARLY_OFF,
      "RTL8168g/8111g" },

    /* RTL8168F family. */
    { 0x7C8, 0x488, RTL8168_FAMILY_8168F, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN,
      "RTL8411" },
    { 0x7CF, 0x481, RTL8168_FAMILY_8168F, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN,
      "RTL8168f/8111f" },
    { 0x7CF, 0x480, RTL8168_FAMILY_8168F, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN,
      "RTL8168f/8111f" },

    /* RTL8168E family. */
    { 0x7C8, 0x2C8, RTL8168_FAMILY_8168E, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN,
      "RTL8168evl/8111evl" },
    { 0x7CF, 0x2C1, RTL8168_FAMILY_8168E, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN, "RTL8168e/8111e" },
    { 0x7C8, 0x2C0, RTL8168_FAMILY_8168E, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN, "RTL8168e/8111e" },

    /* RTL8168D family. */
    { 0x7CF, 0x281, RTL8168_FAMILY_8168D, RTL8168_QUIRK_PHY_PAGE_RST,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN, "RTL8168d/8111d" },
    { 0x7C8, 0x280, RTL8168_FAMILY_8168D, RTL8168_QUIRK_PHY_PAGE_RST,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN, "RTL8168d/8111d" },
    { 0x7CF, 0x28A, RTL8168_FAMILY_8168D, RTL8168_QUIRK_MDIO_8168DP,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN, "RTL8168dp/8111dp" },
    { 0x7CF, 0x28B, RTL8168_FAMILY_8168D, RTL8168_QUIRK_MDIO_8168DP,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN, "RTL8168dp/8111dp" },

    /* RTL8168C family. */
    { 0x7CF, 0x3C9, RTL8168_FAMILY_8168C, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN,
      "RTL8168cp/8111cp" },
    { 0x7CF, 0x3C8, RTL8168_FAMILY_8168C, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN,
      "RTL8168cp/8111cp" },
    { 0x7C8, 0x3C8, RTL8168_FAMILY_8168C, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN,
      "RTL8168cp/8111cp" },
    { 0x7CF, 0x3C0, RTL8168_FAMILY_8168C, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN,
      "RTL8168c/8111c" },
    { 0x7CF, 0x3C2, RTL8168_FAMILY_8168C, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN,
      "RTL8168c/8111c" },
    { 0x7CF, 0x3C3, RTL8168_FAMILY_8168C, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN,
      "RTL8168c/8111c" },
    { 0x7C8, 0x3C0, RTL8168_FAMILY_8168C, 0,
      RTL8168_RXCFG_BASE | RTL8168_RXCFG_128INT_EN | RTL8168_RXCFG_MULTI_EN,
      "RTL8168c/8111c" },

    /* RTL8168B family. */
    { 0x7C8, 0x380, RTL8168_FAMILY_8168B, 0, RTL8168_RXCFG_LEGACY,
      "RTL8168b/8111b" },

    /* RTL8169/8110 PCI family. */
    { 0xFC8, 0x980, RTL8168_FAMILY_8169, 0, RTL8168_RXCFG_LEGACY,
      "RTL8169sc/8110sc" },
    { 0xFC8, 0x180, RTL8168_FAMILY_8169, 0, RTL8168_RXCFG_LEGACY,
      "RTL8169sc/8110sc" },
    { 0xFC8, 0x100, RTL8168_FAMILY_8169, 0, RTL8168_RXCFG_LEGACY,
      "RTL8169sb/8110sb" },
    { 0xFC8, 0x040, RTL8168_FAMILY_8169, RTL8168_QUIRK_ANA_PLL,
      RTL8168_RXCFG_LEGACY, "RTL8110s" },
    { 0xFC8, 0x008, RTL8168_FAMILY_8169, RTL8168_QUIRK_ANA_PLL,
      RTL8168_RXCFG_LEGACY, "RTL8169s" },

    /* Catch-all: never claim support for an unidentified chip. */
    { 0x000, 0x000, RTL8168_FAMILY_UNKNOWN, 0, RTL8168_RXCFG_LEGACY,
      "unknown" },
};

const struct rtl8168_chip_info *rtl8168_identify(uint32_t txconfig)
{
    uint32_t xid = rtl8168_xid_from_txconfig(txconfig);
    const struct rtl8168_chip_info *p = s_chip_table;

    while ((xid & p->id_mask) != p->id_val)
    {
        p++;
    }
    return p;
}

static const struct rtl8168_family_caps s_caps[] = {
    /* UNKNOWN: behave like the oldest PCIe part, never enable G-only paths. */
    [RTL8168_FAMILY_UNKNOWN] = { 0, 0, 0, 1 },
    [RTL8168_FAMILY_8169]    = { 0, 0, 0, 1 },
    [RTL8168_FAMILY_8168B]   = { 0, 0, 0, 0 }, /* 32-bit DMA only */
    [RTL8168_FAMILY_8168C]   = { 0, 0, 0, 1 },
    [RTL8168_FAMILY_8168D]   = { 0, 0, 0, 1 },
    [RTL8168_FAMILY_8168E]   = { 0, 0, 0, 1 },
    [RTL8168_FAMILY_8168F]   = { 0, 0, 0, 1 },
    [RTL8168_FAMILY_8168G]   = { 1, 1, 1, 1 },
    [RTL8168_FAMILY_8168H]   = { 1, 1, 1, 1 },
};

const struct rtl8168_family_caps *rtl8168_family_caps(enum rtl8168_family f)
{
    if (f > RTL8168_FAMILY_8168H)
    {
        f = RTL8168_FAMILY_UNKNOWN;
    }
    return &s_caps[f];
}

int rtl8168_mac_is_valid(const uint8_t mac[6])
{
    if (!mac)
    {
        return 0;
    }
    /* Unicast: the multicast bit must be clear. */
    if (mac[0] & 0x01)
    {
        return 0;
    }
    /* Reject all-zero (no EEPROM/strap) and broadcast. */
    uint8_t all0 = 1, allf = 1;
    for (int i = 0; i < 6; i++)
    {
        if (mac[i] != 0x00)
        {
            all0 = 0;
        }
        if (mac[i] != 0xFF)
        {
            allf = 0;
        }
    }
    return !all0 && !allf;
}

int rtl8168_dma_addr_ok(uint64_t addr, int dac_enabled)
{
    if (addr == 0)
    {
        return 0;
    }
    if (dac_enabled)
    {
        return 1;
    }
    return (addr >> 32) == 0;
}
