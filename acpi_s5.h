#ifndef AXIOME_ACPI_S5_H
#define AXIOME_ACPI_S5_H

#include <stddef.h>
#include <stdint.h>

/* Pure AML scanning for the \_S5_ sleep-state object, plus the PM1_CNT /
   HW-reduced sleep-control bit packing that consumes its result.
   Kept free of hardware access so the byte-level decoding can be unit
   tested on the host (tests/acpi_s5_test.c); kernel/acpi.c feeds it the
   DSDT payload and programs the registers it decoded.

   On almost all modern firmware \_S5_ is a static object, not a method:

       Name (_S5_, Package (SLP_TYPa, SLP_TYPb, ...))

   i.e.  08 5F 53 35 5F 12 <PkgLength> <NumElements> <SLP_TYPa> ...
   so no AML interpreter is needed to recover the two SLP_TYP values:
   the pattern is anchored on NameOp + "_S5_" + PackageOp, which
   distinguishes the definition from the four bytes occurring inside a
   string or other opcodes. Full namespace evaluation (the uACPI/ACPICA
   approach) would also handle \_S5_ built up by methods, which firmware
   does not do for the predefined sleep-state packages. */

#define AML_ZERO_OP          0x00
#define AML_ONE_OP           0x01
#define AML_NAME_OP          0x08
#define AML_BYTE_PREFIX      0x0A
#define AML_WORD_PREFIX      0x0B
#define AML_DWORD_PREFIX     0x0C
#define AML_QWORD_PREFIX     0x0E
#define AML_PACKAGE_OP       0x12
#define AML_ROOT_PREFIX      0x5C   /* '\\' in an absolute NamePath */

/* PM1x_CNT bit layout (ACPI spec, PM1 Control Registers). */
#define ACPI_PM1_CNT_SCI_EN_MASK    (1u << 0)
#define ACPI_PM1_CNT_SLP_TYP_SHIFT  10
#define ACPI_PM1_CNT_SLP_TYP_MASK   (0x7u << ACPI_PM1_CNT_SLP_TYP_SHIFT)
#define ACPI_PM1_CNT_SLP_EN_MASK    (1u << 13)
#define ACPI_SLP_TYP_MAX            0x7

/* HW-reduced SLEEP_CONTROL_REG bit layout (8-bit register). */
#define ACPI_SLP_CNT_SLP_TYP_SHIFT  2
#define ACPI_SLP_CNT_SLP_TYP_MASK   (0x7u << ACPI_SLP_CNT_SLP_TYP_SHIFT)
#define ACPI_SLP_CNT_SLP_EN_MASK    (1u << 5)

/* Decode one AML integer constant at aml[pos]: ZeroOp, OneOp, or a
   Byte/Word/DWord/QWord-prefixed little-endian immediate. Returns 0 and
   stores the value plus the offset just past the encoding, or -1 when
   the opcode is not an integer constant or the encoding is truncated. */
static inline int acpi_aml_decode_integer(const uint8_t *aml, uint32_t len,
                                          uint32_t pos, uint64_t *out,
                                          uint32_t *next_pos)
{
    uint32_t nbytes;
    uint32_t i;
    uint64_t value = 0;

    if (!aml || !out || !next_pos || pos >= len)
        return -1;

    switch (aml[pos])
    {
    case AML_ZERO_OP:
        *out = 0;
        *next_pos = pos + 1;
        return 0;
    case AML_ONE_OP:
        *out = 1;
        *next_pos = pos + 1;
        return 0;
    case AML_BYTE_PREFIX:
        nbytes = 1;
        break;
    case AML_WORD_PREFIX:
        nbytes = 2;
        break;
    case AML_DWORD_PREFIX:
        nbytes = 4;
        break;
    case AML_QWORD_PREFIX:
        nbytes = 8;
        break;
    default:
        return -1;
    }

    if ((uint64_t)pos + 1 + nbytes > len)
        return -1;
    for (i = 0; i < nbytes; i++)
        value |= (uint64_t)aml[pos + 1 + i] << (8 * i);
    *out = value;
    *next_pos = pos + 1 + nbytes;
    return 0;
}

/* Scan an AML byte stream (a DSDT/SSDT payload, i.e. the table bytes
   after the 36-byte SDT header) for a valid \_S5_ definition and decode
   its first two package elements into *slp_typa / *slp_typb.
   Returns 0 when found, -1 when no valid \_S5_ is present.

   A following candidate is tried after every rejected one, so stray
   "_S5_" byte sequences inside strings or other objects do not shadow
   the real definition. SLP_TYPa must fit the 3-bit SLP_TYP field
   (<= ACPI_SLP_TYP_MAX); a candidate whose SLP_TYPa does not is rejected
   as a false positive. SLP_TYPb is returned unvalidated: callers with
   no PM1b register ignore it, callers with one must check it the same
   way before programming PM1b_CNT.

   Package shapes handled, following ACPICA/uACPI get_slp_type:
     - >= 2 elements: elements 0 and 1 are SLP_TYPa / SLP_TYPb;
     - 1 element: the low byte is SLP_TYPa and the next byte of the
       same integer is SLP_TYPb (legacy packed encoding). */
static inline int acpi_aml_find_s5(const uint8_t *aml, uint32_t len,
                                   uint8_t *slp_typa, uint8_t *slp_typb)
{
    uint32_t i;

    if (!aml || !slp_typa || !slp_typb)
        return -1;

    /* Need "_S5_" + PackageOp (5 bytes) starting at i. */
    for (i = 1; i + 5 <= len; i++)
    {
        uint32_t pos;
        uint32_t pkg_len_bytes;
        uint32_t num_pos;
        uint32_t num_elements;
        uint32_t next_pos;
        uint64_t elem0;
        uint64_t elem1 = 0;
        uint8_t typa;
        uint8_t typb;

        if (aml[i] != '_' || aml[i + 1] != 'S' || aml[i + 2] != '5' ||
            aml[i + 3] != '_' || aml[i + 4] != AML_PACKAGE_OP)
            continue;

        /* Anchor: NameOp "_S5_" ..., or NameOp '\' "_S5_" ... for the
           absolute-root spelling (\_S5_). */
        if (aml[i - 1] != AML_NAME_OP &&
            !(i >= 2 && aml[i - 2] == AML_NAME_OP &&
              aml[i - 1] == AML_ROOT_PREFIX))
            continue;

        /* PkgLength: bits 7:6 count the follow bytes, so the encoding
           occupies 1 + (lead >> 6) bytes in total regardless of the
           length value itself. NumElements follows it. */
        pos = i + 5;
        if (pos >= len)
            continue;
        pkg_len_bytes = 1 + (aml[pos] >> 6);
        num_pos = pos + pkg_len_bytes;
        if (num_pos >= len)
            continue;
        num_elements = aml[num_pos];
        if (num_elements == 0)
            continue;

        if (acpi_aml_decode_integer(aml, len, num_pos + 1, &elem0,
                                    &next_pos) != 0)
            continue;

        if (num_elements == 1)
        {
            typa = (uint8_t)(elem0 & 0xFF);
            typb = (uint8_t)((elem0 >> 8) & 0xFF);
        }
        else
        {
            if (acpi_aml_decode_integer(aml, len, next_pos, &elem1,
                                        &next_pos) != 0)
                continue;
            typa = (uint8_t)(elem0 & 0xFF);
            typb = (uint8_t)(elem1 & 0xFF);
            /* Values wider than the low byte cannot be a SLP_TYP;
               mask-or-reject: reject unless the high bits are zero
               for TYPa (checked below via the unmasked value). */
            if ((elem0 >> 8) != 0)
                continue;
        }
        if (typa > ACPI_SLP_TYP_MAX)
            continue;

        *slp_typa = typa;
        *slp_typb = typb;
        return 0;
    }
    return -1;
}

/* PM1x_CNT value that enters S5 with the given SLP_TYP: clear SLP_TYP
   and SLP_EN, set the new SLP_TYP, set SLP_EN, preserve everything else
   (including SCI_EN, which the caller has already enabled). The caller
   writes this back as a single 16-bit access. */
static inline uint16_t acpi_pm1_cnt_s5_value(uint16_t current, uint8_t slp_typ)
{
    uint16_t value = (uint16_t)(current &
                                 ~(ACPI_PM1_CNT_SLP_TYP_MASK |
                                   ACPI_PM1_CNT_SLP_EN_MASK));
    value |= (uint16_t)(((uint16_t)(slp_typ & ACPI_SLP_TYP_MAX) <<
                         ACPI_PM1_CNT_SLP_TYP_SHIFT) |
                        ACPI_PM1_CNT_SLP_EN_MASK);
    return value;
}

/* HW-reduced SLEEP_CONTROL_REG equivalent (8-bit): SLP_TYP at bits 2:4,
   SLP_EN at bit 5, everything else preserved. */
static inline uint8_t acpi_sleep_control_s5_value(uint8_t current,
                                                  uint8_t slp_typ)
{
    uint8_t value = (uint8_t)(current &
                              ~(ACPI_SLP_CNT_SLP_TYP_MASK |
                                ACPI_SLP_CNT_SLP_EN_MASK));
    value |= (uint8_t)(((slp_typ & ACPI_SLP_TYP_MAX) <<
                        ACPI_SLP_CNT_SLP_TYP_SHIFT) |
                       ACPI_SLP_CNT_SLP_EN_MASK);
    return value;
}

#endif /* AXIOME_ACPI_S5_H */
