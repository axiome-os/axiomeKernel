#include "utf8.h"

/* Replacement character for malformed / unrepresentable input. */
#define U_REPLACEMENT 0xFFFD

void utf8_reset(utf8_decoder_t *d)
{
    d->codepoint = 0;
    d->need = 0;
    d->got = 0;
    d->value = 0;
}

utf8_result_t utf8_decode(utf8_decoder_t *d, uint8_t b)
{
    if (d->need == 0)
    {
        /* Start of a new sequence: classify the lead byte. */
        if (b < 0x80)
        {
            /* ASCII (0x00-0x7F), a complete codepoint on its own. */
            d->codepoint = b;
            return UTF8_OK;
        }
        if (b >= 0xC2 && b <= 0xDF)
        {
            d->need = 1;
            d->value = b & 0x1F;
        }
        else if (b >= 0xE0 && b <= 0xEF)
        {
            d->need = 2;
            d->value = b & 0x0F;
        }
        else if (b >= 0xF0 && b <= 0xF4)
        {
            d->need = 3;
            d->value = b & 0x07;
        }
        else
        {
            /* 0x80-0xBF stray continuation or 0xF5-0xFF invalid lead. */
            d->codepoint = U_REPLACEMENT;
            return UTF8_INVALID;
        }
        return UTF8_INCOMPLETE;
    }

    /* Inside a multi-byte sequence: the byte must be a continuation
       (0x80-0xBF). Anything else aborts the current sequence. */
    if (b < 0x80 || b > 0xBF)
    {
        d->need = 0;
        d->codepoint = U_REPLACEMENT;
        return UTF8_INVALID;
    }

    d->value = (d->value << 6) | (uint32_t)(b & 0x3F);
    d->got++;
    if (d->got < d->need)
        return UTF8_INCOMPLETE;

    /* Sequence complete: assemble and reject overlong / out-of-range /
       surrogate encodings. The value-range checks also enforce the
       lead-byte-specific constraints (e.g. 0xE0 second byte >= 0xA0,
       0xF4 third byte <= 0x8F). */
    uint32_t cp = d->value;
    if (d->need == 1 && cp < 0x80)
        cp = U_REPLACEMENT;           /* overlong 2-byte */
    else if (d->need == 2 && cp < 0x800)
        cp = U_REPLACEMENT;           /* overlong 3-byte */
    else if (d->need == 3 && cp < 0x10000)
        cp = U_REPLACEMENT;           /* overlong 4-byte */
    if (cp > 0x10FFFF)
        cp = U_REPLACEMENT;
    if ((cp & 0xFFFF) >= 0xD800 && (cp & 0xFFFF) <= 0xDFFF)
        cp = U_REPLACEMENT;           /* UTF-16 surrogate */

    d->need = 0;
    d->got = 0;
    d->value = 0;
    d->codepoint = cp;
    return UTF8_OK;
}

int utf8_cell_width(uint32_t cp)
{
    (void)cp;
    /* Phase 1: fixed-width 8x16 font, one cell per codepoint. */
    return 1;
}

int utf8_seq_len(uint8_t lead)
{
    if (lead < 0x80)
        return 1;
    if (lead >= 0xC2 && lead <= 0xDF)
        return 2;
    if (lead >= 0xE0 && lead <= 0xEF)
        return 3;
    if (lead >= 0xF0 && lead <= 0xF4)
        return 4;
    return 0; /* continuation byte (0x80-0xBF) or invalid lead (0xF5-0xFF) */
}
