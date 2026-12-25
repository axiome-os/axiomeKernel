#ifndef AXIOME_UTF8_H
#define AXIOME_UTF8_H

#include <stdint.h>
#include <stddef.h>

/* Result of feeding one byte to the UTF-8 decoder. */
typedef enum {
    UTF8_INCOMPLETE = 0,   /* waiting for continuation byte(s) */
    UTF8_OK = 1,           /* a full codepoint was decoded (read d->codepoint) */
    UTF8_INVALID = 2,      /* malformed sequence (d->codepoint == U+FFFD) */
} utf8_result_t;

/* Incremental UTF-8 decoder. Feed bytes one at a time with utf8_decode();
   a complete codepoint is available in d->codepoint when the result is
   UTF8_OK. The decoder is stateless apart from this struct, so one instance
   per byte stream (e.g. one per console) is sufficient. */
typedef struct {
    uint32_t codepoint;    /* decoded value (U+FFFD on UTF8_INVALID) */
    uint8_t  need;         /* continuation bytes still expected */
    uint8_t  got;          /* continuation bytes collected this sequence */
    uint32_t value;        /* working accumulator */
} utf8_decoder_t;

/* Reset a decoder to the start of a new sequence. */
void utf8_reset(utf8_decoder_t *d);

/* Feed one byte. Returns UTF8_OK / UTF8_INCOMPLETE / UTF8_INVALID.
   On UTF8_INVALID the decoder is reset and ready for the next byte as a
   fresh lead; d->codepoint holds U+FFFD. */
utf8_result_t utf8_decode(utf8_decoder_t *d, uint8_t b);

/* Display width of a codepoint in terminal cells. Phase 1 uses a single
   fixed-width font, so every codepoint (including U+FFFD) is one cell.
   Kept here so userspace (axterm) can share the policy later. */
int utf8_cell_width(uint32_t cp);

/* Number of bytes a lead byte indicates: 1 for ASCII (0x00-0x7F), 2-4 for
   a valid multi-byte lead, 0 for a continuation byte (0x80-0xBF) or an
   invalid lead (0xF5-0xFF). */
int utf8_seq_len(uint8_t lead);

#endif /* AXIOME_UTF8_H */
