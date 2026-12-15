#ifndef AXIOME_BC_FORMAT_H
#define AXIOME_BC_FORMAT_H

/* Minimal printf used by the bugcheck paths. Deliberately independent of
 * printk.c (whose lock may be held by the faulting context) and of any
 * kernel libc (none exists). Supports %x %X %u %d %p %s %c %%, optional
 * 'l' modifier(s) and zero/space width padding. Header is freestanding-
 * only so host unit tests can compile bc_format.c directly. */
#include <stdarg.h>

typedef void (*bc_putc_fn)(void *arg, char c);

void bc_vformat(bc_putc_fn putc, void *arg, const char *fmt, va_list ap);
void bc_format(bc_putc_fn putc, void *arg, const char *fmt, ...);

#endif /* AXIOME_BC_FORMAT_H */
