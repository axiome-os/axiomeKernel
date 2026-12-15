#ifndef AXIOME_KALLSYMS_H
#define AXIOME_KALLSYMS_H

#include <stdint.h>
#include <stddef.h>

/* Kernel symbol table for bugcheck/warn stack traces, generated at build
 * time (tools/mkallsyms.py) from pass-1 link's text symbols and linked
 * into .kallsyms sorted by address. Freestanding-only so host tests can
 * exercise the search over a fake table. */

struct ksym_entry {
    uint64_t    addr;
    const char *name;
};

/* Largest entry with addr <= pc, or NULL. *offset_out (if non-NULL)
 * receives pc - entry->addr. Entries must be sorted ascending. */
static inline const struct ksym_entry *ksym_find(const struct ksym_entry *tab,
                                                 size_t count, uint64_t pc,
                                                 uint64_t *offset_out)
{
    if (!tab || count == 0 || pc < tab[0].addr)
        return NULL;
    size_t lo = 0, hi = count;
    while (lo < hi) {
        size_t mid = lo + (hi - lo) / 2;
        if (tab[mid].addr <= pc)
            lo = mid + 1;
        else
            hi = mid;
    }
    const struct ksym_entry *e = &tab[lo - 1];
    if (offset_out)
        *offset_out = pc - e->addr;
    return e;
}

#endif /* AXIOME_KALLSYMS_H */
