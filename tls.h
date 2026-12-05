#ifndef AXIOME_TLS_H
#define AXIOME_TLS_H

#include <stdint.h>

/*
 * set_thread_area support (x86-64 Linux ABI). A user_desc is 16 bytes;
 * the kernel converts it to an 8-byte desc_struct and stores it in the
 * current thread's tls_array (see struct thread in sched.h).
 */

/* struct user_desc, as used by set_thread_area (from <asm/ldt.h>). */
struct user_desc {
    uint32_t entry_number;
    uint32_t base_addr;
    uint32_t limit;
    uint32_t seg_32bit:1;
    uint32_t contents:2;
    uint32_t read_exec_only:1;
    uint32_t limit_in_pages:1;
    uint32_t seg_not_present:1;
    uint32_t useable:1;
    uint32_t lm:1;
};

#define TLS_DESC_SIZE 16

_Static_assert(sizeof(struct user_desc) == TLS_DESC_SIZE,
               "user_desc must stay 16 bytes");

/* GDT slot range reserved for TLS descriptors (x86-64 Linux layout). */
#define GDT_ENTRY_TLS_MIN 12
#define GDT_ENTRY_TLS_MAX 14
#define GDT_ENTRY_TLS_ENTRIES (GDT_ENTRY_TLS_MAX - GDT_ENTRY_TLS_MIN + 1)

/* struct desc_struct, packed (from <asm/desc_defs.h>). */
struct desc_struct {
    uint16_t limit0;
    uint16_t base0;
    uint16_t base1:8;
    uint16_t type:4;
    uint16_t s:1;
    uint16_t dpl:2;
    uint16_t p:1;
    uint16_t limit1:4;
    uint16_t avl:1;
    uint16_t l:1;
    uint16_t d:1;
    uint16_t g:1;
    uint16_t base2:8;
} __attribute__((packed));

_Static_assert(sizeof(struct desc_struct) == 8,
               "desc_struct must stay 8 bytes");

/* LDT_empty: the canonical "no segment" user_desc. */
int LDT_empty(const struct user_desc *info);
/* LDT_zero: base and limit are both zero. */
int LDT_zero(const struct user_desc *info);
/* Validate a user_desc for the TLS array (Linux tls_desc_okay). */
int tls_desc_okay(const struct user_desc *info);
/* Encode a user_desc as a desc_struct. */
void fill_ldt(struct desc_struct *desc, const struct user_desc *info);
/* Base (virtual address) of a desc_struct. */
uint64_t desc_get_base(const struct desc_struct *desc);
/* Limit of a desc_struct. */
uint64_t desc_get_limit(const struct desc_struct *desc);
/* True if the desc_struct is all zeros. */
int desc_empty(const struct desc_struct *desc);

#endif
