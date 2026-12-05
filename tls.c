#include "tls.h"

/* LDT_zero: base and limit are both zero. */
int LDT_zero(const struct user_desc *info)
{
    return info->base_addr == 0 && info->limit == 0;
}

/* LDT_empty: the canonical "no segment" user_desc. */
int LDT_empty(const struct user_desc *info)
{
    return info->base_addr == 0 && info->limit == 0 &&
           info->contents == 0 && info->read_exec_only == 1 &&
           info->seg_32bit == 0 && info->limit_in_pages == 0 &&
           info->seg_not_present == 1 && info->useable == 0;
}

int tls_desc_okay(const struct user_desc *info)
{
    if (LDT_empty(info) || LDT_zero(info))
        return 1;
    if (!info->seg_32bit)
        return 0;
    if (info->contents > 1)
        return 0;
    if (info->seg_not_present)
        return 0;
    return 1;
}

void fill_ldt(struct desc_struct *desc, const struct user_desc *info)
{
    desc->limit0 = info->limit & 0x0ffff;
    desc->base0 = (info->base_addr & 0x0000ffff);
    desc->base1 = (info->base_addr & 0x00ff0000) >> 16;
    desc->type = ((info->read_exec_only ^ 1) << 1)
               | (info->contents << 2) | 1;
    desc->s = 1;
    desc->dpl = 0x3;
    desc->p = info->seg_not_present ^ 1;
    desc->limit1 = (info->limit & 0xf0000) >> 16;
    desc->avl = info->useable;
    desc->d = info->seg_32bit;
    desc->g = info->limit_in_pages;
    desc->base2 = (info->base_addr & 0xff000000) >> 24;
    desc->l = 0;
}

uint64_t desc_get_base(const struct desc_struct *desc)
{
    return ((uint64_t)desc->base2 << 24)
         | ((uint64_t)desc->base1 << 16)
         | (uint64_t)desc->base0;
}

uint64_t desc_get_limit(const struct desc_struct *desc)
{
    return ((uint64_t)desc->limit1 << 16) | (uint64_t)desc->limit0;
}

int desc_empty(const struct desc_struct *desc)
{
    return desc->limit0 == 0 && desc->base0 == 0 &&
           desc->base1 == 0 && desc->type == 0 &&
           desc->s == 0 && desc->dpl == 0 && desc->p == 0 &&
           desc->limit1 == 0 && desc->avl == 0 &&
           desc->l == 0 && desc->d == 0 && desc->g == 0 &&
           desc->base2 == 0;
}
