#include "pmm.h"
#include "mmap.h"
#include "printk.h"
#include <stdbool.h>
#include "spinlock.h"

#define KERNEL_VIRT_BASE 0xFFFFFFFF80000000ULL
#define PAGE_SHIFT 12

extern uint8_t _bss_end[];

extern uint64_t mmap_max_addr;

/* IRQ-safe spinlock: disabling local IRQs across allocator sections
   stops the timer from preempting a holder mid-section (see the
   locking analysis in docs/smp.md). Interrupt handlers never allocate
   frames (existing discipline). */
static spinlock_t s_pmm_lock = SPINLOCK_INIT;

/* OOM wakeup for the watchdog killer (see pmm_oom_pending). */
static volatile int s_oom_pending;

static uint8_t *bitmap;
static uint8_t *poison_bitmap; /* bad frames (MCE offlining), parallel to bitmap */
static uint64_t total_frames;
static uint64_t free_frames;
static uint64_t next_hint;

static inline void bm_set(uint64_t frame)
{
    bitmap[frame >> 3] |= (1 << (frame & 7));
}

static inline void bm_clear(uint64_t frame)
{
    bitmap[frame >> 3] &= ~(1 << (frame & 7));
}

static inline int bm_test(uint64_t frame)
{
    return (bitmap[frame >> 3] >> (frame & 7)) & 1;
}

static inline int poison_test(uint64_t frame)
{
    return poison_bitmap &&
           ((poison_bitmap[frame >> 3] >> (frame & 7)) & 1);
}

static inline void poison_set(uint64_t frame)
{
    if (poison_bitmap)
        poison_bitmap[frame >> 3] |= (1 << (frame & 7));
}

static void mark_used(uint64_t base, uint64_t length)
{
    uint64_t start = (base + PAGE_SIZE - 1) >> PAGE_SHIFT;
    uint64_t end = (base + length) >> PAGE_SHIFT;
    for (uint64_t i = start; i < end; i++)
    {
        if (!bm_test(i))
        {
            bm_set(i);
            free_frames--;
        }
    }
}

static void mark_free(uint64_t base, uint64_t length)
{
    uint64_t start = (base + PAGE_SIZE - 1) >> PAGE_SHIFT;
    uint64_t end = (base + length) >> PAGE_SHIFT;
    for (uint64_t i = start; i < end; i++)
    {
        if (bm_test(i))
        {
            bm_clear(i);
            free_frames++;
        }
    }
}

void pmm_init(void)
{
    total_frames = (mmap_max_addr + PAGE_SIZE - 1) >> PAGE_SHIFT;

    uintptr_t bitmap_phys = (uintptr_t)_bss_end - KERNEL_VIRT_BASE;
    bitmap_phys = (bitmap_phys + PAGE_SIZE - 1) & ~(uintptr_t)(PAGE_SIZE - 1);
    bitmap = (uint8_t *)(bitmap_phys + KERNEL_VIRT_BASE);

    uint64_t bitmap_bytes = (total_frames + 7) >> 3;
    uint64_t poison_bytes = bitmap_bytes;
    poison_bitmap = bitmap + bitmap_bytes;
    printk("PMM: max=0x%lx frames=%lu bitmap=%p (%lu bytes)\n",
           mmap_max_addr, total_frames, bitmap, bitmap_bytes);

    for (uint64_t i = 0; i < bitmap_bytes; i++)
        bitmap[i] = 0xFF;
    for (uint64_t i = 0; i < poison_bytes; i++)
        poison_bitmap[i] = 0;
    free_frames = 0;

    for (int i = 0; i < kernel_mmap.count; i++)
    {
        if (kernel_mmap.entries[i].type == 1)
            mark_free(kernel_mmap.entries[i].base, kernel_mmap.entries[i].length);
    }

    uintptr_t kernel_start = 0x200000;
    uintptr_t kernel_end = bitmap_phys + bitmap_bytes + poison_bytes;
    mark_used(kernel_start, kernel_end - kernel_start);

    bm_set(0);
    free_frames--;
    // Reserve low 1M (BIOS IVT/BDA + first 1M hole) for DMA safety - virtio
    // vring at 0x2000/0xb000 aliases xHCI DCBAA and causes hang at
    // setup_scanout / xHCI port init. Keep it permanently used.
    mark_used(0x0, 0x100000);

    for (uint64_t a = 0x800000; a < mmap_max_addr; a += 0x200000)
    {
        if (addr_in_reserved_region(a))
            mark_used(a, 0x200000);
    }

    next_hint = 0;
    printk("PMM: %lu free frames (%lu KB)\n", free_frames, free_frames << (PAGE_SHIFT - 10));
}

static void *pmm_alloc_frame_impl(void)
{
    uint64_t search_start = next_hint;
    for (uint64_t i = 0; i < total_frames; i++)
    {
        uint64_t idx = (search_start + i) % total_frames;
        if (!bm_test(idx))
        {
            bm_set(idx);
            free_frames--;
            next_hint = idx + 1;
            return (void *)(idx << PAGE_SHIFT);
        }
    }
    return 0;
}

static void *pmm_alloc_frames_impl(uint64_t count)
{
    if (count == 0)
        return 0;

    for (uint64_t start = 0; start + count <= total_frames; )
    {
        while (start < total_frames && bm_test(start))
            start++;
        if (start + count > total_frames)
            break;

        uint64_t free_run = 0;
        for (uint64_t j = start; j < total_frames && free_run < count; j++)
        {
            if (!bm_test(j))
                free_run++;
            else
                break;
        }

        if (free_run >= count)
        {
            for (uint64_t j = 0; j < count; j++)
                bm_set(start + j);
            free_frames -= count;
            return (void *)(start << PAGE_SHIFT);
        }

        start += free_run + 1;
    }
    return 0;
}

static void *pmm_alloc_frames_below_impl(uint64_t count, uint64_t max_phys)
{
    if (count == 0 || max_phys == 0)
        return 0;
    uint64_t max_frame = max_phys >> PAGE_SHIFT;
    if (max_frame == 0)
        return 0;
    if (max_frame > total_frames)
        max_frame = total_frames;
    if (count > max_frame)
        return 0;
    for (uint64_t start = 0; start + count <= max_frame; )
    {
        while (start < max_frame && bm_test(start))
            start++;
        if (start + count > max_frame)
            break;
        uint64_t free_run = 0;
        for (uint64_t j = start; j < max_frame && free_run < count; j++)
        {
            if (!bm_test(j))
                free_run++;
            else
                break;
        }
        if (free_run >= count)
        {
            for (uint64_t j = 0; j < count; j++)
                bm_set(start + j);
            free_frames -= count;
            return (void *)(start << PAGE_SHIFT);
        }
        start += free_run + 1;
    }
    return 0;
}

static void *pmm_alloc_frames_dma32_impl(uint64_t count)
{
    return pmm_alloc_frames_below_impl(count, 0x100000000ULL);
}

static void *pmm_alloc_frames_high_impl(uint64_t count, uint64_t max_phys)
{
    if (count == 0 || max_phys == 0)
        return 0;
    uint64_t max_frame = max_phys >> PAGE_SHIFT;
    if (max_frame == 0)
        return 0;
    if (max_frame > total_frames)
        max_frame = total_frames;
    if (count > max_frame)
        return 0;
    // Search from high to low to avoid low fragmentation alias with xHCI
    // Like Linux top-down: prefer high <4G for device DMA.
    for (uint64_t start = max_frame - count; ; start--) {
        bool ok = true;
        for (uint64_t j = 0; j < count; j++) {
            if (bm_test(start + j)) { ok = false; break; }
        }
        if (ok) {
            for (uint64_t j = 0; j < count; j++)
                bm_set(start + j);
            free_frames -= count;
            return (void *)(start << PAGE_SHIFT);
        }
        if (start == 0)
            break;
    }
    // Fallback to low scan
    return pmm_alloc_frames_below_impl(count, max_phys);
}

static void pmm_free_frame_impl(void *addr)
{
    uint64_t frame = (uint64_t)addr >> PAGE_SHIFT;
    /* Poisoned frames stay marked used forever: freeing one must not
     * make bad RAM allocatable again (MCE offlining). */
    if (frame < total_frames && bm_test(frame) && !poison_test(frame))
    {
        bm_clear(frame);
        free_frames++;
    }
}

static void pmm_free_frames_impl(void *addr, uint64_t count)
{
    uint64_t start = (uint64_t)addr >> PAGE_SHIFT;
    for (uint64_t i = 0; i < count; i++)
    {
        uint64_t f = start + i;
        if (f < total_frames && bm_test(f) && !poison_test(f))
        {
            bm_clear(f);
            free_frames++;
        }
    }
}

static uint64_t pmm_free_count_impl(void)
{
    return free_frames;
}

uint64_t pmm_total_frames(void)
{
    return total_frames;
}

/* ---- SMP-safe public wrappers (see s_pmm_lock note above) ---- */

void *pmm_alloc_frame(void)
{
    unsigned long pmm_flags = spin_lock_irq(&s_pmm_lock);
    void *r = pmm_alloc_frame_impl();
    spin_unlock_irq(&s_pmm_lock, pmm_flags);
    if (!r)
        s_oom_pending = 1;
    return r;
}

void *pmm_alloc_frames(uint64_t count)
{
    unsigned long pmm_flags = spin_lock_irq(&s_pmm_lock);
    void *r = pmm_alloc_frames_impl(count);
    spin_unlock_irq(&s_pmm_lock, pmm_flags);
    if (!r && count)
        s_oom_pending = 1;
    return r;
}

void *pmm_alloc_frames_below(uint64_t count, uint64_t max_phys)
{
    unsigned long pmm_flags = spin_lock_irq(&s_pmm_lock);
    void *r = pmm_alloc_frames_below_impl(count, max_phys);
    spin_unlock_irq(&s_pmm_lock, pmm_flags);
    if (!r && count)
        s_oom_pending = 1;
    return r;
}

void *pmm_alloc_frames_dma32(uint64_t count)
{
    unsigned long pmm_flags = spin_lock_irq(&s_pmm_lock);
    void *r = pmm_alloc_frames_dma32_impl(count);
    spin_unlock_irq(&s_pmm_lock, pmm_flags);
    if (!r && count)
        s_oom_pending = 1;
    return r;
}

void *pmm_alloc_frames_high(uint64_t count, uint64_t max_phys)
{
    unsigned long pmm_flags = spin_lock_irq(&s_pmm_lock);
    void *r = pmm_alloc_frames_high_impl(count, max_phys);
    spin_unlock_irq(&s_pmm_lock, pmm_flags);
    if (!r && count)
        s_oom_pending = 1;
    return r;
}

void pmm_free_frame(void *addr)
{
    unsigned long pmm_flags = spin_lock_irq(&s_pmm_lock);
    pmm_free_frame_impl(addr);
    spin_unlock_irq(&s_pmm_lock, pmm_flags);
}

void pmm_free_frames(void *addr, uint64_t count)
{
    unsigned long pmm_flags = spin_lock_irq(&s_pmm_lock);
    pmm_free_frames_impl(addr, count);
    spin_unlock_irq(&s_pmm_lock, pmm_flags);
}

uint64_t pmm_free_count(void)
{
    unsigned long pmm_flags = spin_lock_irq(&s_pmm_lock);
    uint64_t r = pmm_free_count_impl();
    spin_unlock_irq(&s_pmm_lock, pmm_flags);
    return r;
}

/* OOM wakeup for the watchdog killer thread. Set locklessly from the
 * allocation wrappers above (successful allocations don't touch it, so
 * the common path stays one predictable branch). */
int pmm_oom_pending(void)
{
    return s_oom_pending;
}

int pmm_mark_bad_frame(uint64_t phys)
{
    uint64_t frame = phys >> PAGE_SHIFT;
    if ((phys & (PAGE_SIZE - 1)) != 0 || frame >= total_frames)
        return -1;
    unsigned long pmm_flags = spin_lock_irq(&s_pmm_lock);
    int was_free = !bm_test(frame);
    poison_set(frame);
    if (was_free) {
        bm_set(frame);
        free_frames--;
    }
    spin_unlock_irq(&s_pmm_lock, pmm_flags);
    return was_free;
}

int pmm_mark_bad_frame_atomic(uint64_t phys)
{
    uint64_t frame = phys >> PAGE_SHIFT;
    if ((phys & (PAGE_SIZE - 1)) != 0 || frame >= total_frames ||
        !poison_bitmap)
        return -1;
    uint8_t bit = (uint8_t)(1u << (frame & 7));
    uint8_t *pbyte = &poison_bitmap[frame >> 3];
    uint8_t old_poison = __atomic_fetch_or(pbyte, bit, __ATOMIC_ACQ_REL);
    uint8_t *bbyte = &bitmap[frame >> 3];
    uint8_t old_used = __atomic_fetch_or(bbyte, bit, __ATOMIC_ACQ_REL);
    int was_free = !(old_used & bit);
    if (was_free)
        __atomic_sub_fetch(&free_frames, 1, __ATOMIC_ACQ_REL);
    (void)old_poison;
    return was_free;
}

int pmm_frame_is_bad(uint64_t phys)
{
    uint64_t frame = phys >> PAGE_SHIFT;
    return frame < total_frames && poison_test(frame);
}

int pmm_frame_is_free(uint64_t phys)
{
    uint64_t frame = phys >> PAGE_SHIFT;
    if (frame >= total_frames)
        return 0;
    unsigned long pmm_flags = spin_lock_irq(&s_pmm_lock);
    int r = !bm_test(frame);
    spin_unlock_irq(&s_pmm_lock, pmm_flags);
    return r;
}

void pmm_oom_clear(void)
{
    s_oom_pending = 0;
}
