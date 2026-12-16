#include "slab.h"
#include "pmm.h"
#include "vmm.h"
#include "printk.h"
#include "spinlock.h"

#define SLAB_MIN_SHIFT 5
#define SLAB_MAX_SHIFT 10
#define SLAB_NUM (SLAB_MAX_SHIFT - SLAB_MIN_SHIFT + 1)

struct slab_header {
    uint32_t magic;
    struct slab_header *next;
    void *free_list;
    int obj_size;
    int free_count;
    int obj_count;
    /* One allocated bit per object (min obj_size 32 -> at most 128
       objects per 4 KiB page). Double-free detection: a second free
       of the same object finds its bit clear and is refused instead
       of linking the object twice (the slab_obj magic below was
       defined but unusable - allocated objects hold user data). */
    uint64_t alloc_bits[2];
};

#define SLAB_MAGIC 0xDEADBEEF
#define BIG_MAGIC  0xB16B1E

struct slab_obj {
    uint32_t magic;
};

struct big_hdr {
    uint64_t magic;
    uint64_t npages;
    uint64_t phys_base;
};

/* IRQ-safe spinlock held across grow (which takes the MMU and PMM
   locks): the consistent order is slab -> mmu -> pmm, and none of
   those layers ever calls back into the slab. IRQ-off sections cannot
   be timer-preempted mid-hold, which the async shootdown design relies
   on (see docs/smp.md). */
static spinlock_t s_slab_lock = SPINLOCK_INIT;

static struct slab_header *slab_caches[SLAB_NUM];
static int slab_sizes[SLAB_NUM];

static int size_to_idx(size_t size)
{
    for (int i = 0; i < SLAB_NUM; i++)
    {
        if (size <= (size_t)slab_sizes[i])
            return i;
    }
    return -1;
}

static void slab_grow(int idx)
{
    uint64_t phys = (uint64_t)pmm_alloc_frame();
    if (!phys)
        return;

    /* Map the page into the kernel high-half. Using the raw physical
       address as a virtual address collides with identity-mapped kernel
       thread stacks (low physical frames), corrupting the slab free list. */
    void *vpage = vmm_mmap_phys(phys, 1, MMU_WRITE);
    if (!vpage)
    {
        pmm_free_frame((void *)(uintptr_t)phys);
        return;
    }

    struct slab_header *hdr = (struct slab_header *)vpage;
    int obj_size = slab_sizes[idx];
    hdr->magic = SLAB_MAGIC;
    int header_bytes = sizeof(struct slab_header);
    int data_start = (header_bytes + obj_size - 1) / obj_size * obj_size;
    int avail = PAGE_SIZE - data_start;
    int count = avail / obj_size;

    hdr->free_list = 0;
    hdr->obj_size = obj_size;
    hdr->free_count = 0;
    hdr->obj_count = count;
    hdr->alloc_bits[0] = 0;
    hdr->alloc_bits[1] = 0;
    hdr->next = slab_caches[idx];

    void *cur = (void *)((uintptr_t)vpage + data_start);
    for (int i = 0; i < count; i++)
    {
        *(void **)cur = hdr->free_list;
        hdr->free_list = cur;
        hdr->free_count++;
        cur = (void *)((uintptr_t)cur + obj_size);
    }

    slab_caches[idx] = hdr;
}

void slab_init(void)
{
    for (int i = 0; i < SLAB_NUM; i++)
    {
        slab_sizes[i] = 1 << (SLAB_MIN_SHIFT + i);
        slab_caches[i] = 0;
        slab_grow(i);
    }
    printk("Slab: initialized %d caches (32..1024 bytes)\n", SLAB_NUM);
}

static void *kmalloc_impl(size_t size)
{
    if (size == 0)
        return 0;

    int idx = size_to_idx(size);
    if (idx < 0)
    {
        /* Large allocation: back it with whole pages. The data
           pointer is rounded up to a 16-byte boundary below, so
           reserve room for that padding too. */
        uintptr_t data_off = (sizeof(struct big_hdr) + 15) & ~(uintptr_t)15;
        if (size > (size_t)UINT64_MAX - data_off - (PAGE_SIZE - 1))
            return 0; /* npages computation would wrap to a tiny alloc */
        uint64_t npages = (data_off + size + PAGE_SIZE - 1) / PAGE_SIZE;
        uint64_t phys = (uint64_t)pmm_alloc_frames(npages);
        if (!phys)
        {
            /* Deferred TLB-quarantined frames may be holding the
               contiguous run this allocation needs; reclaim what is
               acked and retry once (large file buffers such as the
               /bin/init load depend on this). */
            vmm_tlb_reap();
            phys = (uint64_t)pmm_alloc_frames(npages);
            if (!phys)
                return 0;
        }
        void *v = vmm_mmap_phys(phys, npages, MMU_WRITE);
        if (!v)
        {
            pmm_free_frames((void *)(uintptr_t)phys, npages);
            return 0;
        }
        struct big_hdr *h = (struct big_hdr *)v;
        h->magic = BIG_MAGIC;
        h->npages = npages;
        h->phys_base = phys;
        /* Round the data pointer up so kmalloc returns 16-byte aligned
           pointers (struct thread's fpu_area needs FXSAVE's 16-byte
           alignment). */
        uintptr_t data = (uintptr_t)v + sizeof(struct big_hdr);
        data = (data + 15) & ~(uintptr_t)15;
        return (void *)data;
    }

    struct slab_header *hdr = slab_caches[idx];
    if (!hdr || hdr->free_count == 0)
    {
        slab_grow(idx);
        hdr = slab_caches[idx];
        if (!hdr || hdr->free_count == 0)
            return 0;
    }

    void *obj = hdr->free_list;
    hdr->free_list = *(void **)obj;
    hdr->free_count--;

    /* Mark allocated (objects are page-aligned slots from data_start). */
    {
        int header_bytes = sizeof(struct slab_header);
        int data_start = (header_bytes + hdr->obj_size - 1) /
                         hdr->obj_size * hdr->obj_size;
        int idx2 = (int)(((uintptr_t)obj - (uintptr_t)hdr - data_start) /
                         hdr->obj_size);
        if (idx2 >= 0 && idx2 < hdr->obj_count && idx2 < 128)
            hdr->alloc_bits[idx2 >> 6] |= (1ULL << (idx2 & 63));
    }

    return obj;
}

static void kfree_impl(void *ptr)
{
    if (!ptr)
        return;

    uint64_t addr = (uint64_t)(uintptr_t)ptr;
    uint64_t page_base = addr & ~0xFFF;

    struct slab_header *hdr = (struct slab_header *)(uintptr_t)page_base;

    if (hdr->magic == BIG_MAGIC)
    {
        struct big_hdr *h = (struct big_hdr *)page_base;
        uint64_t npages = h->npages;
        uint64_t phys_base = h->phys_base;
        /* Validate before unmapping/freeing an arbitrary phys range
           taken from (possibly user-corrupted) payload words. */
        if (npages == 0 || npages > (1u << 20) ||
            (phys_base & (PAGE_SIZE - 1)) != 0)
        {
            printk("SLAB: corrupt big_hdr magic=%lx npages=%lu phys=%lx, free refused\n",
                   (unsigned long)h->magic, (unsigned long)npages,
                   (unsigned long)phys_base);
            return;
        }
        /* One batched shootdown for the whole range (was one full-CR3
           IPI per page). Frames are quarantined until every CPU acks. */
        vmm_unmap_range(page_base, npages);
        /* Chunked through a stack list: kfree holds s_slab_lock, so any
           allocation here (the old >64-page kmalloc of the phys list)
           re-acquired the same non-recursive spinlock with IRQs off and
           deadlocked deterministically. The deferred-free list copies
           entries into the quarantine synchronously, so batches of 64
           from a stack array are exact (same frames, one contended
           shootdown generation per chunk instead of one total). */
        {
            uint64_t phys_list[64];
            for (uint64_t base = 0; base < npages; base += 64)
            {
                uint64_t n = npages - base < 64 ? npages - base : 64;
                for (uint64_t i = 0; i < n; i++)
                    phys_list[i] = phys_base + (base + i) * PAGE_SIZE;
                vmm_free_frames_deferred_list(0, phys_list, (size_t)n);
            }
        }
        return;
    }

    if (hdr->magic != SLAB_MAGIC)
    {
        printk("SLAB: kfree of foreign/interior pointer %p refused\n", ptr);
        return;
    }
    {
        int header_bytes = sizeof(struct slab_header);
        int data_start = (header_bytes + hdr->obj_size - 1) /
                         hdr->obj_size * hdr->obj_size;
        uintptr_t off = addr - (page_base + (uintptr_t)data_start);
        if (hdr->obj_size <= 0 ||
            (off % (uintptr_t)hdr->obj_size) != 0 ||
            (int)(off / (uintptr_t)hdr->obj_size) >= hdr->obj_count)
        {
            printk("SLAB: kfree of non-object pointer %p refused\n", ptr);
            return;
        }
        int idx = (int)(off / (uintptr_t)hdr->obj_size);
        if (idx >= 128 ||
            !(hdr->alloc_bits[idx >> 6] & (1ULL << (idx & 63))))
        {
            printk("SLAB: double-free of %p refused\n", ptr);
            return;
        }
        hdr->alloc_bits[idx >> 6] &= ~(1ULL << (idx & 63));
    }

    *(void **)ptr = hdr->free_list;
    hdr->free_list = ptr;
    hdr->free_count++;
}

void *kmalloc(size_t size)
{
    unsigned long flags = spin_lock_irq(&s_slab_lock);
    void *r = kmalloc_impl(size);
    spin_unlock_irq(&s_slab_lock, flags);
    return r;
}

void kfree(void *ptr)
{
    unsigned long flags = spin_lock_irq(&s_slab_lock);
    kfree_impl(ptr);
    spin_unlock_irq(&s_slab_lock, flags);
}
