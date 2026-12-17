/* x86_64 MMU: 4-level paging (PML4/PDP/PD/PT). Implements the portable
   arch_mmu.h interface. The root table is identity-mapped, so physical
   addresses of page tables double as kernel virtual addresses. */

#include <stddef.h>

#include "arch_mmu.h"
#include "mmu.h"
#include "pmm.h"
#include "mmap.h"
#include "printk.h"
#include "smp.h"
#include "spinlock.h"
#include "cpu.h"

extern uint64_t mmap_max_addr;
extern uint64_t pd_table[];
extern uint64_t pd_table1[];
extern uint64_t pd_table2[];
extern uint64_t pd_table3[];
extern uint64_t pdp_table[];
extern void *acpi_rsdp_addr;

struct mmu_root {
    uint64_t entry[512];
};

static struct mmu_root *kernel_root;

static inline uint64_t read_cr3(void)
{
    uint64_t val;
    __asm__ volatile("mov %%cr3, %0" : "=r"(val));
    return val;
}

static inline void write_cr3(uint64_t val)
{
    __asm__ volatile("mov %0, %%cr3" : : "r"(val) : "memory");
}

static inline void flush_tlb(void)
{
    __asm__ volatile("mov %%cr3, %%rax; mov %%rax, %%cr3" : : : "rax", "memory");
}

static inline void __attribute__((unused)) invlpg(uint64_t addr)
{
    __asm__ volatile("invlpg (%0)" : : "r"(addr) : "memory");
}

static inline uint64_t pat_rdmsr(uint32_t msr)
{
    uint32_t lo, hi;
    __asm__ volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(msr));
    return ((uint64_t)hi << 32) | lo;
}

static inline void pat_wrmsr(uint32_t msr, uint64_t value)
{
    uint32_t lo = (uint32_t)value;
    uint32_t hi = (uint32_t)(value >> 32);
    __asm__ volatile("wrmsr" : : "a"(lo), "d"(hi), "c"(msr) : "memory");
}

static inline void pat_cpuid(uint32_t leaf, uint32_t *eax, uint32_t *ebx,
                             uint32_t *ecx, uint32_t *edx)
{
    __asm__ volatile("cpuid"
                     : "=a"(*eax), "=b"(*ebx), "=c"(*ecx), "=d"(*edx)
                     : "a"(leaf));
}

/* PAT slot currently used for Write-Combining. Defaults to PA4 (binary 100:
   PAT=1, PCD=0, PWT=0), the conventional UEFI WC slot. pat_init() verifies
   IA32_PAT and relocates this if firmware placed WC elsewhere. */
static int pat_wc_index = PAT_WC_INDEX;
static int pat_initialized = 0;
static int pat_available = 0;
/* IA32_PAT is a per-CPU MSR: once the BSP has settled the value, every
   other CPU programs the same cached value from mmu_pat_init(). */
static uint64_t s_pat_cached;
static int s_pat_cached_valid;

int mmu_pat_wc_index(void)
{
    return pat_wc_index;
}

int mmu_pat_has_wc(void)
{
    return pat_available;
}

/* Step 1 of WC enablement: make sure IA32_PAT (0x277) has a 01h (WC) entry.
   UEFI firmware normally already programs PA4=WC; if no slot holds WC we
   program PA4 ourselves, preserving the other seven slots. Idempotent so it
   can run both before the early GOP mapping (which happens in axboot_parse,
   ahead of vmm_init) and again from mmu_arch_init(). */
void mmu_pat_init(void)
{
    if (s_pat_cached_valid)
    {
        pat_wrmsr(IA32_PAT_MSR, s_pat_cached);
        return;
    }
    if (pat_initialized)
        return;
    pat_initialized = 1;

    uint32_t eax, ebx, ecx, edx;
    pat_cpuid(1, &eax, &ebx, &ecx, &edx);
    if (!(edx & (1u << 16)))
    {
        klog("PAT: CPUID reports no PAT support, WC unavailable\n");
        return;
    }

    uint64_t pat = pat_rdmsr(IA32_PAT_MSR);
    klog("PAT: initial=0x%lx\n", (unsigned long)pat);

    for (int i = 0; i < 8; i++)
    {
        uint8_t t = (pat >> (i * 8)) & 0xFF;
        if (t == PAT_WC)
        {
            pat_wc_index = i;
            pat_available = 1;
            s_pat_cached = pat;
            s_pat_cached_valid = 1;
            klog("PAT: WC already at PA%d\n", i);
            return;
        }
    }

    /* No WC slot: install WC at PA4, keep PA0..PA3,PA5..PA7 as-is. */
    pat &= ~(0xFFULL << (PAT_WC_INDEX * 8));
    pat |= ((uint64_t)PAT_WC << (PAT_WC_INDEX * 8));
    __asm__ volatile("wbinvd" ::: "memory");
    pat_wrmsr(IA32_PAT_MSR, pat);
    flush_tlb();
    pat_wc_index = PAT_WC_INDEX;
    pat_available = 1;
    s_pat_cached = pat_rdmsr(IA32_PAT_MSR);
    s_pat_cached_valid = 1;
    klog("PAT: programmed WC at PA%d pat=0x%lx\n",
           PAT_WC_INDEX, (unsigned long)pat_rdmsr(IA32_PAT_MSR));
}


/* ---- SMP page-table synchronization ----
   One IRQ-safe spinlock serializes every page-table walk/mutation (the
   walk allocates intermediate tables, which two CPUs must never race).
   IRQ-off sections cannot be timer-preempted mid-hold - a plain lock
   here deadlocked in practice when the timer switched out a kernel
   thread holding it while a syscall thread spun IF-off. Shootdowns
   are asynchronous, so holders never wait on remote CPUs while holding
   it. Lock order here is mmu -> pmm (inside the walk allocator); the
   slab sits above: slab -> mmu -> pmm. See docs/smp.md.
   Frames whose mappings were removed go to a quarantine pool stamped
   with the shootdown generation; they return to the PMM only once
   every online CPU has acknowledged that generation, so no CPU can
   reach a reused frame through a stale TLB entry. */
static spinlock_t s_mmu_lock = SPINLOCK_INIT;

/* FIFO ring: generations are issued monotonically under the lock, so
   entries are queued in gen order and reaping only ever pops from the
   head while acked - O(reaped) amortized instead of an O(8192) scan on
   every MMU op (that scan made elf_load's per-page maps quadratic). */
#define TLB_QUARANTINE_SIZE 8192
struct tlb_quarantine_entry {
    uint64_t frame;
    uint64_t gen;
    uint64_t ack_mask;  /* CPUs that must ack gen before reuse */
};
static struct tlb_quarantine_entry s_quarantine[TLB_QUARANTINE_SIZE];
static uint32_t s_q_head, s_q_tail, s_q_count;

static int quarantine_entry_acked(const struct tlb_quarantine_entry *e)
{
    uint64_t mask = e->ack_mask;
    for (uint32_t i = 0; i < AX_MAX_CPUS; i++)
    {
        if ((mask & (1ULL << i)) && smp_tlb_seen(i) < e->gen)
            return 0;
    }
    return 1;
}

static void quarantine_reap_locked(void)
{
    while (s_q_count > 0 && quarantine_entry_acked(&s_quarantine[s_q_head]))
    {
        pmm_free_frame((void *)(uintptr_t)s_quarantine[s_q_head].frame);
        s_q_head = (s_q_head + 1) % TLB_QUARANTINE_SIZE;
        s_q_count--;
    }
}

static void quarantine_add_locked(uint64_t frame, uint64_t gen, uint64_t ack_mask)
{
    if (s_q_count >= TLB_QUARANTINE_SIZE)
    {
        quarantine_reap_locked();
        if (s_q_count >= TLB_QUARANTINE_SIZE)
            return; /* pool full: leak the frame rather than reuse it
                       under a stale TLB. Bounded by shootdown backlog. */
    }
    s_quarantine[s_q_tail].frame = frame;
    s_quarantine[s_q_tail].gen = gen;
    s_quarantine[s_q_tail].ack_mask = ack_mask;
    s_q_tail = (s_q_tail + 1) % TLB_QUARANTINE_SIZE;
    s_q_count++;
}

static void tlb_invalidate_local(uint64_t virt)
{
    invlpg(virt);
}

static uint64_t to_x86_flags(uint32_t flags)
{
    uint64_t x = X86_PTE_PRESENT;
    if (flags & MMU_WRITE)    x |= X86_PTE_WRITE;
    if (flags & MMU_USER)     x |= X86_PTE_USER;
    if (flags & MMU_HUGE)     x |= X86_PTE_HUGE;
    if (flags & MMU_GLOBAL)   x |= X86_PTE_GLOBAL;
    /* Step 2 of WC enablement: PAT index 4 (100b) selects WC.
       4 KiB PTE: PAT=bit7, PCD=0, PWT=0.
       2 MiB PDE: PAT=bit12 (+PS bit7 from MMU_HUGE), PCD=0, PWT=0.
       MMU_UNCACHED (PWT|PCD, PAT=0 -> index 3 = UC) may combine with WC;
       that yields index 7, which firmware leaves as UC -- a safe fallback
       for contradictory requests. Without PAT support WC degrades to UC. */
    if (flags & MMU_WC)
    {
        if (pat_available || !pat_initialized)
        {
            if (flags & MMU_HUGE)
                x |= X86_PTE_PAT_LARGE;
            else
                x |= X86_PTE_PAT;
        }
        else
        {
            x |= X86_PTE_PWT | X86_PTE_PCD;
        }
    }
    if (flags & MMU_UNCACHED) x |= X86_PTE_PWT | X86_PTE_PCD;
    if (flags & MMU_NX)       x |= X86_PTE_NX;
    if (flags & MMU_SHARED)   x |= X86_PTE_SHARED;
    return x;
}

static int split_huge(struct mmu_root *root, uint64_t *entry, uint64_t virt)
{
    uint64_t old = *entry;
    if (!(old & X86_PTE_PRESENT))
        return -1;
    if (!(old & X86_PTE_HUGE))
        return 0;

    uint64_t page = (uint64_t)pmm_alloc_frame();
    if (!page)
        return -1;

    uint64_t *pt = (uint64_t *)(uintptr_t)page;
    uint64_t phys = old & X86_PTE_ADDR_MASK;
    /* Preserve PWT/PCD (bits 3-4) and translate a large-page WC request
       (PAT_LARGE, bit 12) into the small-page PAT encoding (bit 7).
       Bit 7 of the old entry is PS, not PAT, so clear it first. */
    int was_wc_large = (old & X86_PTE_PAT_LARGE) != 0;
    uint64_t flags = old & 0x1FF;
    flags &= ~X86_PTE_HUGE;
    flags &= ~X86_PTE_GLOBAL;
    if (was_wc_large)
        flags |= X86_PTE_PAT;
    if (old & X86_PTE_NX)
        flags |= X86_PTE_NX;

    for (int i = 0; i < 512; i++)
        pt[i] = (phys + i * PAGE_SIZE) | flags;

    *entry = page | (old & 0x1FF & ~X86_PTE_HUGE);
    flush_tlb();
    {
        uint64_t m;
        smp_tlb_shootdown_for(root, virt, 512, &m);
    }
    return 0;
}

static uint64_t *walk_page(struct mmu_root *root, uint64_t virt, int alloc)
{
    if (!root)
        root = kernel_root;

    uint64_t idx4 = (virt >> 39) & 0x1FF;
    uint64_t idx3 = (virt >> 30) & 0x1FF;
    uint64_t idx2 = (virt >> 21) & 0x1FF;
    uint64_t idx1 = (virt >> 12) & 0x1FF;

    uint64_t *entry = &root->entry[idx4];
    if (!(*entry & X86_PTE_PRESENT))
    {
        if (!alloc) return 0;
        uint64_t page = (uint64_t)pmm_alloc_frame();
        if (!page) return 0;
        uint64_t *zero = (uint64_t *)(uintptr_t)page;
        for (int i = 0; i < 512; i++)
            zero[i] = 0;
        *entry = page | X86_PTE_PRESENT | X86_PTE_WRITE | X86_PTE_USER;
    }

    uint64_t pdp_phys = *entry & X86_PTE_ADDR_MASK;
    uint64_t *pdp = (uint64_t *)(uintptr_t)pdp_phys;
    entry = &pdp[idx3];

    if (*entry & X86_PTE_HUGE)
    {
        uint64_t base = virt & ~((1ULL << 30) - 1);
        if (split_huge(root, entry, virt) < 0)
            return 0;
    }

    if (!(*entry & X86_PTE_PRESENT))
    {
        if (!alloc) return 0;
        uint64_t page = (uint64_t)pmm_alloc_frame();
        if (!page) return 0;
        uint64_t *zero = (uint64_t *)(uintptr_t)page;
        for (int i = 0; i < 512; i++)
            zero[i] = 0;
        *entry = page | X86_PTE_PRESENT | X86_PTE_WRITE | X86_PTE_USER;
    }

    uint64_t pd_phys = *entry & X86_PTE_ADDR_MASK;
    uint64_t *pd = (uint64_t *)(uintptr_t)pd_phys;
    entry = &pd[idx2];

    if (*entry & X86_PTE_HUGE)
    {
        uint64_t base = virt & ~((1ULL << 21) - 1);
        if (split_huge(root, entry, virt) < 0)
            return 0;
    }

    if (!(*entry & X86_PTE_PRESENT))
    {
        if (!alloc) return 0;
        uint64_t page = (uint64_t)pmm_alloc_frame();
        if (!page) return 0;
        uint64_t *zero = (uint64_t *)(uintptr_t)page;
        for (int i = 0; i < 512; i++)
            zero[i] = 0;
        *entry = page | X86_PTE_PRESENT | X86_PTE_WRITE | X86_PTE_USER;
    }

    uint64_t pt_phys = *entry & X86_PTE_ADDR_MASK;
    uint64_t *pt = (uint64_t *)(uintptr_t)pt_phys;
    return &pt[idx1];
}

struct mmu_root *mmu_current_root(void)
{
    return (struct mmu_root *)(uintptr_t)(read_cr3() & X86_PTE_ADDR_MASK);
}

struct mmu_root *mmu_kernel_root(void)
{
    return kernel_root;
}

/* Highest physical address the kernel may touch: the top of every
   usable memory region (Available, ACPI reclaimable, ACPI NVS) and the
   ACPI RSDP. Sizes the above-4 GiB identity windows. */
static uint64_t identity_top_addr(void)
{
    uint64_t top = 0;

    if (acpi_rsdp_addr)
    {
        uint64_t r = (uint64_t)(uintptr_t)acpi_rsdp_addr;
        if (r > top)
            top = r;
    }
    for (int i = 0; i < kernel_mmap.count; i++)
    {
        uint32_t t = kernel_mmap.entries[i].type;
        if (t == 1 || t == 3 || t == 4)
        {
            uint64_t e = kernel_mmap.entries[i].base +
                          kernel_mmap.entries[i].length;
            if (e > top)
                top = e;
        }
    }
    return top;
}

void mmu_arch_init(void)
{
    /* Program PAT before any WC mapping is created. */
    mmu_pat_init();
    kernel_root = (struct mmu_root *)(uintptr_t)read_cr3();

    uint64_t *pd = pd_table;
    for (uint64_t addr = 0x800000; addr < mmap_max_addr; addr += 0x200000)
    {
        int idx = addr >> 21;
        if (idx >= 512) break;
        if (pd[idx] & X86_PTE_PRESENT) continue;
        if (addr_in_reserved_region(addr))
            pd[idx] = addr | X86_PTE_PRESENT | X86_PTE_HUGE;
        else
            pd[idx] = addr | X86_PTE_PRESENT | X86_PTE_WRITE | X86_PTE_HUGE;
    }
    flush_tlb();

    /* 1-2 GiB: the PDP slot for this window is wired in boot.S (pdp[1]
       -> pd_table1), so identity-map the window the same way as the
       0-1 GiB and 2-4 GiB windows. Firmware (ACPI tables, MMIO) often
       places data here; without it any access through this range faults. */
    pd = pd_table1;
    for (int idx = 0; idx < 512; idx++)
    {
        if (pd[idx] & X86_PTE_PRESENT) continue;
        uint64_t addr = 0x40000000ULL + idx * 0x200000ULL;
        if (addr_in_reserved_region(addr))
            pd[idx] = addr | X86_PTE_PRESENT | X86_PTE_HUGE;
        else
            pd[idx] = addr | X86_PTE_PRESENT | X86_PTE_WRITE | X86_PTE_HUGE;
    }

    pd = pd_table2;
    for (int idx = 0; idx < 512; idx++)
    {
        if (pd[idx] & X86_PTE_PRESENT) continue;
        uint64_t addr = 0x80000000ULL + idx * 0x200000ULL;
        if (addr_in_reserved_region(addr))
            pd[idx] = addr | X86_PTE_PRESENT | X86_PTE_HUGE;
        else
            pd[idx] = addr | X86_PTE_PRESENT | X86_PTE_WRITE | X86_PTE_HUGE;
    }

    pd = pd_table3;
    for (int idx = 0; idx < 512; idx++)
    {
        if (pd[idx] & X86_PTE_PRESENT) continue;
        uint64_t addr = 0xC0000000ULL + idx * 0x200000ULL;
        if (addr_in_reserved_region(addr))
            pd[idx] = addr | X86_PTE_PRESENT | X86_PTE_HUGE;
        else
            pd[idx] = addr | X86_PTE_PRESENT | X86_PTE_WRITE | X86_PTE_HUGE;
    }

    flush_tlb();

    uint64_t pdp_page = (uint64_t)pmm_alloc_frame();
    if (pdp_page)
    {
        uint64_t *pdp = (uint64_t *)(uintptr_t)pdp_page;
        for (int i = 0; i < 512; i++)
            pdp[i] = 0;
        kernel_root->entry[508] = pdp_page | X86_PTE_PRESENT | X86_PTE_WRITE;
        flush_tlb();
    }

    /* Above 4 GiB: PDP slots >= 4 select 1 GiB identity windows (PDPE).
       Only emit the ones that hold RAM or ACPI data, so CPUs without
       1 GiB page support and RAM above the used range are unaffected. */
    {
        uint64_t top = identity_top_addr();
        uint32_t a, b, c, d;
        __asm__ volatile("cpuid"
                         : "=a"(a), "=b"(b), "=c"(c), "=d"(d)
                         : "a"(0x80000001u));
        if (d & (1u << 26))
        {
            for (uint64_t g = 4; g < 512 && (g << 30) < top; g++)
                pdp_table[g] = (g << 30) | X86_PTE_PRESENT |
                               X86_PTE_WRITE | X86_PTE_HUGE;
        }
    }
    flush_tlb();
}

/* Identity-map the 2 MiB chunk of `phys` in the PD table that owns its
   window: 0-1 GiB -> pd_table, 1-2 GiB -> pd_table1, 2-3 GiB -> pd_table2,
   3-4 GiB -> pd_table3. phys >= 4 GiB needs no PD entry: the PDP 1 GiB
   (PDPE) identity windows installed by mmu_arch_init() already cover it.
   Used by the x86 MMIO shim, whose legacy implementation only touched
   pd_table3 (so it only worked for MMIO in the 3-4 GiB window). */
int mmu_identity_map_chunk(uint64_t phys)
{
    if (phys >= 0x100000000ULL)
        return 0;

    uint64_t chunk = phys & ~((uint64_t)0x1FFFFF);
    unsigned int idx = (unsigned int)((chunk >> 21) & 0x1FF);
    uint64_t *tbl;

    switch ((chunk >> 30) & 0x3u)
    {
    case 0: tbl = pd_table; break;
    case 1: tbl = pd_table1; break;
    case 2: tbl = pd_table2; break;
    default: tbl = pd_table3; break;
    }

    /* The MMIO encoding: present, writable, 2 MiB huge, uncached. */
    tbl[idx] = chunk | X86_PTE_PRESENT | X86_PTE_WRITE |
                X86_PTE_HUGE | X86_PTE_PCD | X86_PTE_PWT;
    return 1;
}

int mmu_map(struct mmu_root *root, uint64_t virt, uint64_t phys, uint32_t flags)
{
    if (!root)
        root = kernel_root;
    unsigned long s_mmu_flags = spin_lock_irq(&s_mmu_lock);
    quarantine_reap_locked();
    uint64_t *pte = walk_page(root, virt, 1);
    if (!pte)
    {
        spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
        return -1;
    }
    if (*pte & X86_PTE_PRESENT)
    {
        spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
        return -1;
    }
    *pte = (phys & X86_PTE_ADDR_MASK) | to_x86_flags(flags);
    if (root == kernel_root)
        flush_tlb();
    /* No broadcast: a fresh PTE cannot be present in any remote TLB
       (remote entries for this VA were already shot down when the old
       mapping was removed, and new user mappings are only reachable
       on the owning CPU). */
    spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
    return 0;
}

int mmu_unmap(struct mmu_root *root, uint64_t virt)
{
    if (!root)
        root = kernel_root;
    unsigned long s_mmu_flags = spin_lock_irq(&s_mmu_lock);
    quarantine_reap_locked();
    uint64_t *pte = walk_page(root, virt, 0);
    if (!pte || !(*pte & X86_PTE_PRESENT))
    {
        spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
        return -1;
    }
    *pte = 0;
    tlb_invalidate_local(virt);
    {
        uint64_t m;
        smp_tlb_shootdown_for(root, virt, 1, &m);
    }
    spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
    return 0;
}

int mmu_unmap_range(struct mmu_root *root, uint64_t virt, uint64_t npages)
{
    if (!root)
        root = kernel_root;
    if (npages == 0)
        return -1;
    unsigned long s_mmu_flags = spin_lock_irq(&s_mmu_lock);
    quarantine_reap_locked();
    uint64_t cleared = 0;
    for (uint64_t i = 0; i < npages; i++)
    {
        uint64_t *pte = walk_page(root, virt + i * PAGE_SIZE, 0);
        if (!pte || !(*pte & X86_PTE_PRESENT))
            continue;
        *pte = 0;
        cleared++;
    }
    if (cleared == 0)
    {
        spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
        return -1;
    }
    if (npages == 1)
        tlb_invalidate_local(virt);
    else
        flush_tlb();
    {
        uint64_t m;
        smp_tlb_shootdown_for(root, virt, npages, &m);
    }
    spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
    return 0;
}

static uint64_t range_pte(struct mmu_root *root, uint64_t virt);

/* Raw leaf PTE covering virt (0 if unmapped); lets munmap tell
   SHARED/owned frames from private ones before freeing. */
uint64_t mmu_virt_entry(struct mmu_root *root, uint64_t virt)
{
    if (!root)
        root = kernel_root;
    unsigned long s_mmu_flags = spin_lock_irq(&s_mmu_lock);
    uint64_t e = range_pte(root, virt);
    spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
    return e;
}

uint64_t mmu_virt_to_phys(struct mmu_root *root, uint64_t virt)
{
    if (!root)
        root = kernel_root;
    unsigned long s_mmu_flags = spin_lock_irq(&s_mmu_lock);
    uint64_t *pte = walk_page(root, virt, 0);
    uint64_t phys = 0;
    if (pte && (*pte & X86_PTE_PRESENT))
        phys = (*pte & X86_PTE_ADDR_MASK) | (virt & 0xFFF);
    spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
    return phys;
}

/* Non-allocating page-table walk: returns the PTE flags covering `virt`, or 0
   if any level is not present. Huge pages are accepted and reported as-is. */
static uint64_t range_pte(struct mmu_root *root, uint64_t virt)
{
    uint64_t idx4 = (virt >> 39) & 0x1FF;
    uint64_t *entry = &root->entry[idx4];
    if (!(*entry & X86_PTE_PRESENT))
        return 0;
    if (*entry & X86_PTE_HUGE)
        return *entry;

    uint64_t *pdp = (uint64_t *)(uintptr_t)(*entry & X86_PTE_ADDR_MASK);
    entry = &pdp[(virt >> 30) & 0x1FF];
    if (!(*entry & X86_PTE_PRESENT))
        return 0;
    if (*entry & X86_PTE_HUGE)
        return *entry;

    uint64_t *pd = (uint64_t *)(uintptr_t)(*entry & X86_PTE_ADDR_MASK);
    entry = &pd[(virt >> 21) & 0x1FF];
    if (!(*entry & X86_PTE_PRESENT))
        return 0;
    if (*entry & X86_PTE_HUGE)
        return *entry;

    uint64_t *pt = (uint64_t *)(uintptr_t)(*entry & X86_PTE_ADDR_MASK);
    entry = &pt[(virt >> 12) & 0x1FF];
    if (!(*entry & X86_PTE_PRESENT))
        return 0;
    return *entry;
}

int mmu_check_user_range(struct mmu_root *root, uint64_t virt, size_t len,
                         int write)
{
    if (!root)
        root = kernel_root;
    if (len == 0)
        return 1;
    if (virt > UINT64_MAX - len)
        return 0;
    unsigned long s_mmu_flags = spin_lock_irq(&s_mmu_lock);

    uint64_t end = virt + len;
    while (virt < end)
    {
        uint64_t flags = range_pte(root, virt);
        if (!(flags & X86_PTE_PRESENT) || !(flags & X86_PTE_USER))
        {
            spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
            return 0;
        }
        if (write && !(flags & X86_PTE_WRITE))
        {
            spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
            return 0;
        }
        uint64_t step = PAGE_SIZE - (virt & (PAGE_SIZE - 1));
        uint64_t remain = end - virt;
        if (step > remain)
            step = remain;
        virt += step;
    }
    spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
    return 1;
}

int mmu_protect(struct mmu_root *root, uint64_t virt, uint32_t flags)
{
    if (!root)
        root = kernel_root;
    unsigned long s_mmu_flags = spin_lock_irq(&s_mmu_lock);
    quarantine_reap_locked();
    uint64_t *pte = walk_page(root, virt, 0);
    if (!pte || !(*pte & X86_PTE_PRESENT))
    {
        spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
        return -1;
    }
    uint64_t phys = *pte & X86_PTE_ADDR_MASK;
    *pte = phys | to_x86_flags(flags);
    /* Always invalidate: when the target root is the active one (e.g. the ELF
       loader hardening .text while the new address space is live), stale TLB
       entries must not keep granting the old permission bits. */
    flush_tlb();
    {
        uint64_t m;
        smp_tlb_shootdown_for(root, virt, 1, &m);
    }
    spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
    return 0;
}

/* Free a partially built clone (failure path): USER entries only -
   non-user entries alias kernel tables and are not ours to free.
   SHARED frames belong to their segment owner. Frees tbl itself. */
static void free_clone_partial(uint64_t *tbl, int level)
{
    for (int i = 0; i < 512; i++)
    {
        uint64_t e = tbl[i];
        if (!(e & X86_PTE_PRESENT) || !(e & X86_PTE_USER))
            continue;
        uint64_t phys = e & X86_PTE_ADDR_MASK;
        if (level == 1)
        {
            if (!(e & X86_PTE_SHARED))
                pmm_free_frame((void *)(uintptr_t)phys);
        }
        else if (level == 2 && (e & X86_PTE_HUGE))
        {
            if (!(e & X86_PTE_SHARED))
                pmm_free_frames((void *)(uintptr_t)phys, 512);
        }
        else
        {
            free_clone_partial((uint64_t *)(uintptr_t)phys, level - 1);
        }
    }
    pmm_free_frame(tbl);
}

static struct mmu_root *clone_level(struct mmu_root *src, int level, int deep_user)
{
    struct mmu_root *dst = (struct mmu_root *)(uintptr_t)pmm_alloc_frame();
    if (!dst)
        return 0;
    for (int i = 0; i < 512; i++)
        dst->entry[i] = 0;

    for (int i = 0; i < 512; i++)
    {
        uint64_t e = src->entry[i];
        if (!(e & X86_PTE_PRESENT))
            continue;

        int is_user = (e & X86_PTE_USER);

        if (!is_user)
        {
            dst->entry[i] = e;
            continue;
        }

        if (!deep_user)
        {
            dst->entry[i] = 0;
            continue;
        }

        if (level > 1)
        {
            uint64_t *next_src = (uint64_t *)(uintptr_t)(e & X86_PTE_ADDR_MASK);
            if (e & X86_PTE_HUGE)
            {
                /* User huge page. 2 MiB (level 2): deep-copy so the
                   child does not alias the parent's frames RW - the
                   old code shared them verbatim, so either side
                   exiting freed frames the other still mapped.
                   SHARED huge pages stay shared. 1 GiB (level 3):
                   refuse (no callers create these) rather than
                   mis-clone. */
                if (level != 2)
                {
                    free_clone_partial((uint64_t *)dst, level);
                    return 0;
                }
                if (e & X86_PTE_SHARED)
                {
                    dst->entry[i] = e;
                    continue;
                }
                void *np = pmm_alloc_frames(512);
                if (!np)
                {
                    free_clone_partial((uint64_t *)dst, level);
                    return 0;
                }
                __builtin_memcpy(np, next_src, 512 * PAGE_SIZE);
                dst->entry[i] = (uint64_t)(uintptr_t)np |
                                (e & ~X86_PTE_ADDR_MASK);
                continue;
            }
            uint64_t *next_dst = (uint64_t *)(uintptr_t)clone_level(
                (struct mmu_root *)next_src, level - 1, deep_user);
            if (!next_dst)
            {
                free_clone_partial((uint64_t *)dst, level);
                return 0;
            }
            dst->entry[i] = (uint64_t)(uintptr_t)next_dst | (e & 0x1FF & ~X86_PTE_HUGE);
        }
        else
        {
            /* Leaf: copy the DATA frame, not just the page table.
               The old code copied PTEs verbatim (parent and child
               mapped the same RW frames with no COW and no refcount,
               so exec/exit of either side freed the other's live
               memory). SHARED frames (SHM/GEM/fb) stay shared. */
            uint64_t *next_src = (uint64_t *)(uintptr_t)(e & X86_PTE_ADDR_MASK);
            if (e & X86_PTE_SHARED)
            {
                dst->entry[i] = e;
                continue;
            }
            uint64_t np = (uint64_t)pmm_alloc_frame();
            if (!np)
            {
                free_clone_partial((uint64_t *)dst, level);
                return 0;
            }
            __builtin_memcpy((void *)(uintptr_t)np, next_src, PAGE_SIZE);
            dst->entry[i] = np | (e & ~X86_PTE_ADDR_MASK);
        }
    }
    return dst;
}

struct mmu_root *mmu_new_user_root(void)
{
    unsigned long s_mmu_flags = spin_lock_irq(&s_mmu_lock);
    struct mmu_root *root = clone_level(kernel_root, 4, 0);
    spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
    return root;
}

struct mmu_root *mmu_clone_root(struct mmu_root *src)
{
    unsigned long s_mmu_flags = spin_lock_irq(&s_mmu_lock);
    struct mmu_root *root = clone_level(src, 4, 1);
    spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
    return root;
}

static void free_level(uint64_t *tbl, int level, uint64_t gen, uint64_t ack_mask)
{
    for (int i = 0; i < 512; i++)
    {
        uint64_t e = tbl[i];
        if (!(e & X86_PTE_PRESENT))
            continue;
        if (!(e & X86_PTE_USER))
            continue;
        if (level > 1)
        {
            if ((level == 2) && (e & X86_PTE_HUGE))
                continue;
            uint64_t *next = (uint64_t *)(uintptr_t)(e & X86_PTE_ADDR_MASK);
            free_level(next, level - 1, gen, ack_mask);
            quarantine_add_locked((uint64_t)(uintptr_t)next, gen, ack_mask);
        }
        else
        {
            if (e & X86_PTE_SHARED)
                continue; /* SHM-owned frame: the segment (not this root)
                             owns it, so the exit path must never free it.
                             There is no shm_destroy; segments are immortal,
                             and fork copies already dropped this bit. */
            quarantine_add_locked(e & X86_PTE_ADDR_MASK, gen, ack_mask);
        }
    }
}

void mmu_free_root(struct mmu_root *root)
{
    if (!root || root == kernel_root)
        return;
    unsigned long s_mmu_flags = spin_lock_irq(&s_mmu_lock);
    quarantine_reap_locked();
    /* One generation stamp for the whole teardown. The ack mask is
       the set of CPUs still running this root (usually empty: dead
       threads' CR3 switches already flushed their TLBs). Frames are
       recycled only after every masked CPU acks (invariant 7). */
    uint64_t ack_mask;
    uint64_t gen = smp_tlb_shootdown_for(root, ~0ULL, ~0ULL, &ack_mask);
    free_level((uint64_t *)root->entry, 4, gen, ack_mask);
    quarantine_add_locked((uint64_t)(uintptr_t)root, gen, ack_mask);
    spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
}

void mmu_tlb_reap(void)
{
    unsigned long flags = spin_lock_irq(&s_mmu_lock);
    quarantine_reap_locked();
    spin_unlock_irq(&s_mmu_lock, flags);
}

void mmu_free_frame_deferred(uint64_t phys)
{
    unsigned long s_mmu_flags = spin_lock_irq(&s_mmu_lock);
    uint64_t ack_mask;
    uint64_t gen = smp_tlb_shootdown_for(kernel_root, ~0ULL, ~0ULL, &ack_mask);
    quarantine_add_locked(phys, gen, ack_mask);
    quarantine_reap_locked();
    spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
}

void mmu_free_frames_deferred_list(struct mmu_root *root, const uint64_t *phys,
                                   size_t count)
{
    if (count == 0)
        return;
    if (!root)
        root = kernel_root;
    unsigned long s_mmu_flags = spin_lock_irq(&s_mmu_lock);
    uint64_t ack_mask;
    uint64_t gen = smp_tlb_shootdown_for(root, ~0ULL, ~0ULL, &ack_mask);
    for (size_t i = 0; i < count; i++)
    {
        if (phys[i])
            quarantine_add_locked(phys[i], gen, ack_mask);
    }
    quarantine_reap_locked();
    spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
}

void mmu_switch(struct mmu_root *root)
{
    if (!root)
        root = kernel_root;
    /* Publish before CR3 (release): shootdown target snapshots taken
       after this point include this CPU, and snapshots taken before
       predate any page-table walk under the new root - the unmap path
       clears PTEs before its snapshot, so a post-snapshot switcher
       can only cache cleared/new entries, never stale ones. */
    __atomic_store_n(&cpu_current()->loaded_root, root, __ATOMIC_RELEASE);
    write_cr3((uint64_t)(uintptr_t)root);
}

/* On-demand resident-set walk for OOM scoring (see arch_mmu.h). Walks
 * only present user branches; holds s_mmu_lock like every other walk. */
static uint64_t count_user_level(uint64_t *tbl, int level)
{
    uint64_t total = 0;
    for (int i = 0; i < 512; i++) {
        uint64_t e = tbl[i];
        if (!(e & X86_PTE_PRESENT) || !(e & X86_PTE_USER))
            continue;
        if (level > 1) {
            if (e & X86_PTE_HUGE) {
                /* PD huge (level 2) covers 512 frames; PDP huge covers
                 * 512*512. Order: level here is the table's level, so a
                 * huge entry at level 3 is 1 GiB, at level 2 is 2 MiB. */
                total += (level == 3) ? (512ULL * 512ULL) : 512ULL;
                continue;
            }
            uint64_t *next = (uint64_t *)(uintptr_t)(e & X86_PTE_ADDR_MASK);
            total += count_user_level(next, level - 1);
        } else {
            if (e & X86_PTE_SHARED)
                continue; /* SHM-owned, not charged to this process */
            total++;
        }
    }
    return total;
}

uint64_t mmu_user_frame_count(struct mmu_root *root)
{
    if (!root || root == kernel_root)
        return 0;
    unsigned long s_mmu_flags = spin_lock_irq(&s_mmu_lock);
    uint64_t n = count_user_level(root->entry, 4);
    spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
    return n;
}

static uint64_t find_virt_level(uint64_t *tbl, int level, uint64_t virt_prefix,
                                uint64_t phys)
{
    for (int i = 0; i < 512; i++) {
        uint64_t e = tbl[i];
        if (!(e & X86_PTE_PRESENT) || !(e & X86_PTE_USER))
            continue;
        uint64_t base = virt_prefix | ((uint64_t)i << (12 + 9 * (level - 1)));
        if (level > 1 && (e & X86_PTE_HUGE)) {
            uint64_t span = 1ULL << (12 + 9 * (level - 1));
            uint64_t p = e & X86_PTE_ADDR_MASK;
            /* Huge-entry phys bases carry the huge mask via ADDR_MASK --
             * bits above the leaf size are part of the address except
             * the level's own range bits, which the phys encodes too. */
            if (phys >= p && phys < p + span)
                return base + (phys - p);
            continue;
        }
        if (level > 1) {
            uint64_t *next = (uint64_t *)(uintptr_t)(e & X86_PTE_ADDR_MASK);
            uint64_t r = find_virt_level(next, level - 1, base, phys);
            if (r)
                return r;
        } else {
            if ((e & X86_PTE_ADDR_MASK) == (phys & ~0xFFFULL))
                return base;
        }
    }
    return 0;
}

uint64_t mmu_find_virt_for_phys(struct mmu_root *root, uint64_t phys)
{
    if (!root || root == kernel_root)
        return 0;
    unsigned long s_mmu_flags = spin_lock_irq(&s_mmu_lock);
    uint64_t r = find_virt_level(root->entry, 4, 0, phys & ~0xFFFULL);
    spin_unlock_irq(&s_mmu_lock, s_mmu_flags);
    return r;
}

void *mmu_map_framebuffer(uintptr_t phys, size_t size)
{
    /* The GOP framebuffer lives behind PCIe: WB/WT caching turns every
       4-byte pixel store into a 64-byte read-modify-write over the bus.
       Map it WC (PAT=1, PCD=0, PWT=0 -> index 4) so stores accumulate in
       the CPU's 64-byte WC buffers and burst out in one PCIe transaction.
       Ensure the PAT slot exists even when this runs before vmm_init(). */
    mmu_pat_init();
    uintptr_t start = phys & ~(uintptr_t)0x1FFFFF;
    uintptr_t end = phys + size;

    /* VA of the first chunk. When the framebuffer already lives in the
       2-4 GiB window covered by pd_table2/pd_table3, keep VA == phys;
       otherwise park the framebuffer at the window base. */
    uintptr_t va_first;
    if (start >= 0x80000000ULL && start < 0x100000000ULL)
        va_first = start;
    else
        va_first = 0x80000000ULL + ((start >> 21) & 0x1FF) * 0x200000ULL;

    /* Drop any stale cached lines from the previous WB/WT mapping before
       switching the memory type. */
    __asm__ volatile("wbinvd" ::: "memory");

    for (uintptr_t p = start; p < end; p += 0x200000)
    {
        /* VA of this chunk: the chunks advance 2 MiB from the first
           one. Indexing the PD tables by the VA (not by the physical
           address) keeps a framebuffer that straddles a 1 GiB boundary
           from wrapping the index. */
        uintptr_t va_base = va_first + (p - start);
        if (va_base >= 0x100000000ULL)
            continue;
        unsigned int idx = (unsigned int)((va_base >> 21) & 0x1FF);
        uint64_t entry = (uint64_t)p | X86_PTE_PRESENT | X86_PTE_WRITE |
                        X86_PTE_HUGE;
        if (pat_available)
            entry |= X86_PTE_PAT_LARGE; /* WC: PAT=1, PCD=0, PWT=0 */
        else
            entry |= X86_PTE_PWT | X86_PTE_PCD; /* no PAT: safe UC fallback */
        /* pd_table2 covers the 2-3 GiB window, pd_table3 the 3-4 GiB
           window; route each chunk to the table that owns its VA. */
        if (va_base < 0xC0000000ULL)
            pd_table2[idx] = entry;
        else
            pd_table3[idx] = entry;
    }

    flush_tlb();
    smp_tlb_shootdown();
    return (void *)(va_first + (phys & 0x1FFFFF));
}
