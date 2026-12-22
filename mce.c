#include "mce.h"
#include "printk.h"
#include "pmm.h"
#include "sched.h"
#include "signal.h"
#include "string.h"
#include "arch_mmu.h"
#include "vmm.h"
#include "bugcheck/bugcheck.h"
#include "hal/cshim.h"

/* Machine Check Architecture handling.
 *
 * Enable path (per CPU, from apic_cpu_init): CPUID-gated probe of
 * MCE/MCA, CR4.MCE, per-bank MCi_CTL enable bits only. On CPUs
 * without MCA (the QEMU default model) this is a silent no-op
 * and #MC falls through to the generic bugcheck -- still correct,
 * just undiagnosed.
 *
 * #MC path: decode each valid bank from the MCA MSRs. Corrected
 * errors are counted and cleared. Uncorrectable errors poison the
 * frame in the PMM (never handed out again) and are queued on this
 * CPU's deferred ring; the thread-context drain unmaps the frame in
 * every address space and SIGBUSes the owning user threads. A free
 * frame is simply quarantined, and anything kernel-owned or
 * addressless returns MCE_BUGCHECK for the caller to bugcheck with
 * the original exception frame.
 *
 * The #MC context must not take locks or allocate (the interrupted
 * context may hold them), so the handler only decodes banks,
 * clears status, and atomically poisons frames. */

#define MSR_MCG_CAP   0x179u
#define MCI_CTL(i)    (0x400u + (i) * 4)
#define MCI_STATUS(i) (0x401u + (i) * 4)
#define MCI_ADDR(i)   (0x402u + (i) * 4)
#define MCI_MISC(i)   (0x403u + (i) * 4)

#define MCI_VAL   (1ULL << 0)
#define MCI_UC    (1ULL << 2)
/* IA32_MCi_CTL is a per-error-class enable mask (Intel SDM Vol 3B
 * 15.3.2: each EEj bit enables reporting of the matching MCA error
 * code; AMD APM Vol 2 MCi_CTL.McaEn is bit 0). Bit 0 is the base
 * #MC enable both vendors document; KVM rejects writes to bits the
 * guest CPU model does not implement, so only that bit is set. */
#define MCI_EN    (1ULL << 0)
#define MCI_MISCVALID (1ULL << 5)
#define MCI_ADDRV (1ULL << 6)
#define MCI_PCC   (1ULL << 7)

static int s_enabled;
static unsigned s_banks;
/* MCA error counters are updated from interrupt context (#MC handler)
   on multiple CPUs, so they must be incremented atomically to avoid
   lost counts. */
static unsigned long s_corrected;
static unsigned long s_poisoned;
static unsigned long s_uncorrectable;

static uint64_t rdmsr32(uint32_t msr)
{
    uint32_t lo, hi;
    __asm__ volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(msr));
    return ((uint64_t)hi << 32) | lo;
}

static void wrmsr32(uint32_t msr, uint64_t val)
{
    uint32_t lo = (uint32_t)val;
    uint32_t hi = (uint32_t)(val >> 32);
    __asm__ volatile("wrmsr" : : "a"(lo), "d"(hi), "c"(msr) : "memory");
}

static void cpu_cpuid1(uint32_t *eax, uint32_t *ebx, uint32_t *ecx,
                       uint32_t *edx)
{
    __asm__ volatile("cpuid"
                     : "=a"(*eax), "=b"(*ebx), "=c"(*ecx), "=d"(*edx)
                     : "a"(1u));
}

static int cpu_has_mca(void)
{
    uint32_t eax, ebx, ecx, edx;
    cpu_cpuid1(&eax, &ebx, &ecx, &edx);
    return (edx & (1u << 7)) && (edx & (1u << 8)); /* MCE + MCA */
}

static int cpu_has_hypervisor(void)
{
    uint32_t eax, ebx, ecx, edx;
    cpu_cpuid1(&eax, &ebx, &ecx, &edx);
    return (ecx & (1u << 31)) != 0;
}

void mce_cpu_init(struct cpu *cpu)
{
    if (!cpu_has_mca())
        return;
    uint64_t cap = rdmsr32(MSR_MCG_CAP);
    unsigned banks = (unsigned)(cap & 0xFF);
    if (banks == 0 || banks > 32)
        return;

    hal_cpu_write_cr(4, hal_cpu_read_cr(4) | (1ULL << 7)); /* CR4.MCE */
    /* In a virtual machine the MCA bank configuration belongs to the
       hypervisor: MCi_CTL writes can fault (KVM on AMD raises #GP for
       them - observed as a boot bugcheck) and injected #MCs carry the
       hypervisor's status. Keep delivery enabled (CR4.MCE) and record
       the bank count; the #MC decoder still reads MCi_STATUS. */
    if (cpu_has_hypervisor())
    {
        s_banks = banks;
        s_enabled = 1;
        if (cpu && cpu->id == 0)
            printk("MCE: virtualized, banks=%u (bank masks owned by the "
                   "hypervisor)\n", banks);
        return;
    }
    /* MSR_MCG_CTL (0x177) is deprecated (SDM) and is not touched.
       Only the base MCi_CTL enable bit is set: writing all ones would
       activate reserved/undocumented bank features (observed #GP on
       some Intel parts; AMD differs again). */
    for (unsigned i = 0; i < banks; i++)
        wrmsr32(MCI_CTL(i), MCI_EN);

    s_banks = banks;
    s_enabled = 1;
    if (cpu && cpu->id == 0)
        printk("MCE: enabled banks=%u cmci=%d\n", banks,
               (cap & (1ULL << 10)) != 0);
}

int mce_enabled(void)
{
    return s_enabled;
}

unsigned long mce_corrected_count(void)
{
    return s_corrected;
}

unsigned long mce_poisoned_count(void)
{
    return s_poisoned;
}

unsigned long mce_uncorrectable_count(void)
{
    return s_uncorrectable;
}

/* Deferred MCE processing architecture:
 *
 * #MC context (interrupt gate, arbitrary interrupted state) must not
 * allocate, sleep, or take locks the interrupted context may hold
 * (the mmu walk takes s_mmu_lock, and the deferred pass also does
 * TLB shootdowns). So the handler only: decodes banks, clears
 * status, atomically poisons the frame in the PMM bitmap, and
 * records the phys on this CPU's wait-free ring.
 *
 * Everything else (reverse-mapping the frame in every address
 * space, unmapping + shootdown, killing the owning user threads
 * with SIGBUS, bugchecking kernel-owned frames) happens in thread
 * context from mce_process_pending(), which any CPU's housekeeping
 * drains - so a producer CPU that never yields cannot strand
 * poisoned frames in other address spaces. */

#define MCE_WAS_FREE_BIT (1ULL << 63)

/* Producer side of the SPSC deferred ring. The payload is stored
   before the head publish; the release store of head orders the
   payload store before it, and the consumer (acquire load of head)
   therefore cannot observe the slot before the payload is visible.
   The tail is only advanced by the consumer, with a release store
   after it has read the payload. */
static void mce_record_pending(struct cpu *cpu, uint64_t phys, int was_free)
{
    uint32_t head = __atomic_load_n(&cpu->mce_pend_head,
                                    __ATOMIC_ACQUIRE);
    uint32_t tail = __atomic_load_n(&cpu->mce_pend_tail,
                                    __ATOMIC_ACQUIRE);
    if (head - tail >= 4)
    {
        __atomic_fetch_add(&cpu->mce_dropped, 1, __ATOMIC_RELAXED);
        return;
    }
    cpu->mce_pending[head & 3] = phys | (was_free ? MCE_WAS_FREE_BIT : 0);
    __atomic_store_n(&cpu->mce_pend_head, head + 1, __ATOMIC_RELEASE);
}

enum mce_result mce_handle(struct isr_frame *frame)
{
    struct cpu *cpu = cpu_current();
    (void)frame; /* ownership is resolved in the deferred thread pass */
    /* Set when a bank cannot be handled here (unusable address or a
       bad frame number): the remaining banks are still scanned and
       cleared, then the caller bugchecks with the original frame. */
    int bad = 0;
    for (unsigned i = 0; i < s_banks; i++) {
        uint64_t status = rdmsr32(MCI_STATUS(i));
        if (!(status & MCI_VAL))
            continue;
        uint64_t addr = rdmsr32(MCI_ADDR(i));
        int fatal = (status & MCI_UC) || (status & MCI_PCC);

        if (!fatal) {
            /* Corrected error: VAL is set and the bank is
               correctable. Only the VAL bit is consumed; UC/PCC are
               verified clear above, so nothing uncorrectable is
               erased by this clear. */
            __atomic_fetch_add(&s_corrected, 1, __ATOMIC_RELAXED);
            wrmsr32(MCI_STATUS(i), status & ~MCI_VAL);
            continue;
        }

        __atomic_fetch_add(&s_uncorrectable, 1, __ATOMIC_RELAXED);
        uint64_t phys = addr & (((1ULL << 52) - 1) & ~0xFFFULL);
        int addr_valid = (status & MCI_ADDRV) && phys != 0;
        /* Consume VAL but preserve UC/PCC/ADDRV so the fatal state
           is not silently cleared. */
        wrmsr32(MCI_STATUS(i), status & ~MCI_VAL);
        if (!addr_valid)
        {
            /* Unusable address: no frame to poison (addr_valid is
               false when the ADDRV bit is clear or when the masked
               address is 0 -- physical address 0 is never a frame,
               since frames have nonzero addresses). Keep
               scanning the remaining banks. */
            bad = 1;
            continue;
        }

        int was_free = pmm_mark_bad_frame_atomic(phys);
        if (was_free < 0)
        {
            bad = 1;
            continue;
        }
        __atomic_fetch_add(&s_poisoned, 1, __ATOMIC_RELAXED);

        /* Record the poisoned frame as deferred work. The thread
           context drain (mce_process_pending) unmaps the frame in
           every address space and SIGBUSes the owning user threads.
           Doing the ownership walk here (mmu_find_virt_for_phys
           takes s_mmu_lock) would violate the #MC context
           constraint: no locks, no allocation. */
        mce_record_pending(cpu, phys, was_free);
        printk("MCE: uncorrectable bank%u phys=0x%lx deferred (free=%d)\n",
               i, (unsigned long)phys, was_free);
    }
    if (bad)
        return MCE_BUGCHECK;
    return MCE_RESUME;
}

struct mce_unmap_search {
    uint64_t phys;
    int pids[16];
    int npids;
};

static void mce_unmap_cb(struct thread *t, void *arg)
{
    struct mce_unmap_search *s = (struct mce_unmap_search *)arg;
    if (!t->mmu || t->mmu == mmu_kernel_root())
        return;
    /* Unmap every VA this root maps to the poisoned frame (aliases
       included), leaving the frame marked bad in the PMM. */
    for (int iter = 0; iter < 8; iter++)
    {
        uint64_t va = mmu_find_virt_for_phys(t->mmu, s->phys);
        if (!va)
            break;
        if (vmm_unmap_page_in(t->mmu, va) != 0)
            break;
        if (s->npids < 16)
        {
            int dup = 0;
            for (int k = 0; k < s->npids; k++)
                if (s->pids[k] == t->pid)
                    dup = 1;
            if (!dup)
                s->pids[s->npids++] = t->pid;
        }
    }
}

/* Report (once) the drop counter accumulated for a CPU's ring. */
static void mce_report_drops(struct cpu *cpu)
{
    uint32_t dropped = __atomic_load_n(&cpu->mce_dropped,
                                       __ATOMIC_ACQUIRE);
    if (dropped)
    {
        printk("MCE: %u deferred records dropped (ring full)\n",
               dropped);
        __atomic_store_n(&cpu->mce_dropped, 0, __ATOMIC_RELAXED);
    }
}

/* Drain one CPU's deferred ring (thread context). */
static void mce_drain_cpu(struct cpu *cpu)
{
    for (;;)
    {
        uint32_t tail = __atomic_load_n(&cpu->mce_pend_tail,
                                        __ATOMIC_ACQUIRE);
        uint32_t head = __atomic_load_n(&cpu->mce_pend_head,
                                        __ATOMIC_ACQUIRE);
        if (tail == head)
            break;
        /* Acquire: the payload for this slot is visible only after
           the producer's release publish of head. Advance the tail
           (release) only after the payload has been read, so a
           pre-empting producer never consumes a slot whose payload
           has not been observed yet. */
        uint64_t raw = __atomic_load_n(&cpu->mce_pending[tail & 3],
                                       __ATOMIC_ACQUIRE);
        __atomic_store_n(&cpu->mce_pend_tail, tail + 1,
                         __ATOMIC_RELEASE);
        int was_free = (raw & MCE_WAS_FREE_BIT) != 0;
        uint64_t phys = raw & ~MCE_WAS_FREE_BIT;

        struct mce_unmap_search s;
        memset(&s, 0, sizeof(s));
        s.phys = phys;
        sched_foreach(mce_unmap_cb, &s);

        if (s.npids == 0 && !was_free)
        {
            /* Allocated frame owned by no user root: kernel memory is
               corrupt. Bugcheck now (thread context). */
            printk("MCE: uncorrectable error in kernel-owned frame 0x%lx\n",
                   (unsigned long)phys);
            bugcheck_fatal(AX_BUGCHECK_MEMORY_ERROR,
                           "MCE uncorrectable in kernel-owned frame",
                           "mce", "deferred");
        }
        for (int i = 0; i < s.npids; i++)
        {
            struct thread *t = sched_find_by_pid_held(s.pids[i]);
            if (!t)
                continue;
            printk("MCE: unmapped poisoned frame 0x%lx from pid=%d -> SIGBUS\n",
                   (unsigned long)phys, t->pid);
            sched_kill_thread(t, SIGBUS);
            sched_thread_put(t);
        }
    }
    mce_report_drops(cpu);
}

/* Drain the deferred MCE work. Any CPU's housekeeping drains every
   online CPU's ring, not just the one that produced the records, so
   a producer CPU that never yields cannot strand poisoned frames
   in other address spaces. */
void mce_process_pending(void)
{
    for (uint32_t i = 0; i < cpu_count(); i++)
        mce_drain_cpu(&g_cpus[i]);
}
