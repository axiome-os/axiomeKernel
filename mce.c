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
 * MCE/MCA, CR4.MCE, all-ones bank control. On CPUs without MCA (the
 * QEMU default model) this is a silent no-op and #MC falls through to
 * the generic bugcheck -- still correct, just undiagnosed.
 *
 * #MC path: decode each valid bank from the MCA MSRs. Corrected errors
 * are counted and cleared. Uncorrectable errors poison the frame in
 * the PMM (never handed out again); a user owner is killed with SIGBUS
 * (via the exception-frame rewrite when it is the current thread),
 * a free frame is simply quarantined, and anything kernel-owned or
 * addressless returns MCE_BUGCHECK for the caller to bugcheck with the
 * original exception frame. */

#define MSR_MCG_CAP   0x179u
#define MSR_MCG_CTL   0x177u
#define MCI_CTL(i)    (0x400u + (i) * 4)
#define MCI_STATUS(i) (0x401u + (i) * 4)
#define MCI_ADDR(i)   (0x402u + (i) * 4)
#define MCI_MISC(i)   (0x403u + (i) * 4)

#define MCI_VAL   (1ULL << 0)
#define MCI_UC    (1ULL << 2)
#define MCI_EN    (1ULL << 3)
#define MCI_MISCVALID (1ULL << 5)
#define MCI_ADDRV (1ULL << 6)
#define MCI_PCC   (1ULL << 7)

static int s_enabled;
static unsigned s_banks;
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

static int cpu_has_mca(void)
{
    uint32_t eax, ebx, ecx, edx;
    __asm__ volatile("cpuid"
                     : "=a"(eax), "=b"(ebx), "=c"(ecx), "=d"(edx)
                     : "a"(1u));
    (void)eax;
    (void)ebx;
    (void)ecx;
    return (edx & (1u << 7)) && (edx & (1u << 8)); /* MCE + MCA */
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
    if (cap & (1ULL << 10)) /* CMCI supported */
        wrmsr32(MSR_MCG_CTL, ~0ULL);
    for (unsigned i = 0; i < banks; i++)
        wrmsr32(MCI_CTL(i), ~0ULL);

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
 * allocate, sleep, or take locks the interrupted context may hold.
 * So the handler only: decodes banks, clears status, atomically
 * poisons the frame in the PMM bitmap, records the phys in this
 * CPU's wait-free ring, and - when the interrupted thread itself is
 * the user owner (ring3 context, therefore holding no kernel locks) -
 * delivers SIGBUS synchronously via the exception-frame rewrite for
 * precise semantics. Everything else (reverse-mapping the frame in
 * every address space, unmapping + shootdown, killing other owners,
 * bugchecking kernel-owned frames) happens in thread context from
 * mce_process_pending(), called from sched_yield housekeeping on
 * the producing CPU. */

#define MCE_WAS_FREE_BIT (1ULL << 63)

static void mce_record_pending(struct cpu *cpu, uint64_t phys, int was_free)
{
    uint32_t head = cpu->mce_pend_head;
    uint32_t tail = cpu->mce_pend_tail;
    if (head - tail >= 4)
    {
        cpu->mce_dropped++;
        return;
    }
    cpu->mce_pending[head & 3] = phys | (was_free ? MCE_WAS_FREE_BIT : 0);
    __atomic_store_n(&cpu->mce_pend_head, head + 1, __ATOMIC_RELEASE);
}

enum mce_result mce_handle(struct isr_frame *frame)
{
    enum mce_result result = MCE_RESUME;
    struct cpu *cpu = cpu_current();
    for (unsigned i = 0; i < s_banks; i++) {
        uint64_t status = rdmsr32(MCI_STATUS(i));
        if (!(status & MCI_VAL))
            continue;
        uint64_t addr = rdmsr32(MCI_ADDR(i));
        int fatal = (status & MCI_UC) || (status & MCI_PCC);

        if (!fatal) {
            s_corrected++;
            wrmsr32(MCI_STATUS(i), 0); /* clear VAL */
            continue;
        }

        s_uncorrectable++;
        uint64_t phys = addr & (((1ULL << 52) - 1) & ~0xFFFULL);
        int addr_valid = (status & MCI_ADDRV) && phys != 0;
        wrmsr32(MCI_STATUS(i), 0); /* consumed; handling deferred below */
        if (!addr_valid)
            return MCE_BUGCHECK;

        int was_free = pmm_mark_bad_frame_atomic(phys);
        if (was_free < 0)
            return MCE_BUGCHECK;
        s_poisoned++;

        /* Synchronous precise path: the interrupted user thread owns
           the frame. Ring3 context holds no kernel locks, so the
           mmu walk + signal-frame rewrite are safe here (unchanged
           from the original design). Other mappings of the same
           frame (e.g. SHM) are cleaned up by the deferred pass. */
        struct thread *cur = sched_current();
        if (cur && frame && (frame->cs & 3) && cur->mmu &&
            cur->mmu != mmu_kernel_root() &&
            mmu_find_virt_for_phys(cur->mmu, phys))
        {
            mce_record_pending(cpu, phys, was_free);
            if (kernel_raise_fault_signal(cur, frame, SIGBUS))
                return MCE_RESUME;
            sched_exit(128 + SIGBUS); /* masked: die now (never returns) */
        }

        mce_record_pending(cpu, phys, was_free);
        printk("MCE: uncorrectable bank%u phys=0x%lx deferred (free=%d)\n",
               i, (unsigned long)phys, was_free);
        result = MCE_RESUME;
    }
    return result;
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

void mce_process_pending(void)
{
    struct cpu *cpu = cpu_current();
    if (!cpu)
        return;
    for (;;)
    {
        uint32_t tail = cpu->mce_pend_tail;
        uint32_t head = __atomic_load_n(&cpu->mce_pend_head,
                                        __ATOMIC_ACQUIRE);
        if (tail == head)
            return;
        uint64_t raw = cpu->mce_pending[tail & 3];
        cpu->mce_pend_tail = tail + 1;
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
        if (cpu->mce_dropped)
        {
            printk("MCE: %u deferred records dropped (ring full)\n",
                   cpu->mce_dropped);
            cpu->mce_dropped = 0;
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
}
