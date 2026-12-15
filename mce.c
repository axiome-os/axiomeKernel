#include "mce.h"
#include "printk.h"
#include "pmm.h"
#include "sched.h"
#include "signal.h"
#include "string.h"
#include "arch_mmu.h"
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

struct owner_search {
    uint64_t phys;
    struct thread *owner;
};

static void owner_cb(struct thread *t, void *arg)
{
    struct owner_search *s = (struct owner_search *)arg;
    if (s->owner)
        return;
    if (!t->mmu || t->mmu == mmu_kernel_root())
        return;
    if (mmu_find_virt_for_phys(t->mmu, s->phys))
        s->owner = t;
}

static struct thread *find_owner(uint64_t phys)
{
    struct owner_search s;
    s.phys = phys;
    s.owner = 0;
    sched_foreach(owner_cb, &s);
    return s.owner;
}

enum mce_result mce_handle(struct isr_frame *frame)
{
    enum mce_result result = MCE_RESUME;
    for (unsigned i = 0; i < s_banks; i++) {
        uint64_t status = rdmsr32(MCI_STATUS(i));
        if (!(status & MCI_VAL))
            continue;
        uint64_t addr = rdmsr32(MCI_ADDR(i));
        uint64_t misc = rdmsr32(MCI_MISC(i));
        int fatal = (status & MCI_UC) || (status & MCI_PCC);

        printk("MCE bank%u status=0x%lx addr=0x%lx misc=0x%lx %s cpu=%u rip=0x%lx\n",
               i, (unsigned long)status, (unsigned long)addr,
               (unsigned long)misc, fatal ? "UNCORRECTABLE" : "corrected",
               (unsigned)cpu_current()->id,
               (unsigned long)(frame ? frame->rip : 0));

        if (!fatal) {
            s_corrected++;
            wrmsr32(MCI_STATUS(i), 0); /* clear VAL */
            continue;
        }

        s_uncorrectable++;
        uint64_t phys = addr & (((1ULL << 52) - 1) & ~0xFFFULL);
        int addr_valid = (status & MCI_ADDRV) && phys != 0;
        wrmsr32(MCI_STATUS(i), 0); /* consumed; poison/owner handling below */
        if (!addr_valid)
            return MCE_BUGCHECK;

        int was_free = pmm_mark_bad_frame(phys);
        if (was_free > 0) {
            s_poisoned++;
            printk("MCE: poisoned free frame 0x%lx (offlined)\n",
                   (unsigned long)phys);
            continue; /* nobody owns it; safe to resume */
        }
        s_poisoned++;

        struct thread *owner = find_owner(phys);
        if (!owner) {
            printk("MCE: uncorrectable error in kernel-owned frame 0x%lx\n",
                   (unsigned long)phys);
            return MCE_BUGCHECK;
        }
        printk("MCE: uncorrectable error in '%s' pid=%d page 0x%lx -> SIGBUS\n",
               owner->name, owner->pid, (unsigned long)phys);
        if (owner == sched_current() && frame && (frame->cs & 3)) {
            if (kernel_raise_fault_signal(owner, frame, SIGBUS))
                return MCE_RESUME;
            sched_exit(128 + SIGBUS); /* masked: die now (never returns) */
        }
        sched_kill_thread(owner, SIGBUS);
        result = MCE_RESUME;
    }
    return result;
}
