#include "ap_start.h"
#include "apic.h"
#include "cpu.h"
#include "printk.h"
#include "pmm.h"
#include "hal/cshim.h"

/* Kernel GDT symbols (boot.S .data); copied below to give the
   real-mode trampoline a loadable GDT (lgdt needs a 16-bit
   address). */
extern const uint64_t gdt_start[];
extern const uint64_t gdt_end[];

/* GDT/IDT descriptor pointer data (boot.S .data); used to install
   the kernel GDT and IDT in long mode on a secondary CPU. */
extern const unsigned char gdt_ptr_64[];
extern const unsigned char idt_ptr[];

/* Fixed low address for the GDT copy (< 0x10000, required by the
   real-mode lgdt). */
#define AP_LOW_GDT_ADDR 0x5000ULL

/* Spin budgets for the startup handshake. They only need to be
   generous enough to cover the INIT settle (~10 ms) and the AP
   handoff latency; the exact real-time values are not observable
   without a clock read. The INIT settle is ~10 ms per the MP
   initialization protocol; the startup wait is bounded by
   AP_START_TIMEOUT_SPINS. */
#define AP_INIT_SETTLE_SPINS 0x1000000
#define AP_START_TIMEOUT_SPINS 0x1000000

/* Per-CPU startup records, indexed by logical CPU id. */
static struct ap_startup_data g_startups[CPU_MAX];

/* Atomic state transitions: release store when advancing, acquire
   load when waiting. */
static void ap_state_store(struct ap_startup_data *sd, enum ap_state s)
{
    __atomic_store_n(&sd->state, s, __ATOMIC_RELEASE);
}

static enum ap_state ap_state_load(const struct ap_startup_data *sd)
{
    return __atomic_load_n(&sd->state, __ATOMIC_ACQUIRE);
}

static void ap_start_fail(struct ap_startup_data *sd, const char *why)
{
    printk("[ SMP ] AP %u startup failed: %s\n",
           (unsigned)sd->logical_id, why);
    ap_state_store(sd, AP_FAILED);
}

/* Copy the linked trampoline image into a fresh physical page below
   1 MiB (the SIPI startup address must be < 1 MiB). Returns the
   page address or 0 on failure. */
static uint64_t ap_trampoline_install(void)
{
    void *page = pmm_alloc_frames_below(1, 0x100000);
    if (!page)
        return 0;
    uint64_t size = (uint64_t)(ap_trampoline_end - ap_trampoline);
    volatile uint8_t *dst = (volatile uint8_t *)page;
    for (uint64_t i = 0; i < size; i++)
        dst[i] = ap_trampoline[i];
    return (uint64_t)page;
}

/* Copy the kernel GDT to the low address used by the trampoline. */
static void ap_install_low_gdt(void)
{
    uint64_t n = (uint64_t)(gdt_end - gdt_start);
    volatile uint64_t *dst = (volatile uint64_t *)AP_LOW_GDT_ADDR;
    for (uint64_t i = 0; i < n / 8; i++)
        dst[i] = gdt_start[i];
}

static void ap_delay_spins(int spins)
{
    for (int i = 0; i < spins; i++)
        hal_cpu_pause();
}

static void cpuid_query(uint32_t leaf, uint32_t subleaf,
                        uint32_t *eax, uint32_t *ebx,
                        uint32_t *ecx, uint32_t *edx)
{
    __asm__ volatile("cpuid"
                     : "=a"(*eax), "=b"(*ebx), "=c"(*ecx), "=d"(*edx)
                     : "a"(leaf), "c"(subleaf));
}

void ap_start_bsp(void)
{
    int n = (int)cpu_count();
    if (n < 2)
        return;   /* single-CPU mode unchanged */

    uint64_t page = ap_trampoline_install();
    if (page == 0)
    {
        printk("[ SMP ] AP start: cannot allocate low trampoline page\n");
        return;
    }
    ap_install_low_gdt();
    /* The SIPI vector selects the startup page: vector = page >> 12. */
    uint8_t vector = (uint8_t)(page >> 12);

    for (int i = 1; i < n; i++)
    {
        struct cpu_info *ci = cpu_get((cpu_id_t)i);
        if (!ci || !ci->enabled || ci->is_bsp)
            continue;

        struct ap_startup_data *sd = &g_startups[i];
        sd->logical_id = (cpu_id_t)i;
        sd->apic_id = ci->apic_id;
        sd->state = AP_OFFLINE;
        ap_state_store(sd, AP_OFFLINE);
        ap_state_store(sd, AP_STARTING);

        /* Per-AP stack in low memory (independent per AP). */
        void *stack = pmm_alloc_frames_below(1, 0x100000);
        if (stack)
            sd->stack_top = (uint64_t)stack + 4096;

        /* INIT: the target AP enters the wait-for-SIPI state. */
        apic_send_init(sd->apic_id);
        ap_delay_spins(AP_INIT_SETTLE_SPINS);

        /* SIPI: the AP starts executing at the trampoline page. */
        apic_send_startup(sd->apic_id, vector);

        /* Bounded wait for the AP to leave AP_STARTING. */
        int spins = 0;
        while (ap_state_load(sd) == AP_STARTING
               && spins < AP_START_TIMEOUT_SPINS)
        {
            hal_cpu_pause();
            spins++;
        }
        if (ap_state_load(sd) == AP_STARTING)
            ap_start_fail(sd, "timeout waiting for AP startup");
    }
}

/* Install the kernel GDT and IDT in long mode, mirroring the
   boot.S handoff tail (lgdt/lidt with the descriptor pointer
   data). */
static void ap_long_mode_tables(void)
{
    __asm__ volatile("lgdt %0"
                     :
                     : "m"(gdt_ptr_64)
                     : "memory");
    __asm__ volatile("lidt %0"
                     :
                     : "m"(idt_ptr)
                     : "memory");
}

void ap_entry(struct ap_startup_data *startup)
{
    /* Phase 3: per-AP long-mode init. The trampoline stub already
       loaded the GDT copy in real mode; re-install the kernel
       GDT/IDT for long mode, set the GS base for this CPU
       (Phase 4), and initialize this CPU's local APIC. */
    ap_long_mode_tables();
    cpu_gs_set((cpu_id_t)startup->logical_id);
    apic_init();
    apic_timer_start(0);
    /* TSS setup and the C runtime boot for the AP are later
       phase work; this advances the state machine and marks
       the CPU schedulable. */
    ap_state_store(startup, AP_INITIALIZING);
    ap_state_store(startup, AP_ONLINE);
    struct cpu_info *ci = cpu_get(startup->logical_id);
    if (ci)
    {
        ci->online = true;
        ci->state = CPU_SCHEDULABLE;
    }
    printk("[ SMP ] AP %u online (ap_entry)\n",
           (unsigned)startup->logical_id);
}

void ap_ap_entry(void)
{
    /* The long-mode handoff (ap_long_cont in ap_trampoline.S) calls
       this; determine the current CPU via CPUID leaf 1 (EBX[31:24]
       = initial APIC ID) and dispatch to its startup record. */
    uint32_t a, b, c, d;
    cpuid_query(1, 0, &a, &b, &c, &d);
    uint32_t apic_id = (b >> 24) & 0xFFu;
    struct cpu_info *ci = cpu_by_apic_id(apic_id);
    if (!ci)
    {
        printk("[ SMP ] ap_ap_entry: unknown APIC id %u\n",
               (unsigned)apic_id);
        return;
    }
    struct ap_startup_data *sd = &g_startups[ci->logical_id];
    /* The handoff call ran on a temporary stack in the
       trampoline; switch to the per-AP stack so ap_entry()
       executes on it. */
    if (sd->stack_top)
        __asm__ volatile("mov %%rsp, %0" :: "r"(sd->stack_top)
                         : "memory");
    ap_entry(sd);
}
