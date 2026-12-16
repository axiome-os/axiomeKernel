#include "apic.h"
#include "printk.h"
#include "hal/cshim.h"
#include "mce.h"

#define IA32_APIC_BASE_MSR 0x1B
#define IA32_TSC_DEADLINE_MSR 0x6E0
#define APIC_DEFAULT_BASE 0xFEE00000ULL

/* MMIO register offsets (x2APIC MSRs are 0x800 + offset/16). */
#define APIC_OFFSET_ID         0x020
#define APIC_OFFSET_TPR        0x080
#define APIC_OFFSET_EOI        0x0B0
#define APIC_OFFSET_LDR        0x0D0
#define APIC_OFFSET_DFR        0x0E0
#define APIC_OFFSET_SPURIOUS   0x0F0
#define APIC_OFFSET_ESR        0x280
#define APIC_OFFSET_ICR_LO     0x300
#define APIC_OFFSET_ICR_HI     0x310
#define APIC_OFFSET_LVT_TIMER  0x320
#define APIC_OFFSET_LVT_PERF   0x340
#define APIC_OFFSET_LVT_LINT0  0x350
#define APIC_OFFSET_LVT_LINT1  0x360
#define APIC_OFFSET_LVT_ERROR  0x370
#define APIC_OFFSET_TIMER_INIT 0x380
#define APIC_OFFSET_TIMER_CUR  0x390
#define APIC_OFFSET_TIMER_DIV  0x3E0

#define APIC_SPURIOUS_ENABLE (1 << 8)
#define APIC_LVT_PERIODIC    (1 << 17)
#define APIC_LVT_TSC_DEADLINE (2 << 17)
#define APIC_LVT_MASKED      (1 << 16)
#define APIC_TIMER_DIV16     3
#define APIC_VECTOR_TIMER    0x20
#define APIC_VECTOR_ERROR    0xFE

/* PIT channel 2 ports used for APIC calibration. */
#define PIT_CH2_DATA  0x42
#define PIT_CMD       0x43
#define PIT_CTL       0x61

/* Calibration: count APIC ticks over a 30 ms PIT gate (PIT at 1193182 Hz,
    30 ms = 35795 counts). Longer window reduces APIC bus-tick measurement
    error that otherwise manifests as wall-clock drift (APIC seconds counting
    not so precise). */
#define PIT_CALIBRATE_MS    30
#define PIT_HZ              1193182UL
#define PIT_CALIB_COUNT     ((PIT_HZ * PIT_CALIBRATE_MS) / 1000)  /* ~35795 */

static volatile uint32_t *apic_base;
/* Global 1 kHz tick count. Only the BSP increments it (every CPU has its
   own LAPIC timer now); wall-clock fallback code reads the BSP value. */
static volatile uint64_t timer_ticks;

/* Nanoseconds per APIC tick, scaled by 2^20 to avoid floating point.
   Set once during apic_calibrate(); used by apic_ticks_to_ns(). */
static uint64_t ns_per_tick_scaled; /* ns * 2^20 per tick */
static uint64_t ticks_per_ms;       /* APIC bus ticks (div16) per ms */
static uint32_t g_timer_reload;     /* periodic reload in bus ticks */
static uint64_t g_tsc_deadline_per_tick; /* 0 = periodic APIC timer mode */
static int g_x2apic_wanted;         /* cmdline/CPUID decision at apic_init */
static int s_x2_hw;                 /* this LAPIC is in x2APIC (MSR) mode */

static uint8_t inb(uint16_t port)
{
    uint8_t v;
    __asm__ volatile("inb %1, %0" : "=a"(v) : "d"(port));
    return v;
}

static void outb(uint16_t port, uint8_t v)
{
    __asm__ volatile("outb %0, %1" : : "a"(v), "d"(port));
}

static uint64_t rdmsr(uint32_t msr)
{
    uint32_t lo, hi;
    __asm__ volatile("rdmsr" : "=a"(lo), "=d"(hi) : "c"(msr));
    return ((uint64_t)hi << 32) | lo;
}

static void wrmsr(uint32_t msr, uint64_t value)
{
    uint32_t lo = value & 0xFFFFFFFF;
    uint32_t hi = value >> 32;
    __asm__ volatile("wrmsr" : : "a"(lo), "d"(hi), "c"(msr));
}

static uint64_t rdtsc(void)
{
    uint32_t lo, hi;
    __asm__ volatile("rdtsc" : "=a"(lo), "=d"(hi));
    return ((uint64_t)hi << 32) | lo;
}

static void apic_write(unsigned int reg, uint32_t val)
{
    if (s_x2_hw)
        wrmsr(0x800 + reg / 16, val);
    else
        apic_base[reg / 4] = val;
}

static uint32_t apic_read(unsigned int reg)
{
    if (s_x2_hw)
        return (uint32_t)rdmsr(0x800 + reg / 16);
    return apic_base[reg / 4];
}

int apic_use_x2apic(void)
{
    return s_x2_hw;
}

uint32_t apic_get_id(void)
{
    if (s_x2_hw)
        return (uint32_t)rdmsr(0x802);
    if (apic_base)
        return apic_read(APIC_OFFSET_ID) >> 24;
    /* Pre-init fallback: CPUID leaf 1 EBX bits 31:24 (initial APIC id). */
    uint32_t eax, ebx, ecx, edx;
    __asm__ volatile("cpuid"
                     : "=a"(eax), "=b"(ebx), "=c"(ecx), "=d"(edx)
                     : "a"(1u));
    return ebx >> 24;
}

void apic_eoi(void)
{
    apic_write(APIC_OFFSET_EOI, 0);
}

void apic_error_handler(void)
{
    /* SDM: writing 0 to ESR sends the current ESR value to the ISR and
       resets it; read ESR twice before EOI. */
    apic_write(APIC_OFFSET_ESR, 0);
    (void)apic_read(APIC_OFFSET_ESR);
    (void)apic_read(APIC_OFFSET_ESR);
    apic_eoi();
}

void apic_timer_tick(void)
{
    struct cpu *c = cpu_current();

    /* TSC-deadline mode: rearm before EOI so a long handler cannot skip
       a period (the deadline comparison is >=, stuck-at-past would fire
       immediately on EOI if we rearmed late). */
    if (g_tsc_deadline_per_tick)
        wrmsr(IA32_TSC_DEADLINE_MSR, rdtsc() + g_tsc_deadline_per_tick);

    apic_eoi();
    if (c->id == 0)
        timer_ticks++;
    c->ticks++;
}

/* Measure the real tick->ns conversion factor against the PIT once IRQs are
   live. We cannot assume each timer ISR firing is exactly 1 ms of real time:
   the APIC timer's actual period depends on the bus clock / divider and can
   be several percent off the nominal 1 ms (observed ~10% slow here), and the
   pre-IRQ raw_ticks_per_ms estimate is only used to pick the reload count.
   So count ISR firings over a PIT reference gate and derive the true ratio.
   Must be called after apic_timer_start() and hal_cpu_irq_enable(). */
void apic_calibrate_post_irq(void)
{
    /* 8 back-to-back PIT channel-2 windows, 50 ms each: ~400 ms baseline.
       CAL_WIN_MS must keep the 16-bit PIT count <= 65535 (~54.9 ms max). */
    enum { CAL_WINDOWS = 8, CAL_WIN_MS = 50 };
    const uint16_t cal_count = (uint16_t)((PIT_HZ * CAL_WIN_MS) / 1000);

    uint64_t t0 = timer_ticks;

    for (int i = 0; i < CAL_WINDOWS; i++) {
        /* Mode 0 (one-shot), lsb+msb. Toggle the gate low, program the
           count, then raise the gate to start counting — same pattern as
           the early calibration and clock.c. Programming a fresh count
           while the gate simply stays high does not reliably restart the
           channel (OUT never falls/rises again), which hung boot right
           after "APIC: tick" on both QEMU and real hardware. */
        uint8_t ctl = inb(PIT_CTL);
        outb(PIT_CTL, (uint8_t)(ctl & 0xFC));        /* gate low, speaker off */
        outb(PIT_CMD, 0xB0);
        outb(PIT_CH2_DATA, (uint8_t)(cal_count & 0xFF));
        outb(PIT_CH2_DATA, (uint8_t)(cal_count >> 8));
        outb(PIT_CTL, (uint8_t)((ctl & 0xFC) | 0x01)); /* gate high: counting starts */
        /* Bounded poll: PIT ch2 OUT not rising (firmware/hardware state)
           must not hang boot here; fall through with whatever ticks were
           counted (the ticks==0 guard below handles the degenerate case). */
        uint32_t guard = 0;
        while (!(inb(PIT_CTL) & 0x20) && ++guard < 5000000u)
            hal_cpu_pause();
        outb(PIT_CTL, ctl);
        if (guard >= 5000000u)
            break;
    }

    uint64_t t1 = timer_ticks;
    uint64_t ticks = t1 - t0;
    if (ticks == 0)
        ticks = 1;

    uint64_t real_ns = (uint64_t)CAL_WINDOWS * CAL_WIN_MS * 1000000ULL;
    ns_per_tick_scaled = (real_ns << 20) / ticks;

    /* ticks_per_ms no longer drives the reload (the timer is already running
       at that count); keep it as the ISR-firings-per-ms accounting rate. */
    ticks_per_ms = 1;

    printk("APIC: post-irq calibrate: %lu ISR ticks in %lu ms => %lu ns/tick (scaled %lu)\n",
           (unsigned long)ticks,
           (unsigned long)(CAL_WINDOWS * CAL_WIN_MS),
           (unsigned long)(ns_per_tick_scaled >> 20),
           (unsigned long)ns_per_tick_scaled);
}

/* Calibrate the APIC timer against PIT channel 2 (early boot, pre-IRQ).
   This gives ticks_per_ms in raw APIC bus cycles, used only to set the
   apic_timer_start reload value so the periodic timer fires at ~1 ms.
   The ns_per_tick conversion is NOT set here — apic_calibrate_post_irq()
   does that accurately after IRQs are live. */
static void apic_calibrate(void)
{
    /* Ensure PIT OUT starts low: gate off then on. */
    uint8_t ctl = inb(PIT_CTL);
    outb(PIT_CTL, (ctl & 0xFE));               /* gate off */
    outb(PIT_CTL, (ctl & 0xFC) | 0x01);        /* gate on, speaker off */

    /* Program PIT channel 2: mode 0 (one-shot), lsb+msb, binary. */
    outb(PIT_CMD, 0xB0);
    outb(PIT_CH2_DATA, (uint8_t)(PIT_CALIB_COUNT & 0xFF));
    outb(PIT_CH2_DATA, (uint8_t)(PIT_CALIB_COUNT >> 8));

    /* Set APIC timer to one-shot masked, divisor 16, max count. */
    apic_write(APIC_OFFSET_TIMER_DIV, APIC_TIMER_DIV16);
    apic_write(APIC_OFFSET_LVT_TIMER, 0x20 | APIC_LVT_MASKED);
    apic_write(APIC_OFFSET_TIMER_INIT, 0xFFFFFFFFU);

    /* Wait for PIT OUT to go high (bit 5 of port 0x61), bounded so a
       silent PIT cannot hang early boot; elapsed reads as a short window
       and the zero-check below applies the fallback rate. */
    uint32_t pit_guard = 0;
    while ((inb(PIT_CTL) & 0x20) == 0 && ++pit_guard < 5000000u)
        ;

    uint32_t remain  = apic_read(APIC_OFFSET_TIMER_CUR);
    uint32_t elapsed = 0xFFFFFFFFU - remain;

    /* Raw APIC bus ticks per ms — used only for apic_timer_start reload. */
    uint64_t raw_ticks_per_ms = (uint64_t)elapsed / PIT_CALIBRATE_MS;
    if (raw_ticks_per_ms == 0)
        raw_ticks_per_ms = 100000; /* fallback: ~100 MHz bus */

    /* Store in ticks_per_ms temporarily; post-irq calibration overwrites it. */
    ticks_per_ms = raw_ticks_per_ms;
    /* ns_per_tick_scaled stays 0 until apic_calibrate_post_irq(). */
    ns_per_tick_scaled = 0;

    printk("APIC: pre-irq calibration: raw %lu APIC ticks/ms\n",
           (unsigned long)raw_ticks_per_ms);
}

/* Program the calling CPU's timer from g_timer_reload / TSC-deadline
   availability. Divider and initial count go last (per the OSDev APIC
   timer guidance: programming INITCNT before the LVT can leave some
   hardware with a running counter that never interrupts). */
static void apic_program_timer(struct cpu *cpu)
{
    uint32_t reload = g_timer_reload ? g_timer_reload
                                     : (uint32_t)ticks_per_ms;
    int use_deadline = (cpu->features & CPU_FEAT_TSC_DEADLINE) &&
                       cpu->tsc_hz != 0;

    apic_write(APIC_OFFSET_TIMER_DIV, APIC_TIMER_DIV16);
    if (use_deadline)
    {
        uint64_t per_tick = cpu->tsc_hz / 1000;
        if (per_tick < 1000)
            per_tick = 1000;
        g_tsc_deadline_per_tick = per_tick;
        apic_write(APIC_OFFSET_LVT_TIMER,
                   APIC_VECTOR_TIMER | APIC_LVT_TSC_DEADLINE);
        wrmsr(IA32_TSC_DEADLINE_MSR, rdtsc() + per_tick);
    }
    else
    {
        g_tsc_deadline_per_tick = 0;
        apic_write(APIC_OFFSET_LVT_TIMER,
                   APIC_VECTOR_TIMER | APIC_LVT_PERIODIC);
        apic_write(APIC_OFFSET_TIMER_INIT, reload);
    }
}

/* Start the periodic local APIC timer.  count is in APIC bus cycles
   (divisor 16).  Pass 0 to use the calibrated 1 ms period. */
void apic_timer_start(uint32_t count)
{
    if (count)
        g_timer_reload = count;
    else if (ticks_per_ms)
        g_timer_reload = (uint32_t)ticks_per_ms;
    apic_program_timer(cpu_current());
}

void apic_cpu_init(struct cpu *cpu)
{
    uint64_t apic_msr = rdmsr(IA32_APIC_BASE_MSR);

    apic_msr |= (1ULL << 11); /* software enable */
    if (g_x2apic_wanted)
        apic_msr |= (1ULL << 10); /* x2APIC mode (EXT) */
    wrmsr(IA32_APIC_BASE_MSR, apic_msr);
    if (g_x2apic_wanted)
        s_x2_hw = 1;

    /* Quiesce every LVT, then route the error LVT to its handler vector.
       Delivering an error we never service would wedge the ESR. */
    apic_write(APIC_OFFSET_LVT_TIMER, APIC_LVT_MASKED);
    apic_write(APIC_OFFSET_LVT_PERF, APIC_LVT_MASKED);
    apic_write(APIC_OFFSET_LVT_LINT0, APIC_LVT_MASKED);
    apic_write(APIC_OFFSET_LVT_LINT1, APIC_LVT_MASKED);
    apic_write(APIC_OFFSET_LVT_ERROR, APIC_VECTOR_ERROR);

    /* Flat destination model: DFR=0xFFFFFFFF (flat), LDR holds this
       CPU's one-hot logical destination (bit cpu->id of the top byte).
       In x2APIC mode DFR/LDR are reserved MSRs (writes #GP), and
       delivery is by full APIC ID anyway - skip both there. */
    if (!g_x2apic_wanted)
    {
        apic_write(APIC_OFFSET_DFR, 0xFFFFFFFFU);
        uint32_t ldr_mask = cpu->id < 8 ? (1U << cpu->id) : 0xFFU;
        apic_write(APIC_OFFSET_LDR,
                   (apic_read(APIC_OFFSET_LDR) & 0x00FFFFFFU) |
                   (ldr_mask << 24));
    }

    apic_write(APIC_OFFSET_TPR, 0);
    apic_write(APIC_OFFSET_SPURIOUS, 0xFF | APIC_SPURIOUS_ENABLE);
    (void)apic_read(APIC_OFFSET_SPURIOUS);

    apic_program_timer(cpu);

    /* Per-CPU machine-check enable (no-op without MCA). */
    mce_cpu_init(cpu);
}

void apic_init(void)
{
    timer_ticks = 0;
    ns_per_tick_scaled = 0;
    ticks_per_ms = 0;
    g_timer_reload = 0;
    g_tsc_deadline_per_tick = 0;
    s_x2_hw = 0;
    g_x2apic_wanted = cpu_want_x2apic();

    uintptr_t apic_phys = rdmsr(IA32_APIC_BASE_MSR) & 0xFFFFFF000ULL;
    printk("APIC: base=0x%lx mode=%s\n", (unsigned long)apic_phys,
           g_x2apic_wanted ? "x2APIC" : "xAPIC");

    if (apic_phys == 0)
        apic_phys = APIC_DEFAULT_BASE;

    /* Map before any x2APIC enable: MMIO works while still in xAPIC mode
       and calibration below runs through it. */
    apic_base = (volatile uint32_t *)hal_mmio_map_phys(apic_phys, 0x1000);

    /* Mask legacy PIC — we use APIC exclusively. */
    __asm__ volatile("outb %0, %1" : : "a"((uint8_t)0xFF), "d"((uint16_t)0xA1));
    __asm__ volatile("outb %0, %1" : : "a"((uint8_t)0xFF), "d"((uint16_t)0x21));

    apic_calibrate();
    apic_cpu_init(cpu_current());

    printk("APIC: init complete (timer %s)\n",
           g_tsc_deadline_per_tick ? "TSC-deadline" : "periodic");
}

uint64_t apic_get_ticks(void)
{
    return timer_ticks;
}

uint64_t apic_get_ticks_per_ms(void)
{
    return ticks_per_ms;
}

/* Convert a raw tick count to nanoseconds using the calibrated ratio.
   (ticks * ns_per_tick_scaled) >> 20 overflows once ticks reaches ~2^24
   (about 4.9 h at 1 kHz), so split the count instead: the high part is
   multiplied exactly, the low 20-bit part cannot overflow. */
uint64_t apic_ticks_to_ns(uint64_t ticks)
{
    uint64_t hi = ticks >> 20, lo = ticks & 0xFFFFF;
    return hi * ns_per_tick_scaled + ((lo * ns_per_tick_scaled) >> 20);
}

/* ---- IPI helpers ---- */

static void apic_wait_delivery(void)
{
    uint32_t guard = 1000000;
    while ((apic_read(APIC_OFFSET_ICR_LO) & (1u << 12)) && --guard)
        hal_cpu_pause();
}

static spinlock_t s_icr_lock = SPINLOCK_INIT;

static void apic_icr_write(uint32_t dest, uint32_t lo)
{
    if (s_x2_hw)
    {
        wrmsr(0x830, (((uint64_t)dest) << 32) | lo);
    }
    else
    {
        /* Serialize hi+lo: an IRQ-nested IPI between the two writes
           would dispatch the outer write's low word to the nested
           destination (wrong CPU/vector, possibly a lost completion
           spin in smp_call_function). x2APIC is a single MSR write. */
        unsigned long flags = spin_lock_irq(&s_icr_lock);
        apic_write(APIC_OFFSET_ICR_HI, dest << 24);
        apic_write(APIC_OFFSET_ICR_LO, lo);
        spin_unlock_irq(&s_icr_lock, flags);
    }
    apic_wait_delivery();
}

void apic_send_ipi(uint32_t apic_id, uint8_t vector)
{
    /* Fixed delivery (0<<8), physical mode (0<<11), level assert (1<<14)
       so the IPI is not dropped as a deasserted level edge. */
    apic_icr_write(apic_id, vector | (1u << 14));
}

void apic_send_ipi_all_but_self(uint8_t vector)
{
    if (s_x2_hw)
    {
        wrmsr(0x830, (2ULL << 18) | vector | (1u << 14));
    }
    else
    {
        apic_write(APIC_OFFSET_ICR_HI, 0);
        apic_write(APIC_OFFSET_ICR_LO, vector | (2u << 18) | (1u << 14));
    }
    apic_wait_delivery();
}

void apic_send_init_assert(uint32_t apic_id)
{
    /* INIT assert (delivery 101<<8, level, trigger), per SDM 10.6.
       The caller must wait the required 10 ms after this before
       deasserting INIT. */
    apic_write(APIC_OFFSET_ESR, 0);
    apic_icr_write(apic_id, 0x0000C500u);
}

void apic_send_init_deassert(uint32_t apic_id)
{
    /* INIT deassert (level bit clear). */
    apic_icr_write(apic_id, 0x00008500u);
}

void apic_send_sipi(uint32_t apic_id, uint8_t vector)
{
    /* vector is the trampoline page number (phys >> 12). */
    apic_icr_write(apic_id, 0x00000600u | vector);
}
