#include "bugcheck.h"
#include "cpu.h"
#include "smp.h"
#include "apic.h"
#include "string.h"
#include "arch_mmu.h"
#include "hal/cshim.h"
#include "acpi.h"
#include "debugmode.h"

/* Bugcheck entry point and terminal sequence.
 *
 *   capture -> serial marker -> kernel CR3 -> stop other CPUs (bounded)
 *           -> full serial report -> screen (PR3) -> halt
 *
 * Secondary faults during any of this land back in bugcheck_fatal /
 * bugcheck_from_exception with s_active already set: the re-entry path
 * emits one line and halts in place, never recursing into capture or
 * reporting. */

static struct bugcheck_ctx s_ctx;
static volatile int s_active;

int bugcheck_active(void)
{
    return s_active;
}

const struct bugcheck_ctx *bugcheck_last_ctx(void)
{
    return &s_ctx;
}

static uint64_t bc_rdtsc(void)
{
    uint32_t lo, hi;
    __asm__ volatile("rdtsc" : "=a"(lo), "=d"(hi));
    return ((uint64_t)hi << 32) | lo;
}

static void bc_halt_forever(void) __attribute__((noreturn));
static void bc_halt_forever(void)
{
    hal_cpu_irq_disable();
    for (;;)
        hal_cpu_halt();
}

/* Claim the bugcheck. Returns 1 if this CPU won (and must run the
 * sequence), 0 if a bugcheck is already in progress (re-entry). */
static int bc_claim(void)
{
    return !__atomic_exchange_n(&s_active, 1, __ATOMIC_ACQ_REL);
}

static void bc_secondary_fault(uint32_t code)
{
    bc_format(bugcheck_serial_putc, 0,
              "\n*** SECONDARY FAULT DURING BUGCHECK code=0x%08X ***\n",
              (unsigned)code);
    bc_halt_forever();
}

/* Ask every other online CPU to stop (IPI_VECTOR_STOP -> ack + hlt).
 * Bounded: a CPU wedged with interrupts off will never ack; log and
 * move on instead of waiting forever. */
static void bc_stop_other_cpus(void)
{
    struct cpu *me = cpu_current();
    uint32_t n = cpu_count();
    if (!me || n <= 1)
        return;

    int any = 0;
    for (uint32_t i = 0; i < n; i++) {
        if (i == me->id)
            continue;
        if (cpu_is_online(i)) {
            __atomic_store_n(&g_cpus[i].bugcheck_ack, 0, __ATOMIC_RELAXED);
            any = 1;
        }
    }
    if (!any)
        return;

    apic_send_ipi_all_but_self(IPI_VECTOR_STOP);

    uint64_t hz = me->tsc_hz ? me->tsc_hz : 2000000000ULL;
    uint64_t deadline = bc_rdtsc() + (hz / 200); /* ~200 ms */
    for (;;) {
        int all = 1;
        for (uint32_t i = 0; i < n; i++) {
            if (i == me->id || !cpu_is_online(i))
                continue;
            if (!__atomic_load_n(&g_cpus[i].bugcheck_ack, __ATOMIC_ACQUIRE)) {
                all = 0;
                break;
            }
        }
        if (all)
            return;
        if ((int64_t)(bc_rdtsc() - deadline) >= 0) {
            bc_format(bugcheck_serial_putc, 0,
                      "bugcheck: a CPU did not ack stop within bound; "
                      "continuing without it\n");
            return;
        }
        hal_cpu_pause();
    }
}

static void bugcheck_enter(void) __attribute__((noreturn));
static void bugcheck_enter(void)
{
    hal_cpu_irq_disable();

    /* Kernel mappings live in the shared half of every root, so loading
     * the kernel CR3 here is safe from any context and guarantees the
     * report/render paths can touch kernel addresses even when the fault
     * happened on a user root. CR3 was already captured for the report. */
    struct mmu_root *kroot = mmu_kernel_root();
    if (kroot)
        mmu_switch(kroot);

    bc_format(bugcheck_serial_putc, 0,
              "\n*** AXIOME KERNEL BUGCHECK code=0x%08X vector=%d ***\n",
              (unsigned)s_ctx.code, s_ctx.vector);

    bc_stop_other_cpus();

    if (!s_ctx.skip_stack_walk)
        s_ctx.nr_stack_frames =
            bugcheck_walk_stack(s_ctx.rip, s_ctx.rbp, s_ctx.rsp,
                                s_ctx.stack_frames, BUGCHECK_MAX_FRAMES);

    bugcheck_serial_report(&s_ctx);

    /* Crash dump to the axfs2 root before anything user-visible relies
     * on the screen: best-effort (trylock-guarded inside). The write
     * path may block on the block-device mutex, which is only safe with
     * IRQs (and thus the scheduler/timer) live -- re-enable them for
     * the dump window, then stop the world again. Other CPUs are
     * already halted; threads on this CPU may run during dump sleeps,
     * which is harmless: the captured context is static. */
    bc_format(bugcheck_serial_putc, 0, "bugcheck: writing crash dump...\n");
    hal_cpu_irq_enable();
    bugcheck_dump_to_file(&s_ctx);
    hal_cpu_irq_disable();

#ifdef CONFIG_GFX
    bugcheck_render_screen(&s_ctx);
#else
    bc_format(bugcheck_serial_putc, 0,
              "bugcheck: on-screen renderer disabled (CONFIG_GFX=n)\n");
#endif

    if (kernel_bugcheck_restart()) {
        int delay = kernel_bugcheck_restart_delay_sec();
        bc_format(bugcheck_serial_putc, 0,
                  "bugcheck: system will restart in %d s\n", delay);
        uint64_t hz = cpu_current()->tsc_hz ? cpu_current()->tsc_hz
                                            : 2000000000ULL;
        for (int sec = delay; sec > 0; sec--) {
            uint64_t deadline = bc_rdtsc() + hz;
            while ((int64_t)(bc_rdtsc() - deadline) < 0)
                hal_cpu_pause();
            if (sec > 1)
                bc_format(bugcheck_serial_putc, 0,
                          "bugcheck: restarting in %d s\n", sec - 1);
        }
        bc_format(bugcheck_serial_putc, 0,
                  "bugcheck: restarting now\n");
        acpi_reboot(); /* never returns on success paths */
    }

    bc_halt_forever();
}

void bugcheck_fatal(uint32_t code, const char *msg, const char *subsystem,
                    const char *component)
{
    if (!bc_claim())
        bc_secondary_fault(code);

    memset(&s_ctx, 0, sizeof(s_ctx));
    s_ctx.code = code;
    s_ctx.vector = -1;
    s_ctx.rip = (uint64_t)(uintptr_t)__builtin_return_address(0);
    s_ctx.rbp = (uint64_t)(uintptr_t)__builtin_frame_address(0);
    __asm__ volatile("mov %%rsp, %0" : "=r"(s_ctx.rsp));
    bugcheck_copy_text(s_ctx.message, sizeof(s_ctx.message), msg);
    bugcheck_copy_text(s_ctx.subsystem, sizeof(s_ctx.subsystem), subsystem);
    bugcheck_copy_text(s_ctx.component, sizeof(s_ctx.component), component);
    bugcheck_capture_common(&s_ctx);
    if (s_ctx.subsystem[0] == '\0') {
        const char *sym = bugcheck_symbol_at(s_ctx.rip, 0);
        if (sym)
            bugcheck_copy_text(s_ctx.subsystem, sizeof(s_ctx.subsystem),
                               bugcheck_subsystem_of(sym));
    }

    bugcheck_enter();
}

void bugcheck_from_exception(struct isr_frame *frame, const char *name)
{
    bugcheck_from_exception_ex(
        frame, name, bugcheck_code_for_vector((int)frame->int_no));
}

void bugcheck_from_exception_ex(struct isr_frame *frame, const char *name,
                                uint32_t code)
{
    if (!bc_claim())
        bc_secondary_fault(code);

    memset(&s_ctx, 0, sizeof(s_ctx));
    s_ctx.code = code;
    s_ctx.from_exception = 1;
    bugcheck_capture_frame(&s_ctx, frame);
    bugcheck_copy_text(s_ctx.message, sizeof(s_ctx.message),
                       name ? name : bugcheck_exception_name(s_ctx.vector));
    bugcheck_copy_text(s_ctx.subsystem, sizeof(s_ctx.subsystem), "arch");
    bugcheck_copy_text(s_ctx.component, sizeof(s_ctx.component),
                       "exception");
    if (s_ctx.vector == 8)
        s_ctx.skip_stack_walk = 1; /* IST stack: registers only */
    bugcheck_capture_common(&s_ctx);
    {
        const char *sym = bugcheck_symbol_at(s_ctx.rip, 0);
        if (sym) {
            bugcheck_copy_text(s_ctx.subsystem, sizeof(s_ctx.subsystem),
                               bugcheck_subsystem_of(sym));
            bugcheck_copy_text(s_ctx.component, sizeof(s_ctx.component), sym);
        }
    }
    /* CR2 is only architecturally meaningful for #PF, but capturing the
     * raw register is still the best post-mortem evidence available. */
    s_ctx.fault_addr = s_ctx.cr2;

    bugcheck_enter();
}
