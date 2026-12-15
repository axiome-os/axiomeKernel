#include "bugcheck.h"
#include "serial.h"
#include "printk.h"
#include "hal/cshim.h"

/* Emergency serial output.
 *
 * Bypasses printk entirely (its spinlock may be held by the faulting
 * context, and fb_flush underneath it may call back into drivers).
 * Port I/O with a bounded THRE wait: a wedged/absent UART must never
 * spin the bugcheck handler forever, and an uninitialised UART reads
 * back 0xFF on real hardware which satisfies the wait immediately. */

#define BC_SERIAL_SPIN 200000u

void bugcheck_serial_putc(void *arg, char c)
{
    (void)arg;
    uint16_t base = (uint16_t)COM1;
    if (c == '\n') {
        uint32_t spin = BC_SERIAL_SPIN;
        while (!(hal_port_in8(base + 5) & 0x20) && --spin)
            hal_cpu_pause();
        hal_port_out8(base, '\r');
    }
    uint32_t spin = BC_SERIAL_SPIN;
    while (!(hal_port_in8(base + 5) & 0x20) && --spin)
        hal_cpu_pause();
    hal_port_out8(base, (uint8_t)c);
}

/* Current report sink (serial normally; a memory buffer for dumps).
 * Single-threaded by construction: bugcheck runs on one stopped CPU. */
static bc_putc_fn s_putc;
static void *s_arg;

/* Dump the tail of the kernel log ring between markers. Lockless on
 * purpose: klog_ring_snapshot tolerates a torn tail, which is fine for
 * post-mortem logs and impossible to avoid without the (possibly held)
 * printk lock. */
static void dump_log_ring(void)
{
    static char buf[8192];
    size_t len = 0;
    klog_ring_snapshot(buf, sizeof(buf), &len);
    bc_format(s_putc, s_arg, "--- kernel log tail (%lu bytes) ---\n",
              (unsigned long)len);
    for (size_t i = 0; i < len; i++)
        s_putc(s_arg, buf[i]);
    if (len == 0 || buf[len - 1] != '\n')
        s_putc(s_arg, '\n');
    bc_format(s_putc, s_arg, "--- end kernel log tail ---\n");
}

static void report_impl(const struct bugcheck_ctx *ctx)
{
    bc_format(s_putc, s_arg,
              "\n"
              "============================================================\n"
              "AXIOME KERNEL BUGCHECK  code=0x%08X\n"
              "============================================================\n"
              "Message:    %s\n"
              "Subsystem:  %s\n"
              "Component:  %s\n"
              "Vector:     %d  err_code=0x%lx  from_exception=%d user=%d\n"
              "RIP=%p  RSP=0x%lx  RBP=0x%lx  RFLAGS=0x%lx  CS=0x%lx SS=0x%lx\n"
              "CR0=0x%lx  CR2=0x%lx  CR3=0x%lx  CR4=0x%lx\n"
              "FaultAddr:  0x%lx\n"
              "CPU:        id=%u apic=%u  TSC=0x%lx  preempt=%d\n"
              "Thread:     pid=%d name=%s\n",
              (unsigned)ctx->code, ctx->message, ctx->subsystem,
              ctx->component, ctx->vector,
              (unsigned long)ctx->err_code, ctx->from_exception,
              ctx->user_mode, (void *)(uintptr_t)ctx->rip,
              (unsigned long)ctx->rsp, (unsigned long)ctx->rbp,
              (unsigned long)ctx->rflags, (unsigned long)ctx->cs,
              (unsigned long)ctx->ss, (unsigned long)ctx->cr0,
              (unsigned long)ctx->cr2, (unsigned long)ctx->cr3,
              (unsigned long)ctx->cr4, (unsigned long)ctx->fault_addr,
              (unsigned)ctx->cpu_id, (unsigned)ctx->apic_id,
              (unsigned long)ctx->tsc, ctx->preempt_count, ctx->pid,
              ctx->thread_name);
    bc_format(s_putc, s_arg,
              "RAX=0x%lx RCX=0x%lx RDX=0x%lx RBX=0x%lx\n"
              "RSI=0x%lx RDI=0x%lx RBP=0x%lx\n"
              "R8 =0x%lx R9 =0x%lx R10=0x%lx R11=0x%lx\n"
              "R12=0x%lx R13=0x%lx R14=0x%lx R15=0x%lx\n",
              (unsigned long)ctx->rax, (unsigned long)ctx->rcx,
              (unsigned long)ctx->rdx, (unsigned long)ctx->rbx,
              (unsigned long)ctx->rsi, (unsigned long)ctx->rdi,
              (unsigned long)ctx->rbp, (unsigned long)ctx->r8,
              (unsigned long)ctx->r9, (unsigned long)ctx->r10,
              (unsigned long)ctx->r11, (unsigned long)ctx->r12,
              (unsigned long)ctx->r13, (unsigned long)ctx->r14,
              (unsigned long)ctx->r15);
    if (ctx->nr_stack_frames > 0) {
        bc_format(s_putc, s_arg, "Stack trace:\n");
        for (int i = 0; i < ctx->nr_stack_frames; i++) {
            uint64_t off = 0;
            const char *sym = bugcheck_symbol_at(ctx->stack_frames[i], &off);
            if (sym)
                bc_format(s_putc, s_arg, "  #%d 0x%lx %s+0x%lx\n",
                          i, (unsigned long)ctx->stack_frames[i], sym,
                          (unsigned long)off);
            else
                bc_format(s_putc, s_arg, "  #%d 0x%lx\n", i,
                          (unsigned long)ctx->stack_frames[i]);
        }
    }
    dump_log_ring();
    bc_format(s_putc, s_arg,
              "SYSTEM STATE: HALTED (bugcheck 0x%08X)\n"
              "============================================================\n",
              (unsigned)ctx->code);
}

void bugcheck_serial_report(const struct bugcheck_ctx *ctx)
{
    s_putc = bugcheck_serial_putc;
    s_arg = 0;
    report_impl(ctx);
}

void bugcheck_report_to(const struct bugcheck_ctx *ctx, bc_putc_fn putc,
                        void *arg)
{
    s_putc = putc;
    s_arg = arg;
    report_impl(ctx);
}
