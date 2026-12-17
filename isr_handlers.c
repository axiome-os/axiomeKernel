#include "idt.h"
#include "printk.h"
#include "apic.h"
#include "keyboard.h"
#include "mouse.h"
#include "serial.h"
#include "tty.h"
#include "vmm.h"
#include "pmm.h"
#include "sched.h"
#include "signal.h"
#include "string.h"
#include "hal/cshim.h"
#include "cpu.h"
#include "smp.h"
#include "bugcheck/bugcheck.h"
#include "bugcheck/fault_classify.h"
#include "mce.h"

void isr_handler(struct isr_frame *frame)
{
    if (frame->int_no == 7)
    {
        /* #NM: lazy FPU - load current thread's saved state, clear TS,
           and let iretq re-execute the faulting FPU instruction. */
        sched_fpu_ensure();
        return;
    }
    if (frame->int_no < 32)
    {
        int user = (frame->cs & 3) != 0;
        struct thread *cur = sched_current();
        unsigned long cr2 = (frame->int_no == 14)
                                ? (unsigned long)hal_cpu_fault_address()
                                : 0;
        int in_ustack = 0;
        if (frame->int_no == 14 && user && cur)
            in_ustack = cr2 >= cur->ustack_base && cr2 < cur->ustack_top;

        /* Machine checks get MCA decoding first (corrected errors and
         * poisoned user pages resume/kill-thread; only kernel-owned
         * uncorrectable errors bugcheck, with the MCE code). */
        if (frame->int_no == 18 && mce_enabled())
        {
            if (mce_handle(frame) == MCE_RESUME)
                return;
            bugcheck_from_exception_ex(frame, "Machine Check",
                                       AX_BUGCHECK_MEMORY_ERROR);
        }

        struct fault_decision dec = fault_classify((int)frame->int_no, user,
                                                   in_ustack, cur != 0);
        const char *name = bugcheck_exception_name((int)frame->int_no);

        if (dec.action == FAULT_GROW_STACK)
        {
            /* Demand-paged user stack growth, silently. */
            uint64_t page = cr2 & ~0xFFFULL;
            uint64_t phys = (uint64_t)pmm_alloc_frame();
            if (phys)
            {
                /* New stack pages must read as zero; the frame allocator
                 * does not clear memory. The kernel runs identity-mapped,
                 * so clear the physical frame. */
                memset((void *)(uintptr_t)phys, 0, PAGE_SIZE);
                if (vmm_map_page_in(cur->mmu, page, phys,
                                    MMU_USER | MMU_WRITE | MMU_NX) == 0)
                {
                    return;
                }
                pmm_free_frame((void *)phys);
            }
            /* Allocation/mapping failed: fall through to SIGSEGV. */
            dec.action = FAULT_SIGNAL;
            dec.signal = SIGSEGV;
        }

        if (dec.action == FAULT_SIGNAL)
        {
            /* User fault in a live thread: deliver the matching signal.
             * A handler rewrites the frame and iret resumes there;
             * default disposition exits inside the delivery helper;
             * masked falls back to exit here. */
            printk("\n!!! EXCEPTION: %s (%d) user sig=%d RIP=0x%lx err=0x%lx cur=%s\n",
                   name, (int)frame->int_no, dec.signal, frame->rip,
                   frame->err_code, cur ? cur->name : "?");
            if (kernel_raise_fault_signal(cur, frame, dec.signal))
                return;
            sched_exit(128 + dec.signal);
        }

        /* Kernel-mode fault (or a user frame with no live thread, or a
         * system exception): unrecoverable. Bugcheck captures the frame,
         * emits the full serial report, stops other CPUs in a bounded
         * wait, and halts. Never returns. */
        bugcheck_from_exception(frame, name);
    }
    else if (frame->int_no >= 0x20)
    {
        /* Device interrupts: dispatch through the HAL so handlers are
           registered centrally (see isr_init) and the APIC/IOAPIC wiring
           stays behind the HAL interface. The raw frame is passed along so a
           handler can tell whether user mode was interrupted. */
        hal_irq_dispatch((int)frame->int_no, (void *)frame);
    }
}

/* HAL device-vector wrappers. Timer and the PS/2 / serial devices keep the
   exact EOI ordering of the old hardcoded dispatch. */

static void timer_irq_wrapper(void *ctx, void *frame)
{
    (void)ctx;    apic_timer_tick();
    sched_tick();
    /* Deliver pending signals to a user-mode process interrupted by the timer
       (SIGINT/SIGKILL must break a CPU-bound loop that makes no syscalls;
       issue #30). kernel_deliver_signals_user inspects the frame's CS to only
       touch genuine user-mode interrupts. */
    kernel_deliver_signals_user(frame);
    {
        struct thread *cur = sched_current();
        if (cur && !cpu_preempt_disabled()) {
            if (cur->state == THREAD_BLOCKED && cur->blocked_on &&
                strcmp(cur->blocked_on, "quota") == 0)
                /* sched_tick parked the interrupted thread (CPU quota
                 * exhaustion): switch away without sched_yield, which
                 * would resurrect it to READY. Resumes here when the
                 * sleeper wake makes it READY again. Only the quota
                 * stamp qualifies: prepare-then-check waits (waitpid,
                 tty/pipe reads, mutex) also set BLOCKED while the
                 thread is still running its predicate check, and
                 suspending those here loses the wakeup its own path
                 is already acting on (observed: sh stuck BLOCKED in
                 sys_waitpid after reaping a child). */
                sched_suspend_preblocked_irq();
            else if (cur->quantum <= 0 || cpu_current()->need_reschedule)
                sched_yield_irq();
        }
    }
}

static void kbd_irq_wrapper(void *ctx, void *frame)
{
    (void)ctx; (void)frame;
    keyboard_irq_handler();
    hal_irq_eoi();
}

static void mouse_irq_wrapper(void *ctx, void *frame)
{
    (void)ctx; (void)frame;
    mouse_irq_handler();
    hal_irq_eoi();
}

static void serial_irq_wrapper(void *ctx, void *frame)
{
    (void)ctx; (void)frame;
    serial_irq_handler();
    hal_irq_eoi();
}

static void apic_error_wrapper(void *ctx, void *frame)
{
    (void)ctx; (void)frame;
    apic_error_handler(); /* reads ESR twice, sends EOI */
}

void isr_init(void)
{
    extern void isr0(void), isr1(void), isr2(void), isr3(void);
    extern void isr4(void), isr5(void), isr6(void), isr7(void);
    extern void isr8(void), isr9(void), isr10(void), isr11(void);
    extern void isr12(void), isr13(void), isr14(void), isr15(void);
    extern void isr16(void), isr17(void), isr18(void), isr19(void);
    extern void isr20(void), isr21(void), isr22(void), isr23(void);
    extern void isr24(void), isr25(void), isr26(void), isr27(void);
    extern void isr28(void), isr29(void), isr30(void), isr31(void);

    extern void isr_timer(void);
    extern void isr_kbd(void);
    extern void isr_mouse(void);
    extern void isr_serial(void);
    extern void isr_ipi_resched(void), isr_ipi_tlb(void);
    extern void isr_ipi_call(void), isr_ipi_stop(void);
    extern void isr_apic_err(void);
    extern void isr_pci_irq0(void), isr_pci_irq1(void);
    extern void isr_pci_irq2(void), isr_pci_irq3(void);
    extern void isr_pci_irq4(void), isr_pci_irq5(void);
    extern void isr_pci_irq6(void), isr_pci_irq7(void);
    extern void isr_pci_irq8(void), isr_pci_irq9(void);
    extern void isr_pci_irq10(void), isr_pci_irq11(void);
    extern void isr_pci_irq12(void), isr_pci_irq13(void);
    extern void isr_pci_irq14(void), isr_pci_irq15(void);

    uintptr_t handlers[32] = {
        (uintptr_t)isr0,  (uintptr_t)isr1,  (uintptr_t)isr2,  (uintptr_t)isr3,
        (uintptr_t)isr4,  (uintptr_t)isr5,  (uintptr_t)isr6,  (uintptr_t)isr7,
        (uintptr_t)isr8,  (uintptr_t)isr9,  (uintptr_t)isr10, (uintptr_t)isr11,
        (uintptr_t)isr12, (uintptr_t)isr13, (uintptr_t)isr14, (uintptr_t)isr15,
        (uintptr_t)isr16, (uintptr_t)isr17, (uintptr_t)isr18, (uintptr_t)isr19,
        (uintptr_t)isr20, (uintptr_t)isr21, (uintptr_t)isr22, (uintptr_t)isr23,
        (uintptr_t)isr24, (uintptr_t)isr25, (uintptr_t)isr26, (uintptr_t)isr27,
        (uintptr_t)isr28, (uintptr_t)isr29, (uintptr_t)isr30, (uintptr_t)isr31,
    };

    for (int i = 0; i < 32; i++)
    {
        uint8_t flags = 0x8E;
        uint8_t ist = 0;
        if (i == 8)
            ist = 1;
        idt_set_gate(i, handlers[i], flags, ist);
    }

    idt_set_gate(0x20, (uintptr_t)isr_timer, 0x8E, 0);
    idt_set_gate(0x21, (uintptr_t)isr_kbd, 0x8E, 0);
    idt_set_gate(0x22, (uintptr_t)isr_mouse, 0x8E, 0);
    idt_set_gate(0x24, (uintptr_t)isr_serial, 0x8E, 0);
    uintptr_t pci_irq_stubs[16] = {
        (uintptr_t)isr_pci_irq0, (uintptr_t)isr_pci_irq1,
        (uintptr_t)isr_pci_irq2, (uintptr_t)isr_pci_irq3,
        (uintptr_t)isr_pci_irq4, (uintptr_t)isr_pci_irq5,
        (uintptr_t)isr_pci_irq6, (uintptr_t)isr_pci_irq7,
        (uintptr_t)isr_pci_irq8, (uintptr_t)isr_pci_irq9,
        (uintptr_t)isr_pci_irq10, (uintptr_t)isr_pci_irq11,
        (uintptr_t)isr_pci_irq12, (uintptr_t)isr_pci_irq13,
        (uintptr_t)isr_pci_irq14, (uintptr_t)isr_pci_irq15
    };
    for (int irq = 0; irq < 16; irq++)
        idt_set_gate((uint8_t)(0x50 + irq), pci_irq_stubs[irq], 0x8E, 0);
    idt_set_gate(IPI_VECTOR_RESCHEDULE, (uintptr_t)isr_ipi_resched, 0x8E, 0);
    idt_set_gate(IPI_VECTOR_TLB, (uintptr_t)isr_ipi_tlb, 0x8E, 0);
    idt_set_gate(IPI_VECTOR_CALL, (uintptr_t)isr_ipi_call, 0x8E, 0);
    idt_set_gate(IPI_VECTOR_STOP, (uintptr_t)isr_ipi_stop, 0x8E, 0);

    /* Bind device vectors to their HAL-registered handlers. */
    hal_irq_register(0x20, timer_irq_wrapper, 0);
    hal_irq_register(0x21, kbd_irq_wrapper, 0);
    hal_irq_register(0x22, mouse_irq_wrapper, 0);
    hal_irq_register(0x24, serial_irq_wrapper, 0);
    hal_irq_register(IPI_VECTOR_RESCHEDULE, smp_ipi_reschedule_handler, 0);
    hal_irq_register(IPI_VECTOR_TLB, smp_ipi_tlb_handler, 0);
    hal_irq_register(IPI_VECTOR_CALL, smp_ipi_call_handler, 0);
    hal_irq_register(IPI_VECTOR_STOP, smp_ipi_stop_handler, 0);
    idt_set_gate(0xFE, (uintptr_t)isr_apic_err, 0x8E, 0);
    hal_irq_register(0xFE, apic_error_wrapper, 0);
}
