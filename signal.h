#ifndef AXIOME_SIGNAL_H
#define AXIOME_SIGNAL_H

#include <stdint.h>
#include <stddef.h>

/* Number of signals (must stay small; used as a bitmask in uint64_t). */
#define NSIG 32

/* Signal numbers (POSIX-ish subset). */
#define SIGHUP   1
#define SIGINT   2
#define SIGQUIT  3
#define SIGILL   4
#define SIGTRAP  5
#define SIGABRT  6
#define SIGBUS   7
#define SIGFPE   8
#define SIGKILL  9
#define SIGUSR1  10
#define SIGSEGV  11
#define SIGUSR2  12
#define SIGPIPE  13
#define SIGALRM  14
#define SIGTERM  15
#define SIGCHLD  17
#define SIGCONT  18
#define SIGSTOP  19

/* Special handler dispositions. */
#define SIG_DFL ((void (*)(int))0)
#define SIG_IGN ((void (*)(int))1)

/* sigaction flags. */
#define SA_RESTART   0x01
#define SA_NOCLDSTOP 0x02
#define SA_SIGINFO   0x04
#define SA_RESTORER  0x08

struct sigaction {
    void (*sa_handler)(int);
    uint64_t sa_flags;
    void (*sa_restorer)(void);
    uint64_t sa_mask;
};

/* Full user register context saved when a signal is delivered. The kernel
   writes this to the user stack; sigreturn reads it back to resume. The GP
   register order matches the kernel stack (see syscall.S): rax,rdi,rsi,rdx,
   r10,r8,r9,rbx,rbp,r12,r13,r14,r15, then the iret frame, then oldmask.

   fpu_area holds the x87 FPU + MMX + SSE + MXCSR state (512 bytes, as
   written by FXSAVE / restored by FXRESTOR). */
struct sigframe {
    uint64_t rax, rdi, rsi, rdx, r10, r8, r9, rbx, rbp, r12, r13, r14, r15;
    uint64_t rip, cs, rflags, rsp, ss;
    uint64_t oldmask;
    /* 8 bytes of padding so fpu_area starts on a 16-byte boundary
       (FXSAVE/FXRSTOR require 16-byte alignment). */
    uint8_t fpu_pad[8];
    uint8_t fpu_area[512] __attribute__((aligned(16)));
};

/* FXSAVE/FXRSTOR helpers (kernel/arch/x86_64/fpu.S). */
extern void save_fpu_state(void *buf);
extern void restore_fpu_state(const void *buf);

/* Called from syscall.S right before iretq to deliver any pending,
   unblocked signal by rewriting the iret frame on the kernel stack. */
void syscall_deliver_signals(void);

/* Deliver pending signals to the current thread when a device IRQ (timer)
   interrupted it in user mode, so SIGINT/SIGKILL break CPU-bound loops that
   make no syscalls (issue #30). `frame` is the raw isr_frame. */
void kernel_deliver_signals_user(void *frame);

/* Deliver a synchronous fault signal (SIGSEGV/SIGILL/...) arising from a
 * CPU exception in thread `t`, rewriting the exception frame to the
 * handler when one exists. Returns 1 if the signal was consumed (resume
 * via iret), 0 if it is masked/blocked (caller should exit the thread).
 * Default-disposition delivery exits the thread inside (never returns). */
struct isr_frame;
struct thread;
int kernel_raise_fault_signal(struct thread *t, struct isr_frame *frame,
                              int sig);

#endif
