#ifndef AXIOME_FAULT_CLASSIFY_H
#define AXIOME_FAULT_CLASSIFY_H

/* Pure CPU-exception classification shared by isr_handler and host tests.
 * Decides, from (vector, privilege, page-fault address, live thread),
 * whether the fault is a no-op return, demand stack growth, a signal to
 * the faulting user thread, or a terminal bugcheck. Freestanding-only. */
#include <signal.h>

enum fault_action {
    FAULT_RETURN = 0,   /* resume (e.g. #NM lazy FPU) */
    FAULT_GROW_STACK,   /* demand-page a user stack page, then resume */
    FAULT_SIGNAL,       /* deliver ->signal to the user thread */
    FAULT_BUGCHECK,     /* kernel-mode or system exception: terminal */
};

struct fault_decision {
    enum fault_action action;
    int               signal; /* valid when action == FAULT_SIGNAL */
};

static inline int fault_user_signal(int vector)
{
    switch (vector) {
    case 0:  return SIGFPE;   /* Divide Error */
    case 1:  return SIGTRAP;  /* Debug */
    case 3:  return SIGTRAP;  /* Breakpoint */
    case 4:  return SIGFPE;   /* Overflow */
    case 5:  return SIGILL;   /* Bound Range */
    case 6:  return SIGILL;   /* Invalid Opcode */
    case 14: return SIGSEGV;  /* Page Fault */
    case 16: return SIGFPE;   /* x87 FPU Error */
    case 17: return SIGBUS;   /* Alignment Check */
    case 19: return SIGILL;   /* SIMD FPU */
    case 20: return SIGILL;   /* Virtualization */
    case 21: return SIGSEGV;  /* Control Protection */
    default: return SIGSEGV;  /* #GP and anything else user-visible */
    }
}

static inline struct fault_decision fault_classify(int vector, int user_mode,
                                                   int fault_in_user_stack,
                                                   int has_live_thread)
{
    struct fault_decision d;
    d.signal = 0;

    if (vector == 7) { /* #NM: lazy FPU, handled by the caller path */
        d.action = FAULT_RETURN;
        return d;
    }
    if (vector == 14 && user_mode && fault_in_user_stack && has_live_thread) {
        d.action = FAULT_GROW_STACK;
        return d;
    }
    /* System exceptions are terminal even when delivered from ring 3:
     * NMI (2), double fault (8), machine check (18). */
    if (!user_mode || !has_live_thread || vector == 2 || vector == 8 ||
        vector == 18) {
        d.action = FAULT_BUGCHECK;
        return d;
    }
    d.action = FAULT_SIGNAL;
    d.signal = fault_user_signal(vector);
    return d;
}

#endif /* AXIOME_FAULT_CLASSIFY_H */
