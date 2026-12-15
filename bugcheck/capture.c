#include "bugcheck.h"
#include "cpu.h"
#include "sched.h"
#include "string.h"
#include "hal/cshim.h"

/* Context capture for the bugcheck path. Everything here is registers,
 * per-CPU storage (GS base), and bounded copies -- no locks, no alloc,
 * no dereference of thread state beyond a validated shallow snapshot. */

void bugcheck_copy_text(char *dst, size_t cap, const char *src)
{
    if (!dst || cap == 0)
        return;
    dst[0] = '\0';
    if (!src)
        return;
    size_t i = 0;
    while (i + 1 < cap && src[i]) {
        dst[i] = src[i];
        i++;
    }
    dst[i] = '\0';
}

static uint64_t bc_rdtsc(void)
{
    uint32_t lo, hi;
    __asm__ volatile("rdtsc" : "=a"(lo), "=d"(hi));
    return ((uint64_t)hi << 32) | lo;
}

static int printable_name(const char *s)
{
    if (!s || !s[0])
        return 0;
    for (int i = 0; i < 16 && s[i]; i++) {
        char c = s[i];
        if (c < 32 || c > 126)
            return 0;
    }
    return 1;
}

void bugcheck_capture_common(struct bugcheck_ctx *ctx)
{
    struct cpu *cpu = cpu_current();

    ctx->cr0 = hal_cpu_read_cr(0);
    ctx->cr2 = hal_cpu_read_cr(2);
    ctx->cr3 = hal_cpu_read_cr(3);
    ctx->cr4 = hal_cpu_read_cr(4);
    ctx->fault_addr = ctx->cr2;
    ctx->tsc = bc_rdtsc();

    if (cpu) {
        ctx->cpu_id = cpu->id;
        ctx->apic_id = cpu->apic_id;
        ctx->preempt_count = cpu->preempt_count;
    }

    /* sched_current() is a GS-relative read of cpu->current; trust it only
     * far enough to copy pid + a short printable name. */
    ctx->pid = -1;
    ctx->thread_name[0] = '?';
    ctx->thread_name[1] = '\0';
    struct thread *t = sched_current();
    if (t && t->pid >= 0 && t->pid < (1 << 20) && printable_name(t->name)) {
        ctx->pid = t->pid;
        bugcheck_copy_text(ctx->thread_name, sizeof(ctx->thread_name), t->name);
    }
}

void bugcheck_capture_frame(struct bugcheck_ctx *ctx, const struct isr_frame *f)
{
    ctx->rip = f->rip;
    ctx->rsp = f->rsp;
    ctx->rbp = f->rbp;
    ctx->rflags = f->rflags;
    ctx->cs = f->cs;
    ctx->ss = f->ss;
    ctx->rax = f->rax;
    ctx->rcx = f->rcx;
    ctx->rdx = f->rdx;
    ctx->rbx = f->rbx;
    ctx->rsi = f->rsi;
    ctx->rdi = f->rdi;
    ctx->r8 = f->r8;
    ctx->r9 = f->r9;
    ctx->r10 = f->r10;
    ctx->r11 = f->r11;
    ctx->r12 = f->r12;
    ctx->r13 = f->r13;
    ctx->r14 = f->r14;
    ctx->r15 = f->r15;
    ctx->vector = (int)f->int_no;
    ctx->err_code = f->err_code;
    ctx->user_mode = (f->cs & 3) != 0;
}

/* Manual panic path: return address / frame pointer of bugcheck_fatal's
 * caller side, captured by bugcheck.c into rip/rbp before this runs. */
