#include "bugcheck.h"
#include "cpu.h"
#include "sched.h"

/* Best-effort kernel stack traces.
 *
 * The kernel is built -O2 with .eh_frame discarded (linker.ld), so there
 * is no unwind info: frame pointers are often absent (rbp is a general
 * register). Strategy:
 *  1. Try the rbp chain, accepting a step only when it is strictly
 *     monotonic, stays inside a plausible stack window, and the saved
 *     return address resolves to a kernel text symbol.
 *  2. Otherwise fall back to scanning the stack upwards for qwords that
 *     point into kernel text (return-address shaped). Heuristic and
 *     labelled as such by callers.
 * All reads are bounds-checked against the window *before* dereferencing;
 * the window is derived from the current thread's kernel stack when
 * available, else a fixed span below the initial rsp. On the double-fault
 * IST stack callers must skip walking entirely (ctx->skip_stack_walk). */

#define STACK_SCAN_BYTES (128 * 1024ULL)

static void stack_window(uint64_t rsp, uint64_t *lo, uint64_t *hi)
{
    *hi = 0;
    *lo = 0;
    struct thread *t = sched_current();
    if (t && t->stack_base) {
        *lo = (uint64_t)(uintptr_t)t->stack_base;
        *hi = *lo + THREAD_STACK_SIZE;
        return;
    }
    struct cpu *cpu = cpu_current();
    if (cpu) {
        if (cpu->df_stack && rsp >= (uint64_t)(uintptr_t)cpu->df_stack &&
            rsp < (uint64_t)(uintptr_t)cpu->df_stack + sizeof(cpu->df_stack)) {
            *lo = (uint64_t)(uintptr_t)cpu->df_stack;
            *hi = *lo + sizeof(cpu->df_stack);
            return;
        }
        if (cpu->boot_stack_top) {
            *hi = cpu->boot_stack_top;
            *lo = *hi > (32 * 1024ULL) ? *hi - 32 * 1024ULL : 0;
            return;
        }
    }
    *hi = rsp + 4096;
    *lo = rsp > STACK_SCAN_BYTES ? rsp - STACK_SCAN_BYTES : 0;
}

static int in_window(uint64_t lo, uint64_t hi, uint64_t addr)
{
    return addr >= lo && addr + 8 <= hi && (addr & 7) == 0;
}

int bugcheck_walk_stack(uint64_t rip, uint64_t rbp, uint64_t rsp,
                        uint64_t *frames_out, int max_frames)
{
    uint64_t lo, hi;
    stack_window(rsp, &lo, &hi);
    return bugcheck_walk_stack_window(rip, rbp, rsp, lo, hi, frames_out,
                                      max_frames);
}

int bugcheck_walk_stack_window(uint64_t rip, uint64_t rbp, uint64_t rsp,
                               uint64_t lo, uint64_t hi,
                               uint64_t *frames_out, int max_frames)
{
    if (!frames_out || max_frames <= 0)
        return 0;
    int n = 0;
    if (rip)
        frames_out[n++] = rip;

    if (hi == 0 || lo >= hi)
        return n;

    /* 1. Frame-pointer chain. */
    uint64_t prev_rbp = 0;
    uint64_t cur = rbp;
    int chain = 0;
    while (cur && n < max_frames) {
        if (!in_window(lo, hi, cur) || !in_window(lo, hi, cur + 8))
            break;
        if (prev_rbp && cur <= prev_rbp)
            break;
        uint64_t saved_rbp = *(volatile uint64_t *)(uintptr_t)cur;
        uint64_t ret = *(volatile uint64_t *)(uintptr_t)(cur + 8);
        if (!bugcheck_addr_in_text(ret))
            break;
        if (n == 0 || frames_out[n - 1] != ret)
            frames_out[n++] = ret;
        chain++;
        prev_rbp = cur;
        cur = saved_rbp;
    }
    if (chain >= 2)
        return n;

    /* 2. Scan fallback: return-address-shaped qwords in the window. */
    n = rip ? 1 : 0;
    uint64_t start = rsp & ~7ULL;
    if (start < lo)
        start = lo;
    uint64_t end = start + STACK_SCAN_BYTES;
    if (end > hi)
        end = hi;
    /* The interrupted stack may not extend to hi for early-boot stacks;
     * the window check above already protected the reads we do. */
    for (uint64_t a = start; a + 8 <= end && n < max_frames; a += 8) {
        uint64_t v = *(volatile uint64_t *)(uintptr_t)a;
        if (!bugcheck_addr_in_text(v))
            continue;
        if (frames_out[n - 1] == v)
            continue;
        frames_out[n++] = v;
    }
    return n;
}
