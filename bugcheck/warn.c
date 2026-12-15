#include "bugcheck.h"
#include "printk.h"

/* WARN_ON support: non-fatal kernel warnings (Linux "oops" minus the
 * kill). Prints the condition and a symbolized stack trace via printk,
 * rate-limited so a hot path cannot spam the console into a hang.
 * Deciding to *die* for a warning is the caller's job (BUG_ON). */

static unsigned long s_warn_count;     /* every hit, printed or not */
static unsigned long s_warn_printed;   /* hits actually emitted */

#define WARN_PRINT_FIRST 20UL
#define WARN_PRINT_EVERY 100UL

int ax_warn_on(int cond, const char *msg)
{
    if (!cond)
        return 0;
    s_warn_count++;
    if (s_warn_printed >= WARN_PRINT_FIRST &&
        (s_warn_count % WARN_PRINT_EVERY) != 0)
        return 1;
    s_warn_printed++;

    uint64_t rip = (uint64_t)(uintptr_t)__builtin_return_address(0);
    uint64_t rbp = (uint64_t)(uintptr_t)__builtin_frame_address(0);
    uint64_t rsp;
    __asm__ volatile("mov %%rsp, %0" : "=r"(rsp));

    printk("\nWARNING: %s\n", msg ? msg : "(warn)");
    uint64_t frames[BUGCHECK_MAX_FRAMES];
    int n = bugcheck_walk_stack(rip, rbp, rsp, frames,
                                BUGCHECK_MAX_FRAMES);
    for (int i = 0; i < n; i++) {
        uint64_t off = 0;
        const char *sym = bugcheck_symbol_at(frames[i], &off);
        if (sym)
            printk("  #%d %p %s+0x%lx\n", i, (void *)(uintptr_t)frames[i],
                   sym, (unsigned long)off);
        else
            printk("  #%d %p\n", i, (void *)(uintptr_t)frames[i]);
    }
    return 1;
}

unsigned long bugcheck_warn_count(void)
{
    return s_warn_count;
}
