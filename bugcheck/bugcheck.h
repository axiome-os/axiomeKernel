#ifndef AXIOME_BUGCHECK_H
#define AXIOME_BUGCHECK_H

#include <stddef.h>
#include <stdint.h>
#include "bc_format.h"
#include "idt.h"

/* AxiomeOS kernel bugcheck subsystem.
 *
 * Terminal failure handling for unrecoverable kernel errors. The serial
 * report is always emitted in full (debug=0 only simplifies the on-screen
 * display). Nothing on this path allocates, locks, schedules, or touches
 * VFS/the normal console: the faulting context may have any of those
 * wedged. See docs/bugcheck.md. */

/* Software bugcheck codes (wire-visible on screen and serial). Exception
 * codes are AX_BUGCHECK_EXCEPTION_BASE + vector, see below. */
#define AX_BUGCHECK_PANIC          0x00000001u
#define AX_BUGCHECK_ASSERT         0x00000002u
#define AX_BUGCHECK_OOM_KERNEL     0x00000010u
#define AX_BUGCHECK_WATCHDOG       0x00000020u
#define AX_BUGCHECK_HUNG_TASK      0x00000021u
#define AX_BUGCHECK_MEMORY_ERROR   0x00000030u
#define AX_BUGCHECK_LOCK_TIMEOUT   0x00000040u
#define AX_BUGCHECK_STACK_OVERFLOW 0x00000050u

#define AX_BUGCHECK_EXCEPTION_BASE 0x00001000u

static inline uint32_t bugcheck_code_for_vector(int vector)
{
    return AX_BUGCHECK_EXCEPTION_BASE + (uint32_t)(vector & 0xFF);
}

#define BUGCHECK_MAX_FRAMES 32

/* Everything the serial report and (later) the on-screen renderer need,
 * captured into static storage at entry. No pointers into possibly
 * corrupt kernel structures survive capture except validated copies. */
struct bugcheck_ctx {
    uint32_t code;
    int      vector;          /* -1 for software bugchecks */
    uint64_t err_code;
    int      from_exception;
    int      user_mode;
    int      skip_stack_walk; /* e.g. double fault on the IST stack */

    uint64_t rip, rsp, rbp, rflags, cs, ss;
    uint64_t rax, rcx, rdx, rbx, rsi, rdi;
    uint64_t r8, r9, r10, r11, r12, r13, r14, r15;

    uint64_t cr0, cr2, cr3, cr4;
    uint64_t fault_addr;

    uint32_t cpu_id;
    uint32_t apic_id;
    uint64_t tsc;
    int      preempt_count;

    int  pid;                 /* -1 when unknown */
    char thread_name[16];

    char message[128];
    char subsystem[32];
    char component[32];

    uint64_t stack_frames[BUGCHECK_MAX_FRAMES];
    int      nr_stack_frames;
};

/* Terminal entry points. Never return. */
void bugcheck_fatal(uint32_t code, const char *msg, const char *subsystem,
                    const char *component) __attribute__((noreturn));
void bugcheck_from_exception(struct isr_frame *frame, const char *name)
    __attribute__((noreturn));
/* Same, with an explicit bugcheck code (e.g. AX_BUGCHECK_MEMORY_ERROR
 * for a machine check instead of the generic per-vector code). */
void bugcheck_from_exception_ex(struct isr_frame *frame, const char *name,
                                uint32_t code) __attribute__((noreturn));

/* Diagnostics (diagnostics.c / serial.c). */
void bugcheck_serial_report(const struct bugcheck_ctx *ctx);
void bugcheck_report_to(const struct bugcheck_ctx *ctx, bc_putc_fn putc,
                        void *arg);
/* Crash dump to the axfs2 root (dump.c, PR10). Best-effort: returns
 * bytes written, or a negative errno-style code if skipped/failed. */
int bugcheck_dump_to_file(const struct bugcheck_ctx *ctx);
void bugcheck_serial_putc(void *arg, char c);
int  bugcheck_active(void);
const struct bugcheck_ctx *bugcheck_last_ctx(void);

const char *bugcheck_exception_name(int vector);

/* capture.c */
void bugcheck_capture_common(struct bugcheck_ctx *ctx);
void bugcheck_capture_frame(struct bugcheck_ctx *ctx, const struct isr_frame *f);
void bugcheck_copy_text(char *dst, size_t cap, const char *src);

/* Emergency renderer (renderer.c). Runs after the serial report. */
void bugcheck_render_screen(const struct bugcheck_ctx *ctx);

/* Debug self-test trigger (`bugtest=` cmdline, debug=1 only): spawns a
 * thread that deliberately faults after a delay. See selftest.c. */
void bugcheck_selftest_start(const char *cmdline);

/* Fatal assertion (always-on; renders via bugcheck). */
#define BUG_ON(cond)                                                        \
    do {                                                                    \
        if (cond)                                                           \
            bugcheck_fatal(AX_BUGCHECK_ASSERT, #cond, "kernel", __func__);  \
    } while (0)

/* Non-fatal warning (warn.c): prints message + stack trace, rate-limited,
 * returns whether the condition held. Never halts the machine. */
int  ax_warn_on(int cond, const char *msg);
unsigned long bugcheck_warn_count(void);
/* Count a warning without printing it; used by deferred diagnostics. */
unsigned long bugcheck_warn_record(void);
#define WARN_ON(cond) ax_warn_on((cond), #cond)
#define WARN_ONCE(cond)                                                     \
    ({                                                                      \
        static int s_warned_once;                                           \
        if ((cond) && !s_warned_once) {                                     \
            s_warned_once = 1;                                              \
            ax_warn_on(1, #cond);                                           \
        }                                                                   \
        (cond);                                                             \
    })
#define WARN(msg) ax_warn_on(1, (msg))

/* symbols.c / stackwalk.c */
const char *bugcheck_symbol_at(uint64_t pc, uint64_t *offset_out);
int         bugcheck_addr_in_text(uint64_t addr);
const char *bugcheck_subsystem_of(const char *symbol);
int bugcheck_walk_stack(uint64_t rip, uint64_t rbp, uint64_t rsp,
                        uint64_t *frames_out, int max_frames);
/* Same walk inside an explicit stack window [lo,hi) -- for tracing a
 * blocked thread other than the current one (watchdog hung-task). */
int bugcheck_walk_stack_window(uint64_t rip, uint64_t rbp, uint64_t rsp,
                               uint64_t lo, uint64_t hi,
                               uint64_t *frames_out, int max_frames);

#endif /* AXIOME_BUGCHECK_H */
