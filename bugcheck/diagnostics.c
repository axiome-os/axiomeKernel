#include "bugcheck.h"
#include "string.h"

/* Diagnostic report generation helpers shared by the serial sink.
 * The text report itself lives in serial.c; this file owns the small
 * pure helpers (portable, host-testable where noted). */

/* Human-readable exception names, indexed by vector (0..31). Mirrors the
 * table that used to live in isr_handlers.c. */
static const char *const s_exception_names[32] = {
    [0]  = "Divide Error",
    [1]  = "Debug",
    [2]  = "NMI",
    [3]  = "Breakpoint",
    [4]  = "Overflow",
    [5]  = "Bound Range",
    [6]  = "Invalid Opcode",
    [7]  = "Device Not Available",
    [8]  = "Double Fault",
    [9]  = "Coprocessor Segment",
    [10] = "Invalid TSS",
    [11] = "Segment Not Present",
    [12] = "Stack Segment",
    [13] = "General Protection",
    [14] = "Page Fault",
    [15] = "(reserved 15)",
    [16] = "x87 FPU Error",
    [17] = "Alignment Check",
    [18] = "Machine Check",
    [19] = "SIMD FPU",
    [20] = "Virtualization",
    [21] = "Control Protection",
};

const char *bugcheck_exception_name(int vector)
{
    if (vector < 0 || vector >= 32)
        return "(unknown)";
    const char *n = s_exception_names[vector];
    return n ? n : "(unknown)";
}
