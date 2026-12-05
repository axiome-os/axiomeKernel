.intel_syntax noprefix

# AP startup trampoline (Phase 3).
#
# Installed at a low physical page (< 1 MiB, 4 KiB-aligned) by
# ap_start_bsp() (kernel/ap_start.c) and entered by the target AP
# through a startup IPI: the AP starts in real mode with CS set to
# the trampoline page and IP=0.
#
# The stub currently parks after being entered; the real-mode ->
# long-mode handoff (see docs/smp.md) is the next step.

.section .text
.align 4

.global ap_trampoline
ap_trampoline:
    hlt
    jmp ap_trampoline

.global ap_trampoline_end
ap_trampoline_end:
