.intel_syntax noprefix
.section .text

/* void save_fpu_state(void *buf)
 * Save the x87 FPU, MMX, SSE and MXCSR state (FXSAVE, 512-byte area). */
.global save_fpu_state
save_fpu_state:
    mov rax, rdi
    rex.w
    fxsave [rax]
    ret

/* void restore_fpu_state(const void *buf)
 * Restore a saved FPU/SSE state (FXRESTOR, 512-byte area). */
.global restore_fpu_state
restore_fpu_state:
    mov rax, rdi
    rex.w
    fxrstor [rax]
    ret
