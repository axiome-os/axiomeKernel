.intel_syntax noprefix
.section .text

/* context_switch(old_rsp*, new_rsp, new_kstack_top, enable_if)
 *
 * The outgoing/incoming kernel stack top and TSS.RSP0 are per-CPU state
 * reached through the GS base (&struct cpu): GS:[0] = self pointer,
 * GS:[16] = cpu.kstack_top, GS:[196] = cpu.tss.rsp[0] (see cpu.h offsets,
 * static-asserted in cpu.c). No global stack variables remain. */
.global context_switch
context_switch:
    push rbx
    push rbp
    push r12
    push r13
    push r14
    push r15

    mov [rdi], rsp

    mov rsp, rsi

    mov rax, qword ptr gs:0
    mov qword ptr [rax + 16], rdx
    mov qword ptr [rax + 196], rdx

    pop r15
    pop r14
    pop r13
    pop r12
    pop rbp
    pop rbx

    test ecx, ecx
    jz 1f
    sti
1:
    ret

.global user_iret_stub
user_iret_stub:
    pop rax
    iretq
