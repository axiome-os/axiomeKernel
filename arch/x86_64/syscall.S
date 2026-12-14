.intel_syntax noprefix
.section .text

.extern syscall_dispatch
.extern syscall_set_frame

/* syscall entry (via SYSCALL/LSTAR).
 *
 * All scratch state is per-CPU, reached through the GS base without
 * clobbering a live argument register:
 *   GS:[24] = cpu.syscall_user_rsp
 *   GS:[16] = cpu.kstack_top (current thread's kernel stack top)
 *   GS:[32..] = cpu.uregs (rip, rsp, rflags, rbx, rbp, r12..r15)
 * Offsets are static-asserted against struct cpu in cpu.c. */
.global syscall_entry
syscall_entry:
    mov qword ptr gs:24, rsp
    mov rsp, qword ptr gs:16

    push 0x33
    push qword ptr gs:24
    push r11
    push 0x2B
    push rcx

    push rax
    push rdi
    push rsi
    push rdx
    push r10
    push r8
    push r9
    push rbx
    push rbp
    push r12
    push r13
    push r14
    push r15

    /* Capture uregs BEFORE any C call: syscall_set_frame may clobber
       caller-saved rcx/r11, and fork/execve read uregs.rip/rflags from
       here (a zeroed rcx here made fork children iret to RIP 0). */
    mov qword ptr gs:32, rcx
    mov rax, qword ptr gs:24
    mov qword ptr gs:40, rax
    mov qword ptr gs:48, r11
    mov qword ptr gs:56, rbx
    mov qword ptr gs:64, rbp
    mov qword ptr gs:72, r12
    mov qword ptr gs:80, r13
    mov qword ptr gs:88, r14
    mov qword ptr gs:96, r15

    /* Record the iret-frame address (per-thread) for signal delivery. */
    lea rdi, [rsp + 8*13]
    call syscall_set_frame

    mov rdi, [rsp + 8*12]
    mov rsi, [rsp + 8*11]
    mov rdx, [rsp + 8*10]
    mov rcx, [rsp + 8*9]
    mov r8,  [rsp + 8*8]
    mov r9,  [rsp + 8*7]
    mov r10, [rsp + 8*6]
    call syscall_dispatch

    pop r15
    pop r14
    pop r13
    pop r12
    pop rbp
    pop rbx
    pop r9
    pop r8
    pop r10
    pop rdx
    pop rsi
    pop rdi
    add rsp, 8
    iretq
