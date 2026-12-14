.intel_syntax noprefix

/* Application-processor startup trampoline (INIT/SIPI target page).
 *
 * The BSP copies this whole blob (trampoline_start..trampoline_end,
 * <= 4 KiB) to physical 0x8000, fills the data block at the bottom of
 * the page, then sends INIT/SIPI vector 8. The AP wakes in real mode
 * at 0x8000:0, builds protected mode, loads the shared kernel page
 * tables (CR3 parameter), enters long mode, loads the per-CPU GDT and
 * the shared IDT, programs the GS base with its struct cpu pointer,
 * loads its TSS, and calls the C entry point (smp_ap_entry) with
 * RDI = cpu pointer - all on its own boot stack.
 *
 * Addressing notes: the blob executes at physical 0x8000 while linked
 * at its kernel VA. 16/32-bit stages therefore use page-relative
 * expressions (label - trampoline_start [+ 0x8000] once flat segments
 * with base 0 are live). The 64-bit stage uses ordinary symbolic
 * operands; their RIP-relative displacements are VA-invariant and land
 * on the copied data block in the trampoline page. */

.section .text
.align 16
.global trampoline_start
trampoline_start:

.code16
    cli
    cld
    mov ax, 0x0800
    mov ds, ax
    mov es, ax
    mov ss, ax
    mov sp, 0x0FFC
    lgdt [tramp_gdtr_temp - trampoline_start]
    mov eax, cr0
    or eax, 1
    mov cr0, eax
    /* Far jump to the 32-bit stage (66 EA = operand-size 32 form).
       Flat code32 base is 0, so the offset is a physical address. */
    .byte 0x66, 0xEA
    .long pm32 - trampoline_start + 0x8000
    .word 0x0008

.code32
pm32:
    mov ax, 0x10
    mov ds, ax
    mov es, ax
    mov ss, ax
    mov fs, ax
    mov gs, ax

    mov eax, dword ptr [tramp_cr3 - trampoline_start + 0x8000]
    mov cr3, eax

    /* Load the BSP's CR4/CR0 wholesale. INIT resets both (CR0 gets
       CD+NW cache-disable bits, CR4 loses OSFXSR), so OR-ing PG/PAE
       into the reset values would run the AP cacheless and without
       SSE/FXAVE support - the BSP values already include PAE/PE/PG. */
    mov eax, dword ptr [tramp_cr4 - trampoline_start + 0x8000]
    or eax, (1 << 5)              /* PAE (paranoia; BSP already has it) */
    mov cr4, eax

    mov ecx, 0xC0000080           /* EFER */
    rdmsr
    or eax, (1 << 8)              /* LME */
    wrmsr

    mov eax, dword ptr [tramp_cr0 - trampoline_start + 0x8000]
    mov cr0, eax

    /* Far jump into long mode through the temp 64-bit code selector.
       No operand-size prefix here: in 32-bit mode EA takes offset32. */
    .byte 0xEA
    .long lm64 - trampoline_start + 0x8000
    .word 0x0018

.code64
lm64:
    mov ax, 0x20
    mov ds, ax
    mov es, ax
    mov ss, ax
    mov fs, ax

    /* RIP-relative forms are load-bearing: plain [symbol] operands would
       encode absolute kernel VAs and read the original image slots
       (zero) instead of the trampoline-page copy filled by the BSP. */
    mov rsp, qword ptr [rip + tramp_stack]
    lgdt [rip + tramp_gdtr]
    lidt [rip + tramp_idtr]
    sti
    mov ax, 0x38                  /* per-CPU TSS selector (GDT index 7) */
    ltr ax

    mov rax, qword ptr [rip + tramp_cpu]
    mov rcx, 0xC0000101           /* IA32_GS_BASE */
    mov rdx, rax
    shr rdx, 32
    wrmsr

    mov rdi, rax
    call qword ptr [rip + tramp_entry]

1:  hlt
    jmp 1b

/* Data block. The BSP fills every field before sending SIPI; the 16/32-bit
   stages read tramp_cr3 and gdtr_temp through the expressions above, the
   64-bit stage reads the rest symbolically. */
.align 8
.global tramp_gdtr_temp
tramp_gdtr_temp:
    .word 0
    .quad 0

.global tramp_gdt_temp
tramp_gdt_temp:
    .quad 0x0000000000000000      /* 0x00 null    */
    .quad 0x00CF9A000000FFFF      /* 0x08 code32  */
    .quad 0x00CF92000000FFFF      /* 0x10 data32  */
    .quad 0x00AF9A000000FFFF      /* 0x18 code64  */
    .quad 0x00CF92000000FFFF      /* 0x20 data64  */

.global tramp_cr3
tramp_cr3:
    .quad 0

.global tramp_cr0
tramp_cr0:
    .quad 0

.global tramp_cr4
tramp_cr4:
    .quad 0

.global tramp_gdtr
tramp_gdtr:
    .word 0
    .quad 0

.global tramp_idtr
tramp_idtr:
    .word 0
    .quad 0

.global tramp_stack
tramp_stack:
    .quad 0

.global tramp_cpu
tramp_cpu:
    .quad 0

.global tramp_entry
tramp_entry:
    .quad 0

.global trampoline_end
trampoline_end:
