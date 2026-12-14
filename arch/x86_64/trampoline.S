.intel_syntax noprefix

/* Application-processor startup trampoline (INIT/SIPI target page).
 *
 * The BSP copies this whole blob (trampoline_start..trampoline_end,
 * <= 4 KiB) to a per-AP physical page (0x8000 + logical_id * 0x1000),
 * patches the temp GDT segment bases and the long-mode far-jump offset
 * for that page, fills the data block, then sends INIT/SIPI with
 * vector = page >> 12. Per-AP pages let the BSP start all APs in
 * parallel (INIT all, delay once, SIPI all) instead of serially.
 * The AP wakes in real mode at page:0, builds protected mode with
 * segment bases = page (patched descriptors), loads the shared kernel
 * page tables (CR3 parameter), enters long mode, loads the per-CPU GDT
 * and the shared IDT, programs the GS base with its struct cpu pointer,
 * loads its TSS, and calls the C entry point (smp_ap_entry) with
 * RDI = cpu pointer - all on its own boot stack.
 *
 * Addressing notes: the blob executes at its per-AP page while linked
 * at its kernel VA. 16/32-bit stages use page-relative expressions
 * (label - trampoline_start); segment bases are the page itself. The
 * 64-bit stage uses RIP-relative symbolic operands, whose displacements
 * are VA-invariant and land on the copied data block in the page. */

.section .text
.align 16
.global trampoline_start
trampoline_start:

.code16
    cli
    cld
    mov ax, cs                    /* SIPI vector segment = our page */
    mov ds, ax
    mov es, ax
    mov ss, ax
    mov sp, 0x0FFC
    lgdt [tramp_gdtr_temp - trampoline_start]
    mov eax, cr0
    or eax, 1
    mov cr0, eax
    /* Far jump to the 32-bit stage (66 EA = operand-size 32 form).
       The code32 descriptor base is this page (patched by the BSP),
       so the offset is page-relative. */
    .byte 0x66, 0xEA
    .long pm32 - trampoline_start
    .word 0x0008

.code32
pm32:
    mov ax, 0x10
    mov ds, ax
    mov es, ax
    mov ss, ax
    mov fs, ax
    mov gs, ax

    mov eax, dword ptr [tramp_cr3 - trampoline_start]
    mov cr3, eax

    /* Load the BSP's CR4/CR0 wholesale. INIT resets both (CR0 gets
       CD+NW cache-disable bits, CR4 loses OSFXSR), so OR-ing PG/PAE
       into the reset values would run the AP cacheless and without
       SSE/FXAVE support - the BSP values already include PAE/PE/PG. */
    mov eax, dword ptr [tramp_cr4 - trampoline_start]
    or eax, (1 << 5)              /* PAE (paranoia; BSP already has it) */
    mov cr4, eax

    mov ecx, 0xC0000080           /* EFER */
    rdmsr
    or eax, (1 << 8)              /* LME */
    wrmsr

    mov eax, dword ptr [tramp_cr0 - trampoline_start]
    mov cr0, eax

    /* Far jump into long mode through the temp 64-bit code selector.
       No operand-size prefix here: in 32-bit mode EA takes offset32.
       The code64 descriptor has base 0, so the offset is a linear
       address; the BSP patches this field per trampoline page. */
    .byte 0xEA
.global tramp_lm64_off
tramp_lm64_off:
    .long lm64 - trampoline_start + 0x8000
    .word 0x0018

.code64
.global tramp_lm64
tramp_lm64:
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
    .quad 0x0000000000000000      /* 0x00 null (patched bases below) */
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
