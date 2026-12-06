.intel_syntax noprefix

# AP startup trampoline (Phase 3).
#
# Installed at a low physical page (< 1 MiB, 4 KiB-aligned) by
# ap_start_bsp() (kernel/ap_start.c) and entered by the target AP
# through a startup IPI: the AP starts in real mode with CS set to
# the trampoline page and IP=0.
#
# The real-mode stub loads the kernel GDT copy (copied to a low
# address by ap_start.c), installs the kernel page tables on the
# AP (CR3 = physical PML4, CR0.PG|PE), and then performs the
# same mode handoff as boot.S: push selector 0x18, push the
# long-mode continuation address, lret. The .code64 continuation
# (ap_long_cont) reloads the data segments and calls ap_ap_entry()
# (kernel/ap_start.c), which finds the current CPU via CPUID and
# runs ap_entry() on its startup record.

.set KERNEL_VIRT_BASE, 0xFFFFFFFF80000000

.extern pml4_table

.section .text
.align 4

.global ap_trampoline
ap_trampoline:
    # Load the GDT copy from the low address (real-mode lgdt needs
    # a 16-bit address).
    mov ebx, 0x5000
    lgdt [ebx]
    # Long-mode prerequisites for the handoff target (a kernel
    # VIRT address): CR4.PAE, CR3 = physical PML4 base, CR0.PG|PE.
    # The AP is a fresh reset CPU here, so CR4 can be set to just
    # PAE; full CR4 programming is per-AP init later.
    mov eax, 0x20
    mov cr4, rax
    lea rax, [rip + pml4_table]
    sub rax, KERNEL_VIRT_BASE
    mov cr3, rax
    # EFER.LME (bit 8) so the lret handoff enters long mode.
    mov ecx, 0xC0000080
    rdmsr
    or eax, 0x100
    wrmsr
    # CR0: PG (bit 31) | PE (bit 0) enables paging for the
    # handoff target (other CR0 bits are reset defaults).
    mov eax, 0x80000001
    mov cr0, rax
    # Handoff: push selector 0x18 (kernel GDT entry 3), push the
    # full 64-bit long-mode continuation address, lret.
    push 0x18
    movabs rax, ap_long_cont
    push rax
    lretq

.global ap_trampoline_end
ap_trampoline_end:

.code64
.align 16
.global ap_long_cont
ap_long_cont:
    # Reload data segments (same as boot.S "10:").
    mov ax, 0x10
    mov ds, ax
    mov es, ax
    mov fs, ax
    mov gs, ax
    mov ss, ax
    # Hand off to the per-AP entry (finds this CPU via CPUID).
    # The call runs on a temporary low stack (0x100000 is below
    # the low 1 MiB allocations); ap_ap_entry() switches rsp
    # to the per-AP stack.
    mov eax, 0x100000
    mov rsp, rax
    call ap_ap_entry
    hlt
    jmp ap_long_cont
