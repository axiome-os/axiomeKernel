.intel_syntax noprefix
.section .text

.macro ISR_NOERRCODE n
.align 8
.global isr\n
isr\n:
    push 0
    push \n
    jmp isr_common
.endm

.macro ISR_ERRCODE n
.align 8
.global isr\n
isr\n:
    push \n
    jmp isr_common
.endm

.macro ISR_VECTOR symbol, vector
.align 8
.global \symbol
\symbol:
    push 0
    push \vector
    jmp isr_common
.endm

isr_common:
    push r15
    push r14
    push r13
    push r12
    push r11
    push r10
    push r9
    push r8
    push rdi
    push rsi
    push rbp
    push rbx
    push rdx
    push rcx
    push rax

    /* Interrupts can arrive with any stack alignment. Preserve the raw
       frame pointer, align the C call site, then restore the frame stack. */
    mov rbx, rsp
    and rsp, -16
    mov rdi, rbx
    call isr_handler
    mov rsp, rbx

    pop rax
    pop rcx
    pop rdx
    pop rbx
    pop rbp
    pop rsi
    pop rdi
    pop r8
    pop r9
    pop r10
    pop r11
    pop r12
    pop r13
    pop r14
    pop r15

    add rsp, 16
    iretq

ISR_NOERRCODE  0
ISR_NOERRCODE  1
ISR_NOERRCODE  2
ISR_NOERRCODE  3
ISR_NOERRCODE  4
ISR_NOERRCODE  5
ISR_NOERRCODE  6
ISR_NOERRCODE  7
ISR_ERRCODE    8
ISR_NOERRCODE  9
ISR_ERRCODE   10
ISR_ERRCODE   11
ISR_ERRCODE   12
ISR_ERRCODE   13
ISR_ERRCODE   14
ISR_NOERRCODE 15
ISR_NOERRCODE 16
ISR_ERRCODE   17
ISR_NOERRCODE 18
ISR_NOERRCODE 19
ISR_NOERRCODE 20
ISR_ERRCODE   21
ISR_NOERRCODE 22
ISR_NOERRCODE 23
ISR_NOERRCODE 24
ISR_NOERRCODE 25
ISR_NOERRCODE 26
ISR_NOERRCODE 27
ISR_NOERRCODE 28
ISR_NOERRCODE 29
ISR_ERRCODE   30
ISR_NOERRCODE 31

/* Brokered PCI legacy IRQ vectors (0x50-0x5F). */
ISR_VECTOR isr_pci_irq0, 0x50
ISR_VECTOR isr_pci_irq1, 0x51
ISR_VECTOR isr_pci_irq2, 0x52
ISR_VECTOR isr_pci_irq3, 0x53
ISR_VECTOR isr_pci_irq4, 0x54
ISR_VECTOR isr_pci_irq5, 0x55
ISR_VECTOR isr_pci_irq6, 0x56
ISR_VECTOR isr_pci_irq7, 0x57
ISR_VECTOR isr_pci_irq8, 0x58
ISR_VECTOR isr_pci_irq9, 0x59
ISR_VECTOR isr_pci_irq10, 0x5A
ISR_VECTOR isr_pci_irq11, 0x5B
ISR_VECTOR isr_pci_irq12, 0x5C
ISR_VECTOR isr_pci_irq13, 0x5D
ISR_VECTOR isr_pci_irq14, 0x5E
ISR_VECTOR isr_pci_irq15, 0x5F

.global isr_timer
isr_timer:
    push 0
    push 0x20
    jmp isr_common

.global isr_kbd
isr_kbd:
    push 0
    push 0x21
    jmp isr_common

.global isr_mouse
isr_mouse:
    push 0
    push 0x22
    jmp isr_common

.global isr_serial
isr_serial:
    push 0
    push 0x24
    jmp isr_common

.global isr_xhci0
isr_xhci0:
    push 0
    push 0x30
    jmp isr_common

.global isr_xhci1
isr_xhci1:
    push 0
    push 0x31
    jmp isr_common

.global isr_xhci2
isr_xhci2:
    push 0
    push 0x32
    jmp isr_common

.global isr_xhci3
isr_xhci3:
    push 0
    push 0x33
    jmp isr_common

/* SMP IPIs: reschedule 0xE0, TLB shootdown 0xE1, call function 0xE2,
   CPU stop 0xE3, and the LAPIC error vector 0xFE. */
.global isr_ipi_resched
isr_ipi_resched:
    push 0
    push 0xE0
    jmp isr_common

.global isr_ipi_tlb
isr_ipi_tlb:
    push 0
    push 0xE1
    jmp isr_common

.global isr_ipi_call
isr_ipi_call:
    push 0
    push 0xE2
    jmp isr_common

.global isr_ipi_stop
isr_ipi_stop:
    push 0
    push 0xE3
    jmp isr_common

.global isr_apic_err
isr_apic_err:
    push 0
    push 0xFE
    jmp isr_common

/* virtio-net MSI-X (cfg/rx/tx) and INTx vectors. */
.global isr_vnet0
isr_vnet0:
    push 0
    push 0x40
    jmp isr_common

.global isr_vnet1
isr_vnet1:
    push 0
    push 0x41
    jmp isr_common

.global isr_vnet2
isr_vnet2:
    push 0
    push 0x42
    jmp isr_common

.global isr_vnet3
isr_vnet3:
    push 0
    push 0x43
    jmp isr_common
