#ifndef AXIOME_IDT_H
#define AXIOME_IDT_H

#include <stdint.h>

struct idt_entry
{
    uint16_t offset_low;
    uint16_t selector;
    uint8_t ist;
    uint8_t flags;
    uint16_t offset_mid;
    uint32_t offset_high;
    uint32_t reserved;
} __attribute__((packed));

void idt_set_gate(uint8_t vector, uintptr_t handler, uint8_t flags, uint8_t ist);

/* Layout must mirror isr_common's push order in isr.S exactly: rsp
   points at the last push (rax), so fields run rax..r15 low-to-high,
   then int_no/err_code and the hardware iret frame. The previous
   reverse order scrambled every GP register seen by handlers (the
   rip/cs/rsp tail happened to line up, which masked it). */
struct isr_frame
{
    uint64_t rax, rcx, rdx, rbx, rbp, rsi, rdi;
    uint64_t r8, r9, r10, r11, r12, r13, r14, r15;
    uint64_t int_no;
    uint64_t err_code;
    uint64_t rip, cs, rflags, rsp, ss;
};

#endif
