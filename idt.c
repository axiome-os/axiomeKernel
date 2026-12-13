#include "idt.h"

extern struct idt_entry idt_table[256];

void idt_set_gate(uint8_t vector, uintptr_t handler, uint8_t flags, uint8_t ist)
{
    idt_table[vector].offset_low = handler & 0xFFFF;
    idt_table[vector].selector = 0x18;
    /* IST is bits 2:0 of this byte (descriptor bits 34:32); 0 = no stack
       switch, 1-7 select TSS.IST1-IST7. */
    idt_table[vector].ist = ist & 7;
    idt_table[vector].flags = flags;
    idt_table[vector].offset_mid = (handler >> 16) & 0xFFFF;
    idt_table[vector].offset_high = (handler >> 32) & 0xFFFFFFFF;
    idt_table[vector].reserved = 0;
}
