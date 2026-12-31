#ifndef AXIOME_INPUT_H
#define AXIOME_INPUT_H

#include <stdint.h>
#include "input_abi.h"

/* Unified GUI input queue (kernel/input.c). IRQ-safe producers, consumed
   from userspace through /Devices/input0. */
void input_init(void);
void input_push_key(uint32_t code, uint32_t flags, uint32_t mods);
void input_push_mouse(int dx, int dy, uint32_t buttons);

/* Non-zero while a GUI program holds the input grab (keyboard bypasses the
   TTY). Set/cleared by writing 1/0 to /Devices/input0. */
int input_gui_grabbed(void);

/* Non-zero when a queued input event is waiting (for poll/select). */
int input_pending(void);

#endif
