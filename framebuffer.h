#ifndef AXIOME_FRAMEBUFFER_H
#define AXIOME_FRAMEBUFFER_H

#include <stdint.h>

struct thread;

#ifdef __cplusplus
extern "C" {
#endif

void fb_init(uintptr_t addr, uint32_t width, uint32_t height,
             uint32_t pitch, uint8_t bpp, uint8_t type);
void fb_configure_cmdline(const char *cmdline);
void fb_init_buffers(void);
void fb_putchar(char c);
void fb_write(const char *s);
void fb_scroll(void);
void fb_clear(void);
void fb_flush(void);
/* Diagnostic: number of fb_flush_body() executions (/proc/smp). */
uint64_t fb_flush_count(void);
/* Spawn the dedicated flush thread (after sched_init; flushes stay
   synchronous until it exists). */
void fb_start_flush_thread(void);
/* Flush-thread liveness for the watchdog (PR9): current thread or NULL,
 * and respawn when it has exited (zombie). */
struct thread *fb_flush_thread(void);
void fb_restart_flush_thread_if_dead(void);
int fb_active(void);

void fb_set_color(uint32_t fg, uint32_t bg);
void fb_get_color(uint32_t *fg, uint32_t *bg);
void fb_set_cursor(uint32_t x, uint32_t y);
void fb_get_cursor(uint32_t *x, uint32_t *y);
void fb_putchar_at(char c, uint32_t x, uint32_t y, uint32_t fg, uint32_t bg);

/* Mark a pixel rectangle dirty so the next fb_flush()/gfx_present() copies
   it to scanout. Direct pixel writers that bypass fb_putchar (the gfx
   backends, DRI PRESENT) must call this after scribbling on the staging
   buffer; otherwise the flush sees a clean flag and the pixels stay
   invisible. Coordinates are clamped to the live mode. */
void fb_mark_dirty(uint32_t x, uint32_t y, uint32_t w, uint32_t h);

uint32_t fb_width(void);
uint32_t fb_height(void);
uint32_t fb_pitch(void);
uint8_t  fb_bpp(void);
/* axboot pixel format (AXB_PF_*): 0 = red byte first, 1 = blue first. */
uint8_t  fb_pixel_format(void);
volatile void *fb_addr(void);

/* CPU-visible staging buffer for the gfx abstraction (GopDisplay) and the
   Aluminium software backend target. NULL until fb_init_buffers() succeeds. */
uint8_t *fb_back_buffer_for_gfx(void);

#ifdef __cplusplus
}
#endif

#endif
