#ifndef AXIOME_BC_FB_H
#define AXIOME_BC_FB_H

#include <stdint.h>
#include <stddef.h>

/* Direct framebuffer access for the emergency renderer. No locks, no
 * allocator, no fb_flush thread: writes go straight to the mapped
 * scanout (GOP) or the virtio-gpu backing (presented explicitly). */

struct bc_surface {
    uint8_t *base;
    uint32_t width;
    uint32_t height;
    uint32_t pitch;   /* bytes per scanline */
    uint8_t  bpp;
    int      swap_rb; /* canonical 0x00RRGGBB needs R/B swapped for memory */
};

/* Fill *out from the GOP framebuffer state. Returns 0 when no usable
 * framebuffer exists (very early faults): renderer then skips the GOP
 * surface and relies on serial (and virtio, if present). */
int bc_fb_gop_surface(struct bc_surface *out);

void bc_surface_clear(struct bc_surface *s, uint32_t rgb);
void bc_surface_fill_rect(struct bc_surface *s, uint32_t x, uint32_t y,
                          uint32_t w, uint32_t h, uint32_t rgb);
void bc_surface_put_pixel(struct bc_surface *s, uint32_t x, uint32_t y,
                          uint32_t rgb);
/* Boot-splash logo (white mask). Needs a 32bpp canonical-order surface;
 * no-op otherwise. */
void bc_surface_draw_logo(struct bc_surface *s, uint32_t x, uint32_t y,
                          uint32_t w, uint32_t h);
/* Retire WC buffers after a burst of stores. */
void bc_surface_present(struct bc_surface *s);

#endif /* AXIOME_BC_FB_H */
