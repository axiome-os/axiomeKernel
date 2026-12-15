#include "bc_fb.h"
#include "framebuffer.h"
#include "bootsplash.h"
#include "string.h"

/* Direct GOP framebuffer access. fb_addr() is the WC-mapped scanout
 * (mmu_map_framebuffer) -- NOT the back buffer fb_flush copies from, and
 * deliberately not fb_putchar: the normal console is suppressed while a
 * GUI owns the screen and its flush path can re-enter printk. */

static uint32_t to_native(const struct bc_surface *s, uint32_t rgb)
{
    if (!s->swap_rb)
        return rgb;
    uint32_t r = (rgb >> 16) & 0xFF;
    uint32_t g = (rgb >> 8) & 0xFF;
    uint32_t b = rgb & 0xFF;
    return (b << 16) | (g << 8) | r;
}

int bc_fb_gop_surface(struct bc_surface *out)
{
    if (!out || !fb_active())
        return -1;
    void *addr = (void *)(uintptr_t)fb_addr();
    if (!addr || fb_width() == 0 || fb_height() == 0 || fb_pitch() == 0 ||
        fb_bpp() == 0)
        return -1;
    out->base = (uint8_t *)addr;
    out->width = fb_width();
    out->height = fb_height();
    out->pitch = fb_pitch();
    out->bpp = fb_bpp();
    /* AXB_PF_RGB_8_8_8 (0) is red-byte-first: canonical 0x00RRGGBB stored
     * as a little-endian u32 lands blue-first, so swap R/B. BGR (1) is
     * the canonical order and stores unchanged. */
    out->swap_rb = (fb_pixel_format() == 0);
    return 0;
}

void bc_surface_put_pixel(struct bc_surface *s, uint32_t x, uint32_t y,
                          uint32_t rgb)
{
    if (!s || !s->base || x >= s->width || y >= s->height)
        return;
    uint32_t v = to_native(s, rgb);
    uint8_t *p = s->base + (size_t)y * s->pitch + (size_t)x * (s->bpp / 8);
    if (s->bpp == 32) {
        p[0] = (uint8_t)(v >> 0);
        p[1] = (uint8_t)(v >> 8);
        p[2] = (uint8_t)(v >> 16);
        p[3] = (uint8_t)(v >> 24);
    } else if (s->bpp == 24) {
        p[0] = (uint8_t)(v >> 0);
        p[1] = (uint8_t)(v >> 8);
        p[2] = (uint8_t)(v >> 16);
    } else {
        size_t row_left = (size_t)s->pitch - (size_t)x * (s->bpp / 8);
        size_t n = row_left < 4 ? row_left : 4;
        for (size_t i = 0; i < n; i++)
            p[i] = (uint8_t)(v >> (i * 8));
    }
}

void bc_surface_fill_rect(struct bc_surface *s, uint32_t x, uint32_t y,
                          uint32_t w, uint32_t h, uint32_t rgb)
{
    if (!s || !s->base)
        return;
    if (x >= s->width || y >= s->height)
        return;
    if (x + w > s->width)
        w = s->width - x;
    if (y + h > s->height)
        h = s->height - y;
    uint32_t v = to_native(s, rgb);
    if (s->bpp == 32) {
        for (uint32_t row = 0; row < h; row++) {
            uint32_t *line = (uint32_t *)(s->base + (size_t)(y + row) * s->pitch +
                                          (size_t)x * 4);
            for (uint32_t col = 0; col < w; col++)
                line[col] = v;
        }
        return;
    }
    for (uint32_t row = 0; row < h; row++)
        for (uint32_t col = 0; col < w; col++)
            bc_surface_put_pixel(s, x + col, y + row, rgb);
}

void bc_surface_clear(struct bc_surface *s, uint32_t rgb)
{
    if (!s || !s->base)
        return;
    bc_surface_fill_rect(s, 0, 0, s->width, s->height, rgb);
}

void bc_surface_draw_logo(struct bc_surface *s, uint32_t x, uint32_t y,
                          uint32_t w, uint32_t h)
{
    /* splash_draw_logo blends canonical u32 pixels (white mask over the
     * current background). Only correct on a 32bpp canonical-order
     * surface; the mask is white so a channel swap would still leave a
     * white logo, but the blend background would be off -- skip instead
     * of drawing something wrong. */
    if (!s || !s->base || s->bpp != 32 || s->swap_rb)
        return;
    struct splash_surface surf;
    surf.pixels = s->base;
    surf.width = s->width;
    surf.height = s->height;
    surf.pitch = s->pitch;
    splash_draw_logo(&surf, (int32_t)x, (int32_t)y, (int32_t)w, (int32_t)h);
}

void bc_surface_present(struct bc_surface *s)
{
    (void)s;
    /* WC buffers retire on a full 64-byte fill or an SFENCE; without the
     * fence the trailing partial buffer may never reach the scanout. */
    __asm__ volatile("sfence" ::: "memory");
}
