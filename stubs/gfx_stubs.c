#include <stdint.h>
#include <stddef.h>

#include "framebuffer.h"
#include "splash.h"
#include "virtio_gpu.h"
#include "gfx/manager.h"
#include "drm/drm.h"
#include "drm/axw_dev.h"

/* No-op graphics backend for builds with CONFIG_GFX=n.  The real graphics stack
   (framebuffer.c, splash.c, virtio_gpu.c, gfx/*.cpp, drm/*.c) is omitted
   from the link; these stubs keep the remaining callers (console, syscalls,
   driver registry, bugcheck) working and report "no display". */

/* ---- framebuffer ---- */

void fb_init(uintptr_t addr, uint32_t width, uint32_t height,
             uint32_t pitch, uint8_t bpp, uint8_t type)
{
    (void)addr;
    (void)width;
    (void)height;
    (void)pitch;
    (void)bpp;
    (void)type;
}

void fb_configure_cmdline(const char *cmdline) { (void)cmdline; }
void fb_init_buffers(void) {}
void fb_putchar(char c) { (void)c; }
void fb_write(const char *s) { (void)s; }
void fb_scroll(void) {}
void fb_clear(void) {}
void fb_flush(void) {}
uint64_t fb_flush_count(void) { return 0; }
void fb_start_flush_thread(void) {}
struct thread *fb_flush_thread(void) { return 0; }
void fb_restart_flush_thread_if_dead(void) {}
int fb_active(void) { return 0; }
void fb_set_color(uint32_t fg, uint32_t bg) { (void)fg; (void)bg; }
void fb_get_color(uint32_t *fg, uint32_t *bg)
{
    if (fg) *fg = 0;
    if (bg) *bg = 0;
}
void fb_set_cursor(uint32_t x, uint32_t y) { (void)x; (void)y; }
void fb_get_cursor(uint32_t *x, uint32_t *y)
{
    if (x) *x = 0;
    if (y) *y = 0;
}
void fb_putchar_at(char c, uint32_t x, uint32_t y, uint32_t fg, uint32_t bg)
{
    (void)c;
    (void)x;
    (void)y;
    (void)fg;
    (void)bg;
}
void fb_mark_dirty(uint32_t x, uint32_t y, uint32_t w, uint32_t h)
{
    (void)x;
    (void)y;
    (void)w;
    (void)h;
}
uint32_t fb_width(void) { return 0; }
uint32_t fb_height(void) { return 0; }
uint32_t fb_pitch(void) { return 0; }
uint8_t fb_bpp(void) { return 0; }
uint8_t fb_pixel_format(void) { return 0; }
volatile void *fb_addr(void) { return 0; }
uint8_t *fb_back_buffer_for_gfx(void) { return 0; }

/* ---- splash ---- */

void splash_show(void) {}
void splash_set_progress(uint32_t permille) { (void)permille; }
void splash_note_log(void) {}
void splash_hide(void) {}

/* ---- gfx display manager C API ---- */

void gfx_init(void) {}
int gfx_active(void) { return 0; }
const char *gfx_active_name(void) { return "none"; }
void gfx_clear(uint32_t rgb) { (void)rgb; }
void gfx_fill_rect(uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                   uint32_t rgb)
{
    (void)x;
    (void)y;
    (void)w;
    (void)h;
    (void)rgb;
}
void gfx_present(void) {}
int gfx_present_rect(uint32_t x, uint32_t y, uint32_t w, uint32_t h)
{
    (void)x;
    (void)y;
    (void)w;
    (void)h;
    return -1;
}
int gfx_flip(uint32_t resource_id)
{
    (void)resource_id;
    return -1;
}
uint32_t gfx_fb_resource_id(void) { return 0; }
int gfx_mode(uint32_t *w, uint32_t *h, uint32_t *pitch, uint32_t *bpp)
{
    (void)w;
    (void)h;
    (void)pitch;
    (void)bpp;
    return -1;
}
void *gfx_cpu_base(void) { return 0; }
int gfx_caps(uint64_t *out_bits)
{
    if (out_bits) *out_bits = 0;
    return -1;
}
int gfx_caps_has(uint64_t cap)
{
    (void)cap;
    return 0;
}
const char *gfx_detail_mode(void) { return "simplified"; }
void gfx_alpha_blend_rect(uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                          uint32_t rgb, uint8_t alpha)
{
    (void)x;
    (void)y;
    (void)w;
    (void)h;
    (void)rgb;
    (void)alpha;
}
void gfx_blur_rect(uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                   uint32_t radius)
{
    (void)x;
    (void)y;
    (void)w;
    (void)h;
    (void)radius;
}
void gfx_shadow_rect(uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                     uint32_t blur, uint32_t color)
{
    (void)x;
    (void)y;
    (void)w;
    (void)h;
    (void)blur;
    (void)color;
}
void gfx_set_disable_drivers(int disable) { (void)disable; }
void gfx_set_disable_mask(uint32_t mask) { (void)mask; }
uint32_t gfx_get_disable_mask(void) { return 0; }
int gfx_is_driver_disabled(const char *name)
{
    (void)name;
    return 0;
}

/* ---- virtio-gpu ---- */

int virtio_gpu_submit_3d(uint32_t ctx_id, void *cmd_buf, uint32_t cmd_size)
{
    (void)ctx_id;
    (void)cmd_buf;
    (void)cmd_size;
    return -1;
}

/* ---- DRM / AXW display protocol ---- */

int drm_init(void) { return -1; }
void drm_cleanup(void) {}
long drm_sys_ioctl(int fd, uint32_t op, void *arg)
{
    (void)fd;
    (void)op;
    (void)arg;
    return -1;
}
void drm_gem_free(struct drm_gem_object *gem) { (void)gem; }

void axw_dev_init(void) {}
long axw_dev_read_conn(struct axw_conn *c, void *buf, size_t len)
{
    (void)c;
    (void)buf;
    (void)len;
    return -1;
}
long axw_dev_write_conn(struct axw_conn *c, const void *buf, size_t len)
{
    (void)c;
    (void)buf;
    (void)len;
    return -1;
}
int axw_dev_open_conn(int pid, int is_system)
{
    (void)pid;
    (void)is_system;
    return -1;
}
struct axw_conn *axw_dev_conn_at(int index)
{
    (void)index;
    return 0;
}
int axw_dev_conn_readable(int index)
{
    (void)index;
    return 0;
}
long axw_dev_ioctl(int conn_index, uint32_t op, void *arg)
{
    (void)conn_index;
    (void)op;
    (void)arg;
    return -1;
}
void axw_dev_ref_conn(int index) { (void)index; }
void axw_dev_close_conn(int conn_index) { (void)conn_index; }
