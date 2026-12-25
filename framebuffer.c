#include "framebuffer.h"
#include "font_unicode.h"
#include "utf8.h"
#include "arch_mmu.h"
#include "pmm.h"
#include "input.h"
#include "printk.h"
#include <stddef.h>
#include <string.h>

#include "gfx/manager.h"
#include "sched.h"
#include "spinlock.h"

static struct {
    volatile uint8_t *addr;
    uint8_t *back_buffer;
    uint32_t width;
    uint32_t height;
    uint32_t pitch;
    uint8_t bpp;
    uint8_t type;
    uint32_t cursor_x;
    uint32_t cursor_y;
    uint32_t num_cols;
    uint32_t num_rows;
    uint32_t fg_color;
    uint32_t bg_color;
    int present;
    int dirty;
    uint32_t dirty_x;
    uint32_t dirty_y;
    uint32_t dirty_w;
    uint32_t dirty_h;
} fb;

struct fb_dirty_rect {
    uint32_t x;
    uint32_t y;
    uint32_t w;
    uint32_t h;
};

static spinlock_t s_fb_dirty_lock = SPINLOCK_INIT;

/* UTF-8 decoder state for the framebuffer console. printk (IRQ context) and
   sys_write (process context) both feed bytes through fb_putchar(), so the
   decoder state and the cursor are guarded by this lock. */
static utf8_decoder_t s_fb_utf8;
static spinlock_t s_fb_utf8_lock = SPINLOCK_INIT;

static inline uint8_t *fb_ptr(void)
{
    return fb.back_buffer ? fb.back_buffer : (uint8_t *)fb.addr;
}

/* WC buffers retire on full fill or on SFENCE. Without a fence the last
   partial 64-byte buffer can sit in the CPU indefinitely, so every burst
   of WC stores must close with one. */
static inline void fb_sfence(void)
{
    __asm__ volatile("sfence" ::: "memory");
}

void fb_init(uintptr_t addr, uint32_t width, uint32_t height,
             uint32_t pitch, uint8_t bpp, uint8_t type)
{
    fb.addr = (volatile uint8_t *)addr;
    fb.width = width;
    fb.height = height;
    fb.pitch = pitch;
    fb.bpp = bpp;
    fb.type = type;
    fb.cursor_x = 0;
    fb.cursor_y = 0;
    fb.fg_color = 0x00FFFFFF;
    fb.bg_color = 0x00000000;
    fb.back_buffer = 0;
    /* Keep present=0 while remapping: mmu_map_framebuffer() runs before
       vmm_init() and must not let a concurrent printk recurse into
       fb_putchar() with fb.addr still pointing at the unmapped phys addr
       (that #PF with only the boot null-IDT installed triple-faults). */
    fb.present = 0;
    fb.num_cols = width / FONT_WIDTH;
    fb.num_rows = height / FONT_HEIGHT;
    fb.dirty = 0;
    fb.dirty_w = 0;

    if (addr != 0 && width > 0 && height > 0)
    {
        /* mmu_map_framebuffer() maps this WC (PAT index 4) so pixel stores
           burst over PCIe instead of read-modify-writing per cache line. */
        fb.addr = (volatile uint8_t *)mmu_map_framebuffer(
            addr, (size_t)height * pitch);
        if (fb.addr)
        {
            __builtin_memset((void *)fb.addr, 0, (size_t)height * pitch);
            fb_sfence();
            fb.present = 1;
        }
    }
}

void fb_init_buffers(void)
{
    if (!fb.present)
        return;
    if (fb.back_buffer)
        return;

    size_t fb_size = (size_t)fb.pitch * fb.height;
    size_t num_frames = (fb_size + 0xFFF) >> 12;
    void *phys = pmm_alloc_frames(num_frames);
    if (!phys)
        return;

    fb.back_buffer = (uint8_t *)(uintptr_t)phys;
    __builtin_memset(fb.back_buffer, 0, fb_size);
}

int fb_active(void)
{
    return fb.present;
}

uint32_t fb_width(void)  { return fb.width; }
uint32_t fb_height(void) { return fb.height; }
uint32_t fb_pitch(void)  { return fb.pitch; }
uint8_t  fb_bpp(void)    { return fb.bpp; }
uint8_t  fb_pixel_format(void) { return fb.type; }
volatile void *fb_addr(void) { return fb.addr; }
uint8_t *fb_back_buffer_for_gfx(void) { return fb.back_buffer; }

static void mark_dirty(uint32_t x, uint32_t y, uint32_t w, uint32_t h)
{
    if (w == 0 || h == 0)
        return;

    unsigned long flags = spin_lock_irq(&s_fb_dirty_lock);
    uint32_t new_end_x = x + w;
    uint32_t new_end_y = y + h;

    if (fb.dirty_w == 0)
    {
        fb.dirty_x = x;
        fb.dirty_y = y;
        fb.dirty_w = w;
        fb.dirty_h = h;
    }
    else
    {
        if (x < fb.dirty_x) fb.dirty_x = x;
        if (y < fb.dirty_y) fb.dirty_y = y;
        if (new_end_x > fb.dirty_x + fb.dirty_w)
            fb.dirty_w = new_end_x - fb.dirty_x;
        if (new_end_y > fb.dirty_y + fb.dirty_h)
            fb.dirty_h = new_end_y - fb.dirty_y;
    }
    fb.dirty = 1;
    spin_unlock_irq(&s_fb_dirty_lock, flags);
}

static void set_pixel(uint32_t x, uint32_t y, uint32_t color)
{
    if (x >= fb.width || y >= fb.height)
        return;

    /* The GOP path always hands us 32bpp (see bootloader/gop.c), but be
       defensive: a future mode (24bpp) must not overflow into the next
       pixel. Only 32bpp is accelerated; other depths fall back to a byte
       writer. */
    uint8_t *p = fb_ptr() + (size_t)y * fb.pitch + (size_t)x * (fb.bpp / 8);
    if (fb.bpp == 32)
    {
        p[0] = (uint8_t)(color >> 0);
        p[1] = (uint8_t)(color >> 8);
        p[2] = (uint8_t)(color >> 16);
        p[3] = (uint8_t)(color >> 24);
    }
    else if (fb.bpp == 24)
    {
        p[0] = (uint8_t)(color >> 0);
        p[1] = (uint8_t)(color >> 8);
        p[2] = (uint8_t)(color >> 16);
    }
    else
    {
        /* Unknown depth: best-effort 32-bit store, clipped to the row. */
        size_t row_left = (size_t)fb.pitch - (size_t)x * (fb.bpp / 8);
        size_t n = row_left < 4 ? row_left : 4;
        for (size_t i = 0; i < n; i++)
            p[i] = (uint8_t)(color >> (i * 8));
    }
}

static void draw_glyph(uint32_t cp, uint32_t cell_x, uint32_t cell_y,
                       uint32_t fg, uint32_t bg)
{
    if (cell_x >= fb.num_cols || cell_y >= fb.num_rows)
        return;

    int idx = uni_font_lookup(cp);
    if (idx < 0)
        idx = uni_font_lookup((uint32_t)'?');   /* unrepresentable -> '?' */
    if (idx < 0)
        return;                                 /* no glyph at all */

    const uint8_t *bits = uni_font_bitmap[idx];
    uint32_t base_x = cell_x * FONT_WIDTH;
    uint32_t base_y = cell_y * FONT_HEIGHT;

    for (int row = 0; row < FONT_HEIGHT; row++)
    {
        uint8_t b = bits[row];
        for (int col = 0; col < FONT_WIDTH; col++)
        {
            uint32_t color = (b & (1 << (7 - col))) ? fg : bg;
            set_pixel(base_x + col, base_y + row, color);
        }
    }

    mark_dirty(base_x, base_y, FONT_WIDTH, FONT_HEIGHT);
}

static void __attribute__((unused)) fill_row(uint32_t row, uint32_t color)
{
    if (row >= fb.num_rows)
        return;
    uint8_t *ptr = fb_ptr();
    if (fb.bpp == 32)
    {
        for (uint32_t y = row * FONT_HEIGHT; y < (row + 1) * FONT_HEIGHT; y++)
        {
            uint32_t *line = (uint32_t *)(ptr + (size_t)y * fb.pitch);
            for (uint32_t x = 0; x < fb.width; x++)
                line[x] = color;
        }
    }
    else
    {
        /* Generic depth: paint pixel-by-pixel so pitch padding and short
           pixels are never overrun. Slower, but only used on non-32bpp. */
        for (uint32_t y = row * FONT_HEIGHT; y < (row + 1) * FONT_HEIGHT; y++)
            for (uint32_t x = 0; x < fb.width; x++)
                set_pixel(x, y, color);
    }
    mark_dirty(0, row * FONT_HEIGHT, fb.width, FONT_HEIGHT);
}

static void fill_lines(uint32_t y0, uint32_t y1, uint32_t color)
{
    /* Fill scanlines [y0, y1) with a solid color, honouring pitch. */
    if (y0 >= fb.height)
        return;
    if (y1 > fb.height)
        y1 = fb.height;
    if (y0 >= y1)
        return;
    uint8_t *ptr = fb_ptr();
    if (fb.bpp == 32 && color == 0)
    {
        __builtin_memset(ptr + (size_t)y0 * fb.pitch, 0,
                         (size_t)(y1 - y0) * fb.pitch);
        return;
    }
    if (fb.bpp == 32)
    {
        for (uint32_t y = y0; y < y1; y++)
        {
            uint32_t *line = (uint32_t *)(ptr + (size_t)y * fb.pitch);
            for (uint32_t x = 0; x < fb.width; x++)
                line[x] = color;
        }
        return;
    }
    for (uint32_t y = y0; y < y1; y++)
        for (uint32_t x = 0; x < fb.width; x++)
            set_pixel(x, y, color);
}

static void shift_rows_up(void)
{
    uint8_t *ptr = fb_ptr();
    uint32_t scroll_h = (fb.num_rows - 1) * FONT_HEIGHT;

    /* Overlapping rows: dst < src, must be memmove (memcpy is UB and gcc
       may vectorise it backwards, smearing glyphs). The kernel is
       freestanding with no memmove, so copy forward byte-wise: dst < src
       makes forward iteration safe. */
    for (uint32_t y = 0; y < scroll_h; y++)
    {
        uint8_t *dst = ptr + (size_t)y * fb.pitch;
        const uint8_t *src = ptr + (size_t)(y + FONT_HEIGHT) * fb.pitch;
        for (size_t i = 0; i < fb.pitch; i++)
            dst[i] = src[i];
    }
    /* Clear the freed text row AND any sub-glyph remainder strip below the
       text grid (e.g. 600px height with 16px font leaves 8px that the old
       code never scrolled or dirtied, leaving "uncleared" bars). */
    fill_lines(scroll_h, fb.height, fb.bg_color);
    /* One full-width dirty rect covers the scroll + clear, so fb_flush()
       can never leave the remainder strip stale. */
    mark_dirty(0, 0, fb.width, fb.height);
}

static uint64_t s_fb_flush_count;

uint64_t fb_flush_count(void)
{
    return __atomic_load_n(&s_fb_flush_count, __ATOMIC_RELAXED);
}

static void fb_flush_body(void)
{
    if (!fb.present || !fb.back_buffer)
        return;

    struct fb_dirty_rect rect;
    unsigned long dirty_flags = spin_lock_irq(&s_fb_dirty_lock);
    if (!fb.dirty)
    {
        spin_unlock_irq(&s_fb_dirty_lock, dirty_flags);
        return;
    }
    rect.x = fb.dirty_x;
    rect.y = fb.dirty_y;
    rect.w = fb.dirty_w;
    rect.h = fb.dirty_h;
    /* Detach this batch before copying. Writers that dirty the buffer while
       the copy is in progress create a new batch for the next flush. */
    fb.dirty = 0;
    fb.dirty_w = 0;
    fb.dirty_h = 0;
    spin_unlock_irq(&s_fb_dirty_lock, dirty_flags);

    __atomic_fetch_add(&s_fb_flush_count, 1, __ATOMIC_RELAXED);

    /* Copy only the dirty rectangle: a full-screen copy per glyph would
       push megabytes over PCIe for every character. WC stores burst per
       cache line; SFENCE retires the trailing partial buffer. */
    uint32_t bpp_bytes = (uint32_t)(fb.bpp / 8);
    if (bpp_bytes == 0)
        bpp_bytes = 4;
    uint32_t x0 = rect.x;
    uint32_t y0 = rect.y;
    uint32_t w = rect.w;
    uint32_t h = rect.h;

    if (x0 >= fb.width || y0 >= fb.height)
        return;
    if (x0 + w > fb.width)
        w = fb.width - x0;
    if (y0 + h > fb.height)
        h = fb.height - y0;

    uint8_t *dst_base = (uint8_t *)fb.addr;
    uint8_t *src_base = fb.back_buffer;
    size_t row_bytes = (size_t)w * bpp_bytes;
    size_t x_off = (size_t)x0 * bpp_bytes;
    for (uint32_t y = y0; y < y0 + h; y++)
        __builtin_memcpy(dst_base + (size_t)y * fb.pitch + x_off,
                         src_base + (size_t)y * fb.pitch + x_off,
                         row_bytes);
    fb_sfence();

    /* When virtio-gpu owns the QEMU scanout (SET_SCANOUT already happened),
       QEMU no longer reads the GOP BAR. The host only sees frames we push
       with TRANSFER_TO_HOST_2D + RESOURCE_FLUSH, so mirror the dirty rect
       into the guest backing (gfx_cpu_base) and present it.

       present_flush() -> virtio_gpu_submit() can call printk() on a submit
       failure, and printk -> fb_putchar() -> fb_flush(). Guard against that
       re-entry so a submit error cannot recurse into the queue; a nested
       call re-does the GOP mirror above but skips the virtio pass. */
    static int virtio_nesting = 0;
    if (gfx_active() && gfx_active_name() &&
        strcmp(gfx_active_name(), "virtio-gpu") == 0 && !virtio_nesting)
    {
        virtio_nesting = 1;
        void *vbase = gfx_cpu_base();
        if (vbase)
        {
            uint32_t vw = 0, vh = 0, vpitch = 0, vbpp = 0;
            gfx_mode(&vw, &vh, &vpitch, &vbpp);
            if (vpitch == 0)
                vpitch = fb.pitch;
            /* Clamp to the virtio mode defensively; present_flush() re-clamps. */
            uint32_t cw = w, ch = h;
            if (x0 >= vw || y0 >= vh)
            {
                cw = 0;
                ch = 0;
            }
            else
            {
                if (x0 + cw > vw)
                    cw = vw - x0;
                if (y0 + ch > vh)
                    ch = vh - y0;
            }
            if (cw && ch)
            {
                uint8_t *vdst = (uint8_t *)vbase;
                size_t rb = (size_t)cw * bpp_bytes;
                size_t xo = (size_t)x0 * bpp_bytes;
                for (uint32_t y = y0; y < y0 + ch; y++)
                    __builtin_memcpy(vdst + (size_t)y * vpitch + xo,
                                     src_base + (size_t)y * fb.pitch + xo,
                                     rb);
            }
        }
        gfx_present_rect(x0, y0, w, h);   /* TRANSFER+FLUSH; may printk -> re-enter */
        virtio_nesting = 0;
    }

}

/* Serializes the actual copies/submits (trylock: a re-entrant call
   from printk on the same CPU simply returns - the outer flush covers
   the dirty state). */
static spinlock_t s_fb_lock = SPINLOCK_INIT;

static void fb_flush_locked(void)
{
    if (!spin_trylock(&s_fb_lock))
        return;
    fb_flush_body();
    spin_unlock(&s_fb_lock);
}

/* ---- flush thread ----
   fb_flush() from arbitrary contexts (main loop, printk, syscalls)
   just signals the dedicated thread, which performs the potentially
   slow GOP copy + VirGL present without stalling the caller (the main
   loop's netdev polling used to wait behind fence waits). Before the
   thread is spawned (early boot splash) flushes stay synchronous. */
static spinlock_t s_fb_state_lock = SPINLOCK_INIT;
static struct thread *s_flush_thread;
static volatile int s_flush_wanted;
static int s_flush_skip;

void fb_configure_cmdline(const char *cmdline)
{
    const char *p = cmdline;
    while (p && *p)
    {
        while (*p == ' ' || *p == '\t')
            p++;
        const char *start = p;
        while (*p && *p != ' ' && *p != '\t')
            p++;
        size_t len = (size_t)(p - start);
        if (len >= 11 && __builtin_strncmp(start, "fbflushskip", 11) == 0 &&
            (len == 11 ||
             (len == 13 && start[11] == '=' && start[12] == '1') ||
             (len == 14 && start[11] == '=' &&
              __builtin_strncmp(start + 12, "on", 2) == 0)))
        {
            s_flush_skip = 1;
            return;
        }
    }
}

void fb_flush(void)
{
    struct thread *ft;
    unsigned long flags = spin_lock_irq(&s_fb_state_lock);
    ft = s_flush_thread;
    if (ft && ft != sched_current())
        s_flush_wanted = 1;
    spin_unlock_irq(&s_fb_state_lock, flags);
    if (!ft || ft == sched_current())
    {
        fb_flush_locked();
        return;
    }
}

static void fb_flush_main(void *arg)
{
    (void)arg;
    for (;;)
    {
        unsigned long flags = spin_lock_irq(&s_fb_state_lock);
        int wanted = s_flush_wanted;
        s_flush_wanted = 0;
        spin_unlock_irq(&s_fb_state_lock, flags);
        if (wanted)
            fb_flush_locked();
        else
            sched_sleep_ns(1000000ULL);
    }
}

struct thread *fb_flush_thread(void)
{
    unsigned long flags = spin_lock_irq(&s_fb_state_lock);
    struct thread *ft = s_flush_thread;
    spin_unlock_irq(&s_fb_state_lock, flags);
    return ft;
}

void fb_restart_flush_thread_if_dead(void)
{
    unsigned long flags = spin_lock_irq(&s_fb_state_lock);
    if (s_flush_thread && s_flush_thread->state == THREAD_ZOMBIE)
        s_flush_thread = 0;
    spin_unlock_irq(&s_fb_state_lock, flags);
    fb_start_flush_thread();
}

void fb_start_flush_thread(void)
{
    if (s_flush_skip)
    {
        printk("fbflush: worker disabled by fbflushskip\n");
        return;
    }
    if (s_flush_thread)
        return;
    struct thread *t = sched_spawn(fb_flush_main, 0, "fbflush");
    if (!t)
        return;
    unsigned long flags = spin_lock_irq(&s_fb_state_lock);
    s_flush_thread = t;
    spin_unlock_irq(&s_fb_state_lock, flags);
}

void fb_putchar(char c)
{
    if (!fb.present)
        return;
    /* A GUI desktop owns the screen while the input grab is held: its dumb
       buffer is the scanout source, so console glyphs would only flicker
       for one frame before the next PRESENT overwrites them. Stay quiet on
       the display (serial + klog keep logging). */
    if (input_gui_grabbed())
        return;

    uint8_t b = (uint8_t)c;

    /* Control characters act immediately and reset any pending UTF-8
       sequence, so a partial sequence never leaks across lines. */
    if (b == '\n' || b == '\r' || b == '\t' || b == '\b')
    {
        utf8_reset(&s_fb_utf8);
        goto apply_control;
    }
    if (b < 0x20 || b == 0x7F)
    {
        utf8_reset(&s_fb_utf8);
        goto done;
    }

    /* Decode one UTF-8 byte. printk (IRQ context) and sys_write (process
       context) both feed bytes here, so guard the decoder state. */
    unsigned long flags = spin_lock_irq(&s_fb_utf8_lock);
    utf8_result_t r = utf8_decode(&s_fb_utf8, b);
    if (r == UTF8_OK)
    {
        uint32_t cp = s_fb_utf8.codepoint;
        int idx = uni_font_lookup(cp);
        if (idx < 0)
            idx = uni_font_lookup((uint32_t)'?');
        if (idx >= 0)
            draw_glyph(cp, fb.cursor_x, fb.cursor_y, fb.fg_color, fb.bg_color);
        fb.cursor_x++;
    }
    else if (r == UTF8_INVALID)
    {
        /* Malformed byte: draw a replacement glyph and advance one cell. */
        int idx = uni_font_lookup((uint32_t)'?');
        if (idx >= 0)
            draw_glyph((uint32_t)'?', fb.cursor_x, fb.cursor_y,
                       fb.fg_color, fb.bg_color);
        fb.cursor_x++;
    }
    /* UTF8_INCOMPLETE: accumulate the byte, advance the cursor only once
       the codepoint is complete. */
    spin_unlock_irq(&s_fb_utf8_lock, flags);
    goto done;

apply_control:
    switch (b)
    {
        case '\n':
            fb.cursor_x = 0;
            fb.cursor_y++;
            break;
        case '\r':
            fb.cursor_x = 0;
            break;
        case '\t':
            fb.cursor_x = (fb.cursor_x + 8) & ~7;
            break;
        case '\b':
            if (fb.cursor_x > 0)
                fb.cursor_x--;
            break;
    }

done:
    if (fb.cursor_x >= fb.num_cols)
    {
        fb.cursor_x = 0;
        fb.cursor_y++;
    }

    while (fb.cursor_y >= fb.num_rows)
    {
        shift_rows_up();
        fb.cursor_y--;
    }

    if (fb.back_buffer)
        fb_flush();
    else
        fb_sfence();
}

void fb_write(const char *s)
{
    if (!fb.present || !s)
        return;
    if (!*s)
        return;
    while (*s)
        fb_putchar(*s++);
    if (fb.back_buffer)
        fb_flush();
    else
        fb_sfence();
}

void fb_scroll(void)
{
    if (!fb.present)
        return;
    shift_rows_up();
    fb.cursor_y = fb.num_rows - 1;
    if (fb.back_buffer)
        fb_flush();
    else
        fb_sfence();
}

void fb_clear(void)
{    if (!fb.present)
        return;
    /* Honour bg_color (fast memset when black). The old code always cleared
       to zero bytes, so a non-black bg left "uncleared" coloured streaks
       after scroll vs clear. */
    fill_lines(0, fb.height, fb.bg_color);    fb.cursor_x = 0;
    fb.cursor_y = 0;
    mark_dirty(0, 0, fb.width, fb.height);
    if (fb.back_buffer)
        fb_flush();
    else
        fb_sfence();}

void fb_set_color(uint32_t fg, uint32_t bg)
{
    fb.fg_color = fg;
    fb.bg_color = bg;
}

void fb_get_color(uint32_t *fg, uint32_t *bg)
{
    if (fg) *fg = fb.fg_color;
    if (bg) *bg = fb.bg_color;
}

void fb_set_cursor(uint32_t x, uint32_t y)
{
    if (x < fb.num_cols) fb.cursor_x = x;
    if (y < fb.num_rows) fb.cursor_y = y;
}

void fb_get_cursor(uint32_t *x, uint32_t *y)
{
    if (x) *x = fb.cursor_x;
    if (y) *y = fb.cursor_y;
}

void fb_putchar_at(char c, uint32_t x, uint32_t y, uint32_t fg, uint32_t bg)
{
    if (!fb.present)
        return;
    if (input_gui_grabbed())
        return;
    draw_glyph(c, x, y, fg, bg);
    if (fb.back_buffer)
        fb_flush();
    else
        fb_sfence();
}

void fb_mark_dirty(uint32_t x, uint32_t y, uint32_t w, uint32_t h)
{
    if (!fb.present || w == 0 || h == 0)
        return;
    if (x >= fb.width || y >= fb.height)
        return;
    if (x + w > fb.width)
        w = fb.width - x;
    if (y + h > fb.height)
        h = fb.height - y;
    mark_dirty(x, y, w, h);
}
