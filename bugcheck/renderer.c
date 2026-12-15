#include "bugcheck.h"
#include "bc_fb.h"
#include "font8x16.h"
#include "debugmode.h"
#include "string.h"
#include "bootsplash_assets.h"
#include "gfx/manager.h"

/* Emergency on-screen bugcheck renderer.
 *
 * Independent of axmui/axw/the compositor and of the normal console:
 * direct surface writes, static font, no allocation, no locking, no
 * scheduler. Runs with IRQs off after the other CPUs are stopped and the
 * serial report is already out, so a failure here cannot lose the
 * diagnostics that matter.
 *
 * Two display targets:
 *  - GOP scanout: QEMU/hosts without virtio-gpu read it directly.
 *  - virtio-gpu: after SET_SCANOUT the GOP BAR is no longer sampled, so
 *    the same screen is drawn into the guest backing and presented with
 *    an explicit flip+flush (bounded submits inside the driver).
 */

#define BC_COL_WHITE 0x00FFFFFFu
#define BC_COL_DIM   0x00B8C8DCu
#define BC_COL_HEAD  0x0066CCFFu
#define BC_COL_PROD_BG 0x000E2A4Au
#define BC_COL_DBG_BG  0x00000000u

struct bc_text {
    struct bc_surface *surf;
    uint32_t x, y;
    uint32_t margin_x;
    uint32_t scale;
    uint32_t fg, bg;
    int overflow;
};

static struct bc_text s_text;

static void draw_glyph_scaled(struct bc_surface *s, char c, uint32_t x,
                              uint32_t y, uint32_t scale, uint32_t fg,
                              uint32_t bg)
{
    unsigned int idx = (unsigned char)c - FONT_FIRST_CHAR;
    if (idx >= FONT_NUM_CHARS)
        return;
    for (int row = 0; row < FONT_HEIGHT; row++) {
        uint8_t bits = font8x16[idx][row];
        for (int col = 0; col < FONT_WIDTH; col++) {
            uint32_t color = (bits & (1u << (7 - col))) ? fg : bg;
            bc_surface_fill_rect(s, x + (uint32_t)col * scale,
                                 y + (uint32_t)row * scale, scale, scale,
                                 color);
        }
    }
}

static void bc_text_putc(void *arg, char c)
{
    (void)arg;
    struct bc_text *t = &s_text;
    if (!t->surf)
        return;
    uint32_t cw = FONT_WIDTH * t->scale;
    uint32_t ch = FONT_HEIGHT * t->scale;

    if (c == '\n') {
        t->x = t->margin_x;
        t->y += ch + 4 * t->scale;
        return;
    }
    if (c == '\r')
        return;
    if (c == '\t') {
        t->x = (t->x + 8 * cw) & ~(8 * cw - 1);
        return;
    }
    if (t->x + cw > t->surf->width - t->margin_x) {
        t->x = t->margin_x;
        t->y += ch + 4 * t->scale;
    }
    if (t->y + ch > t->surf->height) {
        t->overflow = 1;
        return;
    }
    draw_glyph_scaled(t->surf, c, t->x, t->y, t->scale, t->fg, t->bg);
    t->x += cw;
}

static void text_begin(struct bc_surface *s, uint32_t x, uint32_t y,
                       uint32_t scale, uint32_t fg, uint32_t bg)
{
    s_text.surf = s;
    s_text.x = x;
    s_text.y = y;
    s_text.margin_x = x;
    s_text.scale = scale;
    s_text.fg = fg;
    s_text.bg = bg;
    s_text.overflow = 0;
}

static void draw_logo_centered(struct bc_surface *s, uint32_t top)
{
    uint32_t lw = s->width / 3;
    if (lw > 320)
        lw = 320;
    if (lw < 120)
        lw = 120;
    if (lw > s->width)
        lw = s->width;
    uint32_t lh = lw * SPLASH_LOGO_H / SPLASH_LOGO_W;
    uint32_t x = (s->width - lw) / 2;
    bc_surface_draw_logo(s, x, top, lw, lh);
}

static void render_production(const struct bugcheck_ctx *ctx,
                              struct bc_surface *s)
{
    bc_surface_clear(s, BC_COL_PROD_BG);
    draw_logo_centered(s, 36);

    uint32_t margin = s->width > 640 ? 80 : 24;
    uint32_t logo_h = (s->width / 3 > 320 ? 320 : s->width / 3) *
                      SPLASH_LOGO_H / SPLASH_LOGO_W;
    uint32_t y = 36 + logo_h + 40;

    text_begin(s, margin, y, 2, BC_COL_WHITE, BC_COL_PROD_BG);
    bc_format(bc_text_putc, 0, "Something went wrong.\n");
    s_text.scale = 1;
    s_text.fg = BC_COL_DIM;
    bc_format(bc_text_putc, 0,
              "\n"
              "A critical system error occurred.\n"
              "The operating system cannot safely continue.\n"
              "\n");
    s_text.fg = BC_COL_WHITE;
    bc_format(bc_text_putc, 0, "Error code: AX_BUGCHECK_0x%08X\n",
              (unsigned)ctx->code);
    s_text.fg = BC_COL_DIM;
    if (kernel_bugcheck_restart())
        bc_format(bc_text_putc, 0,
                  "\nThis system will restart automatically.\n"
                  "Crash diagnostics were saved to the system log.\n");
    else
        bc_format(bc_text_putc, 0, "\nPlease restart your computer.\n");
}

static void render_debug(const struct bugcheck_ctx *ctx, struct bc_surface *s)
{
    bc_surface_clear(s, BC_COL_DBG_BG);
    uint32_t margin = 24;
    text_begin(s, margin, 16, 1, BC_COL_WHITE, BC_COL_DBG_BG);

    s_text.fg = BC_COL_HEAD;
    bc_format(bc_text_putc, 0, "AXIOME KERNEL BUGCHECK\n\n");
    s_text.fg = BC_COL_WHITE;
    bc_format(bc_text_putc, 0, "CRITICAL SYSTEM FAILURE  code=AX_BUGCHECK_0x%08X\n",
              (unsigned)ctx->code);
    if (ctx->vector >= 0)
        bc_format(bc_text_putc, 0, "Exception: %s (%d)  err=0x%lx\n",
                  bugcheck_exception_name(ctx->vector), ctx->vector,
                  (unsigned long)ctx->err_code);
    else
        bc_format(bc_text_putc, 0, "Software bugcheck\n");
    bc_format(bc_text_putc, 0, "Message: %s\n\n", ctx->message);

    s_text.fg = BC_COL_HEAD;
    bc_format(bc_text_putc, 0, "FAULT INFORMATION\n");
    s_text.fg = BC_COL_WHITE;
    bc_format(bc_text_putc, 0, "----------------------------------------\n");
    bc_format(bc_text_putc, 0, "Fault Address: 0x%lx\n",
              (unsigned long)ctx->fault_addr);
    bc_format(bc_text_putc, 0, "Instruction Pointer: 0x%lx\n",
              (unsigned long)ctx->rip);
    bc_format(bc_text_putc, 0, "Stack Pointer: 0x%lx\n",
              (unsigned long)ctx->rsp);
    bc_format(bc_text_putc, 0, "CR3: 0x%lx  user=%d\n",
              (unsigned long)ctx->cr3, ctx->user_mode);

    s_text.fg = BC_COL_HEAD;
    bc_format(bc_text_putc, 0, "\nEXECUTION CONTEXT\n");
    s_text.fg = BC_COL_WHITE;
    bc_format(bc_text_putc, 0, "----------------------------------------\n");
    bc_format(bc_text_putc, 0, "Current Process: %s (pid %d)\n",
              ctx->thread_name, ctx->pid);
    bc_format(bc_text_putc, 0, "CPU: %u (apic %u)\n",
              (unsigned)ctx->cpu_id, (unsigned)ctx->apic_id);

    s_text.fg = BC_COL_HEAD;
    bc_format(bc_text_putc, 0, "\nKERNEL INFORMATION\n");
    s_text.fg = BC_COL_WHITE;
    bc_format(bc_text_putc, 0, "----------------------------------------\n");
    bc_format(bc_text_putc, 0, "Subsystem: %s\n", ctx->subsystem);
    bc_format(bc_text_putc, 0, "Component: %s\n", ctx->component);

    if (ctx->nr_stack_frames > 0) {
        s_text.fg = BC_COL_HEAD;
        bc_format(bc_text_putc, 0, "\nSTACK TRACE\n");
        s_text.fg = BC_COL_WHITE;
        bc_format(bc_text_putc, 0, "----------------------------------------\n");
        int shown = ctx->nr_stack_frames < 6 ? ctx->nr_stack_frames : 6;
        for (int i = 0; i < shown; i++) {
            uint64_t off = 0;
            const char *sym = bugcheck_symbol_at(ctx->stack_frames[i], &off);
            if (sym)
                bc_format(bc_text_putc, 0, "#%d %s+0x%lx\n", i, sym,
                          (unsigned long)off);
            else
                bc_format(bc_text_putc, 0, "#%d 0x%lx\n", i,
                          (unsigned long)ctx->stack_frames[i]);
        }
    }

    s_text.fg = BC_COL_HEAD;
    bc_format(bc_text_putc, 0, "\nSYSTEM STATUS\n");
    s_text.fg = BC_COL_WHITE;
    bc_format(bc_text_putc, 0, "----------------------------------------\n");
    bc_format(bc_text_putc, 0, "Recovery: Unavailable\n");
    bc_format(bc_text_putc, 0, "System State: HALTED\n");
    if (kernel_bugcheck_restart())
        bc_format(bc_text_putc, 0, "Restart: automatic in %d s (dump saved)\n",
                  kernel_bugcheck_restart_delay_sec());
    bc_format(bc_text_putc, 0, "\n");
    bc_format(bc_text_putc, 0, "The system cannot safely continue.\n");

    if (s_text.overflow) {
        /* Pinned footer: the full report is on serial either way. */
        s_text.x = margin;
        s_text.y = s->height > 24 ? s->height - 24 : 0;
        s_text.fg = BC_COL_HEAD;
        bc_format(bc_text_putc, 0,
                  "Full diagnostics on the serial port.\n");
    }
    s_text.surf = 0;
}

static void draw_screen(const struct bugcheck_ctx *ctx, struct bc_surface *s)
{
    if (kernel_debug_mode())
        render_debug(ctx, s);
    else
        render_production(ctx, s);
    bc_surface_present(s);
}

void bugcheck_render_screen(const struct bugcheck_ctx *ctx)
{
    if (!ctx)
        return;

    struct bc_surface gop;
    int have_gop = bc_fb_gop_surface(&gop) == 0;
    if (have_gop)
        draw_screen(ctx, &gop);

    /* virtio-gpu owns the QEMU scanout after SET_SCANOUT: GOP writes are
     * then invisible. Mirror into its backing and flip the scanout back
     * to that resource, then present. Best-effort and after serial. */
    const char *active_name = gfx_active() ? gfx_active_name() : 0;
    if (active_name && strcmp(active_name, "virtio-gpu") == 0) {
        void *base = gfx_cpu_base();
        uint32_t vw = 0, vh = 0, vpitch = 0, vbpp = 0;
        if (base && gfx_mode(&vw, &vh, &vpitch, &vbpp) == 0 && vw && vh &&
            vpitch && vbpp) {
            struct bc_surface vs;
            vs.base = (uint8_t *)base;
            vs.width = vw;
            vs.height = vh;
            vs.pitch = vpitch;
            vs.bpp = (uint8_t)vbpp;
            vs.swap_rb = 0; /* B8G8R8X8 backing: canonical order */
            draw_screen(ctx, &vs);
            uint32_t rid = gfx_fb_resource_id();
            if (rid)
                gfx_flip(rid);
            gfx_present_rect(0, 0, vw, vh);
        }
    }
}
