/* kernel/drm/drm.c — DRM core: device, file, minor, ioctl dispatcher.
   Wraps the existing GOP framebuffer as a KMS device. */

#include "drm/drm.h"
#include "drm/drm_ioctl.h"
#include "drm/kms.h"
#include "drm/gem.h"
#include "driver.h"
#include "printk.h"
#include "string.h"
#include "slab.h"
#include "pmm.h"
#include "vmm.h"
#include "framebuffer.h"
#include "gfx/manager.h"
#include "sched.h"
#include "syscall.h"
#include <stddef.h>

/* ---- global DRM device (single card, GOP-backed) ---- */
struct drm_device *g_drm_dev;

/* ---- file table (per-process drm_file instances) ---- */
#define DRM_MAX_FILES 16
static struct drm_file g_drm_files[DRM_MAX_FILES];

static struct drm_file *drm_file_alloc(void)
{
    for (int i = 0; i < DRM_MAX_FILES; i++)
    {
        if (!g_drm_files[i].dev)
        {
            __builtin_memset(&g_drm_files[i], 0, sizeof(g_drm_files[i]));
            return &g_drm_files[i];
        }
    }
    return 0;
}

static void drm_file_free(struct drm_file *file)
{
    if (!file)
        return;
    if (file->is_master && g_drm_dev && g_drm_dev->master_file == file)
    {
        g_drm_dev->master_file = 0;
        g_drm_dev->master_fd = -1;
    }
    __builtin_memset(file, 0, sizeof(*file));
}

/* Resolve the struct drm_file for a VFS fd. All DRM ioctls share the
   default file (the device read/write path passes fd 0). */
static struct drm_file *drm_file_for_fd(int fd)
{
    (void)fd;
    for (int i = 0; i < DRM_MAX_FILES; i++)
        if (g_drm_files[i].dev)
            return &g_drm_files[i];
    return 0;
}

/* ---- DRM ioctl handlers ---- */

static long drm_ioctl_get_resources(struct drm_file *file, void *arg)
{
    (void)file;
    struct drm_resource *res = (struct drm_resource *)arg;
    if (!res)
        return -1;
    __builtin_memset(res, 0, sizeof(*res));
    if (!g_drm_dev)
        return -1;
    res->count_connectors = g_drm_dev->num_connectors;
    res->count_crtcs = g_drm_dev->num_crtcs;
    res->count_encoders = 0;
    res->count_fbs = g_drm_dev->num_fbs;
    if (g_drm_dev->num_crtcs > 0)
    {
        struct drm_crtc *c = g_drm_dev->crtcs;
        res->min_width = c->width ? c->width : 640;
        res->min_height = c->height ? c->height : 480;
        res->max_width = c->width ? c->width : 1920;
        res->max_height = c->height ? c->height : 1080;
    }
    return 0;
}

static long drm_ioctl_get_connector(struct drm_file *file, void *arg)
{
    (void)file;
    struct drm_connector_info *ci = (struct drm_connector_info *)arg;
    if (!ci || !g_drm_dev || g_drm_dev->num_connectors == 0)
        return -1;
    __builtin_memset(ci, 0, sizeof(*ci));
    struct drm_connector *conn = g_drm_dev->connectors;
    ci->connector_id = conn->id;
    ci->connector_type = conn->type;
    ci->connection = conn->status;
    ci->mm_count = conn->num_modes;
    ci->mm_list_ptr = 0; /* modes copied inline if needed */
    return 0;
}

static long drm_ioctl_get_crtc(struct drm_file *file, void *arg)
{
    (void)file;
    struct drm_crtc_info *cr = (struct drm_crtc_info *)arg;
    if (!cr || !g_drm_dev || g_drm_dev->num_crtcs == 0)
        return -1;
    __builtin_memset(cr, 0, sizeof(*cr));
    struct drm_crtc *c = g_drm_dev->crtcs;
    cr->crtc_id = c->id;
    cr->fb_id = c->fb_id;
    cr->x = c->x;
    cr->y = c->y;
    cr->width = c->width;
    cr->height = c->height;
    cr->mode_valid = c->mode_valid ? 1 : 0;
    return 0;
}

static struct drm_crtc *drm_crtc_find(uint32_t id)
{
    if (id == 0)
        return g_drm_dev->crtcs;
    if (id > (uint32_t)g_drm_dev->num_crtcs)
        return 0;
    return &g_drm_dev->crtcs[id - 1];
}

static long drm_ioctl_set_crtc(struct drm_file *file, void *arg)
{
    (void)file;
    struct drm_mode_crtc *req = (struct drm_mode_crtc *)arg;
    if (!req || !g_drm_dev || g_drm_dev->num_crtcs == 0)
        return -1;
    /* The request may name a crtc; default to the first one. */
    struct drm_crtc *c = drm_crtc_find(req->crtc_id);
    if (!c)
        return -1;
    /* Accept any requested mode: apply the new geometry. A zero
       hdisplay/vdisplay means "keep the current mode". */
    c->fb_id = req->fb_id;
    c->x = req->x;
    c->y = req->y;
    if (req->mode_valid && req->mode.hdisplay && req->mode.vdisplay)
    {
        c->width = req->mode.hdisplay;
        c->height = req->mode.vdisplay;
        c->mode = req->mode;
        c->mode_valid = 1;
    }
    else
    {
        c->mode_valid = req->mode_valid ? 1 : 0;
    }
    return 0;
}

/* Resolve a framebuffer by id. A raw GEM handle is wrapped in a new
   framebuffer so it can be presented. A raw GEM handle is only visible
   to the file that created it. */
static struct drm_framebuffer *drm_fb_resolve(struct drm_file *file,
                                             uint32_t fb_id)
{
    if (!g_drm_dev)
        return 0;
    for (int i = 0; i < g_drm_dev->num_fbs; i++)
    {
        if (g_drm_dev->fbs[i].id == fb_id)
            return &g_drm_dev->fbs[i];
    }
    struct drm_gem_object *gem = drm_gem_lookup_handle(g_drm_dev, fb_id);
    if (!gem || !gem->phys)
        return 0;
    if (!file || gem->owner != file)
        return 0;
    /* Reuse the cached wrap for this GEM: previously every flip
       allocated a fresh fb (id=1) that was never freed/registered -
       a leak per flip at 60 fps, and fb destroy dropped a GEM ref
       alloc never took (framebuffer_alloc now pins). */
    {
        static struct drm_framebuffer *cached_fb;
        static struct drm_gem_object *cached_gem;
        if (cached_fb && cached_gem == gem)
            return cached_fb;
        struct drm_framebuffer *old = cached_fb;
        cached_fb = 0;
        cached_gem = 0;
        struct drm_framebuffer *fb = drm_framebuffer_alloc(g_drm_dev, 0, 0,
                                                           0, 32,
                                                           DRM_FORMAT_XRGB8888,
                                                           gem);
        if (fb)
        {
            cached_fb = fb;
            cached_gem = gem;
        }
        if (old)
            drm_framebuffer_free(old);
        if (!fb)
            return 0;
        /* Fill geometry below via the shared path: fall through with
           fb set by jumping over the alloc at the end. */
        {
            uint32_t w = 0, h = 0, pitch = gem->pitch;
            if (g_drm_dev->num_crtcs > 0)
            {
                w = g_drm_dev->crtcs[0].width;
                h = g_drm_dev->crtcs[0].height;
            }
            if (!pitch)
                pitch = w ? w * 4 : 0;
            fb->width = w;
            fb->height = h;
            fb->pitch = pitch;
        }
        return fb;
    }
    /* Fall back to the first crtc's geometry when the gem does not
       carry pitch/height information. */
    uint32_t w = 0, h = 0, pitch = gem->pitch;
    if (g_drm_dev->num_crtcs > 0)
    {
        w = g_drm_dev->crtcs[0].width;
        h = g_drm_dev->crtcs[0].height;
    }
    if (!pitch)
        pitch = w ? w * 4 : 0;
    struct drm_framebuffer *fb = drm_framebuffer_alloc(g_drm_dev, w, h,
                                                       pitch, 32,
                                                       DRM_FORMAT_XRGB8888,
                                                       gem);
    if (!fb || !fb->gem)
        return 0;
    return fb;
}

static long drm_ioctl_page_flip(struct drm_file *file, void *arg)
{
    (void)file;
    struct drm_mode_page_flip *pf = (struct drm_mode_page_flip *)arg;
    if (!pf || !g_drm_dev || g_drm_dev->num_crtcs == 0)
        return -1;
    struct drm_crtc *c = g_drm_dev->crtcs;

    /* Resolve the target framebuffer: either a registered framebuffer
       or a raw GEM handle (wrapped on demand). */
    struct drm_framebuffer *fb = drm_fb_resolve(file, pf->fb_id);
    if (!fb || !fb->gem)
        return -1;

    /* A page flip makes `fb` the scanout of the crtc. */
    c->fb_id = fb->id;
    c->fb = fb;
    c->width = fb->width;
    c->height = fb->height;

    /* Copy the target framebuffer's pixels into the presentation
       destination: the GOP BAR while GOP owns the scanout, or the
       virtio-gpu guest backing once virtio-gpu took SET_SCANOUT.
       That is the DRI -> gfx connection: the compositor renders
       into a GEM scanout buffer, page-flips it here, and we push
       it to the host with TRANSFER+FLUSH instead of writing the
       now-detached GOP BAR. */
    if (!fb->gem || !fb->gem->phys)
        return -1;
    uint8_t *src_px = (uint8_t *)(uintptr_t)fb->gem->phys;
    uint32_t width = fb->width;
    uint32_t height = fb->height;
    uint32_t pitch = fb->pitch ? fb->pitch : width * 4;
    int is_virtio = gfx_active() && gfx_active_name() &&
                    strcmp(gfx_active_name(), "virtio-gpu") == 0;
    uint8_t *dest = (uint8_t *)fb_addr();
    if (is_virtio)
    {
        void *vbase = gfx_cpu_base();
        if (vbase)
            dest = (uint8_t *)vbase;
    }
    if (!dest)
        return -1;
    for (uint32_t y = 0; y < height; y++)
    {
        __builtin_memcpy(dest + (size_t)y * pitch,
                         src_px + (size_t)y * pitch,
                         (size_t)width * 4);
    }
    __asm__ volatile("sfence" ::: "memory");

    if (is_virtio)
    {
        /* virtio-gpu owns the scanout: push the frame to the host
           with TRANSFER+FLUSH. */
        gfx_present_rect(0, 0, width, height);
    }
    else
    {
        /* GOP: present the fb's backing buffer (fb_flush). */
        drm_kms_page_flip(c, fb);
    }
    return 0;
}

static long drm_ioctl_dirtyfb(struct drm_file *file, void *arg)
{
    struct drm_mode_dirtyfb *df = (struct drm_mode_dirtyfb *)arg;
    struct drm_framebuffer *fb;
    struct drm_gem_object *gem;
    uint32_t x, y, w, h, pitch;
    uint8_t *src_px, *dest;
    int is_virtio;
    if (!df || !g_drm_dev)
        return -1;
    fb = drm_fb_resolve(file, df->fb_id);
    if (!fb || !fb->gem || !fb->gem->phys)
        return -1;
    gem = fb->gem;
    x = df->x;
    y = df->y;
    w = df->w;
    h = df->h;
    if (df->num_clips > 0 && df->clips_ptr)
    {
        /* First clip wins: {x1, y1, x2, y2} in user memory. */
        uint32_t clip[4];
        if (copy_from_user(clip, (void *)(uintptr_t)df->clips_ptr,
                           sizeof(clip)) < 0)
            return -1;
        x = clip[0];
        y = clip[1];
        w = clip[2] >= clip[0] ? clip[2] - clip[0] : 0;
        h = clip[3] >= clip[1] ? clip[3] - clip[1] : 0;
    }
    if (w == 0 || h == 0)
    {
        /* Legacy callers with no rect: whole framebuffer. */
        x = 0;
        y = 0;
        w = fb->width;
        h = fb->height;
    }
    if (x >= fb->width || y >= fb->height)
        return 0;
    if (x + w > fb->width)
        w = fb->width - x;
    if (y + h > fb->height)
        h = fb->height - y;
    if (w == 0 || h == 0)
        return 0;
    /* Copy only the damaged rows GEM -> scanout (same dest selection
       as page-flip). This is the fast path for cursor moves, typing
       and other small updates: no full-frame memcpy per flip. */
    pitch = fb->pitch ? fb->pitch : fb->width * 4;
    src_px = (uint8_t *)(uintptr_t)gem->phys;
    is_virtio = gfx_active() && gfx_active_name() &&
                strcmp(gfx_active_name(), "virtio-gpu") == 0;
    dest = (uint8_t *)fb_addr();
    if (is_virtio)
    {
        void *vbase = gfx_cpu_base();
        if (vbase)
            dest = (uint8_t *)vbase;
    }
    if (!dest)
        return -1;
    for (uint32_t row = 0; row < h; row++)
    {
        uint8_t *srow = src_px + (size_t)(y + row) * pitch + (size_t)x * 4;
        uint8_t *drow = dest + (size_t)(y + row) * pitch + (size_t)x * 4;
        __builtin_memcpy(drow, srow, (size_t)w * 4);
    }
    __asm__ volatile("sfence" ::: "memory");
    if (is_virtio)
        gfx_present_rect(x, y, w, h);
    fb->dirty = 1;
    fb->dirty_x = x;
    fb->dirty_y = y;
    fb->dirty_w = w;
    fb->dirty_h = h;
    return 0;
}

static long drm_ioctl_gem_create(struct drm_file *file, void *arg)
{
    (void)file;
    struct drm_gem_create *req = (struct drm_gem_create *)arg;
    if (!req || !g_drm_dev)
        return -1;
    if (req->size == 0)
        return -1;
    struct drm_gem_object *gem = drm_gem_alloc(g_drm_dev, req->size);
    if (!gem)
        return -1;
    gem->owner = file;
    gem_track_owned(gem);
    req->handle = gem->handle;
    return 0;
}

static long drm_ioctl_gem_mmap(struct drm_file *file, void *arg)
{
    struct drm_gem_mmap *req = (struct drm_gem_mmap *)arg;
    if (!req || !g_drm_dev)
        return -1;
    /* Offset encoding: high 32 bits = GEM handle, low 32 = byte offset.
       drm_sys_mmap() decodes this and maps the gem pages userside. */
    struct drm_gem_object *gem = drm_gem_lookup_handle(g_drm_dev, req->handle);
    if (!gem || gem->owner != file)
        return -1;
    req->offset = ((uint64_t)req->handle << 32);
    req->size = gem->size;
    return 0;
}

static long drm_ioctl_gem_free(struct drm_file *file, void *arg)
{
    (void)file;
    struct drm_gem_free *req = (struct drm_gem_free *)arg;
    if (!req || !g_drm_dev)
        return -1;
    if (req->handle == 0)
        return -1;
    struct drm_gem_object *gem = drm_gem_lookup_handle(g_drm_dev, req->handle);
    if (!gem || gem->owner != file)
        return -1;
    drm_gem_free(gem);
    return 0;
}

static long drm_ioctl_get_mode(struct drm_file *file, void *arg)
{
    (void)file;
    if (!g_drm_dev || g_drm_dev->num_crtcs == 0)
        return -1;
    struct drm_crtc *c = g_drm_dev->crtcs;
    uint32_t *out = (uint32_t *)arg;
    out[0] = c->width;
    out[1] = c->height;
    out[2] = c->width * 4;   /* pitch */
    out[3] = 32;             /* bpp */
    out[4] = DRM_FORMAT_XRGB8888;
    return 0;
}

static long drm_ioctl_get_caps(struct drm_file *file, void *arg)
{
    (void)file;
    struct drm_get_caps *caps = (struct drm_get_caps *)arg;
    if (!caps)
        return -1;
    uint64_t bits = 0;
    if (gfx_caps(&bits) == 0)
    {
        caps->caps = bits;
    }
    else
    {
        caps->caps = 0;
    }
    const char *mode = gfx_detail_mode();
    caps->detail = (mode && mode[0] == 'd') ? 1u : 0u;
    return 0;
}

static long drm_ioctl_set_master(struct drm_file *file, void *arg)
{
    (void)arg;
    if (!g_drm_dev || !file)
        return -1;
    /* Only the system role may take the DRM master role. */
    struct thread *t = sched_current();
    if (!t || t->role != ROLE_SYSTEM)
        return -1;
    if (g_drm_dev->master_file && g_drm_dev->master_file != file)
        return -1; /* EBUSY: another client is master */
    g_drm_dev->master_file = file;
    g_drm_dev->master_fd = 0; /* fd not tracked here */
    file->is_master = 1;
    printk("DRM: master set\n");
    return 0;
}

static long drm_ioctl_drop_master(struct drm_file *file, void *arg)
{
    (void)arg;
    if (!g_drm_dev || !g_drm_dev->master_file || !file)
        return -1;
    if (g_drm_dev->master_file != file)
        return -1;
    g_drm_dev->master_file = 0;
    g_drm_dev->master_fd = -1;
    file->is_master = 0;
    printk("DRM: master dropped\n");
    return 0;
}

/* ---- GET_PLANES ---- */

static long drm_ioctl_get_planes(struct drm_file *file, void *arg)
{
    (void)file;
    struct drm_plane_list *out = (struct drm_plane_list *)arg;
    if (!out || !g_drm_dev || !g_drm_dev->planes)
        return -1;
    uint32_t total = g_drm_dev->num_planes;
    uint32_t n = total < DRM_MAX_PLANES ? total : DRM_MAX_PLANES;
    __builtin_memset(out, 0, sizeof(*out));
    out->count = total;
    for (uint32_t i = 0; i < n; i++)
        out->planes[i] = g_drm_dev->planes[i];
    return 0;
}

/* ---- GET_VBLANK ---- */

static long drm_ioctl_get_vblank(struct drm_file *file, void *arg)
{
    (void)file;
    struct drm_vblank_req *req = (struct drm_vblank_req *)arg;
    if (!req || !g_drm_dev || g_drm_dev->num_crtcs == 0)
        return -1;
    struct drm_crtc *c = &g_drm_dev->crtcs[0];
    if (req->crtc_id != 0 && req->crtc_id <= (uint32_t)g_drm_dev->num_crtcs)
        c = &g_drm_dev->crtcs[req->crtc_id - 1];
    struct drm_vblank *out =
        (struct drm_vblank *)((uint8_t *)arg + sizeof(struct drm_vblank_req));
    out->vblank_id = c->id;
    out->flags = 0;
    out->x = c->x;
    out->y = c->y;
    out->width = c->width;
    out->height = c->height;
    out->refresh = c->mode.vrefresh ? c->mode.vrefresh : 60;
    return 0;
}

/* ---- SET_ATOMIC ---- */

static long drm_ioctl_set_atomic(struct drm_file *file, void *arg)
{
    (void)file;
    struct drm_atomic_commit *commit = (struct drm_atomic_commit *)arg;
    if (!commit || !g_drm_dev || commit->count > DRM_MAX_PLANES)
        return -1;
    for (uint32_t i = 0; i < commit->count; i++)
    {
        struct drm_mode_crtc *req = &commit->sets[i];
        if (!req)
            return -1;
        struct drm_crtc *c = drm_crtc_find(req->crtc_id);
        if (!c)
            return -1;
        c->fb_id = req->fb_id;
        c->x = req->x;
        c->y = req->y;
        if (req->mode_valid && req->mode.hdisplay && req->mode.vdisplay)
        {
            c->width = req->mode.hdisplay;
            c->height = req->mode.vdisplay;
            c->mode = req->mode;
            c->mode_valid = 1;
        }
        else
        {
            c->mode_valid = req->mode_valid ? 1 : 0;
        }
        if (req->fb_id)
        {
            struct drm_framebuffer *fb = drm_fb_resolve(file, req->fb_id);
            if (!fb || !fb->gem)
                return -1;
            c->fb = fb;
            c->fb_id = fb->id;
            c->width = fb->width;
            c->height = fb->height;
        }
    }
    return 0;
}

/* ---- ioctl argument sizing ----
   Each DRM ioctl has its own argument struct; the syscall layer must copy
   exactly that many bytes (in and out), not a fixed 64. */

#define DRM_IOCTL_MAX_ARG 512

/* Returns the size of the ioctl argument buffer for `op`, 0 for ops that
   take no argument, or (size_t)-1 for an unknown op. */
static size_t drm_ioctl_arg_size(uint32_t op)
{
    switch (op)
    {
        case DRM_IOCTL_GET_RESOURCES:   return sizeof(struct drm_resource);
        case DRM_IOCTL_GET_CONNECTOR:   return sizeof(struct drm_connector_info);
        case DRM_IOCTL_GET_CRTC:        return sizeof(struct drm_crtc_info);
        case DRM_IOCTL_SET_CRTC:        return sizeof(struct drm_mode_crtc);
        case DRM_IOCTL_PAGE_FLIP:       return sizeof(struct drm_mode_page_flip);
        case DRM_IOCTL_DIRTYFB:         return sizeof(struct drm_mode_dirtyfb);
        case DRM_IOCTL_GEM_CREATE:      return sizeof(struct drm_gem_create);
        case DRM_IOCTL_GEM_MMAP:        return sizeof(struct drm_gem_mmap);
        case DRM_IOCTL_GEM_FREE:        return sizeof(struct drm_gem_free);
        case DRM_IOCTL_GET_MODE:        return sizeof(uint32_t) * 5;
        case DRM_IOCTL_GET_CAPS:        return sizeof(struct drm_get_caps);
        case DRM_IOCTL_GET_PLANES:      return sizeof(struct drm_plane_list);
        case DRM_IOCTL_GET_VBLANK:
            return sizeof(struct drm_vblank_req) + sizeof(struct drm_vblank);
        case DRM_IOCTL_SET_ATOMIC:      return sizeof(struct drm_atomic_commit);
        case DRM_IOCTL_SET_MASTER:
        case DRM_IOCTL_DROP_MASTER:
            return 0;
        default:
            return (size_t)-1;
    }
}

/* ---- main ioctl dispatcher ---- */

int drm_ioctl(struct drm_file *file, uint32_t op, void *arg)
{
    /* Mutating KMS ops require the master file (or a SYSTEM caller):
       previously any fd reaching this dispatcher could modeset and
       flip scanout. SET_MASTER itself is SYSTEM-gated in its handler. */
    if ((op == DRM_IOCTL_SET_CRTC || op == DRM_IOCTL_PAGE_FLIP ||
         op == DRM_IOCTL_DIRTYFB || op == DRM_IOCTL_SET_ATOMIC) &&
        file && !file->is_master)
    {
        struct thread *t = sched_current();
        if (!t || t->role != ROLE_SYSTEM)
            return -1;
    }
    switch (op)
    {
        case DRM_IOCTL_GET_RESOURCES:
            return drm_ioctl_get_resources(file, arg);
        case DRM_IOCTL_GET_CONNECTOR:
            return drm_ioctl_get_connector(file, arg);
        case DRM_IOCTL_GET_CRTC:
            return drm_ioctl_get_crtc(file, arg);
        case DRM_IOCTL_SET_CRTC:
            return drm_ioctl_set_crtc(file, arg);
        case DRM_IOCTL_PAGE_FLIP:
            return drm_ioctl_page_flip(file, arg);
        case DRM_IOCTL_DIRTYFB:
            return drm_ioctl_dirtyfb(file, arg);
        case DRM_IOCTL_GEM_CREATE:
            return drm_ioctl_gem_create(file, arg);
        case DRM_IOCTL_GEM_MMAP:
            return drm_ioctl_gem_mmap(file, arg);
        case DRM_IOCTL_GEM_FREE:
            return drm_ioctl_gem_free(file, arg);
        case DRM_IOCTL_GET_MODE:
            return drm_ioctl_get_mode(file, arg);
        case DRM_IOCTL_GET_CAPS:
            return drm_ioctl_get_caps(file, arg);
        case DRM_IOCTL_SET_MASTER:
            return drm_ioctl_set_master(file, arg);
        case DRM_IOCTL_DROP_MASTER:
            return drm_ioctl_drop_master(file, arg);
        case DRM_IOCTL_GET_PLANES:
            return drm_ioctl_get_planes(file, arg);
        case DRM_IOCTL_GET_VBLANK:
            return drm_ioctl_get_vblank(file, arg);
        case DRM_IOCTL_SET_ATOMIC:
            return drm_ioctl_set_atomic(file, arg);
        default:
            printk("DRM: unknown ioctl 0x%x\n", op);
            return -1;
    }
}

/* ---- C ABI for syscall layer ---- */

long drm_sys_read(int fd, void *buf, size_t len)
{
    struct drm_file *file = drm_file_for_fd(fd);
    (void)buf; (void)len;
    /* GET_MODE via read for compat */
    if (len == sizeof(uint32_t) * 5)
    {
        uint32_t out[5];
        long r = drm_ioctl_get_mode(file, out);
        if (r < 0)
            return r;
        __builtin_memcpy(buf, out, sizeof(out));
        return sizeof(out);
    }
    return -1;
}

long drm_sys_write(int fd, const void *buf, size_t len)
{
    struct drm_file *file = drm_file_for_fd(fd);
    if (!file)
        return -1;
    if (!g_drm_dev)
        return -1;
    if (len < sizeof(struct drm_cmd))
        return -1;
    struct drm_cmd cmd;
    __builtin_memcpy(&cmd, buf, sizeof(cmd));
    if (cmd.magic != DRM_IOCTL_MAGIC)
        return -1;
    long r = drm_ioctl(file, cmd.op, (void *)cmd.args);
    if (r < 0)
        return r;
    /* Copy results back to userspace (in-out ioctl-over-write, like dri.c).
       buf was already user-range-checked by sys_write. */
    __builtin_memcpy((void *)(uintptr_t)buf, &cmd, sizeof(cmd));
    return (long)sizeof(cmd);
}

long drm_sys_mmap(int fd, uint64_t off, uint64_t virt, size_t len, uint64_t flags)
{
    (void)flags;
    if (!g_drm_dev)
        return -1;
    /* Only the file that created a GEM may map it. */
    struct drm_file *file = drm_file_for_fd(fd);
    /* Offset encoding: high 32 = GEM handle, low 32 = byte offset. */
    uint32_t handle = (uint32_t)(off >> 32);
    uint32_t byte_off = (uint32_t)(off & 0xFFFFFFFFu);
    struct drm_gem_object *gem = drm_gem_lookup_handle(g_drm_dev, handle);
    if (!gem || !file || gem->owner != file)
        return -1;
    if (byte_off >= gem->size)
        return -1;
    if (len > gem->size - byte_off)
        len = (size_t)(gem->size - byte_off);
    struct thread *t = sched_current();
    if (!t || !t->mmu)
        return -1;
    uint64_t first = (byte_off >> 12);
    uint64_t skip = byte_off & 0xFFF;
    size_t npages = (skip + len + 0xFFF) >> 12;
    if (first + npages > gem->pages)
        return -1;
    gem->refcount++;   /* pin: mapping holds a ref (dropped at thread exit) */
    gem_track_mapped(gem);
    uint64_t virt_base = virt;
    for (size_t i = 0; i < npages; i++)
    {
        uint64_t pa = (uint64_t)(uintptr_t)gem->phys + (first + i) * 0x1000ULL;
        /* MMU_SHARED: the GEM object owns the frames; munmap must not
           free them from under the owner. Roll back partial maps. */
        if (vmm_map_page_in(t->mmu, virt_base + i * 0x1000ULL, pa,
                            MMU_USER | MMU_WRITE | MMU_SHARED) < 0)
        {
            if (i)
                vmm_unmap_range_in(t->mmu, virt_base, i);
            return -1;
        }
    }
    return 0;
}

long drm_sys_ioctl(int fd, uint32_t op, void *arg)
{
    if (!g_drm_dev)
        return -1;
    struct drm_file *file = drm_file_for_fd(fd);
    if (!file)
        return (uint64_t)-EBADF;
    /* Size first: ops that take an argument must not be dispatched
       with arg==NULL (handlers deref it - GET_MODE wrote through
       NULL). Unknown ops are rejected, not dispatched with 0. */
    size_t sz = drm_ioctl_arg_size(op);
    if (sz == (size_t)-1)
        return (uint64_t)-EINVAL;
    if (sz == 0)
        return (uint64_t)drm_ioctl(file, op, 0);
    if (!arg)
        return (uint64_t)-EINVAL;
    if (sz > DRM_IOCTL_MAX_ARG)
        return (uint64_t)-EINVAL;
    /* Per-call kernel buffer: the old single global 512 B buffer let
       two CPUs/processes interleave copy-in/dispatch/copy-out and
       cross-contaminate requests (freeing each other's handles). */
    uint8_t *kbuf = kmalloc(sz);
    if (!kbuf)
        return (uint64_t)-ENOMEM;
    /* ioctl arguments live in userspace; copy into a kernel buffer so the
       ioctl handlers (which expect kernel pointers) operate on safe memory,
       then copy any in/out results back. Only the bytes the op's struct
       needs are copied, so a struct at the very end of a mapping is not
       rejected with EFAULT. */
    if (copy_from_user(kbuf, arg, sz) < 0)
    {
        kfree(kbuf);
        return (uint64_t)-EFAULT;
    }
    long r = drm_ioctl(file, op, kbuf);
    if (r >= 0 && copy_to_user(arg, kbuf, sz) < 0)
        r = -EFAULT;
    kfree(kbuf);
    return r;
}

void *drm_sys_cpu_base(void)
{
    return gfx_cpu_base();
}

int drm_sys_caps(uint64_t *out_bits)
{
    return gfx_caps(out_bits);
}

/* ---- device ops for /devices/card0 (and /dev/dri/card0 via sys_open) ---- */

static long drm_dev_read(struct device *d, uint64_t off, void *buf, size_t len)
{
    (void)d; (void)off;
    return drm_sys_read(0, buf, len);
}

static long drm_dev_write(struct device *d, uint64_t off,
                          const void *buf, size_t len)
{
    (void)d; (void)off;
    return drm_sys_write(0, buf, len);
}

static long drm_dev_mmap(struct device *d, uint64_t off, uint64_t virt,
                         size_t len, uint64_t flags)
{
    (void)d;
    return drm_sys_mmap(0, off, virt, len, flags);
}

static struct dev_ops drm_dev_ops = {
    .read  = drm_dev_read,
    .write = drm_dev_write,
    .mmap  = drm_dev_mmap,
};

/* ---- initialization ---- */

int drm_init(void)
{
    if (g_drm_dev)
        return 0;
    g_drm_dev = (struct drm_device *)kmalloc(sizeof(struct drm_device));
    if (!g_drm_dev)
        return -1;
    __builtin_memset(g_drm_dev, 0, sizeof(*g_drm_dev));
    g_drm_dev->name = "card0";
    g_drm_dev->master_fd = -1;

    /* Register the char device so /devices/card0 (and /dev/dri/card0 via
       sys_open translation) resolves to the DRM device. */
    struct device *dev = (struct device *)kmalloc(sizeof(struct device));
    if (!dev)
    {
        kfree(g_drm_dev);
        g_drm_dev = 0;
        return -1;
    }
    __builtin_memset(dev, 0, sizeof(*dev));
    const char *n = "card0";
    for (int i = 0; n[i] && i < 31; i++)
        dev->name[i] = n[i];
    dev->major = 228;
    dev->minor = 0;
    dev->type = DEV_CHAR;
    dev->ops = drm_dev_ops;
    device_register(dev);
    printk("DRM: core initialized (card0 -> /devices/card0)\n");

    /* Default DRM file: ioctls that arrive without a per-open file (the
       device read/write path passes fd 0) resolve to this one. */
    {
        struct drm_file *df = drm_file_alloc();
        if (df)
            df->dev = g_drm_dev;
    }

    /* Initialize KMS + GEM + GOP driver */
    if (gop_drm_init() < 0)
    {
        printk("DRM: gop_drm_init failed\n");
    }
    return 0;
}

void drm_cleanup(void)
{
    if (!g_drm_dev)
        return;
    for (int i = 0; i < DRM_MAX_FILES; i++)
        drm_file_free(&g_drm_files[i]);
    __builtin_memset(g_drm_dev, 0, sizeof(*g_drm_dev));
    g_drm_dev = 0;
}
