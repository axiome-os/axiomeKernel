#include "vfs.h"
#include "mutex.h"
#include "slab.h"
#include "sched.h"
#include "clock.h"
#include "printk.h"
#include "string.h"
#include <stddef.h>

/* ---- tiny string helpers (avoid depending on kernel/string.c names) ---- */
static size_t vstrlen(const char *s)
{
    size_t n = 0;
    while (s[n]) n++;
    return n;
}
static int vstrcmp(const char *a, const char *b)
{
    while (*a && *a == *b) { a++; b++; }
    return (int)(unsigned char)*a - (int)(unsigned char)*b;
}
static void vstrncpy(char *d, const char *s, size_t n)
{
    size_t i = 0;
    for (; i < n && s[i]; i++) d[i] = s[i];
    d[i] = 0;
}

/* ================================================================ *
 * Mount table (the dentry cache / namespace)
 * ================================================================ */
#define MAX_MOUNTS 8
static struct vfs_super g_mounts[MAX_MOUNTS];
static int g_nmounts;
static struct vfs_super *g_ramfs_sb;   /* ramfs super (== &g_mounts[0]) */

/* One sleepable mutex serializes all VFS operations (mount table,
   vnode trees, refcounts, and the ramfs/axfs2/fat32/devfs ops behind
   them). Filesystem IO can block, so this must be a sleeping mutex,
   not a spinlock. Lock order: vfs mutex -> slab/mmu/pmm/sched locks.
   Public entry points lock; *_locked helpers assume it is held. */
static mutex_t s_vfs_mutex = MUTEX_INIT;

void vfs_lock(void) { mutex_lock(&s_vfs_mutex); }
int vfs_trylock(void) { return mutex_trylock(&s_vfs_mutex); }
void vfs_unlock(void) { mutex_unlock(&s_vfs_mutex); }

struct vnode *vfs_lookup_locked(const char *path, const char *cwd);
static void vfs_release_locked(struct vnode *n);

/* prefix compare helper (abs starts with prefix of length m) */
static int vstrncmp_prefix(const char *abs, const char *prefix, size_t m)
{
    for (size_t i = 0; i < m; i++)
        if (abs[i] != prefix[i])
            return 0;
    return 1;
}

static struct vfs_super *vfs_mount_locked(const char *mountpoint, int fs_type,
                                          struct vfs_fops *ops, void *priv)
{
    if (g_nmounts >= MAX_MOUNTS)
        return 0;
    /* Fixed slots: superblocks never move (live vnodes point into
       this array; the old umount compaction by struct copy silently
       repointed survivors at the wrong superblock). */
    struct vfs_super *sb = 0;
    for (int i = 0; i < MAX_MOUNTS; i++)
    {
        if (!g_mounts[i].used)
        {
            sb = &g_mounts[i];
            break;
        }
    }
    if (!sb)
        return 0;
    memset(sb, 0, sizeof(*sb));
    vstrncpy(sb->mountpoint, mountpoint, MAX_NAME);
    sb->used = 1;
    sb->fs_type = fs_type;
    sb->ops = ops;
    sb->priv = priv;
    sb->root = 0;
    g_nmounts++;
    printk("VFS: mounted fs_type=%d at '%s'\n", fs_type, mountpoint);
    return sb;
}

struct vfs_super *vfs_mount(const char *mountpoint, int fs_type, struct vfs_fops *ops,
                             void *priv)
{
    vfs_lock();
    struct vfs_super *sb = vfs_mount_locked(mountpoint, fs_type, ops, priv);
    vfs_unlock();
    return sb;
}

/* Withdraw a registration without freeing priv/root (failed-mount
   cleanup paths own those). Slot is cleared in place; the array
   address stays valid for any lingering vnode->sb pointers. */
void vfs_unregister_super(struct vfs_super *sb)
{
    if (!sb)
        return;
    vfs_lock();
    for (int i = 0; i < MAX_MOUNTS; i++)
    {
        if (&g_mounts[i] == sb && sb->used)
        {
            memset(sb, 0, sizeof(*sb));
            if (g_nmounts > 0)
                g_nmounts--;
            break;
        }
    }
    vfs_unlock();
}

static struct vfs_super *mount_find(const char *abs)
{
    struct vfs_super *best = 0;
    size_t bestlen = 0;
    for (int i = 0; i < MAX_MOUNTS; i++)
    {
        struct vfs_super *sb = &g_mounts[i];
        if (!sb->used)
            continue;
        size_t m = vstrlen(sb->mountpoint);
        if (vstrcmp(abs, sb->mountpoint) == 0)
        {
            /* Exact match: keep the *last* registered mount so a persistent
               fs mounted at "/" (e.g. axiomefs) shadows the boot ramfs. */
            if (m >= bestlen) { best = sb; bestlen = m; }
            continue;
        }
        if (vstrncmp_prefix(abs, sb->mountpoint, m) &&
            (sb->mountpoint[m - 1] == '/' || abs[m] == '/' || m == 1))
        {
            if (m >= bestlen) { best = sb; bestlen = m; }
        }
    }
    return best;
}

/* ---- path aliases -------------------------------------------------------
 * The VFS keeps a single set of objects. Friendly lower-case names are aliases
 * that rewrite to canonical PascalCase directories before any resolution:
 *     /bin -> /Binaries   /home -> /Users
 *     /dev -> /Devices    /tmp  -> /Temporary
 * Resolving in exactly one place (absolutize / make_abs) means every syscall
 * and the mount table see only canonical paths; ported software is unaware. */
struct vfs_alias { const char *alias; const char *canon; };
static const struct vfs_alias g_vfs_aliases[] = {
    { "/bin",      "/Binaries" },
    { "/sbin",     "/Binaries" },
    { "/home",     "/Users" },
    { "/dev",      "/Devices" },
    { "/tmp",      "/Temporary" },
    { "/etc",      "/System/Configuration" },
    { "/var",      "/System/Variable" },
    { "/proc",     "/System/Process" },
    { 0, 0 }
};

void vfs_apply_aliases(char *abs)
{
    size_t al = vstrlen(abs);
    for (int i = 0; g_vfs_aliases[i].alias; i++)
    {
        size_t a = vstrlen(g_vfs_aliases[i].alias);
        if (!vstrncmp_prefix(abs, g_vfs_aliases[i].alias, a))
            continue;
        char after = abs[a];
        if (after != 0 && after != '/')
            continue;   /* not a whole component (e.g. /binary vs /bin) */
        size_t c = vstrlen(g_vfs_aliases[i].canon);
        long delta = (long)c - (long)a;
        if ((long)al + delta >= 319)
            break;      /* no room in the working buffer; leave as-is */
        size_t rest = al - a;   /* chars from index a..al inclusive */
        for (long k = (long)rest; k >= 0; k--)
            abs[a + delta + k] = abs[a + k];
        for (size_t k = 0; k < c; k++)
            abs[k] = g_vfs_aliases[i].canon[k];
        break;
    }
}

/* Collapse "." and ".." components textually. The kernel's cwd handling
   is already logical (make_abs stores unresolved paths), and AXFS2's
   on-disk directories have no "."/".." entries for its lookup to find,
   so `ls`, `ls ..` and `cd ..` broke in every subdirectory without
   this. ".." at the root sticks at the root. */
static void vfs_normalize_dots(char *abs)
{
    char tmp[320];
    size_t olen = 0;
    tmp[olen++] = '/';
    size_t i = 0;
    while (abs[i])
    {
        while (abs[i] == '/')
            i++;
        if (!abs[i])
            break;
        size_t start = i;
        while (abs[i] && abs[i] != '/')
            i++;
        size_t len = i - start;
        if (len == 1 && abs[start] == '.')
            continue;
        if (len == 2 && abs[start] == '.' && abs[start + 1] == '.')
        {
            while (olen > 1 && tmp[olen - 1] == '/')
                olen--;
            while (olen > 1 && tmp[olen - 1] != '/')
                olen--;
            continue;
        }
        for (size_t k = 0; k < len && olen < sizeof(tmp) - 1; k++)
            tmp[olen++] = abs[start + k];
        if (abs[i] == '/' && olen < sizeof(tmp) - 1)
            tmp[olen++] = '/';
    }
    while (olen > 1 && tmp[olen - 1] == '/')
        olen--;
    tmp[olen] = 0;
    size_t o = 0;
    while (tmp[o])
    {
        abs[o] = tmp[o];
        o++;
    }
    abs[o] = 0;
}

/* Resolve `path` (relative to `cwd`) to an absolute path in `out`. */
static void absolutize(const char *path, const char *cwd, char *out)
{
    if (path[0] == '/')
    {
        vstrncpy(out, path, MAX_NAME);
        out[MAX_NAME] = 0;   /* vstrncpy does not terminate on truncation */
        vfs_apply_aliases(out);
        vfs_normalize_dots(out);
        return;
    }
    size_t cl = vstrlen(cwd);
    size_t i = 0;
    for (; i < cl && i < MAX_NAME; i++) out[i] = cwd[i];
    if (i > 0 && out[i - 1] != '/' && i < MAX_NAME) out[i++] = '/';
    for (size_t k = 0; path[k] && i < MAX_NAME; k++) out[i++] = path[k];
    out[i] = 0;
    vfs_apply_aliases(out);
    vfs_normalize_dots(out);
}

/* ================================================================ *
 * ramfs implementation
 * ================================================================ */
static struct vnode *g_root;
static uint64_t s_next_ino = 1;

/* Wall-clock seconds for inode stamps. Clocks initialise late in boot
   (after vfs_init), and pre-init mono time can be garbage, so clamp
   absurd values to 0 ("unknown") instead of stamping nonsense. */
int64_t vfs_now_sec(void)
{
    uint64_t s = clock_wall_utc_sec();
    return (s > 4102444800ULL) ? 0 : (int64_t)s;
}

static struct vnode *ramfs_new_node(const char *name, int type)
{
    struct vnode *n = kmalloc(sizeof(struct vnode));
    if (!n) return 0;
    memset(n, 0, sizeof(*n));
    vstrncpy(n->name, name, MAX_NAME);
    n->type = type;
    n->sb = g_ramfs_sb;
    /* Default ownership/permissions (overridden by ramfs_create). */
    n->v_uid = 0;
    n->v_gid = 0;
    n->v_mode = (type == VFS_DIR) ? 0755 : 0644;
    n->v_nlink = 1;
    n->v_ino = s_next_ino++;
    n->v_atime = n->v_mtime = n->v_ctime = vfs_now_sec();
    return n;
}

/* Set owner + mode on a freshly created ramfs node. Owner comes from the
   calling process (falls back to root when none). */
static void ramfs_set_attrs(struct vnode *n, int type)
{
    struct thread *t = sched_current();
    n->v_uid = t ? t->uid : 0;
    n->v_gid = t ? t->gid : 0;
    n->v_mode = (type == VFS_DIR) ? 0755 : 0644;
}

static int ramfs_add_entry(struct vnode *parent, const char *name,
                           struct vnode *child)
{
    if (parent->nchildren >= parent->cap_children)
    {
        int ncap = parent->cap_children ? parent->cap_children * 2 : 4;
        struct vfs_dentry *nc = kmalloc(sizeof(struct vfs_dentry) * ncap);
        if (!nc) return -1;
        for (int i = 0; i < parent->nchildren; i++) nc[i] = parent->children[i];
        if (parent->children) kfree(parent->children);
        parent->children = nc;
        parent->cap_children = ncap;
    }
    struct vfs_dentry *e = &parent->children[parent->nchildren++];
    vstrncpy(e->name, name, MAX_NAME);
    e->node = child;
    if (!child->parent)
        child->parent = parent;   /* hard links keep the first parent */
    return 0;
}

static struct vfs_dentry *ramfs_find_entry(struct vnode *dir, const char *name)
{
    for (int i = 0; i < dir->nchildren; i++)
        if (vstrcmp(dir->children[i].name, name) == 0)
            return &dir->children[i];
    return 0;
}

static struct vnode *ramfs_find_child(struct vnode *dir, const char *name)
{
    struct vfs_dentry *e = ramfs_find_entry(dir, name);
    return e ? e->node : 0;
}

/* Walk `relpath` from `start` (resolving . and ..). Symlinks are followed
   at every component: a relative target restarts the walk from the
   containing directory with target+rest, an absolute target from `start`
   (callers always pass the fs root here). Depth-capped to break loops.
   Returns node or 0. */
static struct vnode *ramfs_walk(struct vnode *start, const char *relpath)
{
    char pathbuf[512];
    char restbuf[512];
    vstrncpy(pathbuf, relpath, sizeof(pathbuf) - 1);
    pathbuf[sizeof(pathbuf) - 1] = 0;
    struct vnode *root = start;

    for (int depth = 0; depth < 16; depth++)
    {
        struct vnode *cur = start;
        const char *p = pathbuf;
        if (p[0] == '/') p++;
        int restarted = 0;
        while (*p)
        {
            while (*p == '/') p++;
            if (!*p) break;
            const char *seg = p;
            while (*p && *p != '/') p++;
            size_t seglen = (size_t)(p - seg);
            if (seglen == 1 && seg[0] == '.')
                continue;
            if (seglen == 2 && seg[0] == '.' && seg[1] == '.')
            {
                if (cur->parent) cur = cur->parent;
                continue;
            }
            char comp[MAX_NAME + 1];
            if (seglen > MAX_NAME) seglen = MAX_NAME;
            vstrncpy(comp, seg, seglen);
            comp[MAX_NAME] = 0;
            if (cur->type != VFS_DIR)
                return 0;
            struct vnode *next = ramfs_find_child(cur, comp);
            if (!next) return 0;
            if (next->type == VFS_SYMLINK)
            {
                /* Splice target + remaining path and restart the walk. */
                size_t tl = next->size;
                if (tl >= sizeof(restbuf) - 1 || !next->data)
                    return 0;
                char target[MAX_NAME + 1];
                if (tl > MAX_NAME) tl = MAX_NAME;
                for (size_t i = 0; i < tl; i++) target[i] = (char)next->data[i];
                target[tl] = 0;
                /* remainder of the path after this component */
                const char *rest = *p ? p + 1 : p;
                vstrncpy(restbuf, rest, sizeof(restbuf) - 1);
                restbuf[sizeof(restbuf) - 1] = 0;
                size_t off = 0;
                int absolute = (target[0] == '/');
                if (absolute)
                {
                    start = root;
                    while (target[off] && off < sizeof(pathbuf) - 1)
                    { pathbuf[off] = target[off]; off++; }
                }
                else
                {
                    start = cur;   /* relative to the containing dir */
                    while (target[off] && off < sizeof(pathbuf) - 1)
                    { pathbuf[off] = target[off]; off++; }
                }
                if (restbuf[0])
                {
                    if (off < sizeof(pathbuf) - 1 && pathbuf[off - 1] != '/')
                        pathbuf[off++] = '/';
                    size_t k = 0;
                    while (restbuf[k] && off < sizeof(pathbuf) - 1)
                        pathbuf[off++] = restbuf[k++];
                }
                pathbuf[off] = 0;
                restarted = 1;
                break;
            }
            cur = next;
        }
        if (!restarted)
            return cur;
    }
    return 0;   /* symlink loop */
}

static struct vnode *ramfs_lookup(struct vfs_super *sb, struct vnode *dir,
                                  const char *relpath)
{
    (void)sb;
    if (relpath[0] == 0)
        return dir;
    return ramfs_walk(dir, relpath);
}

/* Ramfs file-size ceiling: attacker-controlled offsets/lengths reach
   ensure_cap via write/truncate; the doubling loop used to wrap to 0
   for need > 2^63 and spin forever under the VFS mutex. */
#define RAMFS_MAX_FILE (256u << 20)

static size_t ramfs_ensure_cap(struct vnode *n, size_t need)
{
    if (need > RAMFS_MAX_FILE)
        return (size_t)-1;
    if (need <= n->cap)
        return 0;
    size_t ncap = n->cap ? n->cap : 64;
    while (ncap < need)
    {
        if (ncap > RAMFS_MAX_FILE / 2)
        {
            ncap = need;
            break;
        }
        ncap *= 2;
    }
    uint8_t *nd = kmalloc(ncap);
    if (!nd) return (size_t)-1;
    for (size_t i = 0; i < n->size; i++) nd[i] = n->data[i];
    /* Zero the grown region: gap bytes must read as 0, not as stale
       slab contents leaked to readers. */
    for (size_t i = n->size; i < ncap; i++) nd[i] = 0;
    if (n->data) kfree(n->data);
    n->data = nd;
    n->cap = ncap;
    return 0;
}

static size_t ramfs_read(struct vfs_super *sb, struct vnode *n, size_t off,
                         void *buf, size_t len)
{
    (void)sb;
    if (!n || n->type != VFS_FILE)
        return 0;
    if (off >= n->size)
        return 0;
    size_t avail = n->size - off;
    size_t r = (len < avail) ? len : avail;
    for (size_t i = 0; i < r; i++)
        ((uint8_t *)buf)[i] = n->data[off + i];
    return r;
}

static size_t ramfs_write(struct vfs_super *sb, struct vnode *n, size_t off,
                          const void *buf, size_t len)
{
    (void)sb;
    if (!n || n->type != VFS_FILE)
        return 0;
    if (off > RAMFS_MAX_FILE || len > RAMFS_MAX_FILE - off)
        return 0;
    size_t need = off + len;
    if (ramfs_ensure_cap(n, need) != 0)
        return 0;
    /* Zero any gap between EOF and the write offset (stale bytes from
       a previous longer content must not resurface after truncate). */
    if (off > n->size)
        for (size_t i = n->size; i < off; i++) n->data[i] = 0;
    for (size_t i = 0; i < len; i++)
        n->data[off + i] = ((const uint8_t *)buf)[i];
    if (off + len > n->size)
        n->size = off + len;
    return len;
}

static int ramfs_list(struct vfs_super *sb, struct vnode *dir,
                      struct vfs_dirent *ents, int max)
{
    (void)sb;
    if (!dir || dir->type != VFS_DIR)
        return -1;
    int count = 0;
    if (count < max) { ents[count].type = DT_DIR; vstrncpy(ents[count].name, ".", MAX_NAME); }
    count++;
    if (count < max) { ents[count].type = DT_DIR; vstrncpy(ents[count].name, "..", MAX_NAME); }
    count++;
    for (int i = 0; i < dir->nchildren; i++)
    {
        if (count < max)
        {
            ents[count].type = (dir->children[i].node->type == VFS_DIR) ? DT_DIR
                                 : (dir->children[i].node->type == VFS_SYMLINK) ? DT_LNK
                                 : DT_FILE;
            vstrncpy(ents[count].name, dir->children[i].name, MAX_NAME);
        }
        count++;
    }
    return count;
}

/* Create `relpath` (relative to fs root) of given type. 0/-1. */
static int ramfs_create(struct vfs_super *sb, const char *relpath, int type)
{
    const char *slash = 0;
    for (const char *q = relpath; *q; q++)
        if (*q == '/') slash = q;
    char dirpath[MAX_NAME + 1];
    const char *base;
    if (!slash)
    {
        vstrncpy(dirpath, "", 0);
        base = relpath;
    }
    else
    {
        size_t dl = (size_t)(slash - relpath);
        if (dl > MAX_NAME) dl = MAX_NAME;
        vstrncpy(dirpath, relpath, dl);
        base = slash + 1;
    }
    struct vnode *parent = ramfs_walk(sb->root, dirpath[0] ? dirpath : "/");
    if (!parent || parent->type != VFS_DIR)
        return -1;
    if (ramfs_find_child(parent, base))
        return -1;
    struct vnode *n = ramfs_new_node(base, type);
    if (!n) return -1;
    ramfs_set_attrs(n, type);
    if (type == VFS_FIFO)
    {
        struct pipe *p = kmalloc(sizeof(*p));
        if (!p) { kfree(n); return -1; }
        memset(p, 0, sizeof(*p)); /* zero the lock word: slab kmalloc does not zero */
        p->buf = kmalloc(256);
        if (!p->buf) { kfree(p); kfree(n); return -1; }
        p->cap = 256; p->count = 0;
        p->nreaders = 0; p->nwriters = 0; p->wait_reader = 0;
        p->shared = 1; p->dead = 0;
        n->priv = p;
    }
    if (ramfs_add_entry(parent, base, n) != 0)
    {
        /* Entry growth OOM: previously the create reported success
           with no directory entry (file vanished, node leaked). */
        if (type == VFS_FIFO && n->priv)
        {
            struct pipe *p = (struct pipe *)n->priv;
            if (p->buf) kfree(p->buf);
            kfree(p);
        }
        kfree(n);
        return -1;
    }
    return 0;
}

/* Free a detached ramfs node (v_nlink==0, no tree entry). Pipe ends
   still open are marked dead and freed by the pipe close path. */
static void ramfs_free_detached(struct vnode *n)
{
    if (!n || n == g_root)
        return;
    if (n->type == VFS_FIFO && n->priv)
    {
        struct pipe *p = (struct pipe *)n->priv;
        if (p->nreaders == 0 && p->nwriters == 0)
        {
            if (p->buf) kfree(p->buf);
            kfree(p);
        }
        else
            p->dead = 1;   /* free when the last fd is closed */
        n->priv = 0;
    }
    if (n->data) kfree(n->data);
    kfree(n);
}

/* Drop one hard link (vfs_lock held). The node is freed only when it
   is both unlinked and unreferenced: an open-but-unlinked file stays
   alive until the last vfs_release (ramfs_inode_free), instead of
   the old behavior of freeing under live open fds (UAF). */
static void ramfs_unlink_locked(struct vnode *n);

static int ramfs_remove(struct vfs_super *sb, const char *relpath)
{
    const char *slash = 0;
    for (const char *q = relpath; *q; q++)
        if (*q == '/') slash = q;
    char dirpath[MAX_NAME + 1];
    const char *base;
    if (!slash) { dirpath[0] = 0; base = relpath; }
    else
    {
        size_t dl = (size_t)(slash - relpath);
        if (dl > MAX_NAME) dl = MAX_NAME;
        vstrncpy(dirpath, relpath, dl);
        base = slash + 1;
    }
    struct vnode *parent = ramfs_walk(sb->root, dirpath[0] ? dirpath : "/");
    if (!parent) return -1;
    struct vfs_dentry *ent = ramfs_find_entry(parent, base);
    if (!ent) return -1;
    struct vnode *n = ent->node;
    if (n == g_root) return -1;
    if (n->type == VFS_DIR && n->nchildren > 0) return -1; /* not empty */
    int idx = (int)(ent - parent->children);
    for (int j = idx; j < parent->nchildren - 1; j++)
        parent->children[j] = parent->children[j + 1];
    parent->nchildren--;
    parent->v_mtime = parent->v_ctime = vfs_now_sec();
    ramfs_unlink_locked(n);
    return 0;
}

static void ramfs_inode_free(struct vnode *n)
{
    /* Called by vfs_release when refcount reaches 0. Tree-resident
       nodes (nlink > 0) are owned by the tree; detached nodes
       (nlink == 0, unlinked while open) die here. */
    if (!n || n == g_root)
        return;
    if (n->v_nlink == 0)
        ramfs_free_detached(n);
}

static struct vfs_fops g_ramfs_ops = {
    .lookup = ramfs_lookup,
    .read   = ramfs_read,
    .list   = ramfs_list,
    .create = ramfs_create,
    .remove = ramfs_remove,
    .write  = ramfs_write,
    .mmap   = 0,
    .inode_free = ramfs_inode_free,
};

/* ================================================================ *
 * Generic VFS dispatch (used by the syscall layer)
 * ================================================================ */

int vfs_path_is_under_tmp(const char *abs)
{
    /* Canonical form is /Temporary (the /tmp alias is rewritten before this
       gate runs); accept both during any transition. */
    if (vstrncmp_prefix(abs, "/tmp", 4))
        return abs[4] == '\0' || abs[4] == '/';
    if (vstrncmp_prefix(abs, "/Temporary", 10))
        return abs[10] == '\0' || abs[10] == '/';
    return 0;
}

/* Write the parent directory of `abs` into `out` (e.g. "/a/b" -> "/a").
   "/" yields "/". */
static void vfs_parent_path(const char *abs, char *out)
{
    size_t len = 0;
    while (abs[len]) len++;
    if (len <= 1) { out[0] = '/'; out[1] = 0; return; }
    size_t i = len - 1;
    while (i > 0 && abs[i] != '/') i--;
    if (i == 0) { out[0] = '/'; out[1] = 0; return; }
    size_t k = 0;
    for (; k < i; k++) out[k] = abs[k];
    out[k] = 0;
}

static int vfs_check_perms_locked(struct vnode *n, int mask);

/* Common gate for a create/remove/write by the current process:
   - guest may only act under /tmp
   - otherwise needs a write capability AND write permission on `dir`
   Returns 0 if allowed, -EPERM if denied. */
static int vfs_gate_write_file(const char *abs, struct vnode *dir)
{
    struct thread *t = sched_current();
    if (!t || t->role == ROLE_SYSTEM)
        return 0;
    if (t->role == ROLE_GUEST && !vfs_path_is_under_tmp(abs))
        return -EPERM;
    if (!(t->caps_eff & (CAP_FILE_WRITE_ANY | CAP_FILE_WRITE_SELF)))
        return -EPERM;
    /* All gate callers already hold the VFS mutex: use the locked
     * variant (the public one re-locks and self-deadlocks). */
    if (dir && vfs_check_perms_locked(dir, VFS_MAY_WRITE) != 0)
        return -EPERM;
    return 0;
}

/* Resolve `path` (relative to `cwd`) to an absolute path in `out`. */
static void absolutize(const char *path, const char *cwd, char *out); /* fwd */

static int vfs_check_perms_locked(struct vnode *n, int mask)
{
    struct thread *t = sched_current();
    if (!t) return 0;                  /* kernel thread: bypass */

    /* SYSTEM role bypasses all checks (kernel daemons only). */
    if (t->role == ROLE_SYSTEM) return 0;

    /* The administrator role (and the compatibility-root principal, euid 0)
     * may read, write, and traverse any file/directory. Administrator is a
     * bounded, auditable role -- not the all-powerful ROLE_SYSTEM. Without
     * this, "administrator" was just a regular user: CAP_FILE_WRITE_ANY got
     * ANDed with owner/group/other mode bits, so an admin could not write
     * root-owned files or enter root-owned directories. */
    if (t->role == ROLE_ADMIN || t->euid == 0)
        return 0;

    uid_t uid = t->euid;
    gid_t gid = t->egid;

    /* owner check */
    if (uid == n->v_uid) {
        if ((mask & VFS_MAY_READ)  && !(n->v_mode & S_IRUSR)) return -1;
        if ((mask & VFS_MAY_WRITE) && !(n->v_mode & S_IWUSR)) return -1;
        if ((mask & VFS_MAY_EXEC)  && !(n->v_mode & S_IXUSR)) return -1;
        return 0;
    }

    /* group check */
    if (gid == n->v_gid) {
        if ((mask & VFS_MAY_READ)  && !(n->v_mode & S_IRGRP)) return -1;
        if ((mask & VFS_MAY_WRITE) && !(n->v_mode & S_IWGRP)) return -1;
        if ((mask & VFS_MAY_EXEC)  && !(n->v_mode & S_IXGRP)) return -1;
        return 0;
    }

    /* other check */
    if ((mask & VFS_MAY_READ)  && !(n->v_mode & S_IROTH)) return -1;
    if ((mask & VFS_MAY_WRITE) && !(n->v_mode & S_IWOTH)) return -1;
    if ((mask & VFS_MAY_EXEC)  && !(n->v_mode & S_IXOTH)) return -1;
    return 0;
}

int vfs_check_perms(struct vnode *n, int mask)
{
    vfs_lock();
    int r = vfs_check_perms_locked(n, mask);
    vfs_unlock();
    return r;
}

struct vnode *vfs_lookup_locked(const char *path, const char *cwd)
{
    char abs[320];
    absolutize(path, cwd, abs);
    /* Follow a trailing symlink generically: filesystems whose
       lookup returns the final symlink node itself (AXFS2) get
       POSIX follow semantics here; filesystems that follow
       internally (ramfs) never surface a symlink node, so the
       loop is a no-op for them. Symlink vnodes must carry the
       target in ->data/->size. Depth-capped (ELOOP -> NULL). */
    for (int depth = 0; depth < 40; depth++)
    {
        struct vfs_super *sb = mount_find(abs);
        if (!sb) return 0;
        const char *rel = abs + vstrlen(sb->mountpoint);
        if (*rel == '/') rel++;
        struct vnode *n;
        if (*rel == 0)
            n = sb->root;
        else
        {
            vfs_unlock();
            n = sb->ops->lookup(sb, sb->root, rel);
            vfs_lock();
        }
        if (!n)
            return 0;
        if (n->type == VFS_SYMLINK && n != sb->root && n->data)
        {
            char target[MAX_NAME + 1];
            size_t tl = n->size;
            if (tl > MAX_NAME) tl = MAX_NAME;
            for (size_t i = 0; i < tl; i++)
                target[i] = (char)n->data[i];
            target[tl] = 0;
            char joined[512];
            if (target[0] == '/')
            {
                vstrncpy(joined, target, sizeof(joined) - 1);
            }
            else
            {
                char parent[320];
                vfs_parent_path(abs, parent);
                size_t o = 0;
                while (parent[o] && o < sizeof(joined) - 2)
                {
                    joined[o] = parent[o];
                    o++;
                }
                if (o == 0 || joined[o - 1] != '/')
                    joined[o++] = '/';
                size_t t = 0;
                while (target[t] && o < sizeof(joined) - 1)
                    joined[o++] = target[t++];
                joined[o] = 0;
            }
            vfs_release_locked(n);
            absolutize(joined, "/", abs);
            continue;
        }
        n->refcount++;
        return n;
    }
    return 0;   /* symlink loop */
}

struct vnode *vfs_lookup(const char *path, const char *cwd)
{
    /* vfs_lookup_locked() requires the VFS mutex held on entry and
       returns with it held (it drops+retakes it around the fs lookup
       so disk I/O does not serialize all VFS ops). Public callers
       hold no lock, so bracket the call here. */
    vfs_lock();
    struct vnode *n = vfs_lookup_locked(path, cwd);
    vfs_unlock();
    return n;
}

/* Split an absolute path into parent path + final component. */
static void vfs_split_abs(const char *abs, char *parent, char *base)
{
    size_t len = vstrlen(abs);
    const char *slash = 0;
    for (size_t i = 0; i < len; i++)
        if (abs[i] == '/') slash = abs + i;
    if (!slash || slash == abs + len - 1)
    {
        vstrncpy(parent, "/", MAX_NAME);
        vstrncpy(base, slash ? slash + 1 : abs, MAX_NAME);
        if (len <= 1) base[0] = 0;
        return;
    }
    size_t dl = (size_t)(slash - abs);
    if (dl > MAX_NAME) dl = MAX_NAME;
    vstrncpy(parent, abs, dl);
    parent[dl] = 0;
    vstrncpy(base, slash + 1, MAX_NAME);
}

struct vnode *vfs_lookup_ex(const char *path, const char *cwd, int follow)
{
    if (follow)
        return vfs_lookup(path, cwd);
    /* No-follow: resolve the parent (following intermediate
       links), then return the final entry itself. Held under the
       VFS mutex end-to-end (mount_find, parent resolution, the fs
       lookup and the refcount bump): the old non-ramfs path dropped
       and re-took the lock between those steps, so a concurrent
       rename/umount could tear the inode or mount slot mid-lookup. */
    char abs[320];
    absolutize(path, cwd, abs);
    vfs_lock();
    struct vfs_super *sb = mount_find(abs);
    if (!sb)
    {
        vfs_unlock();
        return 0;
    }
    if (sb->fs_type != FS_RAMFS)
    {
        if (vstrcmp(abs, sb->mountpoint) == 0)
        {
            struct vnode *root = sb->root;
            if (root)
                root->refcount++;
            vfs_unlock();
            return root;
        }
        char parent_path[320];
        char base[MAX_NAME + 1];
        vfs_split_abs(abs, parent_path, base);
        if (base[0] == 0 || vstrcmp(base, ".") == 0 ||
            vstrcmp(base, "..") == 0)
        {
            struct vnode *n = vfs_lookup_locked(parent_path, "/");
            vfs_unlock();
            return n;
        }
        struct vnode *parent;
        if (vstrcmp(parent_path, sb->mountpoint) == 0)
        {
            parent = sb->root;
            if (parent)
                parent->refcount++;
        }
        else
        {
            parent = vfs_lookup_locked(parent_path, "/");
        }
        if (!parent || parent->type != VFS_DIR)
        {
            if (parent)
                vfs_release_locked(parent);
            vfs_unlock();
            return 0;
        }
        struct vnode *n = sb->ops->lookup(sb, parent, base);
        vfs_release_locked(parent);
        if (n)
            n->refcount++;
        vfs_unlock();
        return n;
    }
    const char *mp = sb->mountpoint;
    if (vstrcmp(abs, mp) == 0)
    {
        struct vnode *root = sb->root;
        if (root)
            root->refcount++;
        vfs_unlock();
        return root;
    }
    char parent_path[320];
    char base[MAX_NAME + 1];
    vfs_split_abs(abs, parent_path, base);
    if (base[0] == 0)
    {
        struct vnode *n = vfs_lookup_locked(path, cwd);
        vfs_unlock();
        return n;
    }
    struct vnode *parent = vfs_lookup_locked(parent_path, "/");
    if (!parent || parent->type != VFS_DIR)
    {
        if (parent)
            vfs_release_locked(parent);
        vfs_unlock();
        return 0;
    }
    struct vnode *n;
    if (vstrcmp(base, ".") == 0)
    {
        n = parent;
        n->refcount++;
    }
    else if (vstrcmp(base, "..") == 0)
    {
        n = parent->parent ? parent->parent : parent;
        n->refcount++;
    }
    else
    {
        n = ramfs_find_child(parent, base);
        if (n)
            n->refcount++;
    }
    vfs_release_locked(parent);
    vfs_unlock();
    return n;
}

/* ---- Batch-0 namespace ops (rename/link/symlink/utime/truncate/statfs) --
   Implemented for ramfs and for filesystems exposing the extended
   fops (AXFS2 read-write). Elsewhere rename of regular files falls
   back to copy+remove in the syscall layer; link/symlink report
   -EPERM on writable-but-nonsupporting mounts, -EROFS on read-only
   ones. All return 0 or a negative errno. Locks are never held
   across function returns that re-enter the VFS. */

/* Drop one hard link to a ramfs inode (vfs_lock held); frees at zero
   links AND zero open references. */
static void ramfs_unlink_locked(struct vnode *n)
{
    if (n->v_nlink == 0)
        n->v_nlink = 1;
    if (--n->v_nlink > 0)
        return;
    if (n->refcount > 0)
        return; /* unlinked but open: ramfs_inode_free at last release */
    ramfs_free_detached(n);
}

/* Detach the entry `name` from `parent` (vfs_lock held). Returns its node
   or NULL. Does not touch the node's link count. */
static struct vnode *ramfs_detach_locked(struct vnode *parent, const char *name)
{
    struct vfs_dentry *e = ramfs_find_entry(parent, name);
    if (!e)
        return 0;
    struct vnode *n = e->node;
    int idx = (int)(e - parent->children);
    for (int j = idx; j < parent->nchildren - 1; j++)
        parent->children[j] = parent->children[j + 1];
    parent->nchildren--;
    return n;
}

/* Compute relpath under sb for an absolute path + its final component. */
static const char *vfs_rel_of(struct vfs_super *sb, const char *abs)
{
    const char *rel = abs + vstrlen(sb->mountpoint);
    if (*rel == '/') rel++;
    return rel;
}

static void vfs_split_rel(const char *rel, char *dirpath, char *base)
{
    const char *slash = 0;
    for (const char *q = rel; *q; q++)
        if (*q == '/') slash = q;
    if (!slash)
    {
        dirpath[0] = 0;
        vstrncpy(base, rel, MAX_NAME);
    }
    else
    {
        size_t dl = (size_t)(slash - rel);
        if (dl > MAX_NAME) dl = MAX_NAME;
        vstrncpy(dirpath, rel, dl);
        dirpath[dl] = 0;
        vstrncpy(base, slash + 1, MAX_NAME);
    }
}

int vfs_rename(const char *oldpath, const char *newpath, const char *cwd)
{
    char abs_old[320], abs_new[320];
    absolutize(oldpath, cwd, abs_old);
    absolutize(newpath, cwd, abs_new);
    if (vstrcmp(abs_old, abs_new) == 0)
        return 0;
    struct vfs_super *sb_old = mount_find(abs_old);
    struct vfs_super *sb_new = mount_find(abs_new);
    if (!sb_old || !sb_new)
        return -ENOENT;
    if (sb_old != sb_new)
        return -EXDEV;
    if (sb_old->fs_type != FS_RAMFS &&
        !(sb_old->ops && sb_old->ops->rename))
        return -EXDEV;   /* syscall layer falls back to copy for files */

    const char *rel_old = vfs_rel_of(sb_old, abs_old);
    const char *rel_new = vfs_rel_of(sb_new, abs_new);
    if (rel_old[0] == 0 || rel_new[0] == 0)
        return -EPERM;   /* cannot rename a mount root */

    char dir_old[MAX_NAME + 1], base_old[MAX_NAME + 1];
    char dir_new[MAX_NAME + 1], base_new[MAX_NAME + 1];
    vfs_split_rel(rel_old, dir_old, base_old);
    vfs_split_rel(rel_new, dir_new, base_new);
    if (base_old[0] == 0 || base_new[0] == 0 ||
        vstrcmp(base_old, ".") == 0 || vstrcmp(base_old, "..") == 0 ||
        vstrcmp(base_new, ".") == 0 || vstrcmp(base_new, "..") == 0)
        return -EINVAL;
    /* a directory cannot be moved into itself */
    size_t ol = vstrlen(abs_old);
    if (vstrncmp_prefix(abs_new, abs_old, ol) && abs_new[ol] == '/')
        return -EINVAL;

    if (sb_old->fs_type != FS_RAMFS)
    {
        /* fs-native rename (AXFS2): the fs performs it as one
           transaction. Parents are permission-gated like ramfs. */
        char pold[320], pnew[320];
        vfs_parent_path(abs_old, pold);
        vfs_parent_path(abs_new, pnew);
        vfs_lock();
        struct vnode *po = vfs_lookup_locked(pold, "/");
        struct vnode *pn = vfs_lookup_locked(pnew, "/");
        int r;
        if (!po || !pn || po->type != VFS_DIR || pn->type != VFS_DIR)
            r = -ENOENT;
        else if (vfs_gate_write_file(abs_old, po) != 0 ||
                 vfs_gate_write_file(abs_new, pn) != 0)
            r = -EPERM;
        else
            r = sb_old->ops->rename(sb_old, rel_old, rel_new);
        if (pn) vfs_release_locked(pn);
        if (po) vfs_release_locked(po);
        vfs_unlock();
        return r;
    }

    vfs_lock();
    struct vnode *old_parent =
        ramfs_walk(sb_old->root, dir_old[0] ? dir_old : "/");
    struct vnode *new_parent =
        ramfs_walk(sb_new->root, dir_new[0] ? dir_new : "/");
    if (!old_parent || old_parent->type != VFS_DIR ||
        !new_parent || new_parent->type != VFS_DIR)
    {
        vfs_unlock();
        return -ENOENT;
    }
    if (vfs_gate_write_file(abs_old, old_parent) != 0 ||
        vfs_gate_write_file(abs_new, new_parent) != 0)
    {
        vfs_unlock();
        return -EPERM;
    }
    struct vnode *node = ramfs_find_child(old_parent, base_old);
    if (!node || node == sb_old->root)
    {
        vfs_unlock();
        return -ENOENT;
    }
    struct vnode *dest = ramfs_find_child(new_parent, base_new);
    int64_t now = vfs_now_sec();
    if (dest == node)
    {
        /* Renaming onto another hard link of the same inode: the old
           name simply disappears (link count drops by one). */
        ramfs_detach_locked(old_parent, base_old);
        if (node->v_nlink > 1) node->v_nlink--;
        old_parent->v_mtime = old_parent->v_ctime = now;
        vfs_unlock();
        return 0;
    }
    if (dest)
    {
        if (node->type == VFS_DIR && dest->type != VFS_DIR)
        {
            vfs_unlock();
            return -ENOTDIR;
        }
        if (node->type != VFS_DIR && dest->type == VFS_DIR)
        {
            vfs_unlock();
            return -EISDIR;
        }
        if (dest->type == VFS_DIR && dest->nchildren > 0)
        {
            vfs_unlock();
            return -ENOTEMPTY;
        }
        if (dest == sb_new->root)
        {
            vfs_unlock();
            return -EPERM;
        }
        ramfs_detach_locked(new_parent, base_new);
        ramfs_unlink_locked(dest);
    }
    ramfs_detach_locked(old_parent, base_old);
    if (ramfs_add_entry(new_parent, base_new, node) != 0)
    {
        /* Destination growth OOM: put the node back where it came
           from (best effort) instead of orphaning it. */
        ramfs_add_entry(old_parent, base_old, node);
        vfs_unlock();
        return -ENOMEM;
    }
    node->parent = new_parent;
    vstrncpy(node->name, base_new, MAX_NAME);
    node->v_ctime = now;
    old_parent->v_mtime = old_parent->v_ctime = now;
    new_parent->v_mtime = new_parent->v_ctime = now;
    vfs_unlock();
    return 0;
}

int vfs_link(const char *oldpath, const char *newpath, const char *cwd)
{
    char abs_old[320], abs_new[320];
    absolutize(oldpath, cwd, abs_old);
    absolutize(newpath, cwd, abs_new);
    struct vfs_super *sb_old = mount_find(abs_old);
    struct vfs_super *sb_new = mount_find(abs_new);
    if (!sb_old || !sb_new)
        return -ENOENT;
    if (sb_old != sb_new)
        return -EXDEV;
    if (sb_old->fs_type != FS_RAMFS &&
        !(sb_old->ops && sb_old->ops->link))
        return -EPERM;
    const char *rel_old = vfs_rel_of(sb_old, abs_old);
    const char *rel_new = vfs_rel_of(sb_new, abs_new);
    if (rel_old[0] == 0 || rel_new[0] == 0)
        return -EPERM;
    char dir_old[MAX_NAME + 1], base_old[MAX_NAME + 1];
    char dir_new[MAX_NAME + 1], base_new[MAX_NAME + 1];
    vfs_split_rel(rel_old, dir_old, base_old);
    vfs_split_rel(rel_new, dir_new, base_new);
    if (base_new[0] == 0 || vstrcmp(base_new, ".") == 0 ||
        vstrcmp(base_new, "..") == 0)
        return -EINVAL;

    if (sb_old->fs_type != FS_RAMFS)
    {
        /* fs-native hard link (AXFS2): one transaction in the fs. */
        char pnew[320];
        vfs_parent_path(abs_new, pnew);
        vfs_lock();
        struct vnode *pn = vfs_lookup_locked(pnew, "/");
        int r;
        if (!pn || pn->type != VFS_DIR)
            r = -ENOENT;
        else if (vfs_gate_write_file(abs_new, pn) != 0)
            r = -EPERM;
        else
            r = sb_old->ops->link(sb_old, rel_old, rel_new);
        if (pn) vfs_release_locked(pn);
        vfs_unlock();
        return r;
    }

    vfs_lock();
    struct vnode *old_parent =
        ramfs_walk(sb_old->root, dir_old[0] ? dir_old : "/");
    struct vnode *new_parent =
        ramfs_walk(sb_new->root, dir_new[0] ? dir_new : "/");
    if (!old_parent || old_parent->type != VFS_DIR ||
        !new_parent || new_parent->type != VFS_DIR)
    {
        vfs_unlock();
        return -ENOENT;
    }
    struct vnode *node = ramfs_find_child(old_parent, base_old);
    if (!node)
    {
        vfs_unlock();
        return -ENOENT;
    }
    if (node->type == VFS_DIR)
    {
        vfs_unlock();
        return -EPERM;
    }
    if (ramfs_find_child(new_parent, base_new))
    {
        vfs_unlock();
        return -EEXIST;
    }
    if (vfs_gate_write_file(abs_new, new_parent) != 0)
    {
        vfs_unlock();
        return -EPERM;
    }
    if (ramfs_add_entry(new_parent, base_new, node) != 0)
    {
        vfs_unlock();
        return -ENOMEM;
    }
    node->v_nlink++;
    int64_t now = vfs_now_sec();
    node->v_ctime = now;
    new_parent->v_mtime = new_parent->v_ctime = now;
    vfs_unlock();
    return 0;
}

int vfs_symlink(const char *target, const char *linkpath, const char *cwd)
{
    size_t tl = vstrlen(target);
    if (tl == 0 || tl > MAX_NAME)
        return -EINVAL;
    char abs[320];
    absolutize(linkpath, cwd, abs);
    struct vfs_super *sb = mount_find(abs);
    if (!sb)
        return -ENOENT;
    if (sb->fs_type != FS_RAMFS)
    {
        if (!sb->ops || !sb->ops->symlink)
            return (sb->ops && sb->ops->create) ? -EPERM : -EROFS;
        /* fs-native symlink (AXFS2): parent dir is gated like a
           ramfs create, then the fs creates the link atomically. */
        const char *rel = vfs_rel_of(sb, abs);
        if (rel[0] == 0)
            return -EEXIST;
        char parent[320];
        vfs_parent_path(abs, parent);
        vfs_lock();
        struct vnode *pd = vfs_lookup_locked(parent, "/");
        int r;
        if (!pd || pd->type != VFS_DIR)
            r = -ENOENT;
        else if (vfs_gate_write_file(abs, pd) != 0)
            r = -EPERM;
        else
            r = sb->ops->symlink(sb, rel, target);
        if (pd) vfs_release_locked(pd);
        vfs_unlock();
        return r;
    }
    if (vfs_create(linkpath, VFS_SYMLINK, cwd) != 0)
        return -EEXIST;
    struct vnode *n = vfs_lookup_ex(linkpath, cwd, 0);
    if (!n)
        return -EIO;
    n->data = kmalloc(tl + 1);
    if (!n->data)
    {
        vfs_release(n);
        return -ENOMEM;
    }
    for (size_t i = 0; i < tl; i++) n->data[i] = (uint8_t)target[i];
    n->data[tl] = 0;
    n->size = tl;
    n->cap = tl + 1;
    n->v_mode = 0777;
    vfs_release(n);
    return 0;
}

long vfs_readlink(const char *path, const char *cwd, char *buf, size_t bufsz)
{
    struct vnode *n = vfs_lookup_ex(path, cwd, 0);
    if (!n)
        return -ENOENT;
    if (n->type != VFS_SYMLINK)
    {
        vfs_release(n);
        return -EINVAL;
    }
    size_t len = n->size;
    if (len > bufsz)
        len = bufsz;
    size_t i;
    for (i = 0; i < len; i++)
        buf[i] = n->data ? (char)n->data[i] : 0;
    vfs_release(n);
    return (long)i;
}

int vfs_utime(const char *path, const char *cwd, int64_t atime, int64_t mtime)
{
    struct vnode *n = vfs_lookup(path, cwd);
    if (!n)
        return -ENOENT;
    struct thread *t = sched_current();
    if (t && t->role != ROLE_SYSTEM && t->euid != n->v_uid)
    {
        vfs_release(n);
        return -EPERM;
    }
    vfs_lock();
    int64_t now = vfs_now_sec();
    if (atime >= 0) n->v_atime = atime;
    else if (atime == -1) n->v_atime = now;
    if (mtime >= 0) n->v_mtime = mtime;
    else if (mtime == -1) n->v_mtime = now;
    n->v_ctime = now;
    /* Persist on filesystems with a utime op (AXFS2); ramfs keeps
       the times in the vnode only (it is memory-resident). */
    int r = 0;
    if (n->sb && n->sb->ops && n->sb->ops->utime)
        r = n->sb->ops->utime(n->sb, n, n->v_atime, n->v_mtime);
    vfs_unlock();
    vfs_release(n);
    return r;
}

int vfs_truncate_to(struct vnode *n, uint64_t len)
{
    if (!n)
        return -EINVAL;
    vfs_lock();
    if (!n->sb || n->type != VFS_FILE)
    {
        vfs_unlock();
        return -EINVAL;
    }
    if (n->sb->fs_type != FS_RAMFS)
    {
        /* fs-native truncate (AXFS2): shrink/grow inside one
           transaction in the fs. */
        int r = (n->sb->ops && n->sb->ops->truncate)
                    ? n->sb->ops->truncate(n->sb, n, len)
                    : -EINVAL;
        vfs_unlock();
        return r;
    }
    if (len > n->size)
    {
        if (ramfs_ensure_cap(n, (size_t)len) != 0)
        {
            vfs_unlock();
            return -ENOMEM;
        }
        for (uint64_t i = n->size; i < len; i++) n->data[i] = 0;
    }
    n->size = (size_t)len;
    int64_t now = vfs_now_sec();
    n->v_mtime = now;
    n->v_ctime = now;
    vfs_unlock();
    return 0;
}

int vfs_statfs(const char *path, const char *cwd, struct vfs_statfs *out)
{
    char abs[320];
    absolutize(path, cwd, abs);
    struct vfs_super *sb = mount_find(abs);
    if (!sb)
        return -ENOENT;
    for (size_t i = 0; i < sizeof(*out); i++)
        ((uint8_t *)out)[i] = 0;
    out->bsize = sb->sb_bsize ? sb->sb_bsize : 512;
    out->blocks = sb->sb_blocks;
    out->bfree = sb->sb_bfree;
    out->bavail = sb->sb_bfree;
    out->fsid = (uint32_t)sb->fs_type;
    const char *tn = "unknown";
    switch (sb->fs_type)
    {
    case FS_RAMFS: tn = "ramfs"; break;
    case FS_FAT32: tn = "fat32"; break;
    case FS_AXIOMEFS: tn = "axiomefs"; break;
    case FS_PROC: tn = "proc"; break;
    case FS_DEV: tn = "devfs"; break;
    case FS_AXFS2: tn = "axfs2"; break;
    }
    vstrncpy(out->fstypename, tn, sizeof(out->fstypename) - 1);
    return 0;
}

size_t vfs_read(struct vnode *n, size_t off, void *buf, size_t len)
{
    if (!n || !n->sb) return 0;
    vfs_lock();
    struct vfs_super *sb = n->sb;
    vfs_unlock();
    return sb->ops->read(sb, n, off, buf, len);
}

long vfs_write(struct vnode *n, size_t off, const void *buf, size_t len)
{
    if (!n || !n->sb || !n->sb->ops->write)
        return -EBADF;
    vfs_lock();
    struct thread *t = sched_current();
    long r;
    if (t && t->role != ROLE_SYSTEM &&
        !(t->caps_eff & (CAP_FILE_WRITE_ANY | CAP_FILE_WRITE_SELF)))
    {
        r = -EPERM;
    }
    else if (t && t->role != ROLE_SYSTEM && n->type == VFS_FILE &&
             vfs_check_perms_locked(n, VFS_MAY_WRITE) != 0)
    {
        r = -EACCES;
    }
    else
    {
        /* Release vfs_lock before the filesystem write, which may block
           on disk I/O. Holding it here serializes ALL VFS operations
           behind every write (e.g. syslogd writing to its log blocks
           stat() lookups from other processes). */
        vfs_unlock();
        r = (long)n->sb->ops->write(n->sb, n, off, buf, len);
        vfs_lock();
        if (r > 0)
        {
            int64_t now = vfs_now_sec();
            n->v_mtime = now;
            n->v_ctime = now;
        }
    }
    vfs_unlock();
    return r;
}

/* ---- read_file cache ----
   Executables and shared libraries are re-read from disk on every
   spawn (path probes, DYN loads), which dominated command latency
   (~370 KB of uncached extent-walk reads per external command).
   Cache immutable file contents (read-only superblocks only: AXFS2
   has no write op, so contents cannot change under us) keyed by the
   path as passed. Callers own their buffers: hits hand out a fresh
   copy and the master copy is refcount-pinned while copying out,
   evicted LRU only when unpinned. */
#define VFS_FILECACHE_N 16
#define VFS_FILECACHE_MAX_BYTES (4u * 1024 * 1024)
#define VFS_FILECACHE_MAX_FILE (1024u * 1024)

struct filecache_ent {
    char path[256];
    uint8_t *buf;
    size_t size;
    int refs;
    uint64_t age;
    int used;
};
static struct filecache_ent s_filecache[VFS_FILECACHE_N];
static spinlock_t s_filecache_lock = SPINLOCK_INIT;
static uint64_t s_filecache_age;
static size_t s_filecache_bytes;

static int filecache_get(const char *path, uint8_t **out, size_t *out_size)
{
    if (vstrlen(path) >= sizeof(s_filecache[0].path))
        return 0;
    uint8_t *master = 0;
    size_t size = 0;
    unsigned long fl = spin_lock_irq(&s_filecache_lock);
    for (int i = 0; i < VFS_FILECACHE_N; i++)
    {
        struct filecache_ent *e = &s_filecache[i];
        if (e->used && vstrcmp(e->path, path) == 0)
        {
            e->refs++;
            e->age = ++s_filecache_age;
            master = e->buf;
            size = e->size;
            break;
        }
    }
    spin_unlock_irq(&s_filecache_lock, fl);
    if (!master)
        return 0;
    uint8_t *buf = kmalloc(size);
    if (!buf)
    {
        fl = spin_lock_irq(&s_filecache_lock);
        for (int i = 0; i < VFS_FILECACHE_N; i++)
            if (s_filecache[i].used && s_filecache[i].buf == master)
                s_filecache[i].refs--;
        spin_unlock_irq(&s_filecache_lock, fl);
        return 0;
    }
    memcpy(buf, master, size);
    fl = spin_lock_irq(&s_filecache_lock);
    for (int i = 0; i < VFS_FILECACHE_N; i++)
        if (s_filecache[i].used && s_filecache[i].buf == master)
            s_filecache[i].refs--;
    spin_unlock_irq(&s_filecache_lock, fl);
    *out = buf;
    *out_size = size;
    return 1;
}

static void filecache_put(const char *path, const uint8_t *data, size_t size)
{
    if (size == 0 || size > VFS_FILECACHE_MAX_FILE ||
        vstrlen(path) >= sizeof(s_filecache[0].path))
        return;
    uint8_t *copy = kmalloc(size);
    if (!copy)
        return;
    memcpy(copy, data, size);

    unsigned long fl = spin_lock_irq(&s_filecache_lock);
    int slot = -1;
    for (int i = 0; i < VFS_FILECACHE_N; i++)
    {
        struct filecache_ent *e = &s_filecache[i];
        if (e->used && vstrcmp(e->path, path) == 0)
        {
            if (e->refs > 0) /* pinned by a concurrent hit copy-out */
            {
                spin_unlock_irq(&s_filecache_lock, fl);
                kfree(copy);
                return;
            }
            slot = i;
            break;
        }
    }
    if (slot < 0)
    {
        /* Evict LRU unpinned entries until the new file fits. */
        while (s_filecache_bytes + size > VFS_FILECACHE_MAX_BYTES)
        {
            int victim = -1;
            uint64_t oldest = UINT64_MAX;
            for (int i = 0; i < VFS_FILECACHE_N; i++)
            {
                struct filecache_ent *e = &s_filecache[i];
                if (e->used && e->refs == 0 && e->age < oldest)
                {
                    oldest = e->age;
                    victim = i;
                }
            }
            if (victim < 0)
                break;
            s_filecache_bytes -= s_filecache[victim].size;
            kfree(s_filecache[victim].buf);
            s_filecache[victim].buf = 0;
            s_filecache[victim].used = 0;
            if (slot < 0)
                slot = victim;
        }
    }
    if (slot < 0)
    {
        for (int i = 0; i < VFS_FILECACHE_N; i++)
            if (!s_filecache[i].used) { slot = i; break; }
    }
    if (slot >= 0 && s_filecache_bytes + size <= VFS_FILECACHE_MAX_BYTES)
    {
        struct filecache_ent *e = &s_filecache[slot];
        if (e->used)
            s_filecache_bytes -= e->size;
        if (e->buf)
            kfree(e->buf);
        vstrncpy(e->path, path, sizeof(e->path) - 1);
        e->buf = copy;
        e->size = size;
        e->refs = 0;
        e->age = ++s_filecache_age;
        e->used = 1;
        s_filecache_bytes += size;
        copy = 0;
    }
    spin_unlock_irq(&s_filecache_lock, fl);
    if (copy)
        kfree(copy);
}

int vfs_read_file(const char *path, uint8_t **out_buf, size_t *out_size)
{
    uint8_t *cbuf = 0;
    size_t csz = 0;
    if (filecache_get(path, &cbuf, &csz))
    {
        *out_buf = cbuf;
        *out_size = csz;
        return 0;
    }
    struct vnode *n = vfs_lookup(path, "/");
    if (!n || n->type != VFS_FILE)
    {
        /* No print here: spawn path searches probe several candidate
           paths by design and miss routinely. The zero-size / OOM /
           short-read failures below are the anomalous ones. */
        if (n) vfs_release(n);
        return -1;
    }
    /* Only immutable (read-only superblock) contents may be cached. */
    int cacheable = (n->sb && n->sb->ops && !n->sb->ops->write);
    vfs_lock();
    size_t sz = n->size;
    vfs_unlock();
    if (sz == 0)
    {
        printk("VFS: read_file '%s': zero size\n", path);
        vfs_release(n);
        return -1;
    }
    uint8_t *buf = kmalloc(sz);
    if (!buf)
    {
        printk("VFS: read_file '%s': kmalloc(%lu) failed\n",
               path, (unsigned long)sz);
        vfs_release(n);
        return -1;
    }
    size_t done = 0;
    int reads = 0;
    while (done < sz)
    {
        size_t r = vfs_read(n, done, buf + done, sz - done);
        if (r == 0) break;
        done += r;
        /* Large files (shared libraries) read sector-by-sector can
           take seconds under emulation; yield periodically so an
           IF-off syscall does not starve the rest of the system.
           No locks are held between chunks (per-read locking). */
        if ((++reads & 0x3F) == 0 && sched_current())
            sched_yield();
    }
    vfs_release(n);
    if (done != sz)
    {
        printk("VFS: read_file '%s': short read %lu of %lu bytes\n",
               path, (unsigned long)done, (unsigned long)sz);
        kfree(buf);
        return -1;
    }
    if (cacheable)
        filecache_put(path, buf, sz);
    *out_buf = buf;
    *out_size = sz;
    return 0;
}

long vfs_mmap(struct vnode *n, uint64_t off, uint64_t virt, size_t len, uint64_t flags)
{
    if (!n || !n->sb || !n->sb->ops->mmap)
        return -1;
    vfs_lock();
    long r = n->sb->ops->mmap(n->sb, n, off, virt, len, flags);
    vfs_unlock();
    return r;
}

int vfs_list(const char *path, const char *cwd, struct vfs_dirent *ents, int max)
{
    struct vnode *dir = vfs_lookup(path, cwd);
    if (!dir) return -1;
    if (dir->type != VFS_DIR || !dir->sb)
    {
        vfs_release(dir);
        return -1;
    }
    vfs_lock();
    int r = dir->sb->ops->list(dir->sb, dir, ents, max);
    vfs_unlock();
    vfs_release(dir);
    return r;
}

int vfs_create_locked(const char *path, int type, const char *cwd)
{
    char abs[320];
    absolutize(path, cwd, abs);

    /* Permission gate: need write capability + write perm on parent dir. */
    char parent[320];
    vfs_parent_path(abs, parent);
    struct vnode *pd = vfs_lookup_locked(parent, "/");
    int gate = vfs_gate_write_file(abs, pd);
    vfs_release_locked(pd);
    if (gate != 0)
        return gate;

    struct vfs_super *sb = mount_find(abs);
    if (!sb || !sb->ops->create)
        return -ENOSYS;
    const char *rel = abs + vstrlen(sb->mountpoint);
    if (*rel == '/') rel++;
    return sb->ops->create(sb, rel, type);
}

int vfs_create(const char *path, int type, const char *cwd)
{
    vfs_lock();
    int r = vfs_create_locked(path, type, cwd);
    vfs_unlock();
    return r;
}

int vfs_remove(const char *path, const char *cwd)
{
    char abs[320];
    absolutize(path, cwd, abs);

    vfs_lock();
    char parent[320];
    vfs_parent_path(abs, parent);
    struct vnode *pd = vfs_lookup_locked(parent, "/");
    int gate = vfs_gate_write_file(abs, pd);
    vfs_release_locked(pd);
    if (gate != 0)
    {
        vfs_unlock();
        return gate;
    }

    struct vfs_super *sb = mount_find(abs);
    if (!sb || !sb->ops->remove)
    {
        vfs_unlock();
        return -ENOSYS;
    }
    const char *rel = abs + vstrlen(sb->mountpoint);
    if (*rel == '/') rel++;
    int r = sb->ops->remove(sb, rel);
    vfs_unlock();
    return r;
}

static void vfs_release_locked(struct vnode *n)
{
    if (!n) return;
    if (n->refcount > 0)
        n->refcount--;
    if (n->refcount == 0 && n->sb && n->sb->ops->inode_free)
        n->sb->ops->inode_free(n);
}

void vfs_release(struct vnode *n)
{
    if (!n) return;
    vfs_lock();
    vfs_release_locked(n);
    vfs_unlock();
}

/* O_TRUNC support: filesystems with a truncate op truncate
   natively; ramfs-style nodes use the data/size/cap fields.
   Returns 0 on success. Filesystems that cannot truncate (FAT32,
   axiomefs v1, devfs, procfs) return -EINVAL instead of the old
   behavior of clearing the vnode's size fields while leaving the
   on-disk content untouched (the file "resurrected" on reopen). */
int vfs_truncate(struct vnode *n)
{
    if (!n)
        return -1;
    if (n->sb && n->sb->ops && n->sb->ops->truncate)
    {
        vfs_lock();
        int r = n->sb->ops->truncate(n->sb, n, 0);
        vfs_unlock();
        return r;
    }
    if (!n->sb || n->sb->fs_type != FS_RAMFS)
        return -1;
    vfs_lock();
    if (n->data) kfree(n->data);
    n->data = 0;
    n->size = 0;
    n->cap = 0;
    n->v_mtime = n->v_ctime = vfs_now_sec();
    vfs_unlock();
    return 0;
}

int vfs_mount_ramfs(const char *mountpoint)
{
    if (mountpoint[0] != '/')
        return -1;
    struct vnode *root = ramfs_new_node("/", VFS_DIR);
    if (!root) return -1;
    vfs_lock();
    struct vfs_super *sb = vfs_mount_locked(mountpoint, FS_RAMFS, &g_ramfs_ops, 0);
    if (!sb)
    {
        vfs_unlock();
        kfree(root);
        return -1;
    }
    root->sb = sb;
    sb->root = root;
    vfs_unlock();
    return 0;
}

/* Recursively free a ramfs tree (used when unmounting a ramfs mount). */
static void ramfs_destroy(struct vnode *n)
{
    if (!n) return;
    for (int i = 0; i < n->nchildren; i++)
    {
        struct vnode *c = n->children[i].node;
        if (c->type == VFS_DIR)
            ramfs_destroy(c);
        else if (c->v_nlink > 1)
            c->v_nlink--;   /* remaining hard links die with the other dir */
        else
        {
            if (c->data) kfree(c->data);
            kfree(c);
        }
    }
    if (n->children) kfree(n->children);
    if (n->data) kfree(n->data);
    kfree(n);
}

struct umount_scan {
    struct vfs_super *sb;
    const char *mountpoint;
    int busy;
};

static void umount_scan_thread(struct thread *t, void *arg)
{
    struct umount_scan *sc = (struct umount_scan *)arg;
    if (sc->busy || !t)
        return;
    for (int i = 0; i < MAX_FD; i++)
    {
        if (t->fds[i].used && t->fds[i].kind == FD_VNODE &&
            t->fds[i].node && t->fds[i].node->sb == sc->sb)
        {
            sc->busy = 1;
            return;
        }
    }
    if (t->cwd && sc->mountpoint[0])
    {
        size_t m = vstrlen(sc->mountpoint);
        if (vstrncmp_prefix(t->cwd, sc->mountpoint, m) &&
            (sc->mountpoint[m - 1] == '/' || t->cwd[m] == 0 ||
             t->cwd[m] == '/'))
            sc->busy = 1;
    }
}

static int vfs_umount_locked(const char *mountpoint)
{
    int idx = -1;
    for (int i = 0; i < MAX_MOUNTS; i++)
    {
        if (g_mounts[i].used &&
            vstrcmp(g_mounts[i].mountpoint, mountpoint) == 0) { idx = i; break; }
    }
    if (idx < 0)
        return -1;
    struct vfs_super *sb = &g_mounts[idx];
    if (sb == g_ramfs_sb)
        return -1; /* cannot unmount the root filesystem */

    /* Busy check across ALL threads (the old check only looked at
       the caller's own fds, then freed/shifted superblocks other
       processes were using): refuse while any fd, cwd, or the
       cached root reference points into this mount. */
    struct umount_scan sc = { sb, mountpoint, 0 };
    sched_foreach(umount_scan_thread, &sc);
    if (sc.busy || (sb->root && sb->root->refcount > 0))
        return -1;

    if (sb->fs_type == FS_RAMFS)
        ramfs_destroy(sb->root);
    else if (sb->fs_type == FS_FAT32)
    {
        kfree(sb->priv);
        kfree(sb->root);
    }
    /* Clear the slot in place (no compaction): surviving vnodes'
       ->sb pointers keep addressing this (now empty) superblock
       instead of a shifted different mount. */
    memset(sb, 0, sizeof(*sb));
    if (g_nmounts > 0)
        g_nmounts--;
    printk("VFS: unmounted '%s'\n", mountpoint);
    return 0;
}

int vfs_umount(const char *mountpoint)
{
    vfs_lock();
    int r = vfs_umount_locked(mountpoint);
    vfs_unlock();
    return r;
}

int vfs_mount_list(struct mount_info *out, int max)
{
    vfs_lock();
    int n = 0;
    for (int i = 0; i < MAX_MOUNTS && n < max; i++)
    {
        if (!g_mounts[i].used)
            continue;
        size_t k = 0;
        while (g_mounts[i].mountpoint[k] && k < sizeof(out[n].mountpoint) - 1)
        {
            out[n].mountpoint[k] = g_mounts[i].mountpoint[k];
            k++;
        }
        out[n].mountpoint[k] = 0;
        out[n].fs_type = g_mounts[i].fs_type;
        n++;
    }
    vfs_unlock();
    return n;
}

struct vnode *vfs_root(void)
{
    vfs_lock();
    struct vnode *r = g_root;
    vfs_unlock();
    return r;
}

/* ================================================================ *
 * Init: mount ramfs at "/" and populate the built-in initrd.
 * ================================================================ */
struct initrd_ent {
    const char *path;
    const char *data;
    int dir;
};

static const struct initrd_ent initrd[] = {
    { "/readme.txt", "axiomeOS in-memory filesystem (ramfs).\n"
                     "Try: ls, cat readme.txt, mkdir tmp, echo hi > tmp/a.txt\n", 0 },
    { "/welcome.txt", "Welcome to axiomeOS Phase 10 (VFS).\n", 0 },
    { "/docs", NULL, 1 },
    { "/docs/notes.txt", "Phase 10 brings a minimal Unix-like VFS over a ramfs.\n", 0 },
};

void vfs_init(void)
{
    g_root = ramfs_new_node("/", VFS_DIR);
    if (!g_root) return;
    g_ramfs_sb = vfs_mount("/", FS_RAMFS, &g_ramfs_ops, 0);
    g_root->sb = g_ramfs_sb;
    g_ramfs_sb->root = g_root;

    for (size_t i = 0; i < sizeof(initrd) / sizeof(initrd[0]); i++)
    {
        const struct initrd_ent *e = &initrd[i];
        if (e->dir)
        {
            vfs_create(e->path, VFS_DIR, "/");
        }
        else
        {
            if (vfs_create(e->path, VFS_FILE, "/") == 0)
            {
                struct vnode *n = vfs_lookup(e->path, "/");
                if (n)
                    vfs_write(n, 0, e->data, vstrlen(e->data));
            }
        }
    }
    printk("VFS: ramfs mounted at '/'\n");
}
