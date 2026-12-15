#include "vfs.h"
#include "mutex.h"
#include "slab.h"
#include "sched.h"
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
void vfs_unlock(void) { mutex_unlock(&s_vfs_mutex); }

static struct vnode *vfs_lookup_locked(const char *path, const char *cwd);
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
    struct vfs_super *sb = &g_mounts[g_nmounts];
    vstrncpy(sb->mountpoint, mountpoint, MAX_NAME);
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

static struct vfs_super *mount_find(const char *abs)
{
    struct vfs_super *best = 0;
    size_t bestlen = 0;
    for (int i = 0; i < g_nmounts; i++)
    {
        struct vfs_super *sb = &g_mounts[i];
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

/* Resolve `path` (relative to `cwd`) to an absolute path in `out`. */
static void absolutize(const char *path, const char *cwd, char *out)
{
    if (path[0] == '/')
    {
        vstrncpy(out, path, MAX_NAME);
        vfs_apply_aliases(out);
        return;
    }
    size_t cl = vstrlen(cwd);
    size_t i = 0;
    for (; i < cl && i < MAX_NAME; i++) out[i] = cwd[i];
    if (i > 0 && out[i - 1] != '/' && i < MAX_NAME) out[i++] = '/';
    for (size_t k = 0; path[k] && i < MAX_NAME; k++) out[i++] = path[k];
    out[i] = 0;
    vfs_apply_aliases(out);
}

/* ================================================================ *
 * ramfs implementation
 * ================================================================ */
static struct vnode *g_root;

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

static void ramfs_add_child(struct vnode *parent, struct vnode *child)
{
    if (parent->nchildren >= parent->cap_children)
    {
        int ncap = parent->cap_children ? parent->cap_children * 2 : 4;
        struct vnode **nc = kmalloc(sizeof(struct vnode *) * ncap);
        if (!nc) return;
        for (int i = 0; i < parent->nchildren; i++) nc[i] = parent->children[i];
        if (parent->children) kfree(parent->children);
        parent->children = nc;
        parent->cap_children = ncap;
    }
    child->parent = parent;
    parent->children[parent->nchildren++] = child;
}

static struct vnode *ramfs_find_child(struct vnode *dir, const char *name)
{
    for (int i = 0; i < dir->nchildren; i++)
        if (vstrcmp(dir->children[i]->name, name) == 0)
            return dir->children[i];
    return 0;
}

/* Walk `relpath` from `start` (resolving . and ..). Returns node or 0. */
static struct vnode *ramfs_walk(struct vnode *start, const char *relpath)
{
    struct vnode *cur = start;
    const char *p = relpath;
    if (p[0] == '/') p++;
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
        if (cur->type != VFS_DIR)
            return 0;
        struct vnode *next = ramfs_find_child(cur, comp);
        if (!next) return 0;
        cur = next;
    }
    return cur;
}

static struct vnode *ramfs_lookup(struct vfs_super *sb, struct vnode *dir,
                                  const char *relpath)
{
    (void)sb;
    if (relpath[0] == 0)
        return dir;
    return ramfs_walk(dir, relpath);
}

static size_t ramfs_ensure_cap(struct vnode *n, size_t need)
{
    if (need <= n->cap)
        return 0;
    size_t ncap = n->cap ? n->cap : 64;
    while (ncap < need) ncap *= 2;
    uint8_t *nd = kmalloc(ncap);
    if (!nd) return (size_t)-1;
    for (size_t i = 0; i < n->size; i++) nd[i] = n->data[i];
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
    size_t need = off + len;
    if (ramfs_ensure_cap(n, need) != 0)
        return 0;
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
            ents[count].type = (dir->children[i]->type == VFS_DIR) ? DT_DIR : DT_FILE;
            vstrncpy(ents[count].name, dir->children[i]->name, MAX_NAME);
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
    ramfs_add_child(parent, n);
    return 0;
}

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
    struct vnode *n = ramfs_find_child(parent, base);
    if (!n || n == g_root) return -1;
    if (n->type == VFS_DIR && n->nchildren > 0) return -1; /* not empty */
    for (int i = 0; i < parent->nchildren; i++)
    {
        if (parent->children[i] == n)
        {
            for (int j = i; j < parent->nchildren - 1; j++)
                parent->children[j] = parent->children[j + 1];
            parent->nchildren--;
            break;
        }
    }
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
    return 0;
}

static void ramfs_inode_free(struct vnode *n)
{
    (void)n; /* ramfs inodes are tree-resident; never freed via lookup */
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
    if (dir && vfs_check_perms(dir, VFS_MAY_WRITE) != 0)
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

static struct vnode *vfs_lookup_locked(const char *path, const char *cwd)
{
    char abs[320];
    absolutize(path, cwd, abs);
    struct vfs_super *sb = mount_find(abs);
    if (!sb) return 0;
    const char *rel = abs + vstrlen(sb->mountpoint);
    if (*rel == '/') rel++;
    struct vnode *n;
    if (*rel == 0)
        n = sb->root;
    else
        n = sb->ops->lookup(sb, sb->root, rel);
    if (n)
        n->refcount++;
    return n;
}

struct vnode *vfs_lookup(const char *path, const char *cwd)
{
    vfs_lock();
    struct vnode *n = vfs_lookup_locked(path, cwd);
    vfs_unlock();
    return n;
}

size_t vfs_read(struct vnode *n, size_t off, void *buf, size_t len)
{
    if (!n || !n->sb) return 0;
    vfs_lock();
    size_t r = n->sb->ops->read(n->sb, n, off, buf, len);
    vfs_unlock();
    return r;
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
        r = (long)n->sb->ops->write(n->sb, n, off, buf, len);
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

int vfs_create(const char *path, int type, const char *cwd)
{
    char abs[320];
    absolutize(path, cwd, abs);

    vfs_lock();
    /* Permission gate: need write capability + write perm on parent dir. */
    char parent[320];
    vfs_parent_path(abs, parent);
    struct vnode *pd = vfs_lookup_locked(parent, "/");
    int gate = vfs_gate_write_file(abs, pd);
    vfs_release_locked(pd);
    if (gate != 0)
    {
        vfs_unlock();
        return -1;
    }

    struct vfs_super *sb = mount_find(abs);
    if (!sb || !sb->ops->create)
    {
        vfs_unlock();
        return -1;
    }
    const char *rel = abs + vstrlen(sb->mountpoint);
    if (*rel == '/') rel++;
    int r = sb->ops->create(sb, rel, type);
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
        return -1;
    }

    struct vfs_super *sb = mount_find(abs);
    if (!sb || !sb->ops->remove)
    {
        vfs_unlock();
        return -1;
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

/* O_TRUNC support for ramfs-style nodes (data/size/cap fields). */
void vfs_truncate(struct vnode *n)
{
    if (!n) return;
    vfs_lock();
    if (n->data) kfree(n->data);
    n->data = 0;
    n->size = 0;
    n->cap = 0;
    vfs_unlock();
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
        ramfs_destroy(n->children[i]);
    if (n->children) kfree(n->children);
    if (n->data) kfree(n->data);
    kfree(n);
}

static int vfs_umount_locked(const char *mountpoint)
{
    int idx = -1;
    for (int i = 0; i < g_nmounts; i++)
    {
        if (vstrcmp(g_mounts[i].mountpoint, mountpoint) == 0) { idx = i; break; }
    }
    if (idx < 0)
        return -1;
    struct vfs_super *sb = &g_mounts[idx];
    if (sb == g_ramfs_sb)
        return -1; /* cannot unmount the root filesystem */

    /* Refuse if the current process still has an fd into this fs. */
    struct thread *t = sched_current();
    if (t)
    {
        for (int i = 0; i < MAX_FD; i++)
        {
            if (t->fds[i].used && t->fds[i].kind == FD_VNODE &&
                t->fds[i].node && t->fds[i].node->sb == sb)
                return -1;
        }
    }

    if (sb->fs_type == FS_RAMFS)
        ramfs_destroy(sb->root);
    else if (sb->fs_type == FS_FAT32)
    {
        kfree(sb->priv);
        kfree(sb->root);
    }
    for (int j = idx; j < g_nmounts - 1; j++)
        g_mounts[j] = g_mounts[j + 1];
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
