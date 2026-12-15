/* AXFS2 root filesystem mount for the kernel (increment 2).
 *
 * Bridges the kernel block device (512-byte sectors) to the AXFS2
 * block I/O ops (4096-byte blocks), opens the AXFS2 volume from
 * the root partition, and exposes it through the generic VFS
 * (lookup / read / list). Mutation ops (create / remove /
 * write) are not implemented yet; the mount is read-only,
 * like other read-only filesystems in the VFS.
 *
 * Stack note: the early-boot path runs on the small bootstrap
 * stack. Callers of the AXFS2 core (extent tree lookups,
 * block reads) use 4 KiB stack buffers themselves, so this
 * glue must not hold a 4 KiB stack buffer while calling into
 * them: the read path and the list path allocate their block
 * buffers on the heap. The inode table is copied into a
 * cache at mount time, so inode records never need block
 * I/O. */

#include "axfs2.h"
#include "vfs.h"
#include "ide.h"
#include "slab.h"
#include "printk.h"
#include "string.h"
#include "spinlock.h"

#include "volume.h"
#include "inode.h"
#include "dir.h"
#include "dir_tree.h"
#include "file.h"
#include "extent.h"
#include "extent_leaf.h"
#include "extent_index.h"

#define AXFS2_SECTORS_PER_BLOCK (AXFS2_BLOCK_SIZE / 512)

/* Block I/O context: maps AXFS2 block numbers to device LBA. */
struct axfs2_io {
    struct block_dev *bd;
    uint32_t part_start;
};

static int axfs2_io_read(void *ctx, uint64_t block, void *buf,
                         size_t len)
{
    struct axfs2_io *io = (struct axfs2_io *)ctx;
    uint64_t lba = (uint64_t)io->part_start +
                   block * AXFS2_SECTORS_PER_BLOCK;
    uint32_t sectors = (uint32_t)((len + 511) / 512);
    return blk_read(io->bd, lba, sectors, buf);
}

static int axfs2_io_write(void *ctx, uint64_t block, const void *buf,
                          size_t len)
{
    struct axfs2_io *io = (struct axfs2_io *)ctx;
    uint64_t lba = (uint64_t)io->part_start +
                   block * AXFS2_SECTORS_PER_BLOCK;
    uint32_t sectors = (uint32_t)((len + 511) / 512);
    return blk_write(io->bd, lba, sectors, buf);
}

static int axfs2_io_flush(void *ctx)
{
    struct axfs2_io *io = (struct axfs2_io *)ctx;
    return blk_flush(io->bd);
}

/* Metadata block cache: directory/extent index and leaf blocks are
   re-read from disk on every file block resolution (axfs2_read walks
   them per 4 KiB block), which made command/executable loads ~3x the
   disk traffic of the data itself. 128-entry LRU keyed by (volume ctx,
   block number); data blocks and the one-time inode-table scan stay
   uncached. All AXFS2 ops run under the VFS mutex, but the cache is
   spinlock-guarded anyway; disk IO happens outside the lock. */
#define AXFS2_META_CACHE_N 128
struct axfs2_meta_ent {
    void *ctx;
    uint64_t block;
    uint8_t *data;
    uint64_t age;
    int used;
};
static struct axfs2_meta_ent s_meta_cache[AXFS2_META_CACHE_N];
static spinlock_t s_meta_lock = SPINLOCK_INIT;
static uint64_t s_meta_age;

static int axfs2_meta_read(struct axfs2_volume *v, uint64_t block, void *buf)
{
    unsigned long fl = spin_lock_irq(&s_meta_lock);
    for (int i = 0; i < AXFS2_META_CACHE_N; i++) {
        struct axfs2_meta_ent *e = &s_meta_cache[i];
        if (e->used && e->ctx == v->ctx && e->block == block) {
            e->age = ++s_meta_age;
            __builtin_memcpy(buf, e->data, AXFS2_BLOCK_SIZE);
            spin_unlock_irq(&s_meta_lock, fl);
            return 0;
        }
    }
    spin_unlock_irq(&s_meta_lock, fl);

    uint8_t *tmp = kmalloc(AXFS2_BLOCK_SIZE);
    if (!tmp)
        return axfs2_blk_read(v->ops, v->ctx, block, buf, AXFS2_BLOCK_SIZE);
    if (axfs2_blk_read(v->ops, v->ctx, block, tmp, AXFS2_BLOCK_SIZE) != 0) {
        kfree(tmp);
        return -1;
    }
    __builtin_memcpy(buf, tmp, AXFS2_BLOCK_SIZE);

    fl = spin_lock_irq(&s_meta_lock);
    int slot = -1;
    uint64_t oldest = UINT64_MAX;
    for (int i = 0; i < AXFS2_META_CACHE_N; i++) {
        struct axfs2_meta_ent *e = &s_meta_cache[i];
        if (!e->used) { slot = i; break; }
        if (e->age < oldest) { oldest = e->age; slot = i; }
    }
    if (slot >= 0) {
        struct axfs2_meta_ent *e = &s_meta_cache[slot];
        if (!e->data)
            e->data = kmalloc(AXFS2_BLOCK_SIZE);
        if (e->data) {
            __builtin_memcpy(e->data, tmp, AXFS2_BLOCK_SIZE);
            e->ctx = v->ctx;
            e->block = block;
            e->age = ++s_meta_age;
            e->used = 1;
        }
    }
    spin_unlock_irq(&s_meta_lock, fl);
    kfree(tmp);
    return 0;
}

/* Volume state plus the block I/O context. */
struct axfs2_state {
    struct axfs2_io io;
    struct axfs2_volume vol;
};

/* Cached inode records, loaded once from the inode table. */
static struct axfs2_inode *s_ino_cache;
static uint32_t s_ino_cache_count;

/* Copy the whole inode table (records never cross a block
   boundary) into the cache. Returns 0 on success. */
static int axfs2_load_inode_cache(struct axfs2_volume *v)
{
    if (!s_ino_cache) {
        s_ino_cache = kmalloc((size_t)v->inode_count *
                              sizeof(struct axfs2_inode));
        if (!s_ino_cache)
            return -1;
        s_ino_cache_count = v->inode_count;
    }
    uint64_t nblocks = ((uint64_t)v->inode_count *
                        sizeof(struct axfs2_inode) +
                        AXFS2_BLOCK_SIZE - 1) / AXFS2_BLOCK_SIZE;
    uint64_t idx = 0;
    for (uint64_t b = 0; b < nblocks; b++) {
        uint8_t blk[AXFS2_BLOCK_SIZE];
        if (axfs2_blk_read(v->ops, v->ctx,
                           v->inode_table_block + b,
                           blk, AXFS2_BLOCK_SIZE) != 0)
            return -1;
        for (uint64_t o = 0;
             o < AXFS2_BLOCK_SIZE / sizeof(struct axfs2_inode) &&
             idx < v->inode_count; o++, idx++) {
            __builtin_memcpy(&s_ino_cache[idx],
                             blk + o * sizeof(struct axfs2_inode),
                             sizeof(struct axfs2_inode));
        }
    }
    return 0;
}

/* Load the inode record for `ino`. Returns 0 on success. */
static int axfs2_inode_load_v(struct axfs2_volume *v, uint32_t ino,
                               struct axfs2_inode *out)
{
    if (ino >= v->inode_count || !s_ino_cache ||
        ino >= s_ino_cache_count)
        return -1;
    if (s_ino_cache[ino].inode_number != ino)
        return -1;
    *out = s_ino_cache[ino];
    return 0;
}

/* Tree root block of the directory inode `ino`.
   For directories the inode's extent_root holds the
   directory B+ tree root. Returns 0 when the inode is
   not a directory with a tree root. */
static uint64_t axfs2_dir_root_of(struct axfs2_volume *v, uint32_t ino)
{
    struct axfs2_inode in;
    if (axfs2_inode_load_v(v, ino, &in) != 0)
        return 0;
    if (in.in_type != AXFS2_INODE_DIR || in.extent_root == 0)
        return 0;
    return in.extent_root;
}

/* Create a vnode for inode `ino`. `name` (may be 0) is copied
   into the vnode name. */
static struct vnode *axfs2_vnode_new(struct vfs_super *sb,
                                     struct axfs2_volume *v,
                                     uint32_t ino, const char *name)
{
    struct axfs2_inode in;
    if (axfs2_inode_load_v(v, ino, &in) != 0)
        return 0;
    struct vnode *n = kmalloc(sizeof(*n));
    if (!n)
        return 0;
    __builtin_memset(n, 0, sizeof(*n));
    n->sb = sb;
    n->type = (in.in_type == AXFS2_INODE_DIR) ? VFS_DIR : VFS_FILE;
    n->size = (size_t)in.size;
    n->priv = (void *)(uintptr_t)ino;
    n->v_uid = in.uid;
    n->v_gid = in.gid;
    n->v_mode = (uint16_t)(in.mode & 07777);
    if (name && name[0]) {
        size_t len = 0;
        while (len < MAX_NAME && name[len])
            len++;
        for (size_t j = 0; j < len; j++)
            n->name[j] = name[j];
        n->name[len] = 0;
    }
    return n;
}

/* Bytewise name comparison: shorter prefix sorts first.
   Same semantics as the core dir.c dir_name_cmp. */
static int axfs2_dir_name_cmp(const uint8_t *a, uint16_t alen,
                              const uint8_t *b, uint16_t blen)
{
    uint16_t n = alen < blen ? alen : blen;
    for (uint16_t i = 0; i < n; i++) {
        if (a[i] != b[i])
            return a[i] < b[i] ? -1 : 1;
    }
    if (alen < blen)
        return -1;
    if (alen > blen)
        return 1;
    return 0;
}

/* Compare the first record of a leaf block with
   (name, name_len). Returns <0, 0 or >0 as
   axfs2_dir_name_cmp does; returns 1 when the
   leaf is empty. */
static int axfs2_dir_leaf_first_cmp(const uint8_t *blk,
                                     const uint8_t *name,
                                     uint16_t name_len)
{
    uint32_t n = axfs2_dir_leaf_entry_count(blk);
    if (n == 0)
        return 1;
    uint8_t *rec = (uint8_t *)axfs2_dir_entry_at((uint8_t *)blk, 0);
    uint16_t nl = axfs2_dir_name_len(rec);
    return axfs2_dir_name_cmp(rec + 2, nl, name, name_len);
}

/* Directory lookup that reads index and leaf blocks through
   heap buffers. The core axfs2_dir_lookup helpers use 4 KiB
   stack buffers, which overflow the early-boot bootstrap
   stack; this walk only ever holds one heap buffer. */
static int axfs2_dir_lookup_heap(struct axfs2_volume *v,
                                 uint64_t root_block,
                                 const uint8_t *name, uint16_t name_len,
                                 uint32_t *ino, uint8_t *type)
{
    if (!v || !name || !ino || !type ||
        axfs2_dir_name_valid(name, name_len) != 1)
        return -1;
    uint8_t *idx_blk = kmalloc(AXFS2_BLOCK_SIZE);
    if (!idx_blk)
        return -1;
    if (axfs2_meta_read(v, root_block, idx_blk) != 0) {
        kfree(idx_blk);
        return -1;
    }
    /* Index selection: last entry with key <= name[0]. */
    uint32_t n = axfs2_index_entry_count(idx_blk);
    int best = -1;
    for (uint32_t i = 0; i < n; i++) {
        const struct axfs2_index_entry *e =
            axfs2_index_entry_at(idx_blk, i);
        if (e->key <= (uint64_t)name[0])
            best = (int)i;
        else
            break;
    }
    /* Descend while the leaf's first record sorts after
       the query (same rule as the core dir.c). */
    while (best >= 0) {
        uint64_t lb = axfs2_index_entry_at(idx_blk,
                                            (uint32_t)best)->child;
        uint8_t *leaf_blk = kmalloc(AXFS2_BLOCK_SIZE);
        if (!leaf_blk) {
            kfree(idx_blk);
            return -1;
        }
        if (axfs2_meta_read(v, lb, leaf_blk) != 0) {
            kfree(leaf_blk);
            kfree(idx_blk);
            return -1;
        }
        if (axfs2_dir_leaf_first_cmp(leaf_blk, name,
                                      name_len) <= 0)
            break;
        kfree(leaf_blk);
        best--;
    }
    if (best < 0) {
        kfree(idx_blk);
        return -1;
    }
    uint64_t leaf_block = axfs2_index_entry_at(idx_blk,
                                                (uint32_t)best)->child;
    uint8_t *leaf_blk = kmalloc(AXFS2_BLOCK_SIZE);
    if (!leaf_blk) {
        kfree(idx_blk);
        return -1;
    }
    if (axfs2_meta_read(v, leaf_block, leaf_blk) != 0) {
        kfree(leaf_blk);
        kfree(idx_blk);
        return -1;
    }
    kfree(idx_blk);
    uint32_t ln = axfs2_dir_leaf_entry_count(leaf_blk);
    for (uint32_t i = 0; i < ln; i++) {
        uint8_t *rec = (uint8_t *)axfs2_dir_entry_at(leaf_blk, i);
        if (axfs2_dir_name_len(rec) != name_len)
            continue;
        int match = 1;
        for (uint16_t j = 0; j < name_len; j++) {
            if (rec[2 + j] != name[j]) {
                match = 0;
                break;
            }
        }
        if (match) {
            *ino = axfs2_dir_inode_number(rec);
            *type = axfs2_dir_entry_type(rec);
            kfree(leaf_blk);
            return 0;
        }
    }
    kfree(leaf_blk);
    return -1;
}

/* Resolve logical block `L` of a file (via its extent
   tree root) to a physical block, reading the extent
   index and leaf blocks through heap buffers. Returns 0
   and sets *phys when L is mapped; returns -1 when L
   is a hole or beyond the file size. */
static int axfs2_extent_block_to_phys(struct axfs2_volume *v,
                                       uint64_t extent_root,
                                       uint64_t L, uint64_t *phys)
{
    if (!v || !phys || extent_root == 0)
        return -1;
    uint8_t *idx_blk = kmalloc(AXFS2_BLOCK_SIZE);
    if (!idx_blk)
        return -1;
    if (axfs2_meta_read(v, extent_root, idx_blk) != 0) {
        kfree(idx_blk);
        return -1;
    }
    /* Index selection: last entry with key <= L. */
    uint32_t n = axfs2_index_entry_count(idx_blk);
    int best = -1;
    for (uint32_t i = 0; i < n; i++) {
        const struct axfs2_index_entry *e =
            axfs2_index_entry_at(idx_blk, i);
        if (e->key <= L)
            best = (int)i;
        else
            break;
    }
    if (best < 0) {
        kfree(idx_blk);
        return -1;
    }
    uint64_t leaf_block = axfs2_index_entry_at(idx_blk,
                                                (uint32_t)best)->child;
    kfree(idx_blk);
    uint8_t *leaf_blk = kmalloc(AXFS2_BLOCK_SIZE);
    if (!leaf_blk) {
        return -1;
    }
    if (axfs2_meta_read(v, leaf_block, leaf_blk) != 0) {
        kfree(leaf_blk);
        return -1;
    }
    uint32_t ln = axfs2_extent_leaf_entry_count(leaf_blk);
    for (uint32_t i = 0; i < ln; i++) {
        struct axfs2_extent *e = (struct axfs2_extent *)
            (leaf_blk + 8 + i * sizeof(struct axfs2_extent));
        if (L >= e->logical_start &&
            L < e->logical_start + e->block_count) {
            *phys = e->physical_start + (L - e->logical_start);
            kfree(leaf_blk);
            return 0;
        }
    }
    kfree(leaf_blk);
    return -1;
}

/* VFS lookup: resolve `relpath` under `dir`. All paths are
   relative to the fs root (no leading '/'). */
static struct vnode *axfs2_lookup(struct vfs_super *sb, struct vnode *dir,
                                 const char *relpath)
{
    struct axfs2_state *st = (struct axfs2_state *)sb->priv;
    struct axfs2_volume *v = &st->vol;
    uint64_t cur = (uint64_t)(uintptr_t)dir->priv;
    const char *p = relpath;
    if (p[0] == '/')
        p++;
    while (*p) {
        while (*p == '/')
            p++;
        if (!*p)
            break;
        const char *seg = p;
        while (*p && *p != '/')
            p++;
        size_t sl = (size_t)(p - seg);
        if (sl == 0 || sl > MAX_NAME)
            return 0;
        uint64_t root = axfs2_dir_root_of(v, (uint32_t)cur);
        if (root == 0)
            return 0;
        uint32_t ino = 0;
        uint8_t type = 0;
        if (axfs2_dir_lookup_heap(v, root, (const uint8_t *)seg,
                                  (uint16_t)sl, &ino, &type) != 0)
            return 0;
        cur = ino;
    }
    /* `cur` is the inode number of the resolved node. */
    return axfs2_vnode_new(sb, v, (uint32_t)cur, 0);
}

/* VFS read: copy `len` bytes of `node` starting at `off`.
   Files are read through their extent mapping; holes read
   as zeros. The inode comes from the cache; data blocks
   are read one at a time into a heap buffer. */
static size_t axfs2_read(struct vfs_super *sb, struct vnode *node,
                         size_t off, void *buf, size_t len)
{
    struct axfs2_state *st = (struct axfs2_state *)sb->priv;
    struct axfs2_volume *v = &st->vol;
    if (!node || node->type != VFS_FILE)
        return 0;
    uint32_t ino = (uint32_t)(uintptr_t)node->priv;
    struct axfs2_inode in;
    if (axfs2_inode_load_v(v, ino, &in) != 0)
        return 0;
    if (off >= (size_t)in.size)
        return 0;
    size_t total = (size_t)in.size;
    if (off + len > total)
        len = total - off;
    if (len == 0)
        return 0;
    struct axfs2_file f;
    f.v = v;
    f.ino = ino;
    f.in = in;
    uint8_t *blk = kmalloc(AXFS2_BLOCK_SIZE);
    if (!blk)
        return 0;
    size_t done = 0;
    uint64_t first = off / AXFS2_BLOCK_SIZE;
    uint64_t last = (off + len - 1) / AXFS2_BLOCK_SIZE;
    for (uint64_t L = first; L <= last; L++) {
        uint64_t phys = 0;
        if (L >= axfs2_file_block_count(&f) ||
            axfs2_extent_block_to_phys(v, f.in.extent_root, L,
                                        &phys) != 0) {
            /* Hole (or block beyond the file size): zeros. */
            __builtin_memset(blk, 0, AXFS2_BLOCK_SIZE);
        } else if (axfs2_blk_read(v->ops, v->ctx, phys,
                                  blk, AXFS2_BLOCK_SIZE) != 0) {
            kfree(blk);
            return done;
        }
        size_t lo = (L == first) ? (off % AXFS2_BLOCK_SIZE) : 0;
        size_t hi = (L == last)
                  ? ((off + len - 1) % AXFS2_BLOCK_SIZE)
                  : (AXFS2_BLOCK_SIZE - 1);
        size_t clen = hi - lo + 1;
        __builtin_memcpy((uint8_t *)buf + done, blk + lo, clen);
        done += clen;
    }
    kfree(blk);
    return done;
}

/* Copy one vfs_dirent name. */
static void dirent_set_name(struct vfs_dirent *e, const uint8_t *name,
                            uint16_t len)
{
    int i = 0;
    while (i < MAX_NAME && i < len) {
        e->name[i] = (char)name[i];
        i++;
    }
    e->name[i] = 0;
}

/* VFS list: enumerate the entries of directory `dir`.
   "." and ".." are synthesized like the other filesystems. */
static int axfs2_list(struct vfs_super *sb, struct vnode *dir,
                      struct vfs_dirent *ents, int max)
{
    struct axfs2_state *st = (struct axfs2_state *)sb->priv;
    struct axfs2_volume *v = &st->vol;
    if (!dir || dir->type != VFS_DIR || !ents || max <= 0)
        return 0;
    uint32_t ino = (uint32_t)(uintptr_t)dir->priv;
    uint64_t root = axfs2_dir_root_of(v, ino);
    if (root == 0)
        return 0;
    uint8_t *idx_blk = kmalloc(AXFS2_BLOCK_SIZE);
    if (!idx_blk)
        return 0;
    if (axfs2_meta_read(v, root, idx_blk) != 0) {
        kfree(idx_blk);
        return 0;
    }
    uint32_t n = axfs2_index_entry_count(idx_blk);    int count = 0;
    if (count < max) {
        ents[count].type = VFS_DIR;
        __builtin_memset(ents[count].name, 0, MAX_NAME + 1);
        ents[count].name[0] = '.';
        count++;
    }
    if (count < max) {
        ents[count].type = VFS_DIR;
        __builtin_memset(ents[count].name, 0, MAX_NAME + 1);
        ents[count].name[0] = '.';
        ents[count].name[1] = '.';
        count++;
    }
    for (uint32_t i = 0; i < n && count < max; i++) {
        const struct axfs2_index_entry *e =
            axfs2_index_entry_at(idx_blk, i);
        uint8_t *leaf_blk = kmalloc(AXFS2_BLOCK_SIZE);
        if (!leaf_blk)
            break;
        if (axfs2_meta_read(v, e->child, leaf_blk) != 0) {
            kfree(leaf_blk);
            continue;
        }
        uint32_t nl = axfs2_dir_leaf_entry_count(leaf_blk);        for (uint32_t j = 0; j < nl && count < max; j++) {
            uint8_t *rec = (uint8_t *)axfs2_dir_entry_at(leaf_blk, j);
            uint16_t nlen = axfs2_dir_name_len(rec);            if (nlen == 0 || nlen > MAX_NAME)
                continue;
            if (count < max) {
                ents[count].type =
                    (axfs2_dir_entry_type(rec) == AXFS2_INODE_DIR)
                        ? VFS_DIR : VFS_FILE;
                dirent_set_name(&ents[count], rec + 2, nlen);
            }            count++;
        }
        kfree(leaf_blk);
    }
    kfree(idx_blk);
    return count;
}

static void axfs2_inode_free(struct vnode *n)
{
    if (!n)
        return;
    if (n->sb && n == n->sb->root)
        return;   /* keep the cached root inode */
    kfree(n);
}

static struct vfs_fops g_axfs2_ops = {
    .lookup = axfs2_lookup,
    .read = axfs2_read,
    .list = axfs2_list,
    .create = 0,
    .remove = 0,
    .write = 0,
    .mmap = 0,
    .inode_free = axfs2_inode_free,
};

int axfs2_mount_part(int bus, int drive, int part, const char *mp)
{
    ide_probe(0, 0);
    struct block_dev *bd = ide_get_dev(bus, drive);
    if (!bd)
        return -1;
    return axfs2_mount_block(bd, part, mp);
}

int axfs2_mount_block(struct block_dev *bd, int part, const char *mp)
{
    if (!bd || !bd->present)
        return -1;
    uint32_t start = 0;
    if (part > 0)
    {
        struct partition parts[IDE_MAX_PARTS];
        int np = ide_read_partitions(bd, parts, IDE_MAX_PARTS);
        if (part >= np)
            return -1;
        start = parts[part].start_lba;
    }
    struct axfs2_state *st = kmalloc(sizeof(*st));
    if (!st)
        return -1;
    __builtin_memset(st, 0, sizeof(*st));
    st->io.bd = bd;
    st->io.part_start = start;

    /* volume_open keeps a pointer to this ops table for the life of the
       volume, so it must not be a stack local: after this function returns
       the slot is reused and post-mount reads call through garbage. The
       ops are stateless (per-volume state is the ctx), so one static table
       serves every mount. */
    static const struct axfs2_block_ops vops = { axfs2_io_read, axfs2_io_write,
                                                 axfs2_io_flush };
    if (axfs2_volume_open(&st->vol, &vops, &st->io) != 0)
    {
        printk("axfs2: volume_open failed\n");
        kfree(st);
        return -1;
    }
    if (axfs2_load_inode_cache(&st->vol) != 0)
    {
        printk("axfs2: inode cache load failed\n");
        kfree(st);
        return -1;
    }
    struct vfs_super *sb = vfs_mount(mp, FS_AXFS2, &g_axfs2_ops, st);
    if (!sb)
    {
        kfree(st);
        return -1;
    }
    uint32_t root_ino = (uint32_t)st->vol.root_inode;
    struct vnode *root = axfs2_vnode_new(sb, &st->vol, root_ino, "/");
    if (!root)
    {
        kfree(st);
        return -1;
    }
    sb->root = root;
    printk("axfs2: mounted '%s' root=%lu blocks=%lu\n", mp,
           (unsigned long)root_ino, (unsigned long)st->vol.total_blocks);
    return 0;
}
