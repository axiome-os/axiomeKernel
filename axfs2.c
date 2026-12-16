/* AXFS2 root filesystem mount for the kernel (increment 2).
 *
 * Bridges the kernel block device (512-byte sectors) to the AXFS2
 * block I/O ops (4096-byte blocks), opens the AXFS2 volume from
 * the root partition, and exposes it read-write through the
 * generic VFS: lookup / read / list plus create / remove / write /
 * rename / link / symlink / truncate / utime / setattr.
 *
 * Mutation discipline (mirrors the core transaction design):
 * every metadata-changing op runs inside one AXFS2 transaction
 * (staged writes + copy-on-write, published by the superblock
 * commit point). Data blocks are written directly to the device
 * (the core file.c pattern): a crash mid-write can tear an
 * overwritten data block, but can never corrupt metadata, and
 * newly allocated blocks only become reachable at commit.
 * Aborts discard staged metadata; the orphaned data blocks are
 * reclaimed by the recovery pass at next open.
 *
 * All ops run under the VFS mutex, which serializes transactions
 * on the single mounted volume. After each commit the inode
 * cache entries for touched inodes are refreshed from disk and
 * the metadata block cache is flushed, so reads never see stale
 * records or CoW-superseded blocks.
 *
 * Stack note: the early-boot path runs on the bootstrap stack,
 * and the read/list walks there must not hold 4 KiB stack buffers
 * across core calls, so they use heap buffers. Runtime mutation
 * paths call the core directly (4 KiB core frames nested a few
 * deep); the 128 KiB thread stacks accommodate them. */

#include "axfs2.h"
#include "vfs.h"
#include "ide.h"
#include "slab.h"
#include "printk.h"
#include "string.h"
#include "spinlock.h"
#include "sched.h"

#include "volume.h"
#include "inode.h"
#include "dir.h"
#include "dir_tree.h"
#include "file.h"
#include "extent.h"
#include "extent_leaf.h"
#include "extent_index.h"
#include "extent_tree.h"
#include "transaction.h"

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
    if (!v || block >= v->total_blocks)
        return -1;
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
    struct vfs_super *sb;      /* set at mount (statfs bookkeeping) */
    /* Per-volume inode cache (was one global cache shared by all
       mounts: mounting a second volume overwrote the first one's
       records, so its fds resolved extents in the wrong volume). */
    struct axfs2_inode *ino_cache;
    uint32_t ino_cache_count;
};

static struct axfs2_state *axfs2_state_of(struct axfs2_volume *v)
{
    return (struct axfs2_state *)((char *)v -
                                  offsetof(struct axfs2_state, vol));
}

/* Small local string helpers (the paths here are bounded). */
static size_t axfs2_slen(const char *s)
{
    size_t n = 0;
    while (s && s[n])
        n++;
    return n;
}

static void axfs2_scopy(char *dst, size_t cap, const char *src)
{
    size_t i = 0;
    if (cap == 0)
        return;
    while (src && src[i] && i + 1 < cap) {
        dst[i] = src[i];
        i++;
    }
    dst[i] = 0;
}

/* Byte equality (kernel string.c has no memcmp). */
static int axfs2_mem_eq(const void *a, const void *b, size_t n)
{
    const uint8_t *x = (const uint8_t *)a;
    const uint8_t *y = (const uint8_t *)b;
    for (size_t i = 0; i < n; i++)
        if (x[i] != y[i])
            return 0;
    return 1;
}

static void axfs2_scopy_range(char *dst, size_t cap, const char *src,
                              size_t len)
{
    size_t i = 0;
    if (cap == 0)
        return;
    while (i < len && src[i] && i + 1 < cap) {
        dst[i] = src[i];
        i++;
    }
    dst[i] = 0;
}

/* Cached inode records, loaded once from the inode table and
   refreshed per-inode after every committed mutation. The array
   is capacity-sized (whole table blocks); slots at or past
   v->inode_count are marked free. */
/* Cache storage lives in struct axfs2_state (per-volume). */

/* Grow the inode cache to cover v->inode_count (rounded up to a
   whole number of table blocks). Existing records are kept. */
static int axfs2_cache_ensure(struct axfs2_volume *v)
{
    struct axfs2_state *st = axfs2_state_of(v);
    struct axfs2_inode *s_ino_cache = st->ino_cache;
    uint64_t per_block = AXFS2_BLOCK_SIZE / sizeof(struct axfs2_inode);
    uint64_t nblocks = (v->inode_count * sizeof(struct axfs2_inode) +
                        AXFS2_BLOCK_SIZE - 1) / AXFS2_BLOCK_SIZE;
    uint64_t cap = nblocks * per_block;
    if (cap < v->inode_count)
        cap = v->inode_count;
    if (s_ino_cache && cap <= st->ino_cache_count)
        return 0;
    struct axfs2_inode *nc = kmalloc((size_t)cap * sizeof(struct axfs2_inode));
    if (!nc)
        return -1;
    uint32_t old = st->ino_cache_count;
    if (s_ino_cache) {
        __builtin_memcpy(nc, s_ino_cache,
                         (size_t)old * sizeof(struct axfs2_inode));
        kfree(s_ino_cache);
    }
    for (uint64_t i = old; i < cap; i++) {
        __builtin_memset(&nc[i], 0, sizeof(nc[i]));
        nc[i].inode_number = 0xFFFFFFFFu;
    }
    st->ino_cache = nc;
    st->ino_cache_count = (uint32_t)cap;
    return 0;
}

/* Reload one cache slot from disk (post-commit). A slot whose
   record no longer loads (freed inode) is marked free. */
static void axfs2_cache_refresh(struct axfs2_volume *v, uint32_t ino)
{
    struct axfs2_state *st = axfs2_state_of(v);
    struct axfs2_inode *s_ino_cache = st->ino_cache;
    if (axfs2_cache_ensure(v) != 0 || ino >= st->ino_cache_count)
        return;
    s_ino_cache = st->ino_cache;   /* ensure may have reallocated */
    struct axfs2_inode in;
    if (ino < v->inode_count && axfs2_inode_load(v, ino, &in) == 0)
        s_ino_cache[ino] = in;
    else {
        __builtin_memset(&s_ino_cache[ino], 0, sizeof(s_ino_cache[ino]));
        s_ino_cache[ino].inode_number = 0xFFFFFFFFu;
    }
}

/* Drop every cached metadata block. Called after each commit and
   abort: CoW may have superseded cached blocks, and freed blocks
   may be reallocated with new content under the same number. */
static void axfs2_meta_flush(void)
{
    unsigned long fl = spin_lock_irq(&s_meta_lock);
    for (int i = 0; i < AXFS2_META_CACHE_N; i++)
        s_meta_cache[i].used = 0;
    spin_unlock_irq(&s_meta_lock, fl);
}

/* Count free blocks by scanning the group bitmaps directly. */
static uint64_t axfs2_count_free_blocks(struct axfs2_volume *v)
{
    uint8_t *bm = kmalloc(AXFS2_BLOCK_SIZE);
    if (!bm)
        return 0;
    uint64_t freeb = 0;
    for (uint64_t g = 0; g < v->group_count; g++) {
        uint64_t bb = axfs2_volume_bitmap_block(v, g);
        if (axfs2_blk_read(v->ops, v->ctx, bb, bm, AXFS2_BLOCK_SIZE) != 0)
            continue;
        uint64_t start = g * v->blocks_per_group;
        uint64_t limit = v->total_blocks - start;
        if (limit > v->blocks_per_group)
            limit = v->blocks_per_group;
        for (uint64_t i = 0; i < limit; i++)
            if (!(bm[i / 8] & (1u << (i % 8))))
                freeb++;
    }
    kfree(bm);
    return freeb;
}

/* Post-commit bookkeeping: refresh the touched inode cache slots,
   flush the metadata cache, and update the statfs free count. */
static void axfs2_post_tx(struct axfs2_state *st, const uint32_t *inos,
                          int ninos)
{
    axfs2_meta_flush();
    for (int i = 0; i < ninos; i++)
        axfs2_cache_refresh(&st->vol, inos[i]);
    if (st->sb)
        st->sb->sb_bfree = axfs2_count_free_blocks(&st->vol);
}

/* Commit the active transaction; on failure abort (discarding
   staged metadata) and flush caches. Returns 0 or -EIO. */
static int axfs2_tx_commit(struct axfs2_state *st, const uint32_t *inos,
                           int ninos)
{
    if (axfs2_transaction_commit(&st->vol) != 0) {
        axfs2_transaction_abort(&st->vol);
        axfs2_meta_flush();
        return -EIO;
    }
    axfs2_post_tx(st, inos, ninos);
    return 0;
}

/* Abort the active transaction and flush caches. */
static void axfs2_tx_abort(struct axfs2_state *st)
{
    axfs2_transaction_abort(&st->vol);
    axfs2_meta_flush();
}

/* Copy the whole inode table (records never cross a block
   boundary) into the cache. Returns 0 on success. */
static int axfs2_load_inode_cache(struct axfs2_volume *v)
{
    struct axfs2_state *st = axfs2_state_of(v);
    if (axfs2_cache_ensure(v) != 0)
        return -1;
    struct axfs2_inode *s_ino_cache = st->ino_cache;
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
    struct axfs2_state *st = axfs2_state_of(v);
    if (ino >= v->inode_count || !st->ino_cache ||
        ino >= st->ino_cache_count)
        return -1;
    if (st->ino_cache[ino].inode_number != ino)
        return -1;
    *out = st->ino_cache[ino];
    return 0;
}

/* Load the record for a vnode-opened inode and verify its generation
   still matches the open: if the slot was unlinked and reallocated,
   the fd is stale and must fail instead of aliasing the new file. */
static int axfs2_load_for_node(struct axfs2_volume *v, struct vnode *node,
                               struct axfs2_inode *out)
{
    uint32_t ino = (uint32_t)(uintptr_t)node->priv;
    if (axfs2_inode_load_v(v, ino, out) != 0)
        return -1;
    return out->generation == node->v_gen ? 0 : -1;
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

/* Forward: defined below with the other heap-buffer tree walks. */
static int axfs2_extent_block_to_phys(struct axfs2_volume *v,
                                      uint64_t extent_root,
                                      uint64_t L, uint64_t *phys);

/* Read `len` bytes of inode record `in` starting at `off` through
   its extent mapping (holes read as zeros). Heap block buffer;
   returns bytes read (short at EOF or on I/O error). */
static size_t axfs2_read_inode(struct axfs2_volume *v,
                               const struct axfs2_inode *in,
                               size_t off, void *buf, size_t len)
{
    if (off >= (size_t)in->size)
        return 0;
    size_t total = (size_t)in->size;
    if (off + len > total)
        len = total - off;
    if (len == 0)
        return 0;
    uint8_t *blk = kmalloc(AXFS2_BLOCK_SIZE);
    if (!blk)
        return 0;
    size_t done = 0;
    uint64_t first = off / AXFS2_BLOCK_SIZE;
    uint64_t last = (off + len - 1) / AXFS2_BLOCK_SIZE;
    uint64_t nblocks = (in->size + AXFS2_BLOCK_SIZE - 1) / AXFS2_BLOCK_SIZE;
    for (uint64_t L = first; L <= last; L++) {
        uint64_t phys = 0;
        if (L >= nblocks ||
            axfs2_extent_block_to_phys(v, in->extent_root, L, &phys) != 0) {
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

/* Create a vnode for inode `ino`. `name` (may be 0) is copied
   into the vnode name. Symlink inodes come back as VFS_SYMLINK
   with the target loaded into ->data (the generic VFS follow
   loop and vfs_readlink consume it). */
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
    n->type = (in.in_type == AXFS2_INODE_DIR) ? VFS_DIR
              : (in.in_type == AXFS2_INODE_SYMLINK) ? VFS_SYMLINK
              : VFS_FILE;
    n->size = (size_t)in.size;
    n->priv = (void *)(uintptr_t)ino;
    n->v_ino = ino;
    n->v_gen = in.generation;
    n->v_nlink = in.link_count;
    n->v_uid = in.uid;
    n->v_gid = in.gid;
    n->v_mode = (uint16_t)(in.mode & 07777);
    n->v_atime = (int64_t)in.atime;
    n->v_mtime = (int64_t)in.mtime;
    n->v_ctime = (int64_t)in.ctime;
    if (in.in_type == AXFS2_INODE_SYMLINK && in.size <= AXFS2_BLOCK_SIZE) {
        n->data = kmalloc((size_t)in.size + 1);
        if (n->data) {
            size_t got = axfs2_read_inode(v, &in, 0, n->data,
                                          (size_t)in.size);
            n->data[got] = 0;
            n->cap = (size_t)in.size + 1;
        }
    }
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
        return -1;   /* empty leaf sorts before any name (core dir.c) */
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
            uint64_t off = L - e->logical_start;
            if (e->physical_start >= v->total_blocks ||
                off >= v->total_blocks - e->physical_start ||
                e->block_count > v->total_blocks - e->physical_start)
            {
                kfree(leaf_blk);
                return -1;
            }
            *phys = e->physical_start + off;
            kfree(leaf_blk);
            return 0;
        }
    }
    kfree(leaf_blk);
    return -1;
}

/* Load the symlink target of `ino` into `out` (NUL-terminated).
   Returns 0 on success, -1 on error. */
static int axfs2_read_symlink_target(struct axfs2_volume *v, uint32_t ino,
                                     char *out, size_t cap)
{
    struct axfs2_inode in;
    if (axfs2_inode_load_v(v, ino, &in) != 0 ||
        in.in_type != AXFS2_INODE_SYMLINK || in.size >= cap)
        return -1;
    size_t got = axfs2_read_inode(v, &in, 0, out, (size_t)in.size);
    if (got != (size_t)in.size)
        return -1;
    out[got] = 0;
    return 0;
}

/* Resolve `relpath` starting at inode `start_ino` (usually the fs
   root). Symlink components are followed except, when
   follow_final == 0, a trailing one (the unfollowed target inode
   is returned, for lstat/readlink/unlink). Relative targets splice
   from the containing directory; absolute targets from the fs
   root (a target outside this mount cannot be resolved here and
   fails with -ENOENT). "." and ".." are handled by tracking the
   descended directory path textually: exact when the walk starts
   at the fs root (all VFS lookups and mutation-op resolutions do);
   for a non-root start (the single-component no-follow lookup)
   ".." above the start directory fails with -ENOENT instead of
   guessing. On success *ino_out and *type_out (AXFS2_INODE_*
   record type) are set. Returns 0 or a negative errno. */
static int axfs2_walk(struct axfs2_state *st, uint32_t start_ino,
                      const char *relpath, int follow_final,
                      uint32_t *ino_out, uint32_t *type_out)
{
    struct axfs2_volume *v = &st->vol;
    const char *mp = st->sb ? st->sb->mountpoint : "/";
    size_t mpl = axfs2_slen(mp);
    char pathbuf[512];
    char newbuf[512];
    axfs2_scopy(pathbuf, sizeof(pathbuf), relpath);
    uint32_t stack[64];          /* dir inode chain below the start */
    char prefix[512];            /* textual path of cur below start */
    int root_tracked = ((uint32_t)v->root_inode == start_ino);

    for (int depth = 0; depth < 40; depth++)
    {
        uint32_t cur = start_ino;
        int sp = 0;
        stack[sp++] = cur;
        prefix[0] = 0;
        uint32_t last_ino = cur;
        uint32_t last_type = 0;
        struct axfs2_inode cur_rec;
        int have_last = 0;
        const char *p = pathbuf;
        int restarted = 0;

        if (axfs2_inode_load_v(v, cur, &cur_rec) != 0)
            return -ENOENT;
        last_type = cur_rec.in_type;

        while (1) {
            while (*p == '/')
                p++;
            if (!*p)
                break;
            const char *seg = p;
            while (*p && *p != '/')
                p++;
            size_t sl = (size_t)(p - seg);
            if (sl == 0)
                continue;
            /* is this the final component (only slashes remain)? */
            const char *q = p;
            while (*q == '/')
                q++;
            int is_last = (*q == 0);

            if (sl == 1 && seg[0] == '.')
                continue;
            if (sl == 2 && seg[0] == '.' && seg[1] == '.') {
                if (sp > 1) {
                    sp--;
                    /* truncate prefix at its last component */
                    size_t pl = axfs2_slen(prefix);
                    while (pl > 0 && prefix[pl - 1] != '/')
                        pl--;
                    if (pl > 0)
                        pl--;    /* drop the slash too */
                    prefix[pl] = 0;
                    cur = stack[sp - 1];
                } else if (!root_tracked) {
                    return -ENOENT;   /* ".." above a non-root start */
                }
                /* at the (root) start: ".." stays */
                if (axfs2_inode_load_v(v, cur, &cur_rec) != 0)
                    return -ENOENT;
                last_ino = cur;
                last_type = cur_rec.in_type;
                have_last = 1;
                continue;
            }
            if (sl > MAX_NAME)
                return -EINVAL;
            if (cur_rec.in_type != AXFS2_INODE_DIR)
                return -ENOTDIR;
            uint64_t root = cur_rec.extent_root;
            if (root == 0)
                return -ENOENT;
            uint32_t ino = 0;
            uint8_t etype = 0;
            if (axfs2_dir_lookup_heap(v, root, (const uint8_t *)seg,
                                      (uint16_t)sl, &ino, &etype) != 0)
                return -ENOENT;
            struct axfs2_inode rec;
            if (axfs2_inode_load_v(v, ino, &rec) != 0)
                return -ENOENT;
            last_ino = ino;
            last_type = rec.in_type;
            have_last = 1;

            if (rec.in_type == AXFS2_INODE_SYMLINK &&
                (!is_last || follow_final)) {
                char target[512];
                if (axfs2_read_symlink_target(v, ino, target,
                                              sizeof(target)) != 0)
                    return -ENOENT;
                const char *rest = q;   /* next segment or EOS */
                size_t o = 0;
                uint32_t restart_ino;
                int restart_tracked;
                if (target[0] == '/') {
                    const char *t = target;
                    if (mpl == 1) {
                        t = target + 1;    /* mounted at "/" */
                    } else if (axfs2_slen(target) > mpl &&
                               axfs2_mem_eq(target, mp, mpl) &&
                               target[mpl] == '/') {
                        t = target + mpl + 1;
                    } else {
                        return -ENOENT;    /* outside this mount */
                    }
                    restart_ino = (uint32_t)v->root_inode;
                    restart_tracked = 1;
                    while (*t && o < sizeof(newbuf) - 1)
                        newbuf[o++] = *t++;
                } else if (root_tracked) {
                    /* splice: prefix/target/rest, restart at root */
                    restart_ino = (uint32_t)v->root_inode;
                    restart_tracked = 1;
                    const char *pre = prefix[0] == '/' ? prefix + 1
                                                       : prefix;
                    while (*pre && o < sizeof(newbuf) - 1)
                        newbuf[o++] = *pre++;
                    if (o && newbuf[o - 1] != '/' &&
                        o < sizeof(newbuf) - 1)
                        newbuf[o++] = '/';
                    size_t ti = 0;
                    while (target[ti] && o < sizeof(newbuf) - 1)
                        newbuf[o++] = target[ti++];
                } else {
                    /* non-root start: splice from the containing
                       directory, textual tracking stops here */
                    restart_ino = cur;
                    restart_tracked = 0;
                    size_t ti = 0;
                    while (target[ti] && o < sizeof(newbuf) - 1)
                        newbuf[o++] = target[ti++];
                }
                newbuf[o] = 0;
                if (*rest) {
                    if (o && newbuf[o - 1] != '/' &&
                        o < sizeof(newbuf) - 1)
                        newbuf[o++] = '/';
                    size_t ri = 0;
                    while (rest[ri] && o < sizeof(newbuf) - 1)
                        newbuf[o++] = rest[ri++];
                    newbuf[o] = 0;
                }
                axfs2_scopy(pathbuf, sizeof(pathbuf), newbuf);
                start_ino = restart_ino;
                root_tracked = restart_tracked;
                restarted = 1;
                break;
            }

            /* Descend. */
            cur = ino;
            cur_rec = rec;
            if (rec.in_type == AXFS2_INODE_DIR && sp < 64) {
                size_t pl = axfs2_slen(prefix);
                if (pl < sizeof(prefix) - 1)
                    prefix[pl++] = '/';
                size_t si = 0;
                while (si < sl && pl < sizeof(prefix) - 1)
                    prefix[pl++] = seg[si++];
                prefix[pl] = 0;
                stack[sp++] = ino;
            }
        }
        if (!restarted) {
            *ino_out = have_last ? last_ino : start_ino;
            if (!have_last &&
                axfs2_inode_load_v(v, start_ino, &cur_rec) == 0)
                last_type = cur_rec.in_type;
            *type_out = last_type;
            return 0;
        }
    }
    return -ELOOP;
}

/* Split `relpath` into parent directory + final component and
   resolve the parent inode (following links). The parent path is
   resolved from the fs root. Returns 0 or a negative errno. */
static int axfs2_resolve_parent(struct axfs2_state *st,
                                const char *relpath,
                                uint32_t *parent_ino_out,
                                char *base, size_t base_cap)
{
    struct axfs2_volume *v = &st->vol;
    const char *slash = 0;
    for (const char *q = relpath; *q; q++)
        if (*q == '/')
            slash = q;
    const char *b;
    char parent_rel[512];
    if (!slash || slash == relpath) {
        parent_rel[0] = 0;
        b = slash ? slash + 1 : relpath;
    } else {
        axfs2_scopy_range(parent_rel, sizeof(parent_rel), relpath,
                          (size_t)(slash - relpath));
        b = slash + 1;
    }
    axfs2_scopy(base, base_cap, b);
    size_t bl = axfs2_slen(base);
    if (bl == 0 || bl > MAX_NAME ||
        (bl == 1 && base[0] == '.') ||
        (bl == 2 && base[0] == '.' && base[1] == '.'))
        return -EINVAL;
    if (parent_rel[0] == 0) {
        *parent_ino_out = (uint32_t)v->root_inode;
        return 0;
    }
    uint32_t pino = 0, ptype = 0;
    int r = axfs2_walk(st, (uint32_t)v->root_inode, parent_rel, 1,
                       &pino, &ptype);
    if (r != 0)
        return r;
    if (ptype != AXFS2_INODE_DIR)
        return -ENOTDIR;
    *parent_ino_out = pino;
    return 0;
}

/* Look up `base` in the directory whose tree root is `root_block`
   (heap walk; call only outside a transaction). 0 / -ENOENT. */
static int axfs2_parent_lookup(struct axfs2_volume *v, uint64_t root_block,
                               const char *base, uint32_t *ino_out,
                               uint8_t *etype_out)
{
    if (axfs2_dir_lookup_heap(v, root_block, (const uint8_t *)base,
                              (uint16_t)axfs2_slen(base), ino_out,
                              etype_out) != 0)
        return -ENOENT;
    return 0;
}

/* Number of real entries in the directory tree at `root_block`
   (heap walk; outside a transaction). -1 on error. */
static long axfs2_dir_entry_count(struct axfs2_volume *v,
                                  uint64_t root_block)
{
    uint8_t *idx_blk = kmalloc(AXFS2_BLOCK_SIZE);
    if (!idx_blk)
        return -1;
    if (axfs2_meta_read(v, root_block, idx_blk) != 0) {
        kfree(idx_blk);
        return -1;
    }
    long total = 0;
    uint32_t n = axfs2_index_entry_count(idx_blk);
    for (uint32_t i = 0; i < n; i++) {
        const struct axfs2_index_entry *e =
            axfs2_index_entry_at(idx_blk, i);
        uint8_t *leaf_blk = kmalloc(AXFS2_BLOCK_SIZE);
        if (!leaf_blk)
            break;
        if (axfs2_meta_read(v, e->child, leaf_blk) == 0)
            total += (long)axfs2_dir_leaf_entry_count(leaf_blk);
        kfree(leaf_blk);
    }
    kfree(idx_blk);
    return total;
}

/* VFS lookup: resolve `relpath` under `dir`. A trailing symlink is
   returned as itself (the generic VFS layer follows it for plain
   lookups); intermediate symlinks are followed here. */
static struct vnode *axfs2_lookup(struct vfs_super *sb, struct vnode *dir,
                                  const char *relpath)
{
    struct axfs2_state *st = (struct axfs2_state *)sb->priv;
    uint32_t ino = 0, type = 0;
    if (axfs2_walk(st, (uint32_t)(uintptr_t)dir->priv, relpath, 0,
                   &ino, &type) != 0)
        return 0;
    return axfs2_vnode_new(sb, &st->vol, ino, 0);
}

/* VFS read: copy `len` bytes of `node` starting at `off`.
   Files are read through their extent mapping; holes read
   as zeros. The inode comes from the cache. */
static size_t axfs2_read(struct vfs_super *sb, struct vnode *node,
                         size_t off, void *buf, size_t len)
{
    struct axfs2_state *st = (struct axfs2_state *)sb->priv;
    struct axfs2_volume *v = &st->vol;
    if (!node || node->type != VFS_FILE)
        return 0;
    struct axfs2_inode in;
    if (axfs2_load_for_node(v, node, &in) != 0)
        return 0;
    return axfs2_read_inode(v, &in, off, buf, len);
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
                uint8_t et = axfs2_dir_entry_type(rec);
                ents[count].type = (et == AXFS2_INODE_DIR) ? DT_DIR
                                   : (et == AXFS2_INODE_SYMLINK) ? DT_LNK
                                   : DT_FILE;
                dirent_set_name(&ents[count], rec + 2, nlen);
            }            count++;
        }
        kfree(leaf_blk);
    }
    kfree(idx_blk);
    return count;
}

/* ---- mutation ops (all run under the VFS mutex) ---- */

/* Owner for a freshly created inode (mirrors ramfs_set_attrs). */
static void axfs2_current_owner(uint32_t *uid, uint32_t *gid)
{
    struct thread *t = sched_current();
    *uid = t ? (uint32_t)t->uid : 0;
    *gid = t ? (uint32_t)t->gid : 0;
}

static void axfs2_stamp(struct axfs2_inode *in, int64_t now)
{
    in->atime = (uint64_t)now;
    in->mtime = (uint64_t)now;
    in->ctime = (uint64_t)now;
    in->btime = (uint64_t)now;
}

/* Free a whole two-level tree rooted at `root` (index + leaves).
   For file extent trees the data blocks are freed too. Runs
   inside a transaction; reads are staged-aware core reads. */
static int axfs2_free_tree(struct axfs2_volume *v, uint64_t root,
                           int is_file_tree)
{
    if (!root)
        return 0;
    uint8_t *idx = kmalloc(AXFS2_BLOCK_SIZE);
    uint8_t *leaf = kmalloc(AXFS2_BLOCK_SIZE);
    if (!idx || !leaf) {
        if (idx) kfree(idx);
        if (leaf) kfree(leaf);
        return -1;
    }
    int r = -1;
    if (axfs2_volume_read_block(v, root, idx) != 0)
        goto out;
    {
        uint32_t n = axfs2_index_entry_count(idx);
        for (uint32_t i = 0; i < n; i++) {
            uint64_t child = axfs2_index_entry_at(idx, i)->child;
            if (is_file_tree) {
                if (axfs2_volume_read_block(v, child, leaf) != 0)
                    goto out;
                uint32_t ln = axfs2_extent_leaf_entry_count(leaf);
                for (uint32_t j = 0; j < ln; j++) {
                    const struct axfs2_extent *e =
                        (const struct axfs2_extent *)
                        (leaf + 8 + j * sizeof(struct axfs2_extent));
                    for (uint64_t b = 0; b < e->block_count; b++)
                        if (axfs2_volume_free_block(v,
                                                    e->physical_start + b) != 0)
                            goto out;
                }
            }
            if (axfs2_volume_free_block(v, child) != 0)
                goto out;
        }
    }
    if (axfs2_volume_free_block(v, root) != 0)
        goto out;
    r = 0;
out:
    kfree(idx);
    kfree(leaf);
    return r;
}

static int axfs2_free_inode_blocks(struct axfs2_volume *v,
                                   const struct axfs2_inode *in)
{
    /* Symlink extent trees hold target data blocks just like file
       trees; freeing only the tree skeleton leaked the data block
       (and, with the reclaim pass, masked the missing mark). */
    if (axfs2_free_tree(v, in->extent_root,
                        in->in_type == AXFS2_INODE_FILE ||
                        in->in_type == AXFS2_INODE_SYMLINK) != 0)
        return -EIO;
    if (axfs2_free_tree(v, in->xattr_root, 0) != 0)
        return -EIO;
    return 0;
}

/* fops.create: `type` is VFS_FILE or VFS_DIR (other types, e.g.
   FIFOs, are not representable on AXFS2). */
static int axfs2_create(struct vfs_super *sb, const char *relpath, int type)
{
    struct axfs2_state *st = (struct axfs2_state *)sb->priv;
    struct axfs2_volume *v = &st->vol;
    if (type != VFS_FILE && type != VFS_DIR)
        return -EINVAL;
    uint32_t parent_ino = 0;
    char base[MAX_NAME + 1];
    int r = axfs2_resolve_parent(st, relpath, &parent_ino, base,
                                 sizeof(base));
    if (r != 0)
        return r;
    struct axfs2_inode prec;
    if (axfs2_inode_load(v, parent_ino, &prec) != 0 ||
        prec.in_type != AXFS2_INODE_DIR || prec.extent_root == 0)
        return -ENOTDIR;
    uint32_t existing = 0;
    uint8_t etype = 0;
    if (axfs2_parent_lookup(v, prec.extent_root, base, &existing,
                            &etype) == 0)
        return -EEXIST;

    if (axfs2_transaction_begin(v) != 0)
        return -EIO;
    uint32_t ino = 0;
    uint32_t itype = (type == VFS_DIR) ? AXFS2_INODE_DIR : AXFS2_INODE_FILE;
    if (axfs2_volume_alloc_inode(v, itype, &ino) != 0) {
        axfs2_tx_abort(st);
        return -ENOSPC;
    }
    struct axfs2_inode in;
    if (axfs2_inode_load(v, ino, &in) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    int64_t now = vfs_now_sec();
    uint32_t uid, gid;
    axfs2_current_owner(&uid, &gid);
    in.mode = (type == VFS_DIR) ? 0755 : 0644;
    in.uid = uid;
    in.gid = gid;
    in.link_count = 1;
    in.size = 0;
    axfs2_stamp(&in, now);
    if (type == VFS_DIR) {
        uint64_t root = 0;
        if (axfs2_dir_init(v, &root) != 0) {
            axfs2_tx_abort(st);
            return -ENOSPC;
        }
        in.extent_root = root;
    }
    if (axfs2_inode_put(v, ino, &in) != 0 ||
        axfs2_dir_insert(v, prec.extent_root, (const uint8_t *)base,
                         (uint16_t)axfs2_slen(base), ino,
                         (uint8_t)itype) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    prec.mtime = (uint64_t)now;
    prec.ctime = (uint64_t)now;
    if (axfs2_inode_put(v, parent_ino, &prec) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    uint32_t touched[2] = { ino, parent_ino };
    return axfs2_tx_commit(st, touched, 2);
}

/* fops.remove: file, symlink, or empty directory. */
static int axfs2_remove(struct vfs_super *sb, const char *relpath)
{
    struct axfs2_state *st = (struct axfs2_state *)sb->priv;
    struct axfs2_volume *v = &st->vol;
    uint32_t parent_ino = 0;
    char base[MAX_NAME + 1];
    int r = axfs2_resolve_parent(st, relpath, &parent_ino, base,
                                 sizeof(base));
    if (r != 0)
        return r;
    struct axfs2_inode prec;
    if (axfs2_inode_load(v, parent_ino, &prec) != 0 ||
        prec.in_type != AXFS2_INODE_DIR || prec.extent_root == 0)
        return -ENOTDIR;
    uint32_t ino = 0;
    uint8_t etype = 0;
    if (axfs2_parent_lookup(v, prec.extent_root, base, &ino, &etype) != 0)
        return -ENOENT;
    if (ino == (uint32_t)v->root_inode)
        return -EPERM;
    struct axfs2_inode in;
    if (axfs2_inode_load(v, ino, &in) != 0)
        return -ENOENT;
    if (in.in_type == AXFS2_INODE_DIR) {
        long cnt = (in.extent_root == 0)
                       ? 0
                       : axfs2_dir_entry_count(v, in.extent_root);
        if (cnt < 0)
            return -EIO;
        if (cnt > 0)
            return -ENOTEMPTY;
    }

    if (axfs2_transaction_begin(v) != 0)
        return -EIO;
    int64_t now = vfs_now_sec();
    if (axfs2_dir_remove(v, prec.extent_root, (const uint8_t *)base,
                         (uint16_t)axfs2_slen(base)) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    if (in.link_count > 1) {
        in.link_count--;
        in.ctime = (uint64_t)now;
        if (axfs2_inode_put(v, ino, &in) != 0) {
            axfs2_tx_abort(st);
            return -EIO;
        }
    } else {
        if (axfs2_free_inode_blocks(v, &in) != 0 ||
            axfs2_volume_free_inode(v, ino) != 0) {
            axfs2_tx_abort(st);
            return -EIO;
        }
    }
    prec.mtime = (uint64_t)now;
    prec.ctime = (uint64_t)now;
    if (axfs2_inode_put(v, parent_ino, &prec) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    uint32_t touched[2] = { ino, parent_ino };
    return axfs2_tx_commit(st, touched, 2);
}

/* Write one logical block range of the file `rec` (transaction
   active). Extent/bitmap/inode updates go through the core
   (staged); the data block itself is written directly. */
static int axfs2_write_one_block(struct axfs2_volume *v,
                                 struct axfs2_inode *rec, uint64_t L,
                                 size_t boff, const uint8_t *data,
                                 size_t len)
{
    uint8_t *blk = kmalloc(AXFS2_BLOCK_SIZE);
    if (!blk)
        return -1;
    int r = -1;
    uint64_t phys = 0;
    uint32_t cnt = 0;
    int mapped = (rec->extent_root != 0 &&
                  axfs2_extent_tree_lookup(v, rec->extent_root, L,
                                           &phys, &cnt) == 0);
    if (mapped) {
        if (boff == 0 && len == AXFS2_BLOCK_SIZE) {
            r = axfs2_blk_write(v->ops, v->ctx, phys, data,
                                AXFS2_BLOCK_SIZE);
        } else if (axfs2_blk_read(v->ops, v->ctx, phys, blk,
                                  AXFS2_BLOCK_SIZE) == 0) {
            __builtin_memcpy(blk + boff, data, len);
            r = axfs2_blk_write(v->ops, v->ctx, phys, blk,
                                AXFS2_BLOCK_SIZE);
        }
    } else {
        if (rec->extent_root == 0 &&
            axfs2_extent_tree_init(v, &rec->extent_root) != 0)
            goto out;
        if (axfs2_volume_alloc_block(v, &phys) != 0)
            goto out;
        if (axfs2_extent_tree_insert(v, rec->extent_root, L, phys, 1) != 0)
            goto out;
        __builtin_memset(blk, 0, AXFS2_BLOCK_SIZE);
        __builtin_memcpy(blk + boff, data, len);
        r = axfs2_blk_write(v->ops, v->ctx, phys, blk, AXFS2_BLOCK_SIZE);
    }
out:
    kfree(blk);
    return r;
}

/* fops.write: transactional chunks; commits whenever the staged
   block budget runs low, so arbitrarily large writes work. */
static size_t axfs2_write(struct vfs_super *sb, struct vnode *node,
                          size_t off, const void *buf, size_t len)
{
    struct axfs2_state *st = (struct axfs2_state *)sb->priv;
    struct axfs2_volume *v = &st->vol;
    if (!node || node->type != VFS_FILE)
        return 0;
    uint32_t ino = (uint32_t)(uintptr_t)node->priv;
    struct axfs2_inode rec;
    if (axfs2_inode_load(v, ino, &rec) != 0 ||
        rec.in_type != AXFS2_INODE_FILE || rec.generation != node->v_gen)
        return 0;
    size_t done = 0;
    int64_t now = vfs_now_sec();
    int failed = 0;
    while (done < len && !failed) {
        if (axfs2_transaction_begin(v) != 0)
            break;
        while (done < len) {
            uint64_t L = (off + done) / AXFS2_BLOCK_SIZE;
            size_t boff = (off + done) % AXFS2_BLOCK_SIZE;
            size_t chunk = AXFS2_BLOCK_SIZE - boff;
            if (chunk > len - done)
                chunk = len - done;
            if (axfs2_write_one_block(v, &rec, L, boff,
                                      (const uint8_t *)buf + done,
                                      chunk) != 0) {
                failed = 1;
                break;
            }
            done += chunk;
            uint64_t sz = (uint64_t)off + done;
            if (sz > rec.size)
                rec.size = sz;
            if (v->tx_stage_count >= 40)
                break;   /* commit this chunk, start a fresh tx */
        }
        rec.mtime = (uint64_t)now;
        rec.ctime = (uint64_t)now;
        if (axfs2_inode_put(v, ino, &rec) != 0 ||
            axfs2_transaction_commit(v) != 0) {
            axfs2_transaction_abort(v);
            axfs2_meta_flush();
            failed = 1;
            break;
        }
        uint32_t touched[1] = { ino };
        axfs2_post_tx(st, touched, 1);
    }
    /* The vnode size must reflect persisted state only. */
    struct axfs2_inode persisted;
    if (axfs2_inode_load(v, ino, &persisted) == 0)
        node->size = (size_t)persisted.size;
    return done;
}

/* Drop/trim extents at or beyond `new_blocks` (transaction
   active), freeing their data blocks. */
static int axfs2_truncate_extents(struct axfs2_volume *v, uint64_t root,
                                  uint64_t new_blocks)
{
    uint8_t *idx = kmalloc(AXFS2_BLOCK_SIZE);
    uint8_t *leaf = kmalloc(AXFS2_BLOCK_SIZE);
    if (!idx || !leaf) {
        if (idx) kfree(idx);
        if (leaf) kfree(leaf);
        return -1;
    }
    int r = -1;
    if (axfs2_volume_read_block(v, root, idx) != 0)
        goto out;
    {
        uint32_t n = axfs2_index_entry_count(idx);
        uint64_t *children = NULL;
        if (n > 0) {
            children = kmalloc((size_t)n * sizeof(uint64_t));
            if (!children)
                goto out;
            for (uint32_t i = 0; i < n; i++)
                children[i] = axfs2_index_entry_at(idx, i)->child;
        }
        r = 0;
        for (uint32_t i = 0; i < n && r == 0; i++) {
            if (axfs2_volume_read_block(v, children[i], leaf) != 0) {
                r = -1;
                break;
            }
            uint32_t ln = axfs2_extent_leaf_entry_count(leaf);
            /* Snapshot this leaf's extents before mutating it. */
            struct axfs2_extent *snap = NULL;
            if (ln > 0) {
                snap = kmalloc((size_t)ln * sizeof(struct axfs2_extent));
                if (!snap) {
                    r = -1;
                    break;
                }
                __builtin_memcpy(snap, leaf + 8,
                                 (size_t)ln * sizeof(struct axfs2_extent));
            }
            for (uint32_t j = 0; j < ln && r == 0; j++) {
                struct axfs2_extent e = snap[j];
                if (e.logical_start >= new_blocks) {
                    if (axfs2_extent_tree_remove(v, root,
                                                 e.logical_start) != 0)
                        r = -1;
                    for (uint64_t b = 0; b < e.block_count && r == 0; b++)
                        if (axfs2_volume_free_block(v,
                                                    e.physical_start + b) != 0)
                            r = -1;
                } else if (e.logical_start + e.block_count > new_blocks) {
                    uint32_t new_count =
                        (uint32_t)(new_blocks - e.logical_start);
                    if (axfs2_extent_tree_remove(v, root,
                                                 e.logical_start) != 0)
                        r = -1;
                    else if (axfs2_extent_tree_insert(v, root,
                                                      e.logical_start,
                                                      e.physical_start,
                                                      new_count) != 0)
                        r = -1;
                    for (uint32_t b = new_count; b < e.block_count && r == 0; b++)
                        if (axfs2_volume_free_block(v,
                                                    e.physical_start + b) != 0)
                            r = -1;
                }
            }
            if (snap)
                kfree(snap);
        }
        if (children)
            kfree(children);
    }
out:
    kfree(idx);
    kfree(leaf);
    return r;
}

/* fops.truncate: shrink frees extents; grow zero-fills the tail
   of the straddling block (further blocks are holes). */
static int axfs2_truncate_op(struct vfs_super *sb, struct vnode *node,
                             uint64_t len)
{
    struct axfs2_state *st = (struct axfs2_state *)sb->priv;
    struct axfs2_volume *v = &st->vol;
    if (!node || node->type != VFS_FILE)
        return -EINVAL;
    uint32_t ino = (uint32_t)(uintptr_t)node->priv;
    struct axfs2_inode rec;
    if (axfs2_inode_load(v, ino, &rec) != 0 ||
        rec.in_type != AXFS2_INODE_FILE || rec.generation != node->v_gen)
        return -EINVAL;
    if (len == rec.size)
        return 0;
    uint64_t old_size = rec.size;
    int64_t now = vfs_now_sec();
    if (axfs2_transaction_begin(v) != 0)
        return -EIO;
    if (len < old_size) {
        uint64_t new_blocks =
            (len + AXFS2_BLOCK_SIZE - 1) / AXFS2_BLOCK_SIZE;
        if (rec.extent_root != 0 &&
            axfs2_truncate_extents(v, rec.extent_root, new_blocks) != 0) {
            axfs2_tx_abort(st);
            return -EIO;
        }
    } else if (old_size % AXFS2_BLOCK_SIZE != 0) {
        /* Grow: zero the stale tail of the straddling block. */
        uint64_t L = old_size / AXFS2_BLOCK_SIZE;
        size_t boff = (size_t)(old_size % AXFS2_BLOCK_SIZE);
        uint64_t phys = 0;
        uint32_t cnt = 0;
        if (rec.extent_root != 0 &&
            axfs2_extent_tree_lookup(v, rec.extent_root, L,
                                     &phys, &cnt) == 0) {
            uint8_t *blk = kmalloc(AXFS2_BLOCK_SIZE);
            if (!blk) {
                axfs2_tx_abort(st);
                return -ENOMEM;
            }
            int bad = (axfs2_blk_read(v->ops, v->ctx, phys, blk,
                                      AXFS2_BLOCK_SIZE) != 0);
            if (!bad) {
                __builtin_memset(blk + boff, 0, AXFS2_BLOCK_SIZE - boff);
                bad = (axfs2_blk_write(v->ops, v->ctx, phys, blk,
                                       AXFS2_BLOCK_SIZE) != 0);
            }
            kfree(blk);
            if (bad) {
                axfs2_tx_abort(st);
                return -EIO;
            }
        }
    }
    rec.size = len;
    rec.mtime = (uint64_t)now;
    rec.ctime = (uint64_t)now;
    if (axfs2_inode_put(v, ino, &rec) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    uint32_t touched[1] = { ino };
    int r = axfs2_tx_commit(st, touched, 1);
    if (r == 0)
        node->size = (size_t)len;
    return r;
}

/* Stamp mtime/ctime on a parent record loaded in `rec`. */
static void axfs2_touch_parent(struct axfs2_inode *rec, int64_t now)
{
    rec->mtime = (uint64_t)now;
    rec->ctime = (uint64_t)now;
}

/* fops.rename: move + replace atomically in one transaction. */
static int axfs2_rename_op(struct vfs_super *sb, const char *rel_old,
                           const char *rel_new)
{
    struct axfs2_state *st = (struct axfs2_state *)sb->priv;
    struct axfs2_volume *v = &st->vol;
    uint32_t old_parent = 0, new_parent = 0;
    char base_old[MAX_NAME + 1], base_new[MAX_NAME + 1];
    int r = axfs2_resolve_parent(st, rel_old, &old_parent, base_old,
                                 sizeof(base_old));
    if (r != 0)
        return r;
    r = axfs2_resolve_parent(st, rel_new, &new_parent, base_new,
                             sizeof(base_new));
    if (r != 0)
        return r;
    struct axfs2_inode op_rec, np_rec;
    if (axfs2_inode_load(v, old_parent, &op_rec) != 0 ||
        axfs2_inode_load(v, new_parent, &np_rec) != 0 ||
        op_rec.extent_root == 0 || np_rec.extent_root == 0)
        return -ENOENT;
    uint32_t ino = 0;
    uint8_t etype = 0;
    if (axfs2_parent_lookup(v, op_rec.extent_root, base_old, &ino,
                            &etype) != 0)
        return -ENOENT;
    if (ino == (uint32_t)v->root_inode)
        return -EPERM;
    struct axfs2_inode in;
    if (axfs2_inode_load(v, ino, &in) != 0)
        return -ENOENT;
    int same_dir = (old_parent == new_parent);
    if (same_dir && axfs2_slen(base_old) == axfs2_slen(base_new) &&
        axfs2_mem_eq(base_old, base_new, axfs2_slen(base_old)))
        return 0;

    uint32_t dest_ino = 0;
    uint8_t detype = 0;
    int dest_exists = (axfs2_parent_lookup(v, np_rec.extent_root, base_new,
                                           &dest_ino, &detype) == 0);
    struct axfs2_inode dest_rec;
    int own_link = 0;
    if (dest_exists) {
        if (axfs2_inode_load(v, dest_ino, &dest_rec) != 0)
            return -EIO;
        if (dest_ino == ino) {
            own_link = 1;   /* rename onto another hard link */
        } else {
            int src_dir = (in.in_type == AXFS2_INODE_DIR);
            int dst_dir = (dest_rec.in_type == AXFS2_INODE_DIR);
            if (src_dir && !dst_dir)
                return -ENOTDIR;
            if (!src_dir && dst_dir)
                return -EISDIR;
            if (dst_dir) {
                long cnt = (dest_rec.extent_root == 0)
                               ? 0
                               : axfs2_dir_entry_count(v,
                                                       dest_rec.extent_root);
                if (cnt < 0)
                    return -EIO;
                if (cnt > 0)
                    return -ENOTEMPTY;
            }
        }
    }

    if (axfs2_transaction_begin(v) != 0)
        return -EIO;
    int64_t now = vfs_now_sec();
    if (own_link) {
        if (axfs2_dir_remove(v, op_rec.extent_root,
                             (const uint8_t *)base_old,
                             (uint16_t)axfs2_slen(base_old)) != 0 ||
            in.link_count <= 1) {
            axfs2_tx_abort(st);
            return -EIO;
        }
        in.link_count--;
        in.ctime = (uint64_t)now;
        if (axfs2_inode_put(v, ino, &in) != 0) {
            axfs2_tx_abort(st);
            return -EIO;
        }
    } else {
        if (dest_exists) {
            if (axfs2_dir_remove(v, np_rec.extent_root,
                                 (const uint8_t *)base_new,
                                 (uint16_t)axfs2_slen(base_new)) != 0) {
                axfs2_tx_abort(st);
                return -EIO;
            }
            if (dest_rec.link_count > 1) {
                dest_rec.link_count--;
                dest_rec.ctime = (uint64_t)now;
                if (axfs2_inode_put(v, dest_ino, &dest_rec) != 0) {
                    axfs2_tx_abort(st);
                    return -EIO;
                }
            } else if (axfs2_free_inode_blocks(v, &dest_rec) != 0 ||
                       axfs2_volume_free_inode(v, dest_ino) != 0) {
                axfs2_tx_abort(st);
                return -EIO;
            }
        }
        if (axfs2_dir_remove(v, op_rec.extent_root,
                             (const uint8_t *)base_old,
                             (uint16_t)axfs2_slen(base_old)) != 0 ||
            axfs2_dir_insert(v, np_rec.extent_root,
                             (const uint8_t *)base_new,
                             (uint16_t)axfs2_slen(base_new), ino,
                             (uint8_t)in.in_type) != 0) {
            axfs2_tx_abort(st);
            return -EIO;
        }
        in.ctime = (uint64_t)now;
        if (axfs2_inode_put(v, ino, &in) != 0) {
            axfs2_tx_abort(st);
            return -EIO;
        }
    }
    axfs2_touch_parent(&op_rec, now);
    if (axfs2_inode_put(v, old_parent, &op_rec) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    if (!same_dir) {
        axfs2_touch_parent(&np_rec, now);
        if (axfs2_inode_put(v, new_parent, &np_rec) != 0) {
            axfs2_tx_abort(st);
            return -EIO;
        }
    }
    uint32_t touched[4];
    int nt = 0;
    touched[nt++] = ino;
    touched[nt++] = old_parent;
    if (!same_dir)
        touched[nt++] = new_parent;
    if (dest_exists && !own_link)
        touched[nt++] = dest_ino;
    return axfs2_tx_commit(st, touched, nt);
}

/* fops.link: hard link (directories excluded). */
static int axfs2_link_op(struct vfs_super *sb, const char *rel_old,
                         const char *rel_new)
{
    struct axfs2_state *st = (struct axfs2_state *)sb->priv;
    struct axfs2_volume *v = &st->vol;
    uint32_t old_parent = 0, new_parent = 0;
    char base_old[MAX_NAME + 1], base_new[MAX_NAME + 1];
    int r = axfs2_resolve_parent(st, rel_old, &old_parent, base_old,
                                 sizeof(base_old));
    if (r != 0)
        return r;
    r = axfs2_resolve_parent(st, rel_new, &new_parent, base_new,
                             sizeof(base_new));
    if (r != 0)
        return r;
    struct axfs2_inode op_rec, np_rec;
    if (axfs2_inode_load(v, old_parent, &op_rec) != 0 ||
        axfs2_inode_load(v, new_parent, &np_rec) != 0 ||
        op_rec.extent_root == 0 || np_rec.extent_root == 0)
        return -ENOENT;
    uint32_t ino = 0;
    uint8_t etype = 0;
    if (axfs2_parent_lookup(v, op_rec.extent_root, base_old, &ino,
                            &etype) != 0)
        return -ENOENT;
    struct axfs2_inode in;
    if (axfs2_inode_load(v, ino, &in) != 0)
        return -ENOENT;
    if (in.in_type == AXFS2_INODE_DIR)
        return -EPERM;
    uint32_t existing = 0;
    uint8_t detype = 0;
    if (axfs2_parent_lookup(v, np_rec.extent_root, base_new, &existing,
                            &detype) == 0)
        return -EEXIST;

    if (axfs2_transaction_begin(v) != 0)
        return -EIO;
    int64_t now = vfs_now_sec();
    if (axfs2_dir_insert(v, np_rec.extent_root, (const uint8_t *)base_new,
                         (uint16_t)axfs2_slen(base_new), ino,
                         (uint8_t)in.in_type) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    in.link_count++;
    in.ctime = (uint64_t)now;
    if (axfs2_inode_put(v, ino, &in) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    axfs2_touch_parent(&np_rec, now);
    if (axfs2_inode_put(v, new_parent, &np_rec) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    uint32_t touched[2] = { ino, new_parent };
    return axfs2_tx_commit(st, touched, 2);
}

/* fops.symlink: target stored as the link inode's file data. */
static int axfs2_symlink_op(struct vfs_super *sb, const char *relpath,
                            const char *target)
{
    struct axfs2_state *st = (struct axfs2_state *)sb->priv;
    struct axfs2_volume *v = &st->vol;
    size_t tlen = axfs2_slen(target);
    if (tlen == 0 || tlen > MAX_NAME)
        return -EINVAL;
    uint32_t parent_ino = 0;
    char base[MAX_NAME + 1];
    int r = axfs2_resolve_parent(st, relpath, &parent_ino, base,
                                 sizeof(base));
    if (r != 0)
        return r;
    struct axfs2_inode prec;
    if (axfs2_inode_load(v, parent_ino, &prec) != 0 ||
        prec.in_type != AXFS2_INODE_DIR || prec.extent_root == 0)
        return -ENOTDIR;
    uint32_t existing = 0;
    uint8_t etype = 0;
    if (axfs2_parent_lookup(v, prec.extent_root, base, &existing,
                            &etype) == 0)
        return -EEXIST;

    if (axfs2_transaction_begin(v) != 0)
        return -EIO;
    uint32_t ino = 0;
    if (axfs2_volume_alloc_inode(v, AXFS2_INODE_SYMLINK, &ino) != 0) {
        axfs2_tx_abort(st);
        return -ENOSPC;
    }
    struct axfs2_inode in;
    if (axfs2_inode_load(v, ino, &in) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    int64_t now = vfs_now_sec();
    uint32_t uid, gid;
    axfs2_current_owner(&uid, &gid);
    in.mode = 0777;
    in.uid = uid;
    in.gid = gid;
    in.link_count = 1;
    in.size = (uint64_t)tlen;
    axfs2_stamp(&in, now);
    if (axfs2_extent_tree_init(v, &in.extent_root) != 0 ||
        axfs2_dir_insert(v, prec.extent_root, (const uint8_t *)base,
                         (uint16_t)axfs2_slen(base), ino,
                         (uint8_t)AXFS2_INODE_SYMLINK) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    /* Target bytes as file data (direct writes, extent staged). */
    uint8_t *blk = kmalloc(AXFS2_BLOCK_SIZE);
    if (!blk) {
        axfs2_tx_abort(st);
        return -ENOMEM;
    }
    size_t off = 0;
    uint64_t L = 0;
    int bad = 0;
    while (off < tlen && !bad) {
        size_t chunk = AXFS2_BLOCK_SIZE;
        if (chunk > tlen - off)
            chunk = tlen - off;
        __builtin_memset(blk, 0, AXFS2_BLOCK_SIZE);
        __builtin_memcpy(blk, target + off, chunk);
        uint64_t phys = 0;
        if (axfs2_volume_alloc_block(v, &phys) != 0 ||
            axfs2_extent_tree_insert(v, in.extent_root, L, phys, 1) != 0 ||
            axfs2_blk_write(v->ops, v->ctx, phys, blk,
                            AXFS2_BLOCK_SIZE) != 0)
            bad = 1;
        off += chunk;
        L++;
    }
    kfree(blk);
    if (bad || axfs2_inode_put(v, ino, &in) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    axfs2_touch_parent(&prec, now);
    if (axfs2_inode_put(v, parent_ino, &prec) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    uint32_t touched[2] = { ino, parent_ino };
    return axfs2_tx_commit(st, touched, 2);
}

/* fops.utime: persist atime/mtime (values already concrete). */
static int axfs2_utime_op(struct vfs_super *sb, struct vnode *node,
                          int64_t atime, int64_t mtime)
{
    struct axfs2_state *st = (struct axfs2_state *)sb->priv;
    struct axfs2_volume *v = &st->vol;
    if (!node)
        return -EINVAL;
    uint32_t ino = (uint32_t)(uintptr_t)node->priv;
    struct axfs2_inode in;
    if (axfs2_inode_load(v, ino, &in) != 0 || in.generation != node->v_gen)
        return -ENOENT;
    if (axfs2_transaction_begin(v) != 0)
        return -EIO;
    in.atime = (uint64_t)atime;
    in.mtime = (uint64_t)mtime;
    in.ctime = (uint64_t)vfs_now_sec();
    if (axfs2_inode_put(v, ino, &in) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    uint32_t touched[1] = { ino };
    return axfs2_tx_commit(st, touched, 1);
}

/* fops.setattr: mode/uid/gid, -1 leaves a field unchanged. */
static int axfs2_setattr_op(struct vfs_super *sb, struct vnode *node,
                            int mode, int uid, int gid)
{
    struct axfs2_state *st = (struct axfs2_state *)sb->priv;
    struct axfs2_volume *v = &st->vol;
    if (!node)
        return -EINVAL;
    uint32_t ino = (uint32_t)(uintptr_t)node->priv;
    struct axfs2_inode in;
    if (axfs2_inode_load(v, ino, &in) != 0 || in.generation != node->v_gen)
        return -ENOENT;
    if (axfs2_transaction_begin(v) != 0)
        return -EIO;
    if (mode >= 0)
        in.mode = (uint16_t)(mode & 07777);
    if (uid >= 0)
        in.uid = (uint32_t)uid;
    if (gid >= 0)
        in.gid = (uint32_t)gid;
    in.ctime = (uint64_t)vfs_now_sec();
    if (axfs2_inode_put(v, ino, &in) != 0) {
        axfs2_tx_abort(st);
        return -EIO;
    }
    uint32_t touched[1] = { ino };
    return axfs2_tx_commit(st, touched, 1);
}

static void axfs2_inode_free(struct vnode *n)
{
    if (!n)
        return;
    if (n->sb && n == n->sb->root)
        return;   /* keep the cached root inode */
    if (n->data)
        kfree(n->data);   /* symlink target buffer */
    kfree(n);
}

static struct vfs_fops g_axfs2_ops = {
    .lookup = axfs2_lookup,
    .read = axfs2_read,
    .list = axfs2_list,
    .create = axfs2_create,
    .remove = axfs2_remove,
    .write = axfs2_write,
    .rename = axfs2_rename_op,
    .link = axfs2_link_op,
    .symlink = axfs2_symlink_op,
    .truncate = axfs2_truncate_op,
    .utime = axfs2_utime_op,
    .setattr = axfs2_setattr_op,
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
        {
            printk("axfs2: partition %d not found (%d partitions)\n", part, np);
            return -1;
        }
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
    /* Retry the whole open: volume_open already retries the superblock
       read and falls back to the backup; a further failure here points
       at a device that is still not ready or a genuinely bad volume. */
    int open_rc = -1;
    for (int attempt = 0; attempt < 3 && open_rc != 0; attempt++)
    {
        __builtin_memset(&st->vol, 0, sizeof(st->vol));
        st->io.bd = bd;
        st->io.part_start = start;
        open_rc = axfs2_volume_open(&st->vol, &vops, &st->io);
    }
    if (open_rc != 0)
    {
        /* Stage diagnosis: is the primary superblock itself readable
           and valid right now? (Separates device flakiness from a
           genuinely corrupt volume in future bug reports.) */
        uint8_t *blk = (uint8_t *)kmalloc(AXFS2_BLOCK_SIZE);
        int rd = -2, ck = -2;
        if (blk)
        {
            rd = axfs2_io_read(&st->io, 0, blk, AXFS2_BLOCK_SIZE);
            if (rd == 0)
            {
                struct axfs2_superblock probe = {0};
                ck = axfs2_superblock_check(blk, &probe);
            }
            kfree(blk);
        }
        printk("axfs2: volume_open failed (sb_read=%d sb_check=%d)\n", rd, ck);
        kfree(st);
        return -1;
    }
    /* The superblock's claimed size must fit the device (8 sectors
       per 4 KiB block); otherwise metadata/data block numbers would
       address sectors past the end of the partition. */
    if (bd->total_sectors &&
        st->vol.total_blocks > bd->total_sectors / 8)
    {
        printk("axfs2: volume blocks %lu exceed device sectors %lu\n",
               (unsigned long)st->vol.total_blocks,
               (unsigned long)bd->total_sectors);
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
    if (sb)
    {
        sb->sb_bsize = AXFS2_BLOCK_SIZE;
        sb->sb_blocks = st->vol.total_blocks;
        sb->sb_bfree = axfs2_count_free_blocks(&st->vol);
        st->sb = sb;
    }
    if (!sb)
    {
        kfree(st);
        return -1;
    }
    uint32_t root_ino = (uint32_t)st->vol.root_inode;
    struct vnode *root = axfs2_vnode_new(sb, &st->vol, root_ino, "/");
    if (!root)
    {
        vfs_unregister_super(sb);
        kfree(st);
        return -1;
    }
    sb->root = root;
    printk("axfs2: mounted '%s' root=%lu blocks=%lu\n", mp,
           (unsigned long)root_ino, (unsigned long)st->vol.total_blocks);
    return 0;
}
