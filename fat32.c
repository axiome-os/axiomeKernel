#include "fat32.h"
#include "vfs.h"
#include "ide.h"
#include "xhci.h"
#include "io.h"
#include "slab.h"
#include "printk.h"
#include "string.h"
#include <stddef.h>

/* ---- FAT32 on-disk state (parsed BPB) ---- */
struct fat32_state {
    struct block_dev *bd;
    uint32_t part_start;      /* LBA of partition start */
    uint32_t byts_per_sec;
    uint32_t sec_per_clus;
    uint32_t rsvd_sec_cnt;
    uint32_t num_fats;
    uint32_t fatsz32;
    uint32_t root_clus;
    uint32_t fat_lba;         /* first FAT sector (relative to partition) */
    uint32_t data_start;      /* first data sector (relative to partition) */
    uint32_t total_sectors;   /* BPB total sectors (32-bit field) */
    uint32_t data_clusters;   /* number of clusters in the data region */
    struct vnode *root;       /* cached root inode */
    /* Mount-time ownership/mode defaults (POSIX compatibility shim). */
    uint32_t mount_uid;
    uint32_t mount_gid;
    uint32_t mount_umask;
    /* Read-chain resume cursor: (node, cluster index) -> cluster no.
       Sequential readers (cat) would otherwise re-walk the FAT chain
       from cluster 0 on every read call, O(n^2) on large files.
       Invalidated by fat32_write on the same node. All fat32 ops run
       under the VFS mutex, so no extra locking is needed. */
    struct vnode *rd_node;
    uint64_t rd_index;
    uint32_t rd_cluster;
};

/* ---- tiny helpers ---- */
static int f_stricmp(const char *a, const char *b)
{
    while (*a && *b)
    {
        char ca = *a, cb = *b;
        if (ca >= 'A' && ca <= 'Z') ca |= 0x20;
        if (cb >= 'A' && cb <= 'Z') cb |= 0x20;
        if (ca != cb) return (int)ca - (int)cb;
        a++; b++;
    }
    return (int)(unsigned char)*a - (int)(unsigned char)*b;
}

/* Read `count` sectors at partition-relative LBA. Bounds-checked
   against the volume size: LBAs are computed in u64 from on-disk
   cluster numbers and cast to u32 at call sites used to wrap sectors
   onto the BPB/FAT. Reject anything outside the partition. */
static int fat_read_sectors(struct fat32_state *st, uint64_t lba, uint32_t count, void *buf)
{
    if (st->total_sectors &&
        (lba > st->total_sectors || count > st->total_sectors - lba))
        return -1;
    return blk_read(st->bd, (uint64_t)st->part_start + lba, count, buf);
}

static int fat_cluster_ok(struct fat32_state *st, uint32_t clus)
{
    return clus >= 2 && clus < st->data_clusters + 2;
}

/* Get the FAT entry for a cluster (next cluster or end marker). */
static uint32_t fat_next(struct fat32_state *st, uint32_t cluster)
{
    if (!fat_cluster_ok(st, cluster))
        return 0x0FFFFFFF;
    uint64_t fat_offset = (uint64_t)cluster * 4;
    uint32_t fat_sec = st->fat_lba + (uint32_t)(fat_offset / st->byts_per_sec);
    uint32_t off = (uint32_t)(fat_offset % st->byts_per_sec);
    uint8_t sec[512];
    if (fat_read_sectors(st, fat_sec, 1, sec) != 0)
        return 0x0FFFFFF7;
    uint32_t val;
    __builtin_memcpy(&val, sec + off, 4);
    return val & 0x0FFFFFFF;
}

/* Build the 8.3 short name from the 11-byte directory field. */
static void fat_short_name(const uint8_t *de, char *out)
{
    int j = 0;
    uint8_t c0 = de[0];
    if (c0 == 0x05) c0 = 0xE5; /* Kanji leading byte */
    int i = 0;
    for (; i < 8; i++) { uint8_t c = de[i]; if (c == ' ') break; out[j++] = (char)c; }
    if (de[8] != ' ')
    {
        out[j++] = '.';
        for (i = 0; i < 3; i++) { uint8_t c = de[8 + i]; if (c == ' ') break; out[j++] = (char)c; }
    }
    out[j] = 0;
}

/* Parse LFN entry (attr 0x0F) into the accumulating long-name buffer.
   Stops at a UTF-16 NUL or 0xFFFF padding so trailing garbage is excluded. */
static void fat_lfn_accumulate(const uint8_t *de, char *lfn, int *lfn_len)
{
    const uint16_t *a = (const uint16_t *)(de + 1);  /* 5 chars */
    const uint16_t *b = (const uint16_t *)(de + 14); /* 6 chars */
    const uint16_t *c = (const uint16_t *)(de + 28); /* 2 chars */
    for (int k = 0; k < 5 && *lfn_len < 255; k++)
    {
        uint16_t ch = a[k];
        if (ch == 0 || ch == 0xFFFF) return;
        lfn[(*lfn_len)++] = (char)(ch & 0xFF);
    }
    for (int k = 0; k < 6 && *lfn_len < 255; k++)
    {
        uint16_t ch = b[k];
        if (ch == 0 || ch == 0xFFFF) return;
        lfn[(*lfn_len)++] = (char)(ch & 0xFF);
    }
    for (int k = 0; k < 2 && *lfn_len < 255; k++)
    {
        uint16_t ch = c[k];
        if (ch == 0 || ch == 0xFFFF) return;
        lfn[(*lfn_len)++] = (char)(ch & 0xFF);
    }
}

struct fat_dirent {
    char name[MAX_NAME + 1];
    int is_dir;
    uint32_t first_cluster;
    uint32_t size;
    uint32_t dir_cluster;    /* chain containing this dirent */
    uint32_t dirent_index;   /* 32-byte slot index within that chain */
};

/* Per-vnode FAT state (vnode->priv). Replaces the raw first-cluster
   encoding so writes can locate and update the on-disk dirent. */
struct fat_inode {
    uint32_t first_cluster;
    uint32_t dir_cluster;    /* 0 for the volume root itself */
    uint32_t dirent_index;
};

/* Find a named entry inside the directory beginning at `dir_first`.
   Returns 1 on match (fills `out`), 0 if not found, -1 on I/O error. */
static int fat_find_in_dir(struct fat32_state *st, uint32_t dir_first,
                           const char *name, struct fat_dirent *out)
{
    uint32_t clus = dir_first;
    uint8_t sec[512];
    char lfn[256];
    int lfn_len = 0;
    uint32_t slot = 0;
    uint32_t hops = 0;

    while (fat_cluster_ok(st, clus) && hops++ <= st->data_clusters)
    {
        uint64_t lba = (uint64_t)st->data_start + (uint64_t)(clus - 2) * st->sec_per_clus;
        for (uint32_t s = 0; s < st->sec_per_clus; s++)
        {
            if (fat_read_sectors(st, (lba + s), 1, sec) != 0)
                return -1;
            for (int e = 0; e < 16; e++, slot++)
            {
                uint8_t *de = sec + e * 32;
                uint8_t attr = de[11];
                if (de[0] == 0x00)
                    return 0;                 /* end of directory */
                if (de[0] == 0xE5) { lfn_len = 0; continue; } /* deleted */
                if (attr == 0x0F) { fat_lfn_accumulate(de, lfn, &lfn_len); continue; }
                if (de[0] == '.') { lfn_len = 0; continue; }   /* . and .. */
                if (attr & 0x08) { lfn_len = 0; continue; }    /* volume label */

                char sname[13];
                fat_short_name(de, sname);
                const char *disp = sname;
                if (lfn_len > 0) { lfn[lfn_len] = 0; disp = lfn; }

                if (f_stricmp(disp, name) == 0)
                {
                    out->dir_cluster = dir_first;
                    out->dirent_index = slot;
                    out->is_dir = (attr & 0x10) != 0;
                    __builtin_memcpy(&out->size, de + 28, 4);
                    uint16_t lo, hi;
                    __builtin_memcpy(&lo, de + 26, 2);
                    __builtin_memcpy(&hi, de + 20, 2);
                    out->first_cluster = ((uint32_t)hi << 16) | lo;
                    int n = 0;
                    while (n <= MAX_NAME && disp[n]) { out->name[n] = disp[n]; n++; }
                    out->name[n > MAX_NAME ? MAX_NAME : n] = 0;
                    return 1;
                }
                lfn_len = 0;
            }
        }
        clus = fat_next(st, clus);
    }
    return 0;
}

/* Read `len` bytes starting at byte offset `off` from a cluster chain. */
static size_t fat_read_chain(struct fat32_state *st, struct vnode *n,
                             uint32_t first, size_t off, void *buf,
                             size_t len)
{
    uint32_t clus = first;
    size_t clus_bytes = (size_t)st->sec_per_clus * st->byts_per_sec;
    uint64_t skip = off / clus_bytes;
    uint64_t idx = 0;
    if (st->rd_node == n && st->rd_index <= skip && st->rd_cluster >= 2)
    {
        clus = st->rd_cluster;
        idx = st->rd_index;
    }
    if (skip > st->data_clusters)
        return 0;
    for (; idx < skip; idx++)
    {
        clus = fat_next(st, clus);
        if (!fat_cluster_ok(st, clus)) return 0;
    }
    size_t done = 0;
    size_t in_off = off % clus_bytes;
    uint8_t *p = (uint8_t *)buf;

    while (done < len && fat_cluster_ok(st, clus))
    {
        st->rd_node = n;
        st->rd_index = idx;
        st->rd_cluster = clus;
        uint64_t lba = (uint64_t)st->data_start + (uint64_t)(clus - 2) * st->sec_per_clus;
        size_t avail = clus_bytes - in_off;
        size_t chunk = len - done;
        if (chunk > avail) chunk = avail;
        if (in_off == 0 && chunk == clus_bytes)
        {
            /* Whole-cluster fast path: read straight into the caller
               buffer, no bounce allocation. */
            if (fat_read_sectors(st, lba, st->sec_per_clus,
                                 p + done) != 0)
                return done;
        }
        else
        {
            uint8_t *tmp = kmalloc(clus_bytes);
            if (!tmp) return done;
            if (fat_read_sectors(st, lba, st->sec_per_clus, tmp) != 0)
            {
                kfree(tmp);
                return done;
            }
            __builtin_memcpy(p + done, tmp + in_off, chunk);
            kfree(tmp);
        }
        done += chunk;
        in_off = 0;
        if (done >= len) break;
        clus = fat_next(st, clus);
        idx++;
    }
    return done;
}

/* ---- VFS operations ---- */
static struct vnode *fat_make_vnode(struct vfs_super *sb, const struct fat_dirent *fe)
{
    struct vnode *n = kmalloc(sizeof(struct vnode));
    if (!n) return 0;
    memset(n, 0, sizeof(*n));
    n->sb = sb;
    int n2 = 0;
    while (n2 <= MAX_NAME && fe->name[n2]) { n->name[n2] = fe->name[n2]; n2++; }
    n->name[n2 > MAX_NAME ? MAX_NAME : n2] = 0;
    n->type = fe->is_dir ? VFS_DIR : VFS_FILE;
    n->size = fe->size;
    struct fat_inode *ino = kmalloc(sizeof(*ino));
    if (!ino) { kfree(n); return 0; }
    ino->first_cluster = fe->first_cluster;
    ino->dir_cluster = fe->dir_cluster;
    ino->dirent_index = fe->dirent_index;
    n->priv = ino;
    /* FAT32 has no native POSIX ownership; inherit the mount defaults and
       derive the mode from the umask (dirs get execute, files do not). */
    struct fat32_state *st = sb->priv;
    n->v_uid = st ? st->mount_uid : 0;
    n->v_gid = st ? st->mount_gid : 0;
    uint32_t umask = st ? st->mount_umask : 022;
    n->v_mode = (fe->is_dir ? (0777 & ~umask) : (0666 & ~umask));
    return n;
}

static struct vnode *fat32_lookup(struct vfs_super *sb, struct vnode *dir,
                                  const char *relpath)
{
    struct fat32_state *st = sb->priv;
    struct fat_inode *dino = (struct fat_inode *)dir->priv;
    uint32_t cur = dino ? dino->first_cluster : 0;
    const char *p = relpath;
    if (p[0] == '/') p++;
    char comp[MAX_NAME + 1];

    while (*p)
    {
        while (*p == '/') p++;
        if (!*p) break;
        const char *seg = p;
        while (*p && *p != '/') p++;
        size_t sl = (size_t)(p - seg);
        if (sl > MAX_NAME) sl = MAX_NAME;
        for (size_t i = 0; i < sl; i++) comp[i] = seg[i];
        comp[sl] = 0;

        struct fat_dirent fe;
        int r = fat_find_in_dir(st, cur, comp, &fe);
        if (r != 1) return 0;

        if (*p == 0)
            return fat_make_vnode(sb, &fe);
        cur = fe.first_cluster;
    }
    /* Trailing slash or empty tail: return the directory itself. */
    struct fat_dirent fe;
    if (fat_find_in_dir(st, cur, ".", &fe) == 1)
        return fat_make_vnode(sb, &fe);
    return 0;
}

static size_t fat32_read(struct vfs_super *sb, struct vnode *n, size_t off,
                         void *buf, size_t len)
{
    struct fat32_state *st = sb->priv;
    struct fat_inode *ino = (struct fat_inode *)n->priv;
    uint32_t first = ino ? ino->first_cluster : 0;
    if (first < 2) return 0;
    if (off >= n->size) return 0;
    size_t avail = n->size - off;
    if (len > avail) len = avail;
    return fat_read_chain(st, n, first, off, buf, len);
}

static int fat32_list(struct vfs_super *sb, struct vnode *dir,
                      struct vfs_dirent *ents, int max)
{
    struct fat32_state *st = sb->priv;
    struct fat_inode *dino = (struct fat_inode *)dir->priv;
    uint32_t cur = dino ? dino->first_cluster : 0;
    int count = 0;
    if (count < max) { ents[count].type = DT_DIR; for (int k=0;k<=MAX_NAME;k++) ents[count].name[k] = (k==0?'.':'\0'); }
    count++;
    if (count < max) { ents[count].type = DT_DIR; ents[count].name[0]='.'; ents[count].name[1]='.'; ents[count].name[2]=0; }
    count++;

    uint32_t clus = cur;
    uint8_t sec[512];
    char lfn[256];
    int lfn_len = 0;
    uint32_t hops = 0;

    while (fat_cluster_ok(st, clus) && hops++ <= st->data_clusters)
    {
        uint64_t lba = (uint64_t)st->data_start + (uint64_t)(clus - 2) * st->sec_per_clus;
        for (uint32_t s = 0; s < st->sec_per_clus; s++)
        {
            if (fat_read_sectors(st, (lba + s), 1, sec) != 0)
                return count;
            for (int e = 0; e < 16; e++)
            {
                uint8_t *de = sec + e * 32;
                uint8_t attr = de[11];
                if (de[0] == 0x00) return count;
                if (de[0] == 0xE5) { lfn_len = 0; continue; }
                if (attr == 0x0F) { fat_lfn_accumulate(de, lfn, &lfn_len); continue; }
                if (de[0] == '.') { lfn_len = 0; continue; }
                if (attr & 0x08) { lfn_len = 0; continue; }

                char sname[13];
                fat_short_name(de, sname);
                const char *disp = sname;
                if (lfn_len > 0) { lfn[lfn_len] = 0; disp = lfn; }
                if (count < max)
                {
                    ents[count].type = (attr & 0x10) ? DT_DIR : DT_FILE;
                    int n = 0;
                    while (n <= MAX_NAME && disp[n]) { ents[count].name[n] = disp[n]; n++; }
                    ents[count].name[n > MAX_NAME ? MAX_NAME : n] = 0;
                }
                count++;
                lfn_len = 0;
            }
        }
        clus = fat_next(st, clus);
    }
    return count;
}

/* ---- write support ---- */
static int fat_write_sectors(struct fat32_state *st, uint64_t lba, uint32_t count, const void *buf)
{
    if (st->total_sectors &&
        (lba > st->total_sectors || count > st->total_sectors - lba))
        return -1;
    return blk_write(st->bd, (uint64_t)st->part_start + lba, count, buf);
}

static int fat_set_entry(struct fat32_state *st, uint32_t cluster, uint32_t value)
{
    uint64_t fat_offset = (uint64_t)cluster * 4;
    uint32_t fat_sec = st->fat_lba + (uint32_t)(fat_offset / st->byts_per_sec);
    uint32_t off = (uint32_t)(fat_offset % st->byts_per_sec);
    uint32_t saved_old = 0;
    int have_old = 0;
    for (uint32_t copy = 0; copy < st->num_fats; copy++)
    {
        uint8_t sec[512];
        uint32_t lba = fat_sec + copy * st->fatsz32;
        if (fat_read_sectors(st, lba, 1, sec) != 0)
            goto rollback;
        uint32_t old;
        __builtin_memcpy(&old, sec + off, 4);
        if (!have_old)
        {
            saved_old = old;
            have_old = 1;
        }
        uint32_t nv = (old & 0xF0000000u) | (value & 0x0FFFFFFFu);
        __builtin_memcpy(sec + off, &nv, 4);
        if (fat_write_sectors(st, lba, 1, sec) != 0)
            goto rollback;
    }
    return 0;

rollback:
    /* Restore the previous entry in every copy already written so a
       mid-sequence failure cannot leave FAT copies diverged. */
    if (have_old)
    {
        for (uint32_t copy = 0; copy < st->num_fats; copy++)
        {
            uint8_t sec[512];
            uint32_t lba = fat_sec + copy * st->fatsz32;
            if (fat_read_sectors(st, lba, 1, sec) != 0)
                continue;
            __builtin_memcpy(sec + off, &saved_old, 4);
            fat_write_sectors(st, lba, 1, sec);
        }
    }
    return -1;
}

/* Allocate one cluster: scan FAT1 for a free entry, mark it EOC in every
   FAT copy, zero its data sectors. Returns 0 on exhaustion/error. */
static uint32_t fat_alloc_cluster(struct fat32_state *st)
{
    uint32_t per_sec = st->byts_per_sec / 4;
    uint32_t fat_secs = (uint32_t)(((uint64_t)(st->data_clusters + 2) * 4 + st->byts_per_sec - 1) / st->byts_per_sec);
    uint8_t sec[512];
    for (uint32_t s = 0; s < fat_secs; s++)
    {
        if (fat_read_sectors(st, st->fat_lba + s, 1, sec) != 0)
            return 0;
        for (uint32_t i = 0; i < per_sec; i++)
        {
            uint32_t cluster = s * per_sec + i;
            if (cluster < 2 || cluster >= st->data_clusters + 2)
                continue;
            uint32_t val;
            __builtin_memcpy(&val, sec + i * 4, 4);
            if ((val & 0x0FFFFFFFu) != 0)
                continue;
            /* Zero BEFORE marking in the FAT: a zero-write failure used
               to leak the freshly-marked cluster (allocated but
               unreachable). Zeroing a still-free cluster is harmless. */
            uint8_t zero[512];
            memset(zero, 0, sizeof(zero));
            uint64_t lba = (uint64_t)st->data_start + (uint64_t)(cluster - 2) * st->sec_per_clus;
            for (uint32_t k = 0; k < st->sec_per_clus; k++)
                if (fat_write_sectors(st, (lba + k), 1, zero) != 0)
                    return 0;
            if (fat_set_entry(st, cluster, 0x0FFFFFF8u) != 0)
                return 0;
            return cluster;
        }
    }
    return 0;
}

/* Cluster at logical index `idx` in ino's chain, extending the chain by
   allocation when `extend` and idx is past the current end. */
static uint32_t fat_chain_at(struct fat32_state *st, struct fat_inode *ino,
                             uint64_t idx, int extend)
{
    if (idx > st->data_clusters)
        return 0;
    uint32_t clus = ino->first_cluster;
    if (clus < 2)
    {
        if (!extend || idx != 0)
            return 0;
        clus = fat_alloc_cluster(st);
        if (!clus)
            return 0;
        ino->first_cluster = clus;
        return clus;
    }
    for (uint64_t i = 0; i < idx; i++)
    {
        uint32_t nxt = fat_next(st, clus);
        if (nxt >= 0x0FFFFFF8)
        {
            if (!extend)
                return 0;
            uint32_t nc = fat_alloc_cluster(st);
            if (!nc)
                return 0;
            if (fat_set_entry(st, clus, nc) != 0)
            {
                fat_set_entry(st, nc, 0);   /* hand the cluster back */
                return 0;
            }
            clus = nc;
        }
        else
            clus = nxt;
        if (clus < 2 || clus >= 0x0FFFFFF8)
            return 0;
    }
    return clus;
}

/* Persist size + first-cluster into the on-disk dirent. */
static int fat_update_dirent(struct fat32_state *st, struct fat_inode *ino, uint32_t size)
{
    if (!ino->dir_cluster)
        return 0;   /* volume root has no dirent */
    uint32_t clus = ino->dir_cluster;
    uint8_t sec[512];
    uint32_t slot = 0;
    uint32_t guard = 0;
    while (clus >= 2 && clus < 0x0FFFFFF8 && guard++ <= st->data_clusters)
    {
        uint64_t lba = (uint64_t)st->data_start + (uint64_t)(clus - 2) * st->sec_per_clus;
        for (uint32_t s = 0; s < st->sec_per_clus; s++)
        {
            if (fat_read_sectors(st, (lba + s), 1, sec) != 0)
                return -1;
            for (int e = 0; e < 16; e++, slot++)
            {
                if (slot != ino->dirent_index)
                    continue;
                uint8_t *de = sec + e * 32;
                de[28] = (uint8_t)(size & 0xFF);
                de[29] = (uint8_t)((size >> 8) & 0xFF);
                de[30] = (uint8_t)((size >> 16) & 0xFF);
                de[31] = (uint8_t)((size >> 24) & 0xFF);
                de[26] = (uint8_t)(ino->first_cluster & 0xFF);
                de[27] = (uint8_t)((ino->first_cluster >> 8) & 0xFF);
                de[20] = (uint8_t)((ino->first_cluster >> 16) & 0xFF);
                de[21] = (uint8_t)((ino->first_cluster >> 24) & 0xFF);
                return fat_write_sectors(st, (lba + s), 1, sec);
            }
        }
        clus = fat_next(st, clus);
    }
    return -1;
}

/* Write `len` bytes at absolute file position `pos` (src NULL = zero-fill),
   extending the chain as needed. Sector-at-a-time read-modify-write. */
static size_t fat_write_at(struct fat32_state *st, struct fat_inode *ino,
                           size_t pos, const uint8_t *src, size_t len)
{
    size_t clus_bytes = (size_t)st->sec_per_clus * st->byts_per_sec;
    size_t done = 0;
    while (done < len)
    {
        uint32_t clus = fat_chain_at(st, ino, pos / clus_bytes, 1);
        if (!clus)
            break;
        uint32_t in_off = (uint32_t)(pos % clus_bytes);
        uint32_t sec_idx = in_off / st->byts_per_sec;
        uint32_t sec_off = in_off % st->byts_per_sec;
        uint64_t lba = (uint64_t)st->data_start + (uint64_t)(clus - 2) * st->sec_per_clus + sec_idx;
        size_t chunk = st->byts_per_sec - sec_off;
        if (chunk > len - done)
            chunk = len - done;
        if (src && sec_off == 0 && chunk == st->byts_per_sec)
        {
            if (fat_write_sectors(st, lba, 1, src + done) != 0)
                break;
        }
        else
        {
            uint8_t sec[512];
            if (fat_read_sectors(st, lba, 1, sec) != 0)
                break;
            if (src)
                __builtin_memcpy(sec + sec_off, src + done, chunk);
            else
                memset(sec + sec_off, 0, chunk);
            if (fat_write_sectors(st, lba, 1, sec) != 0)
                break;
        }
        done += chunk;
        pos += chunk;
    }
    return done;
}

static size_t fat32_write(struct vfs_super *sb, struct vnode *n, size_t off,
                          const void *buf, size_t len)
{
    struct fat32_state *st = sb->priv;
    struct fat_inode *ino = (struct fat_inode *)n->priv;
    if (!ino || !buf)
        return 0;
    if (st->rd_node == n)
        st->rd_node = 0; /* writes may reallocate the chain */
    if (len == 0)
        return 0;
    if (off > n->size)
    {
        size_t gap = off - n->size;
        if (fat_write_at(st, ino, n->size, 0, gap) < gap)
            return 0;
        n->size = off;
    }
    size_t old_size = n->size;
    size_t w = fat_write_at(st, ino, off, (const uint8_t *)buf, len);
    if (w > 0 && off + w > n->size)
        n->size = off + w;
    if (off + w > 0 && fat_update_dirent(st, ino, (uint32_t)n->size) != 0)
    {
        /* Dirent (size) could not be persisted: the clusters hold data
           the directory doesn't know about. Report failure and roll
           the in-core size back instead of claiming success. */
        n->size = old_size;
        return 0;
    }
    return w;
}

/* Convert a plain file name to an 11-byte 8.3 field. -1 when not short. */
static int fat_to_83(const char *name, uint8_t out[11])
{
    memset(out, ' ', 11);
    const char *dot = 0;
    for (const char *p = name; *p; p++)
    {
        if (*p == '.')
        {
            if (dot) return -1;
            dot = p;
        }
        else if (*p <= ' ' || *p == '"' || *p == '+' || *p == ',' || *p == ';' ||
                 *p == '=' || *p == '[' || *p == ']' || *p == '/' || *p == '\\' ||
                 *p == ':' || *p == '<' || *p == '>' || *p == '|' || *p == '?')
            return -1;
    }
    size_t blen = dot ? (size_t)(dot - name) : strlen(name);
    size_t elen = dot ? strlen(dot + 1) : 0;
    if (blen == 0 || blen > 8 || elen > 3)
        return -1;
    for (size_t i = 0; i < blen; i++)
    {
        char c = name[i];
        out[i] = (uint8_t)(c >= 'a' && c <= 'z' ? c - 32 : c);
    }
    for (size_t i = 0; i < elen; i++)
    {
        char c = dot[1 + i];
        out[8 + i] = (uint8_t)(c >= 'a' && c <= 'z' ? c - 32 : c);
    }
    return 0;
}

static int fat32_create(struct vfs_super *sb, const char *relpath, int type)
{
    struct fat32_state *st = sb->priv;
    if (type != VFS_FILE)
        return -1;   /* files only (no mkdir on FAT32 yet) */

    /* Resolve parent directory cluster + final component. */
    char parent[256];
    char namebuf[MAX_NAME + 1];
    const char *slash = 0;
    for (const char *p = relpath; *p; p++)
        if (*p == '/')
            slash = p;
    const char *name = relpath;
    size_t plen = 0;
    if (slash)
    {
        plen = (size_t)(slash - relpath);
        if (plen >= sizeof(parent))
            return -1;
        for (size_t i = 0; i < plen; i++)
            parent[i] = relpath[i];
        parent[plen] = 0;
        name = slash + 1;
    }
    if (!*name || strlen(name) > MAX_NAME)
        return -1;
    for (size_t i = 0; name[i]; i++)
        namebuf[i] = name[i];
    namebuf[strlen(name)] = 0;

    uint32_t dir_first = st->root_clus;
    if (plen > 0)
    {
        char comp[MAX_NAME + 1];
        const char *p = parent;
        while (*p)
        {
            while (*p == '/') p++;
            if (!*p) break;
            const char *seg = p;
            while (*p && *p != '/') p++;
            size_t sl = (size_t)(p - seg);
            if (sl == 0 || sl > MAX_NAME)
                return -1;
            for (size_t i = 0; i < sl; i++) comp[i] = seg[i];
            comp[sl] = 0;
            struct fat_dirent fe;
            if (fat_find_in_dir(st, dir_first, comp, &fe) != 1 || !fe.is_dir)
                return -1;
            dir_first = fe.first_cluster;
        }
    }

    struct fat_dirent existing;
    if (fat_find_in_dir(st, dir_first, namebuf, &existing) == 1)
        return 0;   /* already exists: O_CREAT semantics for our callers */

    uint8_t rawname[11];
    if (fat_to_83(namebuf, rawname) != 0) {        return -1;
    }
    /* Find a free slot: prefer a deleted (0xE5) slot; otherwise the 0x00
       end-of-directory slot, provided a following slot exists in the chain
       to carry the new terminator. */
    uint8_t sec[512];
    uint32_t clus = dir_first;
    uint32_t guard = 0;
    int have_del = 0;
    uint64_t del_lba = 0;
    int del_slot = 0;
    while (clus >= 2 && clus < 0x0FFFFFF8 && guard++ <= st->data_clusters)
    {
        uint64_t base = (uint64_t)st->data_start + (uint64_t)(clus - 2) * st->sec_per_clus;
        for (uint32_t s = 0; s < st->sec_per_clus; s++)
        {
            if (fat_read_sectors(st, (base + s), 1, sec) != 0)
                return -1;
            for (int e = 0; e < 16; e++)
            {
                uint8_t *de = sec + e * 32;
                if (de[0] == 0xE5 && !have_del)
                {
                    have_del = 1;
                    del_lba = base + s;
                    del_slot = e;
                }
                else if (de[0] == 0x00)
                {
                    /* Use a deleted slot if we passed one; else this end
                       slot when a following slot exists (same sector, next
                       sector in this cluster, or a next cluster). */
                    int has_next = (e < 15) || (s + 1 < st->sec_per_clus) ||
                                   (fat_next(st, clus) >= 2 && fat_next(st, clus) < 0x0FFFFFF8);
                    uint64_t use_lba = have_del ? del_lba : (base + s);
                    int use_slot = have_del ? del_slot : e;
                    if (!have_del && !has_next)
                        return -1;
                    uint8_t wsec[512];
                    if (fat_read_sectors(st, use_lba, 1, wsec) != 0)
                        return -1;
                    uint8_t *wde = wsec + use_slot * 32;
                    memset(wde, 0, 32);
                    __builtin_memcpy(wde, rawname, 11);
                    wde[11] = 0x20;   /* archive */
                    if (fat_write_sectors(st, use_lba, 1, wsec) != 0)
                        return -1;
                    if (!have_del)
                    {
                        /* Keep a terminator in the following slot. */
                        if (use_slot < 15)
                        {
                            memset(wsec + (use_slot + 1) * 32, 0, 32);
                            if (fat_write_sectors(st, use_lba, 1, wsec) != 0)
                                return -1;
                        }
                        else
                        {
                            uint64_t nlba;
                            if (s + 1 < st->sec_per_clus)
                                nlba = base + s + 1;
                            else
                                nlba = (uint64_t)st->data_start +
                                       (uint64_t)(fat_next(st, clus) - 2) * st->sec_per_clus;
                            uint8_t nsec[512];
                            if (fat_read_sectors(st, nlba, 1, nsec) != 0)
                                return -1;
                            memset(nsec, 0, 32);
                            if (fat_write_sectors(st, nlba, 1, nsec) != 0)
                                return -1;
                        }
                    }
                    return 0;
                }
            }
        }
        clus = fat_next(st, clus);
    }    return -1;   /* no free slot (directory chain growth not supported) */
}

static void fat32_inode_free(struct vnode *n)
{
    if (!n) return;
    if (n->sb && n == n->sb->root)
        return; /* keep the cached root inode */
    kfree(n->priv);
    kfree(n);
}

static struct vfs_fops g_fat32_ops = {
    .lookup = fat32_lookup,
    .read   = fat32_read,
    .list   = fat32_list,
    .create = fat32_create,
    .remove = 0,
    .write  = fat32_write,
    .mmap   = 0,
    .inode_free = fat32_inode_free,
};

/* Parse a FAT32 BPB; returns 0 on success. avail_sectors is the
   partition size in sectors (0 = unknown: skip the fit check). */
static int fat32_parse_bpb(struct fat32_state *st, const uint8_t *bpb,
                           uint64_t avail_sectors)
{
    st->byts_per_sec = (uint32_t)bpb[11] | ((uint32_t)bpb[12] << 8);
    st->sec_per_clus = bpb[13];
    st->rsvd_sec_cnt = (uint32_t)bpb[14] | ((uint32_t)bpb[15] << 8);
    st->num_fats = bpb[16];
    st->fatsz32 = (uint32_t)bpb[36] | ((uint32_t)bpb[37] << 8) |
                  ((uint32_t)bpb[38] << 16) | ((uint32_t)bpb[39] << 24);
    st->root_clus = (uint32_t)bpb[44] | ((uint32_t)bpb[45] << 8) |
                    ((uint32_t)bpb[46] << 16) | ((uint32_t)bpb[47] << 24);
    st->total_sectors = (uint32_t)bpb[32] | ((uint32_t)bpb[33] << 8) |
                        ((uint32_t)bpb[34] << 16) | ((uint32_t)bpb[35] << 24);
    if (st->total_sectors == 0)
        st->total_sectors = (uint32_t)((uint32_t)bpb[19] | ((uint32_t)bpb[20] << 8));
    /* Validate in u64 before narrowing: data_start used to wrap u32
       (rsvd + num_fats*fatsz32), num_fats==0 made fat_set_entry a
       silent no-op success, and nothing tied the claimed volume
       size to the actual partition. */
    uint64_t data_start64 = (uint64_t)st->rsvd_sec_cnt +
                            (uint64_t)st->num_fats * st->fatsz32;
    uint64_t clusters = 0;
    if (st->total_sectors > data_start64 && st->sec_per_clus)
        clusters = (st->total_sectors - data_start64) / st->sec_per_clus;

    /* FAT32 sanity checks: no 16-bit FAT, root dir entries == 0. */
    uint16_t fatsz16 = (uint16_t)((uint32_t)bpb[22] | ((uint32_t)bpb[23] << 8));
    uint16_t rootent = (uint16_t)((uint32_t)bpb[17] | ((uint32_t)bpb[18] << 8));
    if (fatsz16 != 0 || rootent != 0)
        return -1;
    if (st->byts_per_sec != 512 || st->sec_per_clus == 0 || st->fatsz32 == 0)
        return -1;   /* sector plumbing below assumes 512-byte sectors */
    if ((st->sec_per_clus & (st->sec_per_clus - 1)) != 0)
        return -1;   /* sectors/cluster must be a power of two */
    if (st->num_fats == 0 || st->rsvd_sec_cnt == 0)
        return -1;
    if (st->total_sectors == 0 || data_start64 >= st->total_sectors)
        return -1;
    if (avail_sectors && (uint64_t)st->total_sectors > avail_sectors)
        return -1;
    if (clusters == 0 || clusters > 0x0FFFFFF5ULL)
        return -1;
    if ((uint64_t)st->fatsz32 * st->byts_per_sec < (clusters + 2) * 4)
        return -1;   /* FAT too small for the claimed cluster count */
    if (st->root_clus < 2 || (uint64_t)st->root_clus >= clusters + 2)
        return -1;

    st->fat_lba = st->rsvd_sec_cnt;
    st->data_start = (uint32_t)data_start64;
    st->data_clusters = (uint32_t)clusters;
    return 0;
}

/* Try to mount a FAT32 volume at `part_start` on a device at `mp`. Returns 1 on success. */
static int fat32_try_mount(struct block_dev *bd, uint32_t part_start, const char *mp)
{
    uint8_t bpb[512];
    if (blk_read(bd, part_start, 1, bpb) != 0)
    {
        printk("FAT32: failed to read boot sector at LBA %lu\n",
               (unsigned long)part_start);
        return 0;
    }
    struct fat32_state *st = kmalloc(sizeof(*st));
    if (!st) return 0;
    memset(st, 0, sizeof(*st));
    st->bd = bd;
    st->part_start = part_start;
    /* Default POSIX ownership/mode: uid 0, gid 0, umask 022 -> dirs 0755, files 0644. */
    st->mount_uid = 0;
    st->mount_gid = 0;
    st->mount_umask = 022;
    uint64_t avail = bd->total_sectors > part_start
                         ? bd->total_sectors - part_start : 0;
    if (fat32_parse_bpb(st, bpb, avail) != 0)
    {
        kfree(st);
        return 0;
    }
    struct vfs_super *sb = vfs_mount(mp, FS_FAT32, &g_fat32_ops, st);
    if (!sb) { kfree(st); return 0; }
    sb->sb_bsize = st->byts_per_sec ? st->byts_per_sec : 512;
    sb->sb_blocks = st->total_sectors;
    /* sb_bfree left 0 (unknown): no free-cluster scan exists yet */
    struct vnode *root = kmalloc(sizeof(struct vnode));
    if (!root) { vfs_unregister_super(sb); kfree(st); return 0; }
    memset(root, 0, sizeof(*root));
    root->sb = sb;
    root->name[0] = '/';
    root->name[1] = 0;
    root->type = VFS_DIR;
    root->size = 0;
    struct fat_inode *rino = kmalloc(sizeof(*rino));
    if (!rino) { vfs_unregister_super(sb); kfree(root); kfree(st); return 0; }
    rino->first_cluster = st->root_clus;
    rino->dir_cluster = 0;
    rino->dirent_index = 0;
    root->priv = rino;
    sb->root = root;
    st->root = root;
    printk("FAT32: mounted at LBA %lu (root cluster %lu) on %s\n",
           (unsigned long)part_start, (unsigned long)st->root_clus, mp);
    return 1;
}

/* Mount the FAT32 partition `part` (0-based index into the device's MBR
   partition table; if the device has no partition table, part 0 means the
   whole device is a FAT32 volume) of IDE (bus,drive) at `mp`.
   Returns 0 on success, -1 on failure. */
int fat32_mount_part(int bus, int drive, int part, const char *mp)
{
    struct block_dev *bd = ide_get_dev(bus, drive);
    if (!bd)
        return -1;
    struct partition parts[IDE_MAX_PARTS];
    int np = ide_read_partitions(bd, parts, IDE_MAX_PARTS);
    if (np > 0)
    {
        if (part >= 0 && part < np) {
            uint8_t t = parts[part].type;
            if (t == 0x0B || t == 0x0C || t == 0x0E || t == 0xEF) {
                if (fat32_try_mount(bd, parts[part].start_lba, mp))
                    return 0;
                return -1;
            }
        }
        return -1;
    }
    /* No partition table: treat the whole device as a FAT32 volume. */
    if (part == 0)
        return fat32_try_mount(bd, 0, mp) ? 0 : -1;
    return -1;
}

static int fat32_is_fat_type(uint8_t t)
{
    return t == 0x01 || t == 0x04 || t == 0x06 || t == 0x0B || t == 0x0C ||
           t == 0x0E || t == 0xEF;
}

void fat32_automount(void)
{
    for (int bus = 0; bus < 2; bus++)
    {
        for (int drive = 0; drive < 2; drive++)
        {
            struct block_dev *bd = ide_get_dev(bus, drive);
            if (!bd)
                continue;
            struct partition parts[IDE_MAX_PARTS];
            int np = ide_read_partitions(bd, parts, IDE_MAX_PARTS);
            for (int p = 0; p < np; p++)
            {
                if (!fat32_is_fat_type(parts[p].type))
                    continue;
                if (fat32_try_mount(bd, parts[p].start_lba, "/boot"))
                    return; /* mounted the first FAT32 partition */
            }
            /* Superfloppy fallback: the whole device is a FAT32 volume. */
            if (fat32_try_mount(bd, 0, "/boot"))
                return;
        }
    }
    /* Try USB mass-storage (xHCI) devices as a fallback / primary when
       booting from a flash drive. The xHCI driver exposes each flash drive
       as a block_dev with BOT/SCSI translation, so the same FAT32 logic
       applies (MBR parse + superfloppy). */
    for (int i = 0; i < 16; i++)
    {
        struct block_dev *bd = xhci_get_block_dev(i);
        if (!bd)
            break;
        struct partition parts[IDE_MAX_PARTS];
        int np = ide_read_partitions(bd, parts, IDE_MAX_PARTS);
        for (int p = 0; p < np; p++)
        {
            if (!fat32_is_fat_type(parts[p].type))
                continue;
            if (fat32_try_mount(bd, parts[p].start_lba, "/boot"))
                return;
        }
        if (fat32_try_mount(bd, 0, "/boot"))
            return;
    }
    printk("FAT32: no FAT32 volume found\n");
}
