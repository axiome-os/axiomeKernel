#include "ide.h"
#include "io.h"
#include "printk.h"
#include "mutex.h"
#include "clock.h"

/* Serializes every block transfer. ATA PIO command sequences (register
   setup + DRQ polling + data port) are not atomic: two CPUs (or a thread
   plus the klog flush, which bypasses the VFS mutex) issuing transfers on
   the same channel interleave port writes and corrupt both commands.
   One global mutex because callers hold assorted copies of block_dev and
   the ESP (FAT32) and root (AXFS2) share one physical channel anyway.
   Lock order: VFS mutex -> this mutex; never the reverse (this layer
   calls no VFS code). Sleepable: transfers poll for seconds under
   emulation, and mutex_lock handles pre-scheduler boot via its sentinel
   owner (all boot-time transfers are single-threaded and non-nested). */
static mutex_t g_blk_lock = MUTEX_INIT;

#define IDE_PRIMARY_BASE   0x1F0
#define IDE_PRIMARY_CTRL   0x3F6
#define IDE_SECONDARY_BASE 0x170
#define IDE_SECONDARY_CTRL 0x376

#define REG_DATA    0
#define REG_ERROR   1
#define REG_SECCNT  2
#define REG_LBALO   3
#define REG_LBAMID  4
#define REG_LBAHI   5
#define REG_DRIVE   6
#define REG_STATUS  7  /* command block (write = command) */
#define REG_CMD     7

/* Status register bits. */
#define ST_BSY 0x80
#define ST_DRDY 0x40
#define ST_DRQ 0x08
#define ST_ERR 0x01

#define CMD_READ_SECTORS 0x20
#define CMD_WRITE_SECTORS 0x30
#define CMD_FLUSH_CACHE  0xE7
#define CMD_IDENTIFY     0xEC

static uint16_t base_port(int bus) { return bus == 0 ? IDE_PRIMARY_BASE : IDE_SECONDARY_BASE; }
static uint16_t ctrl_port(int bus) { return bus == 0 ? IDE_PRIMARY_CTRL : IDE_SECONDARY_CTRL; }

static inline void ata_delay_400ns(uint16_t ctrl)
{
    /* Reading the alternate status 5 times yields ~400ns on most HW. */
    for (int i = 0; i < 5; i++) inb(ctrl);
}

static int wait_ready(uint16_t base, uint16_t ctrl)
{
    ata_delay_400ns(ctrl);
    uint8_t s;
    /* Deadline-bounded (with a generous iteration backstop): a pure
       count budget burns through a million fast emulated port reads
       while the device is merely slow to finish (observed status=BSY
       at exhaustion on QEMU PIIX3, failing reads whose data then
       arrives normally) - same failure mode as FLUSH below. 3 s of
       emulated time is far beyond any real command here; the cap
       only guards a broken clock. */
    uint64_t deadline = clock_mono_ns() + 3000000000ULL;
    uint64_t cap = 20000000;
    for (;;) {
        s = inb(base + REG_STATUS);
        if (!(s & ST_BSY))
            return (s & ST_ERR) ? -1 : 0;
        if (cap-- == 0 || clock_mono_ns() >= deadline)
            return -1;
        __asm__ volatile("pause" ::: "memory");
    }
}

/* Time-bounded ready wait for long commands (FLUSH CACHE): the
   count-based budget in wait_ready burns through a million fast
   emulated port reads in well under a millisecond, while a real
   flush (host fsync on QEMU, platter cache drain on hardware)
   legitimately takes milliseconds - observed status=BSY at count
   exhaustion on QEMU PIIX3, failing every other AXFS2 commit. */
static int wait_ready_timed(uint16_t base, uint16_t ctrl, uint64_t timeout_ns)
{
    uint64_t deadline = clock_mono_ns() + timeout_ns;
    uint8_t s;
    for (;;)
    {
        s = inb(base + REG_STATUS);
        if (!(s & ST_BSY))
            return (s & ST_ERR) ? -1 : 0;
        if (clock_mono_ns() >= deadline)
            return -1;
        __asm__ volatile("pause" ::: "memory");
    }
}

static int wait_drq(uint16_t base, uint16_t ctrl)
{
    uint8_t s;
    /* Deadline-bounded like wait_ready: between sectors the device
       reloads its buffer asynchronously (QEMU aio), and a count
       budget of fast emulated reads expires long before a merely
       slow reload asserts DRQ. */
    uint64_t deadline = clock_mono_ns() + 3000000000ULL;
    uint64_t cap = 20000000;
    for (;;) {
        s = inb(base + REG_STATUS);
        if (s & ST_ERR) return -1;
        if ((s & ST_BSY) == 0 && (s & ST_DRQ) != 0)
            return 0;
        if (cap-- == 0 || clock_mono_ns() >= deadline)
            return -1;
        __asm__ volatile("pause" ::: "memory");
    }
}

static int blk_read_unlocked(struct block_dev *bd, uint64_t lba, uint32_t count, void *buf)
{
    if (!bd || !bd->present || count == 0)
        return -1;
    if (bd->read_fn)
        return bd->read_fn(bd, lba, count, buf);
    uint16_t base = base_port(bd->bus);
    uint16_t ctrl = ctrl_port(bd->bus);
    uint8_t *p = (uint8_t *)buf;

    if (lba > 0xFFFFFFFULL)
        return -1; /* 28-bit LBA only */

    for (uint32_t done = 0; done < count; )
    {
        uint32_t chunk = count - done;
        if (chunk > 255) chunk = 255;
        chunk = count - done < 32 ? count - done : 32; /* multi-sector PIO: one command per 32 sectors instead of per sector (DRQ is still polled per sector) */

        /* Bounded retry per chunk: under emulation a single poll budget
           can expire transiently while the device is merely slow, and
           callers treat a failed read as "not found" rather than
           "retry" (a missed /bin/sh lookup at boot means no shell).
           Reads are idempotent, so reissuing the chunk is exact. */
        uint8_t *chunk_p = p;
        uint32_t chunk_done = done;
        int ok = 0;
        for (int attempt = 0; attempt < 3 && !ok; attempt++)
        {
            p = chunk_p;
            done = chunk_done;
            if (wait_ready(base, ctrl) != 0)
                continue;

            uint8_t dh = 0xE0 | (bd->drive << 4) | ((lba >> 24) & 0x0F);
            outb(base + REG_DRIVE, dh);
            ata_delay_400ns(ctrl); /* settle after drive select */

            outb(base + REG_SECCNT, (uint8_t)chunk);
            outb(base + REG_LBALO, (uint8_t)(lba & 0xFF));
            outb(base + REG_LBAMID, (uint8_t)((lba >> 8) & 0xFF));
            outb(base + REG_LBAHI, (uint8_t)((lba >> 16) & 0xFF));
            outb(base + REG_CMD, CMD_READ_SECTORS);

            ok = 1;
            for (uint32_t i = 0; i < chunk; i++)
            {
                if (wait_drq(base, ctrl) != 0)
                {
                    ok = 0;
                    break;
                }
                insw(base + REG_DATA, p, 256);
                p += 512;
                done++;
            }
        }
        if (!ok)
            return -1;
        lba += chunk;
    }
    return 0;
}

int blk_read(struct block_dev *bd, uint64_t lba, uint32_t count, void *buf)
{
    if (!bd || !bd->present || count == 0)
        return -1;
    mutex_lock(&g_blk_lock);
    int r = blk_read_unlocked(bd, lba, count, buf);
    mutex_unlock(&g_blk_lock);
    return r;
}

static int identify_drive(int bus, int drive, uint64_t *total_sectors)
{
    uint16_t base = base_port(bus);
    uint16_t ctrl = ctrl_port(bus);

    /* Floating bus (no legacy IDE controller/device): reads back 0xFF,
       whose BSY bit would spin wait_ready for its whole timeout. A real
       drive can never report 0xFF, so bail out immediately. */
    if (inb(base + REG_STATUS) == 0xFF)
        return -1;

    if (wait_ready(base, ctrl) != 0)
        return -1;

    uint8_t dh = 0xE0 | (drive << 4);
    outb(base + REG_DRIVE, dh);
    outb(base + REG_CMD, CMD_IDENTIFY);

    /* If status stays 0 (or 0xFF), no device is attached (floating bus). */
    ata_delay_400ns(ctrl);
    uint8_t s = inb(base + REG_STATUS);
    if (s == 0 || s == 0xFF)
        return -1;

    if (wait_drq(base, ctrl) != 0)
        return -1;

    uint16_t id[256];
    insw(base + REG_DATA, id, 256);

    /* Word 83 bit 10 => 48-bit LBA supported. */
    int lba48 = (id[83] & (1u << 10)) != 0;
    if (lba48)
        *total_sectors = ((uint64_t)id[103] << 48) |
                         ((uint64_t)id[102] << 32) |
                         ((uint64_t)id[101] << 16) |
                         (uint64_t)id[100];
    else
        /* Word 60/61: total user addressable sectors (28-bit). */
        *total_sectors = ((uint64_t)id[61] << 16) | (uint64_t)id[60];
    return 0;
}

/* Persistent table of probed devices. Mount handlers must NOT store a
   pointer into a caller-local probe array (it goes out of scope); use
   ide_get_dev() to obtain a pointer into this table instead. */
static struct block_dev g_devs[4];
static int g_ndevs;
static int g_probed;

int ide_probe(struct block_dev *devs, int max)
{
    /* ATA devices do not appear/disappear on their own: probe once and
       cache. The axfs2/axiomefs mount paths call this repeatedly, and each
       re-probe of an absent controller costs port-read timeouts. */
    if (g_probed) {
        if (devs) {
            for (int i = 0; i < g_ndevs && i < max; i++)
                devs[i] = g_devs[i];
        }
        return g_ndevs;
    }
    int found = 0;
    g_ndevs = 0;
    static const int buses[2] = { 0, 1 };
    for (int b = 0; b < 2; b++)
    {
        for (int d = 0; d < 2; d++)
        {
            if (found >= 4) {
                g_probed = 1;
                return found;
            }
            struct block_dev *bd = &g_devs[found];
            bd->bus = buses[b];
            bd->drive = d;
            bd->present = 0;
            bd->total_sectors = 0;
            uint64_t ts = 0;
            if (identify_drive(b, d, &ts) == 0 && ts > 0)
            {
                bd->present = 1;
                bd->total_sectors = ts;
                printk("IDE: bus=%d drive=%d present sectors=%lu\n",
                       b, d, (unsigned long)ts);
                found++;
                g_ndevs = found;
            }
        }
    }
    /* Also mirror into the caller's array for any legacy scanning. */
    if (devs)
    {
        for (int i = 0; i < found && i < max; i++)
            devs[i] = g_devs[i];
    }
    if (found == 0)
        printk("IDE: no drives detected\n");
    g_probed = 1;
    return found;
}

struct block_dev *ide_get_dev(int bus, int drive)
{
    for (int i = 0; i < g_ndevs; i++)
        if (g_devs[i].bus == bus && g_devs[i].drive == drive)
            return &g_devs[i];
    return 0;
}

static uint32_t gpt_rd32le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static uint64_t gpt_rd64le(const uint8_t *p)
{
    return (uint64_t)gpt_rd32le(p) | ((uint64_t)gpt_rd32le(p + 4) << 32);
}

/* Map a GPT partition type GUID (as stored on disk, mixed-endian fields)
   to the MBR type byte callers expect. Unknown GUIDs become 0x83 (data):
   FAT probing validates the BPB itself, and axfs2 mounting is by index. */
static uint8_t gpt_type_to_mbr(const uint8_t *guid)
{
    static const uint8_t esp_guid[16] = {
        0x28, 0x73, 0x2A, 0xC1, 0x1F, 0xF8, 0xD2, 0x11,
        0xBA, 0x4B, 0x00, 0xA0, 0xC9, 0x3E, 0xC9, 0x3B};
    static const uint8_t msbasic_guid[16] = {
        0xA2, 0xA0, 0xD0, 0xEB, 0xE5, 0xB9, 0x33, 0x44,
        0x87, 0xC0, 0x68, 0xB6, 0xB7, 0x26, 0x99, 0xC7};
    static const uint8_t linuxfs_guid[16] = {
        0xAF, 0x3D, 0xC6, 0x0F, 0x83, 0x84, 0x72, 0x47,
        0x8E, 0x79, 0x3D, 0x69, 0xD8, 0x47, 0x7D, 0xE4};
    const uint8_t *known[3] = {esp_guid, msbasic_guid, linuxfs_guid};
    uint8_t types[3] = {0xEF, 0x0C, 0x83};
    for (int i = 0; i < 3; i++) {
        int equal = 1;
        for (int j = 0; j < 16; j++)
            if (guid[j] != known[i][j])
                equal = 0;
        if (equal)
            return types[i];
    }
    return 0x83;
}

/* Parse a GPT (protective MBR seen at LBA 0): header at LBA 1, then the
   partition entry array. Only entry sizes dividing a 512-byte sector are
   supported (128 in practice). Returns partition count. */
static int gpt_read_partitions(struct block_dev *bd, struct partition *parts, int max)
{
    uint8_t hdr[512];
    if (blk_read(bd, 1, 1, hdr) != 0)
        return 0;
    static const char gpt_sig[8] = {'E', 'F', 'I', ' ', 'P', 'A', 'R', 'T'};
    for (int i = 0; i < 8; i++)
        if (hdr[i] != (uint8_t)gpt_sig[i])
            return 0;
    uint64_t entry_lba = gpt_rd64le(hdr + 72);
    uint32_t num_entries = gpt_rd32le(hdr + 80);
    uint32_t entry_size = gpt_rd32le(hdr + 84);
    if (entry_size < 128 || entry_size > 512 || (512 % entry_size) != 0)
        return 0;
    if (num_entries == 0 || entry_lba < 1)
        return 0;
    /* Bound the entry array to the device: a crafted header with a
       huge num_entries/entry_lba made mount churn through billions
       of failing sector reads before giving up. */
    if (bd->total_sectors)
    {
        if (entry_lba >= bd->total_sectors)
            return 0;
        uint64_t fits = (bd->total_sectors - entry_lba) *
                        (512 / entry_size);
        if (fits == 0)
            return 0;
        if ((uint64_t)num_entries > fits)
            num_entries = (uint32_t)fits;
    }
    uint32_t per_sector = 512 / entry_size;
    /* Read several entry sectors per blk_read: one sector per call is one
       BOT transaction per sector on USB flash (32 transactions for a
       standard 128-entry array). */
    uint32_t chunk_sectors = 4;
    uint8_t sec[512 * 4];
    int n = 0;
    uint32_t idx = 0;
    uint64_t lba = entry_lba;
    while (idx < num_entries && n < max) {
        uint32_t remain_sectors = (num_entries - idx + per_sector - 1) / per_sector;
        uint32_t read_sectors = remain_sectors < chunk_sectors ? remain_sectors : chunk_sectors;
        if (blk_read(bd, lba, read_sectors, sec) != 0)
            break;
        lba += read_sectors;
        for (uint32_t k = 0; k < per_sector * read_sectors && idx < num_entries && n < max; k++, idx++) {
            const uint8_t *e = sec + k * entry_size;
            int zero_guid = 1;
            for (int j = 0; j < 16; j++)
                if (e[j] != 0)
                    zero_guid = 0;
            if (zero_guid)
                continue;
            uint64_t start = gpt_rd64le(e + 32);
            uint64_t end = gpt_rd64le(e + 40);
            if (end < start || start == 0 || start > 0xFFFFFFFFULL ||
                end - start + 1 > 0xFFFFFFFFULL ||
                (bd->total_sectors && end >= bd->total_sectors))
                continue;
            parts[n].type = gpt_type_to_mbr(e);
            parts[n].start_lba = (uint32_t)start;
            parts[n].num_sectors = (uint32_t)(end - start + 1);
            n++;
        }
    }
    return n;
}

int ide_read_partitions(struct block_dev *bd, struct partition *parts, int max)
{
    if (!bd || !bd->present)
        return 0;
    uint8_t mbr[512];
    if (blk_read(bd, 0, 1, mbr) != 0)
        return 0;
    if (mbr[510] != 0x55 || mbr[511] != 0xAA)
    {
        printk("IDE: MBR signature missing\n");
        return 0;
    }
    /* GPT protective MBR: a 0xEE entry means the real table is the GPT at
       LBA 1 (tools/install.sh converts boot media to GPT). */
    for (int i = 0; i < 4; i++)
        if (mbr[446 + i * 16 + 4] == 0xEE)
            return gpt_read_partitions(bd, parts, max);
    int n = 0;
    for (int i = 0; i < 4 && n < max; i++)
    {
        const uint8_t *pe = mbr + 446 + i * 16;
        uint8_t type = pe[4];
        if (type == 0)
            continue;
        uint32_t start = (uint32_t)pe[8] | ((uint32_t)pe[9] << 8) |
                         ((uint32_t)pe[10] << 16) | ((uint32_t)pe[11] << 24);
        uint32_t num = (uint32_t)pe[12] | ((uint32_t)pe[13] << 8) |
                       ((uint32_t)pe[14] << 16) | ((uint32_t)pe[15] << 24);
        if (start == 0 || num == 0)
            continue;
        if (bd->total_sectors &&
            (uint64_t)start + num > bd->total_sectors)
            continue;   /* crafted extent past end of device */
        parts[n].type = type;
        parts[n].start_lba = start;
        parts[n].num_sectors = num;
        n++;
    }
    return n;
}

static int blk_flush_unlocked(struct block_dev *bd)
{
    if (!bd || !bd->present)
        return -1;
    if (bd->flush_fn)
        return bd->flush_fn(bd);
    /* PATA: issue a real ATA FLUSH CACHE (0xE7). The old fallback only
       waited for DRDY, which says nothing about the drive's volatile
       write cache: AXFS2's commit protocol (flush -> superblock ->
       flush) was void on IDE, so a power loss could persist the
       superblock ahead of the metadata it points to. */
    {
        uint16_t base = base_port(bd->bus);
        uint16_t ctrl = ctrl_port(bd->bus);
        if (wait_ready_timed(base, ctrl, 5000000000ULL) != 0)
            return -1;
        outb(base + REG_DRIVE, (uint8_t)(0xE0 | (bd->drive << 4)));
        ata_delay_400ns(ctrl);
        outb(base + REG_CMD, CMD_FLUSH_CACHE);
        return wait_ready_timed(base, ctrl, 5000000000ULL);
    }
}

int blk_flush(struct block_dev *bd)
{
    if (!bd || !bd->present)
        return -1;
    mutex_lock(&g_blk_lock);
    int r = blk_flush_unlocked(bd);
    mutex_unlock(&g_blk_lock);
    return r;
}

static int blk_write_unlocked(struct block_dev *bd, uint64_t lba, uint32_t count, const void *buf)
{
    if (!bd || !bd->present || count == 0)
        return -1;
    if (bd->write_fn)
        return bd->write_fn(bd, lba, count, buf);
    uint16_t base = base_port(bd->bus);
    uint16_t ctrl = ctrl_port(bd->bus);
    const uint8_t *p = (const uint8_t *)buf;

    if (lba > 0xFFFFFFFULL)
        return -1; /* 28-bit LBA only */

    for (uint32_t done = 0; done < count; )
    {
        uint32_t chunk = count - done;
        if (chunk > 255) chunk = 255;

        /* Bounded per-chunk retry, as in blk_read_unlocked: same buffer
           rewritten to the same LBAs, so a reissue is idempotent. The
           ERR/timeout paths abandon the chunk and restart it whole. */
        const uint8_t *chunk_p = p;
        uint32_t chunk_done = done;
        int ok = 0;
        for (int attempt = 0; attempt < 3 && !ok; attempt++)
        {
            p = chunk_p;
            done = chunk_done;
            if (wait_ready(base, ctrl) != 0)
                continue;

            uint8_t dh = 0xE0 | (bd->drive << 4) | ((lba >> 24) & 0x0F);
            outb(base + REG_DRIVE, dh);
            ata_delay_400ns(ctrl); /* settle after drive select */
            outb(base + REG_SECCNT, (uint8_t)chunk);
            outb(base + REG_LBALO, (uint8_t)(lba & 0xFF));
            outb(base + REG_LBAMID, (uint8_t)((lba >> 8) & 0xFF));
            outb(base + REG_LBAHI, (uint8_t)((lba >> 16) & 0xFF));
            outb(base + REG_CMD, CMD_WRITE_SECTORS);

            ok = 1;
            for (uint32_t i = 0; i < chunk; i++)
            {
                uint8_t s;
                uint64_t write_deadline = clock_mono_ns() + 3000000000ULL;
                uint64_t write_cap = 20000000;
                do {
                    s = inb(base + REG_STATUS);
                    if (s & ST_ERR) { ok = 0; break; }
                    if (write_cap-- == 0 ||
                        clock_mono_ns() >= write_deadline) { ok = 0; break; }
                    __asm__ volatile("pause" ::: "memory");
                } while ((s & ST_BSY) || !(s & ST_DRQ));
                if (!ok)
                    break;
                outsw(base + REG_DATA, p, 256);
                p += 512;
                done++;
            }
        }
        if (!ok)
            return -1;
        lba += chunk;
    }
    return 0;
}

int blk_write(struct block_dev *bd, uint64_t lba, uint32_t count, const void *buf)
{
    if (!bd || !bd->present || count == 0)
        return -1;
    mutex_lock(&g_blk_lock);
    int r = blk_write_unlocked(bd, lba, count, buf);
    mutex_unlock(&g_blk_lock);
    return r;
}
