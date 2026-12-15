#include "bugcheck.h"
#include "debugmode.h"
#include "printk.h"
#include "vfs.h"
#include "string.h"

/* Crash dump to the axfs2 root partition (/var/log/bugcheck-*.dmp).
 *
 * Best-effort by design: this runs in the bugcheck terminal sequence,
 * before rendering and restart. The VFS mutex is taken with trylock
 * only -- if the faulting context held it (e.g. the crash was inside a
 * filesystem write), we skip the dump rather than deadlock the restart.
 * Lookup/create use the _locked variants under our trylock. The write
 * itself goes through sb->ops->write directly (same pattern as the
 * klog flush in printk.c, which also bypasses the VFS layer under the
 * held lock). Content: the full text report (registers, trace, log
 * tail) regenerated into a static buffer. */

#define BC_DUMP_CAP 32768

static char s_dump_buf[BC_DUMP_CAP];

struct buf_sink {
    char *buf;
    size_t cap;
    size_t len;
};

static void buf_putc(void *arg, char c)
{
    struct buf_sink *s = (struct buf_sink *)arg;
    if (s->len + 1 < s->cap) {
        s->buf[s->len++] = c;
        s->buf[s->len] = '\0';
    }
}

int bugcheck_dump_to_file(const struct bugcheck_ctx *ctx)
{
    if (!kernel_bugcheck_dump())
        return -1;
    if (!klog_is_ready()) {
        bc_format(bugcheck_serial_putc, 0,
                  "bugcheck: dump skipped (root fs not ready)\n");
        return -2;
    }

    struct buf_sink sink;
    sink.buf = s_dump_buf;
    sink.cap = sizeof(s_dump_buf);
    sink.len = 0;
    s_dump_buf[0] = '\0';
    bc_format(buf_putc, &sink,
              "AXIOME BUGCHECK DUMP code=0x%08X tsc=0x%lx\n", (unsigned)ctx->code,
              (unsigned long)ctx->tsc);
    bugcheck_report_to(ctx, buf_putc, &sink);

    char name[64];
    struct buf_sink nsink;
    nsink.buf = name;
    nsink.cap = sizeof(name);
    nsink.len = 0;
    name[0] = '\0';
    bc_format(buf_putc, &nsink, "/var/log/bugcheck-%08x-%08x.dmp",
              (unsigned)ctx->code, (unsigned)(uint32_t)ctx->tsc);

    if (!vfs_trylock()) {
        bc_format(bugcheck_serial_putc, 0,
                  "bugcheck: dump skipped (VFS lock held by faulting "
                  "context)\n");
        return -3;
    }
    struct vnode *node = vfs_lookup_locked(name, "/");
    if (!node) {
        if (vfs_create_locked(name, VFS_FILE, "/") == 0)
            node = vfs_lookup_locked(name, "/");
    }
    long written = -4;
    if (node && node->sb && node->sb->ops && node->sb->ops->write) {
        size_t w = node->sb->ops->write(node->sb, node, node->size,
                                        s_dump_buf, sink.len);
        written = (long)w;
    }
    vfs_unlock();

    if (written < 0) {
        bc_format(bugcheck_serial_putc, 0,
                  "bugcheck: dump to %s failed (%ld)\n", name, written);
        return -4;
    }
    bc_format(bugcheck_serial_putc, 0,
              "bugcheck: dump written to %s (%lu bytes)\n", name,
              (unsigned long)written);
    return (int)written;
}
