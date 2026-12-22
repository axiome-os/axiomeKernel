#include "vfs.h"
#include "sched.h"
#include "pmm.h"
#include "slab.h"
#include "printk.h"
#include "string.h"
#include <stddef.h>
#include "cpu.h"
#include "smp.h"
#include "framebuffer.h"
#include "clock.h"
#include "watchdog.h"
#include "debugmode.h"
#include "bugcheck/bugcheck.h"
#include "arch_mmu.h"
#include "mce.h"
#include "spinlock.h"

static void pcpy(char *dst, const char *src, size_t max)
{
    size_t i = 0;
    for (; i < max && src[i]; i++)
        dst[i] = src[i];
    if (i < max)
        dst[i] = 0;
}


/* ---------------------------------------------------------------- *
 * 11.7 /proc virtual filesystem
 *
 * A synthetic filesystem mounted at "/System/Process" (the "/proc" alias
 * resolves here) that exposes per-process information.  Tree:
 *   /System/Process/<pid>/status     process state (pid, ppid, state, name)
 *   /System/Process/<pid>/cmdline    process name (NUL-terminated)
 *   /System/Process/self             alias for the caller's own pid dir
 *   /System/Process/meminfo          physical memory totals
 *
 * Every lookup synthesizes a fresh vnode (freed by the fs on release),
 * carrying a small descriptor in `priv`.
 * ---------------------------------------------------------------- */

enum {
    PROC_ROOT = 0,
    PROC_PID,
    PROC_STATUS,
    PROC_CMDLINE,
    PROC_MEMINFO,
    PROC_SMP,
    PROC_WATCHDOG
};

struct proc_node {
    int kind;
    int pid;
};

/* ---- tiny formatting helpers (no kernel sprintf available) ---- */
/* Render output cap, set at proc_render entry (renders run under the
   VFS mutex, so a file-static is safe). pmem/pnum previously wrote
   past `cap` unchecked - safety relied on caller arithmetic. */
static size_t g_render_cap;
static void pmem(char *dst, size_t *pos, const char *s)
{
    while (*s && *pos + 1 < g_render_cap) dst[(*pos)++] = *s++;
}
static void pnum(char *dst, size_t *pos, long v)
{
    char tmp[24];
    int i = 0;
    if (v < 0)
    {
        if (*pos + 1 < g_render_cap) dst[(*pos)++] = '-';
        v = -v;
    }
    if (v == 0) tmp[i++] = '0';
    while (v > 0) { tmp[i++] = '0' + (v % 10); v /= 10; }
    while (i > 0 && *pos + 1 < g_render_cap) dst[(*pos)++] = tmp[--i];
}

static char proc_state_char(int state)
{
    switch (state)
    {
        case 1: return 'R';   /* running */
        case 0: return 'R';   /* ready */
        case 2: return 'S';   /* blocked (sleeping) */
        case 3: return 'Z';   /* zombie */
        default: return '?';
    }
}

/* Build the text content for a proc file into `buf` (size `cap`).
   Returns the number of bytes produced. */
static size_t proc_render(struct proc_node *pn, char *buf, size_t cap)
{
    size_t pos = 0;
    g_render_cap = cap;
    if (pn->kind == PROC_STATUS)
    {
        /* Snapshot under s_sched_lock (sched_snapshot_thread): the old
           code derefed find_by_pid's bare pointer unlocked - the
           thread could exit, be reaped (mmu root freed), and the
           struct reallocated mid-render. */
        struct thread_snapshot sn;
        if (!sched_snapshot_thread(pn->pid, &sn)) return 0;
        pmem(buf, &pos, "Pid:\t");
        pnum(buf, &pos, sn.pid);
        pmem(buf, &pos, "\nPPid:\t");
        pnum(buf, &pos, sn.parent_pid);
        pmem(buf, &pos, "\nCpu:\t");
        pnum(buf, &pos, sn.cpu_id);
        pmem(buf, &pos, "\nState:\t");
        if (pos + 1 < cap) buf[pos++] = proc_state_char(sn.state);
        pmem(buf, &pos, " (");
        if (pos + 1 < cap) buf[pos++] = proc_state_char(sn.state);
        pmem(buf, &pos, ")\nClass:\t");
        pnum(buf, &pos, (long)sn.sched_class);
        pmem(buf, &pos, "\nQos:\t");
        pnum(buf, &pos, (long)sn.qos);
        pmem(buf, &pos, "\nCpuTimeNs:\t");
        pnum(buf, &pos, (long)sn.cpu_time_ns);
        pmem(buf, &pos, "\nName:\t");
        for (int i = 0; sn.name[i] && pos + 1 < cap; i++)
            buf[pos++] = sn.name[i];
        pmem(buf, &pos, "\nVmRSSKiB:\t");
        pnum(buf, &pos, (long)(sn.rss_frames * 4));
        pmem(buf, &pos, "\n");
        if (sn.quota_period_ns) {
            pmem(buf, &pos, "CpuQuotaUs:\t");
            pnum(buf, &pos, (long)(sn.quota_limit_ns / 1000));
            pmem(buf, &pos, "\nCpuQuotaPeriodUs:\t");
            pnum(buf, &pos, (long)(sn.quota_period_ns / 1000));
            pmem(buf, &pos, "\nCpuQuotaUsedUs:\t");
            pnum(buf, &pos, (long)(sn.quota_used_ns / 1000));
            pmem(buf, &pos, "\n");
        }
        if (sn.mem_limit_frames) {
            pmem(buf, &pos, "MemLimitKiB:\t");
            pnum(buf, &pos, (long)(sn.mem_limit_frames * 4));
            pmem(buf, &pos, "\n");
        }
        /* Watchdog/hung-task visibility for blocked threads. */
        if (sn.state == 2 /* THREAD_BLOCKED */) {
            uint64_t now = clock_mono_ns();
            unsigned long blocked_s = 0;
            if (sn.blocked_since_ns && sn.blocked_since_ns <= now)
                blocked_s = (unsigned long)((now - sn.blocked_since_ns) /
                                            1000000000ULL);
            pmem(buf, &pos, "BlockedOn:\t");
            const char *rs = sn.blocked_on[0] ? sn.blocked_on : "?";
            for (int i = 0; rs[i] && pos + 1 < cap; i++)
                buf[pos++] = rs[i];
            pmem(buf, &pos, "\nBlockedForSec:\t");
            pnum(buf, &pos, (long)blocked_s);
            pmem(buf, &pos, "\n");
        }
    }
    else if (pn->kind == PROC_CMDLINE)
    {
        struct thread_snapshot sn;
        if (!sched_snapshot_thread(pn->pid, &sn)) return 0;
        for (int i = 0; sn.name[i] && pos + 1 < cap; i++)
            buf[pos++] = sn.name[i];
        if (pos + 1 < cap) buf[pos++] = 0;
    }
    else if (pn->kind == PROC_SMP)
    {
        static const char *state_names[] = {
            "offline", "starting", "online", "stopping", "failed"
        };
        pmem(buf, &pos, "cpus: ");
        pnum(buf, &pos, cpu_online_count());
        pmem(buf, &pos, " online of ");
        pnum(buf, &pos, cpu_count());
        pmem(buf, &pos, "\n");
        for (uint32_t i = 0; i < cpu_count(); i++)
        {
            if (pos + 160 > cap)
                break;
            struct cpu *c = &g_cpus[i];
            char cur_name[16];
            int cur_pid = -1;
            unsigned long rq_flags = spin_lock_irq(&c->rq.lock);
            struct thread *cur = c->current;
            if (cur)
            {
                memcpy(cur_name, cur->name, sizeof(cur_name));
                cur_pid = cur->pid;
            }
            spin_unlock_irq(&c->rq.lock, rq_flags);
            pmem(buf, &pos, "cpu");
            pnum(buf, &pos, (long)i);
            pmem(buf, &pos, " apic=");
            pnum(buf, &pos, c->apic_id);
            pmem(buf, &pos, " core=");
            pnum(buf, &pos, c->phys_core_id);
            pmem(buf, &pos, " pkg=");
            pnum(buf, &pos, c->package_id);
            pmem(buf, &pos, " state=");
            pmem(buf, &pos, (c->state < 5) ? state_names[c->state] : "?");
            pmem(buf, &pos, " cur=");
            if (cur_pid >= 0)
            {
                for (int k = 0; cur_name[k] && pos < cap - 1; k++)
                    buf[pos++] = cur_name[k];
                pmem(buf, &pos, "(");
                pnum(buf, &pos, cur_pid);
                pmem(buf, &pos, ")");
            }
            else
            {
                pmem(buf, &pos, "-");
            }
            pmem(buf, &pos, " run=");
            pnum(buf, &pos, sched_runnable_on(i));
            pmem(buf, &pos, " ticks=");
            pnum(buf, &pos, (long)c->ticks);
            pmem(buf, &pos, " ctxsw=");
            pnum(buf, &pos, (long)c->context_switches);
            pmem(buf, &pos, " migr=");
            pnum(buf, &pos, (long)c->migrations);
            pmem(buf, &pos, " ipi_r=");
            pnum(buf, &pos, (long)c->stats_ipi_resched);
            pmem(buf, &pos, " ipi_c=");
            pnum(buf, &pos, (long)c->stats_ipi_call);
            pmem(buf, &pos, " ipi_t=");
            pnum(buf, &pos, (long)c->stats_ipi_tlb);
            pmem(buf, &pos, "\n");
        }
        {
            uint64_t sa = 0, sm = 0;
            sched_steal_stats(&sa, &sm);
            pmem(buf, &pos, "tlb_shootdowns=");
            pnum(buf, &pos, (long)smp_tlb_shootdown_count());
            pmem(buf, &pos, " steal_try=");
            pnum(buf, &pos, (long)sa);
            pmem(buf, &pos, " steal_ok=");
            pnum(buf, &pos, (long)sm);
            pmem(buf, &pos, " fb_flushes=");
            pnum(buf, &pos, (long)fb_flush_count());
            pmem(buf, &pos, "\n");
        }
        {
            /* QoS bucket virtual runtimes (cpu0): bucket runtime over
             * an interval = delta_vr * bucket_weight / 1024 ns. */
            static const char *bname[4] = { "Interactive", "Default",
                                            "Utility", "Background" };
            for (int q = 0; q < 4; q++)
            {
                uint64_t vr = 0;
                if (sched_bucket_vruntime(0, q, &vr) != 0)
                    continue;
                pmem(buf, &pos, "Bucket");
                pmem(buf, &pos, bname[q]);
                pmem(buf, &pos, "Vr=");
                pnum(buf, &pos, (long)vr);
                pmem(buf, &pos, "\n");
            }
        }
    }
    else if (pn->kind == PROC_WATCHDOG)
    {
        pmem(buf, &pos, "enabled:\t");
        pnum(buf, &pos, kernel_watchdog_enabled());
        pmem(buf, &pos, "\nheartbeat_seq:\t");
        pnum(buf, &pos, (long)watchdog_heartbeat_seq());
        pmem(buf, &pos, "\nheartbeat_timeout_s:\t");
        pnum(buf, &pos, kernel_watchdog_timeout_sec());
        pmem(buf, &pos, "\nhungtask_timeout_s:\t");
        pnum(buf, &pos, kernel_hungtask_timeout_sec());
        pmem(buf, &pos, "\nstall_warnings:\t");
        pnum(buf, &pos, (long)watchdog_stall_warnings());
        pmem(buf, &pos, "\nhung_warnings:\t");
        pnum(buf, &pos, (long)watchdog_hung_warnings());
        pmem(buf, &pos, "\nwarn_count:\t");
        pnum(buf, &pos, (long)bugcheck_warn_count());
        pmem(buf, &pos, "\noom_kills:\t");
        pnum(buf, &pos, (long)watchdog_oom_kills());
        pmem(buf, &pos, "\nmce_enabled:\t");
        pnum(buf, &pos, mce_enabled());
        pmem(buf, &pos, "\nmce_corrected:\t");
        pnum(buf, &pos, (long)mce_corrected_count());
        pmem(buf, &pos, "\nmce_poisoned:\t");
        pnum(buf, &pos, (long)mce_poisoned_count());
        pmem(buf, &pos, "\nmce_uncorrectable:\t");
        pnum(buf, &pos, (long)mce_uncorrectable_count());
        pmem(buf, &pos, "\nwd_timeouts:\t");
        pnum(buf, &pos, (long)watchdog_timeouts());
        pmem(buf, &pos, "\n");
    }
    else if (pn->kind == PROC_MEMINFO)
    {
        uint64_t free = pmm_free_count();
        uint64_t total = pmm_total_frames();
        pmem(buf, &pos, "MemTotal: ");
        pnum(buf, &pos, (long)(total << 2));   /* 4 KiB pages -> KiB */
        pmem(buf, &pos, " kB\nMemFree:  ");
        pnum(buf, &pos, (long)(free << 2));
        pmem(buf, &pos, " kB\n");
    }
    if (pos > cap) pos = cap;
    return pos;
}

static struct vnode *proc_new(int kind, int pid, const char *name)
{
    struct vnode *n = kmalloc(sizeof(struct vnode));
    if (!n) return 0;
    memset(n, 0, sizeof(*n));
    pcpy(n->name, name, MAX_NAME);
    n->name[MAX_NAME] = 0;
    struct proc_node *pn = kmalloc(sizeof(struct proc_node));
    if (!pn) { kfree(n); return 0; }
    pn->kind = kind;
    pn->pid = pid;
    n->type = (kind == PROC_ROOT || kind == PROC_PID) ? VFS_DIR : VFS_FILE;
    n->priv = pn;
    return n;
}

/* Resolve `relpath` (relative to sb root) into a synthesized vnode. */
static struct vnode *proc_lookup(struct vfs_super *sb, struct vnode *dir,
                                 const char *relpath)
{
    (void)sb;
    if (!dir || dir->type != VFS_DIR)
        return 0;
    struct proc_node *base = (struct proc_node *)dir->priv;
    if (!base) return 0;

    const char *p = relpath;
    if (p[0] == '/') p++;
    if (*p == 0)
        return dir;

    /* Intermediate vnodes minted by this lookup (owned): freed when
       superseded or on error paths - previously every
       /proc/<pid>/status stat leaked one vnode + proc_node. */
    struct vnode *owned = 0;

    while (*p)
    {
        while (*p == '/') p++;
        if (!*p) break;
        const char *seg = p;
        while (*p && *p != '/') p++;
        size_t seglen = (size_t)(p - seg);
        if (seglen > MAX_NAME) seglen = MAX_NAME;
        char comp[MAX_NAME + 1];
        for (size_t i = 0; i < seglen; i++) comp[i] = seg[i];
        comp[seglen] = 0;

        if (base->kind == PROC_ROOT)
        {
            if (strcmp(comp, "self") == 0)
            {
                struct thread *self = sched_current();
                if (!self) return 0;
                struct vnode *n = proc_new(PROC_PID, self->pid, comp);
                if (!n) return 0;
                n->sb = sb;
                if (owned) { kfree(owned->priv); kfree(owned); }
                owned = n;
                dir = n;
                base = (struct proc_node *)n->priv;
            }
            else if (strcmp(comp, "smp") == 0)
            {
                struct vnode *n = proc_new(PROC_SMP, 0, comp);
                if (!n) return 0;
                n->sb = sb;
                if (owned) { kfree(owned->priv); kfree(owned); }
                return n;
            }
            else if (strcmp(comp, "watchdog") == 0)
            {
                struct vnode *n = proc_new(PROC_WATCHDOG, 0, comp);
                if (!n) return 0;
                n->sb = sb;
                if (owned) { kfree(owned->priv); kfree(owned); }
                return n;
            }
            else if (strcmp(comp, "meminfo") == 0)
            {
                struct vnode *n = proc_new(PROC_MEMINFO, 0, comp);
                if (!n) return 0;
                n->sb = sb;
                if (owned) { kfree(owned->priv); kfree(owned); }
                return n;
            }
            else
            {
                /* Unsigned accumulation with clamp: the old signed
                   pid*10+digit overflowed (UB) on long components. */
                unsigned long pid_ul = 0;
                int ok = 1;
                for (size_t i = 0; i < seglen; i++)
                {
                    if (comp[i] < '0' || comp[i] > '9') { ok = 0; break; }
                    if (pid_ul > 1000000UL) { ok = 0; break; }
                    pid_ul = pid_ul * 10 + (unsigned long)(comp[i] - '0');
                }
                int pid = (int)pid_ul;
                if (!ok || pid <= 0 || !sched_find_by_pid(pid))
                    return 0;
                struct vnode *n = proc_new(PROC_PID, pid, comp);
                if (!n) return 0;
                n->sb = sb;
                if (owned) { kfree(owned->priv); kfree(owned); }
                owned = n;
                dir = n;
                base = (struct proc_node *)n->priv;
            }
        }
        else if (base->kind == PROC_PID)
        {
            if (strcmp(comp, "status") == 0)
            {
                struct vnode *n = proc_new(PROC_STATUS, base->pid, comp);
                if (!n) return 0;
                n->sb = sb;
                if (owned) { kfree(owned->priv); kfree(owned); }
                return n;
            }
            if (strcmp(comp, "cmdline") == 0)
            {
                struct vnode *n = proc_new(PROC_CMDLINE, base->pid, comp);
                if (!n) return 0;
                n->sb = sb;
                if (owned) { kfree(owned->priv); kfree(owned); }
                return n;
            }
            if (owned) { kfree(owned->priv); kfree(owned); }
            return 0;
        }
        else
        {
            if (owned) { kfree(owned->priv); kfree(owned); }
            return 0;
        }
        if (*p == 0)
            break;
    }
    return dir;
}

static size_t proc_read(struct vfs_super *sb, struct vnode *n, size_t off,
                        void *buf, size_t len)
{
    (void)sb;
    if (!n || n->type != VFS_FILE || !n->priv)
        return 0;
    struct proc_node *pn = (struct proc_node *)n->priv;
    char tmp[4096];
    size_t total = proc_render(pn, tmp, sizeof(tmp));
    n->size = total;
    if (off >= total)
        return 0;
    size_t avail = total - off;
    size_t r = (len < avail) ? len : avail;
    for (size_t i = 0; i < r; i++)
        ((uint8_t *)buf)[i] = tmp[off + i];
    return r;
}

static int proc_list(struct vfs_super *sb, struct vnode *dir,
                     struct vfs_dirent *ents, int max)
{
    (void)sb;
    if (!dir || dir->type != VFS_DIR || !dir->priv)
        return -1;
    struct proc_node *pn = (struct proc_node *)dir->priv;
    int count = 0;

    if (count < max)
    {
        ents[count].type = DT_DIR;
        pcpy(ents[count].name, ".", MAX_NAME);
    }
    count++;
    if (count < max)
    {
        ents[count].type = DT_DIR;
        pcpy(ents[count].name, "..", MAX_NAME);
    }
    count++;

    if (pn->kind == PROC_ROOT)
    {
        struct proc_info info[64];
        int np = sched_enum_procs(info, 64);
        for (int i = 0; i < np; i++)
        {
            char nm[16];
            int k = 0;
            int v = info[i].pid;
            if (v == 0) nm[k++] = '0';
            while (v > 0) { nm[k++] = '0' + (v % 10); v /= 10; }
            for (int j = 0; j < k / 2; j++) { char t = nm[j]; nm[j] = nm[k - 1 - j]; nm[k - 1 - j] = t; }
            nm[k] = 0;
            if (count < max)
            {
                ents[count].type = DT_DIR;
                pcpy(ents[count].name, nm, MAX_NAME);
            }
            count++;
        }
        if (count < max)
        {
            ents[count].type = DT_DIR;
            pcpy(ents[count].name, "self", MAX_NAME);
        }
        count++;
        if (count < max)
        {
            ents[count].type = DT_FILE;
            pcpy(ents[count].name, "meminfo", MAX_NAME);
        }
        count++;
        if (count < max)
        {
            ents[count].type = DT_FILE;
            pcpy(ents[count].name, "watchdog", MAX_NAME);
        }
        count++;
        if (count < max)
        {
            ents[count].type = DT_FILE;
            pcpy(ents[count].name, "smp", MAX_NAME);
        }
        count++;
    }
    else if (pn->kind == PROC_PID)
    {
        if (count < max)
        {
            ents[count].type = DT_FILE;
            pcpy(ents[count].name, "status", MAX_NAME);
        }
        count++;
        if (count < max)
        {
            ents[count].type = DT_FILE;
            pcpy(ents[count].name, "cmdline", MAX_NAME);
        }
        count++;
    }
    return count;
}

static void proc_inode_free(struct vnode *n)
{
    if (!n) return;
    if (n->sb && n == n->sb->root)
        return;   /* keep the cached root inode (sb holds a reference) */
    if (n->priv) kfree(n->priv);
    kfree(n);
}

static struct vfs_fops g_proc_ops = {
    .lookup = proc_lookup,
    .read   = proc_read,
    .list   = proc_list,
    .mmap   = 0,
    .inode_free = proc_inode_free,
};

void procfs_init(void)
{
    struct vnode *root = proc_new(PROC_ROOT, 0, "/");
    if (!root) return;
    struct vfs_super *sb = vfs_mount("/System/Process", FS_PROC, &g_proc_ops, 0);
    if (!sb)
    {
        proc_inode_free(root);
        return;
    }
    root->sb = sb;
    sb->root = root;
    printk("VFS: /proc virtual filesystem mounted\n");
}
