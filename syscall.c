#include "syscall.h"
#include "clock.h"
#include "printk.h"
#include "sched.h"
#include "futex.h"
#include "tss.h"
#include "elf.h"
#include "vmm.h"
#include "serial.h"
#include "framebuffer.h"
#include "keyboard.h"
#include "tty.h"
#include "input.h"
#include "driver.h"
#include "slab.h"
#include "string.h"
#include "pmm.h"
#include "vfs.h"
#include "fat32.h"
#include "axiomefs.h"
#include "axfs2.h"
#include "socket.h"
#include "arp.h"
#include "dns.h"
#include "icmp.h"
#include "ntp.h"
#include "security.h"
#include "tls.h"
#include "random.h"
#include "module.h"
#include "signal.h"
#include "idt.h"
#include "acpi.h"
#include "gfx/manager.h"
#include "virtio_gpu.h"
#include "drm/drm.h"
#include "drm/axw_dev.h"
#include "pty.h"
#include "pty_abi.h"
#include "devfs.h"
#include "cpu.h"
#include "arch_mmu.h"

/* SEEK_* whence constants (must match userspace libc/syscall.h). */
#define SEEK_SET 0
#define SEEK_CUR 1
#define SEEK_END 2

/* Per-CPU syscall scratch (user rsp, saved uregs, kernel stack top) now
   lives in struct cpu reached via the GS base (see cpu.h/syscall.S); no
   shared globals remain on the syscall path. */

void syscall_set_frame(uint64_t *f)
{
    struct thread *t = sched_current();
    if (t)
        t->syscall_iret = f;
}

/* ---- pipe / FIFO implementation (in-kernel buffered channel) ---- */

static int fd_alloc(struct thread *t)
{
    for (int i = 0; i < MAX_FD; i++)
        if (!t->fds[i].used) return i;
    return -1;
}

static uint64_t sys_write_pipe(struct vfs_file *f, const char *s, size_t len);

extern void syscall_entry(void);

typedef uint64_t (*syscall_fn)(uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t);

/* ---- validated userspace access (copy-in / copy-out) ----
   Every user pointer crossing the syscall boundary must go through these.
   Ranges are checked against the current process's page table (present +
   MMU_USER, plus MMU_WRITE for write access) before any byte is touched, so a
   NULL / wild / unmapped pointer returns -EFAULT instead of faulting or being
   silently demand-mapped by the page-fault handler. */

/* The user stack is demand-paged (only INITIAL_STACK_PAGES are mapped at
   exec time, see elf.c). A kernel memcpy cannot take a user page fault, so
   without this a syscall buffer that reaches into the not-yet-touched part of
   the stack (e.g. `ls`'s multi-hundred-KB readdir buffer) would spuriously
   fail with EFAULT. Grow the stack here exactly like the int-14 handler
   would, but before the range check. */
static int user_stack_fault_in(struct thread *t, uint64_t lo, uint64_t hi)
{
    if (!t || !t->mmu || !t->ustack_base || !t->ustack_top)
        return 0;
    if (hi <= t->ustack_base || lo >= t->ustack_top)
        return 0;
    if (lo < t->ustack_base)
        lo = t->ustack_base;
    if (hi > t->ustack_top)
        hi = t->ustack_top;
    lo &= ~(uint64_t)(PAGE_SIZE - 1);

    for (uint64_t va = lo; va < hi; va += PAGE_SIZE)
    {
        if (vmm_virt_to_phys_in(t->mmu, va) != 0)
            continue;
        uint64_t phys = (uint64_t)pmm_alloc_frame();
        if (!phys)
            return -1;
        /* Kernel memory is identity-mapped, so the physical frame can be
           cleared directly (fresh stack pages must not leak old contents). */
        memset((void *)(uintptr_t)phys, 0, PAGE_SIZE);
        if (vmm_map_page_in(t->mmu, va, phys,
                            MMU_USER | MMU_WRITE | MMU_NX) < 0)
        {
            pmm_free_frame((void *)(uintptr_t)phys);
            return -1;
        }
    }
    return 0;
}

int user_range_ok(uint64_t uptr, size_t n, int write)
{
    if (n == 0)
        return 1;
    if (uptr < USERSPACE_BASE)
        return 0;
    if (uptr > UINT64_MAX - n)
        return 0;
    struct thread *t = sched_current();
    struct mmu_root *root = t ? t->mmu : 0;
    if (!root)
        root = vmm_kernel_root();
    /* Fault in demand-paged stack pages covered by the request before
       checking; otherwise a valid stack pointer below the initially mapped
       window is reported as EFAULT. */
    if (t && t->mmu)
        user_stack_fault_in(t, uptr, uptr + n);
    return vmm_check_user_range(root, uptr, n, write);
}

long copy_to_user(void *dst, const void *src, size_t n)
{
    if (n == 0)
        return 0;
    if (!user_range_ok((uint64_t)dst, n, 1))
        return -EFAULT;
    memcpy(dst, src, n);
    return 0;
}

long copy_from_user(void *dst, const void *src, size_t n)
{
    if (n == 0)
        return 0;
    if (!user_range_ok((uint64_t)src, n, 0))
        return -EFAULT;
    memcpy(dst, src, n);
    return 0;
}

/* Copy a NUL-terminated string from user space into a kernel buffer of `max`
   bytes. Returns the number of bytes copied (including NUL) or -EFAULT. */
static long copy_user_str(uint64_t uptr, char *dst, size_t max)
{
    if (!uptr)
        return -EFAULT;
    if (max == 0)
        return 0;
    size_t copied = 0;
    while (copied < max - 1)
    {
        uint64_t va = uptr + copied;
        uint64_t page_left = PAGE_SIZE - (va & (PAGE_SIZE - 1));
        size_t chunk = page_left;
        size_t remain = max - 1 - copied;
        if (chunk > remain)
            chunk = remain;
        if (!user_range_ok(va, chunk, 0))
            return -EFAULT;
        for (size_t i = 0; i < chunk; i++)
        {
            char c = ((const char *)(uintptr_t)va)[i];
            dst[copied] = c;
            copied++;
            if (c == 0)
                goto done;
        }
    }
done:
    dst[copied] = 0;
    return (long)copied;
}

static uint64_t sys_print(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    char buf[256];
    if (copy_user_str(a1, buf, sizeof(buf)) < 0)
        return (uint64_t)-EFAULT;
    printk("SYS_print: %s\n", buf);
    (void)a2; (void)a3; (void)a4; (void)a5;
    return 0;
}

static uint64_t sys_yield(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1; (void)a2; (void)a3; (void)a4; (void)a5;
    sched_yield();
    return 0;
}

static uint64_t sys_exit(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    sched_exit((int)a1);
    return 0;
}

static uint64_t sys_fork(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1; (void)a2; (void)a3; (void)a4; (void)a5;
    struct cpu_syscall_regs *u = &cpu_current()->uregs;
    return (uint64_t)fork_process(u->rip,
                                  u->rsp,
                                  u->rflags,
                                  u->rbx,
                                  u->rbp,
                                  u->r12,
                                  u->r13,
                                  u->r14,
                                  u->r15);
}

static uint64_t sys_getpid(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1; (void)a2; (void)a3; (void)a4; (void)a5;
    struct thread *t = sched_current();
    return (uint64_t)(t ? t->pid : 0);
}

static uint64_t sys_waitpid(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    int pid_filter = (int)a1;
    int *status_out = (int *)a2;
    struct thread *t = sched_current();
    int self_pid = t ? t->pid : 0;

    if (status_out && !user_range_ok((uint64_t)status_out, sizeof(int), 1))
        return (uint64_t)-EFAULT;

    for (;;)
    {
        /* Prepare-then-check: mark BLOCKED first, then test the
           predicate. A child exiting in the gap links its zombie and
           wakes us (BLOCKED->READY), which suspend_preblocked
           observes; the old check-then-suspend lost that wake and
           slept forever with a zombie linkable. */
        sched_prepare_block();
        struct thread *z = sched_child_zombie(self_pid, pid_filter);
        if (z)
        {
            int st = z->exit_status;
            int zpid = z->pid;
            sched_free_zombie(z);
            sched_cancel_block(t);
            if (status_out && copy_to_user(status_out, &st, sizeof(st)) < 0)
                return (uint64_t)-EFAULT;
            return (uint64_t)zpid;
        }
        if (!sched_has_child(self_pid))
        {
            sched_cancel_block(t);
            return (uint64_t)-ECHILD;
        }
        sched_suspend_preblocked();
    }
}

/* Non-blocking reap for event loops (the axwm compositor polls this every
   frame): exactly one zombie check, never suspends. Returns the reaped pid,
   -ECHILD when no children remain, or -EAGAIN when children exist but none
   has exited yet. */
static uint64_t sys_waitpid_nb(uint64_t a1, uint64_t a2, uint64_t a3,
                               uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    int pid_filter = (int)a1;
    int *status_out = (int *)a2;
    struct thread *t = sched_current();
    int self_pid = t ? t->pid : 0;

    if (status_out && !user_range_ok((uint64_t)status_out, sizeof(int), 1))
        return (uint64_t)-EFAULT;

    {
        struct thread *z = sched_child_zombie(self_pid, pid_filter);
        if (z)
        {
            int st = z->exit_status;
            int zpid = z->pid;
            sched_free_zombie(z);
            if (status_out)
                *status_out = st;
            return (uint64_t)zpid;
        }
    }
    if (!sched_has_child(self_pid))
        return (uint64_t)(-ECHILD);
    return (uint64_t)(-EAGAIN);
}

/* System power control: reboot / ACPI S5 power-off. Only admin and system
   processes (uid 0 / OS services) may reset or shut the machine down. */
static uint64_t sys_power_check(void)
{
    struct thread *t = sched_current();
    if (!t || t->role < ROLE_ADMIN)
        return (uint64_t)-EPERM;
    return 0;
}

static uint64_t sys_reboot(uint64_t a1, uint64_t a2, uint64_t a3,
                           uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1; (void)a2; (void)a3; (void)a4; (void)a5;
    uint64_t deny = sys_power_check();
    if (deny)
        return deny;
    acpi_reboot();
    for (;;) /* acpi_reboot never returns */
        ;
}

static uint64_t sys_poweroff(uint64_t a1, uint64_t a2, uint64_t a3,
                             uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1; (void)a2; (void)a3; (void)a4; (void)a5;
    uint64_t deny = sys_power_check();
    if (deny)
        return deny;
    acpi_poweroff();
    for (;;)
        ;
}

static uint64_t sys_gfx_flip(uint64_t a1, uint64_t a2, uint64_t a3,
                             uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    uint32_t resource_id = (uint32_t)a1;
    if (resource_id == 0)
        return (uint64_t)-EINVAL;
    /* Only the active virtio-gpu backend may repoint the scanout. */
    if (!gfx_active_name() || strcmp(gfx_active_name(), "virtio-gpu") != 0)
        return (uint64_t)-ENODEV;
    return (uint64_t)gfx_flip(resource_id);
}

/* Submit a 3D command buffer to a virtio-gpu 3D context.
   a1 = ctx_id, a2 = cmd buffer (user pointer), a3 = cmd size. */
static uint64_t sys_gfx_submit_3d(uint64_t a1, uint64_t a2,
                                   uint64_t a3,
                                   uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    uint32_t ctx_id = (uint32_t)a1;
    uint64_t buf = a2;
    uint32_t size = (uint32_t)a3;
    if (size && (buf < USERSPACE_BASE || buf > UINT64_MAX - size))
        return (uint64_t)-EFAULT;
    if (size && !user_range_ok(buf, size, 0))
        return (uint64_t)-EFAULT;
    if (virtio_gpu_submit_3d(ctx_id, (void *)(uintptr_t)buf, size) < 0)
        return (uint64_t)-ENODEV;
    return 0;
}

/* ---- ioctl ---- */

static uint64_t sys_ioctl(uint64_t a1, uint64_t a2, uint64_t a3,
                          uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    int fd = (int)a1;
    uint32_t op = (uint32_t)a2;
    void *arg = (void *)(uintptr_t)a3;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    if (!t || fd < 0 || fd >= MAX_FD || !t->fds[fd].used)
        return (uint64_t)-EBADF;
    struct vfs_file *f = &t->fds[fd];
    /* TCGETS probe for isatty(3): console input/output are ttys. */
    if (op == 0x5401 && (f->kind == FD_TTY_IN || f->kind == FD_CONSOLE_OUT))
        return 0;
    if (f->kind != FD_VNODE || !f->node)
        return (uint64_t)-EINVAL;
    /* Pseudoterminal ends handle their own ioctls (TCGETS isatty probe,
       winsize, termios-lite, fg pid). */
    if (f->priv && PTY_PRIV_IS((uintptr_t)f->priv))
    {
        int idx = PTY_PRIV_INDEX((uintptr_t)f->priv);
        return (uint64_t)pty_ioctl(idx, PTY_PRIV_IS_MASTER((uintptr_t)f->priv), op, arg);
    }
    /* Route ioctls on /devices/card0 to DRM; ioctls on /devices/axw0 go to
       the axw display protocol device. Every other dev fd returns -EINVAL. */
    if (f->node->sb && f->node->sb->fs_type == FS_DEV && f->node->priv)
    {
        struct dev_node *dn = (struct dev_node *)f->node->priv;
        if (dn && dn->dev)
        {
            if (strcmp(dn->dev->name, "card0") == 0)
                return (uint64_t)drm_sys_ioctl(fd, op, arg);
            if (strcmp(dn->dev->name, "axw0") == 0)
            {
                int ci = f->priv ? (int)(uintptr_t)f->priv - 1 : -1;
                return (uint64_t)axw_dev_ioctl(ci, op, arg);
            }
        }
    }
    return (uint64_t)-EINVAL;
}

static void con_putchar(char c)
{
    if (fb_active())
    {
        fb_putchar(c);
        fb_flush();
    }
    serial_putchar(COM1, c);
}

static uint64_t sys_write(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    int fd = (int)a1;
    const char *s = (const char *)a2;
    size_t len = (size_t)a3;
    if (len && !user_range_ok((uint64_t)s, len, 0))
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    if (fd < 0 || fd >= MAX_FD || !t->fds[fd].used)
        return (uint64_t)-EBADF;
    struct vfs_file *f = &t->fds[fd];
    if (f->kind == FD_TTY_IN)
        return (uint64_t)-EBADF;
    if (f->kind == FD_CONSOLE_OUT)
    {
        for (size_t i = 0; i < len; i++)
            con_putchar(s[i]);
        return len;
    }
    if (f->kind == FD_PIPE)
        return sys_write_pipe(f, s, len);
    /* Pseudoterminal ends */
    if (f->priv && PTY_PRIV_IS((uintptr_t)f->priv))
    {
        int idx = PTY_PRIV_INDEX((uintptr_t)f->priv);
        long w = PTY_PRIV_IS_MASTER((uintptr_t)f->priv)
                     ? pty_write_master(idx, s, len)
                     : pty_write_slave(idx, s, len);
        return (uint64_t)w;
    }
    /* AXW display protocol device */
    if (f->priv)
    {
        int ci = (int)(uintptr_t)f->priv - 1; /* 1-based -> 0-based */
        long w = axw_dev_write_conn(axw_dev_conn_at(ci), s, len);
        return (uint64_t)w;
    }
    /* FD_VNODE */
    if (f->flags & O_APPEND)
        f->off = f->node->size;
    long w = vfs_write(f->node, f->off, s, len);
    if (w < 0)
        return (uint64_t)(size_t)w;   /* negative errno, kept as-is */
    f->off += (size_t)w;
    return (uint64_t)w;
}

static char g_hostname[65] = "localhost";

static uint64_t sys_uname(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    struct utsname *u = (struct utsname *)a1;
    if (!u)
        return (uint64_t)-EFAULT;

    struct utsname k;
    strncpy(k.sysname, "axiomeKernel", sizeof(k.sysname));
    strncpy(k.nodename, g_hostname, sizeof(k.nodename));
    strncpy(k.release, "0.1.0", sizeof(k.release));
#ifndef GIT_COMMIT
#define GIT_COMMIT "unknown"
#endif
#ifndef BUILD_TIME
#define BUILD_TIME "unknown"
#endif
    strncpy(k.version, "axiomeOS-" GIT_COMMIT "-" BUILD_TIME "-" __VERSION__,
            sizeof(k.version));
    strncpy(k.machine,
#ifdef __x86_64__
            "x86_64",
#else
            "unknown",
#endif
            sizeof(k.machine));
    k.domainname[0] = 0;

    long r = copy_to_user(u, &k, sizeof(k));
    return (uint64_t)r;
}

/* User mappings live in [USERSPACE_BASE, USERSPACE_MAX): the low
   canonical half above USERSPACE_BASE, never the shared kernel half.
   Without the upper bound a wrapping virt+len lands in kernel PML4
   slots whose entries are shared with the kernel root. */
#define USERSPACE_MAX 0x0000800000000000ULL
static int user_map_range_ok(uint64_t virt, size_t len)
{
    if ((virt & (PAGE_SIZE - 1)) != 0)
        return 0;
    if (virt < USERSPACE_BASE || virt >= USERSPACE_MAX)
        return 0;
    if (len > USERSPACE_MAX - USERSPACE_BASE)
        return 0;
    if (virt > USERSPACE_MAX - len)
        return 0;
    return 1;
}

static uint64_t sys_mmap(uint64_t a1, uint64_t a2, uint64_t a3,
                        uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a5;
    (void)a6;                     /* prot, reserved for the mmap ABI */
    int fd = (int)a1;
    uint64_t off = a2;
    uint64_t virt = a3;
    size_t len = (size_t)a4;
    if (len == 0)
        return (uint64_t)-EINVAL;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    if (!user_map_range_ok(virt, len))
        return (uint64_t)-EINVAL;
    if (fd < 0) {
        /* Anonymous mapping: virt is the target address. */
        uint64_t npages = ((uint64_t)len + PAGE_SIZE - 1) / PAGE_SIZE;
        if (t && t->mem_limit_frames) {
            uint64_t cur = mmu_user_frame_count(t->mmu);
            if (cur > t->mem_limit_frames ||
                npages > t->mem_limit_frames - cur)
                return (uint64_t)-ENOMEM;
        }
        struct mmu_root *root = (t && t->mmu) ? t->mmu : vmm_kernel_root();
        /* Pre-check the whole range: failing mid-loop after freeing the
           frames left PTEs pointing at reusable kernel frames. */
        for (uint64_t i = 0; i < npages; i++)
        {
            if (vmm_virt_entry_in(root, virt + i * PAGE_SIZE) &
                (1ULL << 0) /* PTE_PRESENT */)
                return (uint64_t)-ENOMEM;
        }
        void *phys = pmm_alloc_frames(npages);
        if (!phys)
            return (uint64_t)-ENOMEM;
        for (uint64_t i = 0; i < npages; i++)
            memset((void *)((uint8_t *)phys + i * PAGE_SIZE), 0, PAGE_SIZE);
        for (uint64_t i = 0; i < npages; i++)
        {
            if (vmm_map_page_in(root, virt + i * PAGE_SIZE,
                                (uint64_t)(uintptr_t)((uint8_t *)phys + i * PAGE_SIZE),
                                MMU_USER | MMU_WRITE) < 0)
            {
                /* Roll back only the pages this call mapped. */
                if (i)
                    vmm_unmap_range_in(root, virt, i);
                pmm_free_frames(phys, npages);
                return (uint64_t)-ENOMEM;
            }
        }
        return (uint64_t)virt;
    }
    if (fd >= MAX_FD || !t->fds[fd].used)
        return (uint64_t)-EBADF;
    if (t && t->mem_limit_frames) {
        uint64_t npages = ((uint64_t)len + PAGE_SIZE - 1) / PAGE_SIZE;
        uint64_t cur = mmu_user_frame_count(t->mmu);
        if (cur > t->mem_limit_frames ||
            npages > t->mem_limit_frames - cur)
            return (uint64_t)-ENOMEM;
    }
    struct vfs_file *f = &t->fds[fd];
    if (f->kind != FD_VNODE || !f->node)
        return (uint64_t)-ENODEV;
    return (uint64_t)vfs_mmap(f->node, off, virt, len, 0);
}

#ifndef EPIPE
#define EPIPE 32
#endif
#ifndef EINTR
#define EINTR 4
#endif
/* Bounded pipe capacity: writers block at the cap (backpressure)
   instead of growing the buffer without limit — an infinite writer
   (cat /dev/urandom) previously OOMed the kernel instead of
   throttling to the reader's drain rate. */
#define PIPE_MAX_CAP (64 * 1024)

static uint64_t sys_write_pipe(struct vfs_file *f, const char *s, size_t len)
{
    if (f->node->type != VFS_PIPE_W)
        return (uint64_t)-EBADF;
    struct pipe *p = (struct pipe *)f->node->priv;
    if (len == 0)
        return 0;
    size_t total = 0;
    for (;;)
    {
        struct thread *me = sched_current();
        if (me && (me->sig_pending & ~me->sig_mask))
        {
            /* EINTR: unregister as pipe writer before returning, or a
               later drain wakes this thread after it has exited. */
            unsigned long pf = spin_lock_irq(&p->lock);
            if (p->wait_writer == me)
                p->wait_writer = 0;
            spin_unlock_irq(&p->lock, pf);
            return total ? (uint64_t)total : (uint64_t)-EINTR;
        }
        unsigned long pf = spin_lock_irq(&p->lock);
        if (p->nreaders == 0)
        {
            if (p->wait_writer == me)
                p->wait_writer = 0;
            spin_unlock_irq(&p->lock, pf);
            return total ? (uint64_t)total : (uint64_t)-EPIPE;
        }
        if (p->count < PIPE_MAX_CAP)
        {
            if (p->count + len > p->cap)
            {
                size_t ncap = p->cap ? p->cap : 256;
                while (ncap < p->count + len && ncap < PIPE_MAX_CAP) ncap *= 2;
                if (ncap > PIPE_MAX_CAP) ncap = PIPE_MAX_CAP;
                if (ncap > p->cap)
                {
                    uint8_t *nb = kmalloc(ncap);
                    if (!nb)
                    {
                        spin_unlock_irq(&p->lock, pf);
                        return total ? (uint64_t)total : 0;
                    }
                    for (size_t i = 0; i < p->count; i++) nb[i] = p->buf[i];
                    kfree(p->buf);
                    p->buf = nb;
                    p->cap = ncap;
                }
            }
            size_t space = p->cap - p->count;
            size_t n = len - total < space ? len - total : space;
            for (size_t i = 0; i < n; i++)
                p->buf[p->count++] = (uint8_t)s[total + i];
            total += n;
            struct thread *wr = p->wait_reader;
            p->wait_reader = 0;
            spin_unlock_irq(&p->lock, pf);
            if (wr)
                sched_wake(wr);
            if (total >= len)
                return total;
            continue; /* filled the pipe; block below on next pass */
        }
        /* Full: block until a reader drains space (or closes). */
        p->wait_writer = sched_current();
        if (p->wait_writer)
            p->wait_writer->blocked_on = "pipe-write";
        sched_prepare_block();
        spin_unlock_irq(&p->lock, pf);
        sched_suspend_preblocked();
    }
}

static uint64_t sys_read(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    int fd = (int)a1;
    char *buf = (char *)a2;
    size_t len = (size_t)a3;
    if (len && !user_range_ok((uint64_t)buf, len, 1))
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    if (fd < 0 || fd >= MAX_FD || !t->fds[fd].used)
        return (uint64_t)-EBADF;
    struct vfs_file *f = &t->fds[fd];
    if (f->kind == FD_CONSOLE_OUT)
        return (uint64_t)-EBADF;
    if (f->kind == FD_TTY_IN)
    {
        size_t got = 0;
        while (got < len)
        {
            char c;
            int r = tty_read_char_blocked(&c);
            if (r < 0)
            {
                /* Ctrl-C / signal interrupted the read. Return what we got;
                   the syscall dispatcher will deliver the signal. */
                if (got == 0)
                    return (uint64_t)(size_t)r;
                break;
            }
            buf[got++] = c;
        }
        return got;
    }
    if (f->kind == FD_PIPE)
    {
        if (f->node->type != VFS_PIPE_R)
            return (uint64_t)-EBADF;
        struct pipe *p = (struct pipe *)f->node->priv;
        for (;;)
        {
            struct thread *me = sched_current();
            if (me && (me->sig_pending & ~me->sig_mask))
            {
                /* EINTR: unregister as pipe reader before returning. */
                unsigned long pf = spin_lock_irq(&p->lock);
                if (p->wait_reader == me)
                    p->wait_reader = 0;
                spin_unlock_irq(&p->lock, pf);
                return (uint64_t)-EINTR;
            }
            unsigned long pf = spin_lock_irq(&p->lock);
            if (p->count == 0)
            {
                if (f->flags & O_NONBLOCK)
                {
                    spin_unlock_irq(&p->lock, pf);
                    return (uint64_t)-EAGAIN;
                }
                if (p->nwriters == 0)
                {
                    if (p->wait_reader == me)
                        p->wait_reader = 0;
                    spin_unlock_irq(&p->lock, pf);
                    return 0; /* EOF */
                }
                p->wait_reader = sched_current();
                if (p->wait_reader)
                    p->wait_reader->blocked_on = "pipe-read";
                sched_prepare_block();
                spin_unlock_irq(&p->lock, pf);
                sched_suspend_preblocked();
                continue;
            }
            size_t r = (len < p->count) ? len : p->count;
            for (size_t i = 0; i < r; i++)
                buf[i] = p->buf[i];
            for (size_t i = 0; i + r < p->count; i++)
                p->buf[i] = p->buf[i + r];
            p->count -= r;
            struct thread *ww = p->wait_writer; /* space freed below */
            p->wait_writer = 0;
            spin_unlock_irq(&p->lock, pf);
            if (ww)
                sched_wake(ww);
            return r;
        }
    }
    /* Pseudoterminal ends */
    if (f->priv && PTY_PRIV_IS((uintptr_t)f->priv))
    {
        int idx = PTY_PRIV_INDEX((uintptr_t)f->priv);
        long r = PTY_PRIV_IS_MASTER((uintptr_t)f->priv)
                     ? pty_read_master(idx, buf, len, (f->flags & O_NONBLOCK) != 0)
                     : pty_read_slave(idx, buf, len, (f->flags & O_NONBLOCK) != 0);
        return (uint64_t)r;
    }
    /* AXW display protocol device */
    if (f->priv)
    {
        int ci = (int)(uintptr_t)f->priv - 1; /* 1-based -> 0-based */
        long r = axw_dev_read_conn(axw_dev_conn_at(ci), buf, len);
        return (uint64_t)r;
    }
    /* FD_VNODE */
    if (vfs_check_perms(f->node, VFS_MAY_READ) != 0)
        return (uint64_t)-EACCES;
    size_t r = vfs_read(f->node, f->off, buf, len);
    f->off += r;
    return r;
}

static int copy_path(uint64_t uptr, char *buf, size_t max)
{
    long n = copy_user_str(uptr, buf, max);
    if (n < 0)
        return 0;
    return (int)n;
}

#define EXEC_MAX_ARGS 32
#define EXEC_MAX_ENVS 32
#define EXEC_STR_MAX  256

static int copy_user_vec(char *const *uvec, int max, char store[][EXEC_STR_MAX],
                         char **out)
{
    if (!uvec)
        return 0;
    int count = 0;
    while (count < max)
    {
        uint64_t pp = (uint64_t)uvec + (uint64_t)count * sizeof(char *);
        if (!user_range_ok(pp, sizeof(char *), 0))
            return -1;
        uint64_t us = *(volatile uint64_t *)(uintptr_t)pp;
        if (!us)
            break;
        if (copy_user_str(us, store[count], EXEC_STR_MAX) < 0)
            return -1;
        out[count] = store[count];
        count++;
    }
    return count;
}

static int read_exec_file(const char *path, const char *cwd,
                          uint8_t **out_buf, size_t *out_size,
                          uid_t *out_uid, uint16_t *out_mode)
{
    struct vnode *n = vfs_lookup(path, cwd);
    if (!n || n->type != VFS_FILE)
    {
        if (n) vfs_release(n);
        return -ENOENT;
    }
    if (vfs_check_perms(n, VFS_MAY_EXEC) != 0)
    {
        vfs_release(n);
        return -EACCES;
    }
    if (out_uid)  *out_uid  = n->v_uid;
    if (out_mode) *out_mode = n->v_mode;
    size_t sz = n->size;
    if (sz == 0)
    {
        vfs_release(n);
        return -EIO;
    }
    uint8_t *buf = kmalloc(sz);
    if (!buf)
    {
        vfs_release(n);
        return -ENOMEM;
    }
    size_t done = 0;
    while (done < sz)
    {
        size_t r = vfs_read(n, done, buf + done, sz - done);
        if (r == 0) break;
        done += r;
    }
    vfs_release(n);
    if (done != sz)
    {
        kfree(buf);
        return -EIO;
    }
    *out_buf = buf;
    *out_size = sz;
    return 0;
}

/* Collapse "." and ".." textually (mirrors vfs.c absolutize) so the
   stored cwd stays canonical: `cd ..` must land on the parent path. */
static void normalize_dots(char *abs, size_t outsz)
{
    char tmp[1024];
    size_t olen = 0;
    if (outsz > sizeof(tmp))
        outsz = sizeof(tmp);
    tmp[olen++] = '/';
    size_t i = 0;
    while (abs[i] && i < outsz - 1)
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
        for (size_t k = 0; k < len && olen < outsz - 1; k++)
            tmp[olen++] = abs[start + k];
        if (abs[i] == '/' && olen < outsz - 1)
            tmp[olen++] = '/';
    }
    while (olen > 1 && tmp[olen - 1] == '/')
        olen--;
    tmp[olen] = 0;
    size_t o = 0;
    while (tmp[o] && o < outsz - 1)
    {
        abs[o] = tmp[o];
        o++;
    }
    abs[o] = 0;
}

static void make_abs(const char *path, const char *cwd, char *out, size_t outsz)
{
    if (path[0] == '/')
    {
        size_t l = 0;
        while (path[l] && l < outsz - 1) { out[l] = path[l]; l++; }
        out[l] = 0;
    }
    else
    {
        size_t l = 0;
        while (cwd[l] && l < outsz - 1) { out[l] = cwd[l]; l++; }
        if (l > 0 && out[l - 1] != '/')
        {
            if (l < outsz - 1) { out[l] = '/'; l++; }
        }
        out[l] = 0;
        size_t k = 0;
        while (path[k] && l < outsz - 1) { out[l] = path[k]; l++; k++; }
        out[l] = 0;
    }
    size_t len = 0;
    while (out[len]) len++;
    if (len > 1 && out[len - 1] == '/')
        out[len - 1] = 0;
    vfs_apply_aliases(out);
    normalize_dots(out, outsz);
}

static uint64_t sys_open(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    int flags = (int)a2;
    vfs_ensure_proc();
    struct thread *t = sched_current();

    /* DRM access control: only the system role may open the raw DRM
       device (/dev/dri/card0, /devices/card0, /devices/dri0).
       Regular users reach the desktop through the display server, never
       raw hardware. */
    if (strncmp(path, "/dev/dri/card0", 14) == 0 ||
        strcmp(path, "/devices/card0") == 0 ||
        strcmp(path, "/devices/dri0") == 0)
    {
        if (!t || t->role != ROLE_SYSTEM)
            return (uint64_t)-EACCES;
    }
    if (strncmp(path, "/dev/dri/card0", 14) == 0)
    {
        /* Translate /dev/dri/card0 → /Devices/card0 for devfs lookup. */
        __builtin_memcpy(path, "/Devices/card0", 15);
    }

    struct vnode *n = vfs_lookup(path, t->cwd);
    if (n && n->type == VFS_FIFO)
    {
        struct pipe *p = (struct pipe *)n->priv;
        if (!p) { vfs_release(n); return (uint64_t)-EBADF; }
        int is_write = (flags & O_WRONLY) ? 1 : 0;
        struct vnode *end = kmalloc(sizeof(struct vnode));
        if (!end) { vfs_release(n); return (uint64_t)-ENOMEM; }
        memset(end, 0, sizeof(*end));
        end->type = is_write ? VFS_PIPE_W : VFS_PIPE_R;
        end->priv = p;
        end->refcount = 1;
        {
            unsigned long pf = spin_lock_irq(&p->lock);
            if (is_write) p->nwriters++; else p->nreaders++;
            spin_unlock_irq(&p->lock, pf);
        }
        vfs_release(n);
        int fd = fd_alloc(t);
        if (fd < 0)
        {
            {
                unsigned long pf = spin_lock_irq(&p->lock);
                if (is_write) p->nwriters--; else p->nreaders--;
                spin_unlock_irq(&p->lock, pf);
            }
            kfree(end);
            return (uint64_t)-ENOMEM;
        }
        t->fds[fd].used = 1; t->fds[fd].kind = FD_PIPE;
        t->fds[fd].node = end; t->fds[fd].off = 0;
        t->fds[fd].flags = flags;
        return (uint64_t)fd;
    }
    if (n)
    {
        if (n->type == VFS_DIR)
        {
            vfs_release(n);
            return (uint64_t)-EISDIR;
        }
        /* POSIX: validate the requested access mode against the file's mode
           at open time (issue #28/#32: read/write permissions used to be
           unchecked for opened FDs). */
        if (!(flags & O_WRONLY) && vfs_check_perms(n, VFS_MAY_READ) != 0)
        {
            vfs_release(n);
            return (uint64_t)-EACCES;
        }
        if ((flags & (O_WRONLY | O_RDWR)) &&
            vfs_check_perms(n, VFS_MAY_WRITE) != 0)
        {
            vfs_release(n);
            return (uint64_t)-EACCES;
        }
        /* O_TRUNC modifies the file: require write permission even
           for O_RDONLY opens (previously the write check only ran
           for O_WRONLY|O_RDWR, so read-only open + O_TRUNC truncated
           ramfs/AXFS2 files with only MAY_READ). */
        if ((flags & O_TRUNC) && vfs_check_perms(n, VFS_MAY_WRITE) != 0)
        {
            vfs_release(n);
            return (uint64_t)-EACCES;
        }
        if (flags & O_TRUNC && vfs_truncate(n) != 0)
        {
            vfs_release(n);
            return (uint64_t)-EINVAL;
        }
    }
    else
    {
        if (!(flags & O_CREAT))
            return (uint64_t)-ENOENT;
        int cr = vfs_create(path, VFS_FILE, t->cwd);
        if (cr != 0)
            return (uint64_t)(cr < 0 ? cr : -EACCES);
        n = vfs_lookup(path, t->cwd);
        if (!n)
            return (uint64_t)-EIO;
    }

    int fd = fd_alloc(t);
    if (fd < 0)
    {
        vfs_release(n);
        return (uint64_t)-ENOMEM;
    }
    t->fds[fd].used = 1;
    t->fds[fd].kind = FD_VNODE;
    t->fds[fd].node = n;
    t->fds[fd].off = (flags & O_APPEND) ? n->size : 0;
    t->fds[fd].flags = flags;
    /* AXW display protocol: create a per-open connection for /devices/axw0.
       Only devfs vnodes carry a dev_node* in priv; other filesystems store
       inode/cluster numbers there (axfs2, axiomefs, fat32) which must never
       be dereferenced as pointers. */
    if (n->priv && n->sb && n->sb->fs_type == FS_DEV)
    {
        struct dev_node *dn = (struct dev_node *)n->priv;
        if (dn->dev && dn->dev->type == DEV_CHAR &&
            dn->dev->major == 229 && dn->dev->minor == 0)
        {
            int ci = axw_dev_open_conn(t->pid, t->role == ROLE_SYSTEM);
            if (ci >= 0)
                t->fds[fd].priv = (void *)(uintptr_t)(ci + 1); /* 1-based */
        }
        else if (dn->dev && dn->dev->type == DEV_CHAR &&
                 dn->dev->major == PTY_MAJOR &&
                 (strncmp(dn->dev->name, "ptmx", 4) == 0 ||
                  strncmp(dn->dev->name, "pts", 3) == 0))
        {
            /* Pseudoterminal: ptmx (minor 0) claims a slot as master;
               ptsN (minors 1..N) opens that slot's slave end. */
            if (dn->dev->minor == 0)
            {
                int idx = pty_alloc_master();
                if (idx < 0)
                {
                    t->fds[fd].used = 0;
                    t->fds[fd].kind = FD_FREE;
                    vfs_release(n);
                    return (uint64_t)-ENOMEM;
                }
                t->fds[fd].priv = (void *)(uintptr_t)PTY_PRIV_ENCODE(1, idx);
            }
            else
            {
                int idx = (int)dn->dev->minor - 1;
                if (idx < 0 || idx >= PTY_MAX_SLOTS || pty_open_slave(idx) < 0)
                {
                    t->fds[fd].used = 0;
                    t->fds[fd].kind = FD_FREE;
                    vfs_release(n);
                    return (uint64_t)-ENODEV;
                }
                t->fds[fd].priv = (void *)(uintptr_t)PTY_PRIV_ENCODE(0, idx);
            }
        }
    }
    return (uint64_t)fd;
}

static uint64_t sys_close(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    int fd = (int)a1;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    if (fd < 0 || fd >= MAX_FD || !t->fds[fd].used)
        return (uint64_t)-EBADF;
    if (t->fds[fd].kind == FD_PIPE)
    {
        struct vnode *n = t->fds[fd].node;
        struct pipe *p = (struct pipe *)n->priv;
        struct thread *wake_t = 0;
        struct thread *wake_w = 0;
        int do_free = 0;
        {
            unsigned long pf = spin_lock_irq(&p->lock);
            if (n->type == VFS_PIPE_R) p->nreaders--;
            else p->nwriters--;
            int both_zero = (p->nreaders == 0 && p->nwriters == 0);
            if (p->shared)
            {
                if (p->dead && both_zero)
                    do_free = 1;
            }
            else if (both_zero)
            {
                do_free = 1;
            }
            else if (p->wait_reader)
            {
                wake_t = p->wait_reader;
                p->wait_reader = 0;
            }
            if (!do_free && p->nreaders == 0 && p->wait_writer)
            {
                wake_w = p->wait_writer; /* writer now sees EPIPE */
                p->wait_writer = 0;
            }
            spin_unlock_irq(&p->lock, pf);
        }
        if (n->refcount > 0) n->refcount--;
        if (n->refcount == 0) kfree(n);
        if (do_free)
        {
            if (p->buf) kfree(p->buf);
            kfree(p);
        }
        else
        {
            if (wake_t)
                sched_wake(wake_t);
            if (wake_w)
                sched_wake(wake_w);
        }
        t->fds[fd].used = 0;
        t->fds[fd].kind = FD_FREE;
        t->fds[fd].node = 0;
        t->fds[fd].off = 0;
        return 0;
    }
    if (t->fds[fd].kind == FD_SOCKET)
    {
        sock_release_entry((int)(uintptr_t)t->fds[fd].priv - 1);
    }
    else if (t->fds[fd].kind == FD_VNODE)
    {
        /* AXW/PTY: release per-open state if this fd carried any. */
        if (t->fds[fd].priv)
        {
            uintptr_t pv = (uintptr_t)t->fds[fd].priv;
            if (PTY_PRIV_IS(pv))
            {
                int idx = PTY_PRIV_INDEX(pv);
                if (PTY_PRIV_IS_MASTER(pv))
                    pty_close_master(idx);
                else
                    pty_close_slave(idx);
            }
            else
            {
                int ci = (int)pv - 1; /* 1-based */
                axw_dev_close_conn(ci);
            }
            t->fds[fd].priv = 0;
        }
        vfs_release(t->fds[fd].node);
    }
    t->fds[fd].used = 0;
    t->fds[fd].kind = FD_FREE;
    t->fds[fd].node = 0;
    t->fds[fd].off = 0;
    t->fds[fd].priv = 0;
    return 0;
}

static uint64_t sys_mkdir(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    /* Check if it already exists */
    struct vnode *n = vfs_lookup(path, t->cwd);
    if (n) { vfs_release(n); return (uint64_t)-EEXIST; }
    int cr = vfs_create(path, VFS_DIR, t->cwd);
    if (cr != 0)
        return (uint64_t)(cr < 0 ? cr : -EACCES);
    return 0;
}

static uint64_t sys_unlink(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    /* Check existence and type first (no-follow: unlink removes the
       link itself, not its target) */
    struct vnode *n = vfs_lookup_ex(path, t->cwd, 0);
    if (!n)
        return (uint64_t)-ENOENT;
    if (n->type == VFS_DIR)
    {
        vfs_release(n);
        return (uint64_t)-EISDIR;
    }
    vfs_release(n);
    int rr = vfs_remove(path, t->cwd);
    if (rr != 0)
        return (uint64_t)(rr < 0 ? rr : -EACCES);
    return 0;
}

/* Verify a username/password pair against the kernel user database (issue
   #32: the libc sys_authenticate used to be an unused -1 stub). Returns the
   user's uid on success, -1 on bad credentials. */
static uint64_t sys_authenticate(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    char user[64], pass[128];
    if (copy_user_str(a1, user, sizeof(user)) < 0)
        return (uint64_t)-EFAULT;
    if (copy_user_str(a2, pass, sizeof(pass)) < 0)
        return (uint64_t)-EFAULT;
    return (uint64_t)security_authenticate(user, pass);
}

static uint64_t sys_rmdir(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    struct vnode *n = vfs_lookup_ex(path, t->cwd, 0);
    if (!n)
        return (uint64_t)-ENOENT;
    if (n->type != VFS_DIR)
    {
        vfs_release(n);
        return (uint64_t)-ENOTDIR;
    }
    /* Only an empty directory may be removed (issue #31: rm -r).
       The fs-level list includes "." and ".." (matching userspace readdir),
       so skip those when checking for remaining children. */
    struct vfs_dirent ents[8];
    long cnt = vfs_list(path, t->cwd, ents, 8);
    vfs_release(n);
    if (cnt < 0)
        return (uint64_t)-EIO;
    for (long i = 0; i < cnt; i++)
    {
        const char *nm = ents[i].name;
        if (nm[0] == '.' && (nm[1] == 0 || (nm[1] == '.' && nm[2] == 0)))
            continue;
        return (uint64_t)-ENOTEMPTY;
    }
    int rr = vfs_remove(path, t->cwd);
    if (rr != 0)
        return (uint64_t)(rr < 0 ? rr : -EACCES);
    return 0;
}

static uint64_t sys_readdir(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    struct vfs_dirent *uents = (struct vfs_dirent *)a2;
    int max = (int)a3;
    if (max < 0)
        return (uint64_t)-EINVAL;
    vfs_ensure_proc();
    struct thread *t = sched_current();

    /* Verify the path exists and is a directory */
    struct vnode *dn = vfs_lookup(path, t->cwd);
    if (!dn)
        return (uint64_t)-ENOENT;
    if (dn->type != VFS_DIR)
    {
        vfs_release(dn);
        return (uint64_t)-ENOTDIR;
    }
    vfs_release(dn);

    int cap = max;
    if (cap < 1) cap = 1;
    if (cap > 1024) cap = 1024;
    struct vfs_dirent *kbuf = kmalloc(sizeof(struct vfs_dirent) * cap);
    if (!kbuf)
        return (uint64_t)-ENOMEM;    int count = vfs_list(path, t->cwd, kbuf, cap);    if (count < 0)
    {
        kfree(kbuf);
        return (uint64_t)-EIO;
    }
    int tocopy = count;
    if (tocopy > max) tocopy = max;
    if (tocopy > cap) tocopy = cap;
    if (tocopy > 0)
    {
        long r = copy_to_user(uents, kbuf,
                              (size_t)tocopy * sizeof(struct vfs_dirent));
        if (r < 0)
        {
            kfree(kbuf);
            return (uint64_t)r;
        }
    }
    kfree(kbuf);
    return (uint64_t)count;
}

static uint64_t sys_chdir(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    struct vnode *n = vfs_lookup(path, t->cwd);
    if (!n)
        return (uint64_t)-ENOENT;
    if (n->type != VFS_DIR)
    {
        vfs_release(n);
        return (uint64_t)-ENOTDIR;
    }
    char abs[1024];
    make_abs(path, t->cwd, abs, sizeof(abs));
    int i = 0;
    while (abs[i] && i < 255) { t->cwd[i] = abs[i]; i++; }
    t->cwd[i] = 0;
    vfs_release(n);
    return 0;
}

static uint64_t sys_getcwd(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    char *ubuf = (char *)a1;
    size_t sz = (size_t)a2;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    size_t l = 0;
    while (t->cwd[l]) l++;
    if (sz < l + 1)
        return (uint64_t)-EINVAL;
    return (uint64_t)copy_to_user(ubuf, t->cwd, l + 1);
}

/* Fill the userspace stat layout from a vnode (shared by fstat/stat/lstat). */
static void fill_stat(struct vnode *n, struct stat *st)
{
    memset(st, 0, sizeof(*st));
    st->st_dev = n->sb ? (uint64_t)(uint32_t)n->sb->fs_type : 0;
    st->st_ino = n->v_ino ? n->v_ino : (uint64_t)(uint32_t)(uintptr_t)n->priv;
    uint32_t typebits = S_IFREG;
    if (n->type == VFS_DIR)
        typebits = S_IFDIR;
    else if (n->type == VFS_SYMLINK)
        typebits = S_IFLNK;
    else if (n->type == VFS_FIFO)
        typebits = S_IFIFO;
    st->st_mode = typebits | (uint32_t)(n->v_mode & 07777);
    st->st_nlink = n->v_nlink ? n->v_nlink : 1;
    st->st_uid = (uint32_t)n->v_uid;
    st->st_gid = (uint32_t)n->v_gid;
    st->st_size = (uint64_t)n->size;
    st->st_atime = n->v_atime;
    st->st_mtime = n->v_mtime;
    st->st_ctime = n->v_ctime;
    if (typebits == S_IFLNK)
        st->st_mode = S_IFLNK | 0777;
}

static uint64_t sys_fstat(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    int fd = (int)a1;
    struct stat *ust = (struct stat *)a2;
    if (!ust)
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    if (fd < 0 || fd >= MAX_FD || !t->fds[fd].used)
        return (uint64_t)-EBADF;
    struct vfs_file *f = &t->fds[fd];
    if (f->kind != FD_VNODE || !f->node)
        return (uint64_t)-EBADF;
    struct stat st;
    fill_stat(f->node, &st);
    return (uint64_t)copy_to_user(ust, &st, sizeof(st));
}

/* Path-based stat() (issue #28). Unlike the stat() helper in libc, this does
   not require opening the file first, so it works on directories and on
   files that cannot be opened read-only. */
static uint64_t sys_stat(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    struct stat *ust = (struct stat *)a2;
    if (!ust)
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    struct vnode *n = vfs_lookup(path, t->cwd);
    if (!n)
        return (uint64_t)-ENOENT;
    /* POSIX stat needs no read permission on the file itself (the old
       MAY_READ gate made stat(2) fail on mode-000 files). */
    struct stat st;
    fill_stat(n, &st);
    vfs_release(n);
    return (uint64_t)copy_to_user(ust, &st, sizeof(st));
}

/* lstat: like stat but a trailing symlink is described itself. */
static uint64_t sys_lstat(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    struct stat *ust = (struct stat *)a2;
    if (!ust)
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    struct vnode *n = vfs_lookup_ex(path, t ? t->cwd : "/", 0);
    if (!n)
        return (uint64_t)-ENOENT;
    struct stat st;
    fill_stat(n, &st);
    vfs_release(n);
    return (uint64_t)copy_to_user(ust, &st, sizeof(st));
}

/* Take an extra reference on an fd's per-open priv state (PTY slot or
 * axw connection) for dup/dup2 copies. Mirrors thread_ref_fd() in
 * sched.c, with the axw case gated on the actual axw device node so
 * regular-file priv words (inode numbers) are never mistaken for
 * connection indices. */
static void fd_priv_ref(struct vfs_file *f)
{
    uintptr_t pv;
    if (!f || f->kind != FD_VNODE || !f->priv)
        return;
    pv = (uintptr_t)f->priv;
    if (PTY_PRIV_IS(pv))
    {
        pty_ref(PTY_PRIV_INDEX(pv), PTY_PRIV_IS_MASTER(pv));
        return;
    }
    if (f->node && f->node->priv && f->node->sb &&
        f->node->sb->fs_type == FS_DEV)
    {
        struct dev_node *dn = (struct dev_node *)f->node->priv;
        if (dn->dev && dn->dev->type == DEV_CHAR &&
            dn->dev->major == 229 && dn->dev->minor == 0)
            axw_dev_ref_conn((int)pv - 1);
    }
}

static uint64_t sys_dup2(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    int oldfd = (int)a1;
    int newfd = (int)a2;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    if (oldfd < 0 || oldfd >= MAX_FD || !t->fds[oldfd].used)
        return (uint64_t)-EBADF;
    if (newfd < 0 || newfd >= MAX_FD)
        return (uint64_t)-EBADF;
    if (oldfd == newfd)
        return (uint64_t)newfd;
    if (t->fds[newfd].used)
    {
        uint64_t r = sys_close((uint64_t)newfd, 0, 0, 0, 0, 0);
        if (r == (uint64_t)-1)
            return r;
    }
    struct vfs_file *o = &t->fds[oldfd];
    struct vfs_file *n = &t->fds[newfd];
    n->used = 1;
    n->kind = o->kind;
    n->node = o->node;
    n->off = o->off;
    n->flags = o->flags & ~(uint32_t)O_CLOEXEC;   /* dup2/dup clear CLOEXEC */
    n->priv = o->priv; /* per-open state (PTY slot / axw conn): without
                          this dup2'd stdio loses device routing entirely */
    if (o->kind == FD_SOCKET)
    {
        sock_ref_entry((int)(uintptr_t)o->priv - 1);
    }
    else if (o->kind == FD_VNODE && o->node)
    {
        o->node->refcount++;
        fd_priv_ref(o);
    }
    else if (o->kind == FD_PIPE && o->node)
    {
        struct pipe *p = (struct pipe *)o->node->priv;
        {
            unsigned long pf = spin_lock_irq(&p->lock);
            if (o->node->type == VFS_PIPE_R) p->nreaders++;
            else p->nwriters++;
            spin_unlock_irq(&p->lock, pf);
        }
        o->node->refcount++;
    }
    return (uint64_t)newfd;
}

static uint64_t sys_pipe(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    int *ufds = (int *)a1;
    if (!user_range_ok((uint64_t)ufds, 2 * sizeof(int), 1))
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    struct pipe *p = kmalloc(sizeof(*p));
    if (!p) return (uint64_t)-ENOMEM;
    /* kmalloc does not zero slab objects: without this the lock word
       keeps the slab free-list link and the first spin_lock on the pipe
       wedges forever (first pipe from a fresh zero page only worked by
       luck). */
    memset(p, 0, sizeof(*p));
    p->buf = kmalloc(256);
    if (!p->buf) { kfree(p); return (uint64_t)-ENOMEM; }
    p->cap = 256;
    p->count = 0;
    p->nreaders = 1;
    p->nwriters = 1;
    p->wait_reader = 0;
    p->shared = 0;
    p->dead = 0;

    struct vnode *r = kmalloc(sizeof(struct vnode));
    struct vnode *w = kmalloc(sizeof(struct vnode));
    if (!r || !w) { kfree(p->buf); kfree(p); kfree(r); kfree(w); return (uint64_t)-ENOMEM; }
    memset(r, 0, sizeof(*r));
    memset(w, 0, sizeof(*w));
    r->type = VFS_PIPE_R; r->priv = p; r->refcount = 1;
    w->type = VFS_PIPE_W; w->priv = p; w->refcount = 1;

    int rfd = fd_alloc(t);
    if (rfd < 0) { kfree(p->buf); kfree(p); kfree(r); kfree(w); return (uint64_t)-ENOMEM; }
    t->fds[rfd].used = 1;
    int wfd = fd_alloc(t);
    if (wfd < 0) { t->fds[rfd].used = 0; kfree(p->buf); kfree(p); kfree(r); kfree(w); return (uint64_t)-ENOMEM; }
    t->fds[rfd].kind = FD_PIPE; t->fds[rfd].node = r; t->fds[rfd].off = 0;
    t->fds[rfd].flags = O_CLOEXEC;
    t->fds[wfd].used = 1; t->fds[wfd].kind = FD_PIPE; t->fds[wfd].node = w; t->fds[wfd].off = 0;
    t->fds[wfd].flags = O_CLOEXEC;

    ufds[0] = rfd;
    ufds[1] = wfd;
    return 0;
}

static uint64_t sys_mkfifo(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    struct vnode *n = vfs_lookup(path, t->cwd);
    if (n) { vfs_release(n); return (uint64_t)-EEXIST; }
    int cr = vfs_create(path, VFS_FIFO, t->cwd);
    if (cr != 0)
        return (uint64_t)(cr < 0 ? cr : -EACCES);
    return 0;
}

static uint64_t sys_drv_rescan(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1; (void)a2; (void)a3; (void)a4; (void)a5;
    if (!sec_check_cap(sched_current(), CAP_DRIVER))
        return (uint64_t)-EPERM;
    driver_rescan();
    return 0;
}

static uint64_t sys_mount(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    int fstype = (int)a1;
    char mp[1024];
    if (copy_path(a2, mp, sizeof(mp)) == 0)
        return (uint64_t)-EINVAL;
    int dev = (int)a3;
    vfs_ensure_proc();
    if (!sec_check_cap(sched_current(), CAP_MOUNT))
        return (uint64_t)-EPERM;
    if (fstype == FS_RAMFS)
        return (uint64_t)vfs_mount_ramfs(mp);
    if (fstype == FS_FAT32)
    {
        int bus = (dev >> 16) & 0xFF;
        int drive = (dev >> 8) & 0xFF;
        int part = dev & 0xFF;
        return (uint64_t)fat32_mount_part(bus, drive, part, mp);
    }
    if (fstype == FS_AXIOMEFS)
    {
        int bus = (dev >> 16) & 0xFF;
        int drive = (dev >> 8) & 0xFF;
        int part = dev & 0xFF;
        return (uint64_t)axiomefs_mount_part(bus, drive, part, mp);
    }
    if (fstype == FS_AXFS2)
    {
        int bus = (dev >> 16) & 0xFF;
        int drive = (dev >> 8) & 0xFF;
        int part = dev & 0xFF;
        return (uint64_t)axfs2_mount_part(bus, drive, part, mp);
    }
    return (uint64_t)-EINVAL;
}

static uint64_t sys_umount(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    char mp[1024];
    if (copy_path(a1, mp, sizeof(mp)) == 0)
        return (uint64_t)-EINVAL;
    vfs_ensure_proc();
    if (!sec_check_cap(sched_current(), CAP_UMOUNT))
        return (uint64_t)-EPERM;
    return (uint64_t)vfs_umount(mp);
}

void vfs_ensure_proc(void)
{
    struct thread *t = sched_current();
    if (!t)
        return;
    if (t->fds[0].used && t->fds[1].used && t->fds[2].used)
    {
        if (t->cwd[0] == 0) { t->cwd[0] = '/'; t->cwd[1] = 0; }
        return;
    }
    t->fds[0].used = 1; t->fds[0].kind = FD_TTY_IN;      t->fds[0].node = 0; t->fds[0].off = 0;
    t->fds[1].used = 1; t->fds[1].kind = FD_CONSOLE_OUT; t->fds[1].node = 0; t->fds[1].off = 0;
    t->fds[2].used = 1; t->fds[2].kind = FD_CONSOLE_OUT; t->fds[2].node = 0; t->fds[2].off = 0;
    if (t->cwd[0] == 0) { t->cwd[0] = '/'; t->cwd[1] = 0; }
}

static int try_exec_path(const char *path, int argc, char **argv)
{
    /* spawn_cmd is the path init/login/sh use to launch programs;
       execve checks MAY_EXEC in read_exec_file, this path did not
       (mode-000 ELFs ran). Check execute permission here too. */
    {
        struct thread *t = sched_current();
        struct vnode *n = 0;
        /* Brief retry on lookup miss: early-boot spawns on SMP
           occasionally race the rootfs mount/cache warmup and miss a
           file that vfs_read_file (from "/") would find a moment
           later; a single-shot spawn failure here is user-visible
           (e.g. the display server never starting). */
        for (int attempt = 0; attempt < 3 && !n; attempt++)
        {
            n = vfs_lookup(path, t ? t->cwd : "/");
            if (!n)
                sched_yield();
        }
        if (!n)
            return -1;   /* not found: caller tries the next path */
        if (vfs_check_perms(n, VFS_MAY_EXEC) != 0)
        {
            vfs_release(n);
            printk("SPAWN: exec permission denied for '%s'\n", path);
            return -1;
        }
        vfs_release(n);
    }
    uint8_t *buf = 0;
    size_t sz = 0;
    if (vfs_read_file(path, &buf, &sz) != 0) {
        printk("SPAWN: read '%s' failed\n", path);
        return -1;
    }
    int pid = spawn_process_with_args(buf, sz, path, argc, argv);
    kfree(buf);
    return pid;
}

static uint64_t sys_execve(uint64_t a1, uint64_t a2, uint64_t a3,
                           uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EINVAL;

    char argv_store[EXEC_MAX_ARGS][EXEC_STR_MAX];
    char env_store[EXEC_MAX_ENVS][EXEC_STR_MAX];
    char *argv[EXEC_MAX_ARGS];
    char *envp[EXEC_MAX_ENVS];
    int argc = copy_user_vec((char *const *)a2, EXEC_MAX_ARGS, argv_store, argv);
    int envc = copy_user_vec((char *const *)a3, EXEC_MAX_ENVS, env_store, envp);

    if (argc < 0 || envc < 0)
        return (uint64_t)-EFAULT;

    if (argc == 0)
    {
        argv_store[0][0] = 0;
        size_t i = 0;
        while (path[i] && i < EXEC_STR_MAX - 1)
        {
            argv_store[0][i] = path[i];
            i++;
        }
        argv_store[0][i] = 0;
        argv[0] = argv_store[0];
        argc = 1;
    }

    vfs_ensure_proc();
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;

    uint8_t *buf = 0;
    size_t sz = 0;
    uid_t exec_uid = 0;
    uint16_t exec_mode = 0;
    int rce = read_exec_file(path, t->cwd, &buf, &sz, &exec_uid, &exec_mode);
    if (rce < 0)
        return (uint64_t)rce;

    struct mmu_root *mmu = vmm_new_user_root();
    if (!mmu)
    {
        kfree(buf);
        return (uint64_t)-ENOMEM;
    }
    uint64_t entry = 0;
    uint64_t stack_top = 0;
    uint64_t stack_base = 0;
    int rle = elf_load(mmu, buf, sz, &entry, &stack_top, &stack_base,
                       argc, argv, envc, envp);
    if (rle < 0)
    {
        vmm_free_root(mmu);
        kfree(buf);
        return (uint64_t)-EIO;
    }
    kfree(buf);
    t->brk = (stack_top + PAGE_SIZE - 1) & ~(uint64_t)(PAGE_SIZE - 1);

    /* Setuid executable: run with the file owner's effective uid and the
     * owner's role/capability set (uid 0 -> ROLE_ADMIN, bounded caps). This
     * is what makes a setuid-root `su` actually elevate a caller instead of
     * being a no-op. Non-setuid exec preserves the caller's context. */
    if (exec_mode & S_ISUID)
    {
        t->euid = exec_uid;
        t->suid = exec_uid;
        const struct user_entry *u = security_lookup_uid(exec_uid);
        if (u && exec_uid != 0)
            t->role = u->role;
        else
            t->role = posix_uid_to_role(exec_uid);
        t->caps_eff = t->caps_prm = t->caps_inh = role_caps[t->role];
        printk("SEC: pid %d setuid-exec -> euid=%u role=%d (mode %o)\n",
               t->pid, t->euid, t->role, exec_mode);
    }

    for (int i = 0; i < NSIG; i++)
    {
        if (t->sig_actions[i].sa_handler != SIG_IGN)
            t->sig_actions[i].sa_handler = SIG_DFL;
        t->sig_actions[i].sa_flags = 0;
        t->sig_actions[i].sa_restorer = 0;
        t->sig_actions[i].sa_mask = 0;
    }
    t->sig_pending = 0;

    if (sched_set_current_image(mmu, (void *)entry, (void *)stack_top,
                                cpu_current()->uregs.rflags, path) != 0)
    {
        vmm_free_root(mmu);
        return (uint64_t)-EPERM;
    }
    t->ustack_base = stack_base;
    t->ustack_top = stack_base + 256 * PAGE_SIZE;
    /* Close-on-exec descriptors do not survive into the new image. */
    for (int fd = 3; fd < MAX_FD; fd++)
        if (t->fds[fd].used && (t->fds[fd].flags & O_CLOEXEC))
            sys_close((uint64_t)fd, 0, 0, 0, 0, 0);
    return 0;
}

static const char *kpath_dirs[] = { "/", "/bin", "/Binaries", 0 };

static uint64_t sys_spawn_cmd(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    const char *u_cmd = (const char *)a1;
    size_t len = (size_t)a2;
    if (len > 255)
        len = 255;
    if (len && !user_range_ok((uint64_t)u_cmd, len, 0))
        return (uint64_t)-EFAULT;
    char cmd[256];
    for (size_t i = 0; i < len; i++)
        cmd[i] = u_cmd[i];
    cmd[len] = 0;

    char *argv[16];
    int argc = 0;
    char *p = cmd;
    while (*p && argc < 16)
    {
        while (*p == ' ' || *p == '\t')
            p++;
        if (!*p)
            break;
        argv[argc++] = p;
        while (*p && *p != ' ' && *p != '\t')
            p++;
        if (*p)
        {
            *p = 0;
            p++;
        }
    }
    if (argc == 0)
        return (uint64_t)-EINVAL;

    {
        const char *p = argv[0];
        int has_slash = 0;
        while (*p) { if (*p == '/') { has_slash = 1; break; } p++; }
        if (has_slash)
        {
            int pid = try_exec_path(argv[0], argc, argv);
            if (pid >= 0)
                return (uint64_t)pid;
            printk("SPAWN_CMD: cannot exec '%s'\n", argv[0]);
            return (uint64_t)-ENOENT;
        }
    }

    for (int d = 0; kpath_dirs[d]; d++)
    {
        size_t dl = strlen(kpath_dirs[d]);
        size_t nl = strlen(argv[0]);
        if (dl + 1 + nl >= 256)
            continue;
        char full[256];
        memcpy(full, kpath_dirs[d], dl);
        size_t p = dl;
        if (p > 0 && kpath_dirs[d][dl - 1] != '/')
            full[p++] = '/';
        memcpy(full + p, argv[0], nl + 1);
        int pid = try_exec_path(full, argc, argv);
        if (pid >= 0)
            return (uint64_t)pid;
    }

    printk("SPAWN_CMD: unknown program '%s'\n", argv[0]);
    return (uint64_t)-ENOENT;
}

static uint64_t sys_ps(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    struct proc_info *ubuf = (struct proc_info *)a1;
    int max = (int)a2;
    if (max > 64)
        max = 64;
    if (max <= 0 || !ubuf)
        return 0;
    
    struct proc_info kbuf[64];
    int n = sched_enum_procs(kbuf, max);
    if (n < 0) n = 0;
    
    if (n > 0)
    {
        long r = copy_to_user(ubuf, kbuf, (size_t)n * sizeof(struct proc_info));
        if (r < 0)
            return (uint64_t)r;
    }
    
    return (uint64_t)n;
}

/* ---- sockets (Phase 13) ---- */

static uint64_t sys_socket_create(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EINVAL;
    int entry;
    if (sock_create_entry((int)a1, (int)a2, &entry) != 0)
        return (uint64_t)-EINVAL;
    int fd = fd_alloc(t);
    if (fd < 0)
    {
        sock_release_entry(entry);
        return (uint64_t)-EMFILE;
    }
    t->fds[fd].used = 1;
    t->fds[fd].kind = FD_SOCKET;
    t->fds[fd].node = 0;
    t->fds[fd].off = 0;
    t->fds[fd].flags = 0;
    t->fds[fd].priv = (void *)(uintptr_t)(entry + 1);
    return (uint64_t)fd;
}

static uint64_t sys_socket_bind(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    int addrlen = (int)a3;
    if (addrlen < (int)sizeof(struct sockaddr_in))
        return (uint64_t)-EINVAL;
    struct sockaddr_in sin;
    if (copy_from_user(&sin, (const void *)a2, sizeof(sin)) < 0)
        return (uint64_t)-EFAULT;
    return (uint64_t)sock_bind((int)a1, (const struct sockaddr *)&sin, addrlen);
}

static uint64_t sys_socket_connect(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    int addrlen = (int)a3;
    if (addrlen < (int)sizeof(struct sockaddr_in))
        return (uint64_t)-EINVAL;
    struct sockaddr_in sin;
    if (copy_from_user(&sin, (const void *)a2, sizeof(sin)) < 0)
        return (uint64_t)-EFAULT;
    return (uint64_t)sock_connect((int)a1, (const struct sockaddr *)&sin, addrlen);
}

static uint64_t socket_send_common(uint64_t fd, uint64_t ubuf, uint64_t len_arg,
                                   uint64_t uaddr, uint64_t addrlen)
{
    size_t len = (size_t)len_arg;
    if (len && !user_range_ok(ubuf, len, 0))
        return (uint64_t)-EFAULT;

    struct sockaddr_in sin;
    const struct sockaddr *sa = 0;
    if (uaddr)
    {
        if ((int)addrlen < (int)sizeof(sin))
            return (uint64_t)-EINVAL;
        if (copy_from_user(&sin, (const void *)uaddr, sizeof(sin)) < 0)
            return (uint64_t)-EFAULT;
        sa = (const struct sockaddr *)&sin;
    }

    /* Bounce through a kernel buffer in chunks: passing the raw user
       pointer into tcp_send read it per-chunk across ACK waits (up to
       10 s), during which another thread could munmap/remap the range
       - kernel fault on a user VA or sending substituted pages. */
    if (len == 0)
        return (uint64_t)sock_sendto((int)fd, (const void *)ubuf, 0, sa,
                                    (int)addrlen);
    uint8_t *kbuf = kmalloc(16384);
    if (!kbuf)
        return (uint64_t)-ENOMEM;
    size_t done = 0;
    while (done < len)
    {
        size_t chunk = len - done;
        if (chunk > 16384)
            chunk = 16384;
        if (copy_from_user(kbuf, (const void *)(uintptr_t)(ubuf + done),
                           chunk) < 0)
        {
            kfree(kbuf);
            return done ? (uint64_t)done : (uint64_t)-EFAULT;
        }
        long r = sock_sendto((int)fd, kbuf, chunk, sa, (int)addrlen);
        if (r < 0)
        {
            kfree(kbuf);
            return done ? (uint64_t)done : (uint64_t)-EFAULT;
        }
        if (r == 0)
            r = (long)chunk;   /* UDP success reports 0 today */
        done += (size_t)r;
        if ((size_t)r < chunk)
            break;               /* short send */
    }
    kfree(kbuf);
    return (uint64_t)done;
}

static uint64_t sys_socket_send(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5; (void)a6;
    return socket_send_common(a1, a2, a3, 0, 0);
}

static uint64_t sys_socket_sendto(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a6;
    return socket_send_common(a1, a2, a3, a4, a5);
}

static uint64_t socket_recv_common(uint64_t fd, uint64_t ubuf, uint64_t max_arg,
                                   uint64_t uaddr, uint64_t uaddrlen)
{
    size_t max = (size_t)max_arg;
    if (max == 0)
        return 0;
    if (max > 65536)
        max = 65536;
    uint8_t *kbuf = kmalloc(max);
    if (!kbuf)
        return (uint64_t)-ENOMEM;

    struct sockaddr_in sin;
    int alen = (int)sizeof(sin);
    long got = sock_recvfrom((int)fd, kbuf, max,
                             uaddr ? (struct sockaddr *)&sin : 0,
                             uaddr ? &alen : 0);
    if (got < 0)
    {
        kfree(kbuf);
        return (uint64_t)-EBADF;
    }
    long r = copy_to_user((void *)ubuf, kbuf, (size_t)got);
    kfree(kbuf);
    if (r < 0)
        return (uint64_t)r;

    if (uaddr)
    {
        int ualen = 0;
        if (copy_from_user(&ualen, (const void *)uaddrlen, sizeof(ualen)) < 0)
            return (uint64_t)-EFAULT;
        if (ualen >= (int)sizeof(sin))
        {
            if (copy_to_user((void *)uaddr, &sin, sizeof(sin)) < 0)
                return (uint64_t)-EFAULT;
            if (copy_to_user((void *)uaddrlen, &alen, sizeof(alen)) < 0)
                return (uint64_t)-EFAULT;
        }
    }
    return (uint64_t)got;
}

static uint64_t sys_socket_recv(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5; (void)a6;
    return socket_recv_common(a1, a2, a3, 0, 0);
}

static uint64_t sys_socket_recvfrom(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a6;
    return socket_recv_common(a1, a2, a3, a4, a5);
}

static uint64_t sys_socket_shutdown(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5; (void)a6;
    return (uint64_t)sock_shutdown((int)a1, (int)a2);
}

static uint64_t sys_socket_getsockname(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5; (void)a6;
    int alen = 0;
    if (copy_from_user(&alen, (const void *)a3, sizeof(alen)) < 0)
        return (uint64_t)-EFAULT;
    struct sockaddr_in sin;
    if (sock_getsockname((int)a1, (struct sockaddr *)&sin, &alen) != 0)
        return (uint64_t)-EBADF;
    if (copy_to_user((void *)a2, &sin, sizeof(sin)) < 0)
        return (uint64_t)-EFAULT;
    if (copy_to_user((void *)a3, &alen, sizeof(alen)) < 0)
        return (uint64_t)-EFAULT;
    return 0;
}

static uint64_t sys_socket_close(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    return (uint64_t)sock_close((int)a1);
}

static uint64_t sys_socket_listen(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    return (uint64_t)sock_listen((int)a1);
}

static uint64_t sys_socket_accept(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    return (uint64_t)sock_accept((int)a1);
}

/* ---- DNS / ICMP services (Phase 13) ---- */

static uint64_t sys_ntp_sync(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a5; (void)a6;
    int64_t offset = 0;
    int r = ntp_sync((ip4_addr_t)a1, (uint16_t)a2, (uint32_t)a3, &offset);
    if (r != 0)
        return (uint64_t)-EIO;
    if (a4)
    {
        long cr = copy_to_user((void *)a4, &offset, sizeof(offset));
        if (cr < 0)
            return (uint64_t)cr;
    }
    return 0;
}

static uint64_t sys_dns_resolve(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    char name[256];
    long r = copy_user_str(a1, name, sizeof(name));
    if (r < 0)
        return (uint64_t)r;
    ip4_addr_t ip = 0;
    if (dns_resolve(netdev_up(), name, &ip) != 0)
        return (uint64_t)-EIO;
    if (a2)
    {
        r = copy_to_user((void *)a2, &ip, sizeof(ip));
        if (r < 0)
            return (uint64_t)r;
    }
    return 0;
}

static uint64_t sys_ping(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    uint32_t rtt = 0;
    int rc = icmp_echo((ip4_addr_t)(uint32_t)a1, (uint32_t)a2, &rtt);
    if (rc != 0)
        return (uint64_t)-EIO;
    if (a3)
    {
        long r2 = copy_to_user((void *)a3, &rtt, sizeof(rtt));
        if (r2 < 0)
            return (uint64_t)r2;
    }
    return 0;
}

static uint64_t sys_arp_resolve(uint64_t a1, uint64_t a2, uint64_t a3,
                                uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5; (void)a6;
    char name[16];
    long r = copy_user_str(a1, name, sizeof(name));
    if (r < 0)
        return (uint64_t)r;
    struct netdev *dev = netdev_find(name);
    if (!dev)
        return (uint64_t)-ENODEV;
    uint8_t mac[ETH_ALEN];
    if (arp_resolve(dev, (ip4_addr_t)(uint32_t)a2, mac) != 0)
        return (uint64_t)-EIO;
    if (a3)
    {
        r = copy_to_user((void *)(uintptr_t)a3, mac, ETH_ALEN);
        if (r < 0)
            return (uint64_t)r;
    }
    return 0;
}

static uint64_t sys_icmp_probe(uint64_t a1, uint64_t a2, uint64_t a3,
                               uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a6;
    ip4_addr_t src = 0;
    uint32_t rtt = 0;
    int rc = icmp_probe((ip4_addr_t)(uint32_t)a1, (uint8_t)a2,
                        (uint32_t)a3, &src, &rtt);
    if (rc < 0)
        return (uint64_t)-EIO;
    if (a4)
    {
        long cr = copy_to_user((void *)(uintptr_t)a4, &src, sizeof(src));
        if (cr < 0)
            return (uint64_t)cr;
    }
    if (a5)
    {
        long cr = copy_to_user((void *)(uintptr_t)a5, &rtt, sizeof(rtt));
        if (cr < 0)
            return (uint64_t)cr;
    }
    return (uint64_t)rc;
}

/* ---- signals (Phase 11) ---- */

static uint64_t sys_sigaction(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    int sig = (int)a1;
    const struct sigaction *act = (const struct sigaction *)a2;
    struct sigaction *oldact = (struct sigaction *)a3;
    if (sig <= 0 || sig >= NSIG)
        return (uint64_t)-EINVAL;
    if (sig == SIGKILL || sig == SIGSTOP)
        return (uint64_t)-EINVAL;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;

    struct sigaction kact;
    if (act)
    {
        if (copy_from_user(&kact, act, sizeof(kact)) < 0)
            return (uint64_t)-EFAULT;
        /* Handler/restorer must be user pointers (0=SIG_DFL, 1=SIG_IGN);
           deliver_signal_ctx copies them verbatim into the iret frame. */
        if (kact.sa_handler &&
            (uintptr_t)kact.sa_handler != (uintptr_t)SIG_IGN &&
            !user_range_ok((uint64_t)kact.sa_handler, 1, 0))
            return (uint64_t)-EINVAL;
        if (kact.sa_restorer &&
            !user_range_ok((uint64_t)kact.sa_restorer, 1, 0))
            return (uint64_t)-EINVAL;
    }
    if (oldact)
    {
        if (copy_to_user(oldact, &t->sig_actions[sig], sizeof(*oldact)) < 0)
            return (uint64_t)-EFAULT;
    }
    if (act)
        t->sig_actions[sig] = kact;
    return 0;
}

struct kill_arg { int sig; int self; };
static void kill_fn(struct thread *t, void *arg)
{
    struct kill_arg *ka = (struct kill_arg *)arg;
    if (t->pid == ka->self)
        return;
    if (sched_is_protected(t))
        return;
    /* Foreach holds a ref on t for the callback duration. Route
       through sched_kill_thread so blocked victims are woken
       (and remote CPUs IPI'd): a bare sig_pending store left a
       thread blocked in read/pipe/pty waiting forever. */
    sched_kill_thread(t, ka->sig);
}

static uint64_t sys_kill(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    int pid = (int)a1;
    int sig = (int)a2;
    if (sig <= 0 || sig >= NSIG)
        return (uint64_t)-EINVAL;
    struct thread *self = sched_current();
    if (self)
    {
        if (pid > 0)
        {
            /* Held ref: the thread struct/mm stay alive until put,
               even if it exits and is reaped concurrently. */
            struct thread *t = sched_find_by_pid_held(pid);
            if (!t)
                return (uint64_t)(-ESRCH);
            int pr = sched_protected_kill(t, self);
            uint64_t rc;
            if (pr != 0)
                rc = (uint64_t)pr;
            else if (t->uid != self->euid &&
                     self->role != ROLE_SYSTEM &&
                     !(self->caps_prm & (CAP_KILL_ANY | CAP_SIGNAL_OTHER)))
                rc = (uint64_t)(-EPERM);
            else
            {
                sched_kill_thread(t, sig); /* pending + wake + IPI */
                rc = 0;
            }
            sched_thread_put(t);
            return rc;
        }
        if (pid == 0)
        {
            __atomic_fetch_or(&self->sig_pending, (1ULL << sig), __ATOMIC_RELEASE);
            return 0;
        }
        if (pid == -1)
        {
            if (self->role != ROLE_SYSTEM && !(self->caps_prm & CAP_KILL_ANY))
                return (uint64_t)(-EPERM);
            struct kill_arg ka = { sig, self->pid };
            sched_foreach(kill_fn, &ka);
            return 0;
        }
        return (uint64_t)-EINVAL;
    }
    return (uint64_t)-EPERM;
}

static uint64_t sys_sigreturn(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1; (void)a2; (void)a3; (void)a4; (void)a5;
    struct thread *t = sched_current();
    if (!t || !t->syscall_iret)
        return (uint64_t)-EFAULT;
    uint64_t *frame = t->syscall_iret;
    uint64_t user_rsp = frame[3];
    if (!user_range_ok(user_rsp, sizeof(struct sigframe), 0))
        return (uint64_t)-EFAULT;
    /* Copy the frame into kernel memory first (single fetch), then
       sanitize the parts that land in the iret frame below: the user
       must never choose CS/SS/RFLAGS. Without this, cs=0x10 + a kernel
       rip in the sigframe is a straight ring-0 execution primitive. */
    struct sigframe ksf;
    if (copy_from_user(&ksf, (const void *)(uintptr_t)user_rsp, sizeof(ksf)) < 0)
        return (uint64_t)-EFAULT;
    if (!user_range_ok(ksf.rip, 1, 0) || !user_range_ok(ksf.rsp, 8, 1))
        return (uint64_t)-EFAULT;
    struct sigframe *sf = &ksf;
    frame[-1]  = sf->rax;
    frame[-2]  = sf->rdi;
    frame[-3]  = sf->rsi;
    frame[-4]  = sf->rdx;
    frame[-5]  = sf->r10;
    frame[-6]  = sf->r8;
    frame[-7]  = sf->r9;
    frame[-8]  = sf->rbx;
    frame[-9]  = sf->rbp;
    frame[-10] = sf->r12;
    frame[-11] = sf->r13;
    frame[-12] = sf->r14;
    frame[-13] = sf->r15;
    frame[0] = sf->rip;
    /* Force ring-3 CS/SS (syscall.S pushes 0x2B/0x33) and keep only the
       arithmetic/status flags + IF; drop IOPL/NT/VM/AC/TF. */
    frame[1] = 0x2B;
    frame[2] = (sf->rflags & 0xED5ULL) | 0x202ULL;
    frame[3] = sf->rsp;
    frame[4] = 0x33;
    t->sig_mask = sf->oldmask;
    sched_fpu_restore_from(&sf->fpu_area);
    return 0;
}

/* ================================================================ *
 * User rank system: identity / capability syscalls
 * ================================================================ */

static uint64_t sys_getuid(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1;(void)a2;(void)a3;(void)a4;(void)a5;
    struct thread *t = sched_current();
    return (uint64_t)(t ? t->uid : 0);
}

static uint64_t sys_geteuid(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1;(void)a2;(void)a3;(void)a4;(void)a5;
    struct thread *t = sched_current();
    return (uint64_t)(t ? t->euid : 0);
}

static uint64_t sys_getgid(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1;(void)a2;(void)a3;(void)a4;(void)a5;
    struct thread *t = sched_current();
    return (uint64_t)(t ? t->gid : 0);
}

static uint64_t sys_getegid(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1;(void)a2;(void)a3;(void)a4;(void)a5;
    struct thread *t = sched_current();
    return (uint64_t)(t ? t->egid : 0);
}

static uint64_t sys_getrole(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1;(void)a2;(void)a3;(void)a4;(void)a5;
    struct thread *t = sched_current();
    return (uint64_t)(t ? (int)t->role : 0);
}

static uint64_t sys_getcap(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1;(void)a2;(void)a3;(void)a4;(void)a5;
    struct thread *t = sched_current();
    return (uint64_t)(t ? t->caps_eff : 0);
}

static uint64_t sys_setuid(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2;(void)a3;(void)a4;(void)a5;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;
    if (t->role != ROLE_SYSTEM && !(t->caps_prm & CAP_SETUID))
        return (uint64_t)-EPERM;
    t->uid  = (uid_t)a1;
    t->euid = (uid_t)a1;
    t->suid = (uid_t)a1;
    /* Honor the role stored in /etc/passwd (the OOBE "administrator" checkbox
     * must be real: an admin account stays ROLE_ADMIN across setuid/su).
     * uid 0 is the compatibility root: it maps to ROLE_ADMIN (bounded caps),
     * never to ROLE_SYSTEM -- SYSTEM is kernel daemons only (sched.c). */
    {
        const struct user_entry *u = security_lookup_uid((uid_t)a1);
        if (u && (uid_t)a1 != 0)
            t->role = u->role;
        else
            t->role = posix_uid_to_role((uid_t)a1);
    }
    t->caps_eff = t->caps_prm = t->caps_inh = role_caps[t->role];
    printk("SEC: pid %d setuid -> uid=%lu role=%d\n", t->pid, (unsigned long)a1, t->role);
    return 0;
}

static uint64_t sys_setgid(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2;(void)a3;(void)a4;(void)a5;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;
    if (t->role != ROLE_SYSTEM && !(t->caps_prm & CAP_SETGID))
        return (uint64_t)-EPERM;
    t->gid  = (gid_t)a1;
    t->egid = (gid_t)a1;
    t->sgid = (gid_t)a1;
    return 0;
}

static uint64_t sys_setcap(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2;(void)a3;(void)a4;(void)a5;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;
    if (t->role != ROLE_SYSTEM && !(t->caps_prm & CAP_SYS_ADMIN))
        return (uint64_t)-EPERM;
    t->caps_eff = (uint64_t)a1 & t->caps_prm;
    return 0;
}

static uint64_t sys_getpwnam(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4;(void)a5;
    uid_t *uout = (uid_t *)a2;
    gid_t *gout = (gid_t *)a3;
    char name[64];
    if (copy_user_str(a1, name, sizeof(name)) < 0)
        return (uint64_t)-EFAULT;
    const struct user_entry *u = security_lookup_name(name);
    if (!u) return (uint64_t)-ENOENT;
    if (uout)
    {
        if (copy_to_user(uout, &u->uid, sizeof(u->uid)) < 0)
            return (uint64_t)-EFAULT;
    }
    if (gout)
    {
        if (copy_to_user(gout, &u->gid, sizeof(u->gid)) < 0)
            return (uint64_t)-EFAULT;
    }
    return 0;
}

static uint64_t sys_reload_users(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1;(void)a2;(void)a3;(void)a4;(void)a5;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;
    if (t->role != ROLE_SYSTEM && !(t->caps_prm & CAP_USER_MGMT))
        return (uint64_t)-EPERM;
    security_reload();
    return 0;
}

/* ---- loadable kernel modules (.kxt) ---- */

static int module_privileged(void)
{
    struct thread *t = sched_current();
    if (!t)
        return 1;   /* kernel thread */
    if (t->role == ROLE_SYSTEM)
        return 1;
    return (t->caps_prm & CAP_SYS_ADMIN) ? 1 : 0;
}

static uint64_t sys_module_load(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    if (!module_privileged())
        return (uint64_t)(-EPERM);
    char path[256];
    if (copy_user_str(a1, path, sizeof(path)) < 0)
        return (uint64_t)-EFAULT;
    return (uint64_t)module_load_file(path);
}

static uint64_t sys_module_unload(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    if (!module_privileged())
        return (uint64_t)(-EPERM);
    char name[64];
    if (copy_user_str(a1, name, sizeof(name)) < 0)
        return (uint64_t)-EFAULT;
    return (uint64_t)module_unload(name);
}

static uint64_t sys_chmod(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3;(void)a4;(void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    struct thread *t = sched_current();
    if (!t) return (uint64_t)-EPERM;
    vfs_ensure_proc();
    struct vnode *n = vfs_lookup(path, t->cwd);
    if (!n) return (uint64_t)-ENOENT;
    if (n->v_uid != t->euid && t->role != ROLE_SYSTEM && !(t->caps_prm & CAP_SYS_ADMIN))
    {
        vfs_release(n);
        return (uint64_t)-EPERM;
    }
    n->v_mode = (uint16_t)((uint64_t)a2 & 07777);
    n->v_ctime = vfs_now_sec();
    /* Persist where the fs supports it (AXFS2); ramfs keeps the
       mode in the vnode. */
    if (n->sb && n->sb->ops && n->sb->ops->setattr)
    {
        vfs_lock();
        int r = n->sb->ops->setattr(n->sb, n, n->v_mode, -1, -1);
        vfs_unlock();
        if (r != 0)
        {
            vfs_release(n);
            return (uint64_t)(size_t)r;
        }
    }
    vfs_release(n);
    return 0;
}

static uint64_t sys_chown(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4;(void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    struct thread *t = sched_current();
    if (!t) return (uint64_t)-EPERM;
    vfs_ensure_proc();
    struct vnode *n = vfs_lookup(path, t->cwd);
    if (!n) return (uint64_t)-ENOENT;
    if (n->v_uid != t->euid && t->role != ROLE_SYSTEM && !(t->caps_prm & CAP_SYS_ADMIN))
    {
        vfs_release(n);
        return (uint64_t)-EPERM;
    }
    /* Unprivileged owners may not give files to other uids, nor to
       groups they do not belong to (POSIX): previously any owner
       could chown to any uid/gid. */
    if (t->role != ROLE_SYSTEM && !(t->caps_prm & CAP_SYS_ADMIN))
    {
        if ((uid_t)a2 != t->euid ||
            ((gid_t)a3 != t->egid && (gid_t)a3 != n->v_gid))
        {
            vfs_release(n);
            return (uint64_t)-EPERM;
        }
        n->v_mode &= (uint16_t)~(S_ISUID | S_ISGID);
    }
    n->v_uid = (uid_t)a2;
    n->v_gid = (gid_t)a3;
    n->v_ctime = vfs_now_sec();
    if (n->sb && n->sb->ops && n->sb->ops->setattr)
    {
        vfs_lock();
        int r = n->sb->ops->setattr(n->sb, n, -1,
                                    (int)n->v_uid, (int)n->v_gid);
        vfs_unlock();
        if (r != 0)
        {
            vfs_release(n);
            return (uint64_t)(size_t)r;
        }
    }
    vfs_release(n);
    return 0;
}

/* Core signal delivery against an explicit user register context (`ctx`,
   whose rip/cs/rflags/rsp/ss are the interrupted user frame and whose GP
   fields are the interrupted user registers). Rewrites `ctx` in place to
   point at the handler. Returns non-zero if a signal was consumed (the caller
   must write `ctx` back). For SIGKILL/default signals the process is torn
   down (sched_exit does not return). */
static int deliver_signal_ctx(struct thread *t, struct sigframe *ctx)
{
    uint64_t pending = __atomic_load_n(&t->sig_pending, __ATOMIC_ACQUIRE) &
                       ~t->sig_mask;
    if (!pending)
        return 0;
    int sig = 0;
    for (int i = 1; i < NSIG; i++)
        if (pending & ((uint64_t)1 << i)) { sig = i; break; }
    if (!sig)
        return 0;

    __atomic_fetch_and(&t->sig_pending, ~((uint64_t)1 << sig), __ATOMIC_ACQ_REL);
    struct sigaction *sa = &t->sig_actions[sig];

    if (sig == SIGKILL) { sched_exit(137); return 1; }

    if (sa->sa_handler == SIG_DFL)
    {
        if (sig != SIGCHLD && sig != SIGCONT)
            sched_exit(128 + sig);
        return 1;
    }
    if (sa->sa_handler == SIG_IGN)
        return 1;
    if (!sa->sa_restorer)
        return 1;

    /* Capture the current x87/SSE/MXCSR state for the signal frame. */
    sched_fpu_save_to(&ctx->fpu_area);

    uint64_t u_rsp = ctx->rsp;
    size_t fsz = sizeof(struct sigframe);
    uint64_t new_rsp = u_rsp - fsz - 8;

    /* The frame is written straight to the user stack; if it would land in an
       unmapped page (e.g. a full stack) the process gets SIGSEGV rather than
       the kernel corrupting memory. */
    if (!user_range_ok(new_rsp, fsz + 8, 1))
    {
        sched_exit(139);
        return 1;
    }
    struct sigframe *sf = (struct sigframe *)(new_rsp + 8);
    *sf = *ctx;
    sf->oldmask = t->sig_mask;

    *(uint64_t *)new_rsp = (uint64_t)sa->sa_restorer;

    t->sig_mask |= (1ULL << sig);

    ctx->rip = (uint64_t)sa->sa_handler;
    ctx->rsp = new_rsp;
    ctx->rdi = (uint64_t)sig;
    return 1;
}

void syscall_deliver_signals(void)
{
    struct thread *t = sched_current();
    if (!t || !t->syscall_iret)
        return;
    uint64_t *frame = t->syscall_iret;
    struct sigframe ctx;
    ctx.rax=frame[-1]; ctx.rdi=frame[-2]; ctx.rsi=frame[-3]; ctx.rdx=frame[-4];
    ctx.r10=frame[-5]; ctx.r8=frame[-6];  ctx.r9=frame[-7];  ctx.rbx=frame[-8];
    ctx.rbp=frame[-9]; ctx.r12=frame[-10]; ctx.r13=frame[-11]; ctx.r14=frame[-12]; ctx.r15=frame[-13];
    ctx.rip=frame[0]; ctx.cs=frame[1]; ctx.rflags=frame[2]; ctx.rsp=frame[3]; ctx.ss=frame[4];
    if (deliver_signal_ctx(t, &ctx))
    {
        frame[-1]=ctx.rax; frame[-2]=ctx.rdi; frame[-3]=ctx.rsi; frame[-4]=ctx.rdx;
        frame[-5]=ctx.r10; frame[-6]=ctx.r8;  frame[-7]=ctx.r9;  frame[-8]=ctx.rbx;
        frame[-9]=ctx.rbp; frame[-10]=ctx.r12; frame[-11]=ctx.r13; frame[-12]=ctx.r14; frame[-13]=ctx.r15;
        frame[0]=ctx.rip; frame[1]=ctx.cs; frame[2]=ctx.rflags; frame[3]=ctx.rsp; frame[4]=ctx.ss;
    }
}

/* Synchronous fault delivery from a CPU exception frame. Forces exactly
 * `sig` (other pending signals are preserved), builds the sigframe from
 * the exception frame, and writes the rewritten context back so iretq
 * resumes at the handler. Default disposition exits inside
 * deliver_signal_ctx (128+sig); masked returns 0 for the caller to exit. */
int kernel_raise_fault_signal(struct thread *t, struct isr_frame *frame, int sig)
{
    if (!t || !frame || sig < 1 || sig >= NSIG)
        return 0;
    uint64_t saved_pending = t->sig_pending;
    t->sig_pending = (1ULL << sig);
    struct sigframe ctx;
    ctx.rax=frame->rax; ctx.rdi=frame->rdi; ctx.rsi=frame->rsi; ctx.rdx=frame->rdx;
    ctx.r10=frame->r10; ctx.r8=frame->r8;   ctx.r9=frame->r9;   ctx.rbx=frame->rbx;
    ctx.rbp=frame->rbp; ctx.r12=frame->r12; ctx.r13=frame->r13; ctx.r14=frame->r14;
    ctx.r15=frame->r15;
    ctx.rip=frame->rip; ctx.cs=frame->cs; ctx.rflags=frame->rflags;
    ctx.rsp=frame->rsp; ctx.ss=frame->ss;
    int consumed = deliver_signal_ctx(t, &ctx);
    if (!consumed) {
        t->sig_pending = saved_pending & ~((uint64_t)1 << sig);
        return 0;
    }
    t->sig_pending |= saved_pending & ~((uint64_t)1 << sig);
    frame->rax=ctx.rax; frame->rdi=ctx.rdi; frame->rsi=ctx.rsi; frame->rdx=ctx.rdx;
    frame->r10=ctx.r10; frame->r8=ctx.r8;   frame->r9=ctx.r9;   frame->rbx=ctx.rbx;
    frame->rbp=ctx.rbp; frame->r12=ctx.r12; frame->r13=ctx.r13; frame->r14=ctx.r14;
    frame->r15=ctx.r15;
    frame->rip=ctx.rip; frame->cs=ctx.cs; frame->rflags=ctx.rflags;
    frame->rsp=ctx.rsp; frame->ss=ctx.ss;
    return 1;
}

/* Deliver pending signals to the current thread when a device IRQ (the timer)
   interrupted it in user mode, so SIGINT/SIGKILL break a CPU-bound loop that
   makes no syscalls (issue #30). `ptr` is the raw isr_frame from isr.S. */
void kernel_deliver_signals_user(void *ptr)
{
    struct isr_frame *f = (struct isr_frame *)ptr;
    struct thread *t = sched_current();
    if (!t || !f)
        return;
    if ((f->cs & 3) == 0)
        return;   /* interrupted kernel mode: the syscall-return path handles it */
    struct sigframe ctx;
    ctx.rax=f->rax; ctx.rdi=f->rdi; ctx.rsi=f->rsi; ctx.rdx=f->rdx;
    ctx.r10=f->r10; ctx.r8=f->r8;   ctx.r9=f->r9;   ctx.rbx=f->rbx;
    ctx.rbp=f->rbp; ctx.r12=f->r12; ctx.r13=f->r13; ctx.r14=f->r14; ctx.r15=f->r15;
    ctx.rip=f->rip; ctx.cs=f->cs; ctx.rflags=f->rflags; ctx.rsp=f->rsp; ctx.ss=f->ss;
    if (deliver_signal_ctx(t, &ctx))
    {
        f->rax=ctx.rax; f->rdi=ctx.rdi; f->rsi=ctx.rsi; f->rdx=ctx.rdx;
        f->r10=ctx.r10; f->r8=ctx.r8;   f->r9=ctx.r9;   f->rbx=ctx.rbx;
        f->rbp=ctx.rbp; f->r12=ctx.r12; f->r13=ctx.r13; f->r14=ctx.r14; f->r15=ctx.r15;
        f->rip=ctx.rip; f->cs=ctx.cs; f->rflags=ctx.rflags; f->rsp=ctx.rsp; f->ss=ctx.ss;
    }
}


/* ---- IPC channels (Phase 11) ---- */
#define IPC_CHANS 16
#define IPC_MSG_MAX 32
#define IPC_MSG_LEN 256

struct ipc_msg {
    uint8_t data[IPC_MSG_LEN];
    size_t len;
};

struct ipc_chan {
    int id;
    int used;
    int sync;                   /* synchronous (rendezvous) mode */
    struct thread *sync_sender; /* sender blocked on handoff (§8) */
    struct thread *sync_receiver; /* consumer the sender donates to */
    struct ipc_msg msgs[IPC_MSG_MAX];
    int count;
    int head;
    struct thread *wait_head;   /* FIFO of blocked receivers (wait_next) */
    struct thread *wait_tail;
};

/* SYS_IPC_CREATE flags: synchronous channels donate the blocked
 * sender's scheduling context to the receiving thread (§8). */
#define IPC_SYNC 0x1

static struct ipc_chan g_ipc[IPC_CHANS];
static int g_ipc_next_id;
/* Serializes channel create/send/recv queue mutation. Sections are
   short; user copies run on kernel tmp buffers outside the lock. */
static spinlock_t g_ipc_lock = SPINLOCK_INIT;

static uint64_t sys_ipc_create(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;
    int sync_mode = (a1 & IPC_SYNC) ? 1 : 0;
    unsigned long flags = spin_lock_irq(&g_ipc_lock);
    int c = -1;
    for (int i = 0; i < IPC_CHANS; i++)
        if (!g_ipc[i].used) { c = i; break; }
    if (c < 0)
    {
        spin_unlock_irq(&g_ipc_lock, flags);
        return (uint64_t)-ENOMEM;
    }
    g_ipc[c].used = 1;
    g_ipc[c].id = ++g_ipc_next_id;
    g_ipc[c].sync = sync_mode;
    g_ipc[c].sync_sender = 0;
    g_ipc[c].sync_receiver = 0;
    g_ipc[c].count = 0;
    g_ipc[c].head = 0;
    g_ipc[c].wait_head = 0;
    g_ipc[c].wait_tail = 0;

    int h = -1;
    for (int i = 0; i < IPC_MAX; i++)
        if (t->ipc[i] < 0) { h = i; break; }
    if (h < 0)
    {
        g_ipc[c].used = 0;
        spin_unlock_irq(&g_ipc_lock, flags);
        return (uint64_t)-ENOMEM;
    }
    t->ipc[h] = c;
    spin_unlock_irq(&g_ipc_lock, flags);
    return (uint64_t)h;
}

static uint64_t sys_ipc_send(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    int handle = (int)a1;
    const void *ubuf = (const void *)a2;
    size_t len = (size_t)a3;
    struct thread *t = sched_current();
    if (!t || handle < 0 || handle >= IPC_MAX)
        return (uint64_t)-EBADF;
    int c = t->ipc[handle];
    if (c < 0 || c >= IPC_CHANS || !g_ipc[c].used)
        return (uint64_t)-EBADF;
    struct ipc_chan *ch = &g_ipc[c];
    size_t n = len;
    if (n > IPC_MSG_LEN)
        n = IPC_MSG_LEN;
    uint8_t tmp[IPC_MSG_LEN];
    if (n && copy_from_user(tmp, ubuf, n) < 0)
        return (uint64_t)-EFAULT;

    if (ch->sync)
    {
        /* Rendezvous channel (§8): one outstanding message; the sender
         * waits until the receiver consumes it, donating its context to
         * that receiver so a low-QoS sender cannot delay high-QoS work. */
        for (;;)
        {
            unsigned long fl = spin_lock_irq(&g_ipc_lock);
            if (ch->count > 0)
            {
                /* Previous message not consumed yet. */
                sched_prepare_block();
                spin_unlock_irq(&g_ipc_lock, fl);
                sched_suspend_preblocked();
                continue;
            }
            struct ipc_msg *m = &ch->msgs[ch->head];
            __builtin_memcpy(m->data, tmp, n);
            m->len = n;
            ch->count = 1;
            struct thread *waiter = ch->wait_head;
            if (waiter)
            {
                ch->wait_head = waiter->wait_next;
                if (!ch->wait_head)
                    ch->wait_tail = 0;
                waiter->wait_next = 0;
                ch->sync_receiver = waiter;
            }
            ch->sync_sender = t;
            spin_unlock_irq(&g_ipc_lock, fl);
            if (waiter)
                sched_wake(waiter);

            fl = spin_lock_irq(&g_ipc_lock);
            while (ch->count > 0)
            {
                struct thread *owner = ch->sync_receiver;
                sched_prepare_block();
                spin_unlock_irq(&g_ipc_lock, fl);
                if (owner && owner != t)
                    sched_donate_block(t, owner);
                sched_suspend_preblocked();
                fl = spin_lock_irq(&g_ipc_lock);
            }
            ch->sync_sender = 0;
            spin_unlock_irq(&g_ipc_lock, fl);
            return (uint64_t)n;
        }
    }

    unsigned long flags = spin_lock_irq(&g_ipc_lock);
    if (ch->count >= IPC_MSG_MAX)
    {
        spin_unlock_irq(&g_ipc_lock, flags);
        return (uint64_t)-E2BIG;
    }
    int tail = (ch->head + ch->count) % IPC_MSG_MAX;
    struct ipc_msg *m = &ch->msgs[tail];
    __builtin_memcpy(m->data, tmp, n);
    m->len = n;
    ch->count++;
    struct thread *waiter = ch->wait_head;
    if (waiter)
    {
        ch->wait_head = waiter->wait_next;
        if (!ch->wait_head)
            ch->wait_tail = 0;
        waiter->wait_next = 0;
    }
    spin_unlock_irq(&g_ipc_lock, flags);
    if (waiter)
        sched_wake(waiter);
    return (uint64_t)n;
}

static uint64_t sys_ipc_recv(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    int handle = (int)a1;
    void *ubuf = (void *)a2;
    size_t max = (size_t)a3;
    struct thread *t = sched_current();
    if (!t || handle < 0 || handle >= IPC_MAX)
        return (uint64_t)-EBADF;
    int c = t->ipc[handle];
    if (c < 0 || c >= IPC_CHANS || !g_ipc[c].used)
        return (uint64_t)-EBADF;
    struct ipc_chan *ch = &g_ipc[c];
    int queued = 0;
    for (;;)
    {
        unsigned long flags = spin_lock_irq(&g_ipc_lock);
        if (ch->count > 0)
        {
            struct ipc_msg *m = &ch->msgs[ch->head];
            size_t n = m->len < max ? m->len : max;
            uint8_t tmp[IPC_MSG_LEN];
            __builtin_memcpy(tmp, m->data, n);
            ch->head = (ch->head + 1) % IPC_MSG_MAX;
            ch->count--;
            struct thread *sender = ch->sync ? ch->sync_sender : 0;
            if (ch->sync_receiver == t)
                ch->sync_receiver = 0;
            spin_unlock_irq(&g_ipc_lock, flags);
            if (sender)
                sched_wake(sender);
            long r = copy_to_user(ubuf, tmp, n);
            if (r < 0)
                return (uint64_t)r;
            return (uint64_t)n;
        }
        if (!queued)
        {
            /* FIFO waiter list: the old single wait_recv slot let a
               second reader strand the first sleeper forever. Prepare
               the block under the lock so a racing send+wake flips
               BLOCKED->READY instead of being lost. */
            t->wait_next = 0;
            if (ch->wait_tail)
                ch->wait_tail->wait_next = t;
            else
                ch->wait_head = t;
            ch->wait_tail = t;
            queued = 1;
        }
        sched_prepare_block();
        spin_unlock_irq(&g_ipc_lock, flags);
        sched_suspend_preblocked();
        /* Signal wake while still queued: unlink before re-looping. */
        flags = spin_lock_irq(&g_ipc_lock);
        if (queued)
        {
            struct thread **pp = &ch->wait_head;
            struct thread *prev = 0;
            while (*pp && *pp != t)
            {
                prev = *pp;
                pp = &(*pp)->wait_next;
            }
            if (*pp == t)
            {
                *pp = t->wait_next;
                if (ch->wait_tail == t)
                    ch->wait_tail = prev;
                t->wait_next = 0;
            }
            queued = 0;
        }
        spin_unlock_irq(&g_ipc_lock, flags);
    }
}

/* ---- shared memory (Phase 11) ---- */
#define SHM_MAX 64
#define SHM_BASE 0x50000000000ULL
#define SHM_SLOT 0x800000ULL

struct shm_obj {
    int id;             /* opaque token: (generation << 16) | slot+1 */
    int slot;
    int used;
    void *phys;
    uint64_t pages;
    uint32_t refs;      /* shm_attach() callers: frames must live while > 0 */
    uid_t owner_uid;
    int owner_pid;
};
static struct shm_obj g_shm[SHM_MAX];
static spinlock_t g_shm_lock = SPINLOCK_INIT;
static uint32_t g_shm_gen_counter;

static uint64_t sys_shm_create(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    size_t bytes = (size_t)a1;
    if (bytes == 0)
        return (uint64_t)-EINVAL;
    uint64_t pages = (bytes + PAGE_SIZE - 1) / PAGE_SIZE;
    /* A segment lives in its own SHM_SLOT (8 MiB). */
    if (pages == 0 || pages > SHM_SLOT / PAGE_SIZE)
        return (uint64_t)-E2BIG;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;
    /* Reserve a slot under the lock, allocate outside it (zeroing up
       to 8 MiB should not stall other CPUs), then publish. */
    unsigned long flags = spin_lock_irq(&g_shm_lock);
    int slot = -1;
    int mine = 0;
    for (int i = 0; i < SHM_MAX; i++)
    {
        if (!g_shm[i].used && slot < 0)
            slot = i;
        else if (g_shm[i].used && g_shm[i].owner_pid == t->pid)
            mine++;
    }
    /* Per-owner segment cap (the global 64 slots / 512 MiB were
       allocatable by a single process). */
    if (mine >= 16)
    {
        spin_unlock_irq(&g_shm_lock, flags);
        return (uint64_t)-ENOMEM;
    }
    if (slot < 0)
    {
        spin_unlock_irq(&g_shm_lock, flags);
        return (uint64_t)-ENOMEM;
    }
    __builtin_memset(&g_shm[slot], 0, sizeof(g_shm[slot]));
    g_shm[slot].used = 1;
    g_shm[slot].slot = slot;
    spin_unlock_irq(&g_shm_lock, flags);

    void *phys = pmm_alloc_frames(pages);
    if (!phys)
    {
        flags = spin_lock_irq(&g_shm_lock);
        __builtin_memset(&g_shm[slot], 0, sizeof(g_shm[slot]));
        spin_unlock_irq(&g_shm_lock, flags);
        return (uint64_t)-ENOMEM;
    }
    /* Zero the data: PMM frames are recycled, and a fresh segment must
       not inherit a previous client's pixels (stale window contents
       showing through in newly created surfaces before first draw). */
    __builtin_memset(phys, 0, (size_t)pages * PAGE_SIZE);

    flags = spin_lock_irq(&g_shm_lock);
    g_shm[slot].phys = phys;
    g_shm[slot].pages = pages;
    g_shm[slot].owner_uid = t->euid;
    g_shm[slot].owner_pid = t->pid;
    /* Opaque token id: slot ids get reused after destroy, so pack a
       per-create generation with the slot. Guessing another process's
       current segment id (previously just 1..64) no longer works. */
    g_shm[slot].id = (int)(((++g_shm_gen_counter & 0x7FFF) << 16) |
                           (uint32_t)(slot + 1));
    int id = g_shm[slot].id;
    spin_unlock_irq(&g_shm_lock, flags);
    return (uint64_t)id;
}

/* Returns the shm object for `id`, or 0. */
static struct shm_obj *shm_obj_find(int id)
{
    for (int i = 0; i < SHM_MAX; i++)
        if (g_shm[i].used && g_shm[i].id == id)
            return &g_shm[i];
    return 0;
}

static uint64_t sys_shm_attach(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    int id = (int)a1;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;
    struct shm_obj *o;
    uint64_t phys, seg_pages;
    int slot;
    {
        unsigned long flags = spin_lock_irq(&g_shm_lock);
        o = shm_obj_find(id);
        phys = o ? (uint64_t)o->phys : 0;
        seg_pages = o ? o->pages : 0;
        slot = o ? o->slot : -1;
        spin_unlock_irq(&g_shm_lock, flags);
    }
    if (!o || phys == 0)
        return (uint64_t)-ENOENT;
    uint64_t va = SHM_BASE + (uint64_t)slot * SHM_SLOT;
    uint64_t new_pages = 0;
    /* Slot ids are reused after destroy, and this VA may still be mapped
       to the PREVIOUS segment's frames in this process (destroy drops
       the kernel refcount but not other processes' page tables, and a
       re-attach in the same process idempotence-skips below). That made
       compositors/clients read and write the wrong physical pages after
       every allocation-cycle reuse: stale pixels from the previous
       window, and vertically sheared content when the new segment had
       a different width (old frames read with the new pitch). If the
       existing mapping's phys differs from this segment's, unmap the
       range so the loop below remaps it to the right frames. */
    {
        uint64_t cur = vmm_virt_to_phys_in(t->mmu, va);
        if (cur != 0 && (cur & ~(uint64_t)0xFFF) != (phys & ~(uint64_t)0xFFF))
            vmm_unmap_range_in(t->mmu, va, seg_pages);
    }
    for (uint64_t p = 0; p < seg_pages; p++)
    {
        uint64_t vaddr = va + p * PAGE_SIZE;
        /* Idempotent: attaching the same id twice from one process is a
           no-op (the mapping already exists in this root). */
        if (vmm_virt_to_phys_in(t->mmu, vaddr) == 0)
        {
            /* MMU_SHARED: these frames belong to the segment, not to this
               process — the exit path must never return them to the PMM
               (otherwise the next thread stack can land on live pixels). */
            if (vmm_map_page_in(t->mmu, vaddr, phys + p * PAGE_SIZE,
                                 MMU_USER | MMU_WRITE | MMU_SHARED) < 0)
            {
                /* Roll back the pages mapped by this call. */
                if (new_pages)
                    vmm_unmap_range_in(t->mmu, va, new_pages);
                return (uint64_t)-ENOMEM;
            }
            new_pages++;
        }
    }
    /* Track this attachment for detach/exit cleanup (only when this
       call created mapping pages - mirrors the refs++ below). */
    if (new_pages && t->shm_n < 8)
    {
        int seen = 0;
        for (int i = 0; i < t->shm_n; i++)
            if ((int)(uintptr_t)t->shm_list[i] == o->id)
                seen = 1;
        if (!seen)
            t->shm_list[t->shm_n++] = (void *)(uintptr_t)o->id;
    }
    /* Count one reference per attach that actually created a mapping
       (the old code bumped refs on every idempotent re-attach, so
       segments leaked permanently after N attaches). The object may
       have been destroyed meanwhile; refs++ under lock is harmless
       on a cleared slot (destroy memsets under the same lock, so the
       object is either still valid here or already reused - in the
       reused case this attaches a reference to the new segment in
       the same slot, which the caller's VA mapping also references
       only if phys matched; phys was snapshot-checked). */
    if (new_pages)
    {
        unsigned long flags = spin_lock_irq(&g_shm_lock);
        if (o->used && o->phys == (void *)(uintptr_t)phys)
            o->refs++;
        spin_unlock_irq(&g_shm_lock, flags);
    }
    return va;
}

/* Shared detach core: drop one attach ref and unmap the segment
   window from `t`'s root (frames are SHARED: unmap only). */
static int shm_detach_internal(struct thread *t, int id)
{
    unsigned long flags = spin_lock_irq(&g_shm_lock);
    struct shm_obj *o = shm_obj_find(id);
    if (!o || !o->phys)
    {
        spin_unlock_irq(&g_shm_lock, flags);
        return -1;
    }
    uint64_t pages = o->pages;
    int slot = o->slot;
    if (o->refs > 0)
        o->refs--;
    spin_unlock_irq(&g_shm_lock, flags);
    if (t && t->mmu)
        vmm_unmap_range_in(t->mmu,
                           SHM_BASE + (uint64_t)slot * SHM_SLOT, pages);
    return 0;
}

static uint64_t sys_shm_detach(uint64_t a1, uint64_t a2, uint64_t a3,
                               uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5; (void)a6;
    int id = (int)a1;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;
    int idx = -1;
    for (int i = 0; i < t->shm_n; i++)
        if ((int)(uintptr_t)t->shm_list[i] == id)
            idx = i;
    if (idx < 0)
        return (uint64_t)-ENOENT;
    t->shm_list[idx] = t->shm_list[--t->shm_n];
    if (shm_detach_internal(t, id) != 0)
        return (uint64_t)-ENOENT;
    return 0;
}

/* GEM tracking helpers (called from drm/aluminium create+mmap paths):
   record owned/mapped GEMs on the current thread for exit cleanup. */
void gem_track_owned(void *gem)
{
    struct thread *t = sched_current();
    if (!t || !gem || t->gem_owned_n >= 16)
        return;
    for (int i = 0; i < t->gem_owned_n; i++)
        if (t->gem_owned[i] == gem)
            return;
    t->gem_owned[t->gem_owned_n++] = gem;
}

void gem_track_mapped(void *gem)
{
    struct thread *t = sched_current();
    if (!t || !gem || t->gem_mapped_n >= 16)
        return;
    t->gem_mapped[t->gem_mapped_n++] = gem;
}

static uint64_t sys_shm_destroy(uint64_t a1, uint64_t a2, uint64_t a3,
                                uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    int id = (int)a1;
    struct thread *t = sched_current();
    unsigned long flags = spin_lock_irq(&g_shm_lock);
    for (int i = 0; i < SHM_MAX; i++)
    {
        if (!g_shm[i].used || g_shm[i].id != id)
            continue;
        /* Owner-only destroy (creator pid/uid, or SYSTEM): previously
           any process could destroy any segment by guessing ids
           1..64, freeing frames other processes still mapped. */
        if (!t || (t->pid != g_shm[i].owner_pid &&
                   t->euid != g_shm[i].owner_uid &&
                   t->role != ROLE_SYSTEM))
        {
            spin_unlock_irq(&g_shm_lock, flags);
            return (uint64_t)-EPERM;
        }
        if (g_shm[i].refs > 0)
        {
            /* Another process still maps this segment: keep the frames
               alive (freeing them now would leave a use-after-free
               read for those mappings). */
            g_shm[i].refs--;
            if (g_shm[i].refs > 0)
            {
                spin_unlock_irq(&g_shm_lock, flags);
                return 0;
            }
        }
        {
            void *phys = g_shm[i].phys;
            uint64_t pages = g_shm[i].pages;
            __builtin_memset(&g_shm[i], 0, sizeof(g_shm[i]));
            spin_unlock_irq(&g_shm_lock, flags);
            if (phys)
                pmm_free_frames(phys, pages);
            return 0;
        }
    }
    spin_unlock_irq(&g_shm_lock, flags);
    return (uint64_t)-ENOENT;
}

/* SYS_SHM_STAT: report a segment's page count + owner pid by token
   id. Lets the compositor validate client pool geometry against the
   real segment size before mapping it (previously trusted dims). */
static uint64_t sys_shm_stat(uint64_t a1, uint64_t a2, uint64_t a3,
                             uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5; (void)a6;
    int id = (int)a1;
    uint64_t pages = 0;
    int owner_pid = -1;
    unsigned long flags = spin_lock_irq(&g_shm_lock);
    struct shm_obj *o = shm_obj_find(id);
    if (!o || !o->phys)
    {
        spin_unlock_irq(&g_shm_lock, flags);
        return (uint64_t)-ENOENT;
    }
    pages = o->pages;
    owner_pid = o->owner_pid;
    spin_unlock_irq(&g_shm_lock, flags);
    if (a2 && copy_to_user((void *)(uintptr_t)a2, &pages, sizeof(pages)) < 0)
        return (uint64_t)-EFAULT;
    if (a3 && copy_to_user((void *)(uintptr_t)a3, &owner_pid,
                           sizeof(owner_pid)) < 0)
        return (uint64_t)-EFAULT;
    return 0;
}

/* Called from thread teardown: drop this thread's ownership claims.
   Segments it attached but did not own keep their frames (other
   processes may map them; there is no detach syscall yet), and
   ownerless segments become destroyable by nobody - the pre-existing
   immortal-segment behavior, now without leaking the refs count. */
void shm_thread_exit(struct thread *t)
{
    if (!t)
        return;
    unsigned long flags = spin_lock_irq(&g_shm_lock);
    for (int i = 0; i < SHM_MAX; i++)
    {
        if (g_shm[i].used && g_shm[i].owner_pid == t->pid)
        {
            g_shm[i].owner_pid = -1;
            if (g_shm[i].refs > 0)
                g_shm[i].refs--;
        }
    }
    spin_unlock_irq(&g_shm_lock, flags);

    /* Detach tracked SHM attachments (drop refs + unmap our window;
       root is freed right after this in thread_destroy). */
    for (int i = 0; i < t->shm_n; i++)
        shm_detach_internal(t, (int)(uintptr_t)t->shm_list[i]);
    t->shm_n = 0;

    /* GEM exit cleanup: drop mmap pins first, then creator refs.
       Frames reach zero only when no other thread maps/owns them. */
    for (int i = 0; i < t->gem_mapped_n; i++)
        drm_gem_free((struct drm_gem_object *)t->gem_mapped[i]);
    t->gem_mapped_n = 0;
    for (int i = 0; i < t->gem_owned_n; i++)
        drm_gem_free((struct drm_gem_object *)t->gem_owned[i]);
    t->gem_owned_n = 0;
}

static uint64_t sys_fcntl(uint64_t a1, uint64_t a2, uint64_t a3,
                          uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    int fd = (int)a1;
    int cmd = (int)a2;
    int arg = (int)a3;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    if (fd < 0 || fd >= MAX_FD || !t->fds[fd].used)
        return (uint64_t)-EBADF;
    struct vfs_file *f = &t->fds[fd];
    if (cmd == F_GETFL)
        return (uint64_t)f->flags;
    if (cmd == F_SETFL)
    {
        f->flags = arg;
        return 0;
    }
    return (uint64_t)-EINVAL;
}

/* ---- time syscalls ---- */

/* SYS_TIME: return wall-clock seconds; optionally write to *a1. */
static uint64_t sys_time(uint64_t a1, uint64_t a2, uint64_t a3,
                         uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    uint64_t sec = clock_wall_sec();
    if (a1)
    {
        if (copy_to_user((void *)a1, &sec, sizeof(sec)) < 0)
            return (uint64_t)-EFAULT;
    }
    return sec;
}

/* Kernel-side timeval layout must match userspace libc/time.h. */
struct k_timeval {
    long tv_sec;
    long tv_usec;
};

/* SYS_GETTIMEOFDAY: fill *tv with wall-clock seconds + microseconds. */
static uint64_t sys_gettimeofday(uint64_t a1, uint64_t a2, uint64_t a3,
                                 uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    if (!a1)
        return 0;
    uint64_t sec, nsec;
    clock_wall_ns(&sec, &nsec);
    struct k_timeval tv;
    tv.tv_sec  = (long)sec;
    tv.tv_usec = (long)(nsec / 1000);
    return (uint64_t)copy_to_user((void *)a1, &tv, sizeof(tv));
}

/* Kernel-side timespec layout must match userspace libc/time.h. */
struct k_timespec {
    long tv_sec;
    long tv_nsec;
};

/* SYS_NANOSLEEP: block for at least req nanoseconds; write remainder to rem
   (always zero on axiomeOS — we don't support signal interruption yet). */
static uint64_t sys_nanosleep(uint64_t a1, uint64_t a2, uint64_t a3,
                              uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    if (!a1)
        return (uint64_t)-EINVAL;
    struct k_timespec req;
    if (copy_from_user(&req, (const void *)a1, sizeof(req)) < 0)
        return (uint64_t)-EFAULT;
    if (req.tv_sec < 0 || req.tv_nsec < 0 || req.tv_nsec >= 1000000000L)
        return (uint64_t)-EINVAL;
    uint64_t ns = (uint64_t)req.tv_sec * 1000000000ULL
                + (uint64_t)req.tv_nsec;
    sched_sleep_ns(ns);
    if (a2)
    {
        struct k_timespec rem;
        rem.tv_sec  = 0;
        rem.tv_nsec = 0;
        if (copy_to_user((void *)a2, &rem, sizeof(rem)) < 0)
            return (uint64_t)-EFAULT;
    }
    return 0;
}

/* ---- file positioning / positional I/O (issue #28) ---- */

static uint64_t sys_lseek(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    int fd = (int)a1;
    long offset = (long)a2;
    int whence = (int)a3;
    if (whence != SEEK_SET && whence != SEEK_CUR && whence != SEEK_END)
        return (uint64_t)-EINVAL;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    if (!t || fd < 0 || fd >= MAX_FD || !t->fds[fd].used)
        return (uint64_t)-EBADF;
    struct vfs_file *f = &t->fds[fd];
    if (f->kind == FD_VNODE)
    {
        /* Checked arithmetic: (long) casts truncated u64 offsets and
           base+offset overflowed signed (UB) for crafted values. */
        int64_t base = 0;
        if (whence == SEEK_CUR)
        {
            if (f->off > (uint64_t)INT64_MAX)
                return (uint64_t)-EINVAL;
            base = (int64_t)f->off;
        }
        else if (whence == SEEK_END)
        {
            if (f->node->size > (uint64_t)INT64_MAX)
                return (uint64_t)-EINVAL;
            base = (int64_t)f->node->size;
        }
        if ((offset > 0 && base > INT64_MAX - offset) ||
            (offset < 0 && base < INT64_MIN - offset))
            return (uint64_t)-EINVAL;
        int64_t pos = base + offset;
        if (pos < 0)
            return (uint64_t)-EINVAL;
        f->off = (size_t)pos;
        return (uint64_t)f->off;
    }
    return (uint64_t)-ESPIPE;
}

static uint64_t sys_pread(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a5;
    int fd = (int)a1;
    char *buf = (char *)a2;
    size_t len = (size_t)a3;
    long off = (long)a4;
    if (off < 0)
        return (uint64_t)-EINVAL;
    if (len && !user_range_ok((uint64_t)buf, len, 1))
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    if (!t || fd < 0 || fd >= MAX_FD || !t->fds[fd].used)
        return (uint64_t)-EBADF;
    struct vfs_file *f = &t->fds[fd];
    if (f->kind != FD_VNODE || !f->node)
        return (uint64_t)-ESPIPE;
    if (vfs_check_perms(f->node, VFS_MAY_READ) != 0)
        return (uint64_t)-EACCES;
    return (uint64_t)vfs_read(f->node, (size_t)off, buf, len);
}

static uint64_t sys_pwrite(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a5;
    int fd = (int)a1;
    const char *s = (const char *)a2;
    size_t len = (size_t)a3;
    long off = (long)a4;
    if (off < 0)
        return (uint64_t)-EINVAL;
    if (len && !user_range_ok((uint64_t)s, len, 0))
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    if (!t || fd < 0 || fd >= MAX_FD || !t->fds[fd].used)
        return (uint64_t)-EBADF;
    struct vfs_file *f = &t->fds[fd];
    if (f->kind != FD_VNODE || !f->node)
        return (uint64_t)-ESPIPE;
    long w = vfs_write(f->node, (size_t)off, s, len);
    if (w < 0)
        return (uint64_t)(size_t)w;
    return (uint64_t)w;
}

/* Stubs for syscalls that are defined in userspace/libc/syscall_numbers.h
   but whose implementation lands in a later commit. They report -ENOSYS;
   the dispatch table must cover every number (see _Static_assert). */
static uint64_t sys_munmap(uint64_t a1, uint64_t a2, uint64_t a3,
                            uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5; (void)a6;
    uint64_t addr = a1;
    uint64_t len = a2;
    if (len == 0)
        return (uint64_t)-EINVAL;
    if (addr > UINT64_MAX - len)
        return (uint64_t)-EFAULT;
    /* The range must lie in the user window: user roots share kernel
       PTEs by reference, so unmapping a kernel-half address would
       clear kernel page tables globally and free kernel frames. */
    uint64_t start = addr & ~(uint64_t)(PAGE_SIZE - 1);
    if (start < USERSPACE_BASE || addr >= USERSPACE_MAX)
        return (uint64_t)-EINVAL;
    if (len > USERSPACE_MAX - addr)
        return (uint64_t)-EINVAL;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    struct mmu_root *root = (t && t->mmu) ? t->mmu : vmm_kernel_root();
    uint64_t end = (addr + len + (uint64_t)(PAGE_SIZE - 1))
                   & ~(uint64_t)(PAGE_SIZE - 1);
    if (end <= start)
        return (uint64_t)-EFAULT; /* rounding wrapped */
    uint64_t npages = (end - start) / PAGE_SIZE;
    if (npages == 0)
        return 0;
    /* Collect frames first (unmap clears the PTEs), then one batched
       shootdown for the range and one for the deferred frees. Frames
       are quarantined until the owner CPU acks - never reused under a
       stale TLB entry on another CPU that ran this root. */
    uint64_t stack_list[64];
    uint64_t *phys_list = stack_list;
    if (npages > 64)
        phys_list = kmalloc((size_t)npages * sizeof(uint64_t));
    if (phys_list)
    {
        uint64_t n = 0;
        /* Never free SHARED frames (SHM/GEM/fb/device-owned): the owner
           frees them, exactly like free_level on the exit path. Only
           private anonymous frames are returned to the PMM here. A 0
           entry (unmapped, or SHARED) is skipped by the deferred free. */
        for (uint64_t va = start; va < end; va += PAGE_SIZE)
        {
            uint64_t e = vmm_virt_entry_in(root, va);
            if (!(e & (1ULL << 0)) || (e & (1ULL << 9) /* PTE_SHARED */))
                phys_list[n++] = 0;
            else
                phys_list[n++] = vmm_virt_to_phys_in(root, va);
        }
        vmm_unmap_range_in(root, start, npages);
        vmm_free_frames_deferred_list(root, phys_list, (size_t)n);
        if (phys_list != stack_list)
            kfree(phys_list);
    }
    else
    {
        for (uint64_t va = start; va < end; va += PAGE_SIZE)
        {
            uint64_t e = vmm_virt_entry_in(root, va);
            if (!(e & (1ULL << 0)) || (e & (1ULL << 9) /* PTE_SHARED */))
                continue;
            uint64_t phys = vmm_virt_to_phys_in(root, va);
            if (phys && vmm_unmap_page_in(root, va) == 0)
                vmm_free_frame_deferred(phys);
        }
    }
    return 0;
}

static uint64_t sys_brk(uint64_t a1, uint64_t a2, uint64_t a3,
                        uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5; (void)a6;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EINVAL;
    if (a1 == 0)
        return t->brk;                    /* query the current break */
    if (a1 < t->brk)
        return (uint64_t)-EINVAL;
    /* Bound growth below the user stack (and inside the user window):
       the global g_brk this replaced was shared by all processes and
       accepted any address incl. kernel VAs. */
    if (a1 < USERSPACE_BASE || a1 >= 0x0000800000000000ULL)
        return (uint64_t)-EINVAL;
    if (t->ustack_base && a1 >= t->ustack_base)
        return (uint64_t)-ENOMEM;
    t->brk = a1;
    return t->brk;
}

static uint64_t sys_getrandom(uint64_t a1, uint64_t a2, uint64_t a3,
                              uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5; (void)a6;
    size_t len = (size_t)a2;
    if (len && !user_range_ok((uint64_t)a1, len, 1))
        return (uint64_t)-EFAULT;
    if (random_fill((void *)(uintptr_t)a1, len) < 0)
        return (uint64_t)-EAGAIN;
    return (uint64_t)len;
}

static uint64_t sys_setfg(uint64_t a1, uint64_t a2, uint64_t a3,
                          uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5; (void)a6;
    struct thread *t = sched_current();
    /* Only the target itself, its parent shell, or a CAP_SIGNAL_OTHER
       holder may redirect console Ctrl-C delivery. */
    int target = (int)a1;
    int allowed = 0;
    if (t && target == t->pid)
        allowed = 1;
    else if (sec_check_cap(t, CAP_SIGNAL_OTHER))
        allowed = 1;
    else if (t)
    {
        struct thread *tp = sched_find_by_pid_held(target);
        if (tp && tp->parent_pid == t->pid)
            allowed = 1;
        if (tp)
            sched_thread_put(tp);
    }
    if (!allowed)
        return (uint64_t)-EPERM;
    tty_set_fg(target);
    if (t)
        pty_setfg_from_shell(t->pid, target);
    return 0;
}

static uint64_t sys_set_tls(uint64_t a1, uint64_t a2, uint64_t a3,
                            uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5; (void)a6;
    if (!user_range_ok((uint64_t)a1, sizeof(struct user_desc), 0))
        return (uint64_t)-EFAULT;
    struct user_desc ud;
    if (copy_from_user(&ud, (const void *)(uintptr_t)a1,
                       sizeof(ud)) < 0)
        return (uint64_t)-EFAULT;
    if (!tls_desc_okay(&ud))
        return (uint64_t)-EINVAL;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;
    int idx = (int)ud.entry_number;
    int allocated = 0;
    if (idx == -1)
    {
        idx = -1;
        for (int i = 0; i < GDT_ENTRY_TLS_ENTRIES; i++)
        {
            if (desc_empty(&t->tls_array[i]))
            {
                idx = GDT_ENTRY_TLS_MIN + i;
                break;
            }
        }
        if (idx < 0)
            return (uint64_t)-ESRCH;
        allocated = 1;
    }
    else if (idx < GDT_ENTRY_TLS_MIN || idx > GDT_ENTRY_TLS_MAX)
        return (uint64_t)-EINVAL;
    struct desc_struct *desc = &t->tls_array[idx - GDT_ENTRY_TLS_MIN];
    if (LDT_empty(&ud) || LDT_zero(&ud))
    {
        desc->limit0 = 0;
        desc->base0 = 0;
        desc->base1 = 0;
        desc->type = 0;
        desc->s = 0;
        desc->dpl = 0;
        desc->p = 0;
        desc->limit1 = 0;
        desc->avl = 0;
        desc->l = 0;
        desc->d = 0;
        desc->g = 0;
        desc->base2 = 0;
    }
    else
    {
        fill_ldt(desc, &ud);
    }
    if (allocated)
    {
        ud.entry_number = (uint32_t)idx;
        if (copy_to_user((void *)(uintptr_t)a1, &ud, sizeof(ud)) < 0)
            return (uint64_t)-EFAULT;
    }
    /* Record the thread's TLS base from the first TLS descriptor. */
    t->tls_base = desc_get_base(&t->tls_array[0]);
    return 0;
}

/* ---- Batch-0: rename/link/symlink/access/utime/truncate/statfs/dup/spawnve ---- */

static uint64_t sys_rename(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    char oldpath[1024], newpath[1024];
    if (copy_path(a1, oldpath, sizeof(oldpath)) == 0 ||
        copy_path(a2, newpath, sizeof(newpath)) == 0)
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    const char *cwd = t ? t->cwd : "/";
    int r = vfs_rename(oldpath, newpath, cwd);
    if (r == 0)
        return 0;
    if (r != -EXDEV)
        return (uint64_t)(size_t)r;
    /* Cross-filesystem / non-ramfs fallback (regular files only):
       copy contents chunk-wise, preserve mode/owner, remove source.
       mv(1) handles directory trees above this. */
    struct vnode *src = vfs_lookup(oldpath, cwd);
    if (!src)
        return (uint64_t)-ENOENT;
    if (src->type == VFS_DIR)
    {
        vfs_release(src);
        return (uint64_t)-EXDEV;
    }
    if (src->type != VFS_FILE)
    {
        vfs_release(src);
        return (uint64_t)-EINVAL;
    }
    uint16_t mode = src->v_mode;
    uid_t uid = src->v_uid;
    gid_t gid = src->v_gid;
    struct vnode *dst_old = vfs_lookup(newpath, cwd);
    if (dst_old)
    {
        int isdir = (dst_old->type == VFS_DIR);
        vfs_release(dst_old);
        if (isdir)
        {
            vfs_release(src);
            return (uint64_t)-EISDIR;
        }
        if (vfs_remove(newpath, cwd) != 0)
        {
            vfs_release(src);
            return (uint64_t)-EACCES;
        }
    }
    if (vfs_create(newpath, VFS_FILE, cwd) != 0)
    {
        vfs_release(src);
        return (uint64_t)-EACCES;
    }
    struct vnode *dst = vfs_lookup(newpath, cwd);
    if (!dst)
    {
        vfs_release(src);
        return (uint64_t)-EIO;
    }
    char buf[512];
    size_t off = 0;
    int failed = 0;
    for (;;)
    {
        size_t got = vfs_read(src, off, buf, sizeof(buf));
        if (got == 0)
            break;
        long w = vfs_write(dst, off, buf, got);
        if (w < 0 || (size_t)w != got)
        {
            failed = 1;
            break;
        }
        off += got;
    }
    dst->v_mode = mode;
    dst->v_uid = uid;
    dst->v_gid = gid;
    dst->v_ctime = vfs_now_sec();
    vfs_release(dst);
    vfs_release(src);
    if (failed)
    {
        vfs_remove(newpath, cwd);
        return (uint64_t)-EIO;
    }
    if (vfs_remove(oldpath, cwd) != 0)
        return (uint64_t)-EACCES;
    return 0;
}

static uint64_t sys_link(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    char oldpath[1024], newpath[1024];
    if (copy_path(a1, oldpath, sizeof(oldpath)) == 0 ||
        copy_path(a2, newpath, sizeof(newpath)) == 0)
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    return (uint64_t)(size_t)vfs_link(oldpath, newpath, t ? t->cwd : "/");
}

static uint64_t sys_symlink(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    char target[512], linkpath[1024];
    if (copy_path(a1, target, sizeof(target)) == 0 ||
        copy_path(a2, linkpath, sizeof(linkpath)) == 0)
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    return (uint64_t)(size_t)vfs_symlink(target, linkpath, t ? t->cwd : "/");
}

static uint64_t sys_readlink(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    size_t bufsz = (size_t)a3;
    if (bufsz > 512)
        bufsz = 512;
    if (bufsz && !user_range_ok(a2, bufsz, 1))
        return (uint64_t)-EFAULT;
    char kbuf[512];
    vfs_ensure_proc();
    struct thread *t = sched_current();
    long n = vfs_readlink(path, t ? t->cwd : "/", kbuf, bufsz);
    if (n < 0)
        return (uint64_t)(size_t)n;
    if (copy_to_user((void *)a2, kbuf, (size_t)n) < 0)
        return (uint64_t)-EFAULT;
    return (uint64_t)n;
}

static uint64_t sys_access(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    int mode = (int)a2;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    struct vnode *n = vfs_lookup(path, t ? t->cwd : "/");
    if (!n)
        return (uint64_t)-ENOENT;
    int mask = 0;
    if (mode & 4) mask |= VFS_MAY_READ;
    if (mode & 2) mask |= VFS_MAY_WRITE;
    if (mode & 1) mask |= VFS_MAY_EXEC;
    int denied = (mask != 0 && vfs_check_perms(n, mask) != 0);
    vfs_release(n);
    return denied ? (uint64_t)-EACCES : 0;
}

static uint64_t sys_utime(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    return (uint64_t)(size_t)vfs_utime(path, t ? t->cwd : "/",
                                       (int64_t)a2, (int64_t)a3);
}

static uint64_t sys_truncate(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    struct vnode *n = vfs_lookup(path, t ? t->cwd : "/");
    if (!n)
        return (uint64_t)-ENOENT;
    if (n->type == VFS_DIR)
    {
        vfs_release(n);
        return (uint64_t)-EISDIR;
    }
    if (vfs_check_perms(n, VFS_MAY_WRITE) != 0)
    {
        vfs_release(n);
        return (uint64_t)-EACCES;
    }
    int r = vfs_truncate_to(n, a2);
    vfs_release(n);
    return (uint64_t)(size_t)r;
}

static uint64_t sys_statfs(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    char path[1024];
    if (copy_path(a1, path, sizeof(path)) == 0)
        return (uint64_t)-EFAULT;
    struct statfs *uout = (struct statfs *)a2;
    if (!uout)
        return (uint64_t)-EFAULT;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    struct vfs_statfs info;
    int r = vfs_statfs(path, t ? t->cwd : "/", &info);
    if (r != 0)
        return (uint64_t)(size_t)r;
    struct statfs out;
    memset(&out, 0, sizeof(out));
    out.f_bsize = info.bsize;
    out.f_blocks = info.blocks;
    out.f_bfree = info.bfree;
    out.f_bavail = info.bavail;
    out.f_files = info.files;
    out.f_ffree = info.ffree;
    out.f_fsid = info.fsid;
    for (size_t i = 0; i < sizeof(out.f_fstypename) - 1 && info.fstypename[i]; i++)
        out.f_fstypename[i] = info.fstypename[i];
    return (uint64_t)copy_to_user(uout, &out, sizeof(out));
}

static uint64_t sys_dup(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    int oldfd = (int)a1;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    if (!t || oldfd < 0 || oldfd >= MAX_FD || !t->fds[oldfd].used)
        return (uint64_t)-EBADF;
    int newfd = fd_alloc(t);
    if (newfd < 0)
        return (uint64_t)-EMFILE;
    struct vfs_file *o = &t->fds[oldfd];
    struct vfs_file *n = &t->fds[newfd];
    n->used = 1;
    n->kind = o->kind;
    n->node = o->node;
    n->off = o->off;
    n->flags = o->flags & ~(uint32_t)O_CLOEXEC;   /* dup2/dup clear CLOEXEC */
    n->priv = o->priv;
    if (o->kind == FD_SOCKET)
    {
        sock_ref_entry((int)(uintptr_t)o->priv - 1);
    }
    else if (o->kind == FD_VNODE && o->node)
    {
        o->node->refcount++;
        fd_priv_ref(o);
    }
    else if (o->kind == FD_PIPE && o->node)
    {
        struct pipe *p = (struct pipe *)o->node->priv;
        unsigned long pf = spin_lock_irq(&p->lock);
        if (o->node->type == VFS_PIPE_R) p->nreaders++;
        else p->nwriters++;
        spin_unlock_irq(&p->lock, pf);
        o->node->refcount++;
    }
    return (uint64_t)newfd;
}

/* spawnve: like spawn_cmd but with a real argv vector and envp, so quoted
   arguments (spaces, empty strings) and exported variables survive. */
static uint64_t sys_spawnve(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    char path[256];
    if (copy_user_str(a1, path, sizeof(path)) < 0)
        return (uint64_t)-EFAULT;

    char argv_store[EXEC_MAX_ARGS][EXEC_STR_MAX];
    char env_store[EXEC_MAX_ENVS][EXEC_STR_MAX];
    char *kargv[EXEC_MAX_ARGS];
    char *kenvp[EXEC_MAX_ENVS];
    int argc = copy_user_vec((char *const *)a2, EXEC_MAX_ARGS, argv_store, kargv);
    int envc = copy_user_vec((char *const *)a3, EXEC_MAX_ENVS, env_store, kenvp);
    if (argc < 0 || envc < 0)
        return (uint64_t)-EFAULT;
    if (argc == 0)
    {
        size_t i = 0;
        while (path[i] && i < EXEC_STR_MAX - 1)
        {
            argv_store[0][i] = path[i];
            i++;
        }
        argv_store[0][i] = 0;
        kargv[0] = argv_store[0];
        argc = 1;
    }

    vfs_ensure_proc();
    struct thread *t = sched_current();
    const char *cwd = t ? t->cwd : "/";

    int has_slash = 0;
    for (size_t i = 0; path[i]; i++)
        if (path[i] == '/') has_slash = 1;

    if (has_slash)
    {
        uint8_t *buf = 0;
        size_t sz = 0;
        int rce = read_exec_file(path, cwd, &buf, &sz, 0, 0);
        if (rce < 0)
            return (uint64_t)rce;
        int pid = spawn_process_with_env(buf, sz, path, argc, kargv, envc, kenvp);
        kfree(buf);
        return pid >= 0 ? (uint64_t)pid : (uint64_t)-ENOENT;
    }
    for (int d = 0; kpath_dirs[d]; d++)
    {
        char full[256];
        size_t dl = strlen(kpath_dirs[d]);
        size_t nl = strlen(path);
        if (dl + 1 + nl >= sizeof(full))
            continue;
        memcpy(full, kpath_dirs[d], dl);
        size_t p = dl;
        if (p > 0 && kpath_dirs[d][dl - 1] != '/')
            full[p++] = '/';
        memcpy(full + p, path, nl + 1);
        uint8_t *buf = 0;
        size_t sz = 0;
        if (read_exec_file(full, cwd, &buf, &sz, 0, 0) != 0)
            continue;
        int pid = spawn_process_with_env(buf, sz, full, argc, kargv, envc, kenvp);
        kfree(buf);
        if (pid >= 0)
            return (uint64_t)pid;
    }
    return (uint64_t)-ENOENT;
}

static uint64_t sys_uptime(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1; (void)a2; (void)a3; (void)a4; (void)a5;
    return clock_mono_ns() / 1000000000ULL;
}

static uint64_t sys_getpwuid(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5;
    char *uout = (char *)a2;
    size_t bufsz = (size_t)a3;
    if (!uout && bufsz)
        return (uint64_t)-EFAULT;
    const struct user_entry *u = security_lookup_uid((uid_t)a1);
    if (!u)
        return (uint64_t)-ENOENT;
    size_t len = 0;
    while (u->name[len]) len++;
    /* Always NUL-terminate when there is room (previously the name
       was copied raw and the tail of the user buffer left as-is). */
    size_t n = len < bufsz ? len : (bufsz ? bufsz - 1 : 0);
    if (n && copy_to_user(uout, u->name, n) < 0)
        return (uint64_t)-EFAULT;
    if (bufsz && copy_to_user(uout + n, "", 1) < 0)
        return (uint64_t)-EFAULT;
    return 0;
}

static uint64_t sys_meminfo(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    struct meminfo *uout = (struct meminfo *)a1;
    if (!uout)
        return (uint64_t)-EFAULT;
    struct meminfo mi;
    mi.total_bytes = pmm_total_frames() * PAGE_SIZE;
    mi.free_bytes = pmm_free_count() * PAGE_SIZE;
    return (uint64_t)copy_to_user(uout, &mi, sizeof(mi));
}

static uint64_t sys_sethostname(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    uint64_t deny = sys_power_check();
    if (deny)
        return deny;
    char name[65];
    if (copy_user_str(a1, name, sizeof(name)) < 0)
        return (uint64_t)-EFAULT;
    if (name[0] == 0)
        return (uint64_t)-EINVAL;
    strncpy(g_hostname, name, sizeof(g_hostname) - 1);
    g_hostname[sizeof(g_hostname) - 1] = 0;
    return 0;
}

static uint64_t sys_mountlist(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5;
    struct mount_info *uout = (struct mount_info *)a1;
    int max = (int)a2;
    if (!uout || max <= 0)
        return (uint64_t)-EINVAL;
    if (max > 16)
        max = 16;
    struct mount_info kinfos[16];
    int n = vfs_mount_list(kinfos, max);
    if (n < 0)
        return (uint64_t)(size_t)n;
    if (copy_to_user(uout, kinfos, (size_t)n * sizeof(struct mount_info)) < 0)
        return (uint64_t)-EFAULT;
    return (uint64_t)n;
}

static uint64_t sys_settime(uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5;
    uint64_t deny = sys_power_check();
    if (deny)
        return deny;
    clock_set_utc_sec(a1);
    return 0;
}

/* Heartbeat watchdog registration (PR9): the calling thread arms a
 * period; sys_watchdog_ping feeds it. The watchdog thread SIGKILLs
 * threads whose deadline passes. period_ms==0 disarms. */
static uint64_t sys_watchdog_register(uint64_t a1, uint64_t a2, uint64_t a3,
                                      uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5; (void)a6;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;
    if (a1 == 0) {
        t->wd_period_ns = 0;
        t->wd_deadline_ns = 0;
        t->wd_warned_deadline = 0;
        return 0;
    }
    if (a1 > 3600000ULL * 10ULL)
        return (uint64_t)-EINVAL;
    t->wd_period_ns = a1 * 1000000ULL;
    t->wd_deadline_ns = clock_mono_ns() + t->wd_period_ns;
    t->wd_warned_deadline = 0;
    return 0;
}

static uint64_t sys_watchdog_ping(uint64_t a1, uint64_t a2, uint64_t a3,
                                  uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a1; (void)a2; (void)a3; (void)a4; (void)a5; (void)a6;
    struct thread *t = sched_current();
    if (!t || t->wd_period_ns == 0)
        return (uint64_t)-EINVAL;
    t->wd_deadline_ns = clock_mono_ns() + t->wd_period_ns;
    return 0;
}

/* Resource quotas for the calling thread (PR10). CPU quota blocks the
 * thread at window end in sched_tick; memory quota is enforced in
 * sys_mmap against the walked resident set. 0 = unlimited. */
static uint64_t sys_setquota(uint64_t a1, uint64_t a2, uint64_t a3,
                             uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5; (void)a6;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;
    if (a1 == 0) {
        t->quota_limit_ns = 0;
        t->quota_period_ns = 0;
        t->quota_used_ns = 0;
        t->quota_window_start_ns = 0;
        return 0;
    }
    uint64_t period_ns = a2 ? a2 * 1000ULL : 1000000000ULL;
    if (period_ns < 10000000ULL)
        return (uint64_t)-EINVAL;
    t->quota_limit_ns = a1 * 1000ULL;
    t->quota_period_ns = period_ns;
    t->quota_used_ns = 0;
    t->quota_window_start_ns = clock_mono_ns();
    return 0;
}

/* Hybrid scheduler entry points (synthesis_scheduler.md §5-§7).
 * QoS is self-only and limited by the caller's permitted ceiling;
 * deadline reservations and the foreground hint are privileged. */
static uint64_t sys_setqos(uint64_t a1, uint64_t a2, uint64_t a3,
                           uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5; (void)a6;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;
    int rc = sched_set_qos(t, (int)a1);
    return (uint64_t)(int64_t)rc;
}

static uint64_t sys_set_deadline(uint64_t a1, uint64_t a2, uint64_t a3,
                                 uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5; (void)a6;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;
    if (a1 == 0)
    {
        int rc = sched_clear_deadline(t);
        return (uint64_t)(int64_t)rc;
    }
    if (!sec_check_cap(t, CAP_RESOURCE))
        return (uint64_t)-EPERM;
    int rc = sched_set_deadline(t, a1 * 1000ULL, a2 * 1000ULL, a3 * 1000ULL);
    return (uint64_t)(int64_t)rc;
}

static uint64_t sys_set_foreground(uint64_t a1, uint64_t a2, uint64_t a3,
                                   uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5; (void)a6;
    struct thread *t = sched_current();
    if (!t || !sec_check_cap(t, CAP_SYS_ADMIN))
        return (uint64_t)-EPERM;
    int rc = sched_set_foreground((int)a1);
    return (uint64_t)(int64_t)rc;
}

/* Owner-aware userspace lock (§8): FUTEX_LOCK/FUTEX_UNLOCK over a
 * 4-byte word holding the owner pid. Contended waiters donate their
 * scheduling context to the owner (kernel/futex.c). */
static uint64_t sys_futex(uint64_t a1, uint64_t a2, uint64_t a3,
                          uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5; (void)a6;
    uint32_t *uaddr = (uint32_t *)(uintptr_t)a2;
    if (!uaddr || !user_range_ok(a2, sizeof(uint32_t), 1))
        return (uint64_t)-EFAULT;
    int rc;
    if (a1 == FUTEX_LOCK)
        rc = futex_lock(uaddr);
    else if (a1 == FUTEX_UNLOCK)
        rc = futex_unlock(uaddr);
    else
        return (uint64_t)-EINVAL;
    return (uint64_t)(int64_t)rc;
}

/* Session/service-manager side of §7.3: raise (or lower) the highest
 * QoS urgency another thread may request. CAP_SYS_ADMIN only. */
static uint64_t sys_setqos_max(uint64_t a1, uint64_t a2, uint64_t a3,
                               uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a3; (void)a4; (void)a5; (void)a6;
    struct thread *t = sched_current();
    if (!t || !sec_check_cap(t, CAP_SYS_ADMIN))
        return (uint64_t)-EPERM;
    struct thread *victim = sched_find_by_pid_held((int)a1);
    if (!victim)
        return (uint64_t)-ESRCH;
    int rc = sched_set_qos_max(victim, (int)a2);
    sched_thread_put(victim);
    return (uint64_t)(int64_t)rc;
}

static uint64_t sys_setmemlimit(uint64_t a1, uint64_t a2, uint64_t a3,
                                uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a2; (void)a3; (void)a4; (void)a5; (void)a6;
    struct thread *t = sched_current();
    if (!t)
        return (uint64_t)-EPERM;
    t->mem_limit_frames = (a1 + 3) / 4; /* KiB -> 4 KiB frames; 0 = none */
    return 0;
}

/* ---- poll(2) ------------------------------------------------------- */
#define KPOLLIN   0x0001
#define KPOLLOUT  0x0004
#define KPOLLERR  0x0008
#define KPOLLHUP  0x0010
#define KPOLLNVAL 0x0020
#define KPOLL_MAX_FDS 64

struct k_pollfd {
    int fd;
    short events;
    short revents;
};

/* Non-blocking readiness for one fd.  Returns revents (0 if not ready). */
static short fd_poll_events(struct thread *t, int fd, short events)
{
    if (fd < 0)
        return 0;
    if (!t || fd >= MAX_FD || !t->fds[fd].used)
        return KPOLLNVAL;
    struct vfs_file *f = &t->fds[fd];
    short rev = 0;

    if (f->kind == FD_TTY_IN)
        return (events & KPOLLIN) && tty_input_pending() ? KPOLLIN : 0;
    if (f->kind == FD_CONSOLE_OUT)
        return (events & KPOLLOUT) ? KPOLLOUT : 0;
    if (f->kind == FD_PIPE)
    {
        struct pipe *p = (struct pipe *)f->node->priv;
        unsigned long pf = spin_lock_irq(&p->lock);
        if (f->node->type == VFS_PIPE_R)
        {
            if (p->count > 0)
                rev |= KPOLLIN;
            if (p->nwriters == 0)
                rev |= KPOLLIN | KPOLLHUP;
        }
        else
        {
            if (p->count < p->cap || p->nreaders == 0)
                rev |= KPOLLOUT;
            if (p->nreaders == 0)
                rev |= KPOLLERR | KPOLLHUP;
        }
        spin_unlock_irq(&p->lock, pf);
        return (short)(rev & (events | KPOLLERR | KPOLLHUP));
    }
    if (f->kind == FD_SOCKET)
        return sock_ready(fd, events);
    if (f->kind != FD_VNODE)
        return 0;

    if (f->priv && PTY_PRIV_IS((uintptr_t)f->priv))
    {
        int idx = PTY_PRIV_INDEX((uintptr_t)f->priv);
        int master = PTY_PRIV_IS_MASTER((uintptr_t)f->priv);
        if ((events & KPOLLIN) && pty_pending(idx, master))
            rev |= KPOLLIN;
        if (events & KPOLLOUT)
            rev |= KPOLLOUT;
        return rev;
    }
    if (f->priv)
    {
        int ci = (int)(uintptr_t)f->priv - 1;
        if ((events & KPOLLIN) && axw_dev_conn_readable(ci))
            rev |= KPOLLIN;
        if (events & KPOLLOUT)
            rev |= KPOLLOUT;
        return rev;
    }
    if (f->node && f->node->sb && f->node->sb->fs_type == FS_DEV &&
        f->node->priv)
    {
        struct dev_node *dn = (struct dev_node *)f->node->priv;
        if (dn && dn->dev && strcmp(dn->dev->name, "input0") == 0)
        {
            if ((events & KPOLLIN) && input_pending())
                rev |= KPOLLIN;
            return rev;
        }
    }
    /* Regular files and other devices are always ready. */
    if (events & KPOLLIN)
        rev |= KPOLLIN;
    if (events & KPOLLOUT)
        rev |= KPOLLOUT;
    return rev;
}

static uint64_t sys_poll(uint64_t a1, uint64_t a2, uint64_t a3,
                         uint64_t a4, uint64_t a5, uint64_t a6)
{
    (void)a4; (void)a5; (void)a6;
    uint64_t ufds = a1;
    size_t nfds = (size_t)a2;
    int timeout_ms = (int)a3;
    vfs_ensure_proc();
    struct thread *t = sched_current();
    if (nfds > KPOLL_MAX_FDS)
        return (uint64_t)-EINVAL;
    if (nfds == 0)
    {
        if (timeout_ms > 0)
            sched_sleep_ns((uint64_t)timeout_ms * 1000000ULL);
        return 0;
    }
    if (!ufds)
        return (uint64_t)-EFAULT;
    size_t bytes = nfds * sizeof(struct k_pollfd);
    if (!user_range_ok(ufds, bytes, 1))
        return (uint64_t)-EFAULT;
    struct k_pollfd pf[KPOLL_MAX_FDS];
    if (copy_from_user(pf, (const void *)ufds, bytes) < 0)
        return (uint64_t)-EFAULT;

    uint64_t start = clock_mono_ns();
    uint64_t deadline = 0;
    if (timeout_ms > 0)
        deadline = start + (uint64_t)timeout_ms * 1000000ULL;

    for (;;)
    {
        int ready = 0;
        for (size_t i = 0; i < nfds; i++)
        {
            pf[i].revents = fd_poll_events(t, pf[i].fd,
                                           (short)pf[i].events);
            if (pf[i].revents)
                ready++;
        }
        if (ready > 0 || timeout_ms == 0)
        {
            if (copy_to_user((void *)ufds, pf, bytes) < 0)
                return (uint64_t)-EFAULT;
            return (uint64_t)ready;
        }
        if (t && (t->sig_pending & ~t->sig_mask))
            return (uint64_t)-EINTR;
        uint64_t now = clock_mono_ns();
        uint64_t wait_ns = 1000000ULL; /* 1 ms poll slice */
        if (timeout_ms > 0)
        {
            if (now >= deadline)
            {
                if (copy_to_user((void *)ufds, pf, bytes) < 0)
                    return (uint64_t)-EFAULT;
                return 0;
            }
            if (deadline - now < wait_ns)
                wait_ns = deadline - now;
        }
        sched_sleep_ns(wait_ns);
    }
}

static syscall_fn syscall_table[] = {
    [SYS_PRINT]  = sys_print,
    [SYS_YIELD]  = sys_yield,
    [SYS_EXIT]   = sys_exit,
    [SYS_FORK]   = sys_fork,
    [SYS_GETPID] = sys_getpid,
    [SYS_WAITPID] = sys_waitpid,
    [SYS_WRITE]  = sys_write,
    [SYS_READ]   = sys_read,
    [SYS_SPAWN_CMD] = sys_spawn_cmd,
    [SYS_PS]     = sys_ps,
    [SYS_OPEN]    = sys_open,
    [SYS_CLOSE]   = sys_close,
    [SYS_MKDIR]   = sys_mkdir,
    [SYS_UNLINK]  = sys_unlink,
    [SYS_READDIR] = sys_readdir,
    [SYS_CHDIR]   = sys_chdir,
    [SYS_GETCWD]  = sys_getcwd,
    [SYS_FSTAT]   = sys_fstat,
    [SYS_DUP2]    = sys_dup2,
    [SYS_PIPE]    = sys_pipe,
    [SYS_MOUNT]   = sys_mount,
    [SYS_UMOUNT]  = sys_umount,
    [SYS_KILL]    = sys_kill,
    [SYS_SIGACTION] = sys_sigaction,
    [SYS_SIGRETURN] = sys_sigreturn,
    [SYS_IPC_CREATE] = sys_ipc_create,
    [SYS_IPC_SEND] = sys_ipc_send,
    [SYS_IPC_RECV] = sys_ipc_recv,
    [SYS_SHM_CREATE] = sys_shm_create,
    [SYS_SHM_ATTACH] = sys_shm_attach,
    [SYS_MKFIFO]  = sys_mkfifo,
    [SYS_DRIVER_RESCAN] = sys_drv_rescan,
    [SYS_SOCKET_CREATE] = sys_socket_create,
    [SYS_SOCKET_BIND]   = sys_socket_bind,
    [SYS_SOCKET_CONNECT] = sys_socket_connect,
    [SYS_SOCKET_SEND]   = sys_socket_send,
    [SYS_SOCKET_RECV]   = sys_socket_recv,
    [SYS_SOCKET_CLOSE]  = sys_socket_close,
    [SYS_SOCKET_LISTEN] = sys_socket_listen,
    [SYS_SOCKET_ACCEPT] = sys_socket_accept,
    [SYS_SOCKET_SENDTO] = sys_socket_sendto,
    [SYS_SOCKET_RECVFROM] = sys_socket_recvfrom,
    [SYS_SOCKET_SHUTDOWN] = sys_socket_shutdown,
    [SYS_SOCKET_GETSOCKNAME] = sys_socket_getsockname,
    /* DNS / ICMP services (Phase 13) */
    [SYS_DNS_RESOLVE]   = sys_dns_resolve,
    [SYS_NTP_SYNC]      = sys_ntp_sync,
    [SYS_PING]          = sys_ping,
    [SYS_ARP_RESOLVE]   = sys_arp_resolve,
    [SYS_ICMP_PROBE]    = sys_icmp_probe,
    [SYS_GETUID]  = sys_getuid,
    [SYS_GETEUID] = sys_geteuid,
    [SYS_GETGID]  = sys_getgid,
    [SYS_GETEGID] = sys_getegid,
    [SYS_SETUID]  = sys_setuid,
    [SYS_SETGID]  = sys_setgid,
    [SYS_GETROLE] = sys_getrole,
    [SYS_CHMOD]   = sys_chmod,
    [SYS_CHOWN]   = sys_chown,
    [SYS_GETCAP]  = sys_getcap,
    [SYS_SETCAP]  = sys_setcap,
    [SYS_GETPWNAM] = sys_getpwnam,
    /* loadable kernel modules (.kxt) */
    [SYS_MODULE_LOAD]   = sys_module_load,
    [SYS_MODULE_UNLOAD] = sys_module_unload,
    [SYS_MMAP]          = sys_mmap,
    [SYS_UNAME]         = sys_uname,
    [SYS_RELOAD_USERS]  = sys_reload_users,
    [SYS_EXECVE]        = sys_execve,
    /* time */
    [SYS_TIME]          = sys_time,
    [SYS_GETTIMEOFDAY]  = sys_gettimeofday,
    [SYS_NANOSLEEP]     = sys_nanosleep,
    /* file positioning / positional I/O (issue #28) */
    [SYS_LSEEK]         = sys_lseek,
    [SYS_PREAD]         = sys_pread,
    [SYS_PWRITE]        = sys_pwrite,
    /* path-based stat (issue #28) */
    [SYS_STAT]          = sys_stat,
    [SYS_RMDIR]         = sys_rmdir,
    [SYS_AUTHENTICATE]  = sys_authenticate,
    /* non-blocking reap for compositors */
    [SYS_WAITPID_NB]    = sys_waitpid_nb,
    /* system power control */
    [SYS_REBOOT]        = sys_reboot,
    [SYS_POWEROFF]      = sys_poweroff,
    /* page-flip scanout (virtio-gpu) */
    [SYS_GFX_FLIP]      = sys_gfx_flip,
    [SYS_GFX_SUBMIT_3D] = sys_gfx_submit_3d,
    /* shared memory destroy */
    [SYS_SHM_DESTROY]   = sys_shm_destroy,
    /* file descriptor control */
    [SYS_FCNTL]         = sys_fcntl,
    /* device ioctl */
    [SYS_IOCTL]         = sys_ioctl,
    [SYS_MUNMAP]       = sys_munmap,
    [SYS_BRK]          = sys_brk,
    [SYS_GETRANDOM]    = sys_getrandom,
    [SYS_SET_TLS]      = sys_set_tls,
    [SYS_SETFG]        = sys_setfg,
    /* Batch-0: unix utilities */
    [SYS_RENAME]       = sys_rename,
    [SYS_LINK]         = sys_link,
    [SYS_SYMLINK]      = sys_symlink,
    [SYS_READLINK]     = sys_readlink,
    [SYS_ACCESS]       = sys_access,
    [SYS_UTIME]        = sys_utime,
    [SYS_TRUNCATE]     = sys_truncate,
    [SYS_STATFS]       = sys_statfs,
    [SYS_DUP]          = sys_dup,
    [SYS_LSTAT]        = sys_lstat,
    [SYS_SPAWNVE]      = sys_spawnve,
    [SYS_UPTIME]       = sys_uptime,
    [SYS_GETPWUID]     = sys_getpwuid,
    [SYS_MEMINFO]      = sys_meminfo,
    [SYS_SETHOSTNAME]  = sys_sethostname,
    [SYS_MOUNTLIST]    = sys_mountlist,
    [SYS_SETTIME]      = sys_settime,
    [SYS_WATCHDOG_REGISTER] = sys_watchdog_register,
    [SYS_WATCHDOG_PING]     = sys_watchdog_ping,
    [SYS_SETQUOTA]          = sys_setquota,
    [SYS_SETMEMLIMIT]       = sys_setmemlimit,
    [SYS_SHM_STAT]          = sys_shm_stat,
    [SYS_SHM_DETACH]        = sys_shm_detach,
    [SYS_SETQOS]            = sys_setqos,
    [SYS_SET_DEADLINE]      = sys_set_deadline,
    [SYS_SET_FOREGROUND]    = sys_set_foreground,
    [SYS_FUTEX]             = sys_futex,
    [SYS_SETQOS_MAX]        = sys_setqos_max,
    [SYS_POLL]              = sys_poll,
};

/* ABI guard (issue #33): the table must cover every number defined in the
   shared syscall_numbers.h, otherwise a handler is missing for a syscall the
   userspace libc already exposes. */
_Static_assert(sizeof(syscall_table) / sizeof(syscall_fn) >= __SYS_LAST,
               "syscall table does not cover all syscall numbers");

static int syscall_count = sizeof(syscall_table) / sizeof(syscall_fn);

uint64_t syscall_dispatch(uint64_t n, uint64_t a1, uint64_t a2, uint64_t a3,
                          uint64_t a4, uint64_t a5, uint64_t a6)
{    if (n >= (uint64_t)syscall_count || !syscall_table[n])
    {
        printk("SYS: unknown syscall %lu\n", n);
        return -1;
    }
    uint64_t ret = syscall_table[n](a1, a2, a3, a4, a5, a6);
    syscall_deliver_signals();
    return ret;
}

/* STAR/LSTAR/SFMASK are per-CPU MSRs: the BSP programs them in
   syscall_init(), every AP programs them in its entry path. */
void syscall_cpu_init(void)
{
    uint64_t star = 0;
    star |= (uint64_t)0x18 << 32;
    star |= (uint64_t)0x10 << 48;

    uint64_t lstar = (uint64_t)syscall_entry;
    uint64_t sfmask = 0x200;

    __asm__ volatile("wrmsr" : : "a"((uint32_t)star), "d"((uint32_t)(star >> 32)), "c"(0xC0000081));
    __asm__ volatile("wrmsr" : : "a"((uint32_t)lstar), "d"((uint32_t)(lstar >> 32)), "c"(0xC0000082));
    __asm__ volatile("wrmsr" : : "a"((uint32_t)sfmask), "d"((uint32_t)(sfmask >> 32)), "c"(0xC0000084));
}

void syscall_init(void)
{
    /* Kernel stack for syscall entry comes from the current thread via
       the per-CPU slot (cpu.kstack_top, maintained by context_switch);
       the old shared 256 KiB syscall stack is gone. */
    tss_set_rsp0(cpu_current()->kstack_top);
    syscall_cpu_init();

    printk("Syscall: MSRs configured (entry=0x%lx)\n",
           (unsigned long)(uintptr_t)syscall_entry);
}
