#include "sched.h"
#include "clock.h"
#include "printk.h"
#include "slab.h"
#include "pmm.h"
#include "vmm.h"
#include "string.h"
#include "hal/cshim.h"
#include "drm/axw_dev.h"
#include "signal.h"
#include "apic.h"
#include "security.h"

void context_switch(uint64_t *old_rsp, uint64_t new_rsp, uint64_t new_kstack_top);
extern void user_iret_stub(void);
extern char bootstrap_stack_top;

static struct thread *current;
static struct thread main_thread;
static struct thread *zombie_head;
static int next_pid = 1;

/* Phase 6: per-CPU scheduler state. A runqueue holds the READY
   threads owned by one logical CPU; idle threads are per CPU. */
struct cpu_runqueue {
    struct thread *head;
    struct thread *tail;
};
static struct cpu_runqueue g_runqueues[CPU_MAX];
static struct thread g_idle_threads[CPU_MAX];

/* Per-CPU runqueue helpers. Queues are intrusive doubly-linked
   lists through thread->next/thread->prev (circular). */

static void rq_push(struct thread *t)
{
    struct cpu_runqueue *q = &g_runqueues[t->cpu];
    if (!q->head)
    {
        t->next = t;
        t->prev = t;
        q->head = t;
        q->tail = t;
    }
    else
    {
        t->prev = q->tail;
        t->next = q->head;
        q->tail->next = t;
        q->tail = t;
    }
}

static void rq_remove(struct thread *t)
{
    struct cpu_runqueue *q = &g_runqueues[t->cpu];
    if (t->prev == t)
    {
        q->head = 0;
        q->tail = 0;
        return;
    }
    t->prev->next = t->next;
    t->next->prev = t->prev;
    if (q->tail == t)
        q->tail = t->prev;
    if (q->head == t)
        q->head = t->next;
}

static struct thread *rq_head(uint32_t cpu_id)
{
    if (cpu_id >= (uint32_t)CPU_MAX)
        return 0;
    return g_runqueues[cpu_id].head;
}

static int rq_any(void)
{
    for (uint32_t i = 0; i < (uint32_t)CPU_MAX; i++)
    {
        if (g_runqueues[i].head)
            return 1;
    }
    return 0;
}

/* First READY thread after `from` in its CPU's runqueue
   (round-robin order). Returns 0 if none. */
static struct thread *rq_next_after(struct thread *from)
{
    if (!from)
        return 0;
    struct thread *next = from->next;
    while (next && next != from && next->state != THREAD_READY)
        next = next->next;
    if (next && next->state == THREAD_READY)
        return next;
    return 0;
}

/* The idle thread of a logical CPU (per-CPU idle threads). */
static struct thread *cpu_idle(uint32_t cpu_id)
{
    if (cpu_id >= (uint32_t)CPU_MAX)
        return 0;
    return &g_idle_threads[cpu_id];
}

static int is_idle(struct thread *t)
{
    for (uint32_t i = 0; i < (uint32_t)CPU_MAX; i++)
    {
        if (t == &g_idle_threads[i])
            return 1;
    }
    return 0;
}

/* Steal the head of another CPU's runqueue (first CPU with a
   READY thread) into the current thread's CPU runqueue. */
struct thread *sched_steal_work(void)
{
    uint32_t cpu = current ? (uint32_t)current->cpu : 0;
    for (uint32_t i = 0; i < (uint32_t)cpu_count(); i++)
    {
        if (i == cpu)
            continue;
        struct thread *t = rq_head(i);
        if (t && t->state == THREAD_READY)
        {
            rq_remove(t);
            t->cpu = cpu;
            rq_push(t);
            return t;
        }
    }
    return 0;
}

/* The userspace init process. If it ever exits (killed or naturally), the
   scheduler respawns it on the next yield. */
static struct thread *g_init_thread;
static int g_init_dead;

static void thread_init_vfs(struct thread *t)
{
    for (int i = 0; i < MAX_FD; i++)
    {
        t->fds[i].used = 0;
        t->fds[i].kind = FD_FREE;
        t->fds[i].node = 0;
        t->fds[i].off = 0;
        t->fds[i].priv = 0;
    }
    t->cwd[0] = 0;

    /* Signals: all blocked masks clear, default (NULL) dispositions. */
    t->sig_pending = 0;
    t->sig_mask = 0;
    for (int i = 0; i < NSIG; i++)
    {
        t->sig_actions[i].sa_handler = SIG_DFL;
        t->sig_actions[i].sa_flags = 0;
        t->sig_actions[i].sa_restorer = 0;
        t->sig_actions[i].sa_mask = 0;
    }

    for (int i = 0; i < IPC_MAX; i++)
        t->ipc[i] = -1;

    /* Default security context. Real user threads inherit their parent's
       context in sched_spawn_user_in(); this is only the fallback when no
       parent context exists yet. */
    t->uid = t->euid = t->suid = 0;
    t->gid = t->egid = t->sgid = 0;
    t->role = ROLE_USER;
    t->caps_eff = t->caps_prm = t->caps_inh = role_caps[ROLE_USER];
}

static void thread_ref_fd(struct vfs_file *f)
{
    if (!f->used || !f->node)
        return;
    if (f->kind == FD_VNODE)
    {
        f->node->refcount++;
        if (f->priv) axw_dev_ref_conn((int)(uintptr_t)f->priv - 1);
    }
    else if (f->kind == FD_PIPE)
    {
        struct pipe *p = (struct pipe *)f->node->priv;
        if (p)
        {
            if (f->node->type == VFS_PIPE_R) p->nreaders++;
            else if (f->node->type == VFS_PIPE_W) p->nwriters++;
        }
        f->node->refcount++;
    }
}

static void thread_inherit_vfs(struct thread *t, struct thread *parent)
{
    if (!parent)
        return;
    for (int i = 0; i < MAX_FD; i++)
    {
        t->fds[i] = parent->fds[i];
        thread_ref_fd(&t->fds[i]);
    }
    int i;
    for (i = 0; parent->cwd[i] && i < 255; i++)
        t->cwd[i] = parent->cwd[i];
    t->cwd[i] = 0;
}

static void thread_close_fds(struct thread *t)
{
    for (int i = 0; i < MAX_FD; i++)
    {
        struct vfs_file *f = &t->fds[i];
        if (!f->used)
            continue;
        if (f->kind == FD_VNODE)
        {
            if (f->priv) { axw_dev_close_conn((int)(uintptr_t)f->priv - 1); f->priv = 0; }
            vfs_release(f->node);
        }
        else if (f->kind == FD_PIPE && f->node)
        {
            struct pipe *p = (struct pipe *)f->node->priv;
            if (p)
            {
                if (f->node->type == VFS_PIPE_R) p->nreaders--;
                else if (f->node->type == VFS_PIPE_W) p->nwriters--;
            }
            if (f->node->refcount > 0) f->node->refcount--;
            if (f->node->refcount == 0) kfree(f->node);
            if (p)
            {
                if (p->shared)
                {
                    if (p->dead && p->nreaders == 0 && p->nwriters == 0)
                    {
                        if (p->buf) kfree(p->buf);
                        kfree(p);
                    }
                }
                else if (p->nreaders == 0 && p->nwriters == 0)
                {
                    if (p->buf) kfree(p->buf);
                    kfree(p);
                }
                else if (p->wait_reader)
                {
                    sched_wake(p->wait_reader);
                    p->wait_reader = 0;
                }
            }
        }
        f->used = 0;
        f->kind = FD_FREE;
        f->node = 0;
        f->off = 0;
    }
}

/* Initialize a thread to the privileged SYSTEM role (kernel daemons / init).
   Capabilities are unbounded and the VFS permission checks are bypassed. */
static void thread_set_system(struct thread *t)
{
    t->uid = t->euid = t->suid = 0;
    t->gid = t->egid = t->sgid = 0;
    t->role = ROLE_SYSTEM;
    t->caps_eff = t->caps_prm = t->caps_inh = 0xFFFFFFFFULL;
}

static struct thread *thread_find_by_pid(int pid);

static void sched_check_init(void);

int sched_new_pid(void)
{
    return next_pid++;
}

static void thread_trampoline(void)
{
    struct thread *t = current;
    t->func(t->arg);
    sched_exit(0);
}

static void idle_func(void *arg)
{
    (void)arg;
    while (1)
    {
        hal_cpu_halt();
        sched_yield();
    }
}

/* Initialize one per-CPU idle thread. */
static void init_idle_thread(struct thread *t, cpu_id_t cpu)
{
    t->state = THREAD_READY;
    t->priority = 0;
    t->quantum = THREAD_QUANTUM;
    t->func = idle_func;
    t->arg = 0;
    __builtin_strcpy(t->name, "idle");
    t->cpu = cpu;
    t->next = 0;
    t->prev = 0;
    t->stack_base = 0;
    t->mmu = vmm_kernel_root();
    t->pid = sched_new_pid();
    t->parent_pid = 0;
    t->exit_status = 0;
    thread_set_system(t);
}

void sched_init(void)
{
    current = &main_thread;
    current->state = THREAD_RUNNING;
    current->priority = 1;
    current->quantum = THREAD_QUANTUM;
    current->func = 0;
    current->arg = 0;
    current->next = current;
    current->prev = current;
    current->stack_base = 0;
    current->kstack_top = (uint64_t)&bootstrap_stack_top;
    current->mmu = vmm_kernel_root();
    current->pid = sched_new_pid();
    current->parent_pid = 0;
    current->exit_status = 0;
    __builtin_strcpy(current->name, "main");
    thread_set_system(current);

    /* The main thread starts in its CPU's runqueue. */
    main_thread.cpu = 0;
    rq_push(&main_thread);

    /* One idle thread per online logical CPU. */
    {
        uint32_t ncpu = (uint32_t)cpu_count();
        for (uint32_t i = 0; i < ncpu; i++)
            init_idle_thread(&g_idle_threads[i], (cpu_id_t)i);
    }

    klog("Sched: initialized\n");
}

/* Fill t->fpu_area with a default FXSAVE image (cwd=0x37f, MXCSR=0x1f80,
   zeroed registers) so a fresh thread's user code starts with a sane
   x87/SSE state. */
static void thread_init_fpu(struct thread *t)
{
    uint8_t *buf = t->fpu_area;
    memset(buf, 0, 512);
    buf[0] = 0x7f; buf[1] = 0x37;   /* FCW = 0x37f (little endian) */
    buf[24] = 0x80; buf[25] = 0x1f; buf[26] = 0; buf[27] = 0;  /* MXCSR = 0x1f80 */
}

struct thread *sched_spawn(void (*func)(void*), void *arg, const char *name)
{
    struct thread *t = kmalloc(sizeof(struct thread));
    if (!t) return 0;
    memset(t, 0, sizeof(*t));
    thread_init_fpu(t);

    uint64_t stack_frames = (THREAD_STACK_SIZE + PAGE_SIZE - 1) / PAGE_SIZE;
    uint8_t *stack = pmm_alloc_frames(stack_frames);
    if (!stack)
    {
        kfree(t);
        return 0;
    }

    uint64_t *rsp = (uint64_t *)(stack + THREAD_STACK_SIZE);

    *--rsp = (uint64_t)thread_trampoline;
    *--rsp = 0;
    *--rsp = 0;
    *--rsp = 0;
    *--rsp = 0;
    *--rsp = 0;
    *--rsp = 0;

    t->rsp = (uint64_t)rsp;
    t->state = THREAD_READY;
    t->priority = 1;
    t->quantum = THREAD_QUANTUM;
    t->func = func;
    t->arg = arg;
    t->stack_base = stack;
    t->kstack_top = (uint64_t)stack + THREAD_STACK_SIZE;
    t->mmu = vmm_kernel_root();
    t->ustack_base = 0;
    t->ustack_top = 0;
    t->pid = sched_new_pid();
    t->parent_pid = 0;
    t->exit_status = 0;
    int i;
    for (i = 0; name[i] && i < 15; i++)
        t->name[i] = name[i];
    t->name[i] = 0;
    thread_init_vfs(t);

    t->cpu = (current ? (cpu_id_t)current->cpu : 0);
    rq_push(t);

    klog("Sched: spawned '%s' rsp=0x%lx\n", t->name, t->rsp);
    return t;
}

struct thread *sched_spawn_user_in(struct mmu_root *mmu, void *rip, void *user_rsp,
                         uint64_t rflags, const char *name,
                         uint64_t rbx, uint64_t rbp, uint64_t r12,
                         uint64_t r13, uint64_t r14, uint64_t r15,
                         uint64_t ustack_base, uint64_t ustack_top)
{
    struct thread *t = kmalloc(sizeof(struct thread));
    if (!t) return 0;
    memset(t, 0, sizeof(*t));
    thread_init_fpu(t);

    uint64_t stack_frames = (THREAD_STACK_SIZE + PAGE_SIZE - 1) / PAGE_SIZE;
    uint8_t *stack = pmm_alloc_frames(stack_frames);
    if (!stack)
    {
        kfree(t);
        return 0;
    }

    uint64_t *rsp = (uint64_t *)(stack + THREAD_STACK_SIZE);

    /* iretq frame (low->high on stack): RIP, CS, RFLAGS, RSP, SS */
    *--rsp = (uint64_t)0x33;                 /* SS   (RPL3) */
    *--rsp = (uint64_t)user_rsp;             /* RSP  (user stack) */
    *--rsp = (uint64_t)rflags;               /* RFLAGS */
    *--rsp = (uint64_t)0x2B;                 /* CS   (user code, RPL3) */
    *--rsp = (uint64_t)rip;                  /* RIP  (user entry) */

    /* entry rax: popped by user_iret_stub before iretq (fork child returns 0) */
    *--rsp = (uint64_t)0;

    /* context_switch `ret` target: drop into ring 3 via iretq */
    *--rsp = (uint64_t)user_iret_stub;

    /* context_switch pop frame: must match pop order (r15 first ... rbx last),
       so push rbx first (lowest address) and r15 last (top of stack). */
    *--rsp = rbx;
    *--rsp = rbp;
    *--rsp = r12;
    *--rsp = r13;
    *--rsp = r14;
    *--rsp = r15;

    t->rsp = (uint64_t)rsp;
    t->user_rsp = (uint64_t)user_rsp;
    t->ustack_base = ustack_base;
    t->ustack_top = ustack_top;

    t->state = THREAD_READY;
    t->priority = 1;
    t->quantum = THREAD_QUANTUM;
    t->func = 0;
    t->arg = 0;
    t->stack_base = stack;
    t->kstack_top = (uint64_t)stack + THREAD_STACK_SIZE;
    t->mmu = mmu;
    t->pid = sched_new_pid();
    t->parent_pid = (current ? current->pid : 0);
    t->exit_status = 0;
    int i;
    for (i = 0; name[i] && i < 15; i++)
        t->name[i] = name[i];
    t->name[i] = 0;
    thread_init_vfs(t);
    thread_inherit_vfs(t, current);

    /* Inherit the full security context from the spawning (parent) thread.
       fork: child == parent context. spawn: child inherits unless a SYSTEM
       role overrides at exec time (not needed here). */
    {
        struct thread *parent = current;
        if (parent)
        {
            t->uid = parent->uid;   t->euid = parent->euid; t->suid = parent->suid;
            t->gid = parent->gid;   t->egid = parent->egid; t->sgid = parent->sgid;
            t->role     = parent->role;
            t->caps_eff = parent->caps_eff;
            t->caps_prm = parent->caps_prm;
            t->caps_inh = parent->caps_inh;
        }
    }

    t->cpu = (current ? (cpu_id_t)current->cpu : 0);
    rq_push(t);

    klog("Sched: spawned user thread '%s' pid=%d rsp=0x%lx\n", t->name, t->pid, t->rsp);
    return t;
}

int sched_set_current_image(struct mmu_root *mmu, void *rip, void *user_rsp,
                            uint64_t rflags, const char *name)
{
    struct thread *t = current;
    if (!t || !t->syscall_iret)
        return -1;
    struct mmu_root *old = t->mmu;
    t->mmu = mmu;
    t->user_rsp = (uint64_t)user_rsp;
    t->syscall_iret[0] = (uint64_t)rip;
    t->syscall_iret[2] = rflags;
    t->syscall_iret[3] = (uint64_t)user_rsp;
    int i;
    for (i = 0; name[i] && i < 15; i++)
        t->name[i] = name[i];
    t->name[i] = 0;
    vmm_switch(mmu);
    if (old && old != mmu && old != vmm_kernel_root())
        vmm_free_root(old);
    return 0;
}

static void reap_zombies(void)
{
    struct thread *prev = 0;
    struct thread *z = zombie_head;
    while (z)
    {
        struct thread *nxt = z->next;
        /* Keep zombies whose parent is still alive so it can waitpid() them.
           Orphans (parent gone) or parentless threads are reaped here. */
        if (z->parent_pid == 0 || !thread_find_by_pid(z->parent_pid))
        {
            if (z->stack_base)
            {
                uint64_t stack_frames = (THREAD_STACK_SIZE + PAGE_SIZE - 1) / PAGE_SIZE;
                pmm_free_frames(z->stack_base, stack_frames);
                z->stack_base = 0;
            }
            vmm_free_root(z->mmu);
            z->mmu = 0;
            kfree(z);
            if (prev)
                prev->next = nxt;
            else
                zombie_head = nxt;
        }
        else
        {
            prev = z;
        }
        z = nxt;
    }
}

void sched_yield(void)
{
    reap_zombies();
    sched_check_init();

    if (!rq_any())
        return;

    struct thread *old = current;
    old->state = THREAD_READY;
    old->quantum = THREAD_QUANTUM;

    struct thread *next = rq_next_after(old);
    if (!next)
        next = sched_steal_work();
    if (!next)
        next = cpu_idle((uint32_t)old->cpu);

    if (!next)
        return;

    current = next;
    current->state = THREAD_RUNNING;
    current->quantum = THREAD_QUANTUM;

    vmm_switch(current->mmu);
    /* Save the outgoing thread's FPU/SSE state, then make the new
       context start from the new thread's saved state. */
    save_fpu_state((void *)old->fpu_area);
    restore_fpu_state((void *)current->fpu_area);
    context_switch(&old->rsp, current->rsp, current->kstack_top);
}

void sched_exit(int status)
{
    struct thread *self = current;
    self->state = THREAD_ZOMBIE;
    self->exit_status = status;
    thread_close_fds(self);
    klog("Sched: '%s' (pid=%d) exiting status=%d\n", self->name, self->pid, status);

    if (self == g_init_thread)
    {
        g_init_dead = 1;
        klog("Sched: init (pid=%d) exited -- will respawn\n", self->pid);
    }

    rq_remove(self);

    self->next = zombie_head;
    zombie_head = self;

    if (self->parent_pid > 0)
    {
        struct thread *parent = thread_find_by_pid(self->parent_pid);
        if (parent && parent->state == THREAD_BLOCKED)
            parent->state = THREAD_READY;
    }

    struct thread *next = rq_head((uint32_t)self->cpu);
    if (!next)
        next = sched_steal_work();
    if (!next)
        next = cpu_idle((uint32_t)self->cpu);
    if (!next)
        next = &main_thread;

    current = next;
    current->state = THREAD_RUNNING;
    current->quantum = THREAD_QUANTUM;

    vmm_switch(current->mmu);
    /* Save the outgoing thread's FPU/SSE state, then make the new
       context start from the new thread's saved state. */
    save_fpu_state((void *)self->fpu_area);
    restore_fpu_state((void *)current->fpu_area);
    context_switch(&self->rsp, current->rsp, current->kstack_top);
}

void sched_tick(void)
{
    if (current && current->quantum > 0)
        current->quantum--;

    /* Wake any threads whose sleep deadline has passed. */
    uint64_t now = clock_mono_ns();
    for (uint32_t i = 0; i < (uint32_t)cpu_count(); i++)
    {
        struct thread *t = rq_head(i);
        if (!t)
            continue;
        do {
            if (t->state == THREAD_BLOCKED &&
                t->sleep_deadline_ns != 0 &&
                now >= t->sleep_deadline_ns)
            {
                t->sleep_deadline_ns = 0;
                t->state = THREAD_READY;
            }
            t = t->next;
        } while (t != rq_head(i));
    }
}

/* Block the calling thread for at least ns nanoseconds.
   Returns immediately if ns == 0. */
void sched_sleep_ns(uint64_t ns)
{
    if (ns == 0)
        return;
    current->sleep_deadline_ns = clock_mono_ns() + ns;
    sched_suspend();
}

struct thread *sched_current(void)
{
    return current;
}

static struct thread *thread_find_by_pid(int pid)
{
    if (pid <= 0)
        return 0;
    if (current && current->pid == pid)
        return current;
    if (main_thread.pid == pid)
        return &main_thread;
    for (uint32_t i = 0; i < (uint32_t)cpu_count(); i++)
    {
        if (g_idle_threads[i].pid == pid)
            return &g_idle_threads[i];
    }
    for (uint32_t i = 0; i < (uint32_t)cpu_count(); i++)
    {
        struct thread *t = rq_head(i);
        if (!t)
            continue;
        do {
            if (t->pid == pid)
                return t;
            t = t->next;
        } while (t != rq_head(i));
    }
    return 0;
}

struct thread *sched_find_by_pid(int pid)
{
    return thread_find_by_pid(pid);
}

void sched_mark_init(struct thread *t)
{
    g_init_thread = t;
}

int sched_is_protected(struct thread *t)
{
    if (t == &main_thread)
        return 1;
    for (uint32_t i = 0; i < (uint32_t)CPU_MAX; i++)
    {
        if (t == &g_idle_threads[i])
            return 1;
    }
    return 0;
}

/* Guard the kernel's own threads (main/idle) against being killed.
   Returns 0 if the kill may proceed, or a negative errno to block it.
   A privileged caller (non-USER) attempting to kill main/idle is a fatal
   mistake, so the kernel panics rather than silently allowing it. */
int sched_protected_kill(struct thread *victim, struct thread *killer)
{
    if (!sched_is_protected(victim))
        return 0;
    if (killer && killer->role != ROLE_SYSTEM)
        return -EPERM;
    kernel_panic(victim == &main_thread ? "Attempted to kill main!"
                                        : "Attempted to kill idle!");
    return 0; /* unreachable */
}

/* If the userspace init process died, reap its zombie and respawn it. */
static void sched_check_init(void)
{
    if (!g_init_dead)
        return;
    g_init_dead = 0;
    if (g_init_thread)
    {
        sched_reap_zombie(g_init_thread);
        g_init_thread = 0;
    }
    kernel_respawn_init();
}

void sched_foreach(void (*fn)(struct thread *, void *), void *arg)
{
    if (!fn)
        return;
    if (current)
        fn(current, arg);
    if (&main_thread != current)
        fn(&main_thread, arg);
    for (uint32_t i = 0; i < (uint32_t)cpu_count(); i++)
    {
        if (&g_idle_threads[i] != current && &g_idle_threads[i] != &main_thread)
            fn(&g_idle_threads[i], arg);
    }
    for (uint32_t i = 0; i < (uint32_t)cpu_count(); i++)
    {
        struct thread *start = rq_head(i);
        if (!start)
            continue;
        struct thread *t = start;
        do {
            if (t != current && t != &main_thread)
                fn(t, arg);
            t = t->next;
        } while (t != start);
    }
}

void sched_suspend(void)
{
    if (!rq_any())
    {
        hal_cpu_halt();
        return;
    }

    struct thread *old = current;
    struct thread *next = rq_next_after(old);
    if (!next)
        next = sched_steal_work();
    if (!next)
        next = cpu_idle((uint32_t)old->cpu);
    if (!next)
    {
        hal_cpu_halt();
        return;
    }

    old->state = THREAD_BLOCKED;

    current = next;
    current->state = THREAD_RUNNING;
    current->quantum = THREAD_QUANTUM;

    vmm_switch(current->mmu);
    /* Save the outgoing thread's FPU/SSE state, then make the new
       context start from the new thread's saved state. */
    save_fpu_state((void *)old->fpu_area);
    restore_fpu_state((void *)current->fpu_area);
    context_switch(&old->rsp, current->rsp, current->kstack_top);
}

void sched_wake(struct thread *t)
{
    if (!t)
        return;
    if (t->state == THREAD_BLOCKED)
        t->state = THREAD_READY;
}

struct thread *sched_child_zombie(int parent_pid, int pid_filter)
{
    struct thread *z = zombie_head;
    while (z)
    {
        if (z->parent_pid == parent_pid &&
            (pid_filter <= 0 || z->pid == pid_filter))
            return z;
        z = z->next;
    }
    return 0;
}

int sched_has_child(int parent_pid)
{
    for (uint32_t i = 0; i < (uint32_t)cpu_count(); i++)
    {
        struct thread *start = rq_head(i);
        if (!start)
            continue;
        struct thread *t = start;
        do {
            if (t->parent_pid == parent_pid)
                return 1;
            t = t->next;
        } while (t != start);
    }
    if (zombie_head)
    {
        struct thread *z = zombie_head;
        while (z)
        {
            if (z->parent_pid == parent_pid)
                return 1;
            z = z->next;
        }
    }
    return 0;
}

void sched_reap_zombie(struct thread *z)
{
    if (!z)
        return;
    if (zombie_head == z)
        zombie_head = z->next;
    else if (zombie_head)
    {
        struct thread *p = zombie_head;
        while (p->next && p->next != z)
            p = p->next;
        if (p->next == z)
            p->next = z->next;
    }
    if (z->stack_base)
    {
        uint64_t stack_frames = (THREAD_STACK_SIZE + PAGE_SIZE - 1) / PAGE_SIZE;
        pmm_free_frames(z->stack_base, stack_frames);
        z->stack_base = 0;
    }
    vmm_free_root(z->mmu);
    z->mmu = 0;
    kfree(z);
}

int sched_enum_procs(struct proc_info *buf, int max)
{
    int n = 0;
    if (!buf || max <= 0)
        return 0;

    #define ADD(t) do { \
        if (n < max && (t)) { \
            buf[n].pid = (t)->pid; \
            buf[n].parent_pid = (t)->parent_pid; \
            buf[n].state = (t)->state; \
            buf[n].uid = (int)(t)->uid; \
            int _i; \
            for (_i = 0; _i < 15 && (t)->name[_i]; _i++) \
                buf[n].name[_i] = (t)->name[_i]; \
            buf[n].name[_i] = 0; \
            n++; \
        } \
    } while (0)

    ADD(&main_thread);
    for (uint32_t i = 0; i < (uint32_t)cpu_count(); i++)
        ADD(&g_idle_threads[i]);
    if (current && current != &main_thread)
        ADD(current);
    
    for (uint32_t i = 0; i < (uint32_t)cpu_count(); i++)
    {
        struct thread *start = rq_head(i);
        if (!start)
            continue;
        struct thread *t = start;
        do {
            if (t != &main_thread && t != current)
                ADD(t);
            t = t->next;
        } while (t != start);
    }
    
    if (zombie_head)
    {
        struct thread *z = zombie_head;
        while (z)
        {
            if (z != &main_thread && !is_idle(z) && z != current)
                ADD(z);
            z = z->next;
        }
    }

    #undef ADD
    return n;
}

/* Phase 6: affinity. Set the owning logical CPU of a thread; a READY
   thread moves between per-CPU runqueues. Task migration: the
   target CPU is notified with the reschedule IPI (vector 0x34). */
int sched_set_affinity(struct thread *t, cpu_id_t cpu)
{
    if (!t)
        return -EINVAL;
    if (cpu >= (cpu_id_t)cpu_count())
        return -EINVAL;
    if (t->cpu != cpu)
    {
        if (t->state == THREAD_READY)
            rq_remove(t);
        t->cpu = cpu;
        if (t->state == THREAD_READY)
            rq_push(t);
        struct cpu_info *ci = cpu_get((cpu_id_t)cpu);
        if (ci && !ci->is_bsp)
            apic_send_ipi(ci->apic_id, IPI_VECTOR_RESCHEDULE);
    }
    return 0;
}

cpu_id_t sched_get_affinity(struct thread *t)
{
    if (!t)
        return 0;
    return t->cpu;
}
