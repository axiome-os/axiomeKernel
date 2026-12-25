#include "sched.h"
#include "arch_mmu.h"
#include "clock.h"
#include "apic.h"
#include "printk.h"
#include "slab.h"
#include "pmm.h"
#include "vmm.h"
#include "string.h"
#include "hal/cshim.h"
#include "drm/axw_dev.h"
#include "pty.h"
#include "signal.h"
#include "cpu.h"
#include "smp.h"
#include "spinlock.h"
#include "lockdebug.h"
#include "mutex.h"
#include "futex.h"
extern void mce_process_pending(void);
extern void xhci_mutex_release_all(struct thread *me);
extern void sock_ref_entry(int entry);
extern void sock_release_entry(int entry);

void context_switch(uint64_t *old_rsp, uint64_t new_rsp,
                    uint64_t new_kstack_top, int enable_if);
extern void user_iret_stub(void);
extern char bootstrap_stack_top;

/* ---- SMP scheduler state ----
   Each CPU owns a runqueue (struct cpu.rq): a circular list of the
   threads assigned to it, including the running one. The idle thread is
   per-CPU and not on any list. sched_current() reads the GS-based
   per-CPU current pointer, so every caller site is unchanged.
   Locking: s_sched_lock guards cross-CPU structures (zombie list, pid
   counter, init-respawn state, placement/steal decisions); each
   runqueue lock guards its list. Order is always sched -> rq (ascending
   CPU id when two runqueues are held). Switch tails (yield/suspend/
   exit) run with local IRQs off from pick through context_switch so a
   timer IRQ cannot nest into the hand-off; tick/wake use IRQ-safe
   variants. A thread is marked RUNNING and installed as cpu->current
   under its runqueue lock before the lock is dropped, so no other CPU
   can pick it in the window before the switch. */
static spinlock_t s_sched_lock = SPINLOCK_INIT;
/* Diagnostic counters for /proc/smp (steal scan cost accounting). */
static uint64_t s_steal_attempts;
static uint64_t s_steal_moved;

void sched_steal_stats(uint64_t *attempts, uint64_t *moved)
{
    if (attempts)
        *attempts = __atomic_load_n(&s_steal_attempts, __ATOMIC_RELAXED);
    if (moved)
        *moved = __atomic_load_n(&s_steal_moved, __ATOMIC_RELAXED);
}

static struct thread main_thread;
static struct thread *s_zombie_head;
static int s_next_pid = 1;
/* Per-CPU hybrid-scheduler state (§11.1 cpu_rq): bucket/group fair
 * entities, the candidate buffer used by fair_pick, and the minimum
 * vruntime mirror. Guarded by each CPU's rq lock. Static storage keeps
 * this out of interrupt stacks. */
static struct fair_cpu_state s_fair[AX_MAX_CPUS];
/* Foreground application group (§7.2): set by the window server via
 * sched_set_foreground(); its group weight doubles within its bucket. */
static volatile int s_foreground_group;

#ifdef SCHED_POLICY_CYCLE_REPORT
void sched_policy_cycle_report(struct rb_node *n)
{
    static int reported;
    if (reported)
        return;
    reported = 1;
    printk("SCHED_TREE_CYCLE node=%p key=%lu val=%lu parent=%p left=%p "
           "right=%p\n", (void *)n, (unsigned long)n->key,
           (unsigned long)n->val, (void *)n->parent, (void *)n->left,
           (void *)n->right);
}
#endif
/* §10 energy policy input: set by the platform's power management. */
static volatile int s_on_battery;

void sched_set_power_state(int on_battery)
{
    s_on_battery = on_battery ? 1 : 0;
}

int sched_get_power_state(void)
{
    return s_on_battery;
}

int sched_bucket_vruntime(uint32_t cpu_id, int qos, uint64_t *out)
{
    if (!out || qos < 0 || qos >= QOS_NR || cpu_id >= cpu_count())
        return -1;
    struct cpu *cpu = &g_cpus[cpu_id];
    unsigned long flags = spin_lock_irq(&cpu->rq.lock);
    *out = s_fair[cpu_id].buckets[qos].ent.vruntime;
    spin_unlock_irq(&cpu->rq.lock, flags);
    return 0;
}

/* The userspace init process. If it ever exits (killed or naturally), the
   scheduler respawns it on the next yield. */
static struct thread *g_init_thread;
static volatile int g_init_dead;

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
    if (!f->used)
        return;
    if (f->kind == FD_SOCKET)
    {
        sock_ref_entry((int)(uintptr_t)f->priv - 1);
        return;
    }
    if (!f->node)
        return;
    if (f->kind == FD_VNODE)
    {
        f->node->refcount++;
        if (f->priv && PTY_PRIV_IS((uintptr_t)f->priv))
            pty_ref(PTY_PRIV_INDEX((uintptr_t)f->priv),
                    PTY_PRIV_IS_MASTER((uintptr_t)f->priv));
        else if (f->priv)
            axw_dev_ref_conn((int)(uintptr_t)f->priv - 1);
    }
    else if (f->kind == FD_PIPE)
    {
        struct pipe *p = (struct pipe *)f->node->priv;
        if (p)
        {
            unsigned long pf = spin_lock_irq(&p->lock);
            if (f->node->type == VFS_PIPE_R) p->nreaders++;
            else if (f->node->type == VFS_PIPE_W) p->nwriters++;
            spin_unlock_irq(&p->lock, pf);
        }
        f->node->refcount++;
    }
}

static void thread_inherit_vfs(struct thread *t, struct thread *parent,
                               int close_cloexec)
{
    if (!parent)
        return;
    for (int i = 0; i < MAX_FD; i++)
    {
        /* Close-on-exec descriptors (pipe ends) are not inherited by a
           spawned image; dup2 has already cleared the flag on the wired
           stdin/stdout slots. Stdio slots are always inherited.
           fork() children DO inherit them (POSIX: CLOEXEC closes at the
           subsequent execve, and axterm's fork+dup2+execve flow depends
           on inheriting its pipe ends across fork). */
        if (close_cloexec && i >= 3 && parent->fds[i].used &&
            (parent->fds[i].flags & O_CLOEXEC))
        {
            t->fds[i].used = 0;
            t->fds[i].kind = FD_FREE;
            t->fds[i].node = 0;
            t->fds[i].off = 0;
            t->fds[i].priv = 0;
            continue;
        }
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
        if (f->kind == FD_SOCKET)
        {
            sock_release_entry((int)(uintptr_t)f->priv - 1);
            f->priv = 0;
        }
        else if (f->kind == FD_VNODE)
        {
            if (f->priv && PTY_PRIV_IS((uintptr_t)f->priv))
            {
                int pidx = PTY_PRIV_INDEX((uintptr_t)f->priv);
                if (PTY_PRIV_IS_MASTER((uintptr_t)f->priv))
                    pty_close_master(pidx);
                else
                    pty_close_slave(pidx);
                f->priv = 0;
            }
            else if (f->priv) { axw_dev_close_conn((int)(uintptr_t)f->priv - 1); f->priv = 0; }
            vfs_release(f->node);
        }
        else if (f->kind == FD_PIPE && f->node)
        {
            struct pipe *p = (struct pipe *)f->node->priv;
            struct thread *wake_t = 0;
            struct thread *wake_w = 0;
            int do_free = 0;
            if (p)
            {
                unsigned long pf = spin_lock_irq(&p->lock);
                if (f->node->type == VFS_PIPE_R) p->nreaders--;
                else if (f->node->type == VFS_PIPE_W) p->nwriters--;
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
            if (f->node->refcount > 0) f->node->refcount--;
            if (f->node->refcount == 0) kfree(f->node);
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

static void sched_check_init(void);

int sched_new_pid(void)
{
    return __atomic_add_fetch(&s_next_pid, 1, __ATOMIC_ACQ_REL) - 1;
}

struct thread *sched_current(void)
{
    struct cpu *cpu = cpu_current();
    return cpu ? cpu->current : 0;
}

static void thread_trampoline(void)
{
    struct thread *t = sched_current();
    t->func(t->arg);
    sched_exit(0);
}

static void idle_func(void *arg)
{
    (void)arg;
    while (1)
    {
        /* Nothing runs here: skip the 1 ms tick (see apic.c) so idle
           CPUs stop waking from HLT a thousand times a second. IRQs off
           around the read-modify-write of this CPU's deadline state. */
        hal_cpu_irq_disable();
        apic_timer_idle_defer();
        hal_cpu_irq_enable();
        hal_cpu_halt();
        sched_yield();
    }
}

/* ---- runqueue primitives (rq lock held by caller) ---- */

static void rq_insert_locked(struct cpu *cpu, struct thread *t)
{
    if (t->sched_cls == SCHED_CLASS_FAIR)
    {
        struct fair_group_ent *g =
            fair_group_ent_get(&s_fair[cpu->id], t->group_id, t->qos, 1);
        g->n_threads++;
    }
    if (!cpu->rq.head)
    {
        t->next = t;
        t->prev = t;
        cpu->rq.head = t;
        return;
    }
    t->next = cpu->rq.head;
    t->prev = cpu->rq.head->prev;
    cpu->rq.head->prev->next = t;
    cpu->rq.head->prev = t;
}

static void rq_remove_locked(struct cpu *cpu, struct thread *t)
{
    if (t->sched_cls == SCHED_CLASS_FAIR)
    {
        struct fair_cpu_state *st = &s_fair[cpu->id];
        struct fair_group_ent *g =
            fair_group_ent_get(st, t->group_id, t->qos, 0);
        if (g)
        {
            g->n_threads--;
            fair_group_ent_release(st, g);
        }
    }
    if (t->next == t)
    {
        cpu->rq.head = 0;
    }
    else
    {
        t->prev->next = t->next;
        t->next->prev = t->prev;
        if (cpu->rq.head == t)
            cpu->rq.head = t->next;
    }
    t->next = t;
    t->prev = t;
}

/* Runnable = READY + RUNNING: placement/balance decisions must see a
   CPU running a busy thread as loaded, not empty (the idle thread is
   unlisted, so a lone RUNNING thread counts 1 here). */
static int rq_runnable_count_locked(struct cpu *cpu)
{
    int n = 0;
    struct thread *head = cpu->rq.head;
    if (!head)
        return 0;
    struct thread *t = head;
    do {
        if (t->state == THREAD_READY || t->state == THREAD_RUNNING)
            n++;
        t = t->next;
    } while (t != head);
    return n;
}

static int rq_runnable_count(struct cpu *cpu)
{
    unsigned long flags = spin_lock_irq(&cpu->rq.lock);
    int n = rq_runnable_count_locked(cpu);
    spin_unlock_irq(&cpu->rq.lock, flags);
    return n;
}

int sched_runnable_on(uint32_t cpu_id)
{
    struct cpu *cpu = cpu_by_id(cpu_id);
    if (!cpu)
        return 0;
    return rq_runnable_count(cpu);
}

/* ---- hybrid scheduler helpers (synthesis_scheduler.md) ----
   All *_locked helpers require the CPU's rq lock. Pick/charge/place
   operate on the thread's own context; a thread running on behalf of
   a blocked donor (§8 donation) resolves to the donor's context via
   fair_eff_thread() for picking and charging, so owner runtime is
   charged to the donor exactly as §8 requires. */

static void fair_invariant_check(struct cpu *cpu, const char *where);
static void fair_invariant_check_ex(struct cpu *cpu, const char *where,
                                    struct thread *excl);

static uint32_t cpu_capacity_of(struct cpu *cpu)
{
    return cpu->capacity ? cpu->capacity : 1024;
}

static int thread_runnable_state(int state)
{
    return state == THREAD_READY || state == THREAD_RUNNING ||
           state == THREAD_SWITCHING;
}

static uint32_t group_weight_of(struct thread *t)
{
    if (cpu_schedfg_disabled())
        return 1;
    return (s_foreground_group == t->group_id) ? 2 : 1;
}

static void thread_priority_sync(struct thread *t)
{
    if (t->sched_cls == SCHED_CLASS_IDLE)
        t->priority = 0;
    else if (t->sched_cls == SCHED_CLASS_DEADLINE)
        t->priority = 2;
    else
        t->priority = (t->qos == QOS_INTERACTIVE) ? 2 : 1;
}

/* Fresh-thread scheduling defaults: group == own pid (one thread per
 * process in this kernel), slice from the QoS table, no donation. */
static void thread_sched_defaults(struct thread *t, int cls, int qos,
                                  int qos_max)
{
    t->dl.runtime = 0;
    t->dl.deadline = 0;
    t->dl.period = 0;
    t->dl.budget = 0;
    t->dl.abs_deadline = 0;
    t->dl.period_start = 0;
    t->sched_cls = (uint8_t)cls;
    t->qos = (uint8_t)qos;
    t->qos_max = (uint8_t)qos_max;
    t->qos_tagged = 0;
    t->group_id = t->pid;
    t->prev_cpu_id = -1;
    t->donate_to = 0;
    t->donate_from = 0;
    t->dl_node.in_tree = 0;
    t->dl_node.abs_deadline = 0;
    t->dl_node.aux = t;
    t->dl_node.node.parent = 0;
    t->dl_node.node.left = 0;
    t->dl_node.node.right = 0;
    t->dl_node.node.red = 0;
    t->run_burst_ns = 0;
    t->burst_avg_ns = 0;
    t->util_permille = 0;
    fair_ent_init(&t->fair, 1, sched_qos_slice_ns(qos));
    thread_priority_sync(t);
}

/* Resolve the effective scheduling context of a runnable thread: a
 * thread with an active donor runs on the donor's context, following
 * the chain transitively with a bounded walk (§8). A donor that is no
 * longer BLOCKED (woken) stops the chain, and so does a donor that
 * lives on another CPU: its fair entity belongs to that CPU's trees,
 * which this CPU must never mutate (charging it here would corrupt
 * them - observed as an RB-tree cycle). */
static struct thread *fair_eff_thread(struct thread *t, uint32_t cpu_id)
{
    struct thread *e = t;
    int depth = 0;
    while (e && e->donate_from && depth < 16)
    {
        struct thread *d = e->donate_from;
        if (!d || d == e || d->state != THREAD_BLOCKED ||
            d->cpu_id != (int)cpu_id)
            break;
        e = d;
        depth++;
    }
    return e;
}

/* Final owner of a donation chain (§8): follow donate_to while the
 * lender is blocked on its owner; the first thread that is not a
 * blocked lender ends the chain (it may be runnable or asleep). */
static struct thread *donation_resolve(struct thread *t)
{
    struct thread *x = t;
    for (int depth = 0; x && x->donate_to && depth < 32; depth++)
    {
        struct thread *o = x->donate_to;
        if (!o || o == x)
            break;
        /* Owner exiting (zombie) or already freed: end the chain here so
           we never dereference a freed thread's donate_to. */
        if (o->state == THREAD_ZOMBIE)
            break;
        x = o;
        if (x->state != THREAD_BLOCKED)
            break;
    }
    return x;
}

/* End the donation that made `t` queued (owner unreachable). Caller
 * holds t's rq lock. */
static void donation_end_locked(struct thread *t)
{
    struct thread *owner = t->donate_to;
    t->donate_to = 0;
    if (owner && owner->donate_from == t)
        owner->donate_from = 0;
}

/* Decaying utilization (§10): halved per 64 ms off-CPU. */
static void util_decay(struct thread *t, uint64_t now)
{
    if (!t->util_permille || !t->last_ran_ns)
        return;
    uint64_t el = now > t->last_ran_ns ? now - t->last_ran_ns : 0;
    uint64_t steps = el / 64000000ULL;
    if (steps >= 10)
        t->util_permille = 0;
    else if (steps)
        t->util_permille >>= steps;
}

/* Tree membership helpers: thread entities live in their group's
 * thread tree, group entities in their bucket's group tree, bucket
 * entities in the root tree, deadline nodes in the dl tree (§11.1).
 * Insert/erase happen exactly on runnable-set transitions under the
 * rq lock; place() sets vruntime/vdeadline before insertion. */
static struct fair_group_ent *thread_group_ent(struct cpu *cpu,
                                               struct thread *t, int create)
{
    return fair_group_ent_get(&s_fair[cpu->id], t->group_id, t->qos, create);
}

static void fair_tree_insert_thread_locked(struct cpu *cpu, struct thread *t)
{
    struct fair_cpu_state *st = &s_fair[cpu->id];
    if (t->sched_cls == SCHED_CLASS_DEADLINE)
    {
        t->dl_node.abs_deadline = t->dl.abs_deadline;
        t->dl_node.aux = t;
        dl_node_insert(&st->dl_tree, &t->dl_node);
        return;
    }
    if (t->sched_cls != SCHED_CLASS_FAIR)
        return;
    struct fair_group_ent *gent = thread_group_ent(cpu, t, 1);
    struct fair_bucket *bucket = &st->buckets[t->qos];
    if (gent->n_runnable == 0)
        gent->ent.weight = group_weight_of(t);
    if (bucket->n_runnable == 0)
        bucket->ent.weight = sched_qos_weight(t->qos);
    fair_insert_thread_ent(st, &t->fair, gent, bucket);
}

static void fair_tree_remove_thread_locked(struct cpu *cpu, struct thread *t)
{
    struct fair_cpu_state *st = &s_fair[cpu->id];
    if (t->sched_cls == SCHED_CLASS_DEADLINE)
    {
        dl_node_erase(&st->dl_tree, &t->dl_node);
        return;
    }
    if (t->sched_cls != SCHED_CLASS_FAIR || !t->fair.in_tree)
        return;
    struct fair_group_ent *gent = thread_group_ent(cpu, t, 0);
    struct fair_bucket *bucket = &st->buckets[t->qos];
    fair_remove_thread_ent(st, &t->fair, gent, bucket);
}

/* Group entity refcount transfer on class/QoS change (rq lock held,
 * new class/QoS already stored in t). */
static void fair_group_ref_move_locked(struct cpu *cpu, struct thread *t,
                                       int old_cls, int old_qos)
{
    struct fair_cpu_state *st = &s_fair[cpu->id];
    if (old_cls == SCHED_CLASS_FAIR)
    {
        struct fair_group_ent *g =
            fair_group_ent_get(st, t->group_id, old_qos, 0);
        if (g)
        {
            g->n_threads--;
            fair_group_ent_release(st, g);
        }
    }
    if (t->sched_cls == SCHED_CLASS_FAIR)
    {
        struct fair_group_ent *g =
            fair_group_ent_get(st, t->group_id, t->qos, 1);
        g->n_threads++;
    }
}

static void rb_rebuild(struct rb_node *n)
{
    if (!n)
        return;
    rb_rebuild(n->left);
    rb_rebuild(n->right);
    rb_pull(n);
}

/* Queue-relative virtual times (§11.1 wrap note): when a CPU's
 * virtual time crosses the rebase threshold, subtract the queue
 * minimum from every fair entity on the CPU (common shift preserves
 * tree order and lags, which are differences) and rebuild the
 * subtree augmentation. Deadline absolute times are wall-clock and
 * are not shifted. rq lock held. */
static void fair_rebase_cpu_locked(struct cpu *cpu)
{
    struct fair_cpu_state *st = &s_fair[cpu->id];
    uint64_t base = ~0ULL;
    if (st->root.root && st->root.root->min_val < base)
        base = st->root.root->min_val;
    struct thread *head = cpu->rq.head;
    if (head)
    {
        struct thread *t = head;
        do {
            if (t->sched_cls == SCHED_CLASS_FAIR &&
                t->fair.vruntime < base)
                base = t->fair.vruntime;
            t = t->next;
        } while (t != head);
    }
    for (int i = 0; i < FAIR_MAX_GROUPS; i++)
    {
        if (st->groups[i].used && st->groups[i].ent.vruntime < base)
            base = st->groups[i].ent.vruntime;
    }
    if (base == ~0ULL || base == 0)
        return;
    if (head)
    {
        struct thread *t = head;
        do {
            if (t->sched_cls == SCHED_CLASS_FAIR)
            {
                t->fair.vruntime -= base;
                t->fair.vdeadline = t->fair.vdeadline >= base
                                        ? t->fair.vdeadline - base
                                        : t->fair.vruntime;
                fair_ent_sync(&t->fair);
            }
            t = t->next;
        } while (t != head);
    }
    for (int i = 0; i < FAIR_MAX_GROUPS; i++)
    {
        struct fair_group_ent *g = &st->groups[i];
        if (!g->used)
            continue;
        g->ent.vruntime -= base;
        g->ent.vdeadline = g->ent.vdeadline >= base
                               ? g->ent.vdeadline - base
                               : g->ent.vruntime;
        fair_ent_sync(&g->ent);
        rb_rebuild(g->threads.root);
    }
    for (int q = 0; q < QOS_NR; q++)
    {
        struct fair_bucket *b = &st->buckets[q];
        b->ent.vruntime -= base;
        b->ent.vdeadline = b->ent.vdeadline >= base
                               ? b->ent.vdeadline - base
                               : b->ent.vruntime;
        fair_ent_sync(&b->ent);
        rb_rebuild(b->groups.root);
    }
    rb_rebuild(st->root.root);
}

/* Save lag/credit as a thread leaves its CPU's runnable set (§6.4):
 * thread lag vs its group siblings, group lag vs its QoS bucket (when
 * the last runnable group member leaves), bucket lag vs the fair root
 * (when the last runnable bucket member leaves), all from tree sums
 * in O(log n). Also folds the burst just ended into the decaying
 * run-before-sleep average (§7.1) and removes the thread from the
 * trees. */
static void fair_detach_locked(struct cpu *cpu, struct thread *t)
{
    if (!t)
        return;
    if (t->run_burst_ns)
    {
        if (!t->burst_avg_ns)
            t->burst_avg_ns = t->run_burst_ns;
        else
            t->burst_avg_ns = t->burst_avg_ns * 3 / 4 + t->run_burst_ns / 4;
        t->run_burst_ns = 0;
    }
    if (t->sched_cls == SCHED_CLASS_DEADLINE)
    {
        struct fair_cpu_state *st = &s_fair[cpu->id];
        dl_node_erase(&st->dl_tree, &t->dl_node);
        return;
    }
    if (t->sched_cls != SCHED_CLASS_FAIR || !t->fair.in_tree)
        return;
    if (t->qos >= QOS_NR)
        t->qos = QOS_DEFAULT;
    struct fair_cpu_state *st = &s_fair[cpu->id];
    struct fair_group_ent *gent = thread_group_ent(cpu, t, 0);
    struct fair_bucket *bucket = &st->buckets[t->qos];
    if (!gent)
        return;

    if (fair_weight_before(&gent->threads, &t->fair.node) > 0)
        t->fair.vlag = fair_lag_diff(
            fair_avg_excl(&gent->threads, &t->fair.node), t->fair.vruntime);
    else
        t->fair.vlag = 0;

    if (gent->n_runnable == 1)
    {
        if (fair_weight_before(&bucket->groups, &gent->ent.node) > 0)
            gent->ent.vlag = fair_lag_diff(
                fair_avg_excl(&bucket->groups, &gent->ent.node),
                gent->ent.vruntime);
        else
            gent->ent.vlag = 0;
        if (bucket->n_runnable == 1)
        {
            if (fair_weight_before(&st->root, &bucket->ent.node) > 0)
                bucket->ent.vlag = fair_lag_diff(
                    fair_avg_excl(&st->root, &bucket->ent.node),
                    bucket->ent.vruntime);
            else
                bucket->ent.vlag = 0;
        }
    }
    fair_tree_remove_thread_locked(cpu, t);
}

/* Place a thread entering a CPU's runnable set (§6.4, §9.4): each
 * level re-enters relative to its current tree average with stored
 * lag scaled by (W + w) / W and credit clamped to one slice;
 * migration carries the lag saved by fair_detach_locked() on the
 * source queue. Deadline threads apply the CBS wakeup rules (§5.2)
 * and join the deadline tree. */
static void fair_place_locked(struct cpu *cpu, struct thread *t)
{
    uint64_t now = clock_mono_ns();
    t->fair.slice_ns = (uint32_t)sched_eff_slice_ns(t->qos, t->burst_avg_ns,
                                                    t->qos_tagged);
    t->fair.weight = 1;
    t->last_charge_ns = now;
    t->fair.aux = t;
    if (t->sched_cls == SCHED_CLASS_DEADLINE)
    {
        sched_dl_on_wakeup(&t->dl, now);
        t->dl_node.abs_deadline = t->dl.abs_deadline;
        t->dl_node.aux = t;
        {
            struct fair_cpu_state *st = &s_fair[cpu->id];
            dl_node_insert(&st->dl_tree, &t->dl_node);
        }
        return;
    }
    if (t->sched_cls != SCHED_CLASS_FAIR)
    {
        t->fair.vlag = 0;
        return;
    }
    if (t->qos >= QOS_NR)
        t->qos = QOS_DEFAULT;
    struct fair_cpu_state *st = &s_fair[cpu->id];
    if (t->fair.in_tree)
        fair_tree_remove_thread_locked(cpu, t);
    struct fair_bucket *bucket = &st->buckets[t->qos];
    bucket->ent.weight = sched_qos_weight(t->qos);

    int existed = fair_group_ent_get(st, t->group_id, t->qos, 0) != 0;
    struct fair_group_ent *gent = thread_group_ent(cpu, t, 1);
    gent->ent.weight = group_weight_of(t);
    uint64_t gent_old_vr = gent->ent.vruntime;
    int gent_was_active = gent->ent.in_tree;
    int bucket_was_active = bucket->ent.in_tree;

    if (!bucket_was_active)
    {
        if (st->root.root)
            bucket->ent.vruntime = fair_lag_place(
                rb_avg(&st->root), bucket->ent.vlag, st->root.root->wsum,
                bucket->ent.weight, t->fair.slice_ns, bucket->ent.weight);
        bucket->ent.slice_ns = t->fair.slice_ns;
        fair_ent_request_begin(&bucket->ent);
    }
    if (!gent_was_active)
    {
        if (bucket->groups.root)
        {
            gent->ent.vruntime = fair_lag_place(
                rb_avg(&bucket->groups), gent->ent.vlag,
                bucket->groups.root->wsum, gent->ent.weight,
                t->fair.slice_ns, gent->ent.weight);
        }
        else if (!existed)
        {
            /* Sole group in its bucket: align rates with the bucket. */
            gent->ent.vruntime =
                bucket->ent.vruntime * bucket->ent.weight / gent->ent.weight;
        }
        gent->ent.slice_ns = t->fair.slice_ns;
        fair_ent_request_begin(&gent->ent);
    }

    /* Thread level within the group. */
    if (gent->threads.root && gent->threads.root->wsum > 0)
    {
        t->fair.vruntime = fair_lag_place(
            rb_avg(&gent->threads), t->fair.vlag,
            gent->threads.root->wsum, 1, t->fair.slice_ns, 1);
    }
    else if (existed)
    {
        /* Sole thread re-entering with its group: keep its stored
         * (epoch-current) vruntime, shifted by the group's own
         * re-placement so levels track each other. */
        int64_t delta = fair_lag_diff(gent->ent.vruntime, gent_old_vr);
        int64_t shifted = (int64_t)t->fair.vruntime +
                          delta * (int64_t)gent->ent.weight;
        t->fair.vruntime = shifted < 0 ? 0 : (uint64_t)shifted;
    }
    else
    {
        t->fair.vruntime = gent->ent.vruntime * gent->ent.weight;
    }
    fair_ent_request_begin(&t->fair);
    fair_tree_insert_thread_locked(cpu, t);
}

/* Charge a running thread for the interval since its last stamp,
 * resolving donation first: a donated-to owner charges its donor's
 * thread, group and bucket entities (or the donor's CBS budget) at
 * their weights (§8). Also accumulates the burst and utilization
 * estimates. Idempotent within one instant via last_charge_ns. */
static void fair_charge_locked(struct cpu *cpu, struct thread *t,
                               uint64_t now)
{
    if (!t || !cpu || t == cpu->idle)
        return;
    if (!t->last_charge_ns)
    {
        t->last_charge_ns = now;
        t->last_tick = cpu->ticks;
        return;
    }
    uint64_t delta = now > t->last_charge_ns ? now - t->last_charge_ns : 0;
    t->last_charge_ns = now;
    t->last_tick = cpu->ticks;
    if (!delta)
        return;

    t->cpu_time_ns += delta;
    t->util_permille += (1024 - t->util_permille) / 64;
    if (t->util_permille > 1024)
        t->util_permille = 1024;

    struct thread *eff = fair_eff_thread(t, cpu->id);
    eff->run_burst_ns += delta;
    if (eff->sched_cls == SCHED_CLASS_DEADLINE)
    {
        sched_dl_charge(&eff->dl, delta, cpu_capacity_of(cpu));
        if (eff->dl.budget == 0)
            t->quantum = 0; /* throttled: timer path switches away */
        return;
    }
    if (eff->sched_cls != SCHED_CLASS_FAIR)
        return;
    if (eff->qos >= QOS_NR)
        eff->qos = QOS_DEFAULT;

    struct fair_cpu_state *st = &s_fair[cpu->id];
    eff->fair.slice_ns = (uint32_t)sched_eff_slice_ns(
        eff->qos, eff->burst_avg_ns, eff->qos_tagged);
    eff->fair.weight = 1;
    /* Never allocate a group slot while charging: this runs for the
       exiting thread too (sched_switch_tail charges `old`), after
       sched_exit already freed its slot via rq_remove. Creating a
       fresh slot here leaked one group slot per exited thread
       (n_threads=0, never released); once the per-CPU table filled,
       threads landed in the shared overflow slot, whose overwritten
       group_id made detach a no-op and left stale fair entities in
       the trees for rq_pick to resurrect. A missing slot just means
       there is no group tree to charge (gent==NULL paths below). */
    struct fair_group_ent *gent =
        fair_group_ent_get(st, eff->group_id, eff->qos, 0);
    if (eff->fair.in_tree && gent)
        fair_ent_charge_tree(&gent->threads, &eff->fair, delta);
    else
    {
        fair_ent_charge(&eff->fair, delta);
        fair_ent_sync(&eff->fair);
    }

    if (gent)
    {
        gent->ent.weight = group_weight_of(eff);
        if (gent->threads.root)
            gent->ent.slice_ns = gent->threads.root->min_slice;
        if (gent->ent.in_tree)
            fair_ent_charge_tree(&st->buckets[eff->qos].groups, &gent->ent,
                                 delta);
        else
        {
            fair_ent_charge(&gent->ent, delta);
            fair_ent_sync(&gent->ent);
        }
    }

    struct fair_bucket *bucket = &st->buckets[eff->qos];
    bucket->ent.weight = sched_qos_weight(eff->qos);
    if (bucket->groups.root)
        bucket->ent.slice_ns = bucket->groups.root->min_slice;
    if (bucket->ent.in_tree)
        fair_ent_charge_tree(&st->root, &bucket->ent, delta);
    else
    {
        fair_ent_charge(&bucket->ent, delta);
        fair_ent_sync(&bucket->ent);
    }
}

/* Pick (§4 order, §11.2): deadline tree by absolute deadline
 * (budget-gated), then hierarchical fair EEVDF over the trees, then
 * the Idle class list; 0 leaves the per-CPU idle thread as fallback.
 * start_after only rotates the Idle-class scan and deadline ties. */
static struct thread *rq_pick_locked(struct cpu *cpu,
                                     struct thread *start_after)
{
    struct fair_cpu_state *st = &s_fair[cpu->id];
    uint64_t now = clock_mono_ns();

    /* Deadline class: earliest absolute deadline among unthrottled,
     * affine candidates (§5.2, §11.1 dl_queue). Phase-2 donation
     * extends this loop with the resolve/set-aside walk. */
    struct rb_node *dexcl[FAIR_MAX_EXCL];
    int nd = 0;
    for (;;)
    {
        struct rb_node *dn = rb_pick(&st->dl_tree, ~0ULL, dexcl, nd);
        if (!dn)
            break;
        struct dl_node *dln = (struct dl_node *)((char *)dn -
                                                 offsetof(struct dl_node, node));
        struct thread *t = (struct thread *)dln->aux;
        /* Defensive: a thread freed without being detached from the
           deadline tree would leave a dangling aux pointer. Skip it. */
        if (t->state == 0xdead || (unsigned)t->state > THREAD_SWITCHING)
        {
            dl_node_erase(&st->dl_tree, &t->dl_node);
            continue;
        }
        uint64_t old_abs = t->dl.abs_deadline;
        sched_dl_refresh_period(&t->dl, now);
        if (t->dl.abs_deadline != old_abs)
        {
            t->dl_node.abs_deadline = t->dl.abs_deadline;
            dl_node_reposition(&st->dl_tree, &t->dl_node);
            if (nd < FAIR_MAX_EXCL)
            {
                dexcl[nd++] = dn;
                continue;
            }
            break;
        }
        if (t->dl.budget == 0 || !((t->affinity >> cpu->id) & 1ULL))
        {
            if (nd >= FAIR_MAX_EXCL)
                break;
            dexcl[nd++] = dn;
            continue;
        }
        if (t->donate_to)
        {
            struct thread *o = donation_resolve(t);
            if (o && o != t && o != cpu->current &&
                o->cpu_id == (int)cpu->id &&
                (o->state == THREAD_READY || o->state == THREAD_SWITCHING) &&
                ((o->affinity >> cpu->id) & 1ULL))
                return o;
            donation_end_locked(t);
            fair_detach_locked(cpu, t);
            continue;
        }
        if (t->state == THREAD_BLOCKED)
        {
            fair_detach_locked(cpu, t);
            continue;
        }
        return t;
    }

    /* Fair class: hierarchical tree pick (§6.3), then the §11.2
     * donation walk: a queued donor's context is resolved to its final
     * owner; the owner runs (charged to the donor) when it can run
     * here, otherwise the donor is set aside and the pick repeats. */
    struct rb_node *fexcl[FAIR_MAX_EXCL];
    int nf = 0;
    for (;;)
    {
        struct fair_ent *tent = fair_pick_hierarchy(st, fexcl, nf);
        if (!tent)
            break;
        struct thread *t = (struct thread *)tent->aux;
        /* Defensive: a thread freed without being detached from the
           fair tree would leave a dangling aux pointer. Skip it. */
        if (t->state == 0xdead || (unsigned)t->state > THREAD_SWITCHING)
        {
            fair_detach_locked(cpu, t);
            continue;
        }
        if (!t->donate_to)
        {
            /* Stale queued donor (donation ended): drop it and pick
             * again instead of running a blocked thread. */
            if (t->state == THREAD_BLOCKED)
            {
                fair_detach_locked(cpu, t);
                continue;
            }
            return t;
        }
        struct thread *o = donation_resolve(t);
        if (o && o != t && o != cpu->current && o->cpu_id == (int)cpu->id &&
            (o->state == THREAD_READY || o->state == THREAD_SWITCHING) &&
            ((o->affinity >> cpu->id) & 1ULL))
            return o;
        /* Owner cannot run now: end this donation and drop the donor
         * back to a plain blocked thread, then pick again. */
        donation_end_locked(t);
        fair_detach_locked(cpu, t);
    }

    /* Idle class: first runnable idle-class thread in rotation. */
    struct thread *head = cpu->rq.head;
    if (head)
    {
        struct thread *t = head;
        if (start_after && start_after != cpu->idle &&
            start_after->cpu_id == (int)cpu->id)
            t = start_after->next;
        struct thread *begin = t;
        do {
            /* Defensive: a freed thread still linked in the runqueue
               would leave a dangling pointer. Skip it. */
            if ((uintptr_t)t < 0xffff800000000000ULL ||
                t->state == 0xdead || (unsigned)t->state > THREAD_SWITCHING)
            {
                printk("SCHED BUG: rq_pick_locked idle path corrupt thread %p\n",
                       (void *)t);
                break;
            }
            if ((t->state == THREAD_READY ||
                 t->state == THREAD_SWITCHING) &&
                t->sched_cls == SCHED_CLASS_IDLE &&
                ((t->affinity >> cpu->id) & 1ULL))
                return t;
            t = t->next;
        } while (t != begin);
    }
    return 0;
}

/* Would waker preempt this CPU's current thread (§6.4)? True when the
 * waker is the full hierarchical pick, after the current thread has
 * had its 0.5 ms minimum run (the idle thread is exempt). */
static int fair_wakeup_preempts_locked(struct cpu *cpu, struct thread *waker)
{
    struct thread *cur = cpu->current;
    if (!waker || !cur || cur == waker)
        return 0;
    struct thread *effw = fair_eff_thread(waker, cpu->id);
    if (effw->sched_cls == SCHED_CLASS_IDLE)
        return 0;
    uint64_t now = clock_mono_ns();
    if (cur != cpu->idle && cur->switch_in_ns &&
        now - cur->switch_in_ns < SCHED_MIN_RUN_NS)
        return 0;
    fair_charge_locked(cpu, cur, now);
    return rq_pick_locked(cpu, cur) == waker;
}

static int thread_is_any_idle(struct thread *t)
{
    uint32_t n = cpu_count();
    for (uint32_t i = 0; i < n; i++)
    {
        if (g_cpus[i].idle == t)
            return 1;
    }
    return 0;
}

/* Notify a CPU that work may be waiting (wakes it from HLT via IPI). */
static void sched_notify_cpu(struct cpu *target)
{
    struct cpu *me = cpu_current();
    if (target && target != me && cpu_is_online(target->id))
        smp_send_reschedule(target->id);
}


/* Core-type preference (§10): high-utilization work prefers a
 * performance core (moves up past 80%); Background prefers efficiency
 * cores; Interactive at low utilization may go anywhere soonest. The
 * 80/60 gap in sched_util_* prevents bouncing between core types. */
static int core_pref_for(struct thread *t)
{
    if (!t || t->sched_cls != SCHED_CLASS_FAIR || cpu_hybrid_disabled())
        return CORE_PREF_ANY;
    uint32_t cur = 1024, mn = ~0u, mx = 0;
    uint32_t n = cpu_count();
    for (uint32_t i = 0; i < n; i++)
    {
        uint32_t c = cpu_capacity_of(&g_cpus[i]);
        if (c < mn)
            mn = c;
        if (c > mx)
            mx = c;
    }
    if (mn >= mx)
        return CORE_PREF_ANY; /* homogeneous: preference is a no-op */
    if (t->cpu_id >= 0 && (uint32_t)t->cpu_id < n)
        cur = cpu_capacity_of(&g_cpus[t->cpu_id]);
    util_decay(t, clock_mono_ns());
    if (sched_util_wants_perf(t->util_permille))
        return CORE_PREF_PERF;
    if (t->qos == QOS_BACKGROUND)
        return CORE_PREF_EFF;
    if (t->qos == QOS_DEFAULT || t->qos == QOS_UTILITY)
    {
        if (sched_util_fits_eff(t->util_permille, cur, mn))
            return CORE_PREF_EFF;
    }
    return CORE_PREF_ANY;
}

static int core_pref_ok(struct thread *t, uint32_t cpu_id)
{
    int pref = core_pref_for(t);
    if (pref == CORE_PREF_ANY)
        return 1;
    uint32_t cap = cpu_capacity_of(&g_cpus[cpu_id]);
    uint32_t want = 0, mn = ~0u;
    uint32_t n = cpu_count();
    for (uint32_t i = 0; i < n; i++)
    {
        uint32_t c = cpu_capacity_of(&g_cpus[i]);
        if (c > want)
            want = c;
        if (c < mn)
            mn = c;
    }
    if (pref == CORE_PREF_PERF)
        return cap >= want;
    return cap <= mn;
}

/* Wakeup placement (§9.2) in preference order: previous CPU when
 * idle, then an idle CPU sharing a cache domain (same package, then
 * same core), then the least loaded affine CPU satisfying the
 * core-type preference. */
static uint32_t sched_choose_cpu_for(struct thread *t)
{
    uint64_t mask = t->affinity & cpu_online_mask();
    if (!mask)
        mask = cpu_online_mask();
    if (!mask)
        return 0;
    uint32_t n = cpu_count();
    int prev = t->prev_cpu_id;
    if (prev >= 0 && (uint32_t)prev < n && cpu_is_online((uint32_t)prev) &&
        (mask & (1ULL << prev)) && rq_runnable_count(&g_cpus[prev]) == 0 &&
        core_pref_ok(t, (uint32_t)prev))
        return (uint32_t)prev;
    if (prev >= 0 && (uint32_t)prev < n)
    {
        for (int pass = 0; pass < 2; pass++)
        {
            for (uint32_t i = 0; i < n; i++)
            {
                if (!cpu_is_online(i) || !(mask & (1ULL << i)))
                    continue;
                int same = pass == 0
                               ? g_cpus[i].phys_core_id ==
                                     g_cpus[prev].phys_core_id
                               : g_cpus[i].package_id ==
                                     g_cpus[prev].package_id;
                if (!same)
                    continue;
                if (rq_runnable_count(&g_cpus[i]) == 0 &&
                    core_pref_ok(t, i))
                    return i;
            }
        }
    }
    /* On battery, pack light work onto already-busy cores so the others
       can stay asleep (§10: trades latency for energy). Only when that
       does not contradict the core-type preference. */
    if (s_on_battery && t->sched_cls == SCHED_CLASS_FAIR &&
        (t->qos == QOS_BACKGROUND || t->util_permille < 256))
    {
        uint32_t pack = 0;
        int pack_count = 0;
        for (uint32_t i = 0; i < n; i++)
        {
            if (!cpu_is_online(i) || !(mask & (1ULL << i)))
                continue;
            if (!core_pref_ok(t, i))
                continue;
            int c = rq_runnable_count(&g_cpus[i]);
            if (c > pack_count)
            {
                pack_count = c;
                pack = i;
            }
        }
        if (pack_count > 0)
            return pack;
    }
    /* Least loaded, preferring the core-type class when one exists.
       Equal load breaks toward a CPU sharing the previous CPU's cache
       (same core, then same package), never blindly toward the lowest
       id: a woken thread should keep its cache, not bounce between
       equally loaded queues. */
    uint32_t best = 0;
    int best_count = -1;
    int best_rank = -1;
    int have_pref = 0;
    for (uint32_t i = 0; i < n; i++)
    {
        if (!cpu_is_online(i) || !(mask & (1ULL << i)))
            continue;
        if (core_pref_ok(t, i))
            have_pref = 1;
    }
    for (uint32_t i = 0; i < n; i++)
    {
        if (!cpu_is_online(i) || !(mask & (1ULL << i)))
            continue;
        if (have_pref && !core_pref_ok(t, i))
            continue;
        int c = rq_runnable_count(&g_cpus[i]);
        int rank = 0;
        if (prev >= 0 && (uint32_t)prev < n)
        {
            if (g_cpus[i].phys_core_id == g_cpus[prev].phys_core_id)
                rank = 2;
            else if (g_cpus[i].package_id == g_cpus[prev].package_id)
                rank = 1;
        }
        if (best_count < 0 || c < best_count ||
            (c == best_count && rank > best_rank))
        {
            best_count = c;
            best_rank = rank;
            best = i;
        }
    }
    return best;
}

/* Enqueue a new thread on its chosen CPU. Takes s_sched_lock. */
static void sched_enqueue(struct thread *t)
{
    unsigned long flags = spin_lock_irq(&s_sched_lock);
    uint32_t cpu_id = sched_choose_cpu_for(t);
    struct cpu *cpu = &g_cpus[cpu_id];

    t->cpu_id = (int)cpu_id;
    spin_lock(&cpu->rq.lock);
    rq_insert_locked(cpu, t);
    fair_place_locked(cpu, t);
    spin_unlock(&cpu->rq.lock);
    int was_idle = cpu->current == cpu->idle;
    spin_unlock_irq(&s_sched_lock, flags);

    if (was_idle)
        sched_notify_cpu(cpu);
}

/* Move a READY/BLOCKED thread to a specific CPU (best-effort: a
   thread that became RUNNING in the meantime is left alone). Caller
   holds no locks. The thread carries its lag (§9.4): detach saves it
   on the source queue, place re-enters it relative to the target
   queue's averages. Deadline reservations are partitioned (§5.3) and
   never migrate through this path; sched_set_deadline uses the
   _internal form for its initial placement only. */
static int sched_migrate_to_internal(struct thread *t, uint32_t to,
                                     int allow_deadline)
{
    if (!t || t->cpu_id < 0 || (uint32_t)t->cpu_id >= cpu_count())
        return -1;
    if (!allow_deadline && t->sched_cls == SCHED_CLASS_DEADLINE)
        return t->cpu_id;
    if (to >= cpu_count())
        return -1;

    /* Lock both runqueues in ascending id order (sched lock order),
       preempt-disabled (a timer yield mid-move would switch away
       with locks held; the tick's trylock sleep-scan skips rather
       than spins). t->cpu_id is re-read and revalidated under both
       locks: a concurrent steal/migrate in the gap used to make
       rq_remove_locked splice the new list while fixing the old
       CPU's head, corrupting both queues. Retry on mismatch. */
    for (;;)
    {
        int from_id = t->cpu_id;
        if ((uint32_t)from_id == to)
            return (int)to;
        struct cpu *from = &g_cpus[from_id];
        struct cpu *lo = to < (uint32_t)from_id ? &g_cpus[to] : from;
        struct cpu *hi = to < (uint32_t)from_id ? from : &g_cpus[to];
        cpu_preempt_disable();
        unsigned long lo_flags = spin_lock_irq(&lo->rq.lock);
        unsigned long hi_flags = spin_lock_irq(&hi->rq.lock);
        if (t->cpu_id != from_id)
        {
            spin_unlock_irq(&hi->rq.lock, hi_flags);
            spin_unlock_irq(&lo->rq.lock, lo_flags);
            cpu_preempt_enable();
            continue;
        }
        /* A thread can be marked BLOCKED by sched_prepare_block() while it
           is still the source CPU's current thread. Do not migrate it until
           the context switch has actually removed it from that CPU. A
           concurrent wake could otherwise make it runnable on the target
           while it is still executing on the source. */
        if ((t->state == THREAD_READY || t->state == THREAD_BLOCKED) &&
            from->current != t)
        {
            if (t->state == THREAD_READY)
                fair_detach_locked(from, t);
            rq_remove_locked(from, t);
            t->cpu_id = (int)to;
            rq_insert_locked(&g_cpus[to], t);
            if (t->state == THREAD_READY)
                fair_place_locked(&g_cpus[to], t);
            g_cpus[to].migrations++;
        }
        spin_unlock_irq(&hi->rq.lock, hi_flags);
        spin_unlock_irq(&lo->rq.lock, lo_flags);
        cpu_preempt_enable();
        return (int)to;
    }
}

static int sched_migrate_to(struct thread *t, uint32_t to)
{
    return sched_migrate_to_internal(t, to, 0);
}

/* Move a READY/BLOCKED thread to the least-loaded affine CPU. Returns
   the new cpu id, or -1 when the thread is RUNNING (deferred: takes
   effect when the thread next blocks or is stolen after a yield). */
static int sched_migrate(struct thread *t)
{
    if (!t)
        return -1;
    return sched_migrate_to(t, sched_choose_cpu_for(t));
}

/* Work stealing core. Finds the busiest other runqueue (preferring a
   victim on a different physical core over an SMT sibling when it is
   nearly as busy), moves its best READY+affine thread here, and returns
   it. min_advantage is the runnable-count lead the victim must have
   over this CPU (0 from switch tails, which only call when locally
   empty; 2 from the periodic balancer). With mark_running set (switch
   tails, IRQs off), the thread is installed as current under the locks
   before returning; without it (timer tick), it stays READY in the
   local queue and the next pick/yield consumes it. Plain locks
   throughout (callers are in IRQ-off context). */
/* Per-CPU steal-scan backoff: switch-tail paths call sched_try_steal
   whenever a CPU finds no local work, which for idle/yield loops means
   every 1 ms tick on every idle CPU — a full all-runqueue scan under
   s_sched_lock each time (measured ~11k scans/s at 12 CPUs, all failing
   because ready work arrives via wakeup placement instead). Throttle
   scans to at most one per 32 ticks per CPU; the periodic balancer
   (every 256 ticks) and sched_wake placement are unaffected. */
static uint64_t s_last_steal_tick[AX_MAX_CPUS];
#define STEAL_BACKOFF_TICKS 32

/* Stealable = own-context Fair/Idle READY thread affine here. Deadline
 * reservations are partitioned (§5.3) and donated owners stay on their
 * donor's CPU (§8); neither is ever stolen. */
static int stealable_thread(struct thread *t, uint32_t cpu_id,
                            uint64_t now, int recently_ok)
{
    if (t->state != THREAD_READY)
        return 0;
    if (!((t->affinity >> cpu_id) & 1ULL))
        return 0;
    if (t->sched_cls == SCHED_CLASS_DEADLINE)
        return 0;
    if (fair_eff_thread(t, cpu_id) != t)
        return 0;
    if (!recently_ok && t->last_ran_ns &&
        now - t->last_ran_ns < 4000000ULL)
        return 0; /* recently run: only significant imbalance moves it */
    return 1;
}

static struct thread *sched_steal_move(struct cpu *cpu, int mark_running,
                                        int min_advantage, int domain_only, int respect_backoff)
{
    if (respect_backoff &&
        cpu->ticks - s_last_steal_tick[cpu->id] < STEAL_BACKOFF_TICKS)
        return 0;
    if (respect_backoff)
        s_last_steal_tick[cpu->id] = cpu->ticks;
    __atomic_fetch_add(&s_steal_attempts, 1, __ATOMIC_RELAXED);
    uint32_t n = cpu_count();
    struct cpu *victim = 0;
    struct cpu *victim_ns = 0;
    int victim_count = 0;
    int victim_ns_count = 0;

    int local_count = rq_runnable_count(cpu);

    unsigned long sched_flags = spin_lock_irq(&s_sched_lock);
    for (uint32_t i = 0; i < n; i++)
    {
        if (i == cpu->id || !cpu_is_online(i))
            continue;
        if (domain_only && g_cpus[i].package_id != cpu->package_id)
            continue;
        unsigned long lf = spin_lock_irq(&g_cpus[i].rq.lock);
        int c = rq_runnable_count_locked(&g_cpus[i]);
        spin_unlock_irq(&g_cpus[i].rq.lock, lf);
        if (c > victim_count)
        {
            victim_count = c;
            victim = &g_cpus[i];
        }
        if (g_cpus[i].phys_core_id != cpu->phys_core_id && c > victim_ns_count)
        {
            victim_ns_count = c;
            victim_ns = &g_cpus[i];
        }
    }
    /* Prefer a non-sibling victim when it is comparably loaded. */
    if (!domain_only && victim_ns && victim_ns_count >= 2)
        victim = victim_ns;
    if (!victim || victim_count < local_count + min_advantage)
    {
        spin_unlock_irq(&s_sched_lock, sched_flags);
        return 0;
    }

    struct cpu *lo = cpu->id < victim->id ? cpu : victim;
    struct cpu *hi = cpu->id < victim->id ? victim : cpu;
    unsigned long lo_flags = spin_lock_irq(&lo->rq.lock);
    unsigned long hi_flags = spin_lock_irq(&hi->rq.lock);

    uint64_t now = clock_mono_ns();
    int significant = victim_count >= local_count + 3;
    /* Best victim thread by the victim's own pick first, then a
     * fallback scan skipping partitioned/donated/recent threads. */
    struct thread *cand = rq_pick_locked(victim, 0);
    if (cand && !stealable_thread(cand, cpu->id, now,
                                  mark_running || significant))
        cand = 0;
    if (!cand)
    {
        struct thread *head = victim->rq.head;
        if (head)
        {
            struct thread *t = head;
            do {
                if (stealable_thread(t, cpu->id, now,
                                     mark_running || significant) &&
                    (!cand || t->sched_cls < cand->sched_cls ||
                     (t->sched_cls == cand->sched_cls &&
                      (t->qos < cand->qos ||
                       (t->qos == cand->qos &&
                        t->fair.vruntime < cand->fair.vruntime)))))
                    cand = t;
                t = t->next;
            } while (t != head);
        }
    }
    if (cand)
    {
        fair_detach_locked(victim, cand);
        rq_remove_locked(victim, cand);
        cand->cpu_id = (int)cpu->id;
        rq_insert_locked(cpu, cand);
        fair_place_locked(cpu, cand);
        cpu->migrations++;
        __atomic_fetch_add(&s_steal_moved, 1, __ATOMIC_RELAXED);
        if (mark_running)
        {
            cand->state = THREAD_RUNNING;
            cand->last_tick = cpu->ticks;
            cpu->current = cand;
        }
    }

    spin_unlock_irq(&hi->rq.lock, hi_flags);
    spin_unlock_irq(&lo->rq.lock, lo_flags);
    spin_unlock_irq(&s_sched_lock, sched_flags);
    return cand;
}

/* Switch-tail steal: installs the victim as current atomically. */
static struct thread *sched_try_steal(struct cpu *cpu)
{
    return sched_steal_move(cpu, 1, 0, 0, 1);
}

/* Periodic balancing (§9.3): every 4 ms within the cache domain
 * (same package), every 32 ms across domains. A recently run thread
 * is not moved unless the imbalance is significant (handled inside
 * sched_steal_move). Move-only; the timer wrapper picks it up.
 *
 * The 4 ms in-domain pass only runs when this CPU is about to idle
 * (§9.3: "A CPU that is about to idle steals work from the nearest
 * busy CPU"): scanning all runqueues under the global sched lock every
 * 4 ms on every loaded CPU measured ~300 scans/s (vs 18/s before) -
 * pure lock traffic in IRQ context. The 32 ms cross-domain pass keeps
 * its long-term correction role. */
static void sched_balance(struct cpu *cpu, int global)
{
    if (cpu_count() <= 1)
        return;
    if (!global && rq_runnable_count(cpu) > 0)
        return;
    /* An idle CPU pulling every 4 ms makes every idle CPU scan every
       runqueue (and take every rq lock) 250 times a second: pure lock
       traffic against the CPU that runs the work, and under TCG each
       cross-vCPU lock handoff stalls the holder. Wakeup placement
       already delivers new work, so one idle pull per 32 ms is
       enough; the global pass keeps its own 32 ms cadence. */
    if (!global)
    {
        if (cpu->ticks - s_last_steal_tick[cpu->id] < STEAL_BACKOFF_TICKS)
            return;
        s_last_steal_tick[cpu->id] = cpu->ticks;
    }
    if (sched_steal_move(cpu, 0, global ? 2 : 1, !global, 0))
        cpu->need_reschedule = 1;
}

/* ---- cross-CPU fairness (§9.1) ----
 * Each CPU has its own queues, so a group's (and a bucket's) virtual
 * time drifts between CPUs. Every 32 ms one CPU reconciles them toward
 * the weighted global average, in proportion to the weight of runnable
 * work on each CPU. Approximate by design (§9.1), and bounded: the
 * snapshot table caps how many entities one pass reconciles. */
#define XSNAP_MAX 256

struct xsnap {
    uint8_t kind;     /* 0 = bucket, 1 = group */
    uint8_t qos;
    uint16_t cpu;
    int32_t group_id;
    uint32_t w;
    uint64_t vr;
    uint64_t avg;
    struct fair_ent *ent; /* revalidated before applying */
};

static struct xsnap s_xsnap[XSNAP_MAX];
static int s_xsnap_n;

/* Is this entity still the one recorded (same slot identity)? */
static int xsnap_valid(struct xsnap *x)
{
    struct fair_ent *e = x->ent;
    if (!e || !e->in_tree)
        return 0;
    if (x->kind == 0)
    {
        struct fair_bucket *b =
            (struct fair_bucket *)e->aux;
        return b && b == &s_fair[x->cpu].buckets[x->qos];
    }
    struct fair_group_ent *g = (struct fair_group_ent *)e->aux;
    return g && g->used && g->group_id == x->group_id && g->qos == x->qos &&
           g == fair_group_ent_get(&s_fair[x->cpu], x->group_id, x->qos, 0);
}

/* Weighted global average for each snapshot entry, computed from the
 * values collected under locks (approximate by design, §9.1). */
static void xsnap_compute_avgs(void)
{
    for (int i = 0; i < s_xsnap_n; i++)
    {
        struct xsnap *x = &s_xsnap[i];
        uint64_t wsum = 0, vsum = 0;
        for (int j = 0; j < s_xsnap_n; j++)
        {
            struct xsnap *y = &s_xsnap[j];
            if (y->kind != x->kind || y->qos != x->qos)
                continue;
            if (x->kind == 1 && y->group_id != x->group_id)
                continue;
            wsum += y->w;
            vsum += y->vr * (uint64_t)y->w;
        }
        x->avg = wsum ? vsum / wsum : x->vr;
    }
}

/* Apply this CPU's entries while holding its rq lock. */
static void xsnap_apply_cpu_locked(uint32_t cpu_id)
{
    for (int i = 0; i < s_xsnap_n; i++)
    {
        struct xsnap *x = &s_xsnap[i];
        if (x->cpu != cpu_id || !xsnap_valid(x))
            continue;
        x->ent->vruntime = x->avg;
        fair_ent_touch(x->ent);
    }
}

static void sched_rebalance_global(void)
{
    s_xsnap_n = 0;
    uint32_t n = cpu_count();
    if (n <= 1)
        return;
    for (uint32_t i = 0; i < n && s_xsnap_n < XSNAP_MAX; i++)
    {
        if (!cpu_is_online(i))
            continue;
        struct cpu *cpu = &g_cpus[i];
        unsigned long fl = spin_lock_irq(&cpu->rq.lock);
        struct fair_cpu_state *st = &s_fair[i];
        for (int q = 0; q < QOS_NR && s_xsnap_n < XSNAP_MAX; q++)
        {
            struct fair_ent *b = &st->buckets[q].ent;
            if (!b->in_tree)
                continue;
            struct xsnap *x = &s_xsnap[s_xsnap_n++];
            x->kind = 0;
            x->qos = (uint8_t)q;
            x->cpu = (uint16_t)i;
            x->group_id = -1;
            x->w = b->weight;
            x->vr = b->vruntime;
            x->ent = b;
        }
        for (int g = 0; g < FAIR_MAX_GROUPS && s_xsnap_n < XSNAP_MAX; g++)
        {
            struct fair_group_ent *ge = &st->groups[g];
            if (!ge->used || !ge->ent.in_tree)
                continue;
            struct xsnap *x = &s_xsnap[s_xsnap_n++];
            x->kind = 1;
            x->qos = (uint8_t)ge->qos;
            x->cpu = (uint16_t)i;
            x->group_id = ge->group_id;
            x->w = ge->ent.weight;
            x->vr = ge->ent.vruntime;
            x->ent = &ge->ent;
        }
        spin_unlock_irq(&cpu->rq.lock, fl);
    }
    xsnap_compute_avgs();
    for (uint32_t i = 0; i < n; i++)
    {
        if (!cpu_is_online(i))
            continue;
        unsigned long fl = spin_lock_irq(&g_cpus[i].rq.lock);
        xsnap_apply_cpu_locked(i);
        spin_unlock_irq(&g_cpus[i].rq.lock, fl);
    }
}

/* Core-type re-placement (§10): move one local READY thread whose
 * preference (utilization hysteresis) excludes this CPU. */
static void sched_core_balance(struct cpu *cpu)
{
    struct thread *cand = 0;
    unsigned long flags = spin_lock_irq(&cpu->rq.lock);
    struct thread *head = cpu->rq.head;
    if (head)
    {
        struct thread *t = head;
        do {
            if (t->state == THREAD_READY &&
                t->sched_cls == SCHED_CLASS_FAIR &&
                core_pref_for(t) != CORE_PREF_ANY &&
                !core_pref_ok(t, cpu->id))
            {
                cand = t;
                break;
            }
            t = t->next;
        } while (t != head);
    }
    spin_unlock_irq(&cpu->rq.lock, flags);
    if (cand)
        sched_migrate(cand);
}

/* Charge a thread for the runtime since its last stamp (ns delta at
 * switch-out, tick, and switch tails). Busy yielders cannot free-ride:
 * every charged nanosecond advances slice_used, and when the slice is
 * consumed the virtual deadline renews, so a zero-cost yield loop can
 * no longer pin vruntime at 0 and starve everyone else. Takes the rq
 * lock itself; *_locked callers use fair_charge_locked directly. */
static void sched_charge(struct cpu *cpu, struct thread *t)
{
    if (!t || !cpu)
        return;
    unsigned long flags = spin_lock_irq(&cpu->rq.lock);
    fair_charge_locked(cpu, t, clock_mono_ns());
    spin_unlock_irq(&cpu->rq.lock, flags);
}

/* ---- Lazy FPU ----
   CR0.TS is set on every switch to a thread that does not own the
   live FPU state; the first FPU/SSE instruction then raises #NM,
   whose handler (isr_handler vector 7) restores that thread's saved
   area and clears TS. FXSAVE/FXRSTOR themselves are exempt from TS,
   so the save/restore machinery below works regardless. Invariant:
   when cpu->fpu_owner == T, live registers hold T's state and
   T->fpu_area is stale; otherwise T->fpu_area holds T's state. */
static void fpu_set_ts(int on)
{
    uint64_t cr0;
    __asm__ volatile("mov %%cr0, %0" : "=r"(cr0));
    if (on)
        cr0 |= (1ULL << 3);
    else
        cr0 &= ~(1ULL << 3);
    __asm__ volatile("mov %0, %%cr0" : : "r"(cr0) : "memory");
}

void sched_fpu_ensure(void)
{
    struct cpu *cpu = cpu_current();
    struct thread *cur = cpu->current;
    if (!cur)
        return;
    if (cpu->fpu_owner == cur)
    {
        fpu_set_ts(0);
        return;
    }
    fpu_set_ts(0); /* FXSAVE/FXRSTOR may themselves check TS on some CPUs */
    if (cpu->fpu_owner)
        save_fpu_state((void *)cpu->fpu_owner->fpu_area);
    restore_fpu_state((void *)cur->fpu_area);
    cpu->fpu_owner = cur;
    fpu_set_ts(0);
}

void sched_fpu_save_to(void *area)
{
    sched_fpu_ensure();
    save_fpu_state(area);
}

void sched_fpu_restore_from(const void *area)
{
    struct cpu *cpu = cpu_current();
    struct thread *cur = cpu->current;
    fpu_set_ts(0);
    restore_fpu_state(area);
    cpu->fpu_owner = cur;
    fpu_set_ts(0);
}

/* Ticks (1 tick = 1 ms) granted at switch-in: the effective context's
 * slice (§6.2) or remaining CBS budget (§5.2), minimum one tick. */
static int sched_run_quantum(struct thread *t)
{
    struct cpu *cpu = cpu_current();
    struct thread *eff = fair_eff_thread(t, cpu ? cpu->id : 0);
    uint64_t run_ns;
    if (eff->sched_cls == SCHED_CLASS_DEADLINE)
        run_ns = eff->dl.budget;
    else if (eff->sched_cls == SCHED_CLASS_FAIR)
        run_ns = sched_eff_slice_ns(eff->qos, eff->burst_avg_ns,
                                     eff->qos_tagged);
    else
        run_ns = THREAD_QUANTUM * SCHED_NS_PER_MS;
    uint64_t ticks = (run_ns + SCHED_NS_PER_MS - 1) / SCHED_NS_PER_MS;
    return ticks ? (int)ticks : 1;
}

/* Common switch tail: local IRQs are off, next is already installed as
   cpu->current and marked RUNNING under its runqueue lock. Never
   returns to `old`. */
static void sched_switch_tail(struct cpu *cpu, struct thread *old,
                              struct thread *next, int old_enable_if)
{
    old->switch_if = old_enable_if;
    sched_charge(cpu, old);
    next->last_tick = cpu->ticks;
    if (next != cpu->idle)
    {
        next->quantum = sched_run_quantum(next);
        uint64_t now = clock_mono_ns();
        next->switch_in_ns = now;
        next->last_charge_ns = now;
        next->last_ran_ns = now;
        next->prev_cpu_id = (int)cpu->id;
        s_fair[cpu->id].min_vruntime = next->fair.vruntime;
    }
    cpu->context_switches++;
    vmm_switch(next->mmu);
    /* Lazy FPU hand-off: retire the previous owner's live state to its
       area only when the next thread is a different thread, then arm
       TS so the next thread pays the restore cost only if it actually
       touches the FPU. */
    if (cpu->fpu_owner && cpu->fpu_owner != next)
    {
        fpu_set_ts(0);
        save_fpu_state((void *)cpu->fpu_owner->fpu_area);
        cpu->fpu_owner = 0;
    }
    fpu_set_ts(cpu->fpu_owner != next);
    context_switch(&old->rsp, next->rsp, next->kstack_top, next->switch_if);
    /* We are back on old's stack: its saved RSP is now valid for stealing. */
    unsigned long flags = spin_lock_irq(&cpu->rq.lock);
    if (old->state == THREAD_SWITCHING)
        old->state = THREAD_READY;
    spin_unlock_irq(&cpu->rq.lock, flags);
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
    t->refcount = 1;   /* initial lifetime ref */
    thread_init_fpu(t);

    uint64_t stack_frames = (THREAD_STACK_SIZE + PAGE_SIZE - 1) / PAGE_SIZE;
    uint8_t *stack = pmm_alloc_frames(stack_frames);
    if (!stack)
    {
        kfree(t);
        return 0;
    }

    uint64_t *rsp = (uint64_t *)(stack + THREAD_STACK_SIZE);

    *--rsp = 0; /* fake return/padding word */
    *--rsp = (uint64_t)thread_trampoline;
    *--rsp = 0;
    *--rsp = 0;
    *--rsp = 0;
    *--rsp = 0;
    *--rsp = 0;
    *--rsp = 0;

    t->rsp = (uint64_t)rsp;
    t->state = THREAD_READY;
    t->switch_if = 1;
    t->quantum = THREAD_QUANTUM;
    t->affinity = ~0ULL;
    t->func = func;
    t->arg = arg;
    t->stack_base = stack;
    t->kstack_top = (uint64_t)stack + THREAD_STACK_SIZE;
    t->mmu = vmm_kernel_root();
    t->ustack_base = 0;
    t->ustack_top = 0;
    t->pid = sched_new_pid();
    /* Kernel threads: Fair/Default, Utility QoS ceiling (§7.3 services). */
    thread_sched_defaults(t, SCHED_CLASS_FAIR, QOS_DEFAULT, QOS_UTILITY);
    t->parent_pid = 0;
    t->exit_status = 0;
    int i;
    for (i = 0; name[i] && i < 15; i++)
        t->name[i] = name[i];
    t->name[i] = 0;
    thread_init_vfs(t);

    sched_enqueue(t);

    klog("Sched: spawned '%s' rsp=0x%lx\n", t->name, t->rsp);
    return t;
}

struct thread *sched_spawn_user_in(struct mmu_root *mmu, void *rip, void *user_rsp,
                         uint64_t rflags, const char *name,
                         uint64_t rbx, uint64_t rbp, uint64_t r12,
                         uint64_t r13, uint64_t r14, uint64_t r15,
                         uint64_t ustack_base, uint64_t ustack_top,
                         int close_cloexec)
{
    struct thread *t = kmalloc(sizeof(struct thread));
    if (!t) return 0;
    memset(t, 0, sizeof(*t));
    t->refcount = 1;   /* initial lifetime ref */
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

    struct thread *parent = sched_current();

    t->rsp = (uint64_t)rsp;
    t->user_rsp = (uint64_t)user_rsp;
    t->ustack_base = ustack_base;
    t->ustack_top = ustack_top;

    t->state = THREAD_READY;
    t->switch_if = 0; /* user_iret_stub restores IF from the user frame */
    t->quantum = THREAD_QUANTUM;
    t->affinity = parent ? parent->affinity : ~0ULL;
    t->parent = parent; /* used by sched_exit to wake waitpid(parent) */
    t->func = 0;
    t->arg = 0;
    t->stack_base = stack;
    t->kstack_top = (uint64_t)stack + THREAD_STACK_SIZE;
    t->mmu = mmu;
    t->pid = sched_new_pid();
    /* User threads inherit the parent's QoS ceiling (§7.3: the session
     * side sets it; a fresh parent defaults to Default-or-lower). */
    thread_sched_defaults(t, SCHED_CLASS_FAIR, QOS_DEFAULT,
                          parent ? parent->qos_max : QOS_DEFAULT);
    t->parent_pid = parent ? parent->pid : 0;
    t->exit_status = 0;
    int i;
    for (i = 0; name[i] && i < 15; i++)
        t->name[i] = name[i];
    t->name[i] = 0;
    thread_init_vfs(t);
    thread_inherit_vfs(t, parent, close_cloexec);

    /* Inherit the full security context from the spawning (parent) thread.
       fork: child == parent context. spawn: child inherits unless a SYSTEM
       role overrides at exec time (not needed here). */
    if (parent)
    {
        t->uid = parent->uid;   t->euid = parent->euid; t->suid = parent->suid;
        t->gid = parent->gid;   t->egid = parent->egid; t->sgid = parent->sgid;
        t->role     = parent->role;
        t->caps_eff = parent->caps_eff;
        t->caps_prm = parent->caps_prm;
        t->caps_inh = parent->caps_inh;
    }
    if (close_cloexec)
    {
        /* Fresh image spawn (spawnve/init), not a fork: the new
         * application gets the §7.3 ceiling for its role - Utility
         * for SYSTEM services, Default for user applications. */
        t->qos_max = t->role == ROLE_SYSTEM ? QOS_UTILITY : QOS_DEFAULT;
    }

    sched_enqueue(t);

    klog("Sched: spawned user thread '%s' pid=%d rsp=0x%lx\n", t->name, t->pid, t->rsp);
    return t;
}

int sched_set_current_image(struct mmu_root *mmu, void *rip, void *user_rsp,
                            uint64_t rflags, const char *name)
{
    struct thread *t = sched_current();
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
    /* Exec starts a new application (§7.1, §7.3): untagged Default QoS
     * and a fresh ceiling - Utility for SYSTEM services, Default for
     * user applications - and any reservation of the old image dies
     * with it. The detach/place dance re-bases lag like a QoS change. */
    if (t->cpu_id >= 0 && (uint32_t)t->cpu_id < cpu_count())
    {
        struct cpu *cpu = &g_cpus[t->cpu_id];
        unsigned long fl = spin_lock_irq(&cpu->rq.lock);
        int runnable = thread_runnable_state(t->state);
        int old_cls = t->sched_cls;
        int old_qos = t->qos;
        if (runnable)
            fair_detach_locked(cpu, t);
        t->sched_cls = SCHED_CLASS_FAIR;
        t->qos = QOS_DEFAULT;
        t->qos_tagged = 0;
        t->qos_max = t->role == ROLE_SYSTEM ? QOS_UTILITY : QOS_DEFAULT;
        fair_group_ref_move_locked(cpu, t, old_cls, old_qos);
        t->dl.runtime = 0;
        t->dl.deadline = 0;
        t->dl.period = 0;
        t->dl.budget = 0;
        t->dl.abs_deadline = 0;
        t->dl.period_start = 0;
        if (runnable)
            fair_place_locked(cpu, t);
        spin_unlock_irq(&cpu->rq.lock, fl);
        thread_priority_sync(t);
    }
    vmm_switch(mmu);
    if (old && old != mmu && old != vmm_kernel_root())
        vmm_free_root(old);
    return 0;
}

/* Find a thread by pid. Caller holds s_sched_lock (find_locked), or use
   the public wrapper. Scans the main thread, per-CPU idles, and every
   runqueue (running threads are on their CPU's list). */
static struct thread *thread_find_locked(int pid)
{
    if (pid <= 0)
        return 0;
    if (main_thread.pid == pid)
        return &main_thread;
    uint32_t n = cpu_count();
    for (uint32_t i = 0; i < n; i++)
    {
        if (g_cpus[i].idle && g_cpus[i].idle->pid == pid)
            return g_cpus[i].idle;
    }
    for (uint32_t i = 0; i < n; i++)
    {
        struct cpu *cpu = &g_cpus[i];
        spin_lock(&cpu->rq.lock);
        struct thread *head = cpu->rq.head;
        struct thread *found = 0;
        if (head)
        {
            struct thread *t = head;
            do {
                if (t->pid == pid)
                {
                    found = t;
                    break;
                }
                t = t->next;
            } while (t != head);
        }
        spin_unlock(&cpu->rq.lock);
        if (found)
            return found;
    }
    return 0;
}

static struct thread *thread_find_by_pid(int pid)
{
    unsigned long flags = spin_lock_irq(&s_sched_lock);
    struct thread *t = thread_find_locked(pid);
    spin_unlock_irq(&s_sched_lock, flags);
    return t;
}

struct thread *sched_find_by_pid(int pid)
{
    return thread_find_by_pid(pid);
}

/* Is `t` still the registered thread for `pid`? Pointer-identity
   check under s_sched_lock: snapshot/find callers dereference the
   result later, and a reaped+reallocated thread struct would pass a
   naive pid compare. Call immediately before acting on t. */
int sched_thread_registered(struct thread *t, int pid)
{
    if (!t || pid <= 0)
        return 0;
    unsigned long flags = spin_lock_irq(&s_sched_lock);
    int ok = (thread_find_locked(pid) == t);
    spin_unlock_irq(&s_sched_lock, flags);
    return ok;
}

void sched_thread_get(struct thread *t)
{
    if (t)
        __atomic_add_fetch(&t->refcount, 1, __ATOMIC_ACQ_REL);
}

/* Threads whose last ref dropped on their own stack: struct memory
   is freed by sched_reap_deferred from another thread's context. */
static struct thread *s_deferred_free;

extern void shm_thread_exit(struct thread *t);

static void thread_destroy(struct thread *t)
{
    shm_thread_exit(t);
    /* FD_SOCKET descriptors are released by thread_close_fds at
       exit, so no owner sweep is needed here. */
    if (t->stack_base)
    {
        uint64_t stack_frames = (THREAD_STACK_SIZE + PAGE_SIZE - 1) / PAGE_SIZE;
        pmm_free_frames(t->stack_base, stack_frames);
        t->stack_base = 0;
    }
    vmm_free_root(t->mmu);
    t->mmu = 0;
    /* Poison key fields to catch use-after-free in scheduler lists
       (e.g. a zombie freed without being unlinked from s_zombie_head). */
    t->state = 0xdead;
    t->next = (struct thread *)0xdead000000000001ULL;
    kfree(t);
}

void sched_thread_put(struct thread *t)
{
    if (!t)
        return;
    int n = __atomic_sub_fetch(&t->refcount, 1, __ATOMIC_ACQ_REL);
    if (n > 0)
        return;
    if (n < 0 || t->state != THREAD_ZOMBIE)
    {
        /* Over-put or live thread at zero: leak rather than corrupt.
           Main/idle threads only reach here on a refcount bug (their
           initial ref is never dropped). */
        printk("SCHED BUG: thread refcount underflow pid=%d state=%d n=%d caller=%p t=%p ppid=%d exit=%d name=%s\n",
               t->pid, t->state, n, __builtin_return_address(0), (void *)t,
               t->parent_pid, t->exit_status, t->name);
        return;
    }
    if (t == sched_current())
    {
        unsigned long flags = spin_lock_irq(&s_sched_lock);
        t->next = s_deferred_free;
        s_deferred_free = t;
        spin_unlock_irq(&s_sched_lock, flags);
        return;
    }
    thread_destroy(t);
}

static void sched_reap_deferred(void)
{
    unsigned long flags = spin_lock_irq(&s_sched_lock);
    struct thread *list = s_deferred_free;
    s_deferred_free = 0;
    spin_unlock_irq(&s_sched_lock, flags);
    while (list)
    {
        struct thread *next = list->next;
        thread_destroy(list);
        list = next;
    }
}

struct thread *sched_find_by_pid_held(int pid)
{
    if (pid <= 0)
        return 0;
    unsigned long flags = spin_lock_irq(&s_sched_lock);
    struct thread *t = thread_find_locked(pid);
    if (t)
        __atomic_add_fetch(&t->refcount, 1, __ATOMIC_ACQ_REL);
    spin_unlock_irq(&s_sched_lock, flags);
    return t;
}

int sched_snapshot_thread(int pid, struct thread_snapshot *out)
{
    if (!out || pid <= 0)
        return 0;
    unsigned long flags = spin_lock_irq(&s_sched_lock);
    struct thread *t = thread_find_locked(pid);
    if (!t)
    {
        spin_unlock_irq(&s_sched_lock, flags);
        return 0;
    }
    memset(out, 0, sizeof(*out));
    out->pid = t->pid;
    out->parent_pid = t->parent_pid;
    out->cpu_id = t->cpu_id;
    out->state = t->state;
    out->sched_class = t->sched_cls;
    out->qos = t->qos;
    out->group_id = t->group_id;
    out->util_permille = t->util_permille;
    out->cpu_time_ns = t->cpu_time_ns;
    /* RSS counted here, under s_sched_lock: the thread is still
       registered, so its mmu root cannot be freed concurrently
       (reap unlinks under this lock before freeing). */
    out->rss_frames = t->mmu ? mmu_user_frame_count(t->mmu) : 0;
    out->blocked_since_ns = t->blocked_since_ns;
    out->quota_limit_ns = t->quota_limit_ns;
    out->quota_period_ns = t->quota_period_ns;
    out->quota_used_ns = t->quota_used_ns;
    out->mem_limit_frames = t->mem_limit_frames;
    for (int i = 0; i < 15 && t->name[i]; i++)
        out->name[i] = t->name[i];
    if (t->blocked_on)
    {
        for (int i = 0; i < 23 && t->blocked_on[i]; i++)
            out->blocked_on[i] = t->blocked_on[i];
    }
    spin_unlock_irq(&s_sched_lock, flags);
    return 1;
}

/* Free a zombie's resources (list unlinking is the caller's job, under
   s_sched_lock). */
extern void shm_thread_exit(struct thread *t);

static void thread_free_zombie(struct thread *z)
{
    /* Drop only the initial ref: struct/stack/mm are freed by
       thread_destroy when the LAST holder drops (holders may still
       be reading fields - e.g. a foreach callback in flight). */
    sched_thread_put(z);
}

static void reap_zombies(void)
{
    /* Fast path: idle threads yield every wakeup; most calls find no
       zombies. A stale empty read just defers reaping to the next
       yield, which is always soon. */
    if (!s_zombie_head)
        return;
    struct thread *orphans = 0;
    unsigned long flags = spin_lock_irq(&s_sched_lock);
    struct thread *prev = 0;
    struct thread *z = s_zombie_head;
    while (z)
    {
        struct thread *nxt = z->next;
        /* Keep zombies whose parent is still alive so it can waitpid()
           them. Orphans (parent gone) or parentless threads are reaped.
           z->parent is set at spawn and cleared by sched_exit() when the
           parent exits, so it stays valid under s_sched_lock. A BLOCKED
           parent (e.g. blocked in waitpid) is invisible to
           thread_find_locked() (which only searches runqueues), so we
           must use z->parent here instead. */
        if (!z->parent || z->parent_pid == 0 ||
            z->parent->state == THREAD_ZOMBIE)
        {
            if (prev)
                prev->next = nxt;
            else
                s_zombie_head = nxt;
            z->next = orphans;
            orphans = z;
        }
        else
        {
            prev = z;
        }
        z = nxt;
    }
    spin_unlock_irq(&s_sched_lock, flags);

    while (orphans)
    {
        /* Defensive: if the orphan list is corrupted (e.g. a zombie was
           freed without being unlinked), orphans may point to freed
           memory. Detect the poison written by thread_destroy() and
           stop rather than page-faulting. */
        if (orphans->state == 0xdead)
        {
            printk("SCHED BUG: orphan %p was already freed (state=0xdead)\n",
                   (void *)orphans);
            break;
        }
        struct thread *next = orphans->next;
        thread_free_zombie(orphans);
        orphans = next;
    }
}

static void sched_yield_impl(int from_irq)
{
    struct cpu *cpu = cpu_current();
    struct thread *old = cpu ? cpu->current : 0;
    if (!old)
        return;
    if (cpu_preempt_disabled())
        return;
    cpu->need_reschedule = 0;

    /* Housekeeping does blocking work (init respawn reads/execs a
       whole ELF via the VFS/block mutexes; zombie reap frees VM
       roots): thread context only. IRQ-context yields (timer tick,
       reschedule IPI) are pure pick+switch; the idle thread's
       thread-context yield and blocking waits run this promptly. */
    if (!from_irq)
    {
        sched_reap_deferred();
        reap_zombies();
        sched_check_init();
        mce_process_pending();
    }

    old = cpu->current;
    if (!old)
        return;

    hal_cpu_irq_disable();
    spin_lock(&cpu->rq.lock);
    /* A thread that is mid-block (sched_prepare_block marked it BLOCKED
       but it still runs here until sched_suspend_preblocked) owns its own
       switch-out: a yield (timer/IPI) must not resurrect it to READY and
       then SWITCHING, which would orphan it from the run queues. */
    if (old->state == THREAD_BLOCKED)
    {
        spin_unlock(&cpu->rq.lock);
        if (!from_irq)
            hal_cpu_irq_enable();
        return;
    }
    /* §11.3: a CPU with a single runnable thread needs no periodic tick
     * for preemption. Skip the pick walk (and renew the quantum) when
     * nothing else can run and no deadline budget is exhausted. */
    if (from_irq && old != cpu->idle && !cpu->need_reschedule)
    {
        int others = 0;
        struct thread *h = cpu->rq.head;
        if (h)
        {
            struct thread *x = h;
            do {
                if (x != old && (x->state == THREAD_READY ||
                                 x->state == THREAD_SWITCHING))
                    others++;
                x = x->next;
            } while (x != h);
        }
        struct thread *eff = fair_eff_thread(old, cpu->id);
        int throttled = eff->sched_cls == SCHED_CLASS_DEADLINE &&
                        eff->dl.budget == 0;
        if (!others && !throttled)
        {
            old->quantum = sched_run_quantum(old);
            spin_unlock(&cpu->rq.lock);
            return;
        }
    }
    fair_charge_locked(cpu, old, clock_mono_ns());
    /* Voluntary yield: send the thread behind its equals (§6.4 lag
     * semantics; otherwise a yield-heavy loop pins the lowest
     * vruntime and starves everyone else). */
    if (!from_irq && old != cpu->idle && old->sched_cls == SCHED_CLASS_FAIR)
    {
        struct fair_group_ent *g = fair_group_ent_get(
            &s_fair[cpu->id], old->group_id, old->qos, 0);
        if (g)
            fair_ent_yield_penalty(&g->threads, &old->fair);
    }
    old->state = THREAD_READY;
    struct thread *next = rq_pick_locked(cpu, old);
    if (next)
    {
        /* Mark under the same lock hold as the pick: otherwise another
           CPU could steal this READY thread in the window and run it
           concurrently (double execution corrupts its kernel stack). */
        next->state = THREAD_RUNNING;
        cpu->current = next;
        /* Keep old on its runqueue but unavailable until assembly saves rsp. */
        old->state = THREAD_SWITCHING;
    }
    spin_unlock(&cpu->rq.lock);

    /* The idle thread yields every tick; scanning all runqueues for it
       is pure waste (see STEAL_BACKOFF_TICKS). Wakeup placement and the
       periodic balancer cover load movement; a busy thread's yield,
       block or exit still steals immediately (subject to backoff). */
    if (!next && old != cpu->idle)
        next = sched_try_steal(cpu); /* marks RUNNING/current itself */

    if (!next)
    {
        next = cpu->idle;
        if (next && next != old)
        {
            next->state = THREAD_RUNNING;
            cpu->current = next;
        }
    }
    if (!next || next == old)
    {
        old->state = THREAD_RUNNING;
        old->quantum = sched_run_quantum(old);
        sched_charge(cpu, old);
        /* From IRQ: IF was off on entry (interrupt gate) and the ISR
           epilogue restores flags; enabling here would open a nested-
           interrupt window inside the handler. */
        if (!from_irq)
            hal_cpu_irq_enable();
        return;
    }
    sched_switch_tail(cpu, old, next, !from_irq);
}

void sched_yield(void)
{
    sched_yield_impl(0);
}

/* Yield from interrupt context (timer tick, reschedule IPI): pick and
   switch only, no zombie reap/init respawn, no IRQ enable on the
   self-pick path. */
void sched_yield_irq(void)
{
    sched_yield_impl(1);
}

void sched_exit(int status)
{
    struct cpu *cpu = cpu_current();
    struct thread *self = cpu ? cpu->current : 0;
    if (!self)
        return;

    /* NOTE: state=THREAD_ZOMBIE is only assigned at unlink time below.
       Assigning it here (pre-unlink, IRQs on) let a timer IRQ's yield
       path resurrect the exiting thread to THREAD_RUNNING while it was
       still current+in-rq, linking a RUNNING "zombie" (observed in
       testing: refcount guard tripped on the dhcp thread). */
    self->exit_status = status;
    /* Final charge before releasing mutexes: runtime spent running
     * on a donor's context is charged to that donor (§8). */
    sched_charge(cpu, self);
    /* Release held kernel mutexes: waiters must not sleep forever
       on a dead owner (the mutex would stay locked forever). */
    mutex_release_all_held(self);
    xhci_mutex_release_all(self);
    futex_thread_exit(self);
    thread_close_fds(self);
    klog("Sched: '%s' (pid=%d) exiting status=%d\n", self->name, self->pid, status);

    if (self == g_init_thread)
    {
        __atomic_store_n(&g_init_dead, 1, __ATOMIC_RELEASE);
        klog("Sched: init (pid=%d) exited -- will respawn\n", self->pid);
    }

    hal_cpu_irq_disable();
    spin_lock(&s_sched_lock);
    spin_lock(&cpu->rq.lock);
    fair_detach_locked(cpu, self); /* leave the fair/deadline trees */
    rq_remove_locked(cpu, self);
    /* Mark ZOMBIE before dropping the rq lock: donation_resolve()
       treats ZOMBIE owners as chain-terminated, so no pick on any CPU
       can follow a donate_to into this thread while we clear the
       incoming pointers below. */
    self->state = THREAD_ZOMBIE;
    self->next = s_zombie_head;
    s_zombie_head = self;
    /* Orphan any zombie children of self: their parent pointer references
       self, which is about to become unreachable. Clearing it lets
       reap_zombies() collect them instead of leaving them stranded. */
    {
        struct thread *z = s_zombie_head;
        while (z)
        {
            if (z->parent == self)
                z->parent = 0;
            z = z->next;
        }
    }
    self->donate_to = 0;
    self->donate_from = 0;
    spin_unlock(&cpu->rq.lock);

    /* Capture the waker before releasing s_sched_lock: reap_zombies() on
       another CPU could run between the unlock and the wake, but it only
       reaps orphans (no live parent), and self has a live parent, so
       self->parent stays valid. */
    struct thread *waker = 0;
    if (self->parent && self->parent_pid > 0 &&
        self->parent->pid == self->parent_pid &&
        self->parent->state != THREAD_ZOMBIE)
        waker = self->parent;

    /* Any thread still donating to self will see self->state == ZOMBIE
       in donation_resolve() / fair_eff_thread() and stop the chain there,
       so no cross-CPU scan is needed. self->donate_to/donate_from are
       already cleared above. */

    spin_lock(&cpu->rq.lock);
    struct thread *next = rq_pick_locked(cpu, 0);
    if (next == self)
        next = 0; /* stale tree entry for the exiting thread: never resurrect */
    if (next)
    {
        next->state = THREAD_RUNNING;
        cpu->current = next;
    }
    spin_unlock(&cpu->rq.lock);
    spin_unlock(&s_sched_lock);

    /* Wake the parent waitpid() after releasing all scheduler locks.
       sched_wake() takes the parent CPU's rq lock and may send an IPI;
       doing it with s_sched_lock held could deadlock against
       sched_has_child()/thread_find_locked() on another CPU that holds
       a rq lock and waits for s_sched_lock. */
    if (waker)
        sched_wake(waker);

    if (!next)
        next = sched_try_steal(cpu); /* marks RUNNING/current itself */
    if (!next)
    {
        next = cpu->idle;
        if (next)
        {
            next->state = THREAD_RUNNING;
            cpu->current = next;
        }
    }
    if (next == self)
    {
        /* A stale pick/steal handed back the exiting thread itself:
           fall back to the idle thread rather than parking the CPU
           (IRQs are off here, so parking wedges the whole CPU). */
        next = cpu->idle;
        if (next && next != self)
        {
            next->state = THREAD_RUNNING;
            cpu->current = next;
        }
    }
    if (!next || next == self)
    {
        /* Nowhere to go (only reachable before per-CPU idles exist):
           park forever rather than resuming a zombie. */
        for (;;)
            hal_cpu_halt();
    }

    /* Exit cleanup must follow this path's final spinlock releases:
       lockdebug tracks held locks by their acquisition owner. */
    lockdebug_thread_exit(self);
    sched_switch_tail(cpu, self, next, 1);
}

static void blocked_clear(struct thread *t);

/* A thread that stopped waiting stops donating (§8): clear its
 * donate_to link and the owner's matching donate_from. A woken OWNER
 * also ends the donations it was receiving, dropping queued donors
 * back to plain blocked threads (detached under their own rq lock). */
static void sched_donation_on_wake(struct thread *t)
{
    if (!t)
        return;
    struct thread *o = t->donate_to;
    if (o)
    {
        t->donate_to = 0;
        if (o->donate_from == t)
            o->donate_from = 0;
    }
    /* Donors still queued for t are cleaned in the pick under their own
       rq lock once their donation no longer resolves (no cross-rq lock
       taking here: callers hold t's rq lock). */
    struct thread *d = t->donate_from;
    t->donate_from = 0;
    while (d)
    {
        struct thread *nd = d->donate_from;
        d->donate_to = 0;
        d = nd;
    }
}

void sched_tick(void)
{
    struct cpu *cpu = cpu_current();
    if (!cpu)
        return;
    struct thread *cur = cpu->current;
    if (cur && cur->quantum > 0)
        cur->quantum--;

    /* Wake local sleepers whose deadline has passed. Sleeping threads
       stay on their own CPU's runqueue, and every online CPU ticks, so
       no cross-CPU scan is needed here. */
    uint64_t now = clock_mono_ns();

    /* CPU quota charging (sys_setquota): charge the interrupted thread
     * for the time since the last tick on this CPU; on exhaustion park
     * it until the window ends (the sleeper wake below picks it up).
     * The timer wrapper's post-tick sched_yield performs the switch. */
    if (cur && cur->quota_period_ns) {
        if (cur->quota_window_start_ns == 0 ||
            now - cur->quota_window_start_ns >= cur->quota_period_ns) {
            cur->quota_window_start_ns = now;
            cur->quota_used_ns = 0;
        }
        if (cpu->quota_last_ns && now > cpu->quota_last_ns)
            cur->quota_used_ns += now - cpu->quota_last_ns;
        cpu->quota_last_ns = now;
        if (cur->quota_limit_ns &&
            cur->quota_used_ns >= cur->quota_limit_ns) {
            cur->blocked_on = "quota";
            cur->sleep_deadline_ns =
                cur->quota_window_start_ns + cur->quota_period_ns;
            cur->quantum = 0; /* post-tick yield switches away now */
            sched_prepare_block();
        }
    } else {
        cpu->quota_last_ns = now;
    }
    /* Trylock: if this CPU's interrupted thread holds the rq lock
       (plain-lock sections such as migration), spinning here with IF
       off would self-deadlock. Skipping one tick only delays sleeper
       wakeups by 1 ms. */
    if (!spin_trylock(&cpu->rq.lock))
        return;
    /* Incremental charge (§11.3): slice/budget consumption is booked
     * every tick so CBS throttling and slice expiry land on time even
     * for a continuously running thread; switch-out charging tops up
     * any interval this trylock skipped. */
    if (cur && cur != cpu->idle)
        fair_charge_locked(cpu, cur, now);
    uint64_t next_wake = 0;
    struct thread *head = cpu->rq.head;
    if (head)
    {
        struct thread *t = head;
        do {
            if (t->sched_cls == SCHED_CLASS_DEADLINE)
            {
                uint64_t old_abs = t->dl.abs_deadline;
                sched_dl_refresh_period(&t->dl, now);
                if (t->dl.abs_deadline != old_abs && t->dl_node.in_tree)
                {
                    t->dl_node.abs_deadline = t->dl.abs_deadline;
                    dl_node_reposition(&s_fair[cpu->id].dl_tree,
                                       &t->dl_node);
                }
            }
            if (t->state == THREAD_BLOCKED &&
                t->sleep_deadline_ns != 0 &&
                now >= t->sleep_deadline_ns)
            {
                t->sleep_deadline_ns = 0;
                blocked_clear(t);
                t->state = THREAD_READY;
                fair_place_locked(cpu, t);
                sched_donation_on_wake(t);
                /* A woken sleeper that outranks the running thread
                 * preempts at this tick, not at quantum expiry (§6.4). */
                if (cur && fair_wakeup_preempts_locked(cpu, t))
                    cpu->need_reschedule = 1;
            }
            else if (t->state == THREAD_BLOCKED && t->sleep_deadline_ns &&
                     (next_wake == 0 || t->sleep_deadline_ns < next_wake))
            {
                next_wake = t->sleep_deadline_ns;
            }
            t = t->next;
        } while (t != head);
    }
    if (cur && cur->fair.vruntime > FAIR_REBASE_THRESHOLD)
        fair_rebase_cpu_locked(cpu);
    spin_unlock(&cpu->rq.lock);

    /* High-resolution wakeup (§11.3): arm the TSC-deadline one-shot for
       the earliest remaining sleeper instead of waiting for the 1 ms
       tick. No-op in periodic-timer mode. */
    if (next_wake)
    {
        uint64_t now2 = clock_mono_ns();
        if (next_wake > now2)
            apic_timer_wake_at_ns(next_wake - now2);
    }

    /* §9.3 cadence: 4 ms within the cache domain, 32 ms across
     * domains (plus core-type re-placement on the slow cadence). */
    if ((cpu->ticks & 3) == 0)
        sched_balance(cpu, 0);
    if ((cpu->ticks & 31) == 0)
    {
        sched_balance(cpu, 1);
        sched_core_balance(cpu);
        /* One CPU reconciles global shares to avoid duplicate work. */
        if (cpu->id == 0)
            sched_rebalance_global();
    }
}

/* Block the calling thread for at least ns nanoseconds.
   Returns immediately if ns == 0. */
void sched_sleep_ns(uint64_t ns)
{
    if (ns == 0)
        return;
    struct thread *cur = sched_current();
    if (!cur)
        return;
    cur->sleep_deadline_ns = clock_mono_ns() + ns;
    sched_prepare_block();
    if (clock_mono_ns() >= cur->sleep_deadline_ns)
    {
        sched_cancel_block(cur);
        cur->sleep_deadline_ns = 0;
        return;
    }
    /* Arm the one-shot before switching away: with no other work this
       CPU wakes exactly at the deadline instead of the next tick. */
    apic_timer_wake_at_ns(ns);
    sched_suspend_preblocked();
    cur->sleep_deadline_ns = 0;
}

void sched_mark_init(struct thread *t)
{
    unsigned long flags = spin_lock_irq(&s_sched_lock);
    g_init_thread = t;
    spin_unlock_irq(&s_sched_lock, flags);
}

int sched_is_protected(struct thread *t)
{
    return (t == &main_thread || thread_is_any_idle(t));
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

int sched_kill_thread(struct thread *victim, int sig)
{
    if (!victim || sig < 1 || sig >= NSIG)
        return -EINVAL;
    if (sched_is_protected(victim))
        return -EPERM;
    __atomic_fetch_or(&victim->sig_pending, (1ULL << sig), __ATOMIC_RELEASE);
    if (victim->state == THREAD_BLOCKED)
        sched_wake(victim);
    struct cpu *me = cpu_current();
    if (me && victim->cpu_id >= 0 && (uint32_t)victim->cpu_id != me->id)
        smp_send_reschedule((uint32_t)victim->cpu_id);
    return 0;
}

/* If the userspace init process died, reap its zombie and respawn it.
   The atomic exchange ensures exactly one CPU performs the respawn. */
static void sched_check_init(void)
{
    if (!__atomic_exchange_n(&g_init_dead, 0, __ATOMIC_ACQ_REL))
        return;
    struct thread *dead = g_init_thread;
    g_init_thread = 0;
    if (dead)
        sched_reap_zombie(dead);
    kernel_respawn_init();
}

void sched_foreach(void (*fn)(struct thread *, void *), void *arg)
{
    if (!fn)
        return;
    /* Snapshot under lock, invoke unlocked: callbacks (kill fan-out)
       must not block, and must not need scheduler locks. */
    unsigned long flags = spin_lock_irq(&s_sched_lock);
    uint32_t total = 1; /* main */

    uint32_t ncpu = cpu_count();
    for (uint32_t i = 0; i < ncpu; i++)
    {
        if (g_cpus[i].idle)
            total++;
        spin_lock(&g_cpus[i].rq.lock);
        struct thread *head = g_cpus[i].rq.head;
        if (head)
        {
            struct thread *t = head;
            do {
                if (t != &main_thread)
                    total++;
                t = t->next;
            } while (t != head);
        }
        spin_unlock(&g_cpus[i].rq.lock);
    }

    /* Static snapshot buffer preferred: the old code kmalloc'd under
       s_sched_lock (spin_irq) and silently skipped the whole scan
       (watchdog supervision included) on allocation failure. Nested
       foreach (depth>0, only possible from a callback) falls back to
       the heap path so reentrancy keeps working. */
    static struct thread *s_foreach_static[1024];
    static int s_foreach_depth;
    struct thread **list;
    uint32_t cap_limit;
    int heap_list = 0;
    if (s_foreach_depth == 0)
    {
        list = s_foreach_static;
        cap_limit = 1024;
        if (total > cap_limit)
        {
            static int warned;
            if (!warned)
            {
                warned = 1;
                printk("SCHED: foreach snapshot truncated at %u of %u threads\n",
                       cap_limit, total);
            }
        }
    }
    else
    {
        list = kmalloc(sizeof(struct thread *) * total);
        if (!list)
        {
            spin_unlock_irq(&s_sched_lock, flags);
            return;
        }
        heap_list = 1;
        cap_limit = total;
    }
    s_foreach_depth++;
    uint32_t idx = 0;
    list[idx++] = &main_thread;
    __atomic_add_fetch(&main_thread.refcount, 1, __ATOMIC_ACQ_REL);
    for (uint32_t i = 0; i < ncpu; i++)
    {
        if (g_cpus[i].idle && idx < cap_limit)
        {
            list[idx] = g_cpus[i].idle;
            __atomic_add_fetch(&list[idx]->refcount, 1, __ATOMIC_ACQ_REL);
            idx++;
        }
        spin_lock(&g_cpus[i].rq.lock);
        struct thread *head = g_cpus[i].rq.head;
        if (head)
        {
            struct thread *t = head;
            do {
                if (t != &main_thread && idx < cap_limit)
                {
                    list[idx] = t;
                    __atomic_add_fetch(&t->refcount, 1, __ATOMIC_ACQ_REL);
                    idx++;
                }
                t = t->next;
            } while (t != head);
        }
        spin_unlock(&g_cpus[i].rq.lock);
    }
    spin_unlock_irq(&s_sched_lock, flags);

    /* Callbacks run with a held ref each: the struct (and its mmu/
       stack) stays alive even if the thread exits mid-scan. */
    for (uint32_t i = 0; i < idx; i++)
        fn(list[i], arg);
    for (uint32_t i = 0; i < idx; i++)
        sched_thread_put(list[i]);
    if (heap_list)
        kfree(list);
    flags = spin_lock_irq(&s_sched_lock);
    s_foreach_depth--;
    spin_unlock_irq(&s_sched_lock, flags);
}

/* Blocked-state bookkeeping (watchdog/hung-task detector). Only the
 * thread itself writes these fields; the watchdog thread reads them.
 * Quiescent-state reads tolerate a torn/stale value -- the detector
 * re-checks state under the same snapshot before acting. */
static void blocked_stamp(struct thread *t, const char *def_reason)
{
    if (!t->blocked_since_ns)
        t->blocked_since_ns = clock_mono_ns();
    if (!t->blocked_on)
        t->blocked_on = t->sleep_deadline_ns ? "sleep" : def_reason;
}

static void blocked_clear(struct thread *t)
{
    t->blocked_since_ns = 0;
    t->blocked_on = 0;
    t->blocked_warned_since = 0;
}

void sched_prepare_block(void)
{
    struct cpu *cpu = cpu_current();
    struct thread *t = cpu ? cpu->current : 0;
    if (!t)
        return;
    blocked_stamp(t, "kernel-wait");
    unsigned long flags = spin_lock_irq(&cpu->rq.lock);
    if (t->state != THREAD_BLOCKED)
    {
        fair_charge_locked(cpu, t, clock_mono_ns());
        fair_detach_locked(cpu, t);
    }
    t->state = THREAD_BLOCKED;
    spin_unlock_irq(&cpu->rq.lock, flags);
}

/* Undo a sched_prepare_block() whose predicate turned out true
   without suspending: flip BLOCKED back to READY under the rq lock
   (no placement/migration - the thread is still running here). */
void sched_cancel_block(struct thread *t)
{
    if (!t || t->cpu_id < 0 || (uint32_t)t->cpu_id >= cpu_count())
        return;
    struct cpu *cpu = &g_cpus[t->cpu_id];
    unsigned long flags = spin_lock_irq(&cpu->rq.lock);
    if (t->state == THREAD_BLOCKED)
    {
        blocked_clear(t);
        t->state = THREAD_READY;
        /* prepare_block detached it from the trees; cancel means it
         * never sleeps, so re-place it or it would never be picked. */
        fair_place_locked(cpu, t);
    }
    spin_unlock_irq(&cpu->rq.lock, flags);
}

static void sched_suspend_impl(int preblocked, int from_irq)
{
    struct cpu *cpu = cpu_current();
    struct thread *old = cpu ? cpu->current : 0;
    if (!old)
    {
        hal_cpu_halt();
        return;
    }
    if (cpu_preempt_disabled())
        return;

    hal_cpu_irq_disable();
    spin_lock(&cpu->rq.lock);
    if (preblocked && old->state != THREAD_BLOCKED)
    {
        /* Woken between sched_prepare_block() and here: the waker
           already flipped us READY under the rq lock, so there is
           nothing to wait for. */
        spin_unlock(&cpu->rq.lock);
        if (!from_irq)
            hal_cpu_irq_enable();
        return;
    }
    if (old->state != THREAD_BLOCKED)
    {
        blocked_stamp(old, "kernel-suspend");
        fair_charge_locked(cpu, old, clock_mono_ns());
        fair_detach_locked(cpu, old);
    }
    old->state = THREAD_BLOCKED;
    struct thread *next = rq_pick_locked(cpu, old);
    if (next)
    {
        next->state = THREAD_RUNNING;
        cpu->current = next;
    }
    spin_unlock(&cpu->rq.lock);

    if (!next)
        next = sched_try_steal(cpu); /* marks RUNNING/current itself */
    if (!next)
    {
        next = cpu->idle;
        if (next && next != old)
        {
            next->state = THREAD_RUNNING;
            cpu->current = next;
        }
    }
    if (!next)
    {
        /* No runnable thread and no idle thread yet (only reachable
           before sched_init): halt in place until the sleep deadline
           passes, as the pre-SMP scheduler did. With an idle thread
           installed this branch is dead: old stays BLOCKED here and
           the idle thread runs until this CPU's tick wakes it. */
        while (old->sleep_deadline_ns != 0 &&
               clock_mono_ns() < old->sleep_deadline_ns)
            hal_cpu_halt();
        if (old->sleep_deadline_ns != 0 &&
            clock_mono_ns() >= old->sleep_deadline_ns)
            old->sleep_deadline_ns = 0;
        blocked_clear(old);
        {
            unsigned long fl = spin_lock_irq(&cpu->rq.lock);
            fair_place_locked(cpu, old);
            spin_unlock_irq(&cpu->rq.lock, fl);
        }
        old->state = THREAD_RUNNING;
        sched_charge(cpu, old);
        hal_cpu_irq_enable();
        return;
    }
    sched_switch_tail(cpu, old, next, !from_irq);
}

void sched_suspend(void)
{
    sched_suspend_impl(0, 0);
}

void sched_suspend_preblocked(void)
{
    sched_suspend_impl(1, 0);
}

void sched_suspend_preblocked_irq(void)
{
    sched_suspend_impl(1, 1);
}

void sched_wake(struct thread *t)
{
    if (!t)
        return;
    if (t->cpu_id < 0 || (uint32_t)t->cpu_id >= cpu_count())
        return;
    struct cpu *cpu = &g_cpus[t->cpu_id];

    /* sched_prepare_block() marks the current thread BLOCKED before
       sched_suspend_preblocked() switches away. If a wake arrives in that
       interval, make it runnable on its current CPU and let the suspend
       path observe READY and return. The thread never slept, so no
       fair placement applies (detach saved lags that go unused).
       Migration is safe only after it is no longer current here. */
    int preempt = 0;
    unsigned long flags = spin_lock_irq(&cpu->rq.lock);
    if (t->state == THREAD_BLOCKED)
    {
        blocked_clear(t);
        t->state = THREAD_READY;
        /* Re-enter the fair trees: prepare_block detached it, and the
           suspend that follows observes READY and returns without
           switching, so it keeps running here. */
        fair_place_locked(cpu, t);
        sched_donation_on_wake(t);
        preempt = fair_wakeup_preempts_locked(cpu, t);
        if (preempt)
            cpu->need_reschedule = 1;
        spin_unlock_irq(&cpu->rq.lock, flags);
        sched_notify_cpu(cpu);
        return;
    }
    spin_unlock_irq(&cpu->rq.lock, flags);

    {
        if (!((t->affinity >> cpu->id) & 1ULL))
        {
            sched_migrate(t);
        }
        else
        {
            uint32_t to = sched_choose_cpu_for(t);
            /* Move only for a strict improvement (the old wake policy).
               Without the load comparison, lowest-id tie-breaking pulled
               every woken thread to CPU0 and then bounced it back:
               constant migrations, cold caches on each wake. */
            if (to != (uint32_t)t->cpu_id &&
                rq_runnable_count(&g_cpus[to]) < rq_runnable_count(cpu))
                sched_migrate_to(t, to);
        }
        cpu = &g_cpus[t->cpu_id];
    }

    for (;;)
    {
        /* Revalidate: a concurrent wake or migration may have moved the
         * thread while we waited for this rq lock; placing it on the
         * wrong queue would corrupt that CPU's trees. */
        int cid = t->cpu_id;
        if (cid < 0 || (uint32_t)cid >= cpu_count())
            return;
        cpu = &g_cpus[cid];
        flags = spin_lock_irq(&cpu->rq.lock);
        if (t->cpu_id != cid)
        {
            spin_unlock_irq(&cpu->rq.lock, flags);
            continue;
        }
        if (t->state == THREAD_BLOCKED)
        {
            blocked_clear(t);
            t->state = THREAD_READY;
            /* Sleeper re-entry (§6.4): stored lag scaled and credit
             * clamped, or the CBS wakeup rules for deadline threads. */
            fair_place_locked(cpu, t);
            sched_donation_on_wake(t);
            preempt = fair_wakeup_preempts_locked(cpu, t);
            if (preempt)
                cpu->need_reschedule = 1;
        }
        spin_unlock_irq(&cpu->rq.lock, flags);
        break;
    }

    /* An idle target always needs the IPI; a preempting wakeup needs
     * it on other CPUs (same-CPU wakeups see need_reschedule). */
    if (cpu->current == cpu->idle || preempt)
        sched_notify_cpu(cpu);
}

int sched_set_affinity(struct thread *t, uint64_t mask)
{
    if (!t)
        return -1;
    unsigned long flags = spin_lock_irq(&s_sched_lock);
    t->affinity = mask;
    spin_unlock_irq(&s_sched_lock, flags);
    /* A partitioned reservation cannot follow an affinity change that
     * excludes its CPU (§5.3): revoke it back to Fair first. */
    if (t->sched_cls == SCHED_CLASS_DEADLINE && t->cpu_id >= 0 &&
        !((mask >> t->cpu_id) & 1ULL))
        sched_clear_deadline(t);
    /* Migrate now when the thread is not running; a RUNNING thread
       keeps its CPU until it next blocks/yields, then placement and
       stealing honor the new mask. */
    if (t->state == THREAD_READY || t->state == THREAD_BLOCKED)
        sched_migrate(t);
    return 0;
}

uint64_t sched_get_affinity(struct thread *t)
{
    return t ? t->affinity : 0;
}

/* Apply a class/QoS change with the detach/place dance when the
 * thread is runnable, so its lag is re-based at the new level rather
 * than carried stale across buckets (§6.4). A BLOCKED thread simply
 * takes the new context at its next placement. */
static int fair_apply_class_qos(struct thread *t, int cls, int qos,
                                int tagged)
{
    if (!t)
        return -EINVAL;
    if (t->cpu_id < 0 || (uint32_t)t->cpu_id >= cpu_count())
    {
        t->sched_cls = (uint8_t)cls;
        t->qos = (uint8_t)qos;
        if (tagged)
            t->qos_tagged = 1;
        t->fair.slice_ns = (uint32_t)sched_eff_slice_ns(
            qos, t->burst_avg_ns, t->qos_tagged);
        thread_priority_sync(t);
        return 0;
    }
    /* The thread can migrate while we wait for its rq lock: revalidate
     * the queue under the lock or the detach/place would touch another
     * CPU's trees (corruption). */
    for (;;)
    {
        int cid = t->cpu_id;
        if (cid < 0 || (uint32_t)cid >= cpu_count())
            break;
        struct cpu *cpu = &g_cpus[cid];
        int old_cls = t->sched_cls;
        int old_qos = t->qos;
        unsigned long flags = spin_lock_irq(&cpu->rq.lock);
        if (t->cpu_id != cid)
        {
            spin_unlock_irq(&cpu->rq.lock, flags);
            continue;
        }
        int runnable = thread_runnable_state(t->state);
        if (runnable)
            fair_detach_locked(cpu, t);
        t->sched_cls = (uint8_t)cls;
        t->qos = (uint8_t)qos;
        if (tagged)
            t->qos_tagged = 1;
        fair_group_ref_move_locked(cpu, t, old_cls, old_qos);
        if (runnable)
            fair_place_locked(cpu, t);
        spin_unlock_irq(&cpu->rq.lock, flags);
        break;
    }
    thread_priority_sync(t);
    return 0;
}

int sched_set_priority(struct thread *t, int priority)
{
    if (!t)
        return -1;
    if (priority <= 0)
        return fair_apply_class_qos(t, SCHED_CLASS_IDLE, t->qos, 0);
    int qos = priority >= 2 ? QOS_INTERACTIVE : QOS_DEFAULT;
    if (qos < t->qos_max)
        qos = t->qos_max; /* legacy callers are clamped like QoS asks */
    return fair_apply_class_qos(t, SCHED_CLASS_FAIR, qos, 1);
}

int sched_get_priority(struct thread *t)
{
    return t ? t->priority : 0;
}

int sched_set_qos(struct thread *t, int qos)
{
    if (!t || qos < 0 || qos >= QOS_NR)
        return -EINVAL;
    if (qos < t->qos_max)
        return -EPERM; /* above the permitted urgency ceiling (§7.3) */
    return fair_apply_class_qos(t, t->sched_cls, qos, 1);
}

int sched_get_qos(struct thread *t)
{
    return t ? t->qos : QOS_DEFAULT;
}

int sched_set_qos_max(struct thread *t, int qos_max)
{
    if (!t || qos_max < 0 || qos_max >= QOS_NR)
        return -EINVAL;
    t->qos_max = (uint8_t)qos_max;
    if (t->qos < qos_max)
        return fair_apply_class_qos(t, t->sched_cls, qos_max,
                                    t->qos_tagged);
    return 0;
}

/* Sum of Q/D density (ppm) of deadline reservations on one CPU. */
static uint64_t dl_density_on_cpu(uint32_t cpu_id, struct thread *excl)
{
    struct cpu *cpu = &g_cpus[cpu_id];
    uint64_t ppm = 0;
    unsigned long flags = spin_lock_irq(&cpu->rq.lock);
    struct thread *head = cpu->rq.head;
    if (head)
    {
        struct thread *x = head;
        do {
            if (x != excl && x->sched_cls == SCHED_CLASS_DEADLINE &&
                x->dl.period)
                ppm += sched_dl_density_ppm(x->dl.runtime, x->dl.deadline);
            x = x->next;
        } while (x != head);
    }
    spin_unlock_irq(&cpu->rq.lock, flags);
    return ppm;
}

int sched_set_deadline(struct thread *t, uint64_t runtime_ns,
                       uint64_t deadline_ns, uint64_t period_ns)
{
    if (!t)
        return -EINVAL;
    if (!sched_dl_params_valid(runtime_ns, deadline_ns, period_ns))
        return -EINVAL;
    if (sched_is_protected(t))
        return -EPERM;
    uint64_t new_ppm = sched_dl_density_ppm(runtime_ns, deadline_ns);
    uint64_t now = clock_mono_ns();
    struct cpu *me = cpu_current();
    int self_running = (t == sched_current());
    int chosen = -1;
    uint64_t best_headroom = 0;
    int best_load = 0;

    unsigned long flags = spin_lock_irq(&s_sched_lock);
    /* Per-application bandwidth limit (§7.3). */
    uint64_t app_ppm = 0;
    uint32_t n = cpu_count();
    for (uint32_t i = 0; i < n; i++)
    {
        struct cpu *cpu = &g_cpus[i];
        unsigned long lf = spin_lock_irq(&cpu->rq.lock);
        struct thread *head = cpu->rq.head;
        if (head)
        {
            struct thread *x = head;
            do {
                if (x != t && x->group_id == t->group_id &&
                    x->sched_cls == SCHED_CLASS_DEADLINE && x->dl.period)
                    app_ppm += sched_dl_density_ppm(x->dl.runtime,
                                                    x->dl.deadline);
                x = x->next;
            } while (x != head);
        }
        spin_unlock_irq(&cpu->rq.lock, lf);
    }
    if (app_ppm + new_ppm > SCHED_DL_APP_MAX_PPM)
    {
        spin_unlock_irq(&s_sched_lock, flags);
        return -EPERM;
    }
    /* Partitioned admission (§5.1, §5.3): affine CPU with the most
     * density headroom under the 0.80/capacity test. A thread setting
     * its own reservation while running is pinned to its current CPU
     * (it cannot migrate itself), so admission there is exact. */
    for (uint32_t i = 0; i < n; i++)
    {
        if (!cpu_is_online(i))
            continue;
        if (!((t->affinity >> i) & 1ULL))
            continue;
        if (self_running && me && i != me->id)
            continue;
        uint64_t cpu_ppm = dl_density_on_cpu(i, t);
        uint64_t limit = SCHED_DL_DENSITY_MAX_PPM *
                         cpu_capacity_of(&g_cpus[i]) / 1024;
        if (cpu_ppm + new_ppm > limit)
            continue;
        uint64_t headroom = limit - (cpu_ppm + new_ppm);
        int load = rq_runnable_count(&g_cpus[i]);
        if (chosen < 0 || headroom > best_headroom ||
            (headroom == best_headroom && load < best_load))
        {
            chosen = (int)i;
            best_headroom = headroom;
            best_load = load;
        }
    }
    if (chosen < 0)
    {
        spin_unlock_irq(&s_sched_lock, flags);
        return -ENOSPC;
    }
    {
        int old_cls = t->sched_cls;
        int old_qos = t->qos;
        struct cpu *tcpu = (t->cpu_id >= 0 &&
                            (uint32_t)t->cpu_id < cpu_count())
                               ? &g_cpus[t->cpu_id]
                               : 0;
        unsigned long rflags = 0;
        int runnable = 0;
        int locked_cpu = -1;
        if (tcpu)
        {
            locked_cpu = t->cpu_id;
            rflags = spin_lock_irq(&tcpu->rq.lock);
            if (t->cpu_id != locked_cpu)
            {
                /* Migrated while we waited: skip the in-place move; the
                 * initial placement below handles the class change. */
                spin_unlock_irq(&tcpu->rq.lock, rflags);
                tcpu = 0;
            }
            else
            {
                runnable = thread_runnable_state(t->state);
                if (runnable)
                    fair_detach_locked(tcpu, t);
            }
        }
        t->sched_cls = SCHED_CLASS_DEADLINE;
        t->dl.runtime = runtime_ns;
        t->dl.deadline = deadline_ns;
        t->dl.period = period_ns;
        t->dl.budget = runtime_ns;
        t->dl.period_start = now;
        t->dl.abs_deadline = now + deadline_ns;
        if (tcpu)
        {
            fair_group_ref_move_locked(tcpu, t, old_cls, old_qos);
            if (runnable)
                fair_place_locked(tcpu, t);
            spin_unlock_irq(&tcpu->rq.lock, rflags);
        }
    }
    thread_priority_sync(t);
    spin_unlock_irq(&s_sched_lock, flags);

    /* Initial partition placement (the only deadline migration; a
     * RUNNING thread elsewhere keeps its CPU until it next blocks,
     * at which point wakeup placement still refuses to move it, so
     * kernel-internal callers should set reservations on queued
     * threads). */
    if (!self_running && t->cpu_id >= 0 &&
        t->cpu_id != chosen)
        sched_migrate_to_internal(t, (uint32_t)chosen, 1);
    return 0;
}

int sched_clear_deadline(struct thread *t)
{
    if (!t)
        return -EINVAL;
    int rc = fair_apply_class_qos(t, SCHED_CLASS_FAIR, t->qos,
                                  t->qos_tagged);
    t->dl.runtime = 0;
    t->dl.deadline = 0;
    t->dl.period = 0;
    t->dl.budget = 0;
    t->dl.abs_deadline = 0;
    t->dl.period_start = 0;
    thread_priority_sync(t);
    return rc;
}

int sched_set_foreground(int pid)
{
    s_foreground_group = pid;
    return 0;
}

int sched_get_foreground(void)
{
    return s_foreground_group;
}

/* Is cand's context more urgent than the current donor's? Class rank
 * first, then QoS, then virtual deadline (§8 lending). */
static int donate_better(struct thread *cand, struct thread *cur_donor)
{
    struct cpu *cpu = cpu_current();
    uint32_t cid = cpu ? cpu->id : 0;
    struct thread *ce = fair_eff_thread(cand, cid);
    struct thread *ue = fair_eff_thread(cur_donor, cid);
    if (!ue)
        return 1;
    if (ce->sched_cls != ue->sched_cls)
        return ce->sched_cls < ue->sched_cls;
    if (ce->sched_cls == SCHED_CLASS_FAIR && ce->qos != ue->qos)
        return ce->qos < ue->qos;
    return ce->fair.vdeadline < ue->fair.vdeadline;
}

void sched_donate_block(struct thread *waiter, struct thread *owner)
{
    if (!waiter || !owner || waiter == owner)
        return;
    if ((uintptr_t)waiter == 1 || (uintptr_t)owner == 1)
        return; /* pre-scheduler boot sentinel */
    /* An owner already running on another CPU cannot be helped by us and
     * must not be charged from here (its fair entity belongs to that
     * CPU's trees): the donor just waits (§8). */
    if (owner->state == THREAD_RUNNING && owner->cpu_id != waiter->cpu_id)
        return;
    /* Bounded transitive walk with cycle (deadlock) detection (§8). */
    struct thread *x = owner;
    int depth = 0;
    while (x && depth < 32)
    {
        if (x == waiter)
        {
            printk("SCHED: donation deadlock cycle pid %d -> pid %d\n",
                   waiter->pid, owner->pid);
            return;
        }
        x = x->donate_to;
        depth++;
    }
    waiter->donate_to = owner;
    if (!owner->donate_from || owner->donate_from->state != THREAD_BLOCKED ||
        donate_better(waiter, owner->donate_from))
        owner->donate_from = waiter;
    /* Owner queued on another CPU moves to the donor's CPU (§8); an
     * owner already running elsewhere is left alone (donor waits). A
     * deadline-partitioned owner never moves (§5.3). */
    if (owner->state == THREAD_READY &&
        owner->sched_cls != SCHED_CLASS_DEADLINE &&
        waiter->cpu_id >= 0 && owner->cpu_id >= 0 &&
        owner->cpu_id != waiter->cpu_id &&
        ((owner->affinity >> waiter->cpu_id) & 1ULL))
    {
        sched_migrate_to(owner, (uint32_t)waiter->cpu_id);
        sched_notify_cpu(&g_cpus[waiter->cpu_id]);
    }
    else if (owner->state == THREAD_READY && waiter->cpu_id >= 0 &&
             owner->cpu_id == waiter->cpu_id)
    {
        g_cpus[waiter->cpu_id].need_reschedule = 1;
    }

    /* Keep the donor on its runqueue while the owner can run (§8,
     * §11.2: blocked donors stay queued and are picked in their normal
     * turn; the pick resolves their context to the owner). The donor
     * stays BLOCKED, so it is never picked as itself; on wake or when
     * the chain ends, normal handling re-places or detaches it. */
    if (waiter->cpu_id >= 0 && (uint32_t)waiter->cpu_id < cpu_count())
    {
        struct cpu *wcpu = &g_cpus[waiter->cpu_id];
        unsigned long fl = spin_lock_irq(&wcpu->rq.lock);
        if (waiter->state == THREAD_BLOCKED && !waiter->fair.in_tree)
            fair_place_locked(wcpu, waiter);
        spin_unlock_irq(&wcpu->rq.lock, fl);
    }
}

void sched_donate_unlock(struct thread *owner, struct thread *new_owner,
                         struct thread *rest_head)
{
    if (!owner || (uintptr_t)owner == 1)
        return;
    if (owner->donate_from)
        owner->donate_from = 0;
    if (!new_owner || (uintptr_t)new_owner == 1)
        return;
    /* The new owner is no longer waiting on anyone: clear its outgoing
       donation so rq_pick_locked() never follows new_owner->donate_to
       to the old owner (which may exit and be freed, leaving a dangling
       pointer that page-faults in donation_resolve()). */
    new_owner->donate_to = 0;
    new_owner->donate_from = 0;
    /* Remaining waiters now donate to the next owner; pick the
     * strongest once so migration targets its CPU (§8). */
    struct thread *best = 0;
    for (struct thread *w = rest_head; w; w = w->wait_next)
    {
        w->donate_to = new_owner;
        if (!best || donate_better(w, best))
            best = w;
    }
    if (best)
        sched_donate_block(best, new_owner);
}

void sched_reschedule_check(void)
{
    struct cpu *cpu = cpu_current();
    if (!cpu || !cpu->need_reschedule)
        return;
    if (cpu_preempt_disabled())
        return;
    if (cpu->current && cpu->current != cpu->idle)
        sched_yield_irq();
    else if (cpu->current)
        sched_yield_irq(); /* idle yields into freshly woken work */
}

struct thread *sched_child_zombie(int parent_pid, int pid_filter)
{
    unsigned long flags = spin_lock_irq(&s_sched_lock);
    struct thread *z = s_zombie_head;
    struct thread *found = 0;
    struct thread *prev = 0;
    while (z)
    {
        struct thread *nxt = z->next;
        if (z->parent_pid == parent_pid &&
            (pid_filter <= 0 || z->pid == pid_filter))
        {
            /* Claim it: unlink now so reap_zombies/waitpid racers on
               other CPUs cannot free it under the caller's reads. The
               caller owns it and must call sched_free_zombie(). */
            if (prev)
                prev->next = nxt;
            else
                s_zombie_head = nxt;
            found = z;
            break;
        }
        prev = z;
        z = nxt;
    }
    spin_unlock_irq(&s_sched_lock, flags);
    return found;
}

int sched_has_child(int parent_pid)
{
    unsigned long flags = spin_lock_irq(&s_sched_lock);
    int has = 0;
    uint32_t n = cpu_count();
    for (uint32_t i = 0; i < n && !has; i++)
    {
        spin_lock(&g_cpus[i].rq.lock);
        struct thread *head = g_cpus[i].rq.head;
        if (head)
        {
            struct thread *t = head;
            do {
                if (t->parent_pid == parent_pid)
                {
                    has = 1;
                    break;
                }
                t = t->next;
            } while (t != head);
        }
        spin_unlock(&g_cpus[i].rq.lock);
    }
    if (!has)
    {
        struct thread *z = s_zombie_head;
        while (z)
        {
            if (z->parent_pid == parent_pid)
            {
                has = 1;
                break;
            }
            z = z->next;
        }
    }
    spin_unlock_irq(&s_sched_lock, flags);
    return has;
}

void sched_reap_zombie(struct thread *z)
{
    if (!z)
        return;
    unsigned long flags = spin_lock_irq(&s_sched_lock);
    int found = 0;
    if (s_zombie_head == z)
    {
        s_zombie_head = z->next;
        found = 1;
    }
    else if (s_zombie_head)
    {
        struct thread *p = s_zombie_head;
        while (p->next && p->next != z)
            p = p->next;
        if (p->next == z)
        {
            p->next = z->next;
            found = 1;
        }
    }
    spin_unlock_irq(&s_sched_lock, flags);
    /* Only the unlink winner frees: a second caller (e.g. check_init
       racing waitpid, or an already-orphan-reaped zombie) must not free
       again - the old code fell through and freed unconditionally when
       the list was empty, unmapping live slab pages. */
    if (found)
        thread_free_zombie(z);
}

/* Free a zombie already claimed (unlinked) by sched_child_zombie. */
void sched_free_zombie(struct thread *z)
{
    if (z)
        thread_free_zombie(z);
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

    unsigned long flags = spin_lock_irq(&s_sched_lock);
    ADD(&main_thread);

    uint32_t ncpu = cpu_count();
    for (uint32_t i = 0; i < ncpu; i++)
    {
        if (g_cpus[i].idle)
            ADD(g_cpus[i].idle);
        spin_lock(&g_cpus[i].rq.lock);
        struct thread *head = g_cpus[i].rq.head;
        if (head)
        {
            struct thread *t = head;
            do {
                if (t != &main_thread)
                    ADD(t);
                t = t->next;
            } while (t != head);
        }
        spin_unlock(&g_cpus[i].rq.lock);
    }

    struct thread *z = s_zombie_head;
    while (z)
    {
        if (z != &main_thread)
            ADD(z);
        z = z->next;
    }
    spin_unlock_irq(&s_sched_lock, flags);

    #undef ADD
    return n;
}

/* ---- per-CPU idle threads ---- */

static struct thread *make_idle_thread(struct cpu *cpu)
{
    struct thread *t = kmalloc(sizeof(struct thread));
    if (!t)
        return 0;
    memset(t, 0, sizeof(*t));
    t->refcount = 1;   /* initial lifetime ref */
    thread_init_fpu(t);

    uint64_t stack_frames = (THREAD_STACK_SIZE + PAGE_SIZE - 1) / PAGE_SIZE;
    uint8_t *stack = pmm_alloc_frames(stack_frames);
    if (!stack)
    {
        kfree(t);
        return 0;
    }

    uint64_t *rsp = (uint64_t *)(stack + THREAD_STACK_SIZE);
    *--rsp = 0; /* fake return/padding word */
    *--rsp = (uint64_t)thread_trampoline;
    *--rsp = 0;
    *--rsp = 0;
    *--rsp = 0;
    *--rsp = 0;
    *--rsp = 0;
    *--rsp = 0;

    t->rsp = (uint64_t)rsp;
    t->state = THREAD_READY;
    t->switch_if = 1;
    t->quantum = THREAD_QUANTUM;
    t->cpu_id = (int)cpu->id;
    t->affinity = 1ULL << cpu->id;
    t->func = idle_func;
    t->arg = 0;
    t->stack_base = stack;
    t->kstack_top = (uint64_t)stack + THREAD_STACK_SIZE;
    t->mmu = vmm_kernel_root();
    t->pid = sched_new_pid();
    /* Per-CPU idle thread: unlisted fallback, Idle class (§4). */
    thread_sched_defaults(t, SCHED_CLASS_IDLE, QOS_DEFAULT, QOS_UTILITY);
    t->parent_pid = 0;
    t->exit_status = 0;
    __builtin_strcpy(t->name, "idle");
    thread_init_vfs(t);
    thread_set_system(t);
    return t;
}

void sched_init(void)
{
    struct cpu *cpu0 = cpu_current();
    fair_state_init(&s_fair[cpu0->id]);
    klog("Sched: policy tscdeadline=%d hybrid=%d fg=%d\n",
         cpu_tsc_deadline_disabled() ? 0 : 1, cpu_hybrid_disabled() ? 0 : 1,
         cpu_schedfg_disabled() ? 0 : 1);

    struct thread *current = &main_thread;
    current->rsp = 0;
    current->kstack_top = (uint64_t)&bootstrap_stack_top;
    current->mmu = vmm_kernel_root();
    current->user_rsp = 0;
    current->ustack_base = 0;
    current->ustack_top = 0;
    current->refcount = 1;
    current->pid = sched_new_pid();
    current->parent_pid = 0;
    current->exit_status = 0;
    current->state = THREAD_RUNNING;
    current->switch_if = 1;
    thread_sched_defaults(current, SCHED_CLASS_FAIR, QOS_DEFAULT,
                          QOS_UTILITY);
    current->quantum = THREAD_QUANTUM;
    current->cpu_id = 0;
    current->affinity = 1ULL << 0; /* kmain stays on the BSP */
    current->func = 0;
    current->arg = 0;
    current->stack_base = 0;
    __builtin_strcpy(current->name, "main");
    thread_set_system(current);
    thread_init_fpu(current);

    cpu0->current = current;
    cpu0->kstack_top = current->kstack_top;
    current->last_tick = cpu0->ticks;
    /* Atomic against the already-running timer tick: an unlocked insert
       or place can be interleaved with a tick charge that erases and
       reinserts the same entities, double-linking the trees. */
    unsigned long rq_flags = spin_lock_irq(&cpu0->rq.lock);
    rq_insert_locked(cpu0, current);
    fair_place_locked(cpu0, current);
    spin_unlock_irq(&cpu0->rq.lock, rq_flags);

    cpu0->idle = make_idle_thread(cpu0);

    klog("Sched: initialized\n");
}

void sched_ap_start(struct cpu *cpu)
{
    fair_state_init(&s_fair[cpu->id]);
    struct thread *idle = make_idle_thread(cpu);
    if (!idle)
    {
        printk("SMP: cpu%u: no idle thread, parking\n", cpu->id);
        cpu_update_state(cpu, CPU_FAILED);
        for (;;)
            hal_cpu_halt();
    }
    cpu->idle = idle;
    cpu->current = idle;
    idle->state = THREAD_RUNNING;
    idle->last_tick = cpu->ticks;
    cpu_update_state(cpu, CPU_ONLINE);

    /* Switch from the AP-entry (boot stack) context into the idle
       thread. The boot context slot is parked forever: once the idle
       thread yields away, normal switching takes over. Lazy FPU: no
       owner yet, TS armed - idle's first FPU use (if any) #NM-restores
       its fresh area. */
    cpu->fpu_owner = 0;
    fpu_set_ts(1);
    context_switch(&cpu->boot_rsp, idle->rsp, idle->kstack_top,
                   idle->switch_if);

    for (;;)
        hal_cpu_halt();
}
