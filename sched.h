#ifndef AXIOME_SCHED_H
#define AXIOME_SCHED_H

#include <stdint.h>
#include "vfs.h"
#include "signal.h"
#include "security.h"
#include "tls.h"
#include "sched_policy.h"

/* Opaque address-space handle (defined by the arch MMU). */
struct mmu_root;
struct cpu;

#define THREAD_QUANTUM 10
/* 128 KiB: AXFS2 core write paths use several 4 KiB block buffers per
   frame (dir_leaf_insert ~16 KiB, split_leaf ~12 KiB nested inside),
   and syscalls run on the calling thread's kernel stack. */
#define THREAD_STACK_SIZE 131072
#define IPC_MAX 16

enum { THREAD_READY, THREAD_RUNNING, THREAD_BLOCKED, THREAD_ZOMBIE,
       THREAD_SWITCHING };

struct thread {
    uint64_t rsp;
    uint64_t kstack_top;
    struct mmu_root *mmu;
    uint64_t user_rsp;
    uint64_t ustack_base;   /* lowest mappable user stack page */
    uint64_t ustack_top;    /* one-past-highest user stack address */
    int pid;
    int parent_pid;
    volatile int refcount;      /* lifetime refs (find/foreach holders) */
    int exit_status;
    int state;
    int priority; /* legacy mirror of class/QoS (see sched_set_priority) */
    int quantum;  /* timer ticks left in the current slice/budget */
    /* IF state to use when this saved context is resumed. IRQ-preempted
       contexts stay disabled until their interrupt epilogue executes iretq. */
    int switch_if;
    /* SMP placement (see sched.c): runqueue this thread is linked into
       and affinity mask over logical CPU ids. */
    int cpu_id;
    uint64_t affinity;
    uint64_t last_tick;  /* cpu->ticks at last switch-in (charge floor) */
    /* Hybrid scheduler state (osdev_wiki/synthesis_scheduler.md):
       fair is the thread-level EEVDF entity (weight 1 within its group);
       dl is the deadline reservation when sched_cls is DEADLINE. */
    struct fair_ent fair;
    struct dl_ent dl;
    struct dl_node dl_node; /* node in its CPU's deadline tree */
    uint8_t sched_cls;   /* enum sched_class */
    uint8_t qos;         /* enum qos: bucket when FAIR */
    uint8_t qos_max;     /* highest permitted QoS urgency (§7.3) */
    uint8_t qos_tagged;  /* QoS was requested, not guessed (§7.1) */
    int group_id;        /* application group (§6.1); == pid here */
    struct thread *parent; /* spawning thread (set at spawn, used by
                            sched_exit to wake the parent waitpid); NULL
                            when the parent is gone or unknown. */
    int prev_cpu_id;     /* last CPU this thread ran on (§9.2) */
    uint64_t last_charge_ns; /* last vruntime/budget charge stamp */
    uint64_t switch_in_ns;   /* mono stamp at last switch-in */
    uint64_t last_ran_ns;    /* mono stamp at last switch-in (§9.3) */
    uint64_t run_burst_ns;   /* runtime since last block (§7.1) */
    uint64_t burst_avg_ns;   /* decaying run-before-sleep average */
    uint32_t util_permille;  /* decaying utilization of its core (§10) */
    uint64_t cpu_time_ns;    /* physical runtime charged so far */
    struct thread *donate_to;   /* owner this thread blocks on (§8) */
    struct thread *donate_from; /* strongest blocked donor lending context */
    struct thread *wait_next; /* sleeping-mutex waiter queue link */
    struct mutex *held_head;  /* kernel mutexes held (exit release) */
    struct xhci_mutex *xhci_held; /* xhci mutexes held (exit release) */
    /* Per-thread SHM/GEM tracking for detach + exit cleanup (opaque
       pointers owned by syscall.c; owner-thread-only access). */
    void *shm_list[8];
    int shm_n;
    void *gem_owned[16];
    int gem_owned_n;
    void *gem_mapped[16];
    int gem_mapped_n;
    struct thread *next;
    struct thread *prev;
    uint8_t *stack_base;
    void (*func)(void*);
    void *arg;
    char name[16];

    /* Per-process VFS state (Phase 10). */
    struct vfs_file fds[MAX_FD];
    char cwd[256];

    /* Per-thread saved FPU/SSE state (x87 + MXCSR + XMM, 512-byte
       FXSAVE area). Used across context switches. FXSAVE/FXRSTOR
       require a 16-byte aligned destination. */
    uint8_t fpu_area[512] __attribute__((aligned(16)));

    /* Per-thread TLS descriptors (set_thread_area support). */
    struct desc_struct tls_array[GDT_ENTRY_TLS_ENTRIES];

    /* FS base of the thread (base of the first TLS descriptor,
       if any was set). */
    uint64_t tls_base;

    /* Signals (Phase 11). */
    uint64_t sig_pending;
    uint64_t sig_mask;
    struct sigaction sig_actions[NSIG];

    /* IPC channels (Phase 11). Each entry references a kernel ipc_chan. */
    int ipc[IPC_MAX];

    /* Signal delivery: iret frame of the in-progress syscall (per-thread). */
    uint64_t *syscall_iret;

    /* Timed sleep: monotonic ns deadline set by sched_sleep_ns().
       Zero means no active sleep.  Checked in sched_tick(). */
    uint64_t sleep_deadline_ns;

    /* Blocked-state bookkeeping for the watchdog/hung-task detector:
       when the thread entered BLOCKED, a static reason string ("mutex",
       "tty-read", ...; NULL until first block), and the blocked_since
       value already warned about (0 = not warned this episode). */
    uint64_t blocked_since_ns;
    const char *blocked_on;
    uint64_t blocked_warned_since;
    void *blocked_lock; /* mutex_t* while queued on a mutex (lockdebug) */

    /* Heartbeat watchdog (sys_watchdog_register/ping): period and
       current deadline in monotonic ns; 0 period = not registered.
       wd_warned_deadline stamps the deadline already acted on. */
    uint64_t wd_period_ns;
    uint64_t wd_deadline_ns;
    uint64_t wd_warned_deadline;

    /* CPU/memory quotas (sys_setquota/sys_setmemlimit, self only).
     * CPU: quota_used_ns charged per tick in sched_tick against
     * quota_limit_ns per quota_period_ns window; exhaustion blocks
     * until the window ends (sleeper mechanism). 0 = unlimited.
     * Memory: mem_limit_frames caps resident user frames (mmap). */
    uint64_t quota_limit_ns;
    uint64_t quota_period_ns;
    uint64_t quota_used_ns;
    uint64_t quota_window_start_ns;
    uint64_t mem_limit_frames;
    uint64_t brk;               /* program break (sys_brk; per-process) */

    /* Per-process security context (user rank system). */
    uid_t uid;          /* real uid */
    uid_t euid;         /* effective uid */
    uid_t suid;         /* saved uid (for setuid) */
    gid_t gid;          /* real gid */
    gid_t egid;         /* effective gid */
    gid_t sgid;         /* saved gid */
    user_role_t role;   /* ROLE_GUEST .. ROLE_SYSTEM */
    uint64_t caps_eff;  /* effective capabilities */
    uint64_t caps_prm;  /* permitted capabilities */
    uint64_t caps_inh;  /* inheritable capabilities */
};

void sched_init(void);
void sched_mark_init(struct thread *t);
void kernel_respawn_init(void);
int sched_protected_kill(struct thread *victim, struct thread *killer);
/* Kernel-internal signal delivery (OOM killer): post the signal, wake a
 * blocked victim, and IPI-reschedule a victim running on another CPU so
 * delivery happens promptly at its next boundary. Returns 0 or -EPERM
 * for protected threads (never panics, unlike sched_protected_kill). */
int sched_kill_thread(struct thread *victim, int sig);
int sched_is_protected(struct thread *t);
struct thread *sched_spawn(void (*func)(void*), void *arg, const char *name);
struct thread *sched_spawn_user_in(struct mmu_root *mmu, void *rip, void *user_rsp,
                          uint64_t rflags, const char *name,
                          uint64_t rbx, uint64_t rbp, uint64_t r12,
                          uint64_t r13, uint64_t r14, uint64_t r15,
                          uint64_t ustack_base, uint64_t ustack_top,
                          int close_cloexec);
int sched_set_current_image(struct mmu_root *mmu, void *rip, void *user_rsp,
                            uint64_t rflags, const char *name);
void sched_yield(void);
/* sched_yield for interrupt context: no reap/respawn, no IRQ enable. */
void sched_yield_irq(void);
void sched_exit(int status);
void sched_suspend(void);
/* Prepare to block without a lost-wakeup window: mark current BLOCKED
   (under its rq lock), then sched_suspend_preblocked() switches away
   only if still BLOCKED - a wake that raced in between flips state to
   READY under the rq lock and the suspend becomes a no-op. Callers
   register their wait pointer first (tty/pipe/mutex paths), with lock
   order <their lock> -> rq consistent with the waker side. */
void sched_prepare_block(void);
void sched_cancel_block(struct thread *t);
void sched_suspend_preblocked(void);
void sched_suspend_preblocked_irq(void);
void sched_wake(struct thread *t);
void sched_sleep_ns(uint64_t ns);
void sched_tick(void);
struct thread *sched_current(void);
int sched_new_pid(void);

/* SMP scheduler entry points. sched_ap_start creates the AP's idle
   thread, marks it online, and switches to it (never returns).
   sched_reschedule_check yields if an IPI set need_reschedule.
   Affinity masks are over logical CPU ids; a mask with no online CPU
   falls back to all online CPUs. Changing affinity of a RUNNING thread
   takes effect at its next placement decision (documented in sched.c). */
void sched_ap_start(struct cpu *cpu);
void sched_reschedule_check(void);
int sched_set_affinity(struct thread *t, uint64_t mask);
uint64_t sched_get_affinity(struct thread *t);
/* Legacy fixed-priority compat (no caller in tree): <=0 selects the
 * Idle class, 1 Fair/Default, >=2 Fair/Interactive clamped to the
 * thread's permitted QoS. Prefer sched_set_qos(). */
int sched_set_priority(struct thread *t, int priority);
int sched_get_priority(struct thread *t);

/* Hybrid scheduler APIs (synthesis_scheduler.md §5-§8). Errors are
 * negative errnos; QoS requests above a thread's permitted maximum
 * (qos_max) fail with -EPERM (§7.3 limits on self-promotion). */
int sched_set_qos(struct thread *t, int qos);
int sched_get_qos(struct thread *t);
/* Privileged (session/service manager side): raise/lower the highest
 * QoS urgency a thread may request. The syscall layer checks caps. */
int sched_set_qos_max(struct thread *t, int qos_max);
/* Deadline reservation (§5): partitioned admission with the density
 * test sum(Q_i/D_i)/c <= 0.80 and a per-application limit. Runtime,
 * deadline and period are nanoseconds with Q <= D <= T. */
int sched_set_deadline(struct thread *t, uint64_t runtime_ns,
                       uint64_t deadline_ns, uint64_t period_ns);
int sched_clear_deadline(struct thread *t);
/* Foreground application (§7.2): the window server's focused group
 * gets doubled weight within its QoS bucket. pid <= 0 clears. */
int sched_set_foreground(int pid);
int sched_get_foreground(void);
/* §10 power state: on battery, light work packs onto fewer cores so
 * the rest can sleep. Defaults to AC; the platform (ACPI battery
 * driver, none yet) reports changes with sched_set_power_state(). */
void sched_set_power_state(int on_battery);
int sched_get_power_state(void);
/* Work donation (§8): a thread blocking on a kernel mutex donates its
 * scheduling context to the owner (transitive, charged to the donor).
 * Called by mutex_lock/mutex_unlock (and the xhci mutex) around the
 * wait queue; sched_donate_unlock retargets remaining waiters to the
 * next owner. */
void sched_donate_block(struct thread *waiter, struct thread *owner);
void sched_donate_unlock(struct thread *owner, struct thread *new_owner,
                         struct thread *rest_head);
int sched_runnable_on(uint32_t cpu_id);
/* Diagnostic counters (work-steal attempts/successes) for /proc/smp. */
void sched_steal_stats(uint64_t *attempts, uint64_t *moved);
/* QoS bucket virtual runtime on a CPU, for /proc/smp fairness
 * accounting: bucket runtime = delta_vr * bucket_weight / 1024. */
int sched_bucket_vruntime(uint32_t cpu_id, int qos, uint64_t *out);
/* Lazy FPU: ensure the current thread's FPU state is loaded in the
   hardware registers (used by the #NM handler and signal delivery),
   save live state to an area, restore live state from an area. */
void sched_fpu_ensure(void);
void sched_fpu_save_to(void *area);
void sched_fpu_restore_from(const void *area);

struct thread *sched_child_zombie(int parent_pid, int pid_filter);
int sched_has_child(int parent_pid);
void sched_reap_zombie(struct thread *z);
/* sched_child_zombie claims (unlinks) its result; free it with this. */
void sched_free_zombie(struct thread *z);
struct thread *sched_find_by_pid(int pid);
int sched_thread_registered(struct thread *t, int pid);
/* Lifetime refs: find_by_pid_held/foreach snapshots hold a ref; the
   struct (and its stack/mm) is freed only when the last ref drops
   after zombie teardown. Put may defer the free if called by the
   thread itself. */
void sched_thread_get(struct thread *t);
void sched_thread_put(struct thread *t);
struct thread *sched_find_by_pid_held(int pid);

/* Snapshot of thread fields for lock-free consumers (procfs): copied
   under s_sched_lock so readers never deref a thread that exits and
   is reaped (with its mmu root) concurrently. */
struct thread_snapshot {
    int pid;
    int parent_pid;
    int cpu_id;
    int state;
    int sched_class;
    int qos;
    int group_id;
    uint32_t util_permille;
    uint64_t cpu_time_ns;
    char name[16];
    char blocked_on[24];
    uint64_t blocked_since_ns;
    uint64_t quota_limit_ns;
    uint64_t quota_period_ns;
    uint64_t quota_used_ns;
    uint64_t mem_limit_frames;
    uint64_t rss_frames;
};
int sched_snapshot_thread(int pid, struct thread_snapshot *out);
void sched_foreach(void (*fn)(struct thread *, void *), void *arg);

struct proc_info {
    int pid;
    int parent_pid;
    int state;
    int uid;
    char name[16];
};
int sched_enum_procs(struct proc_info *buf, int max);

#endif
