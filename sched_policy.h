#ifndef AXIOME_SCHED_POLICY_H
#define AXIOME_SCHED_POLICY_H

/* ---------------------------------------------------------------- *
 * Hybrid CPU scheduler policy core (osdev_wiki/synthesis_scheduler.md).
 *
 * Pure, freestanding logic shared by kernel/sched.c (per-CPU runqueues)
 * and tests/sched_policy_test.c (host simulation). No kernel headers,
 * no locking, no allocation: callers maintain the runnable set under
 * their runqueue lock and call the fair_* helpers here.
 *
 * Classes (§4): strict order Deadline > Fair > Idle.
 * Fair (§6): EEVDF over QoS bucket -> application group -> thread.
 * Each level is a red-black tree ordered by vdeadline whose nodes
 * augment subtree minimum vruntime, weight sums and weighted vruntime
 * sums (§6.3, §11.1), so the eligible entity (vruntime <= V) with the
 * earliest vdeadline is found in O(log n) without rescanning (§11.2).
 * Deadline (§5): EDF over constant-bandwidth-server reservations with
 * density admission sum(Q_i/D_i)/c <= 0.80, tree ordered by absolute
 * deadline (§11.1 dl_queue).
 * ---------------------------------------------------------------- */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

enum sched_class {
    SCHED_CLASS_DEADLINE = 0,
    SCHED_CLASS_FAIR = 1,
    SCHED_CLASS_IDLE = 2,
    SCHED_CLASS_NR
};

enum qos {
    QOS_INTERACTIVE = 0,
    QOS_DEFAULT = 1,
    QOS_UTILITY = 2,
    QOS_BACKGROUND = 3,
    QOS_NR
};

/* Reference weight W0 (§6.3): vruntime advances by actual * W0 / w. */
#define SCHED_W0 1024ULL
/* Wakeup preemption requires this much runtime first (§6.4). */
#define SCHED_MIN_RUN_NS 500000ULL
/* Deadline density cap before capacity scaling (§5.1). */
#define SCHED_DL_DENSITY_MAX_PPM 800000ULL
/* Per-application deadline bandwidth limit (§7.3), starting tunable. */
#define SCHED_DL_APP_MAX_PPM 500000ULL
/* Reservation periods are validated into u64-mul-safe range (§5.2 cuts). */
#define SCHED_DL_MAX_PERIOD_NS 4000000000ULL
#define SCHED_NS_PER_MS 1000000ULL
/* Queue rebase threshold: virtual runtimes are kept below 2^48 by
 * subtracting the queue minimum from every entity (§11.1 wrap note),
 * which bounds subtree weighted sums well inside u64. */
#define FAIR_REBASE_THRESHOLD (1ULL << 48)
/* Per-CPU group entity pool. Storage bound only (the policy is the
 * tree); the reserved overflow slot absorbs pool exhaustion. */
#define FAIR_MAX_GROUPS 64
/* Pick-round exclusion bound (donation set-asides, §11.2). */
#define FAIR_MAX_EXCL 64

static inline uint32_t sched_qos_weight(int qos)
{
    static const uint32_t w[QOS_NR] = { 8, 4, 2, 1 };
    if (qos < 0 || qos >= QOS_NR)
        return w[QOS_DEFAULT];
    return w[qos];
}

static inline uint64_t sched_qos_slice_ns(int qos)
{
    static const uint64_t s[QOS_NR] = {
        1ULL * SCHED_NS_PER_MS,   /* Interactive */
        3ULL * SCHED_NS_PER_MS,   /* Default */
        6ULL * SCHED_NS_PER_MS,   /* Utility */
        12ULL * SCHED_NS_PER_MS   /* Background */
    };
    if (qos < 0 || qos >= QOS_NR)
        return s[QOS_DEFAULT];
    return s[qos];
}

/* Untagged-thread slice adaptation (§7.1): a decaying average of the
 * run-before-sleep burst shortens the slice (down to 1 ms) for threads
 * that habitually run in short bursts. Weight is never changed. */
static inline uint64_t sched_eff_slice_ns(int qos, uint64_t burst_avg_ns,
                                          int qos_tagged)
{
    uint64_t slice = sched_qos_slice_ns(qos);
    if (qos_tagged || burst_avg_ns == 0)
        return slice;
    if (burst_avg_ns < slice)
        slice = burst_avg_ns;
    if (slice < SCHED_NS_PER_MS)
        slice = SCHED_NS_PER_MS;
    return slice;
}

static inline uint64_t fair_slice_virtual(uint64_t slice_ns, uint32_t weight)
{
    if (weight == 0)
        weight = 1;
    return slice_ns * SCHED_W0 / weight;
}

static inline uint64_t fair_advance(uint64_t delta_ns, uint32_t weight)
{
    if (weight == 0)
        weight = 1;
    return delta_ns * SCHED_W0 / weight;
}

/* ---------------------------------------------------------------- *
 * Red-black tree ordered by key, augmented with subtree minimum val,
 * weight sum, weighted val sum and minimum slice (§11.1 fair_rq).
 * val/w/slice mirror the owning entity; sync them before rb_pull_up
 * after changing an entity in place.
 * ---------------------------------------------------------------- */

struct rb_node {
    struct rb_node *parent;
    struct rb_node *left;
    struct rb_node *right;
    int red;
    uint64_t key;       /* ordering key (vdeadline / abs_deadline) */
    uint64_t val;       /* vruntime (or abs_deadline for dl nodes) */
    uint32_t w;         /* entity weight */
    uint32_t slice;     /* entity slice (UINT32_MAX = none) */
    uint64_t min_val;   /* subtree minimum val */
    uint64_t wsum;      /* subtree weight sum */
    uint64_t vsum;      /* subtree sum(val * w) */
    uint32_t min_slice; /* subtree minimum slice */
};

struct rb_root {
    struct rb_node *root;
};

static inline void rb_pull(struct rb_node *n)
{
    if (!n)
        return;
    uint64_t mn = n->val;
    uint64_t ws = n->w;
    uint64_t vs = n->val * (uint64_t)n->w;
    uint32_t ms = n->slice;
    if (n->left)
    {
        if (n->left->min_val < mn)
            mn = n->left->min_val;
        ws += n->left->wsum;
        vs += n->left->vsum;
        if (n->left->min_slice < ms)
            ms = n->left->min_slice;
    }
    if (n->right)
    {
        if (n->right->min_val < mn)
            mn = n->right->min_val;
        ws += n->right->wsum;
        vs += n->right->vsum;
        if (n->right->min_slice < ms)
            ms = n->right->min_slice;
    }
    n->min_val = mn;
    n->wsum = ws;
    n->vsum = vs;
    n->min_slice = ms;
}

static inline void rb_pull_up(struct rb_node *n)
{
    while (n)
    {
        rb_pull(n);
        n = n->parent;
    }
}

static inline uint64_t rb_avg(struct rb_root *r)
{
    if (!r->root || r->root->wsum == 0)
        return 0;
    return r->root->vsum / r->root->wsum;
}

static inline void rb_rotate_left(struct rb_root *r, struct rb_node *x)
{
    struct rb_node *y = x->right;
    x->right = y->left;
    if (y->left)
        y->left->parent = x;
    y->parent = x->parent;
    if (!x->parent)
        r->root = y;
    else if (x == x->parent->left)
        x->parent->left = y;
    else
        x->parent->right = y;
    y->left = x;
    x->parent = y;
    rb_pull(x);
    rb_pull(y);
}

static inline void rb_rotate_right(struct rb_root *r, struct rb_node *x)
{
    struct rb_node *y = x->left;
    x->left = y->right;
    if (y->right)
        y->right->parent = x;
    y->parent = x->parent;
    if (!x->parent)
        r->root = y;
    else if (x == x->parent->left)
        x->parent->left = y;
    else
        x->parent->right = y;
    y->right = x;
    x->parent = y;
    rb_pull(x);
    rb_pull(y);
}

static inline void rb_insert(struct rb_root *r, struct rb_node *n)
{
    n->left = 0;
    n->right = 0;
    n->red = 1;
    rb_pull(n);
    struct rb_node *parent = 0;
    struct rb_node *cur = r->root;
    while (cur)
    {
        parent = cur;
        if (n->key < cur->key)
            cur = cur->left;
        else
            cur = cur->right;
    }
    n->parent = parent;
    if (!parent)
    {
        r->root = n;
        n->red = 0;
        return;
    }
    if (n->key < parent->key)
        parent->left = n;
    else
        parent->right = n;
    struct rb_node *x = n;
    while (x->parent && x->parent->red)
    {
        struct rb_node *p = x->parent;
        struct rb_node *g = p->parent;
        if (p == g->left)
        {
            struct rb_node *u = g->right;
            if (u && u->red)
            {
                p->red = 0;
                u->red = 0;
                g->red = 1;
                x = g;
            }
            else
            {
                if (x == p->right)
                {
                    x = p;
                    rb_rotate_left(r, x);
                    p = x->parent;
                    g = p->parent;
                }
                p->red = 0;
                g->red = 1;
                rb_rotate_right(r, g);
            }
        }
        else
        {
            struct rb_node *u = g->left;
            if (u && u->red)
            {
                p->red = 0;
                u->red = 0;
                g->red = 1;
                x = g;
            }
            else
            {
                if (x == p->left)
                {
                    x = p;
                    rb_rotate_right(r, x);
                    p = x->parent;
                    g = p->parent;
                }
                p->red = 0;
                g->red = 1;
                rb_rotate_left(r, g);
            }
        }
    }
    r->root->red = 0;
    rb_pull_up(n);
}

static void rb_transplant(struct rb_root *r, struct rb_node *u,
                          struct rb_node *v)
{
    if (!u->parent)
        r->root = v;
    else if (u == u->parent->left)
        u->parent->left = v;
    else
        u->parent->right = v;
    if (v)
        v->parent = u->parent;
}

static void rb_erase(struct rb_root *r, struct rb_node *z)
{
    struct rb_node *y = z;
    struct rb_node *x;
    struct rb_node *xparent;
    int y_red = y->red;

    if (!z->left)
    {
        x = z->right;
        xparent = z->parent;
        rb_transplant(r, z, z->right);
        if (x)
            x->parent = xparent;
    }
    else if (!z->right)
    {
        x = z->left;
        xparent = z->parent;
        rb_transplant(r, z, z->left);
        if (x)
            x->parent = xparent;
    }
    else
    {
        y = z->right;
        while (y->left)
            y = y->left;
        y_red = y->red;
        x = y->right;
        if (y->parent == z)
        {
            xparent = y;
            if (x)
                x->parent = y;
        }
        else
        {
            xparent = y->parent;
            rb_transplant(r, y, y->right);
            if (x)
                x->parent = xparent;
            y->right = z->right;
            y->right->parent = y;
        }
        rb_transplant(r, z, y);
        y->left = z->left;
        y->left->parent = y;
        y->red = z->red;
    }

    if (!y_red)
    {
        /* CLRS fixup; x may be NULL (the removed black node had no child),
         * in which case xparent is the node the fixup starts from. */
        while (x != r->root && (!x || !x->red))
        {
            if (xparent && x == xparent->left)
            {
                struct rb_node *w = xparent->right;
                if (!w)
                    break;
                if (w->red)
                {
                    w->red = 0;
                    xparent->red = 1;
                    rb_rotate_left(r, xparent);
                    w = xparent->right;
                }
                if ((!w->left || !w->left->red) &&
                    (!w->right || !w->right->red))
                {
                    w->red = 1;
                    x = xparent;
                    xparent = x->parent;
                }
                else
                {
                    if (!w->right || !w->right->red)
                    {
                        if (w->left)
                            w->left->red = 0;
                        w->red = 1;
                        rb_rotate_right(r, w);
                        w = xparent->right;
                    }
                    w->red = xparent->red;
                    xparent->red = 0;
                    if (w->right)
                        w->right->red = 0;
                    rb_rotate_left(r, xparent);
                    rb_pull_up(w);
                    x = r->root;
                    xparent = 0;
                }
            }
            else if (xparent)
            {
                struct rb_node *w = xparent->left;
                if (!w)
                    break;
                if (w->red)
                {
                    w->red = 0;
                    xparent->red = 1;
                    rb_rotate_right(r, xparent);
                    w = xparent->left;
                }
                if ((!w->right || !w->right->red) &&
                    (!w->left || !w->left->red))
                {
                    w->red = 1;
                    x = xparent;
                    xparent = x->parent;
                }
                else
                {
                    if (!w->left || !w->left->red)
                    {
                        if (w->right)
                            w->right->red = 0;
                        w->red = 1;
                        rb_rotate_left(r, w);
                        w = xparent->left;
                    }
                    w->red = xparent->red;
                    xparent->red = 0;
                    if (w->left)
                        w->left->red = 0;
                    rb_rotate_right(r, xparent);
                    rb_pull_up(w);
                    x = r->root;
                    xparent = 0;
                }
            }
            else
            {
                break;
            }
            /* Keep the augmentation exact along the fixup path: pull the
             * deepest still-linked node of this step before moving up. */
            if (x)
                rb_pull_up(x);
            else if (xparent)
                rb_pull_up(xparent);
        }
        if (x)
            x->red = 0;
    }
    /* Augmentation: rotations pulled the nodes they touched; refresh the
     * path above the deepest node still in the tree. */
    if (x)
        rb_pull_up(x);
    else if (xparent)
        rb_pull_up(xparent);
    z->parent = 0;
    z->left = 0;
    z->right = 0;
    z->red = 0;
    rb_pull(z);
}

static inline int rb_node_excluded(struct rb_node *n,
                                   struct rb_node **excl, int nexcl)
{
    for (int i = 0; i < nexcl; i++)
    {
        if (excl && excl[i] == n)
            return 1;
    }
    return 0;
}

/* Leftmost (smallest key) node with val <= limit that is not excluded,
 * or NULL. Subtrees whose minimum val exceeds the limit are pruned. */
#define RB_PICK_MAX_DEPTH 128

static struct rb_node *rb_pick_rec(struct rb_node *n, uint64_t limit,
                                   struct rb_node **excl, int nexcl,
                                   int depth)
{
    if (!n || n->min_val > limit)
        return 0;
    if (depth > RB_PICK_MAX_DEPTH)
    {
        /* A real RB tree is O(log n) deep: this is a cycle (double
         * insert or cross-queue erase), which would otherwise hang the
         * CPU in an unbounded recursive walk. Fail the pick instead. */
#ifdef SCHED_POLICY_CYCLE_REPORT
        extern void sched_policy_cycle_report(struct rb_node *n);
        sched_policy_cycle_report(n);
#endif
        return 0;
    }
    struct rb_node *hit = rb_pick_rec(n->left, limit, excl, nexcl, depth + 1);
    if (hit)
        return hit;
    if (n->val <= limit && !rb_node_excluded(n, excl, nexcl))
        return n;
    return rb_pick_rec(n->right, limit, excl, nexcl, depth + 1);
}

static inline struct rb_node *rb_pick(struct rb_root *r, uint64_t limit,
                                      struct rb_node **excl, int nexcl)
{
    if (!r->root)
        return 0;
    return rb_pick_rec(r->root, limit, excl, nexcl, 0);
}

/* ---------------------------------------------------------------- *
 * EEVDF entities (§6.3, §11.1). Embedded in threads (thread level),
 * group entities and bucket entities.
 * ---------------------------------------------------------------- */

struct fair_ent {
    uint64_t vruntime;
    uint64_t vdeadline;
    int64_t vlag;            /* V - vruntime, saved while off-queue */
    uint32_t weight;
    uint32_t slice_ns;
    uint64_t slice_used_ns;  /* runtime charged against current request */
    int ent_id;              /* unique id within its tree level */
    int in_tree;
    void *aux;               /* owner (thread / group ent / bucket) */
    void *parent_ent;        /* entity whose tree holds us (set on insert) */
    struct rb_node node;
};

#define FAIR_ENT_OF(n) \
    ((struct fair_ent *)((char *)(n) - offsetof(struct fair_ent, node)))

static inline void fair_ent_init(struct fair_ent *e, uint32_t weight,
                                 uint64_t slice_ns)
{
    e->vruntime = 0;
    e->vdeadline = 0;
    e->vlag = 0;
    e->weight = weight ? weight : 1;
    e->slice_ns = slice_ns > 0xffffffffULL ? 0xffffffffu : (uint32_t)slice_ns;
    e->slice_used_ns = 0;
    e->in_tree = 0;
    e->parent_ent = 0;
    e->node.parent = 0;
    e->node.left = 0;
    e->node.right = 0;
    e->node.red = 0;
    rb_pull(&e->node);
}

/* Mirror entity fields into the tree node augmentation. */
static inline void fair_ent_sync(struct fair_ent *e)
{
    e->node.key = e->vdeadline;
    e->node.val = e->vruntime;
    e->node.w = e->weight ? e->weight : 1;
    e->node.slice = e->slice_ns ? e->slice_ns : 0xffffffffu;
}

/* A request begins (§6.3): vdeadline = vruntime + slice * W0 / w. */
static inline void fair_ent_request_begin(struct fair_ent *e)
{
    e->vdeadline = e->vruntime + fair_slice_virtual(e->slice_ns, e->weight);
    e->slice_used_ns = 0;
}

/* Charge real runtime to an entity's fields; when the request slice
 * is used up the virtual deadline moves (§6.3). Returns 1 when the
 * deadline moved (tree key changed: caller must reposition). */
static inline int fair_ent_charge(struct fair_ent *e, uint64_t delta_ns)
{
    if (e->weight == 0)
        e->weight = 1;
    e->vruntime += fair_advance(delta_ns, e->weight);
    e->slice_used_ns += delta_ns;
    if (e->slice_ns && e->slice_used_ns >= e->slice_ns)
    {
        fair_ent_request_begin(e);
        return 1;
    }
    return 0;
}

/* Charge an in-tree entity: update fields, then either reposition on
 * slice renewal or refresh subtree augmentation on its parent chain. */
static inline void fair_ent_charge_tree(struct rb_root *r, struct fair_ent *e,
                                        uint64_t delta_ns)
{
    int renewed = fair_ent_charge(e, delta_ns);
    fair_ent_sync(e);
    if (!e->in_tree)
        return;
    if (renewed)
    {
        rb_erase(r, &e->node);
        e->in_tree = 0;
        fair_ent_sync(e);
        e->in_tree = 1;
        rb_insert(r, &e->node);
    }
    else
    {
        rb_pull_up(&e->node);
    }
}

static inline void fair_ent_insert(struct rb_root *r, struct fair_ent *e)
{
    if (e->in_tree)
        return;
    fair_ent_sync(e);
    e->in_tree = 1;
    rb_insert(r, &e->node);
}

static inline void fair_ent_erase(struct rb_root *r, struct fair_ent *e)
{
    if (!e->in_tree)
        return;
    rb_erase(r, &e->node);
    e->in_tree = 0;
}

/* Refresh augmentation after changing weight/slice/vruntime in place
 * (key must not change; use erase+insert for key changes). */
static inline void fair_ent_touch(struct fair_ent *e)
{
    fair_ent_sync(e);
    if (e->in_tree)
        rb_pull_up(&e->node);
}

/* Voluntary-yield penalty: a thread that yields often would otherwise
 * keep the lowest vruntime and be re-picked at once (the old strict
 * rotation sent it to the back). Align it to the queue average V and
 * renew its request, so yield loops get their fair share, not more. */
static inline void fair_ent_yield_penalty(struct rb_root *r,
                                          struct fair_ent *e)
{
    if (!e->in_tree)
        return;
    uint64_t v = rb_avg(r);
    if (e->vruntime >= v)
        return;
    rb_erase(r, &e->node);
    e->vruntime = v;
    fair_ent_request_begin(e);
    fair_ent_sync(e);
    rb_insert(r, &e->node);
}

/* Signed lag difference without casting huge vruntimes to int64. */
static inline int64_t fair_lag_diff(uint64_t v_avg, uint64_t vruntime)
{
    if (v_avg >= vruntime)
        return (int64_t)(v_avg - vruntime);
    return -(int64_t)(vruntime - v_avg);
}

/* Sleep/wakeup placement (§6.4): scale stored lag by (W + w) / W where
 * W is total weight before insertion, clamp credit to about one
 * slice (debt is preserved), and place relative to the level average. */
static inline uint64_t fair_lag_place(uint64_t v_avg, int64_t vlag,
                                      uint64_t weight_before, uint32_t w,
                                      uint64_t slice_ns, uint32_t ent_weight)
{
    uint64_t mag = vlag < 0 ? (uint64_t)(-(vlag + 1)) + 1 : (uint64_t)vlag;
    if (weight_before > 0 && w > 0)
        mag = mag * (weight_before + w) / weight_before;
    int64_t lag = vlag < 0 ? -(int64_t)mag : (int64_t)mag;
    uint64_t credit_max = fair_slice_virtual(slice_ns, ent_weight);
    if (lag > 0 && (uint64_t)lag > credit_max)
        lag = (int64_t)credit_max;
    if (lag >= 0)
    {
        uint64_t l = (uint64_t)lag;
        return v_avg >= l ? v_avg - l : 0;
    }
    return v_avg + (uint64_t)(-lag);
}

/* Average excluding one entity's contribution from tree sums. */
static inline uint64_t fair_avg_excl(struct rb_root *r, struct rb_node *n)
{
    if (!r->root)
        return 0;
    uint64_t ws = r->root->wsum;
    uint64_t vs = r->root->vsum;
    if (n)
    {
        ws -= n->w;
        vs -= n->val * (uint64_t)n->w;
    }
    return ws ? vs / ws : 0;
}

static inline uint64_t fair_weight_before(struct rb_root *r, struct rb_node *n)
{
    if (!r->root)
        return 0;
    uint64_t ws = r->root->wsum;
    if (n)
        ws -= n->w;
    return ws;
}

struct fair_group_ent {
    int group_id;
    int qos;
    int used;
    int n_threads;   /* threads of this group assigned to the CPU */
    int n_runnable;  /* threads currently in the fair trees */
    struct fair_ent ent; /* node in its bucket's group tree */
    struct rb_root threads; /* thread tree ordered by vdeadline */
};

struct fair_bucket {
    struct fair_ent ent;     /* node in the root bucket tree */
    struct rb_root groups;   /* group tree ordered by vdeadline */
    uint32_t n_runnable;     /* runnable threads in this bucket */
};

struct fair_cpu_state {
    struct rb_root root;                 /* bucket tree */
    struct fair_bucket buckets[QOS_NR];
    struct rb_root dl_tree;              /* deadline tree by abs_deadline */
    struct fair_group_ent groups[FAIR_MAX_GROUPS];
    uint64_t min_vruntime;
    void *pick_donor;                    /* donation context (kernel) */
};

static inline void fair_state_init(struct fair_cpu_state *st)
{
    st->root.root = 0;
    st->dl_tree.root = 0;
    st->min_vruntime = 0;
    st->pick_donor = 0;
    for (int q = 0; q < QOS_NR; q++)
    {
        fair_ent_init(&st->buckets[q].ent, sched_qos_weight(q), 0);
        st->buckets[q].ent.ent_id = q;
        st->buckets[q].ent.aux = &st->buckets[q];
        st->buckets[q].groups.root = 0;
        st->buckets[q].n_runnable = 0;
    }
    for (int i = 0; i < FAIR_MAX_GROUPS; i++)
    {
        st->groups[i].used = 0;
        st->groups[i].group_id = 0;
        st->groups[i].qos = 0;
        st->groups[i].n_threads = 0;
        st->groups[i].n_runnable = 0;
        st->groups[i].threads.root = 0;
        fair_ent_init(&st->groups[i].ent, 1, 0);
    }
}

/* Find (optionally create) the per-CPU entity for an application group
 * in a QoS bucket. Returns the slot (FAIR_MAX_GROUPS-1 is the shared
 * overflow slot), or -1 when create is false and no entity exists. */
static inline struct fair_group_ent *fair_group_ent_get(
    struct fair_cpu_state *st, int group_id, int qos, int create)
{
    int overflow = FAIR_MAX_GROUPS - 1;
    for (int i = 0; i < overflow; i++)
    {
        struct fair_group_ent *g = &st->groups[i];
        if (g->used && g->group_id == group_id && g->qos == qos)
            return g;
    }
    if (!create)
        return 0;
    for (int i = 0; i < overflow; i++)
    {
        struct fair_group_ent *g = &st->groups[i];
        if (!g->used)
        {
            g->used = 1;
            g->group_id = group_id;
            g->qos = qos;
            g->n_threads = 0;
            g->n_runnable = 0;
            fair_ent_init(&g->ent, 1, 0);
            g->ent.ent_id = group_id;
            g->ent.aux = g;
            g->threads.root = 0;
            return g;
        }
    }
    struct fair_group_ent *g = &st->groups[overflow];
    if (!g->used)
    {
        g->used = 1;
        fair_ent_init(&g->ent, 1, 0);
        g->ent.aux = g;
    }
    g->group_id = group_id;
    g->qos = qos;
    g->ent.ent_id = group_id;
    return g;
}

/* Insert/remove a thread entity across all three fair levels.
 * Caller has set vruntime/vdeadline (request begun) and holds the
 * runqueue lock. Group/bucket entities enter their parent trees on
 * their first runnable member and leave on their last. */
static inline void fair_insert_thread_ent(struct fair_cpu_state *st,
                                          struct fair_ent *e,
                                          struct fair_group_ent *g,
                                          struct fair_bucket *b)
{
    if (g->n_runnable == 0)
    {
        g->ent.parent_ent = b;
        fair_ent_insert(&b->groups, &g->ent);
    }
    g->n_runnable++;
    e->parent_ent = g;
    fair_ent_insert(&g->threads, e);
    if (b->n_runnable == 0)
    {
        b->ent.parent_ent = st;
        fair_ent_insert(&st->root, &b->ent);
    }
    b->n_runnable++;
}

/* Remove using the entity's recorded parent (set at insert), never a
 * lookup by current QoS: a class/QoS change racing a removal can no
 * longer erase from the wrong tree. */
static inline void fair_remove_thread_ent(struct fair_cpu_state *st,
                                          struct fair_ent *e,
                                          struct fair_group_ent *g,
                                          struct fair_bucket *b)
{
    (void)st;
    if (!e->in_tree)
        return;
    if (!g)
        g = (struct fair_group_ent *)e->parent_ent;
    if (!g)
        return;
    if (!b)
        b = (struct fair_bucket *)g->ent.parent_ent;
    fair_ent_erase(&g->threads, e);
    e->parent_ent = 0;
    g->n_runnable--;
    if (g->n_runnable == 0)
    {
        fair_ent_erase(&b->groups, &g->ent);
        g->ent.parent_ent = 0;
    }
    b->n_runnable--;
    if (b->n_runnable == 0)
    {
        fair_ent_erase(&st->root, &b->ent);
        b->ent.parent_ent = 0;
    }
}

/* Release a group entity once no thread of the group is assigned to
 * this CPU and it holds no runnable members. */
static inline void fair_group_ent_release(struct fair_cpu_state *st,
                                          struct fair_group_ent *g)
{
    if (!g || g->n_threads > 0 || g->n_runnable > 0 || g->ent.in_tree)
        return;
    (void)st;
    g->used = 0;
    g->group_id = 0;
    g->qos = 0;
    fair_ent_init(&g->ent, 1, 0);
}

/* Hierarchical pick (§6.5, §11.2): eligible entity (vruntime <= the
 * level average V) with the earliest vdeadline at each level.
 * excl lists thread-level nodes already set aside this pick round
 * (donation, §11.2). Returns the thread entity or NULL. */
static inline struct fair_ent *fair_pick_hierarchy(
    struct fair_cpu_state *st, struct rb_node **excl, int nexcl)
{
    struct rb_node *bexcl[FAIR_MAX_EXCL];
    struct rb_node *gexcl[FAIR_MAX_EXCL];
    int nb = 0, ng = 0;
    if (!st->root.root)
        return 0;
    uint64_t v_root = rb_avg(&st->root);
    for (;;)
    {
        struct rb_node *bn = rb_pick(&st->root, v_root, bexcl, nb);
        if (!bn)
            return 0;
        struct fair_ent *bent = FAIR_ENT_OF(bn);
        struct fair_bucket *bucket = (struct fair_bucket *)bent->aux;
        uint64_t v_bucket = rb_avg(&bucket->groups);
        int gave_up = 0;
        for (;;)
        {
            struct rb_node *gn = rb_pick(&bucket->groups, v_bucket, gexcl, ng);
            if (!gn)
            {
                gave_up = 1;
                break;
            }
            struct fair_ent *gent = FAIR_ENT_OF(gn);
            struct fair_group_ent *group = (struct fair_group_ent *)gent->aux;
            uint64_t v_group = rb_avg(&group->threads);
            struct rb_node *tn = rb_pick(&group->threads, v_group, excl, nexcl);
            if (tn)
            {
                /* Slice inheritance along the picked path (§6.5):
                 * group slice = min runnable-child slice, bucket
                 * slice likewise (tree augmentation minima). */
                if (group->threads.root)
                {
                    gent->slice_ns = group->threads.root->min_slice;
                    fair_ent_touch(gent);
                }
                if (bucket->groups.root)
                {
                    bent->slice_ns = bucket->groups.root->min_slice;
                    fair_ent_touch(bent);
                }
                return FAIR_ENT_OF(tn);
            }
            if (ng >= FAIR_MAX_EXCL)
                return 0;
            gexcl[ng++] = gn;
        }
        if (gave_up)
        {
            if (nb >= FAIR_MAX_EXCL)
                return 0;
            bexcl[nb++] = bn;
        }
    }
}

/* ---------------------------------------------------------------- *
 * Deadline reservations (§5): constant bandwidth server + admission.
 * ---------------------------------------------------------------- */

struct dl_ent {
    uint64_t runtime;
    uint64_t deadline;
    uint64_t period;
    uint64_t budget;
    uint64_t abs_deadline;
    uint64_t period_start;
};

/* Deadline tree node (ordered by abs_deadline, §11.1 dl_queue). */
struct dl_node {
    struct rb_node node;
    uint64_t abs_deadline;
    int in_tree;
    void *aux; /* owner thread */
};

static inline void dl_node_sync(struct dl_node *d)
{
    d->node.key = d->abs_deadline;
    d->node.val = d->abs_deadline;
    d->node.w = 1;
    d->node.slice = 0xffffffffu;
}

static inline void dl_node_insert(struct rb_root *r, struct dl_node *d)
{
    if (d->in_tree)
        return;
    dl_node_sync(d);
    d->in_tree = 1;
    rb_insert(r, &d->node);
}

static inline void dl_node_erase(struct rb_root *r, struct dl_node *d)
{
    if (!d->in_tree)
        return;
    rb_erase(r, &d->node);
    d->in_tree = 0;
}

/* Reposition after abs_deadline changed (period refresh/wakeup). */
static inline void dl_node_reposition(struct rb_root *r, struct dl_node *d)
{
    if (!d->in_tree)
        return;
    rb_erase(r, &d->node);
    d->in_tree = 0;
    dl_node_insert(r, d);
}

static inline int sched_dl_params_valid(uint64_t runtime, uint64_t deadline,
                                        uint64_t period)
{
    return runtime > 0 && deadline > 0 && period > 0 &&
           runtime <= deadline && deadline <= period &&
           period <= SCHED_DL_MAX_PERIOD_NS;
}

/* Q/D in parts per million, overflow-safe for validated periods
 * (rem < deadline <= 4e9 ns, so rem * 1000 fits u64). */
static inline uint64_t sched_dl_density_ppm(uint64_t runtime, uint64_t deadline)
{
    if (deadline == 0)
        return ~0ULL;
    uint64_t ppm = (runtime / deadline) * 1000000ULL;
    uint64_t rem = runtime % deadline;
    ppm += (rem * 1000ULL / deadline) * 1000ULL;
    rem = (rem * 1000ULL) % deadline;
    ppm += (rem * 1000ULL) / deadline;
    return ppm;
}

static inline int sched_dl_admit_ok(uint64_t cpu_ppm_existing,
                                    uint64_t app_ppm_existing,
                                    uint64_t runtime, uint64_t deadline,
                                    uint32_t capacity)
{
    if (capacity == 0)
        capacity = 1024;
    uint64_t ppm = sched_dl_density_ppm(runtime, deadline);
    uint64_t cpu_limit = SCHED_DL_DENSITY_MAX_PPM * capacity / 1024;
    if (cpu_ppm_existing + ppm > cpu_limit)
        return 0;
    if (app_ppm_existing + ppm > SCHED_DL_APP_MAX_PPM)
        return 0;
    return 1;
}

/* Advance whole periods whose end has passed (§5.2 budget replenish).
 * Unused budget does not accumulate across periods. */
static inline void sched_dl_refresh_period(struct dl_ent *e, uint64_t now)
{
    if (e->period == 0)
        return;
    if (now >= e->period_start + e->period)
    {
        uint64_t k = (now - e->period_start) / e->period;
        e->period_start += k * e->period;
        e->budget = e->runtime;
        e->abs_deadline = e->period_start + e->deadline;
    }
}

/* Wakeup rules (§5.2): after the deadline with a new period begun ->
 * full budget and deadline now + D; after the deadline before the
 * next period -> wait (budget zeroed); before the deadline -> cut
 * budget to (deadline - now) * Q / D when it exceeds that share. */
static inline void sched_dl_on_wakeup(struct dl_ent *e, uint64_t now)
{
    if (e->period == 0)
        return;
    if (now >= e->abs_deadline)
    {
        if (now >= e->period_start + e->period)
        {
            e->period_start = now;
            e->budget = e->runtime;
            e->abs_deadline = now + e->deadline;
        }
        else
        {
            e->budget = 0;
        }
        return;
    }
    uint64_t rem = e->abs_deadline - now;
    /* rem < deadline and runtime <= deadline <= 4e9 (validated), so
     * rem * runtime fits u64. */
    uint64_t max_budget = rem * e->runtime / e->deadline;
    if (e->budget > max_budget)
        e->budget = max_budget;
}

/* Running consumes budget, scaled to the reference core by capacity
 * (§5.1, §5.3). At zero the thread is throttled until its next period. */
static inline void sched_dl_charge(struct dl_ent *e, uint64_t delta_ns,
                                   uint32_t capacity)
{
    if (capacity == 0)
        capacity = 1024;
    uint64_t consumed = delta_ns * 1024ULL / capacity;
    if (consumed >= e->budget)
        e->budget = 0;
    else
        e->budget -= consumed;
}

/* ---------------------------------------------------------------- *
 * Heterogeneous-core placement thresholds (§10).
 * ---------------------------------------------------------------- */

enum core_pref {
    CORE_PREF_ANY = 0,
    CORE_PREF_PERF = 1,
    CORE_PREF_EFF = 2
};

static inline int sched_util_wants_perf(uint32_t util_permille)
{
    return util_permille > 819; /* more than 80% of the current core */
}

/* Would this thread use less than 60% of the smaller core? util is a
 * permille of the core it ran on (cur_cap); projected fraction on the
 * efficiency core is util/1024 * cur_cap/eff_cap. */
static inline int sched_util_fits_eff(uint32_t util_permille,
                                      uint32_t cur_cap, uint32_t eff_cap)
{
    if (cur_cap == 0)
        cur_cap = 1024;
    if (eff_cap == 0)
        eff_cap = 1024;
    return (uint64_t)util_permille * cur_cap < 614ULL * eff_cap;
}

#endif
