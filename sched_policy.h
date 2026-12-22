#ifndef AXIOME_SCHED_POLICY_H
#define AXIOME_SCHED_POLICY_H

/* ---------------------------------------------------------------- *
 * Hybrid CPU scheduler policy core (osdev_wiki/synthesis_scheduler.md).
 *
 * Pure, freestanding logic shared by kernel/sched.c (per-CPU runqueues)
 * and tests/sched_policy_test.c (host simulation). No kernel headers, no
 * locking, no allocation: callers walk their own runqueues, build
 * candidate arrays, and call fair_pick()/fair_ent_charge() under the
 * runqueue lock.
 *
 * Classes (§4): strict order Deadline > Fair > Idle.
 * Fair (§6): EEVDF over QoS bucket -> application group -> thread.
 * Deadline (§5): EDF over constant-bandwidth-server reservations with
 * density admission sum(Q_i/D_i)/c <= 0.80.
 * ---------------------------------------------------------------- */

#include <stdint.h>
#include <stdbool.h>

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

#define FAIR_MAX_GROUPS 96
#define FAIR_MAX_CANDS 128
/* Slot reserved for overflow groups when a CPU has more groups than the
 * table holds; overflow groups share one entity (fairness degrades, the
 * scheduler never fails to pick). */
#define SCHED_GROUP_OVERFLOW (-2147483647 - 1)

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

/* One EEVDF entity at any hierarchy level (§6.3, §11.1). The kernel
 * embeds a fair_ent in each thread (thread level, weight 1) and keeps
 * per-CPU bucket/group entities in fair_cpu_state. */
struct fair_ent {
    uint64_t vruntime;
    uint64_t vdeadline;
    int64_t vlag;            /* V - vruntime, saved while off-queue */
    uint32_t weight;
    uint32_t slice_ns;
    uint64_t slice_used_ns;  /* runtime charged against current request */
};

static inline void fair_ent_init(struct fair_ent *e, uint32_t weight,
                                 uint64_t slice_ns)
{
    e->vruntime = 0;
    e->vdeadline = 0;
    e->vlag = 0;
    e->weight = weight ? weight : 1;
    e->slice_ns = slice_ns > 0xffffffffULL ? 0xffffffffu : (uint32_t)slice_ns;
    e->slice_used_ns = 0;
}

/* A request begins (§6.3): vdeadline = vruntime + slice * W0 / w. */
static inline void fair_ent_request_begin(struct fair_ent *e)
{
    e->vdeadline = e->vruntime + fair_slice_virtual(e->slice_ns, e->weight);
    e->slice_used_ns = 0;
}

/* Charge real runtime to an entity; when the request slice is used up
 * the virtual deadline moves to the next request (§6.3). */
static inline void fair_ent_charge(struct fair_ent *e, uint64_t delta_ns)
{
    if (e->weight == 0)
        e->weight = 1;
    e->vruntime += fair_advance(delta_ns, e->weight);
    e->slice_used_ns += delta_ns;
    if (e->slice_ns && e->slice_used_ns >= e->slice_ns)
        fair_ent_request_begin(e);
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

/* Weighted average of virtual runtimes, computed from the minimum to
 * keep intermediate products small over long uptimes. Values array and
 * weights have n entries; returns 0 when n == 0. */
static inline uint64_t fair_weighted_avg(const uint64_t *vals,
                                         const uint32_t *weights, int n)
{
    if (n <= 0)
        return 0;
    uint64_t mn = vals[0];
    for (int i = 1; i < n; i++)
    {
        if (vals[i] < mn)
            mn = vals[i];
    }
    uint64_t wsum = 0;
    uint64_t off = 0;
    for (int i = 0; i < n; i++)
    {
        uint32_t w = weights[i] ? weights[i] : 1;
        wsum += w;
        off += (vals[i] - mn) * w;
    }
    if (wsum == 0)
        return mn;
    return mn + off / wsum;
}

struct fair_group_ent {
    int group_id;
    int qos;
    int used;
    struct fair_ent ent;
};

/* Pick candidate built by the caller from an eff-context thread (§11.2).
 * ent points at the (possibly donated-to) thread entity to compare and
 * charge; aux is caller-private (kernel: the runnable thread). */
struct sched_cand {
    int id;
    int cls;
    int qos;
    int group_id;
    uint32_t group_weight; /* 1, or 2 for the foreground group (§7.2) */
    struct fair_ent *ent;
    uint64_t abs_deadline;
    uint64_t budget;
    void *aux;
};

struct fair_cpu_state {
    struct fair_ent bucket[QOS_NR];
    struct fair_group_ent groups[FAIR_MAX_GROUPS];
    struct sched_cand cands[FAIR_MAX_CANDS];
    uint64_t min_vruntime;
};

/* Find (optionally create) the per-CPU entity for an application group
 * in a QoS bucket. Returns slot index, or -1 when create is false and
 * the group has no entity on this CPU yet. Overflow groups share the
 * reserved last slot. */
static inline int fair_group_ent_get(struct fair_cpu_state *st, int group_id,
                                     int qos, int create)
{
    int overflow = FAIR_MAX_GROUPS - 1;
    for (int i = 0; i < overflow; i++)
    {
        struct fair_group_ent *g = &st->groups[i];
        if (g->used && g->group_id == group_id && g->qos == qos)
            return i;
    }
    if (!create)
        return -1;
    for (int i = 0; i < overflow; i++)
    {
        struct fair_group_ent *g = &st->groups[i];
        if (!g->used)
        {
            g->used = 1;
            g->group_id = group_id;
            g->qos = qos;
            fair_ent_init(&g->ent, 1, 0);
            return i;
        }
    }
    struct fair_group_ent *g = &st->groups[overflow];
    g->used = 1;
    g->group_id = SCHED_GROUP_OVERFLOW;
    g->qos = qos;
    /* Keep an existing overflow entity's accounting across calls. */
    if (g->ent.weight == 0)
        fair_ent_init(&g->ent, 1, 0);
    return overflow;
}

/* Hierarchical EEVDF pick (§6.2-6.5, §11.2 without the donation walk,
 * which the caller folds into each candidate's effective context):
 * deadline class first by absolute deadline, then QoS bucket, group
 * and thread levels, each picking the eligible entity (vruntime <= V)
 * with the earliest virtual deadline. Group/bucket slices are the
 * inherited shortest runnable-child slice (§6.5). Returns candidate
 * index or -1 when nothing is runnable. */
static inline int fair_pick(struct fair_cpu_state *st,
                            const struct sched_cand *cands, int n)
{
    if (!cands || n <= 0)
        return -1;

    /* Deadline class: earliest absolute deadline among unthrottled. */
    int best = -1;
    for (int i = 0; i < n; i++)
    {
        const struct sched_cand *c = &cands[i];
        if (c->cls != SCHED_CLASS_DEADLINE || c->budget == 0)
            continue;
        if (best < 0 || c->abs_deadline < cands[best].abs_deadline ||
            (c->abs_deadline == cands[best].abs_deadline &&
             c->id < cands[best].id))
            best = i;
    }
    if (best >= 0)
        return best;

    /* QoS level: bucket weights, inherited slices, average V. */
    int bucket_present[QOS_NR] = { 0, 0, 0, 0 };
    uint64_t bucket_slice[QOS_NR];
    for (int q = 0; q < QOS_NR; q++)
        bucket_slice[q] = ~0ULL;
    int any_fair = 0;
    for (int i = 0; i < n; i++)
    {
        const struct sched_cand *c = &cands[i];
        if (c->cls != SCHED_CLASS_FAIR || c->qos < 0 || c->qos >= QOS_NR)
            continue;
        any_fair = 1;
        bucket_present[c->qos] = 1;
        uint64_t s = c->ent ? c->ent->slice_ns : sched_qos_slice_ns(c->qos);
        if (s && s < bucket_slice[c->qos])
            bucket_slice[c->qos] = s;
    }
    if (any_fair)
    {
        uint64_t vals[QOS_NR];
        uint32_t wgts[QOS_NR];
        int nb = 0;
        int bucket_q[QOS_NR];
        for (int q = 0; q < QOS_NR; q++)
        {
            if (!bucket_present[q])
                continue;
            struct fair_ent *b = &st->bucket[q];
            b->weight = sched_qos_weight(q);
            if (bucket_slice[q] != ~0ULL)
                b->slice_ns = (uint32_t)bucket_slice[q];
            vals[nb] = b->vruntime;
            wgts[nb] = b->weight;
            bucket_q[nb] = q;
            nb++;
        }
        uint64_t v_root = fair_weighted_avg(vals, wgts, nb);
        int pick_q = -1;
        for (int i = 0; i < nb; i++)
        {
            int q = bucket_q[i];
            struct fair_ent *b = &st->bucket[q];
            if (b->vruntime > v_root)
                continue; /* not eligible */
            if (pick_q < 0 || b->vdeadline < st->bucket[pick_q].vdeadline ||
                (b->vdeadline == st->bucket[pick_q].vdeadline &&
                 (b->weight > st->bucket[pick_q].weight ||
                  (b->weight == st->bucket[pick_q].weight && q < pick_q))))
                pick_q = q;
        }
        if (pick_q < 0)
        {
            /* No eligible bucket can only happen with stale inputs;
             * fall back to the least-served present bucket. */
            uint64_t mn = ~0ULL;
            for (int i = 0; i < nb; i++)
            {
                int q = bucket_q[i];
                if (st->bucket[q].vruntime < mn)
                {
                    mn = st->bucket[q].vruntime;
                    pick_q = q;
                }
            }
        }

        /* Group level within the picked bucket. */
        int slots[FAIR_MAX_CANDS];
        uint32_t group_weight[FAIR_MAX_CANDS];
        uint64_t group_slice[FAIR_MAX_CANDS];
        int ngroup = 0;
        for (int i = 0; i < n; i++)
        {
            const struct sched_cand *c = &cands[i];
            if (c->cls != SCHED_CLASS_FAIR || c->qos != pick_q)
                continue;
            int slot = fair_group_ent_get(st, c->group_id, pick_q, 1);
            int at = -1;
            for (int j = 0; j < ngroup; j++)
            {
                if (slots[j] == slot)
                {
                    at = j;
                    break;
                }
            }
            uint64_t s = c->ent ? c->ent->slice_ns : sched_qos_slice_ns(pick_q);
            if (at < 0)
            {
                at = ngroup++;
                slots[at] = slot;
                group_weight[at] = c->group_weight ? c->group_weight : 1;
                group_slice[at] = s ? s : ~0ULL;
            }
            else
            {
                if (s && s < group_slice[at])
                    group_slice[at] = s;
                if (c->group_weight > group_weight[at])
                    group_weight[at] = c->group_weight;
            }
        }
        uint64_t gvals[FAIR_MAX_CANDS];
        uint32_t gwgts[FAIR_MAX_CANDS];
        for (int j = 0; j < ngroup; j++)
        {
            struct fair_ent *g = &st->groups[slots[j]].ent;
            g->weight = group_weight[j] ? group_weight[j] : 1;
            if (group_slice[j] != ~0ULL)
                g->slice_ns = (uint32_t)group_slice[j];
            gvals[j] = g->vruntime;
            gwgts[j] = g->weight;
        }
        uint64_t v_bucket = fair_weighted_avg(gvals, gwgts, ngroup);
        int pick_slot = -1;
        int pick_gid = 0;
        for (int j = 0; j < ngroup; j++)
        {
            struct fair_ent *g = &st->groups[slots[j]].ent;
            if (g->vruntime > v_bucket)
                continue;
            int gid = st->groups[slots[j]].group_id;
            if (pick_slot < 0 || g->vdeadline < st->groups[pick_slot].ent.vdeadline ||
                (g->vdeadline == st->groups[pick_slot].ent.vdeadline &&
                 (g->vruntime < st->groups[pick_slot].ent.vruntime ||
                  (g->vruntime == st->groups[pick_slot].ent.vruntime &&
                   gid < pick_gid))))
            {
                pick_slot = slots[j];
                pick_gid = gid;
            }
        }
        if (pick_slot < 0)
        {
            uint64_t mn = ~0ULL;
            for (int j = 0; j < ngroup; j++)
            {
                struct fair_ent *g = &st->groups[slots[j]].ent;
                if (g->vruntime < mn)
                {
                    mn = g->vruntime;
                    pick_slot = slots[j];
                }
            }
        }

        /* Thread level within the picked group. */
        uint64_t tvals[FAIR_MAX_CANDS];
        int tids[FAIR_MAX_CANDS];
        int nt = 0;
        for (int i = 0; i < n; i++)
        {
            const struct sched_cand *c = &cands[i];
            if (c->cls != SCHED_CLASS_FAIR || c->qos != pick_q)
                continue;
            int slot = fair_group_ent_get(st, c->group_id, pick_q, 0);
            if (slot != pick_slot)
            {
                /* Overflow groups share the pick slot: accept any
                 * overflow candidate when the overflow slot won. */
                if (!(pick_slot == FAIR_MAX_GROUPS - 1 && slot < 0))
                    continue;
            }
            tvals[nt] = c->ent ? c->ent->vruntime : 0;
            tids[nt] = i;
            nt++;
        }
        uint32_t ones[FAIR_MAX_CANDS];
        for (int i = 0; i < nt; i++)
            ones[i] = 1;
        uint64_t v_group = fair_weighted_avg(tvals, ones, nt);
        int pick_t = -1;
        for (int j = 0; j < nt; j++)
        {
            const struct sched_cand *c = &cands[tids[j]];
            uint64_t vr = c->ent ? c->ent->vruntime : 0;
            uint64_t vd = c->ent ? c->ent->vdeadline : 0;
            if (vr > v_group)
                continue;
            if (pick_t < 0)
            {
                pick_t = tids[j];
                continue;
            }
            const struct sched_cand *b = &cands[pick_t];
            uint64_t bvd = b->ent ? b->ent->vdeadline : 0;
            uint64_t bvr = b->ent ? b->ent->vruntime : 0;
            if (vd < bvd || (vd == bvd && (vr < bvr ||
                (vr == bvr && c->id < b->id))))
                pick_t = tids[j];
        }
        if (pick_t >= 0)
            return pick_t;
        if (nt > 0)
        {
            int bi = tids[0];
            for (int j = 1; j < nt; j++)
            {
                const struct sched_cand *c = &cands[tids[j]];
                const struct sched_cand *b = &cands[bi];
                uint64_t vr = c->ent ? c->ent->vruntime : 0;
                uint64_t bvr = b->ent ? b->ent->vruntime : 0;
                if (vr < bvr || (vr == bvr && c->id < b->id))
                    bi = tids[j];
            }
            return bi;
        }
    }

    /* Idle class: first candidate in caller order (rotation). */
    for (int i = 0; i < n; i++)
    {
        if (cands[i].cls == SCHED_CLASS_IDLE)
            return i;
    }
    return -1;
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
