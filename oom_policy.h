#ifndef AXIOME_OOM_POLICY_H
#define AXIOME_OOM_POLICY_H

#include <stdint.h>

/* Pure OOM-victim policy, shared by the watchdog-thread killer and host
 * tests. v1 scoring is resident size only: the largest eligible user
 * thread dies first. Exclusions are the safety-critical part:
 *  - pid 1 (userspace init) is never chosen: killing it just respawns
 *    it, and under pressure exec of the replacement may itself fail.
 *  - kernel threads (kernel address space) are never chosen.
 *  - protected threads (main/idle) are never chosen.
 * ROLE_SYSTEM is deliberately NOT excluded: the console/desktop runs
 * as root (ROLE_SYSTEM), so excluding it would make the killer useless
 * against the processes that actually hog memory. The kernel-thread
 * and pid-1 exclusions above are the load-bearing ones. */
struct oom_candidate {
    int      pid;
    uint64_t rss_frames;
    int      is_kernel_thread;
    int      is_protected;
    int      is_system_role;
};

static inline int oom_eligible(const struct oom_candidate *c)
{
    if (!c || c->is_kernel_thread || c->is_protected)
        return 0;
    (void)c->is_system_role; /* informational only, see header comment */
    if (c->pid <= 1)
        return 0;
    return 1;
}

/* Index of the best victim, or -1. Ties keep the earliest candidate. */
static inline int oom_pick_victim(const struct oom_candidate *cands, int n)
{
    int best = -1;
    for (int i = 0; i < n; i++) {
        if (!oom_eligible(&cands[i]))
            continue;
        if (best < 0 || cands[i].rss_frames > cands[best].rss_frames)
            best = i;
    }
    return best;
}

#endif /* AXIOME_OOM_POLICY_H */
