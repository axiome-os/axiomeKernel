#ifndef AXIOME_LOCKDEP_GRAPH_H
#define AXIOME_LOCKDEP_GRAPH_H

#include <stdint.h>

/* Pure lock-ordering graph cycle test (lockdebug-lite), host-tested.
 * edges[i] is a bitmask of locks acquired while holding lock i. */

/* Would adding edge from->to close a cycle (path to ->* from exists)? */
static inline int lockdep_would_cycle(const uint64_t *edges, int nlocks,
                                      int from, int to)
{
    if (from < 0 || to < 0 || from >= nlocks || to >= nlocks)
        return 0;
    if (from == to)
        return 1;
    uint64_t seen = 0;
    int stack[64];
    int sp = 0;
    stack[sp++] = to;
    seen |= 1ULL << to;
    while (sp > 0) {
        int cur = stack[--sp];
        if (cur == from)
            return 1;
        uint64_t row = edges[cur];
        for (int i = 0; i < nlocks; i++) {
            if ((row & (1ULL << i)) && !(seen & (1ULL << i))) {
                seen |= 1ULL << i;
                if (sp < 64)
                    stack[sp++] = i;
            }
        }
    }
    return 0;
}

#endif /* AXIOME_LOCKDEP_GRAPH_H */
