#ifndef AXIOME_PMM_H
#define AXIOME_PMM_H

#include <stdint.h>

#define PAGE_SIZE 4096

void pmm_init(void);
void *pmm_alloc_frame(void);
void *pmm_alloc_frames(uint64_t count);
void *pmm_alloc_frames_below(uint64_t count, uint64_t max_phys);
void *pmm_alloc_frames_dma32(uint64_t count);
void *pmm_alloc_frames_high(uint64_t count, uint64_t max_phys);
void pmm_free_frame(void *addr);
void pmm_free_frames(void *addr, uint64_t count);
uint64_t pmm_free_count(void);
uint64_t pmm_total_frames(void);

/* Set whenever a frame allocation fails; the watchdog OOM scan consumes
 * (and clears) it. Allocation callers still see NULL/-ENOMEM as before --
 * this flag only wakes the killer, it never blocks the allocator. */
int  pmm_oom_pending(void);
void pmm_oom_clear(void);

/* Bad-page offlining for machine checks: poison a frame so it is never
 * handed out again (it stays marked used through free). Returns 1 if
 * the frame was free (now quarantined by us), 0 if it was allocated,
 * -1 for an out-of-range/invalid address. */
int pmm_mark_bad_frame(uint64_t phys);
/* Lock-free variant for interrupt context (#MC): atomic bitmap ops
   only. Returns 1 if the frame was free, 0 if already allocated/
   poisoned, -1 on bad input. */
int pmm_mark_bad_frame_atomic(uint64_t phys);
int pmm_frame_is_bad(uint64_t phys);
int pmm_frame_is_free(uint64_t phys);

#endif
