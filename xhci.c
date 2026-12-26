#include "xhci.h"

#include "acpi.h"
#include "apic.h"
#include "clock.h"
#include "driver.h"
#include "hal/cshim.h"
#include "ide.h"
#include "idt.h"
#include "ioapic.h"
#include "hid.h"
#include "pci.h"
#include "pmm.h"
#include "printk.h"
#include "sched.h"
#include "slab.h"
#include "spinlock.h"
#include "string.h"
#include "vmm.h"

#include <stddef.h>
#include <stdint.h>

#define XHCI_MAX_PORTS 127
#define XHCI_RING_TRBS 256
/* Set to 0 to run purely polled if interrupts misbehave. */
#define XHCI_ENABLE_IRQ 1
/* Completion codes that leave an endpoint halted: babble, transaction
   error, stall. */
#define XHCI_CC_HALTS(cc) ((cc) == 3 || (cc) == 4 || (cc) == 6)
#define XHCI_TIMEOUT 20000000u
/* Iteration backstop for event waits when no wall-clock deadline applies
   (and as a safety net if the clock stalls mid-wait). The primary timeout
   is the clock_mono_ns() deadline: an iteration cap alone expires far
   sooner than the intended timeout on a fast bare-metal CPU. */
#define XHCI_GUARD_MAX (100ULL * XHCI_TIMEOUT)

#define PORTSC_CCS (1u<<0)
#define PORTSC_PED (1u<<1)
#define PORTSC_PR (1u<<4)
#define PORTSC_PP (1u<<9)
#define PORTSC_CSC (1u<<17)
#define PORTSC_PEC (1u<<18)
#define PORTSC_WRC (1u<<19)
#define PORTSC_OCC (1u<<20)
#define PORTSC_PRC (1u<<21)
#define PORTSC_PLC (1u<<22)
#define PORTSC_CEC (1u<<23)
#define PORTSC_WPR (1u<<31)
#define PORTSC_CHANGE_MASK (PORTSC_CSC|PORTSC_PEC|PORTSC_WRC|PORTSC_OCC|PORTSC_PRC|PORTSC_PLC|PORTSC_CEC)
#define TRB_TC (1u<<1) /* Link TRB Toggle Cycle */

/* PLS (Port Link State) is bits 8:5.  U0 = 0. */
#define PORTSC_PLS_MASK (0xfu << 5)
#define PORTSC_PLS_U0   (0u << 5)
#define PORTSC_PLS_U1   (1u << 5)
#define PORTSC_PLS_U2   (2u << 5)
#define PORTSC_PLS_U3   (3u << 5)
#define PORTSC_PLS_DISABLED (4u << 5)
#define PORTSC_PLS_RX_DETECT (5u << 5)
#define PORTSC_PLS_INACTIVE (7u << 5)
#define PORTSC_PLS_POLLING  (8u << 5)
#define PORTSC_PLS_RECOVERY (9u << 5)
#define PORTSC_PLS_RESET    (15u << 5)
#define PORTSC_PLS_COMPLIANCE (12u << 5)

/* Bits that are read-only (reflect hardware state) vs read/write set.
   The neutral value keeps only RO|RWS so writing it back never
   accidentally clear-write RWC bits such as PED. */
#define PORTSC_RO  ((1u<<0) | (0xfu<<5) | (0xfu<<10) | (1u<<30))
#define PORTSC_RWS ((1u<<4) | (1u<<9) | (1u<<31))
static inline uint32_t portsc_neutral(uint32_t v)
{
    return v & (PORTSC_RO | PORTSC_RWS);
}

#define TRB_MAX_BUFF_SIZE (64u * 1024u)
/* Set to 0 to ignore the transfer event residual on Success (cc==1) */
#define XHCI_TRUST_TX_LENGTH 0

#define TRB_TYPE(n) ((uint32_t)(n) << 10)
#define TRB_CYCLE 1u
#define TRB_ENT (1u << 1)
#define TRB_CHAIN (1u << 4)
#define TRB_IOC (1u << 5)
#define TRB_DIR_IN (1u << 16)

/* Endpoint Type values (xHCI spec Table 6-9, EP Context DW1 bits 5:3). */
#define XHCI_EP_TYPE_ISOC_OUT  1
#define XHCI_EP_TYPE_BULK_OUT  2
#define XHCI_EP_TYPE_INTR_OUT  3
#define XHCI_EP_TYPE_CONTROL   4
#define XHCI_EP_TYPE_ISOC_IN   5
#define XHCI_EP_TYPE_BULK_IN   6
#define XHCI_EP_TYPE_INTR_IN   7

struct xhci_trb {
    uint64_t parameter;
    uint32_t status;
    uint32_t control;
} __attribute__((packed));

struct xhci_dma {
    void *virt;
    uint64_t phys;
    uint32_t pages;
};

struct xhci_ring {
    struct xhci_dma dma;
    volatile struct xhci_trb *trb;
    uint16_t enqueue;
    uint8_t cycle;
    uint32_t recover_logged;   /* recovery summaries printed so far */
};

/* Sleeping, owner-recursive mutex for serializing synchronous USB
   transactions. Contenders yield (the holder is always a runnable thread
   spinning in a wait loop, so yields guarantee progress) instead of
   busy-spinning with IRQs off. Recursion by owner lets BOT code hold the
   device lock across bulk/control transfers that lock the controller. */
struct xhci_mutex {
    spinlock_t guard;
    struct thread *owner;
    int depth;
    struct thread *wait_head;
    struct thread *wait_tail;
    struct xhci_mutex *next_held;  /* linkage on owner's held list */
};

#define XHCI_BOOT_OWNER ((struct thread *)(uintptr_t)1)

static struct thread *xhci_mutex_me(void)
{
    struct thread *me = sched_current();
    return me ? me : XHCI_BOOT_OWNER;
}

/* Owner-recursive mutex with a real sleep queue. The old version
   yield-spun: correct only while the holder stayed runnable in its
   poll loop, and it burned a CPU (with priority-inversion/starvation
   risk against a low-priority holder). Waiters now block via the
   prepare/plan pattern (blocked_lock marks queue membership, as in
   kernel/mutex.c) and the unlocker wakes the FIFO head. */
static void xhci_mutex_lock(struct xhci_mutex *m)
{
    struct thread *me = xhci_mutex_me();
    for (;;) {
        unsigned long flags = spin_lock_irq(&m->guard);
        struct thread *owner_snap = m->owner;
        if (!m->owner) {
            m->owner = me;
            m->depth = 1;
            if (me != XHCI_BOOT_OWNER)
            {
                m->next_held = me->xhci_held;
                me->xhci_held = m;
            }
            me->blocked_lock = 0;
            spin_unlock_irq(&m->guard, flags);
            return;
        }
        if (m->owner == me) {
            m->depth++;
            spin_unlock_irq(&m->guard, flags);
            return;
        }
        if (me == XHCI_BOOT_OWNER)
        {
            /* Pre-scheduler: serial boot path, spin briefly. */
            spin_unlock_irq(&m->guard, flags);
            hal_cpu_pause();
            continue;
        }
        if (me->blocked_lock != m)
        {
            me->wait_next = 0;
            if (m->wait_tail)
                m->wait_tail->wait_next = me;
            else
                m->wait_head = me;
            m->wait_tail = me;
            me->blocked_lock = m;
        }
        sched_prepare_block();
        spin_unlock_irq(&m->guard, flags);
        /* Donation (§8): lend scheduling context to the owner. */
        if (me->blocked_lock == m)
            sched_donate_block(me, owner_snap);
        sched_suspend_preblocked();
        /* Woken (unlock or signal): unlink if still queued. */
        flags = spin_lock_irq(&m->guard);
        if (me->blocked_lock == m)
        {
            struct thread **pp = &m->wait_head;
            struct thread *prev = 0;
            while (*pp && *pp != me)
            {
                prev = *pp;
                pp = &(*pp)->wait_next;
            }
            if (*pp == me)
            {
                *pp = me->wait_next;
                if (m->wait_tail == me)
                    m->wait_tail = prev;
                me->wait_next = 0;
            }
            me->blocked_lock = 0;
        }
        spin_unlock_irq(&m->guard, flags);
    }
}

static void xhci_mutex_unlock(struct xhci_mutex *m)
{
    struct thread *next = 0;
    struct thread *rest = 0;
    struct thread *old_owner = 0;
    int released = 0;
    unsigned long flags = spin_lock_irq(&m->guard);
    if (m->owner == xhci_mutex_me() && m->depth > 0 && --m->depth == 0)
    {
        released = 1;
        old_owner = m->owner;
        struct thread *me = xhci_mutex_me();
        if (me != XHCI_BOOT_OWNER)
        {
            struct xhci_mutex **pp = &me->xhci_held;
            while (*pp && *pp != m)
                pp = &(*pp)->next_held;
            if (*pp == m)
                *pp = m->next_held;
            m->next_held = 0;
        }
        m->owner = 0;
        next = m->wait_head;
        if (next)
        {
            m->wait_head = next->wait_next;
            if (!m->wait_head)
                m->wait_tail = 0;
            next->wait_next = 0;
        }
        rest = m->wait_head;
    }
    spin_unlock_irq(&m->guard, flags);
    if (released)
        sched_donate_unlock(old_owner, next, rest);
    if (next)
        sched_wake(next);
}

/* Release every xhci mutex held by `me` (thread exit): bot/controller
   transactions must not strand forever on a dead owner. */
void xhci_mutex_release_all(struct thread *me)
{
    if (!me || me == XHCI_BOOT_OWNER)
        return;
    while (me->xhci_held)
        xhci_mutex_unlock(me->xhci_held);
}

#define DEV_TYPE_NONE 0
#define DEV_TYPE_HID 1
#define DEV_TYPE_MSC 2

/* BOT / SCSI */
struct cbw {
    uint32_t signature;
    uint32_t tag;
    uint32_t transfer_length;
    uint8_t flags;
    uint8_t lun;
    uint8_t cb_length;
    uint8_t cb[16];
} __attribute__((packed));

struct csw {
    uint32_t signature;
    uint32_t tag;
    uint32_t residue;
    uint8_t status;
} __attribute__((packed));

#define CBW_SIG 0x43425355u
#define CSW_SIG 0x53425355u

struct xhci_device {
    int active;
    int dev_type;
    int pending;
    uint8_t slot;
    uint8_t port;
    uint8_t speed;
    uint8_t protocol;
    uint8_t configuration;
    uint8_t interface;
    uint8_t endpoint; /* HID interrupt endpoint number */
    uint8_t interval;
    uint16_t max_packet;
    uint16_t report_size;
    uint32_t hid_reports;   /* successful HID completions (diagnostics) */
    /* Second boot-HID interface on composite devices (e.g. keyboard with
       an integrated mouse interface): protocol2 != 0 when configured. */
    uint8_t protocol2;
    uint8_t interface2;
    uint8_t endpoint2;
    uint8_t interval2;
    uint16_t max_packet2;
    uint16_t report_size2;
    /* Indexed by interface (0 = primary, 1 = second). */
    uint16_t report_desc_len[2];
    uint8_t use_layout[2];       /* mouse runs in report protocol */
    struct hid_mouse_layout layout[2];
    uint8_t led_sent[2];         /* last LED byte sent, 0xff = never */
    uint32_t wait_ms;            /* transfer timeout override, 0 = 5 s */
    int pending2;
    uint64_t pending_trb2;
    uint32_t hid_reports2;
    /* Deferred endpoint recovery (set from inline/syscall context, executed
       by xhci_poll): running Stop/Reset/SetDeq commands inside
       transfer_wait's event loop would let command() consume and discard
       the very BOT completion being waited on. */
    int hid_recover_needed[2];
    uint8_t hid_recover_cc[2];
    struct xhci_dma report2;
    struct xhci_ring intr2;
    uint64_t pending_trb;
    struct xhci_dma input_ctx;
    struct xhci_dma device_ctx;
    struct xhci_dma ep0_data;
    struct xhci_dma report;
    struct xhci_ring ep0;
    struct xhci_ring intr;
    /* MSC bulk endpoints */
    uint8_t bulk_in_ep;
    uint8_t bulk_out_ep;
    uint16_t bulk_in_mps;
    uint16_t bulk_out_mps;
    struct xhci_ring bulk_in;
    struct xhci_ring bulk_out;
    struct xhci_dma msc_cbw;
    struct xhci_dma msc_data;
    struct xhci_dma msc_csw;
    uint32_t block_size;
    uint64_t block_count;
    uint32_t msc_tag;
    /* USB identity from the device descriptor, and the MSC quirks matched
       from it (see s_msc_quirks). */
    uint16_t usb_vid;
    uint16_t usb_pid;
    uint32_t msc_quirks;
    /* Last sense data, from REQUEST SENSE (SPC fixed format). */
    uint8_t msc_sense_key;
    uint8_t msc_sense_asc;
    uint8_t msc_sense_ascq;
    struct xhci_mutex bot_mutex;   /* serializes whole BOT transactions */
    struct block_dev *blk;       /* new one per attach; priv=0 once gone */
    struct device *blk_dev;
    struct xhci_controller *ctrl;
};

struct xhci_controller {
    int ready;
    volatile uint8_t *mmio;
    volatile uint8_t *op;
    volatile uint8_t *runtime;
    volatile uint32_t *doorbell;
    uint8_t cap_length;
    uint8_t context_size;
    uint8_t max_slots;
    uint8_t max_ports;
    uint16_t cmd_enqueue;
    uint8_t cmd_cycle;
    uint16_t event_dequeue;
    uint8_t event_cycle;
    struct xhci_dma dcbaa;
    struct xhci_dma scratch_array;
    struct xhci_dma scratch;     /* all scratchpad pages, contiguous */
    int hse_reported;
    int scanning;                /* one port scan at a time */
    struct xhci_dma command;
    struct xhci_dma event;
    struct xhci_dma erst;
    struct xhci_device devices[XHCI_MAX_PORTS];
    uint8_t irq_vector;
    uint8_t irq_gsi;
    int irq_enabled;
    volatile uint32_t irq_pending;
    int ac64;          /* HCCPARAMS1 AC64 capability */
    int need_dma32;    /* !ac64 => all DMA must be <4GB */
    uint64_t bar_phys; /* PCI BAR0 physical address (dedup key: two PCI
                          functions can expose the same HC; comparing mapped
                          VAs never matches, the second probe then resets
                          the HC under the first controller's feet) */
    struct xhci_mutex mutex;       /* serializes event/command ring drains */
    uint32_t unexpected_events;    /* late transfer completions seen */
};

#define XHCI_MAX_CONTROLLERS 4
static struct xhci_controller hcs[XHCI_MAX_CONTROLLERS];
static int n_hcs;
static struct xhci_controller *cur_hc;
#define hc (*cur_hc)

static inline uint32_t rd32(volatile void *p);

static volatile uint8_t *portsc_reg(struct xhci_controller *c, uint8_t port)
{
    return c->op + 0x400 + (uint32_t)(port - 1) * 0x10;
}

static int port_connected(struct xhci_device *dev)
{
    return (rd32(portsc_reg(dev->ctrl, dev->port)) & PORTSC_CCS) != 0;
}

static inline uint32_t rd32(volatile void *p)
{
    return *(volatile uint32_t *)p;
}

static inline void wr32(volatile void *p, uint32_t v)
{
    *(volatile uint32_t *)p = v;
}

static inline void wr64(volatile void *p, uint64_t v)
{
    wr32(p, (uint32_t)v);
    wr32((volatile uint8_t *)p + 4, (uint32_t)(v >> 32));
}

static void barrier(void)
{
    __sync_synchronize();
}

/* Cache maintenance for DMA coherency. On modern x86 DMA is coherent for
   UC-mapped pages, but we emit CLFLUSH+MFENCE before doorbells as a
   hardening measure (QEMU ignores caches; real HW does not). */
static inline void xhci_clflush_range(void *virt, size_t len)
{
    uintptr_t addr = (uintptr_t)virt & ~63UL;
    uintptr_t end = (uintptr_t)virt + len;
    for (; addr < end; addr += 64)
        __asm__ volatile("clflush (%0)" :: "r"(addr) : "memory");
    __asm__ volatile("mfence" ::: "memory");
}

static inline void xhci_dma_wmb(void)
{
    __asm__ volatile("sfence" ::: "memory");
    barrier();
}

/* Hybrid delay: uses clock_mono_ns if timer is live, otherwise busy pause.
   Replaces the old 300k-iteration busy loop which was inaccurate and blocked
   the scheduler. Mirrors Haiku's snooze() behavior. */
static void xhci_mdelay(uint32_t ms)
{
    if (ms == 0)
        return;
    /* Early boot before clock_init or before IRQs enabled: clock_mono_ns()
       returns 0 and never advances - use busy loop. Also avoid sched_sleep
       before scheduler/IRQs are alive (kernel.c: pci probes before clock_init
       and before hal_cpu_irq_enable). */
    uint64_t start = clock_mono_ns();
    if (start == 0 || apic_get_ticks() == 0) {
        for (uint32_t i = 0; i < ms * 300000u; i++) {
            hal_cpu_pause();
            barrier();
        }
        return;
    }
    uint64_t ns = (uint64_t)ms * 1000000ULL;
    uint64_t deadline = start + ns;
    while (clock_mono_ns() < deadline) {
        /* If scheduler is alive, sleep to let other threads run. */
        if (sched_current() && ms >= 5) {
            uint64_t remain = deadline - clock_mono_ns();
            if (remain > 1000000ULL)
                remain = 1000000ULL;
            sched_sleep_ns(remain);
        } else {
            hal_cpu_pause();
            barrier();
        }
        if (clock_mono_ns() == start) /* clock stalled */
            break;
    }
}

static void __attribute__((unused)) xhci_udelay(uint32_t us)
{
    uint64_t start = clock_mono_ns();
    if (start == 0 || apic_get_ticks() == 0) {
        for (uint32_t i = 0; i < us * 80u; i++) {
            hal_cpu_pause();
            barrier();
        }
        return;
    }
    uint64_t deadline = start + (uint64_t)us * 1000ULL;
    while (clock_mono_ns() < deadline) {
        hal_cpu_pause();
        barrier();
    }
}

static int wait32(volatile void *reg, uint32_t mask, uint32_t value)
{
    for (uint32_t i = 0; i < XHCI_TIMEOUT; i++) {
        if ((rd32(reg) & mask) == value)
            return 0;
        if ((i & 0xFF) == 0)
            barrier();
    }
    return -1;
}

/* Low-level DMA allocation - always UC, optionally DMA32 (<4GB) when
   the controller lacks AC64. The PMM fallback ensures we never hand the HC
   a 64-bit address it cannot decode (AC64=0 => Transaction Error). */
static int dma_alloc_for(struct xhci_controller *c, struct xhci_dma *dma,
                         uint32_t pages)
{
    /* Already allocated (device slot reused): wipe and keep it. */
    if (dma->virt && dma->pages >= pages) {
        memset(dma->virt, 0, (size_t)dma->pages * PAGE_SIZE);
        return 0;
    }
    void *phys = 0;
    int need32 = c && c->need_dma32;
    if (need32) {
        phys = pmm_alloc_frames_dma32(pages);
        if (!phys) {
            printk("xHCI: DMA32 alloc failed for %u pages (AC64=0)\n", pages);
            return -1;
        }
    } else {
        phys = pmm_alloc_frames(pages);
        if (!phys)
            return -1;
        /* If controller needs DMA32 but we didn't know yet (early boot before
           hcc decode), enforce the check eagerly. */
        if ((uint64_t)(uintptr_t)phys + (uint64_t)pages * PAGE_SIZE > 0x100000000ULL) {
            for (int i = 0; i < n_hcs; i++) {
                if (hcs[i].need_dma32) {
                    pmm_free_frames(phys, pages);
                    phys = pmm_alloc_frames_dma32(pages);
                    if (!phys)
                        return -1;
                    break;
                }
            }
        }
    }
    void *virt = vmm_mmap_phys((uint64_t)(uintptr_t)phys, pages,
                               MMU_WRITE);
    if (!virt) {
        pmm_free_frames(phys, pages);
        return -1;
    }
    dma->virt = virt;
    dma->phys = (uint64_t)(uintptr_t)phys;
    dma->pages = pages;
    /* WB coherent memory: x86 DMA is coherent (snooped), so no UC alias
       and no clflush needed.  Just memset to init; wmb() orders before
       doorbells in ring_push/command. */
    memset(virt, 0, (size_t)pages * PAGE_SIZE);
    /* Verify alignment for real HW: HC expects 4-byte min, 64-byte preferred
       for data buffers (cache line) and 64-byte for rings/DCBAA. Page-aligned
       guarantees this. */
    if ((dma->phys & 0x3f) != 0)
        printk("xHCI: WARN phys 0x%lx not 64B aligned\n", (unsigned long)dma->phys);
    return 0;
}

static int dma_alloc(struct xhci_dma *dma, uint32_t pages)
{
    struct xhci_controller *c = cur_hc;
    /* During probe cur_hc is the target controller; after ready, infer from
       any controller that requires DMA32 to stay safe. */
    if (!c) {
        for (int i = 0; i < n_hcs; i++) {
            if (hcs[i].need_dma32) { c = &hcs[i]; break; }
        }
    }
    return dma_alloc_for(c, dma, pages);
}

static int ring_alloc_for(struct xhci_controller *c, struct xhci_ring *ring)
{
    if (dma_alloc_for(c, &ring->dma, 1) < 0)
        return -1;
    ring->trb = (volatile struct xhci_trb *)ring->dma.virt;
    ring->cycle = 1;
    ring->enqueue = 0;
    return 0;
}

static int ring_alloc(struct xhci_ring *ring)
{
    struct xhci_controller *c = cur_hc;
    if (!c) {
        for (int i = 0; i < n_hcs; i++) {
            if (hcs[i].need_dma32) { c = &hcs[i]; break; }
        }
    }
    return ring_alloc_for(c, ring);
}

static uint64_t ring_push(struct xhci_ring *ring, uint64_t parameter,
                          uint32_t status, uint32_t control)
{
    uint16_t index = ring->enqueue;
    volatile struct xhci_trb *trb = &ring->trb[index];
    trb->parameter = parameter;
    trb->status = status;
    barrier();
    trb->control = control | ring->cycle;
    /* WB is coherent on x86: sfence orders before doorbell, no clflush
       needed (the HC snoops the cache). */
    xhci_dma_wmb();
    ring->enqueue++;
    if (ring->enqueue == XHCI_RING_TRBS - 1) {
        /* Link TRB must carry CHAIN so a multi-TRB TD straddling the link
           is seen as one TD by the HC. Cycle bit uses current state, then
           we toggle for the next pass around the ring. */
        volatile struct xhci_trb *link = &ring->trb[ring->enqueue];
        link->parameter = ring->dma.phys;
        link->status = 0;
        barrier();
        link->control = TRB_TYPE(6) | TRB_TC | TRB_CHAIN | ring->cycle;
        xhci_dma_wmb();
        ring->enqueue = 0;
        ring->cycle ^= 1;
    }
    barrier();
    return ring->dma.phys + (uint64_t)index * sizeof(struct xhci_trb);
}

static void legacy_handoff(struct xhci_controller *c, uint32_t hcc)
{
    uint32_t off = ((hcc >> 16) & 0xffffu) * 4u;
    while (off) {
        volatile uint8_t *ext = c->mmio + off;
        uint32_t cap = rd32(ext);
        uint8_t id = (uint8_t)cap;
        uint8_t next = (uint8_t)(cap >> 8);
        if (id == 1) {
            printk("xHCI: BIOS handoff cap at 0x%x val 0x%x\n", off, cap);
            wr32(ext, cap | (1u << 24));
            for (int i = 0; i < 20; i++) {
                xhci_mdelay(50);
                cap = rd32(ext);
                if (!(cap & (1u << 16)))
                    break;
                printk("xHCI: BIOS still owned %d/20\n", i+1);
            }
            if (cap & (1u << 16)) {
                printk("xHCI: BIOS won't release ownership (cap 0x%x)\n", cap);
            } else {
                printk("xHCI: legacy ownership acquired\n");
            }
            /* Force off BIOS owned flag (Haiku: eec & ~BIOSOWNED). */
            wr32(ext, cap & ~(1u << 16));
            /* Clear all SMI enables - some BIOSes freeze if SMIs remain
               armed when interrupts fire (Haiku XHCI_LEGCTLSTS logic). */
            uint32_t ctl = rd32(ext + 4);
            /* Keep only the reserved bits (1-3, 5-12, 17-19), which turns
               every SMI enable off, and clear pending SMI events (29-31,
               write 1 to clear). */
            ctl &= (0x7u << 1) | (0xffu << 5) | (0x7u << 17);
            ctl |= 0x7u << 29;
            wr32(ext + 4, ctl);
            (void)rd32(ext + 4); /* flush */
            printk("xHCI: legacy SMI disabled, ctl=0x%x\n", ctl);
            return;
        }
        if (!next)
            break;
        off += (uint32_t)next * 4u;
    }
    printk("xHCI: no legacy cap found\n");
}

static volatile struct xhci_trb *event_current(struct xhci_controller *c)
{
    volatile struct xhci_trb *event =
        &((volatile struct xhci_trb *)c->event.virt)[c->event_dequeue];
    if ((event->control & TRB_CYCLE) != c->event_cycle)
        return 0;
    return event;
}

static void event_advance(struct xhci_controller *c)
{
    c->event_dequeue++;
    if (c->event_dequeue == XHCI_RING_TRBS) {
        c->event_dequeue = 0;
        c->event_cycle ^= 1;
    }
    volatile uint8_t *ir = c->runtime + 0x20;
    uint64_t erdp = c->event.phys + (uint64_t)c->event_dequeue * sizeof(struct xhci_trb);
    erdp |= (1u << 3); /* EHB: always set on ERDP update (spec 6.4.2.2) */
    wr64(ir + 0x18, erdp);
}

/* Acknowledge xHC interrupt: clear USBSTS EINT and IMAN IP per spec.
   Haiku does WriteOpReg(STS, ReadOpReg(STS)) and IMAN handling. */
static void xhci_ack_irq(struct xhci_controller *c)
{
    /* USBSTS bits are write-1-to-clear: write EINT only, so that host
       system errors and port change flags are not silently wiped. */
    wr32(c->op + 4, 1u << 3);
    /* Clear interrupter pending (IMAN IP bit 0 + IE bit1 stays). */
    volatile uint8_t *ir = c->runtime + 0x20;
    uint32_t iman = rd32(ir);
    wr32(ir, iman | 1u);
}

/* Interrupt handler - called via hal_irq_dispatch for vector 0x30-0x33.
   Only acks and flags; the event ring is drained by the pollers. */
static void xhci_irq_handler(void *ctx, void *frame)
{
    (void)frame;
    struct xhci_controller *c = (struct xhci_controller *)ctx;
    if (!c || !c->ready)
        goto eoi;
    /* Check if this HC actually interrupted (IMAN IP). */
    volatile uint8_t *ir = c->runtime + 0x20;
    uint32_t iman = rd32(ir);
    if (!(iman & 1u)) {
        /* Spurious - but still need EOI. */
        goto eoi;
    }
    xhci_ack_irq(c);
    __atomic_store_n(&c->irq_pending, 1, __ATOMIC_RELEASE);
    /* Wakeup polling: event ring will be drained by transfer_wait/command
       which already calls event_current. No extra work here to keep IRQ fast. */
eoi:
    hal_irq_eoi();
}

static const char *xhci_cc_string(uint8_t cc);

 /* Find a PCI capability by ID. Returns offset or 0 if not found. */
static int pci_find_cap(struct pci_device *pdev, uint8_t cap_id)
{
    uint8_t ptr = pci_read8(pdev->bus, pdev->dev, pdev->func, 0x34);
    while (ptr && ptr != 0xFF) {
        uint8_t id = pci_read8(pdev->bus, pdev->dev, pdev->func, ptr);
        if (id == cap_id)
            return (int)ptr;
        ptr = pci_read8(pdev->bus, pdev->dev, pdev->func, ptr + 1);
    }
    return 0;
}

/* Try to wire legacy pin IRQ via IOAPIC. Returns vector on success or -1. */
static int xhci_setup_irq(struct xhci_controller *c, struct pci_device *pdev)
{
    extern void isr_xhci0(void);
    extern void isr_xhci1(void);
    extern void isr_xhci2(void);
    extern void isr_xhci3(void);
    uintptr_t handlers[4] = { (uintptr_t)isr_xhci0, (uintptr_t)isr_xhci1, (uintptr_t)isr_xhci2, (uintptr_t)isr_xhci3 };
    int idx = -1;
    for (int i = 0; i < n_hcs; i++) {
        if (&hcs[i] == c) { idx = i; break; }
    }
    if (idx < 0 || idx >= 4)
        return -1;
    uint8_t vector = (uint8_t)(0x30 + idx);
    uintptr_t handler = handlers[idx];

    /* Try MSI first */
    int msicap = pci_find_cap(pdev, 0x05);
    if (msicap) {
        uint16_t mc = pci_read16(pdev->bus, pdev->dev, pdev->func, msicap + 2);
        int addr64 = (mc >> 8) & 1u;
        int data_off = addr64 ? msicap + 12 : msicap + 8;
        /* Program MSI: addr = 0xFEE00000 | dest<<12 (xAPIC, CPU 0),
           data = vector. */
        uint32_t msg_addr = 0xFEE00000u | (0u << 12);
        pci_write32(pdev->bus, pdev->dev, pdev->func, msicap + 4, msg_addr);
        if (addr64)
            pci_write32(pdev->bus, pdev->dev, pdev->func, msicap + 8, 0);
        pci_write16(pdev->bus, pdev->dev, pdev->func, data_off, (uint16_t)vector);
        /* Enable MSI */
        pci_write16(pdev->bus, pdev->dev, pdev->func, msicap + 2, (uint16_t)(mc | 1u));
        /* Install IDT gate and register handler */
        idt_set_gate(vector, handler, 0x8E, 0);
        if (hal_irq_register(vector, xhci_irq_handler, c) != 0) {
            printk("xHCI: hal_irq_register failed for MSI vector 0x%x\n", vector);
        } else {
            c->irq_vector = vector;
            c->irq_gsi = 0;
            c->irq_enabled = 1;
            __atomic_store_n(&c->irq_pending, 0, __ATOMIC_RELEASE);
            /* Enable interrupter + HC INTE */
            {
                volatile uint8_t *ir = c->runtime + 0x20;
                wr32(ir, rd32(ir) | (1u << 1)); /* IMAN IE */
                uint32_t cmd = rd32(c->op);
                wr32(c->op, cmd | (1u << 2)); /* USBCMD INTE */
                printk("xHCI: MSI enabled, vector 0x%x\n", vector);
                return vector;
            }
        }
    }

    /* ---- Fall back to legacy INTx via IOAPIC ---- */
    uint8_t pin_irq = pdev->irq;
    if (pin_irq == 0 || pin_irq == 0xFF) {
        printk("xHCI: no legacy IRQ for MSI fallback (irq=%u) - polling only\n", pin_irq);
        return -1;
    }
    uint32_t gsi = pin_irq;
    uint16_t flags = 0;
    if (acpi_iso_lookup(pin_irq, &gsi, &flags) != 0) {
        printk("xHCI: acpi_iso_lookup failed for irq %u, using gsi %u\n", pin_irq, gsi);
    }
    /* Install IDT gate */
    idt_set_gate(vector, handler, 0x8E, 0);
    /* Register HAL handler */
    if (hal_irq_register(vector, xhci_irq_handler, c) != 0) {
        printk("xHCI: hal_irq_register failed for vector 0x%x\n", vector);
        return -1;
    }
    /* Route GSI -> vector via IOAPIC (unmasked). */
    hal_irq_route((int)gsi, vector, 0);
    c->irq_vector = vector;
    c->irq_gsi = (uint8_t)gsi;
    c->irq_enabled = 1;
    __atomic_store_n(&c->irq_pending, 0, __ATOMIC_RELEASE);
    /* Now enable interrupter and HC INTE */
    {
        volatile uint8_t *ir = c->runtime + 0x20;
        wr32(ir, rd32(ir) | (1u << 1)); /* IMAN IE */
        uint32_t cmd = rd32(c->op);
        wr32(c->op, cmd | (1u << 2)); /* USBCMD INTE */
        printk("xHCI: IRQ enabled for controller %d\n", idx);
    }
    printk("xHCI: IRQ routed GSI %u -> vector 0x%x (pin irq %u) handler 0x%lx\n",
           gsi, vector, pin_irq, (unsigned long)handler);
    return vector;
}

static void handle_hid_event_inline(volatile struct xhci_trb *event);

static int command_unlocked(struct xhci_controller *c, uint64_t parameter,
                            uint32_t control, uint8_t *slot_out, int quiet)
{
    uint16_t index = c->cmd_enqueue;
    volatile struct xhci_trb *trb =
        &((volatile struct xhci_trb *)c->command.virt)[index];
    uint64_t command_phys = c->command.phys +
                            (uint64_t)index * sizeof(struct xhci_trb);
    trb->parameter = parameter;
    trb->status = 0;
    barrier();
    uint32_t trb_ctrl = control | c->cmd_cycle;
    trb->control = trb_ctrl;
    xhci_clflush_range((void *)trb, sizeof(*trb));
    xhci_dma_wmb();
    c->cmd_enqueue++;
    if (c->cmd_enqueue == XHCI_RING_TRBS - 1) {
        volatile struct xhci_trb *link =
            &((volatile struct xhci_trb *)c->command.virt)[c->cmd_enqueue];
        link->parameter = c->command.phys;
        link->status = 0;
        barrier();
        link->control = TRB_TYPE(6) | TRB_TC | c->cmd_cycle;
        xhci_clflush_range((void *)link, sizeof(*link));
        xhci_dma_wmb();
        c->cmd_enqueue = 0;
        c->cmd_cycle ^= 1;
    }
    barrier();
    xhci_dma_wmb();
    c->doorbell[0] = 0;

    uint64_t start = clock_mono_ns();
    int clock_live = (start != 0 && apic_get_ticks() != 0);
    uint64_t deadline = clock_live ? start + 1000ULL * 1000000ULL : 0; /* 1s */
    for (uint64_t guard = 0; guard < XHCI_GUARD_MAX; guard++) {
        volatile struct xhci_trb *event = event_current(c);
        if (!event) {
            if (clock_live && clock_mono_ns() > deadline)
                break;
            if ((guard & 0xFF) == 0) {
                hal_cpu_pause();
                if (c->irq_enabled &&
                    __atomic_exchange_n(&c->irq_pending, 0, __ATOMIC_ACQ_REL)) {
                    xhci_ack_irq(c);
                }
            }
            continue;
        }
        uint32_t type = (event->control >> 10) & 0x3f;
        uint64_t pointer = event->parameter & ~0xfULL;
        uint8_t completion = (uint8_t)(event->status >> 24);
        uint8_t slot = (uint8_t)(event->control >> 24);
        /* Ack IRQ if pending */
        if (c->irq_enabled) {
            xhci_ack_irq(c);
            __atomic_store_n(&c->irq_pending, 0, __ATOMIC_RELEASE);
        }
        /* Transfer events arriving during a command wait must not be
           silently discarded: HID completions are dispatched inline
           (their recovery is deferred to poll context, see hid_complete),
           everything else is consumed as before. */
        if (type == 32)
            handle_hid_event_inline(event);
        event_advance(c);
        if (type == 33 && pointer == command_phys) {
            if (completion != 1 && !quiet)
                printk("xHCI: command failed type=%u cc=%u (%s) slot=%u param=0x%lx\n",
                       (unsigned)((control >> 10) & 0x3fu),
                       completion, xhci_cc_string(completion), slot, (unsigned long)pointer);
            if (slot_out)
                *slot_out = slot;
            return completion == 1 ? 0 : -(int)completion;
        }
        /* Other events are ignored. The deadline is absolute: unrelated
           events (e.g. HID completions on the same controller) must not
           extend it, or a wedged command could wait unboundedly. */
    }
    if (!quiet)
        printk("xHCI: command timeout phys 0x%lx (no completion within 1s)\n",
               (unsigned long)command_phys);
    return -255;
}

/* Locking wrappers: the controller mutex guarantees a single drainer of
   the shared event ring and command ring at any time (recursive, so
   callers already holding it can issue commands). */
static int command(struct xhci_controller *c, uint64_t parameter,
                   uint32_t control, uint8_t *slot_out)
{
    xhci_mutex_lock(&c->mutex);
    int rc = command_unlocked(c, parameter, control, slot_out, 0);
    xhci_mutex_unlock(&c->mutex);
    return rc;
}

static int command_quiet(struct xhci_controller *c, uint64_t parameter,
                         uint32_t control, uint8_t *slot_out)
{
    xhci_mutex_lock(&c->mutex);
    int rc = command_unlocked(c, parameter, control, slot_out, 1);
    xhci_mutex_unlock(&c->mutex);
    return rc;
}

static void handle_hid_event_inline(volatile struct xhci_trb *event);

static int transfer_wait_unlocked(struct xhci_device *dev, uint64_t wanted,
                                  uint32_t *residual)
{
    struct xhci_controller *c = dev->ctrl;
    if (!c) c = cur_hc;
    
    uint64_t start = clock_mono_ns();
    uint64_t deadline = 0;
    if (start != 0 && apic_get_ticks() != 0)
        deadline = start + (uint64_t)(dev->wait_ms ? dev->wait_ms : 5000) *
                   1000000ULL;
    /* Loop until the wall-clock deadline, not an iteration count: 20M
       iterations take well under 5s on bare metal, so the old guard timed
       out transfers (e.g. MSC TEST UNIT READY while a flash device is
       still spinning up) that would have completed in time. */
    for (uint64_t guard = 0; guard < XHCI_GUARD_MAX; guard++) {
        volatile struct xhci_trb *event = event_current(c);
        if (!event) {
            if (deadline != 0 && clock_mono_ns() > deadline)
                break;
            if ((guard & 0xFF) == 0) {
                hal_cpu_pause();
                if (c->irq_enabled &&
                    __atomic_exchange_n(&c->irq_pending, 0, __ATOMIC_ACQ_REL)) {
                    xhci_ack_irq(c);
                }
            }
            continue;
        }
        uint32_t type = (event->control >> 10) & 0x3f;
        uint64_t pointer = event->parameter & ~0xfULL;
        uint8_t completion = (uint8_t)(event->status >> 24);
        uint8_t slot = (uint8_t)(event->control >> 24);
        uint32_t remain = event->status & 0xffffffu;
        if (c->irq_enabled) {
            xhci_ack_irq(c);
            __atomic_store_n(&c->irq_pending, 0, __ATOMIC_RELEASE);
        }
        /* HID interrupt completions may arrive while we are waiting for a
           bulk or control transfer. Handle them inline so they are not lost
           and the interrupt ring stays primed. */
        if (type == 32) {
            int is_hid = 0;
            for (uint8_t i = 0; i < c->max_ports; i++) {
                struct xhci_device *hd = &c->devices[i];
                if (hd->active && hd->dev_type == DEV_TYPE_HID && hd->slot == slot &&
                    ((hd->pending && hd->pending_trb == pointer) ||
                     (hd->protocol2 && hd->pending2 && hd->pending_trb2 == pointer))) {
                    is_hid = 1;
                    break;
                }
            }
            if (is_hid) {
                /* Dispatched inline, but does not extend the deadline:
                   absolute, see command_unlocked. */
                handle_hid_event_inline(event);
                event_advance(c);
                continue;
            }
        }
        /* An EP0 error event points at the Setup or Data TRB, not at the
           Status TRB we wait for. */
        int ep0_error = ((event->control >> 16) & 0x1f) == 1 &&
                        completion != 1 && completion != 13;
        if (type == 32 && slot == dev->slot && (pointer == wanted || ep0_error)) {
            if (residual)
                /* On Success (cc==1) ignore the event residual unless
                   XHCI_TRUST_TX_LENGTH is set; some HCs report garbage
                   there and we'd drop data/keyboard reports. */
                *residual = (completion == 1 && !XHCI_TRUST_TX_LENGTH) ?
                            0 : remain;
            event_advance(c);
            if (completion == 6) {
                printk("xHCI: transfer stalled slot %u (%s)\n", slot, xhci_cc_string(completion));
            }
            return (completion == 1 || completion == 13) ? 0 : -(int)completion;
        }
        /* Unexpected/late transfer event (typically the completion of a
           TD abandoned by endpoint recovery, raced with the Stop). Benign:
           consume silently after the first few per controller. */
        if (type == 32 && c->unexpected_events++ < 4) {
            printk("xHCI: unexpected transfer cc=%u (%s) slot %u ptr 0x%lx wanted 0x%lx\n",
                   completion, xhci_cc_string(completion), slot, (unsigned long)pointer, (unsigned long)wanted);
        }
        event_advance(c);
    }
    printk("xHCI: transfer timeout wanted 0x%lx dev slot %u\n", (unsigned long)wanted, dev->slot);
    return -255;
}

static int transfer_wait(struct xhci_device *dev, uint64_t wanted,
                         uint32_t *residual)
{
    struct xhci_controller *c = dev->ctrl ? dev->ctrl : cur_hc;
    if (!c)
        return transfer_wait_unlocked(dev, wanted, residual);
    xhci_mutex_lock(&c->mutex);
    int rc = transfer_wait_unlocked(dev, wanted, residual);
    xhci_mutex_unlock(&c->mutex);
    return rc;
}

static uint64_t setup_value(uint8_t request_type, uint8_t request,
                            uint16_t value, uint16_t index, uint16_t length)
{
    return (uint64_t)request_type | ((uint64_t)request << 8) |
           ((uint64_t)value << 16) | ((uint64_t)index << 32) |
           ((uint64_t)length << 48);
}

static int stop_endpoint(struct xhci_device *dev, uint8_t ep_num, int is_in);
static int reset_endpoint(struct xhci_device *dev, uint8_t ep_num, int is_in);
static int set_tr_dequeue_ptr(struct xhci_device *dev, uint8_t ep_num, int is_in,
                              uint64_t dequeue_ptr);

static int control_transfer(struct xhci_device *dev, uint8_t request_type,
                            uint8_t request, uint16_t value, uint16_t index,
                            void *data, uint16_t length)
{
    int input = (request_type & 0x80) != 0;
    uint32_t trt = length ? (input ? 3u : 2u) : 0u;
    if (dev->ep0_data.phys + length > 0xFFFFFFFFULL) {
        printk("xHCI: control DMA beyond 32-bit (phys 0x%lx len %u)\n",
               (unsigned long)dev->ep0_data.phys, length);
        return -1;
    }
    if (dev->ep0_data.phys & 0x3) {
        printk("xHCI: control DMA misalignment phys 0x%lx\n",
               (unsigned long)dev->ep0_data.phys);
        return -1;
    }
    /* Control transfer TRB chain: Spec requires NO Data Stage when wLength==0.
       Real Intel/AMD HCs throw Transaction Error if an empty Data TRB is
       inserted (QEMU swallows it). So we strictly skip Data Stage for length==0
       and set TRT=0, Status DIR=IN. */
    if (length == 0 && trt != 0) {
        printk("xHCI: WARN control wLength 0 but TRT %u\n", trt);
        trt = 0;
    }
    /* Serialize the whole SETUP/DATA/STATUS sequence on this controller:
       another thread's TRBs must not interleave into the EP0 ring. */
    struct xhci_controller *c = dev->ctrl ? dev->ctrl : cur_hc;
    if (c)
        xhci_mutex_lock(&c->mutex);

    ring_push(&dev->ep0, setup_value(request_type, request, value, index, length),
              8, TRB_TYPE(2) | (1u << 6) | (trt << 16));
    if (length) {
        if (!input && data) {
            memcpy(dev->ep0_data.virt, data, length);
        } else if (input) {
            /* Buffer will be invalidated by DMA snoop on x86 WB. */
        }
        /* Data Stage: DIR only, no CHAIN. */
        ring_push(&dev->ep0, dev->ep0_data.phys, length,
                  TRB_TYPE(3) | (input ? TRB_DIR_IN : 0u));
    } else {
        /* No Data Stage - ensure we do not accidentally emit one. */
    }
    /* Status Stage - IOC | DIR, no CHAIN/ENT. */
    uint64_t status = ring_push(&dev->ep0, 0, 0, TRB_TYPE(4) | TRB_IOC |
                                ((!length || !input) ? TRB_DIR_IN : 0));
    xhci_dma_wmb();
    c->doorbell[dev->slot] = 1;
    int result = transfer_wait(dev, status, 0);
    /* A halted EP0 needs a reset, a timed out one a stop, and both need the
       abandoned TD skipped, or every later control transfer fails. */
    if (XHCI_CC_HALTS(-result) || result == -255) {
        if (result == -255)
            stop_endpoint(dev, 0, 1);
        else
            reset_endpoint(dev, 0, 1);
        set_tr_dequeue_ptr(dev, 0, 1,
                           (dev->ep0.dma.phys +
                            (uint64_t)dev->ep0.enqueue * sizeof(struct xhci_trb)) |
                           ((uint64_t)dev->ep0.cycle & 1u));
    }
    if (result == 0 && length && input && data)
        memcpy(data, dev->ep0_data.virt, length);
    if (c)
        xhci_mutex_unlock(&c->mutex);
    return result;
}

static uint32_t *input_context(struct xhci_device *dev, unsigned index)
{
    struct xhci_controller *c = dev->ctrl ? dev->ctrl : cur_hc;
    /* Every Input Context entry, including the Input Control Context at
       index 0, consumes context_size bytes: with CSZ=1 the ICC is 64 bytes
       (32..63 RsvdZ) and the Slot Context starts at 0x40 (spec 6.2.5). */
    return (uint32_t *)((uint8_t *)dev->input_ctx.virt + (size_t)index * c->context_size);
}

static void fill_slot_context(struct xhci_device *dev, uint8_t entries)
{
    uint32_t *slot = input_context(dev, 1);
    slot[0] = ((uint32_t)dev->speed << 20) | ((uint32_t)entries << 27);
    slot[1] = (uint32_t)dev->port << 16;
}

static void fill_endpoint_context(uint32_t *ep, struct xhci_ring *ring,
                                  uint8_t type, uint16_t max_packet,
                                  uint8_t interval, uint16_t average,
                                  uint8_t max_burst)
{
    ep[0] = (uint32_t)interval << 16;

    /* DW1: CErr bits 2:1 (3 = three retries; 0 for isoch, spec 4.8.2),
       EP Type bits 5:3 (Table 6-9). Shifting type by 4 instead puts
       Control (4) on the reserved bit 6 and decodes as Not Valid. */
    uint32_t cerr = (type == XHCI_EP_TYPE_ISOC_OUT || type == XHCI_EP_TYPE_ISOC_IN) ? 0u : 3u;
    ep[1] = (cerr << 1) |
            (((uint32_t)type & 0x7u) << 3) |
            ((uint32_t)max_burst << 8) |
            ((uint32_t)max_packet << 16);
    uint64_t dequeue = ring->dma.phys | ((uint64_t)ring->cycle & 1u);
    ep[2] = (uint32_t)dequeue;
    ep[3] = (uint32_t)(dequeue >> 32);
    ep[4] = average;
}

/* Interval conversion helpers
   xHCI Interval field is 2^(Interval)*125us. bInterval encoding differs per
   speed: FS/LS interrupt frames vs HS/SS microframe exponent. Getting this
   wrong makes the HC poll far too fast (Transaction Error) or reject the
   Configure Endpoint with Parameter Error. */
static inline unsigned int xhci_fls(unsigned int x)
{
    if (x == 0) return 0;
    return 32u - (unsigned int)__builtin_clz(x);
}

static inline unsigned int xhci_clamp(unsigned int v, unsigned int lo,
                                      unsigned int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static unsigned int xhci_microframes_to_exponent(unsigned int desc_interval,
                                                unsigned int min_exp,
                                                unsigned int max_exp)
{
    unsigned int interval = xhci_fls(desc_interval) - 1;
    interval = xhci_clamp(interval, min_exp, max_exp);
    return interval;
}

static unsigned int xhci_parse_frame_interval(uint8_t bInterval)
{
    /* FS/LS interrupt/isoc: bInterval in frames (1-255), convert to
       microframes exponent: Interval = fls(bInterval*8)-1, clamped 3..10
       (1 frame = 8 uframes = 2^3). */
    if (bInterval == 0) return 0;
    return xhci_microframes_to_exponent((unsigned int)bInterval * 8, 3, 10);
}

static unsigned int xhci_parse_exponent_interval(uint8_t bInterval, uint8_t speed)
{
    /* HS/SS interrupt/isoc: bInterval is exponent 1..16, Interval = clamp-1.
       For FS isoc, spec adds 3 (frame->uframe). */
    unsigned int interval = xhci_clamp((unsigned int)bInterval, 1, 16) - 1;
    if (speed == 1) /* Full Speed isoc special case (not used for HID int) */
        interval += 3;
    return interval;
}

static unsigned int xhci_get_interrupt_interval(uint8_t bInterval, uint8_t speed)
{
    /* speed encoding from PORTSC: 1=FS,2=LS,3=HS,4=SS,5=SSP */
    switch (speed) {
        case 3: /* High Speed */
        case 4: /* SuperSpeed */
        case 5: /* SuperSpeed+ */
            return xhci_parse_exponent_interval(bInterval, speed);
        case 1: /* Full Speed */
        case 2: /* Low Speed */
        default:
            return xhci_parse_frame_interval(bInterval);
    }
}

static int reset_port(struct xhci_controller *c, uint8_t port, uint8_t *speed)
{
    volatile uint8_t *portsc = c->op + 0x400 + (uint32_t)(port - 1) * 0x10;
    uint32_t value = rd32(portsc);
    if (!(value & PORTSC_CCS))
        return -1;
    /* Ensure Port Power is on (PP) - real HW needs 20ms after power */
    if (!(value & PORTSC_PP)) {
        wr32(portsc, portsc_neutral(value) | PORTSC_PP);
        xhci_mdelay(20);
        value = rd32(portsc);
        if (!(value & PORTSC_CCS))
            return -1;
    }
    uint32_t before = value;
    uint8_t speed_before = (uint8_t)((value >> 10) & 0xf);
    uint32_t pls = (uint32_t)((value & PORTSC_PLS_MASK) >> 5);
    uint32_t neutral = portsc_neutral(value);
    if (speed_before >= 4) {
        /* USB3.x: hot reset (PR) for healthy SS ports (PLS=U0).
           Warm reset (WPR) only when PLS is Inactive or Compliance
           (XHCI_COMP_MODE_QUIRK). */
        if (pls == 0) { /* U0 */
            wr32(portsc, neutral | PORTSC_PR);
            if (wait32(portsc, PORTSC_PR, 0) < 0) {
                value = rd32(portsc);
                printk("xHCI: port %u hot reset PR timeout sc=0x%x before=0x%x\n",
                       port, value, before);
                return -1;
            }
        } else {
            wr32(portsc, neutral | PORTSC_WPR);
            if (wait32(portsc, PORTSC_WRC, PORTSC_WRC) < 0) {
                value = rd32(portsc);
                printk("xHCI: port %u warm reset WRC timeout sc=0x%x before=0x%x\n",
                       port, value, before);
                return -1;
            }
        }
        /* Wait for link training: PLS must reach U0 and PED must be set.
           Link retraining after WPR can take longer than 100 ms on real HW. */
        int link_up = 0;
        for (int i = 0; i < 100; i++) {
            xhci_mdelay(10);
            value = rd32(portsc);
            if ((value & PORTSC_PLS_MASK) == PORTSC_PLS_U0 &&
                (value & PORTSC_PED)) {
                link_up = 1;
                break;
            }
        }
        if (!link_up) {
            printk("xHCI: port %u link did not reach U0/PED sc=0x%x\n",
                   port, value);
            return -1;
        }
    } else {
        /* USB2: hot reset */
        wr32(portsc, neutral | PORTSC_PR);
        if (wait32(portsc, PORTSC_PR, 0) < 0) {
            value = rd32(portsc);
            printk("xHCI: port %u reset PR timeout sc=0x%x before=0x%x\n",
                   port, value, before);
            return -1;
        }
        if (wait32(portsc, PORTSC_PED, PORTSC_PED) < 0) {
            value = rd32(portsc);
            printk("xHCI: port %u reset PED timeout sc=0x%x before=0x%x\n",
                   port, value, before);
            return -1;
        }
    }
    xhci_mdelay(200); /* USB spec: 200ms reset recovery for real HW */
    value = rd32(portsc);
    *speed = (uint8_t)((value >> 10) & 0xf);
    /* Clear change bits without clobbering PP or other RWS/RO bits */
    wr32(portsc, portsc_neutral(value) | (value & PORTSC_CHANGE_MASK));
    xhci_mdelay(50);
    printk("xHCI: port %u reset done sc=0x%x speed=%u pls=%u\n",
           port, value, *speed, pls);
    return 0;
}

static int disable_slot(struct xhci_controller *c, uint8_t slot)
{
    return command(c, 0, TRB_TYPE(10) | ((uint32_t)slot << 24), 0);
}

static int evaluate_context(struct xhci_device *dev, uint8_t slot)
{
    struct xhci_controller *c = dev->ctrl ? dev->ctrl : cur_hc;
    return command(c, dev->input_ctx.phys, TRB_TYPE(13) | ((uint32_t)slot << 24), 0);
}

static int stop_endpoint(struct xhci_device *dev, uint8_t ep_num, int is_in)
{
    struct xhci_controller *c = dev->ctrl ? dev->ctrl : cur_hc;
    uint8_t dci = (uint8_t)(ep_num * 2 + (is_in ? 1 : 0));
    /* Spec encodes EP ID in bits 16-20 for Stop/Reset, slot in 24-31 */
    uint32_t ctrl = TRB_TYPE(15) | ((uint32_t)dev->slot << 24) | ((uint32_t)dci << 16);
    /* Raw result: cc=19 here just means the endpoint was already Halted
       (stall path) rather than Running; callers proceed regardless. */
    return command_quiet(c, 0, ctrl, 0);
}

static int reset_endpoint(struct xhci_device *dev, uint8_t ep_num, int is_in)
{
    struct xhci_controller *c = dev->ctrl ? dev->ctrl : cur_hc;
    uint8_t dci = (uint8_t)(ep_num * 2 + (is_in ? 1 : 0));
    uint32_t ctrl = TRB_TYPE(14) | ((uint32_t)dev->slot << 24) | ((uint32_t)dci << 16);
    return command_quiet(c, 0, ctrl, 0);
}

/* Set TR Dequeue Pointer (cmd type 16): tells the HC where to restart after
   a stall. dequeue_ptr must include the cycle bit (bit 0). */
static int set_tr_dequeue_ptr(struct xhci_device *dev, uint8_t ep_num, int is_in,
                               uint64_t dequeue_ptr)
{
    struct xhci_controller *c = dev->ctrl ? dev->ctrl : cur_hc;
    uint8_t dci = (uint8_t)(ep_num * 2 + (is_in ? 1 : 0));
    uint32_t ctrl = TRB_TYPE(16) | ((uint32_t)dev->slot << 24) | ((uint32_t)dci << 16);
    /* dequeue_ptr bit0 is the ring cycle at that position, set by the
       caller from ring->cycle. Forcing it to 1 programs the wrong phase
       once the ring has wrapped (cycle==0) and wedges the endpoint. */
    return command_quiet(c, dequeue_ptr, ctrl, 0);
}

/* CLEAR_FEATURE(ENDPOINT_HALT) to the device for a specific endpoint address. */
static int clear_feature_endpoint_halt(struct xhci_device *dev,
                                        uint8_t ep_num, int is_in)
{
    uint8_t ep_addr = (uint8_t)(ep_num | (is_in ? 0x80 : 0x00));
    return control_transfer(dev, 0x02, 0x01, 0x0000, ep_addr, 0, 0);
}

static const char *xhci_cc_string(uint8_t cc)
{
    switch (cc) {
        case 1:  return "Success";
        case 2:  return "Data Buffer Error";
        case 3:  return "Babble";
        case 4:  return "USB Transaction Error";
        case 5:  return "TRB Error";
        case 6:  return "Stall";
        case 7:  return "Resource Error";
        case 8:  return "Bandwidth Error";
        case 9:  return "No Slots";
        case 10: return "Invalid Stream";
        case 11: return "Slot Not Enabled";
        case 12: return "Endpoint Not Enabled";
        case 13: return "Short Packet";
        case 14: return "Ring Underrun";
        case 15: return "Ring Overrun";
        case 17: return "Parameter Error";
        case 18: return "Bandwidth Overrun";
        case 19: return "Context State Error";
        case 22: return "Event Ring Full";
        case 24: return "Halted";
        default: return "Unknown";
    }
}

static int address_device(struct xhci_device *dev)
{
    if (!dev->ctrl) dev->ctrl = cur_hc;
    struct xhci_controller *c = dev->ctrl;
    if (ring_alloc_for(c, &dev->ep0) < 0 || dma_alloc_for(c, &dev->input_ctx, 1) < 0 ||
        dma_alloc_for(c, &dev->device_ctx, 1) < 0 || dma_alloc_for(c, &dev->ep0_data, 1) < 0) {
        printk("xHCI: port %u dma/ring alloc failed\n", dev->port);
        return -1;
    }
    if ((dev->input_ctx.phys & 0x3f) || (dev->device_ctx.phys & 0x3f) || (dev->ep0_data.phys & 0x3))
        printk("xHCI: WARN port %u DMA phys misaligned in %lx/%lx/%lx\n",
               dev->port, (unsigned long)dev->input_ctx.phys,
               (unsigned long)dev->device_ctx.phys, (unsigned long)dev->ep0_data.phys);
    uint16_t mps = (dev->speed >= 4) ? 512 : (dev->speed == 3 ? 64 : 8);
    uint8_t slot = 0;
    int rc = command(c, 0, TRB_TYPE(9), &slot);
    if (rc < 0 || slot == 0) {
        printk("xHCI: port %u Enable Slot failed rc=%d slot=%u\n", dev->port, rc, slot);
        return -1;
    }
    dev->slot = slot;
    ((uint64_t *)c->dcbaa.virt)[slot] = dev->device_ctx.phys;
    xhci_clflush_range(&((uint64_t *)c->dcbaa.virt)[slot], 8);
    xhci_clflush_range(dev->device_ctx.virt, PAGE_SIZE);
    memset(dev->input_ctx.virt, 0, PAGE_SIZE);
    uint32_t *control = input_context(dev, 0);
    control[1] = 3;
    fill_slot_context(dev, 1);
    fill_endpoint_context(input_context(dev, 2), &dev->ep0, XHCI_EP_TYPE_CONTROL, mps, 0, 8, 0);
    xhci_clflush_range(dev->input_ctx.virt, PAGE_SIZE);
    barrier();
    printk("xHCI: ADDR port %u slot %u mps %u\n", dev->port, slot, mps);
    rc = command(c, dev->input_ctx.phys, TRB_TYPE(11) |
                         ((uint32_t)slot << 24), 0);
    if (rc < 0) {
        printk("xHCI: port %u Address Device failed rc=%d mps=%u cc=%d\n", dev->port, rc, mps, -rc);
        disable_slot(c, slot);
        dev->slot = 0;
        ((uint64_t *)c->dcbaa.virt)[slot] = 0;
        return rc;
    }

    xhci_mdelay(10);
    uint8_t descriptor[8];
    rc = control_transfer(dev, 0x80, 6, 0x0100, 0,
                            descriptor, sizeof(descriptor));
    if (rc < 0) {
        printk("xHCI: port %u GET_DESCRIPTOR(8) failed rc=%d\n", dev->port, rc);
        disable_slot(c, slot);
        dev->slot = 0;
        ((uint64_t *)c->dcbaa.virt)[slot] = 0;
        return rc;
    }
    uint8_t bMaxPacket = descriptor[7];
    uint16_t actual = (dev->speed >= 4) ? (uint16_t)(1u << bMaxPacket) : (uint16_t)bMaxPacket;
    if (actual != mps) {
        printk("xHCI: port %u EP0 MPS %u -> %u from descriptor (raw %u speed %u)\n", dev->port, mps, actual, bMaxPacket, dev->speed);
        if (actual == 0 || actual > 512) {
            printk("xHCI: port %u invalid MPS %u\n", dev->port, actual);
        } else if (actual != mps) {
            /* Evaluate Context to update EP0 MPS without re-addressing.
               Haiku does ConfigureEndpoint/EvaluateContext with input context
               containing new EP0 MaxPacket. */
            memset(dev->input_ctx.virt, 0, PAGE_SIZE);
            uint32_t *ctrl = input_context(dev, 0);
            ctrl[0] = 0;
            ctrl[1] = (1u << 1); /* Add EP0 context (DCI=1) */
            fill_slot_context(dev, 1);
            fill_endpoint_context(input_context(dev, 2), &dev->ep0, XHCI_EP_TYPE_CONTROL,
                                  actual, 0, 8, 0);
            xhci_clflush_range(dev->input_ctx.virt, PAGE_SIZE);
            barrier();
            int erc = evaluate_context(dev, dev->slot);
            if (erc == 0) {
                printk("xHCI: port %u EvaluateContext MPS %u success\n", dev->port, actual);
                mps = actual;
            } else {
                printk("xHCI: port %u EvaluateContext MPS %u failed rc=%d (%s)\n",
                       dev->port, actual, erc, xhci_cc_string((uint8_t)-erc));
                if (actual == 8 || actual == 16 || actual == 32 || actual == 64) {
                    /* Non-critical: keep original mps for now, but log */
                }
            }
        }
    }
    return 0;
}

/* Collect up to two boot-protocol HID interfaces (keyboard and/or mouse on
   composite devices): first into the primary fields, second into the *_2
   fields. Returns the count found (0 = none). */
static int find_boot_interfaces(struct xhci_device *dev, const uint8_t *cfg,
                                uint16_t length)
{
    uint8_t interface = 0xff;
    uint8_t protocol = 0;
    int found = 0;
    uint16_t desc_len = 0;
    for (uint16_t off = 0; off + 2 <= length && cfg[off] >= 2;
         off += cfg[off]) {
        if (off + cfg[off] > length)
            break;
        if (cfg[off + 1] == 4 && cfg[off] >= 9) {
            interface = 0xff;
            desc_len = 0;
            if (cfg[off + 5] == 3 && cfg[off + 6] == 1 &&
                (cfg[off + 7] == 1 || cfg[off + 7] == 2)) {
                interface = cfg[off + 2];
                protocol = cfg[off + 7];
            }
        } else if (cfg[off + 1] == 0x21 && cfg[off] >= 9 && interface != 0xff &&
                   cfg[off + 6] == 0x22) {
            /* HID descriptor: length of the report descriptor. */
            desc_len = (uint16_t)(cfg[off + 7] | ((uint16_t)cfg[off + 8] << 8));
        } else if (cfg[off + 1] == 5 && cfg[off] >= 7 && interface != 0xff &&
                   (cfg[off + 2] & 0x80) && (cfg[off + 3] & 3) == 3) {
            uint8_t ep = cfg[off + 2] & 0xf;
            uint16_t mps = (uint16_t)(cfg[off + 4] |
                                      ((uint16_t)cfg[off + 5] << 8)) & 0x7ff;
            if (!ep || !mps)
                continue;
            if (found == 0) {
                dev->interface = interface;
                dev->protocol = protocol;
                dev->endpoint = ep;
                dev->max_packet = mps;
                dev->interval = cfg[off + 6];
            } else if (found == 1) {
                dev->interface2 = interface;
                dev->protocol2 = protocol;
                dev->endpoint2 = ep;
                dev->max_packet2 = mps;
                dev->interval2 = cfg[off + 6];
            }
            if (found < 2)
                dev->report_desc_len[found] = desc_len;
            found++;
            interface = 0xff;   /* one IN endpoint per interface */
        }
    }
    return found;
}

static int find_mass_storage_interface(struct xhci_device *dev, const uint8_t *cfg,
                                       uint16_t length)
{
    uint8_t interface = 0xff;
    uint8_t bulk_in = 0, bulk_out = 0;
    uint16_t bulk_in_mps = 0, bulk_out_mps = 0;
    for (uint16_t off = 0; off + 2 <= length && cfg[off] >= 2; off += cfg[off]) {
        if (off + cfg[off] > length)
            break;
        if (cfg[off + 1] == 4 && cfg[off] >= 9) {
            uint8_t cls = cfg[off + 5];
            uint8_t sub = cfg[off + 6];
            uint8_t proto = cfg[off + 7];
            if (cls == 0x08 && sub == 0x06 && proto == 0x50) {
                interface = cfg[off + 2];
                bulk_in = 0;
                bulk_out = 0;
                bulk_in_mps = 0;
                bulk_out_mps = 0;
            } else {
                interface = 0xff;
            }
        } else if (cfg[off + 1] == 5 && cfg[off] >= 7 && interface != 0xff) {
            uint8_t ep_addr = cfg[off + 2];
            uint8_t attr = cfg[off + 3];
            if ((attr & 3) == 2) { /* Bulk */
                uint16_t mps = (uint16_t)(cfg[off + 4] | ((uint16_t)cfg[off + 5] << 8)) & 0x7ff;
                if (ep_addr & 0x80) {
                    bulk_in = ep_addr & 0xf;
                    bulk_in_mps = mps;
                } else {
                    bulk_out = ep_addr & 0xf;
                    bulk_out_mps = mps;
                }
                if (bulk_in && bulk_out) {
                    dev->interface = interface;
                    dev->bulk_in_ep = bulk_in;
                    dev->bulk_out_ep = bulk_out;
                    dev->bulk_in_mps = bulk_in_mps ? bulk_in_mps : 512;
                    dev->bulk_out_mps = bulk_out_mps ? bulk_out_mps : 512;
                    return 0;
                }
            }
        }
    }
    return -1;
}

/* ---- Bulk helpers ---- */
/* Halt and re-arm a bulk endpoint after a stall or a wait timeout. On
   timeout the TRB may still be pending on the ring; without this the next
   retry queues behind it and its late completion event is discarded as
   "unexpected", so every retry times out the same way.
   Sequence (xHCI spec 4.11/4.12, mirroring Linux): Stop Endpoint, then
   Reset Endpoint only has an effect on a Halted endpoint (on a merely
   Stopped one it returns Context State Error cc=19 — expected on the
   timeout path, not a reason to skip the rest), then Set TR Dequeue
   Pointer past the abandoned TD. The previous order gated Set-Dequeue on
   Reset succeeding, which wedged timeout recovery permanently: endpoint
   stuck Stopped, every following transfer timed out as well. */
static void bulk_endpoint_recover(struct xhci_device *dev, struct xhci_ring *ring,
                                  uint8_t ep_num, int is_in, int was_stall)
{
    /* Some HCs (ASMedia/AMD/NEC errata, see Linux stop-ep handling) fail
       Stop/SetDeq with Context State Error when the endpoint state changes
       underneath the command (late restart races). Retry the whole
       Stop→Reset→SetDeq sequence a few times before giving up. */
    int s = -999, r = 0, sr = -999;
    for (int attempt = 0; attempt < 3; attempt++) {
        s = stop_endpoint(dev, ep_num, is_in);
        /* Reset Endpoint only has an effect on a Halted endpoint; on a
           merely Stopped one (plain timeout) it returns Context State
           Error cc=19 by spec. Issuing it there only spams the log. */
        r = was_stall ? reset_endpoint(dev, ep_num, is_in) : 0;
        /* Set TR dequeue pointer to current enqueue, skipping the
           stalled/timed-out TRB. Cycle bit = ring->cycle. Valid once the
           endpoint is Stopped (stop succeeded or reset cleared a halt). */
        uint64_t dq = ring->dma.phys +
                      (uint64_t)ring->enqueue * sizeof(struct xhci_trb);
        dq |= (uint64_t)ring->cycle & 1u;
        sr = set_tr_dequeue_ptr(dev, ep_num, is_in, dq);
        if (sr == 0)
            break;
        xhci_mdelay(10);
    }
    /* One summary per recovery, rate-limited: successes stop being news
       after the first couple, persistent failures stay capped too. */
    if (ring->recover_logged < 2 || (sr != 0 && ring->recover_logged < 6)) {
        ring->recover_logged++;
        printk("xHCI: endpoint recover ep %u in=%d stop=%d reset=%d setdeq=%d\n",
               ep_num, is_in, s, r, sr);
    }

    if (was_stall) {
        /* Clear endpoint halt on the device (BOT requires this after a
           stall; on timeout the device never halted its endpoint). */
        int cr = clear_feature_endpoint_halt(dev, ep_num, is_in);
        if (cr != 0)
            printk("xHCI: clear feature endpoint halt failed %d\n", cr);
    }
}

static int xhci_bulk_transfer(struct xhci_device *dev, struct xhci_ring *ring,
                              uint8_t ep_num, int is_in, uint64_t phys,
                              uint32_t len, uint32_t *resid)
{
    if (phys + len > 0xFFFFFFFFULL) {
        printk("xHCI: bulk DMA beyond 32-bit phys 0x%lx len %u\n", (unsigned long)phys, len);
        return -1;
    }
    if (phys & 0x3) {
        printk("xHCI: bulk DMA misalignment phys 0x%lx len %u\n", (unsigned long)phys, len);
        return -1;
    }
    /* TD_SIZE for Normal TRB: remaining max-packet packets capped 31.
       For bulk single-TRB TD, TD_SIZE=0 is correct; for larger we chunk
       via msc layer so keep 0. */
    /* Lock across push + doorbell + wait: otherwise a preemption between
       the doorbell and transfer_wait lets the idle poller claim the
       completion, and this transfer "times out" spuriously. */
    struct xhci_controller *c = dev->ctrl ? dev->ctrl : cur_hc;
    if (c)
        xhci_mutex_lock(&c->mutex);
    uint64_t trb = ring_push(ring, phys, len, TRB_TYPE(1) | TRB_IOC | (is_in ? TRB_DIR_IN : 0));
    uint32_t dci = (uint32_t)ep_num * 2 + (is_in ? 1u : 0u);
    xhci_dma_wmb();
    c->doorbell[dev->slot] = dci;
    int rc = transfer_wait(dev, trb, resid);
    if (rc < 0) {
        int halted = XHCI_CC_HALTS(-rc);
        if ((halted || rc == -255) && port_connected(dev)) {
            printk("xHCI: bulk %s ep %u is_in %d len %u, resetting endpoint\n",
                   rc == -255 ? "timeout" : "error", ep_num, is_in, len);
            bulk_endpoint_recover(dev, ring, ep_num, is_in, halted);
        } else {
            printk("xHCI: bulk transfer failed rc=%d (%s) dci %u len %u\n",
                   rc, xhci_cc_string((uint8_t)-rc), dci, len);
        }
    }
    if (c)
        xhci_mutex_unlock(&c->mutex);
    return rc;
}

/* MSC compatibility quirks, matched on the USB identity. Silicon Motion
   controllers can come up with a generic "USB MEMORY BAR" identity; the
   drive still works (Windows mounts it), but it is slow to become ready
   and dislikes aggressive resets. The sense handling is generic; these
   flags only tune timing and recovery. */
#define MSC_Q_SLOW_INIT    (1u << 0)   /* settle after SET_CONFIGURATION */
#define MSC_Q_LONG_READY   (1u << 1)   /* longer TEST UNIT READY budget */
#define MSC_Q_START_UNIT   (1u << 2)   /* START UNIT once when NOT READY */
#define MSC_Q_NO_BOT_RESET (1u << 3)   /* skip Bulk-Only Mass Storage Reset */
#define MSC_Q_NO_FLUSH     (1u << 4)   /* skip SYNCHRONIZE CACHE */

struct msc_quirk {
    uint16_t vid;
    uint16_t pid;
    uint32_t flags;
    const char *name;
};

static const struct msc_quirk s_msc_quirks[] = {
    { 0x090c, 0x3265, MSC_Q_SLOW_INIT | MSC_Q_LONG_READY | MSC_Q_START_UNIT, "smi-generic" },
    { 0x090c, 0x3267, MSC_Q_SLOW_INIT | MSC_Q_LONG_READY | MSC_Q_START_UNIT, "smi-generic" },
    { 0x090c, 0x3259, MSC_Q_SLOW_INIT | MSC_Q_LONG_READY | MSC_Q_START_UNIT, "smi-generic" },
    { 0x090c, 0x3000, MSC_Q_SLOW_INIT | MSC_Q_LONG_READY | MSC_Q_START_UNIT, "smi-generic" },
};

static void msc_apply_quirks(struct xhci_device *dev)
{
    dev->msc_quirks = 0;
    for (size_t i = 0; i < sizeof(s_msc_quirks) / sizeof(s_msc_quirks[0]); i++) {
        if (s_msc_quirks[i].vid != dev->usb_vid || s_msc_quirks[i].pid != dev->usb_pid)
            continue;
        dev->msc_quirks = s_msc_quirks[i].flags;
        printk("xHCI: MSC quirk '%s' for %04x:%04x\n",
               s_msc_quirks[i].name, dev->usb_vid, dev->usb_pid);
        return;
    }
}

/* BOT Reset Recovery (BOT spec 5.3.4): Bulk-Only Mass Storage Reset,
   then Clear Feature HALT on both bulk endpoints. The reset request
   resyncs a device whose BOT state machine still expects the data/status
   phase of a CBW we abandoned via Set TR Dequeue (it will NAK new CBWs
   until then). Clear-halt is only for the stall case: it resets the
   device data toggle to DATA0, which would desync against our preserved
   HC toggle after a plain timeout (spec 3.1: BOT reset preserves toggles
   and stall conditions). Best-effort. */
static void msc_bot_reset(struct xhci_device *dev, int do_clear)
{
    /* The quirk table can suppress the class reset: some SMI controllers
       answer it by dropping off the bus or re-entering their bootloader. */
    if (!(dev->msc_quirks & MSC_Q_NO_BOT_RESET)) {
        int rc = control_transfer(dev, 0x21, 0xFF, 0, dev->interface, 0, 0);
        if (rc != 0)
            printk("xHCI: BOT reset req rc=%d clear=%d\n", rc, do_clear);
        xhci_mdelay(60);   /* device completes its internal BOT reset here */
    }
    if (!do_clear)
        return;
    clear_feature_endpoint_halt(dev, dev->bulk_in_ep, 1);
    clear_feature_endpoint_halt(dev, dev->bulk_out_ep, 0);
}

static int msc_bot_once(struct xhci_device *dev, const uint8_t *cdb, uint8_t cdb_len,
                        uint32_t xfer_len, int dir_in, void *data)
{
    struct cbw *cbw = (struct cbw *)dev->msc_cbw.virt;
    struct csw *csw = (struct csw *)dev->msc_csw.virt;
    int rc = 0;
    memset(cbw, 0, sizeof(*cbw));
    cbw->signature = CBW_SIG;
    cbw->tag = ++dev->msc_tag;
    cbw->transfer_length = xfer_len;
    cbw->flags = dir_in ? 0x80 : 0x00;
    cbw->lun = 0;
    cbw->cb_length = cdb_len;
    memcpy(cbw->cb, cdb, cdb_len > 16 ? 16 : cdb_len);
    barrier();
    xhci_clflush_range(cbw, sizeof(*cbw));

    rc = xhci_bulk_transfer(dev, &dev->bulk_out, dev->bulk_out_ep, 0,
                            dev->msc_cbw.phys, 31, 0);
    if (rc < 0) {
        msc_bot_reset(dev, rc == -6);
        return -1;
    }

    if (xfer_len > 0 && data) {
        if (dir_in) {
            memset(dev->msc_data.virt, 0, xfer_len > dev->msc_data.pages * PAGE_SIZE ? dev->msc_data.pages * PAGE_SIZE : xfer_len);
            xhci_clflush_range(dev->msc_data.virt, xfer_len);
            uint32_t resid = 0;
            int r = xhci_bulk_transfer(dev, &dev->bulk_in, dev->bulk_in_ep, 1,
                                       dev->msc_data.phys, xfer_len, &resid);
            if (r < 0) {
                msc_bot_reset(dev, r == -6);
                return -1;
            }
            /* Handle short packet: if device sent less than we asked, the
               residual tells us how many bytes were not received. We still
               succeed as long as we got the CSW; short-packet data may be
               legitimate (e.g. last block). The caller must check via CSW. */
            size_t got = xfer_len > resid ? xfer_len - resid : 0;
            if (got > xfer_len) got = xfer_len;
            if (data != dev->msc_data.virt)
                memcpy(data, dev->msc_data.virt, got);
            if (got < xfer_len)
                memset((uint8_t *)data + got, 0, xfer_len - got);
        } else {
            if (data != dev->msc_data.virt)
                memcpy(dev->msc_data.virt, data, xfer_len);
            xhci_clflush_range(dev->msc_data.virt, xfer_len);
            barrier();
            rc = xhci_bulk_transfer(dev, &dev->bulk_out, dev->bulk_out_ep, 0,
                                    dev->msc_data.phys, xfer_len, 0);
            if (rc < 0) {
                msc_bot_reset(dev, rc == -6);
                return -1;
            }
        }
    }

    memset(csw, 0, sizeof(*csw));
    xhci_clflush_range(csw, sizeof(*csw));
    barrier();
    uint32_t resid = 0;
    rc = xhci_bulk_transfer(dev, &dev->bulk_in, dev->bulk_in_ep, 1,
                            dev->msc_csw.phys, 13, &resid);
    if (rc < 0) {
        msc_bot_reset(dev, rc == -6);
        return -1;
    }
    if (csw->signature != CSW_SIG || csw->tag != cbw->tag) {
        msc_bot_reset(dev, 1);
        return -1;
    }
    if (csw->status != 0) {
        if (csw->status == 2)   /* Phase Error: BOT Reset Recovery (spec 5.3.1) */
            msc_bot_reset(dev, 1);
        return -(int)csw->status - 100;
    }
    return 0;
}

/* One BOT transaction, serialized per device (shared CBW/CSW/bounce
   buffers and rings make concurrent transactions meaningless) and
   retried on transport errors: after a timeout the endpoint/BOT reset
   recovery has resynced the device, and a fresh CBW normally succeeds -
   failing the whole block read instead (e.g. a service spawn) is what
   turned transient timeouts into user-visible failures. SCSI status
   errors (returns <= -100 except Phase Error) are not retried. */
static int msc_bot(struct xhci_device *dev, const uint8_t *cdb, uint8_t cdb_len,
                   uint32_t xfer_len, int dir_in, void *data)
{
    xhci_mutex_lock(&dev->bot_mutex);
    int rc = -1;
    for (int attempt = 0; attempt < 3; attempt++) {
        if (!port_connected(dev)) {
            rc = -1;
            break;
        }
        rc = msc_bot_once(dev, cdb, cdb_len, xfer_len, dir_in, data);
        if (rc == 0 || (rc != -1 && rc != -102))
            break;
        if (attempt < 2)
            xhci_mdelay(100);
    }
    xhci_mutex_unlock(&dev->bot_mutex);
    return rc;
}

static int msc_inquiry(struct xhci_device *dev)
{
    uint8_t cdb[16] = {0};
    cdb[0] = 0x12;
    cdb[4] = 36;
    uint8_t buf[36];
    memset(buf, 0, sizeof(buf));
    int r = msc_bot(dev, cdb, 6, 36, 1, buf);
    if (r == 0) {
        char vendor[9] = {0}, product[17] = {0};
        memcpy(vendor, buf + 8, 8);
        memcpy(product, buf + 16, 16);
        vendor[8] = 0; product[16] = 0;
        /* Trim trailing spaces */
        for (int i = 7; i >= 0 && vendor[i] == ' '; i--) vendor[i] = 0;
        for (int i = 15; i >= 0 && product[i] == ' '; i--) product[i] = 0;
        printk("xHCI: MSC inquiry vendor='%s' product='%s' type=%u\n",
               vendor, product, buf[0] & 0x1f);
    }
    return r;
}

/* REQUEST SENSE: fetch the sense data left by the last failed command and
   remember it. The read itself clears a pending UNIT ATTENTION condition,
   which is why retrying TEST UNIT READY without it can spin forever on a
   device that is merely waiting to be asked. */
static int msc_request_sense(struct xhci_device *dev)
{
    uint8_t cdb[16] = {0};
    uint8_t buf[18];
    cdb[0] = 0x03;
    cdb[4] = sizeof(buf);
    memset(buf, 0, sizeof(buf));
    dev->msc_sense_key = 0;
    dev->msc_sense_asc = 0;
    dev->msc_sense_ascq = 0;
    int r = msc_bot(dev, cdb, 6, sizeof(buf), 1, buf);
    if (r < 0)
        return r;
    dev->msc_sense_key = buf[2] & 0x0f;
    dev->msc_sense_asc = buf[12];
    dev->msc_sense_ascq = buf[13];
    printk("xHCI: MSC sense key=0x%x asc=0x%02x ascq=0x%02x\n",
           dev->msc_sense_key, dev->msc_sense_asc, dev->msc_sense_ascq);
    return 0;
}

#define MSC_READY_POLL_MS     50
#define MSC_READY_TRIES      40   /* ~2 s */
#define MSC_READY_TRIES_LONG 200  /* ~10 s, quirked slow devices */

static int msc_test_unit_ready(struct xhci_device *dev)
{
    uint8_t cdb[16] = {0};
    int tries = (dev->msc_quirks & MSC_Q_LONG_READY) ? MSC_READY_TRIES_LONG
                                                    : MSC_READY_TRIES;
    int started = 0;
    cdb[0] = 0x00;
    for (int i = 0; i < tries; i++) {
        int r = msc_bot(dev, cdb, 6, 0, 0, 0);
        if (r == 0)
            return 0;
        if (r <= -100 && msc_request_sense(dev) == 0) {
            if (dev->msc_sense_key == 0x3)   /* MEDIUM ERROR: give up */
                return -1;
            if ((dev->msc_quirks & MSC_Q_START_UNIT) && !started &&
                dev->msc_sense_key == 0x2) {  /* NOT READY: spin it up once */
                uint8_t start[16] = {0};
                start[0] = 0x1b;
                start[4] = 0x01;   /* START=1, LOEJ=0 */
                msc_bot(dev, start, 6, 0, 0, 0);
                started = 1;
            }
        }
        xhci_mdelay(MSC_READY_POLL_MS);
    }
    printk("xHCI: MSC never ready (last sense 0x%x/0x%02x/0x%02x)\n",
           dev->msc_sense_key, dev->msc_sense_asc, dev->msc_sense_ascq);
    return -1;
}

static int msc_read_capacity(struct xhci_device *dev)
{
    uint8_t cdb[16] = {0};
    cdb[0] = 0x25;
    uint8_t buf[8];
    memset(buf, 0, sizeof(buf));
    if (msc_bot(dev, cdb, 10, 8, 1, buf) < 0)
        return -1;
    uint32_t max_lba = ((uint32_t)buf[0] << 24) | ((uint32_t)buf[1] << 16) |
                       ((uint32_t)buf[2] << 8) | (uint32_t)buf[3];
    uint32_t blk_sz = ((uint32_t)buf[4] << 24) | ((uint32_t)buf[5] << 16) |
                      ((uint32_t)buf[6] << 8) | (uint32_t)buf[7];
    if (blk_sz == 0)
        blk_sz = 512;
    dev->block_size = blk_sz;
    dev->block_count = (uint64_t)max_lba + 1;
    printk("xHCI: MSC capacity %lu blocks x %u bytes\n",
           (unsigned long)dev->block_count, blk_sz);
    return 0;
}

static int msc_read_blocks(struct xhci_device *dev, uint64_t lba,
                           uint32_t count, void *buf)
{
    if (count == 0 || !buf)
        return 0;
    uint32_t xfer = count * dev->block_size;
    if (xfer > dev->msc_data.pages * PAGE_SIZE) {
        printk("xHCI: msc_read xfer %u > bounce %u\n", xfer, dev->msc_data.pages*PAGE_SIZE);
        return -1;
    }
    uint8_t cdb[16] = {0};
    cdb[0] = 0x28;
    cdb[2] = (uint8_t)(lba >> 24);
    cdb[3] = (uint8_t)(lba >> 16);
    cdb[4] = (uint8_t)(lba >> 8);
    cdb[5] = (uint8_t)(lba);
    cdb[7] = (uint8_t)(count >> 8);
    cdb[8] = (uint8_t)(count);
    return msc_bot(dev, cdb, 10, xfer, 1, buf);
}

static int msc_write_blocks(struct xhci_device *dev, uint64_t lba,
                            uint32_t count, const void *buf)
{
    if (count == 0 || !buf)
        return 0;
    uint32_t xfer = count * dev->block_size;
    if (xfer > dev->msc_data.pages * PAGE_SIZE) {
        printk("xHCI: msc_write xfer %u > bounce %u\n", xfer, dev->msc_data.pages*PAGE_SIZE);
        return -1;
    }
    uint8_t cdb[16] = {0};
    cdb[0] = 0x2A;
    cdb[2] = (uint8_t)(lba >> 24);
    cdb[3] = (uint8_t)(lba >> 16);
    cdb[4] = (uint8_t)(lba >> 8);
    cdb[5] = (uint8_t)(lba);
    cdb[7] = (uint8_t)(count >> 8);
    cdb[8] = (uint8_t)(count);
    /* msc_bot expects non-const */
    return msc_bot(dev, cdb, 10, xfer, 0, (void *)buf);
}

/* All reads and writes go through here. bot_mutex is held across the whole
   bounce buffer use, and partial device blocks are read-modify-written.
   bd (may be 0) must still be the attached disk. Returns bytes transferred
   (short only at the end of the disk) or -1. */
static long msc_rw(struct xhci_device *dev, const struct block_dev *bd,
                   uint64_t pos, void *buf, size_t len, int write)
{
    long result = -1;
    size_t done = 0;
    xhci_mutex_lock(&dev->bot_mutex);
    if (!dev->active || dev->dev_type != DEV_TYPE_MSC || (bd && dev->blk != bd))
        goto out;
    uint32_t bs = dev->block_size;
    uint8_t *bounce = (uint8_t *)dev->msc_data.virt;
    if (!bs || bs > dev->msc_data.pages * PAGE_SIZE)
        goto out;
    size_t room = (size_t)(dev->msc_data.pages * PAGE_SIZE) / bs * bs;
    uint64_t capacity = dev->block_count * bs;
    if (pos >= capacity)
        len = 0;
    else if (len > capacity - pos)
        len = (size_t)(capacity - pos);
    while (done < len) {
        uint64_t lba = (pos + done) / bs;
        size_t skip = (size_t)((pos + done) % bs);
        size_t chunk = len - done;
        if (chunk > room - skip)
            chunk = room - skip;
        uint32_t n = (uint32_t)((skip + chunk + bs - 1) / bs);
        if (!write || skip || (skip + chunk) % bs) {
            if (msc_read_blocks(dev, lba, n, bounce) < 0)
                goto out;
        }
        if (write) {
            memcpy(bounce + skip, (const uint8_t *)buf + done, chunk);
            if (msc_write_blocks(dev, lba, n, bounce) < 0)
                goto out;
        } else {
            memcpy((uint8_t *)buf + done, bounce + skip, chunk);
        }
        done += chunk;
    }
    result = (long)done;
out:
    xhci_mutex_unlock(&dev->bot_mutex);
    return result;
}

/* ---- Block device layer (512-byte sectors) ---- */
static int xhci_block_io(struct block_dev *bd, uint64_t lba, uint32_t count,
                         void *buf, int write)
{
    struct xhci_device *dev = (struct xhci_device *)bd->priv;
    if (!dev || lba + count > bd->total_sectors)
        return -1;
    size_t bytes = (size_t)count * 512;
    return msc_rw(dev, bd, lba * 512, buf, bytes, write) == (long)bytes ? 0 : -1;
}

static int xhci_block_read(struct block_dev *bd, uint64_t lba, uint32_t count, void *buf)
{
    return xhci_block_io(bd, lba, count, buf, 0);
}

static int xhci_block_write(struct block_dev *bd, uint64_t lba, uint32_t count, const void *buf)
{
    return xhci_block_io(bd, lba, count, (void *)buf, 1);
}

/* USB MSC flush: issue a real SCSI SYNCHRONIZE CACHE (10) (0x35) over
   BOT. The old stub returned success immediately: BOT completion only
   means the device accepted the writes, not that its volatile cache
   reached media, which AXFS2's commit protocol relies on. */
static int xhci_block_flush(struct block_dev *bd)
{
    struct xhci_device *dev = (struct xhci_device *)bd->priv;
    if (!dev || !dev->active || dev->dev_type != DEV_TYPE_MSC)
        return -1;
    if (dev->msc_quirks & MSC_Q_NO_FLUSH)
        return 0;
    uint8_t cdb[10];
    memset(cdb, 0, sizeof(cdb));
    cdb[0] = 0x35; /* SYNCHRONIZE CACHE(10): LBA=0, blocks=0 (flush all) */
    return msc_bot(dev, cdb, sizeof(cdb), 0, 0, 0) == 0 ? 0 : -1;
}

/* Device ops for /dev access (similar to sata/nvme). */
static long xhci_dev_read(struct device *d, uint64_t off, void *buf, size_t len)
{
    struct xhci_device *dev = (struct xhci_device *)d->priv;
    return dev ? msc_rw(dev, 0, off, buf, len, 0) : -1;
}

static long xhci_dev_write(struct device *d, uint64_t off, const void *buf, size_t len)
{
    struct xhci_device *dev = (struct xhci_device *)d->priv;
    return dev ? msc_rw(dev, 0, off, (void *)buf, len, 1) : -1;
}

static int configure_msc(struct xhci_device *dev)
{
    uint8_t device_desc[18];
    if (control_transfer(dev, 0x80, 6, 0x0100, 0, device_desc, sizeof(device_desc)) < 0)
        return -1;
    uint8_t config_head[9];
    if (control_transfer(dev, 0x80, 6, 0x0200, 0, config_head, sizeof(config_head)) < 0)
        return -1;
    uint16_t total = (uint16_t)(config_head[2] | ((uint16_t)config_head[3] << 8));
    if (total < 9 || total > 512)
        return -1;
    uint8_t config[512];
    if (control_transfer(dev, 0x80, 6, 0x0200, 0, config, total) < 0)
        return -1;
    if (find_mass_storage_interface(dev, config, total) < 0)
        return -1;
    dev->configuration = config[5];
    struct xhci_controller *cc = dev->ctrl ? dev->ctrl : cur_hc;
    if (ring_alloc_for(cc, &dev->bulk_in) < 0 || ring_alloc_for(cc, &dev->bulk_out) < 0)
        return -1;
    if (dma_alloc_for(cc, &dev->msc_cbw, 1) < 0 || dma_alloc_for(cc, &dev->msc_csw, 1) < 0 ||
        dma_alloc_for(cc, &dev->msc_data, 8) < 0)
        return -1;
    if ((dev->msc_cbw.phys & 0x3f) || (dev->msc_csw.phys & 0x3f) || (dev->msc_data.phys & 0x3f))
        printk("xHCI: WARN MSC DMA misalignment cbw 0x%lx csw 0x%lx data 0x%lx\n",
               (unsigned long)dev->msc_cbw.phys, (unsigned long)dev->msc_csw.phys,
               (unsigned long)dev->msc_data.phys);

    memset(dev->input_ctx.virt, 0, PAGE_SIZE);
    uint8_t dci_in = (uint8_t)(dev->bulk_in_ep * 2 + 1);
    uint8_t dci_out = (uint8_t)(dev->bulk_out_ep * 2);
    uint8_t max_dci = dci_in > dci_out ? dci_in : dci_out;
    uint32_t *ctrl = input_context(dev, 0);
    ctrl[1] = 1u | (1u << dci_in) | (1u << dci_out);
    fill_slot_context(dev, max_dci);
    fill_endpoint_context(input_context(dev, dci_in + 1), &dev->bulk_in, XHCI_EP_TYPE_BULK_IN,
                          dev->bulk_in_mps, 0, dev->bulk_in_mps, 0);
    fill_endpoint_context(input_context(dev, dci_out + 1), &dev->bulk_out, XHCI_EP_TYPE_BULK_OUT,
                          dev->bulk_out_mps, 0, dev->bulk_out_mps, 0);
    xhci_clflush_range(dev->input_ctx.virt, PAGE_SIZE);
    xhci_clflush_range(dev->device_ctx.virt, PAGE_SIZE);
    barrier();
    if (command(dev->ctrl, dev->input_ctx.phys, TRB_TYPE(12) | ((uint32_t)dev->slot << 24), 0) < 0)
        return -1;
    if (control_transfer(dev, 0x00, 9, dev->configuration, 0, 0, 0) < 0)
        return -1;

    if (dev->msc_quirks & MSC_Q_SLOW_INIT)
        xhci_mdelay(300);

    /* Bulk-Only Transport: reset (class request) is optional; we skip it
       and go straight to SCSI initialization. Some devices require it, but
       the BOT reset is best-effort and failure is ignored. */
    control_transfer(dev, 0x21, 0xFF, 0, dev->interface, 0, 0);

    dev->msc_tag = 0;
    if (msc_inquiry(dev) < 0)
        printk("xHCI: MSC inquiry failed (port %u)\n", dev->port);
    if (msc_test_unit_ready(dev) < 0) {
        printk("xHCI: MSC not ready after retries (port %u)\n", dev->port);
        return -1;
    }
    if (msc_read_capacity(dev) < 0)
        return -1;

    /* Register block device for VFS + /dev. A fresh block_dev each time, so
       an old mount can never write to a newly plugged disk. */
    dev->blk = (struct block_dev *)kmalloc(sizeof(struct block_dev));
    if (!dev->blk)
        return -1;
    memset(dev->blk, 0, sizeof(*dev->blk));
    dev->blk->bus = 99; /* marker for USB */
    dev->blk->drive = dev->port;
    dev->blk->present = 1;
    dev->blk->total_sectors = dev->block_count * (dev->block_size / 512);
    if (dev->block_size % 512 != 0) {
        /* Round up sector count for non-512. */
        dev->blk->total_sectors = (dev->block_count * dev->block_size + 511) / 512;
    }
    dev->blk->read_fn = xhci_block_read;
    dev->blk->write_fn = xhci_block_write;
    dev->blk->flush_fn = xhci_block_flush;
    dev->blk->priv = dev;

    if (dev->blk_dev) {
        dev->blk_dev->total_sectors = dev->blk->total_sectors;
    } else if (!device_find("usb0")) {
        struct device *d = (struct device *)kmalloc(sizeof(struct device));
        if (d) {
            memset(d, 0, sizeof(*d));
            strcpy(d->name, "usb0");
            d->major = 0x55; d->minor = 0;
            d->type = DEV_BLOCK;
            d->total_sectors = dev->blk->total_sectors;
            d->priv = dev;
            d->ops.read = xhci_dev_read;
            d->ops.write = xhci_dev_write;
            device_register(d);
            dev->blk_dev = d;
        }
    } else {
        /* Additional LUNs get usb1, usb2... */
        for (int i = 1; i < XHCI_MAX_PORTS; i++) {
            char name[16];
            name[0]='u'; name[1]='s'; name[2]='b';
            if (i < 10) { name[3]=(char)('0'+i); name[4]=0; }
            else { name[3]=(char)('0'+i/10); name[4]=(char)('0'+i%10); name[5]=0; }
            if (!device_find(name)) {
                struct device *d = (struct device *)kmalloc(sizeof(struct device));
                if (!d) break;
                memset(d, 0, sizeof(*d));
                strcpy(d->name, name);
                d->major = 0x55; d->minor = (uint32_t)i;
                d->type = DEV_BLOCK;
                d->total_sectors = dev->blk->total_sectors;
                d->priv = dev;
                d->ops.read = xhci_dev_read;
                d->ops.write = xhci_dev_write;
                device_register(d);
                dev->blk_dev = d;
                break;
            }
        }
    }

    dev->dev_type = DEV_TYPE_MSC;
    dev->active = 1;
    printk("xHCI: port %u slot %u MSC bulk IN %u(%u) OUT %u(%u) %lu x %u -> /dev/%s\n",
           dev->port, dev->slot, dev->bulk_in_ep, dev->bulk_in_mps,
           dev->bulk_out_ep, dev->bulk_out_mps,
           (unsigned long)dev->block_count, dev->block_size,
           dev->blk_dev ? dev->blk_dev->name : "usb?");
    return 0;
}

/* Keyboards stay in boot protocol. Mice go to report protocol so the wheel
   is reported, falling back to boot protocol if the descriptor is unusable. */
static int hid_set_protocol(struct xhci_device *dev, int second)
{
    uint8_t iface = second ? dev->interface2 : dev->interface;
    uint8_t proto = second ? dev->protocol2 : dev->protocol;
    uint16_t *size = second ? &dev->report_size2 : &dev->report_size;
    uint16_t len = dev->report_desc_len[second];

    dev->use_layout[second] = 0;
    dev->led_sent[second] = 0xff;
    *size = proto == 1 ? 8 : 3;

    if (proto == 2 && len && len <= PAGE_SIZE &&
        control_transfer(dev, 0x81, 6, 0x2200, iface, 0, len) == 0 &&
        hid_parse_mouse((const uint8_t *)dev->ep0_data.virt, len,
                        &dev->layout[second]) == 0 &&
        control_transfer(dev, 0x21, 11, 1, iface, 0, 0) == 0) {
        dev->use_layout[second] = 1;
        *size = dev->layout[second].report_bytes;
        printk("xHCI: slot %u mouse report protocol, wheel=%u\n",
               dev->slot, dev->layout[second].wheel_size ? 1u : 0u);
        return 0;
    }
    /* SET_PROTOCOL with wValue=0 selects boot protocol, per interface. */
    return control_transfer(dev, 0x21, 11, 0, iface, 0, 0);
}

/* TRB length of an interrupt transfer: the largest report rounded up to
   whole packets. */
static uint16_t hid_trb_len(struct xhci_device *dev, int second)
{
    uint16_t size = second ? dev->report_size2 : dev->report_size;
    uint16_t mps = second ? dev->max_packet2 : dev->max_packet;
    return size > mps ? (uint16_t)((size + mps - 1) / mps * mps) : mps;
}

/* Send changed lock-key state to keyboards. Poll context only: it waits. */
static void hid_sync_leds(struct xhci_device *dev)
{
    for (int i = 0; i < 2; i++) {
        uint8_t proto = i ? dev->protocol2 : dev->protocol;
        uint8_t leds = hid_led_state();
        if (proto != 1 || dev->led_sent[i] == leds)
            continue;
        if (!port_connected(dev))
            return;
        dev->led_sent[i] = leds; /* set first: no retry storm on failure */
        dev->wait_ms = 250;      /* never stall polling for long */
        /* SET_REPORT, Output report, ID 0, one byte. */
        if (control_transfer(dev, 0x21, 9, 0x0200,
                             i ? dev->interface2 : dev->interface, &leds, 1) != 0)
            printk("xHCI: slot %u keyboard LED update failed\n", dev->slot);
        dev->wait_ms = 0;
    }
}

static int configure_hid(struct xhci_device *dev)
{
    uint8_t device_desc[18];
    if (control_transfer(dev, 0x80, 6, 0x0100, 0,
                         device_desc, sizeof(device_desc)) < 0)
        return -1;
    uint8_t config_head[9];
    if (control_transfer(dev, 0x80, 6, 0x0200, 0,
                         config_head, sizeof(config_head)) < 0)
        return -1;
    uint16_t total = (uint16_t)(config_head[2] | ((uint16_t)config_head[3] << 8));
    if (total < 9 || total > 512)
        return -1;
    uint8_t config[512];
    if (control_transfer(dev, 0x80, 6, 0x0200, 0, config, total) < 0)
        return -1;
    int n_hid = find_boot_interfaces(dev, config, total);
    if (n_hid < 1)
        return -1;
    dev->configuration = config[5];
    {
        struct xhci_controller *cc = dev->ctrl ? dev->ctrl : cur_hc;
        if (ring_alloc_for(cc, &dev->intr) < 0 || dma_alloc_for(cc, &dev->report, 1) < 0)
            return -1;
        if ((dev->report.phys & 0x3f) != 0)
            printk("xHCI: WARN HID report misalignment phys 0x%lx\n",
                   (unsigned long)dev->report.phys);
        if (n_hid >= 2 &&
            (ring_alloc_for(cc, &dev->intr2) < 0 || dma_alloc_for(cc, &dev->report2, 1) < 0))
            return -1;
    }

    memset(dev->input_ctx.virt, 0, PAGE_SIZE);
    uint8_t dci = (uint8_t)(dev->endpoint * 2 + 1);
    uint8_t dci2 = (n_hid >= 2) ? (uint8_t)(dev->endpoint2 * 2 + 1) : 0;
    uint32_t *control = input_context(dev, 0);
    control[1] = 1u | (1u << dci) | (dci2 ? (1u << dci2) : 0);
    fill_slot_context(dev, dci2 > dci ? dci2 : dci);
    /* Interval: hardware-validated polling period. Too small => HC thinks we
       spam and returns Transaction Error. */
    unsigned int interval = xhci_get_interrupt_interval(dev->interval, dev->speed);
    if (interval == 0) {
        /* Fallback: bInterval 0 is illegal, use 8ms (FS) / 1ms (HS) safe default */
        interval = (dev->speed <= 2) ? 6 : 3;
        printk("xHCI: WARN port %u bInterval 0, using fallback interval %u\n",
               dev->port, interval);
    }
    if (interval > 15) interval = 15;
    printk("xHCI: HID interval bInterval %u speed %u -> xHCI interval %u (period %u us)\n",
           dev->interval, dev->speed, interval, (1u << interval) * 125);
    fill_endpoint_context(input_context(dev, dci + 1), &dev->intr, XHCI_EP_TYPE_INTR_IN,
                          dev->max_packet, (uint8_t)interval, dev->max_packet, 0);
    if (dci2) {
        unsigned int interval2 = xhci_get_interrupt_interval(dev->interval2, dev->speed);
        if (interval2 == 0)
            interval2 = (dev->speed <= 2) ? 6 : 3;
        if (interval2 > 15) interval2 = 15;
        fill_endpoint_context(input_context(dev, dci2 + 1), &dev->intr2, XHCI_EP_TYPE_INTR_IN,
                              dev->max_packet2, (uint8_t)interval2, dev->max_packet2, 0);
    }
    xhci_clflush_range(dev->input_ctx.virt, PAGE_SIZE);
    xhci_clflush_range(dev->device_ctx.virt, PAGE_SIZE);
    barrier();
    if (command(dev->ctrl, dev->input_ctx.phys, TRB_TYPE(12) |
                ((uint32_t)dev->slot << 24), 0) < 0)
        return -1;
    if (control_transfer(dev, 0x00, 9, dev->configuration, 0, 0, 0) < 0)
        return -1;
    if (hid_set_protocol(dev, 0) < 0)
        return -1;
    if (dci2 && hid_set_protocol(dev, 1) < 0)
        return -1;
    dev->dev_type = DEV_TYPE_HID;
    dev->active = 1;
    printk("xHCI: port %u slot %u HID %s ep %u mps %u\n",
           dev->port, dev->slot, dev->protocol == 1 ? "keyboard" : "mouse",
           dev->endpoint, dev->max_packet);
    if (dci2)
        printk("xHCI: port %u slot %u HID %s ep %u mps %u (iface2)\n",
               dev->port, dev->slot, dev->protocol2 == 1 ? "keyboard" : "mouse",
               dev->endpoint2, dev->max_packet2);
    return 0;
}

static void queue_interrupt_ep(struct xhci_device *dev, int second)
{
    struct xhci_ring *ring = second ? &dev->intr2 : &dev->intr;
    struct xhci_dma *report = second ? &dev->report2 : &dev->report;
    uint16_t report_size = second ? dev->report_size2 : dev->report_size;
    uint8_t endpoint = second ? dev->endpoint2 : dev->endpoint;
    if (dev->dev_type != DEV_TYPE_HID) return;
    if (second && !dev->protocol2) return;
    if (report->phys + report_size > 0xFFFFFFFFULL) {
        printk("xHCI: HID report DMA beyond 32-bit\n");
        return;
    }
    if (report->phys & 0x3) {
        printk("xHCI: HID report DMA misalignment phys 0x%lx\n",
               (unsigned long)report->phys);
        return;
    }
    struct xhci_controller *c = dev->ctrl ? dev->ctrl : cur_hc;
    if (c)
        xhci_mutex_lock(&c->mutex);
    memset(report->virt, 0, report_size);
    /* WB is coherent on x86: no clflush needed. The TRB length is at least
       max_packet (many mice send 4 bytes even in boot protocol, a length
       of 3 would cause Babble/Data Buffer errors). */
    /* DIR_IN: interrupt endpoint is IN; QEMU derives direction from the
       endpoint context, strict HCs use the TRB DIR bit. */
    uint64_t trb = ring_push(ring, report->phys,
                             hid_trb_len(dev, second), TRB_TYPE(1) | TRB_IOC | TRB_DIR_IN);
    if (second) {
        dev->pending_trb2 = trb;
        dev->pending2 = 1;
    } else {
        dev->pending_trb = trb;
        dev->pending = 1;
    }
    xhci_dma_wmb();
    c->doorbell[dev->slot] = (uint32_t)(endpoint * 2 + 1);
    if (c)
        xhci_mutex_unlock(&c->mutex);
}

static void queue_interrupt(struct xhci_device *dev)
{
    queue_interrupt_ep(dev, 0);
}

/* Rate-limited HID completion trace (first 5 per device, then every
   1000th): distinguishes "no completions ever" from "reports arriving but
   dropped downstream" when debugging input on hardware without serial. */
static void hid_report_log(struct xhci_device *dev, int second, uint8_t completion, uint32_t residual)
{
    uint32_t n = second ? ++dev->hid_reports2 : ++dev->hid_reports;
    if (n <= 5 || (n % 1000) == 0) {
        uint8_t *r = (uint8_t *)(second ? dev->report2.virt : dev->report.virt);
    }
}

/* Dispatch one completed HID transfer for endpoint `second` (0=primary,
   1=secondary composite interface) and re-prime that endpoint. With
   `defer`, endpoint recovery on error is postponed to xhci_poll: issuing
   Stop/Reset/SetDeq commands from inside transfer_wait's event loop lets
   command() consume and discard the BOT completion being waited on. */
static void hid_complete(struct xhci_device *dev, int second, uint8_t completion,
                         uint32_t residual, uint8_t slot, int defer)
{
    uint8_t proto = second ? dev->protocol2 : dev->protocol;
    if (completion == 1 || completion == 13) {
        /* Residual is relative to the TRB length, not report_size: a short
           report (4 of 17 bytes, resid=13) must still dispatch. cc==1
           residual is forced 0 by the caller. */
        uint32_t trb_len = hid_trb_len(dev, second);
        uint32_t length = trb_len > residual ? trb_len - residual : 0;
        uint8_t *report = (uint8_t *)(second ? dev->report2.virt : dev->report.virt);
        hid_report_log(dev, second, completion, residual);
        if (dev->use_layout[second])
            hid_mouse_report(&dev->layout[second], report, length);
        else
            hid_input_report(proto, report, length);
    } else if (!port_connected(dev)) {
        return; /* unplugged: the port scan cleans up */
    } else {
        /* Endpoint may be halted (e.g. Transaction Error exhausting
           CErr); re-queueing alone would never complete. */
        printk("xHCI: HID transfer cc=%u (%s) slot %u, resetting endpoint\n",
               completion, xhci_cc_string(completion), slot);
        if (defer) {
            dev->hid_recover_needed[second] = 1;
            dev->hid_recover_cc[second] = completion;
            return;
        }
        bulk_endpoint_recover(dev, second ? &dev->intr2 : &dev->intr,
                              second ? dev->endpoint2 : dev->endpoint, 1,
                              XHCI_CC_HALTS(completion));
    }
    queue_interrupt_ep(dev, second);
}

static int hid_match_second(struct xhci_device *dev, uint64_t pointer)
{
    if (dev->pending && dev->pending_trb == pointer)
        return 0;
    if (dev->protocol2 && dev->pending2 && dev->pending_trb2 == pointer)
        return 1;
    return -1;
}

static void handle_transfer_event(struct xhci_controller *c, volatile struct xhci_trb *event)
{
    uint8_t slot = (uint8_t)(event->control >> 24);
    uint64_t pointer = event->parameter & ~0xfULL;
    uint8_t completion = (uint8_t)(event->status >> 24);
    /* On Success (cc==1) ignore the event residual unless
       XHCI_TRUST_TX_LENGTH is set; some HCs report garbage there. */
    uint32_t residual = (completion == 1 && !XHCI_TRUST_TX_LENGTH) ?
                        0 : (event->status & 0xffffffu);
    for (uint8_t i = 0; i < c->max_ports; i++) {
        struct xhci_device *dev = &c->devices[i];
        if (!dev->active || dev->dev_type != DEV_TYPE_HID || dev->slot != slot)
            continue;
        int second = hid_match_second(dev, pointer);
        if (second < 0)
            continue;
        if (second) dev->pending2 = 0; else dev->pending = 0;
        hid_complete(dev, second, completion, residual, slot, 0);
        return;
    }
}

static void handle_hid_event_inline(volatile struct xhci_trb *event)
{
    /* Same HID dispatch - try all controllers */
    uint8_t slot = (uint8_t)(event->control >> 24);
    uint64_t pointer = event->parameter & ~0xfULL;
    uint8_t completion = (uint8_t)(event->status >> 24);
    uint32_t residual = (completion == 1 && !XHCI_TRUST_TX_LENGTH) ?
                        0 : (event->status & 0xffffffu);
    for (int ci = 0; ci < n_hcs; ci++) {
        struct xhci_controller *c = &hcs[ci];
        for (uint8_t i = 0; i < c->max_ports; i++) {
            struct xhci_device *dev = &c->devices[i];
            if (!dev->active || dev->dev_type != DEV_TYPE_HID || dev->slot != slot)
                continue;
            int second = hid_match_second(dev, pointer);
            if (second < 0)
                continue;
            if (second) dev->pending2 = 0; else dev->pending = 0;
            hid_complete(dev, second, completion, residual, slot, 1);
            return;
        }
    }
}

static int xhci_enumerate_port(struct xhci_controller *c, uint8_t port);

/* Forget a device and release its slot. DMA buffers stay with the port and
   are reused. Call without the controller mutex held. */
static void xhci_detach(struct xhci_device *dev)
{
    static const uint8_t idle[8];
    struct xhci_controller *c = dev->ctrl;
    int was_hid = dev->active && dev->dev_type == DEV_TYPE_HID;
    uint8_t proto = dev->protocol, proto2 = dev->protocol2;

    xhci_mutex_lock(&dev->bot_mutex); /* waits for disk I/O to finish */
    xhci_mutex_lock(&c->mutex);
    dev->active = 0;
    dev->dev_type = DEV_TYPE_NONE;
    if (dev->blk) {
        dev->blk->present = 0;
        dev->blk->priv = 0;
        dev->blk = 0;
    }
    if (dev->slot) {
        disable_slot(c, dev->slot);
        ((uint64_t *)c->dcbaa.virt)[dev->slot] = 0;
        xhci_clflush_range(&((uint64_t *)c->dcbaa.virt)[dev->slot], 8);
        dev->slot = 0;
    }
    dev->protocol = dev->protocol2 = 0;
    dev->pending = dev->pending2 = 0;
    dev->hid_recover_needed[0] = dev->hid_recover_needed[1] = 0;
    xhci_mutex_unlock(&c->mutex);
    xhci_mutex_unlock(&dev->bot_mutex);

    if (was_hid) {
        /* Release anything that was held down. */
        if (proto == 1 || proto2 == 1)
            hid_input_report(1, idle, 8);
        if (proto == 2 || proto2 == 2)
            hid_input_report(2, idle, 3);
        printk("xHCI: port %u HID device removed\n", dev->port);
    }
}

/* Act on the port registers themselves, not on port status events: those
   can be consumed by a command or transfer wait. Handles at most one new
   device per call. */
static void xhci_scan_ports(struct xhci_controller *c)
{
    if (__sync_lock_test_and_set(&c->scanning, 1))
        return;
    for (uint8_t port = 1; port <= c->max_ports; port++) {
        struct xhci_device *dev = &c->devices[port - 1];
        volatile uint8_t *reg = portsc_reg(c, port);
        uint32_t v = rd32(reg);
        int changed = (v & PORTSC_CSC) != 0;
        if (v & PORTSC_CHANGE_MASK)
            wr32(reg, portsc_neutral(v) | (v & PORTSC_CHANGE_MASK));
        if (dev->slot && (changed || !(v & PORTSC_CCS)))
            xhci_detach(dev);
        if (changed && (v & PORTSC_CCS)) {
            printk("xHCI: device connected on port %u, enumerating\n", port);
            xhci_mdelay(100); /* debounce */
            xhci_enumerate_port(c, port);
            break;
        }
    }
    __sync_lock_release(&c->scanning);
}

void xhci_poll(void)
{
    for (int ci = 0; ci < n_hcs; ci++) {
        struct xhci_controller *c = &hcs[ci];
        if (!c->ready) continue;
        cur_hc = c;
        /* Hold the controller mutex for the whole drain pass so the poller
           can never claim a completion a transfer_wait is waiting for
           (lock order is BOT device -> controller everywhere; the port
           scan below runs unlocked for exactly that reason). */
        xhci_mutex_lock(&c->mutex);
        int had_event = 0;
        for (;;) {
            volatile struct xhci_trb *event = event_current(c);
            if (!event)
                break;
            had_event = 1;
            /* Copy and consume first: handling may issue commands, which
               drain this same ring. */
            struct xhci_trb ev;
            ev.parameter = event->parameter;
            ev.status = event->status;
            ev.control = event->control;
            event_advance(c);
            if (((ev.control >> 10) & 0x3f) == 32)
                handle_transfer_event(c, &ev);
        }
        if (had_event && c->irq_enabled) {
            xhci_ack_irq(c);
            __atomic_store_n(&c->irq_pending, 0, __ATOMIC_RELEASE);
        }
        if (!c->hse_reported && (rd32(c->op + 4) & (1u << 2))) {
            c->hse_reported = 1;
            printk("xHCI: HOST SYSTEM ERROR, controller %d has stopped\n", ci);
        }
        /* Deferred HID endpoint recovery (flagged from inline contexts). */
        for (uint8_t i = 0; i < c->max_ports; i++) {
            struct xhci_device *d = &c->devices[i];
            if (!d->active || d->dev_type != DEV_TYPE_HID || !port_connected(d))
                continue;
            for (int ep = 0; ep < 2; ep++) {
                if (!d->hid_recover_needed[ep])
                    continue;
                d->hid_recover_needed[ep] = 0;
                bulk_endpoint_recover(d, ep ? &d->intr2 : &d->intr,
                                      ep ? d->endpoint2 : d->endpoint, 1,
                                      XHCI_CC_HALTS(d->hid_recover_cc[ep]));
                queue_interrupt_ep(d, ep);
            }
        }
        for (uint8_t i = 0; i < c->max_ports; i++) {
            struct xhci_device *d = &c->devices[i];
            if (!d->active || d->dev_type != DEV_TYPE_HID || !port_connected(d))
                continue;
            if (!d->pending)
                queue_interrupt_ep(d, 0);
            if (d->protocol2 && !d->pending2)
                queue_interrupt_ep(d, 1);
            hid_sync_leds(d);
        }
        xhci_mutex_unlock(&c->mutex);
        xhci_scan_ports(c);
    }
    cur_hc = NULL;
}

static int controller_start(void)
{
    uint32_t cap0 = rd32(hc.mmio);
    hc.cap_length = (uint8_t)cap0;
    hc.op = hc.mmio + hc.cap_length;
    uint32_t hcs1 = rd32(hc.mmio + 4);
    uint32_t hcs2 = rd32(hc.mmio + 8);
    uint32_t hcc = rd32(hc.mmio + 0x10);
    hc.max_slots = (uint8_t)(hcs1 & 0xff);
    hc.max_ports = (uint8_t)((hcs1 >> 24) & 0xff);
    if (hc.max_ports > XHCI_MAX_PORTS)
        hc.max_ports = XHCI_MAX_PORTS;
    hc.context_size = (hcc & (1u << 2)) ? 64 : 32;
    hc.doorbell = (volatile uint32_t *)(hc.mmio + (rd32(hc.mmio + 0x14) & ~3u));
    hc.runtime = hc.mmio + (rd32(hc.mmio + 0x18) & ~0x1fu);
    hc.ac64 = (hcc & 1u) ? 1 : 0;
    hc.need_dma32 = !hc.ac64;
    printk("xHCI: cap hcc=0x%x AC64=%u CSZ=%u %s\n", hcc, hcc & 1u, hc.context_size,
           hc.need_dma32 ? "DMA32-only" : "64-bit DMA");
    if (hc.need_dma32)
        printk("xHCI: controller lacks AC64, all DMA forced below 4GB (bounce)\n");
    legacy_handoff(cur_hc, hcc);

    wr32(hc.op, rd32(hc.op) & ~1u);
    xhci_mdelay(10);
    if (wait32(hc.op + 4, 1u, 1u) < 0) {
        printk("xHCI: halt timeout sts=0x%x\n", rd32(hc.op+4));
        return -1;
    }
    wr32(hc.op, rd32(hc.op) | 2u);
    xhci_mdelay(10);
    if (wait32(hc.op, 2u, 0) < 0 || wait32(hc.op + 4, 1u << 11, 0) < 0) {
        printk("xHCI: reset timeout cmd=0x%x sts=0x%x\n", rd32(hc.op), rd32(hc.op+4));
        return -1;
    }
    xhci_mdelay(10);
    if (dma_alloc_for(cur_hc, &hc.dcbaa, 1) < 0 || dma_alloc_for(cur_hc, &hc.command, 1) < 0 ||
        dma_alloc_for(cur_hc, &hc.event, 1) < 0 || dma_alloc_for(cur_hc, &hc.erst, 1) < 0)
        return -1;
    hc.cmd_cycle = 1;
    hc.event_cycle = 1;
    uint32_t scratch_count = (((hcs2 >> 21) & 0x1f) << 5) |
                             ((hcs2 >> 27) & 0x1f);
    if (scratch_count) {
        /* The controller needs every buffer it asked for (up to 1023). */
        if (dma_alloc_for(cur_hc, &hc.scratch_array,
                          (scratch_count * 8 + PAGE_SIZE - 1) / PAGE_SIZE) < 0 ||
            dma_alloc_for(cur_hc, &hc.scratch, scratch_count) < 0)
            return -1;
        for (uint32_t i = 0; i < scratch_count; i++)
            ((uint64_t *)hc.scratch_array.virt)[i] =
                hc.scratch.phys + (uint64_t)i * PAGE_SIZE;
        ((uint64_t *)hc.dcbaa.virt)[0] = hc.scratch_array.phys;
        xhci_clflush_range(hc.dcbaa.virt, 8);
        xhci_clflush_range(hc.scratch_array.virt, scratch_count * 8);
        printk("xHCI: scratchpad %u buffers allocated (array phys 0x%lx)\n",
               scratch_count, (unsigned long)hc.scratch_array.phys);
    } else {
        ((uint64_t *)hc.dcbaa.virt)[0] = 0;
        xhci_clflush_range(hc.dcbaa.virt, 8);
    }
    /* Validate alignment: DCBAA must be 64B aligned, rings 64B, contexts 64B. */
    if ((hc.dcbaa.phys & 0x3f) || (hc.command.phys & 0x3f) || (hc.event.phys & 0x3f))
        printk("xHCI: WARN controller DMA misalignment dcbaa 0x%lx cmd 0x%lx ev 0x%lx\n",
               (unsigned long)hc.dcbaa.phys, (unsigned long)hc.command.phys,
               (unsigned long)hc.event.phys);
    volatile struct xhci_trb *cmd =
        (volatile struct xhci_trb *)hc.command.virt;
    cmd[XHCI_RING_TRBS - 1].parameter = hc.command.phys;
    cmd[XHCI_RING_TRBS - 1].control = TRB_TYPE(6) | TRB_TC | 1;
    xhci_clflush_range((void *)cmd, PAGE_SIZE);

    uint64_t *erst = (uint64_t *)hc.erst.virt;
    erst[0] = hc.event.phys;
    ((uint32_t *)erst)[2] = XHCI_RING_TRBS;
    xhci_clflush_range(erst, PAGE_SIZE);
    xhci_clflush_range((void *)hc.event.virt, PAGE_SIZE);
    xhci_clflush_range(hc.dcbaa.virt, PAGE_SIZE);
    volatile uint8_t *ir = hc.runtime + 0x20;
    wr32(ir + 8, 1);
    wr64(ir + 0x10, hc.erst.phys);
    wr64(ir + 0x18, hc.event.phys);
    wr64(hc.op + 0x30, hc.dcbaa.phys);
    wr64(hc.op + 0x18, hc.command.phys | 1u);
    wr32(hc.op + 0x38, hc.max_slots);
    barrier();
    xhci_dma_wmb();
    wr32(hc.op, 1u);
    if (wait32(hc.op + 4, 1u, 0) < 0)
        return -1;
    printk("xHCI: running slots=%u ports=%u contexts=%u scratchpads=%u\n",
           hc.max_slots, hc.max_ports, hc.context_size, scratch_count);
    return 0;
}

/* Public helpers for VFS */
struct block_dev *xhci_get_block_dev(int idx)
{
    int seen = 0;
    for (int ci = 0; ci < n_hcs; ci++) {
        struct xhci_controller *c = &hcs[ci];
        for (int i = 0; i < c->max_ports; i++) {
            struct xhci_device *d = &c->devices[i];
            if (d->active && d->dev_type == DEV_TYPE_MSC) {
                if (seen == idx) return d->blk;
                seen++;
            }
        }
    }
    return 0;
}

int xhci_block_count(void)
{
    int n = 0;
    for (int ci = 0; ci < n_hcs; ci++) {
        struct xhci_controller *c = &hcs[ci];
        for (int i = 0; i < c->max_ports; i++)
            if (c->devices[i].active && c->devices[i].dev_type == DEV_TYPE_MSC) n++;
    }
    return n;
}

int xhci_storage_read(uint64_t lba, uint32_t count, void *buf)
{
    struct block_dev *bd = xhci_get_block_dev(0);
    if (!bd) return -1;
    return blk_read(bd, lba, count, buf);
}

static void xhci_switch_ports(struct pci_device *pdev)
{
    /* Intel port-switching quirk; newer PCHs use 0xD0/0xD8 for
       other purposes. Mask with XUSB2PRM (0xD4) and USB3PRM (0xDC)
       instead of writing 0xFFFFFFFF. */
    if (pdev->vendor != 0x8086)
        return;
    if (pdev->device != 0x1E31 && pdev->device != 0x9C31)
        return;
    uint32_t v, mask;
    v = pci_read32(pdev->bus, pdev->dev, pdev->func, 0xD0);
    mask = pci_read32(pdev->bus, pdev->dev, pdev->func, 0xD4);
    printk("xHCI: XUSB2PR before 0x%x mask 0x%x\n", v, mask);
    pci_write32(pdev->bus, pdev->dev, pdev->func, 0xD0, v & mask);
    v = pci_read32(pdev->bus, pdev->dev, pdev->func, 0xD0);
    printk("xHCI: XUSB2PR after 0x%x\n", v);
    v = pci_read32(pdev->bus, pdev->dev, pdev->func, 0xD8);
    mask = pci_read32(pdev->bus, pdev->dev, pdev->func, 0xDC);
    printk("xHCI: USB3_PSSEN before 0x%x mask 0x%x\n", v, mask);
    pci_write32(pdev->bus, pdev->dev, pdev->func, 0xD8, v & mask);
    v = pci_read32(pdev->bus, pdev->dev, pdev->func, 0xD8);
    printk("xHCI: USB3_PSSEN after 0x%x\n", v);
}

static int xhci_enumerate_port(struct xhci_controller *c, uint8_t port)
{
    struct xhci_device *dev = &c->devices[port - 1];
    if (dev->active) return 0;
    dev->port = port;
    dev->ctrl = c;
    if (reset_port(c, port, &dev->speed) < 0)
        return -1;
    printk("xHCI: port %u speed %u\n", port, dev->speed);
    int addr_ok = 0;
    for (int tries = 0; tries < 2; tries++) {
        if (address_device(dev) == 0) { addr_ok = 1; break; }
        if (tries == 0)
            printk("xHCI: port %u address retry\n", port);
        xhci_mdelay(100);
        if (reset_port(c, port, &dev->speed) < 0) break;
    }
    if (!addr_ok) {
        printk("xHCI: port %u address failed\n", port);
        return -1;
    }
    uint8_t dev_desc_try[18];
    uint8_t cfg_head_try[9];
    int is_hid = 0, is_msc = 0, is_hub = 0;
    if (control_transfer(dev, 0x80, 6, 0x0100, 0, dev_desc_try, 18) == 0 &&
        control_transfer(dev, 0x80, 6, 0x0200, 0, cfg_head_try, 9) == 0) {
        printk("xHCI: port %u dev vid=%04x pid=%04x cls=%u sub=%u proto=%u\n",
               port,
               (unsigned)(dev_desc_try[8] | (dev_desc_try[9] << 8)),
               (unsigned)(dev_desc_try[10] | (dev_desc_try[11] << 8)),
               dev_desc_try[4], dev_desc_try[5], dev_desc_try[6]);
        dev->usb_vid = (uint16_t)(dev_desc_try[8] | (dev_desc_try[9] << 8));
        dev->usb_pid = (uint16_t)(dev_desc_try[10] | (dev_desc_try[11] << 8));
        uint16_t tot = cfg_head_try[2] | ((uint16_t)cfg_head_try[3] << 8);
        if (tot >= 9 && tot <= 512) {
            uint8_t cfg_try[512];
            if (control_transfer(dev, 0x80, 6, 0x0200, 0, cfg_try, tot) == 0) {
                for (uint16_t off = 0; off + 9 <= tot && cfg_try[off] >= 2; off += cfg_try[off]) {
                    if (cfg_try[off+1] != 4 || cfg_try[off] < 9) continue;
                    uint8_t cls = cfg_try[off+5], sub = cfg_try[off+6], proto = cfg_try[off+7];
                    printk("xHCI: port %u iface %u cls=%u sub=%u proto=%u eps=%u\n",
                           port, cfg_try[off+2], cls, sub, proto, cfg_try[off+4]);
                    if (cls == 3 && sub == 1 && (proto == 1 || proto == 2)) is_hid = 1;
                    if (cls == 8 && sub == 6 && proto == 0x50) is_msc = 1;
                    if (cls == 9) is_hub = 1;
                }
            }
        }
    }
    if (is_hid && !is_msc) {
        if (configure_hid(dev) == 0) { queue_interrupt(dev); queue_interrupt_ep(dev, 1); return 0; }
        printk("xHCI: controller port %u HID configure failed\n", port);
    } else if (is_msc) {
        msc_apply_quirks(dev);
        if (configure_msc(dev) == 0) return 0;
        printk("xHCI: controller port %u MSC configure failed\n", port);
    } else if (is_hub) {
        printk("xHCI: controller port %u is hub (not yet supported)\n", port);
    } else {
        printk("xHCI: controller port %u unsupported class (not HID/MSC/hub)\n", port);
    }
    xhci_detach(dev);
    return -1;
}

int xhci_probe(struct pci_device *pdev)
{
    if (pdev->class_code != 0x0c || pdev->subclass != 0x03 ||
        pdev->prog_if != 0x30)
        return -1;
    if (n_hcs >= XHCI_MAX_CONTROLLERS)
        return -1;
    /* Avoid double-probing same bar */
    uint64_t bar = pci_bar_addr(pdev, 0);
    if (!bar || (pdev->bar[0] & 1))
        return -1;
    /* Dedup by physical BAR: two PCI functions may expose the same HC
       (e.g. AMD 1022:1639 funcs 3+4 at one BAR). Comparing mapped VAs
       never matches; the duplicate probe then resets the HC under the
       first controller's device contexts. bar_phys is recorded only
       after a successful start, so a failed probe may be retried. */
    for (int i = 0; i < n_hcs; i++) {
        if (hcs[i].bar_phys && hcs[i].bar_phys == bar) {
            printk("xHCI: skipping duplicate function for BAR 0x%lx (same HC)\n",
                   (unsigned long)bar);
            return -1;
        }
    }
    cur_hc = &hcs[n_hcs];
    memset(cur_hc, 0, sizeof(*cur_hc));
    /* Port switching quirk - must be before HC init */
    xhci_switch_ports(pdev);
    uint32_t command_reg = pci_read32(pdev->bus, pdev->dev, pdev->func, 0x04);
    pci_write32(pdev->bus, pdev->dev, pdev->func, 0x04,
                (command_reg & 0xFFFFu) | (1u << 1) | (1u << 2));
    cur_hc->mmio = (volatile uint8_t *)vmm_mmap_phys(bar, 16,
                                                MMU_WRITE);
    if (!cur_hc->mmio || controller_start() < 0) {
        printk("xHCI: controller %d initialization failed\n", n_hcs);
        cur_hc->mmio = 0;
        cur_hc = NULL;
        return -1;
    }
    cur_hc->ready = 1;
    cur_hc->bar_phys = bar;
    /* Count it now: IRQ setup and inline HID dispatch both search hcs[]. */
    n_hcs++;
    /* Try to enable interrupt mode (polling remains fallback). */
    if (XHCI_ENABLE_IRQ)
        (void)xhci_setup_irq(cur_hc, pdev);
    printk("xHCI: controller %d at bar 0x%lx slots=%u ports=%u irq %s (vector 0x%x gsi %u)\n",
           n_hcs - 1, bar, cur_hc->max_slots, cur_hc->max_ports,
           cur_hc->irq_enabled ? "enabled" : "polling",
           cur_hc->irq_vector, cur_hc->irq_gsi);
    /* After Run, wait for link-up / debounce. Real USB3 ports need tens to
       hundreds of ms of link training after HCRST; USB2 ports need debounce.
       QEMU masks this because it has instant link-up. */
    xhci_mdelay(200);
    for (uint8_t port = 1; port <= cur_hc->max_ports; port++) {
        volatile uint8_t *p = cur_hc->op + 0x400 + (uint32_t)(port - 1) * 0x10;
        uint32_t v = rd32(p);
        if (!(v & PORTSC_CCS)) continue;
        uint8_t spd = (uint8_t)((v >> 10) & 0xf);
        uint8_t pls = (uint8_t)((v & PORTSC_PLS_MASK) >> 5);
        printk("xHCI: port %u CCS=1 speed=%u pls=%u\n", port, spd, pls);
        if (spd >= 4) {
            /* USB3: wait for PLS=U0 before reset */
            int u0 = 0;
            for (int i = 0; i < 100; i++) {
                xhci_mdelay(10);
                v = rd32(p);
                if ((v & PORTSC_PLS_MASK) == PORTSC_PLS_U0) { u0 = 1; break; }
            }
            if (!u0)
                printk("xHCI: port %u USB3 not in U0 yet (pls=%u), proceeding anyway\n",
                       port, pls);
        }
    }
    for (uint8_t port = 1; port <= cur_hc->max_ports; port++) {
        xhci_enumerate_port(cur_hc, port);
    }
    cur_hc->ready = 1;
    cur_hc = NULL;
    return 0;
}
