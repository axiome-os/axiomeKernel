/* kernel/drm/axw_dev.c — /devices/axw-0 display protocol device.
   Multiplexes axw protocol messages between the display server (compositor)
   and GUI clients. Each open() creates a connection; the first opener
   becomes the server (compositor). read()/write() carry axw_msg_hdr frames.
   Per-connection state is stored in g_conns[] and associated with the fd
   via struct vfs_file.priv (set by syscall.c sys_open). */

#include "drm/axw_dev.h"
#include "userspace/libaxw/axw-protocol.h"
#include "drm/drm_ioctl.h"
#include "driver.h"
#include "slab.h"
#include "printk.h"
#include "spinlock.h"
#include "string.h"
#include "sched.h"
#include "vfs.h"
#include "syscall.h"
#include <stddef.h>

#define AXW_MAX_CONNS 16
#define AXW_QUEUE_DEPTH 64

struct axw_conn {
    int used;
    int refs;               /* number of fds referencing this connection */
    int is_server;          /* first opener = compositor */
    int pid;                /* pid of the process that opened this conn */
    uint32_t id;            /* connection id (1-based) */
    struct axw_msg_hdr rxq[AXW_QUEUE_DEPTH];
    uint32_t rx_args[AXW_QUEUE_DEPTH][AXW_MAX_ARGS];
    uint8_t rx_payload[AXW_QUEUE_DEPTH][AXW_MAX_ARGS * 4];
    int rx_tail, rx_count;  /* read cursor + queued message count */
    spinlock_t lock;
};

static struct axw_conn g_conns[AXW_MAX_CONNS];
static int g_server_conn = -1; /* index into g_conns */
/* Table lock for open/close/refcount/server election. Per-conn queues
   keep using c->lock; fd-held refs guarantee a conn is not memset
   while a reader/writer is using it. */
static spinlock_t s_axw_lock = SPINLOCK_INIT;

static struct axw_conn *conn_at(int index)
{
    if (index < 0 || index >= AXW_MAX_CONNS)
        return 0;
    unsigned long flags = spin_lock_irq(&s_axw_lock);
    struct axw_conn *c = &g_conns[index];
    struct axw_conn *r = c->used ? c : 0;
    spin_unlock_irq(&s_axw_lock, flags);
    return r;
}

struct axw_conn *axw_dev_conn_at(int index)
{
    return conn_at(index);
}

/* Pid of the process that opened connection `conn_id` (or -1).
   Connection ids are unique per open (monotonic counter), never
   reused, so userspace caches keyed by conn_id cannot alias a
   later connection in the same slot. */
int axw_dev_conn_pid(uint32_t conn_id)
{
    for (int i = 0; i < AXW_MAX_CONNS; i++)
    {
        struct axw_conn *c = conn_at(i);
        if (c && c->id == conn_id)
            return c->pid;
    }
    return -1;
}

int axw_dev_conn_readable(int index)
{
    struct axw_conn *c = conn_at(index);
    if (!c)
        return 0;
    unsigned long flags = spin_lock_irq(&c->lock);
    int r = c->rx_count > 0;
    spin_unlock_irq(&c->lock, flags);
    return r;
}

static uint32_t g_axw_next_conn_id;

/* AXW_IOC_CONN_PID: arg = struct axw_conn_pid* (in: conn_id, out: pid). */
long axw_dev_ioctl(int conn_index, uint32_t op, void *arg)
{
    (void)conn_index;
    if (op != AXW_IOC_CONN_PID || !arg)
        return -22;
    struct axw_conn_pid req;
    if (copy_from_user(&req, arg, sizeof(req)) < 0)
        return -14;
    req.pid = axw_dev_conn_pid(req.conn_id);
    if (req.pid < 0)
        return -2;
    if (copy_to_user(arg, &req, sizeof(req)) < 0)
        return -14;
    return 0;
}

/* Number of live connections. */
int axw_dev_conn_count(void)
{
    int n = 0;
    for (int i = 0; i < AXW_MAX_CONNS; i++)
        if (conn_at(i))
            n++;
    return n;
}

void axw_dev_ref_conn(int index)
{
    if (index < 0 || index >= AXW_MAX_CONNS)
        return;
    unsigned long flags = spin_lock_irq(&s_axw_lock);
    if (g_conns[index].used)
        g_conns[index].refs++;
    spin_unlock_irq(&s_axw_lock, flags);
}

long axw_dev_read_conn(struct axw_conn *c, void *buf, size_t len)
{
    if (!c || !buf || len == 0)
        return -1;
    unsigned long flags = spin_lock_irq(&c->lock);
    if (c->rx_count == 0)
    {
        spin_unlock_irq(&c->lock, flags);
        return 0; /* empty, non-blocking */
    }
    int idx = c->rx_tail;
    const struct axw_msg_hdr *h = &c->rxq[idx];
    uint16_t total = h->size;
    if (total > (uint16_t)len)
        total = (uint16_t)len;
    __builtin_memcpy(buf, h, total);
    size_t args_size = (size_t)(h->size - AXW_HDR_SIZE);
    if (args_size > 0 && total > AXW_HDR_SIZE)
    {
        size_t copy = args_size < (size_t)(total - AXW_HDR_SIZE) ?
                          args_size : (size_t)(total - AXW_HDR_SIZE);
        __builtin_memcpy((uint8_t *)buf + AXW_HDR_SIZE, c->rx_args[idx], copy);
    }
    c->rx_tail = (c->rx_tail + 1) % AXW_QUEUE_DEPTH;
    c->rx_count--;
    spin_unlock_irq(&c->lock, flags);
    return (long)total;
}

long axw_dev_write_conn(struct axw_conn *c, const void *buf, size_t len)
{
    if (!c || !buf || len < sizeof(struct axw_msg_hdr))
        return -1;
    const struct axw_msg_hdr *h = (const struct axw_msg_hdr *)buf;
    uint16_t total = h->size;
    /* The per-message slots hold AXW_MAX_ARGS uint32 args (64 B). The
       old check only bounded total by the write length, so a client
       could memcpy tens of KB over neighbouring g_conns[] slots. */
    if (total < AXW_HDR_SIZE ||
        total > AXW_HDR_SIZE + AXW_MAX_ARGS * 4 ||
        (size_t)total > len)
        return -1;

    if (c->is_server)
    {
        /* Route server events by owner.  Surface-targeted events carry
           the owning pid in the high bits of sender_id (the same
           encoding used for client object ids); delivering them to every
           connection leaked keystrokes/pointer input to all apps.  Global
           objects (bit 31 set, e.g. AXW_ID_OUTPUT) remain broadcasts. */
        uint32_t sender_id = h->sender_id;
        uint32_t target_pid = 0;
        int targeted = (sender_id < 0x80000000u);
        if (targeted)
            target_pid = (sender_id >> 16) & 0x7FFFu;
        int delivered = 0;
        int dropped = 0;
        for (int i = 0; i < AXW_MAX_CONNS; i++)
        {
            struct axw_conn *t = conn_at(i);
            if (!t || t->is_server)
                continue;
            if (targeted && ((uint32_t)(t->pid & 0x7FFF) != target_pid))
                continue;
            unsigned long f2 = spin_lock_irq(&t->lock);
            if (t->rx_count < AXW_QUEUE_DEPTH)
            {
                /* Index relative to the read cursor. There is no separate
                   write cursor: the slot after the last queued message is
                   always (rx_tail + rx_count). Using a fixed base instead
                   makes the writer desynchronise from rx_tail as soon as
                   the queue drains once. */
                int idx = (t->rx_tail + t->rx_count) % AXW_QUEUE_DEPTH;
                __builtin_memcpy(&t->rxq[idx], h, sizeof(*h));
                /* Kernel-stamped sender identity (client value ignored). */
                t->rxq[idx].conn_id = c->id;
                size_t args_size = (size_t)(total - AXW_HDR_SIZE);
                if (args_size > 0)
                    __builtin_memcpy(t->rx_args[idx],
                                     (const uint8_t *)buf + AXW_HDR_SIZE,
                                     args_size);
                t->rx_count++;
                delivered++;
            }
            else
            {
                dropped++;
            }
            spin_unlock_irq(&t->lock, f2);
        }
        if (delivered > 0 && dropped > 0)
            return -1; /* some clients dropped the message */
        return delivered > 0 ? (long)total : -1;
    }
    else
    {
        /* Client -> server: deliver to server connection */
        int srv_idx;
        {
            unsigned long f3 = spin_lock_irq(&s_axw_lock);
            srv_idx = g_server_conn;
            spin_unlock_irq(&s_axw_lock, f3);
        }
        if (srv_idx < 0)
            return -1;
        /* Authenticate surface-shaped sender ids against the sending
           connection's pid: surface ids encode (pid&0x7FFF)<<16|seq
           (libaxw), and the server derives ownership from them - a
           raw client could forge any victim's surface id. Well-known
           globals (>= 0x80000000, AXW_ID_*) pass through. */
        {
            uint32_t sid;
            __builtin_memcpy(&sid, buf, 4);
            if (sid < 0x80000000u &&
                (int)((sid >> 16) & 0x7FFFu) != (c->pid & 0x7FFF))
                return -1;
        }
        struct axw_conn *srv = conn_at(srv_idx);
        if (!srv)
            return -1;
        unsigned long f2 = spin_lock_irq(&srv->lock);
        if (srv->rx_count < AXW_QUEUE_DEPTH)
        {
            int idx = (srv->rx_tail + srv->rx_count) % AXW_QUEUE_DEPTH;
            __builtin_memcpy(&srv->rxq[idx], h, sizeof(*h));
            srv->rxq[idx].conn_id = c->id;   /* kernel-stamped sender */
            size_t args_size = (size_t)(total - AXW_HDR_SIZE);
            if (args_size > 0)
                __builtin_memcpy(srv->rx_args[idx],
                                 (const uint8_t *)buf + AXW_HDR_SIZE,
                                 args_size);
            /* Keep the sender_id set by the client (AXW_ID_SHM, AXW_ID_COMPOSITOR, etc.) */
            srv->rx_count++;
            spin_unlock_irq(&srv->lock, f2);
            return (long)total;
        }
        spin_unlock_irq(&srv->lock, f2);
        return -1;
    }
}

int axw_dev_open_conn(int pid, int is_system)
{
    unsigned long flags = spin_lock_irq(&s_axw_lock);
    int found = -1;
    uint32_t found_id = 0;
    int became_server = 0;
    for (int i = 0; i < AXW_MAX_CONNS; i++)
    {
        if (!g_conns[i].used)
        {
            struct axw_conn *c = &g_conns[i];
            __builtin_memset(c, 0, sizeof(*c));
            c->used = 1;
            c->refs = 1;
            c->pid = pid;
            c->id = ++g_axw_next_conn_id;
            c->rx_tail = 0;
            c->rx_count = 0;
            c->lock.locked = 0;
            found = i;
            found_id = c->id;
            /* Only a SYSTEM process may claim the server role: the
               first opener previously became the trusted compositor
               endpoint (receiving every client's messages) with no
               credential check at all. */
            if (g_server_conn < 0 && is_system)
            {
                c->is_server = 1;
                g_server_conn = i;
                became_server = 1;
            }
            break;
        }
    }
    spin_unlock_irq(&s_axw_lock, flags);
    if (found >= 0)
    {
        if (became_server)
            printk("AXW: connection %u became server\n", found_id);
        else
            printk("AXW: connection %u (client)\n", found_id);
    }
    return found;
}

void axw_dev_close_conn(int conn_index)
{
    if (conn_index < 0 || conn_index >= AXW_MAX_CONNS)
        return;
    unsigned long flags = spin_lock_irq(&s_axw_lock);
    struct axw_conn *c = &g_conns[conn_index];
    if (!c->used)
    {
        spin_unlock_irq(&s_axw_lock, flags);
        return;
    }
    if (--c->refs > 0)
    {
        spin_unlock_irq(&s_axw_lock, flags);
        return; /* other fds still reference it */
    }
    if (c->is_server && g_server_conn == conn_index)
        g_server_conn = -1;
    __builtin_memset(c, 0, sizeof(*c));
    spin_unlock_irq(&s_axw_lock, flags);
}

int axw_dev_server_id(void)
{
    unsigned long flags = spin_lock_irq(&s_axw_lock);
    int r = g_server_conn;
    spin_unlock_irq(&s_axw_lock, flags);
    return r;
}

static long axw_dev_read(struct device *d, uint64_t off, void *buf, size_t len)
{
    (void)d; (void)off;
    /* The caller (syscall.c) passes the conn via a side channel.
       For now, this is unused; routing is done in sys_read/sys_write. */
    return -1;
}

static long axw_dev_write(struct device *d, uint64_t off,
                          const void *buf, size_t len)
{
    (void)d; (void)off;
    return -1;
}

static long axw_dev_mmap(struct device *d, uint64_t off, uint64_t virt,
                         size_t len, uint64_t flags)
{
    (void)d; (void)off; (void)virt; (void)len; (void)flags;
    return -1;
}

static struct dev_ops axw_ops = {
    .read  = axw_dev_read,
    .write = axw_dev_write,
    .mmap  = axw_dev_mmap,
};

void axw_dev_init(void)
{
    if (device_find("axw0"))
        return;
    struct device *d = (struct device *)kmalloc(sizeof(struct device));
    if (!d)
        return;
    __builtin_memset(d, 0, sizeof(*d));
    const char *n = "axw0";
    for (int i = 0; n[i] && i < 31; i++)
        d->name[i] = n[i];
    d->major = 229;
    d->minor = 0;
    d->type = DEV_CHAR;
    d->ops = axw_ops;
    device_register(d);
    printk("DRV: axw0 -> /devices/axw0 (axw display protocol)\n");
}
