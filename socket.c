#include "socket.h"
#include "udp.h"
#include "tcp.h"
#include "netdev.h"
#include "net_util.h"
#include "printk.h"
#include "sched.h"
#include "vfs.h"
#include "string.h"
#include "spinlock.h"

/* Socket table: refcounted entries referenced by per-thread FD_SOCKET
   descriptors (priv = entry index + 1). Previously the table index was
   handed to userspace directly as a global, unauthenticated fd: any
   process could guess/use/close any other's socket, and exit leaked
   entries forever. Now ownership is the fd table itself: dup/fork
   share via refcount, close/exit release, and an fd number is only
   meaningful in its owner's table. */
static struct sock_entry g_sock_table[SOCKET_TABLE_SIZE];
/* Table lock only: transport calls (which may block/yield) run on a
   snapshot taken under this lock, with a held entry ref. */
static spinlock_t s_sock_lock = SPINLOCK_INIT;

/* Caller holds s_sock_lock. */
static int sock_alloc_locked(void)
{
    for (int i = 0; i < SOCKET_TABLE_SIZE; i++)
    {
        if (!g_sock_table[i].in_use)
        {
            /* Clear stale proto/handle/peer: the entry is published
               in_use=1 immediately, and a racer snapshotting in the
               window before create fills it would otherwise see the
               previous occupant's transport handle. */
            memset(&g_sock_table[i], 0, sizeof(g_sock_table[i]));
            g_sock_table[i].in_use = 1;
            g_sock_table[i].refcount = 1;   /* the creating fd's ref */
            return i;
        }
    }
    return -1;
}

void sock_ref_entry(int entry)
{
    if (entry < 0 || entry >= SOCKET_TABLE_SIZE)
        return;
    unsigned long flags = spin_lock_irq(&s_sock_lock);
    if (g_sock_table[entry].in_use)
        g_sock_table[entry].refcount++;
    spin_unlock_irq(&s_sock_lock, flags);
}

void sock_release_entry(int entry)
{
    if (entry < 0 || entry >= SOCKET_TABLE_SIZE)
        return;
    int proto = SOCK_PROTO_NONE, handle = -1;
    unsigned long flags = spin_lock_irq(&s_sock_lock);
    struct sock_entry *se = &g_sock_table[entry];
    if (!se->in_use)
    {
        spin_unlock_irq(&s_sock_lock, flags);
        return;
    }
    if (--se->refcount > 0)
    {
        spin_unlock_irq(&s_sock_lock, flags);
        return;
    }
    proto = se->proto;
    handle = se->handle;
    memset(se, 0, sizeof(*se));
    spin_unlock_irq(&s_sock_lock, flags);

    if (proto == SOCK_PROTO_UDP)
        udp_close(handle);
    else if (proto == SOCK_PROTO_TCP)
        tcp_close(handle);
}

/* Resolve a per-thread fd to a table entry index, or -1. */
static int sock_resolve(int fd)
{
    struct thread *t = sched_current();
    if (!t || fd < 0 || fd >= MAX_FD)
        return -1;
    struct vfs_file *f = &t->fds[fd];
    if (!f->used || f->kind != FD_SOCKET)
        return -1;
    int entry = (int)(uintptr_t)f->priv - 1;
    if (entry < 0 || entry >= SOCKET_TABLE_SIZE)
        return -1;
    return entry;
}

/* Snapshot (proto, handle, peer) under the table lock AND take a held
   ref (returned via entry_out): the entry/transport handle stay valid
   for the duration of the operation even if another fd referencing
   the same entry is closed concurrently. -1 if invalid. */
static int sock_snapshot_get(int fd, int *entry_out, int *proto_out,
                             int *handle_out, ip4_addr_t *peer_ip_out,
                             uint16_t *peer_port_out)
{
    int entry = sock_resolve(fd);
    if (entry < 0)
        return -1;
    unsigned long flags = spin_lock_irq(&s_sock_lock);
    struct sock_entry *se = &g_sock_table[entry];
    int ok = se->in_use;
    if (ok)
    {
        se->refcount++;
        if (entry_out) *entry_out = entry;
        *proto_out = se->proto;
        *handle_out = se->handle;
        if (peer_ip_out) *peer_ip_out = se->peer_ip;
        if (peer_port_out) *peer_port_out = se->peer_port;
    }
    spin_unlock_irq(&s_sock_lock, flags);
    return ok ? 0 : -1;
}

void socket_init(void)
{
    memset(g_sock_table, 0, sizeof(g_sock_table));
}

/* Allocate a transport socket + table entry (refcount=1 for the fd
   the caller is about to attach). Returns 0 on success. */
int sock_create_entry(int domain, int type, int *entry_out)
{
    if (domain != AF_INET || !entry_out)
        return -1;

    unsigned long flags = spin_lock_irq(&s_sock_lock);
    int entry = sock_alloc_locked();
    spin_unlock_irq(&s_sock_lock, flags);
    if (entry < 0)
        return -1;

    int handle;
    int proto_kind;
    if (type == SOCK_DGRAM)
    {
        handle = udp_socket();
        proto_kind = SOCK_PROTO_UDP;
    }
    else if (type == SOCK_STREAM)
    {
        handle = tcp_socket();
        proto_kind = SOCK_PROTO_TCP;
    }
    else
    {
        handle = -1;
        proto_kind = SOCK_PROTO_NONE;
    }
    if (handle < 0)
    {
        flags = spin_lock_irq(&s_sock_lock);
        memset(&g_sock_table[entry], 0, sizeof(g_sock_table[entry]));
        spin_unlock_irq(&s_sock_lock, flags);
        return -1;
    }

    flags = spin_lock_irq(&s_sock_lock);
    g_sock_table[entry].proto = proto_kind;
    g_sock_table[entry].handle = handle;
    {
        struct thread *t = sched_current();
        g_sock_table[entry].owner_pid = t ? t->pid : 0;
    }
    spin_unlock_irq(&s_sock_lock, flags);
    *entry_out = entry;
    return 0;
}

/* Attach an entry to a new fd in the current thread. Returns the fd
   or -1 (entry ref dropped on failure). */
static int sock_attach_fd(int entry)
{
    struct thread *t = sched_current();
    if (!t)
    {
        sock_release_entry(entry);
        return -1;
    }
    for (int fd = 0; fd < MAX_FD; fd++)
    {
        if (!t->fds[fd].used)
        {
            t->fds[fd].used = 1;
            t->fds[fd].kind = FD_SOCKET;
            t->fds[fd].node = 0;
            t->fds[fd].off = 0;
            t->fds[fd].flags = 0;
            t->fds[fd].priv = (void *)(uintptr_t)(entry + 1);
            return fd;
        }
    }
    sock_release_entry(entry);
    return -1;
}

int sock_bind(int fd, const struct sockaddr *addr, int addrlen)
{
    int proto, handle, entry;
    if (sock_snapshot_get(fd, &entry, &proto, &handle, 0, 0) < 0)
        return -1;
    (void)addrlen;
    const struct sockaddr_in *sin = (const struct sockaddr_in *)addr;
    uint16_t port = be16toh(sin->sin_port);
    int r;
    if (proto == SOCK_PROTO_UDP)
        r = udp_bind(handle, port);
    else if (proto == SOCK_PROTO_TCP)
        r = tcp_bind(handle, port);
    else
        r = -1;
    sock_release_entry(entry);
    return r;
}

int sock_connect(int fd, const struct sockaddr *addr, int addrlen)
{
    int proto, handle, entry;
    if (sock_snapshot_get(fd, &entry, &proto, &handle, 0, 0) < 0)
        return -1;
    (void)addrlen;
    const struct sockaddr_in *sin = (const struct sockaddr_in *)addr;

    int r;
    if (proto == SOCK_PROTO_TCP)
    {
        r = tcp_connect(handle, sin->sin_addr, be16toh(sin->sin_port));
    }
    else if (proto == SOCK_PROTO_UDP)
    {
        /* Store peer for send/recv filtering, then register it with
           the UDP layer so RX is filtered to this peer. */
        unsigned long flags = spin_lock_irq(&s_sock_lock);
        if (g_sock_table[entry].in_use)
        {
            g_sock_table[entry].peer_ip = sin->sin_addr;
            g_sock_table[entry].peer_port = be16toh(sin->sin_port);
            spin_unlock_irq(&s_sock_lock, flags);
            r = udp_connect(handle, sin->sin_addr,
                            be16toh(sin->sin_port));
        }
        else
        {
            spin_unlock_irq(&s_sock_lock, flags);
            r = -1;
        }
    }
    else
        r = -1;
    sock_release_entry(entry);
    return r;
}

int sock_listen(int fd)
{
    int proto, handle, entry;
    if (sock_snapshot_get(fd, &entry, &proto, &handle, 0, 0) < 0)
        return -1;
    int r = (proto == SOCK_PROTO_TCP) ? tcp_listen(handle) : -1;
    sock_release_entry(entry);
    return r;
}

int sock_accept(int fd)
{
    int proto, handle, entry;
    if (sock_snapshot_get(fd, &entry, &proto, &handle, 0, 0) < 0)
        return -1;
    if (proto != SOCK_PROTO_TCP)
    {
        sock_release_entry(entry);
        return -1;
    }

    int child = tcp_accept(handle);
    sock_release_entry(entry);
    if (child < 0)
        return -1;

    /* Wrap the child TCP socket in a new entry + fd. On any failure
       the child transport socket is closed (previously leaked when
       the fd table was full). */
    unsigned long flags = spin_lock_irq(&s_sock_lock);
    int new_entry = sock_alloc_locked();
    if (new_entry >= 0)
    {
        struct thread *t = sched_current();
        g_sock_table[new_entry].proto = SOCK_PROTO_TCP;
        g_sock_table[new_entry].handle = child;
        g_sock_table[new_entry].owner_pid = t ? t->pid : 0;
    }
    spin_unlock_irq(&s_sock_lock, flags);
    if (new_entry < 0)
    {
        tcp_close(child);
        return -1;
    }
    int new_fd = sock_attach_fd(new_entry);
    if (new_fd < 0)
    {
        /* attach dropped the entry ref (==1): freed + transport closed */
        return -1;
    }
    return new_fd;
}

long sock_send(int fd, const void *buf, size_t len)
{
    int proto, handle, entry;
    ip4_addr_t peer_ip;
    uint16_t peer_port;
    if (sock_snapshot_get(fd, &entry, &proto, &handle,
                         &peer_ip, &peer_port) < 0)
        return -1;
    long r;
    if (proto == SOCK_PROTO_TCP)
        r = tcp_send(handle, buf, len);
    else if (proto == SOCK_PROTO_UDP)
        r = udp_sendto(handle, peer_ip, peer_port, buf, len);
    else
        r = -1;
    sock_release_entry(entry);
    return r;
}

long sock_sendto(int fd, const void *buf, size_t len,
                 const struct sockaddr *addr, int addrlen)
{
    int proto, handle, entry;
    ip4_addr_t peer_ip;
    uint16_t peer_port;
    if (sock_snapshot_get(fd, &entry, &proto, &handle,
                         &peer_ip, &peer_port) < 0)
        return -1;

    if (addr && addrlen >= (int)sizeof(struct sockaddr_in))
    {
        const struct sockaddr_in *sin = (const struct sockaddr_in *)addr;
        peer_ip = sin->sin_addr;
        peer_port = be16toh(sin->sin_port);
    }

    long r;
    if (proto == SOCK_PROTO_TCP)
        r = tcp_send(handle, buf, len);   /* destination ignored */
    else if (proto == SOCK_PROTO_UDP)
        r = peer_port ? udp_sendto(handle, peer_ip, peer_port, buf, len) : -1;
    else
        r = -1;
    sock_release_entry(entry);
    return r;
}

int sock_ready(int fd, int events)
{
    int proto, handle, entry;
    if (sock_snapshot_get(fd, &entry, &proto, &handle, 0, 0) < 0)
        return 0x20; /* POLLNVAL */
    int rev = 0;
    if (events & 0x0001) /* POLLIN */
    {
        if (proto == SOCK_PROTO_UDP)
        {
            if (udp_datagram_ready(handle))
                rev |= 0x0001;
        }
        else if (proto == SOCK_PROTO_TCP)
        {
            if (tcp_readable(handle))
                rev |= 0x0001;
        }
    }
    if (events & 0x0004) /* POLLOUT */
        rev |= 0x0004;
    sock_release_entry(entry);
    return rev;
}

long sock_recv(int fd, void *buf, size_t max)
{
    int proto, handle, entry;
    if (sock_snapshot_get(fd, &entry, &proto, &handle, 0, 0) < 0)
        return -1;
    long r;
    if (proto == SOCK_PROTO_TCP)
        r = tcp_recv(handle, buf, max);
    else if (proto == SOCK_PROTO_UDP)
    {
        ip4_addr_t src_ip;
        uint16_t src_port;
        r = udp_recvfrom(handle, buf, max, &src_ip, &src_port);
    }
    else
        r = -1;
    sock_release_entry(entry);
    return r;
}

long sock_recvfrom(int fd, void *buf, size_t max,
                   struct sockaddr *addr, int *addrlen)
{
    int proto, handle, entry;
    if (sock_snapshot_get(fd, &entry, &proto, &handle, 0, 0) < 0)
        return -1;

    long r;
    if (proto == SOCK_PROTO_TCP)
    {
        r = tcp_recv(handle, buf, max);
    }
    else if (proto == SOCK_PROTO_UDP)
    {
        ip4_addr_t src_ip = 0;
        uint16_t src_port = 0;
        r = udp_recvfrom(handle, buf, max, &src_ip, &src_port);
        if (r >= 0 && addr && addrlen &&
            *addrlen >= (int)sizeof(struct sockaddr_in))
        {
            struct sockaddr_in sin;
            memset(&sin, 0, sizeof(sin));
            sin.sin_family = AF_INET;
            sin.sin_port = htobe16(src_port);
            sin.sin_addr = src_ip;
            memcpy(addr, &sin, sizeof(sin));
            *addrlen = (int)sizeof(sin);
        }
    }
    else
        r = -1;
    sock_release_entry(entry);
    return r;
}

int sock_shutdown(int fd, int how)
{
    int proto, handle, entry;
    if (sock_snapshot_get(fd, &entry, &proto, &handle, 0, 0) < 0)
        return -1;
    int r;
    if (proto == SOCK_PROTO_TCP)
        r = tcp_shutdown(handle, how);
    else
        r = 0;   /* datagram sockets have nothing to half-close */
    sock_release_entry(entry);
    return r;
}

int sock_getsockname(int fd, struct sockaddr *addr, int *addrlen)
{
    int proto, handle, entry;
    if (!addr || !addrlen)
        return -1;
    if (sock_snapshot_get(fd, &entry, &proto, &handle, 0, 0) < 0)
        return -1;
    if (*addrlen < (int)sizeof(struct sockaddr_in))
    {
        sock_release_entry(entry);
        return -1;
    }

    ip4_addr_t ip = 0;
    uint16_t port = 0;
    if (proto == SOCK_PROTO_TCP)
    {
        tcp_local_addr(handle, &ip, &port);
    }
    else if (proto == SOCK_PROTO_UDP)
    {
        port = udp_local_port(handle);
        struct netdev *dev = netdev_up();
        ip = dev ? dev->ip : 0;
    }

    struct sockaddr_in sin;
    memset(&sin, 0, sizeof(sin));
    sin.sin_family = AF_INET;
    sin.sin_port = htobe16(port);
    sin.sin_addr = ip;
    memcpy(addr, &sin, sizeof(sin));
    *addrlen = (int)sizeof(sin);
    sock_release_entry(entry);
    return 0;
}

int sock_close(int fd)
{
    int entry = sock_resolve(fd);
    if (entry < 0)
        return -1;
    struct thread *t = sched_current();
    if (t && fd < MAX_FD && t->fds[fd].kind == FD_SOCKET)
    {
        t->fds[fd].used = 0;
        t->fds[fd].kind = FD_FREE;
        t->fds[fd].node = 0;
        t->fds[fd].off = 0;
        t->fds[fd].priv = 0;
    }
    sock_release_entry(entry);
    return 0;
}
