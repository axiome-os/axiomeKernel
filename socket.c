#include "socket.h"
#include "udp.h"
#include "tcp.h"
#include "net_util.h"
#include "printk.h"
#include "sched.h"
#include "vfs.h"
#include "string.h"
#include "spinlock.h"

static struct sock_entry g_sock_table[SOCKET_TABLE_SIZE];
/* Table lock only: transport calls (which may block/yield) run on a
   snapshot taken under this lock. */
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
               window before sock_create fills it would otherwise
               see the previous occupant's transport handle. */
            memset(&g_sock_table[i], 0, sizeof(g_sock_table[i]));
            g_sock_table[i].in_use = 1;
            return i;
        }
    }
    return -1;
}

/* Snapshot (proto, handle, peer) under the table lock; -1 if invalid. */
static int sock_snapshot(int fd, int *proto_out, int *handle_out,
                         ip4_addr_t *peer_ip_out, uint16_t *peer_port_out)
{
    if (fd < 0 || fd >= SOCKET_TABLE_SIZE)
        return -1;
    unsigned long flags = spin_lock_irq(&s_sock_lock);
    struct sock_entry *se = &g_sock_table[fd];
    int ok = se->in_use;
    if (ok)
    {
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


int sock_create(int domain, int type, int proto)
{
    (void)proto;
    if (domain != AF_INET) return -1;

    unsigned long flags = spin_lock_irq(&s_sock_lock);
    int fd = sock_alloc_locked();
    spin_unlock_irq(&s_sock_lock, flags);
    if (fd < 0) return -1;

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
        g_sock_table[fd].in_use = 0;
        spin_unlock_irq(&s_sock_lock, flags);
        return -1;
    }

    flags = spin_lock_irq(&s_sock_lock);
    g_sock_table[fd].proto = proto_kind;
    g_sock_table[fd].handle = handle;
    {
        struct thread *t = sched_current();
        g_sock_table[fd].owner_pid = t ? t->pid : 0;
    }
    spin_unlock_irq(&s_sock_lock, flags);
    return fd;
}

int sock_bind(int fd, const struct sockaddr *addr, int addrlen)
{
    int proto, handle;
    if (sock_snapshot(fd, &proto, &handle, 0, 0) < 0)
        return -1;
    (void)addrlen;
    const struct sockaddr_in *sin = (const struct sockaddr_in *)addr;
    uint16_t port = be16toh(sin->sin_port);
    if (proto == SOCK_PROTO_UDP)
        return udp_bind(handle, port);
    if (proto == SOCK_PROTO_TCP)
        return tcp_bind(handle, port);
    return -1;
}

int sock_connect(int fd, const struct sockaddr *addr, int addrlen)
{
    int proto, handle;
    if (sock_snapshot(fd, &proto, &handle, 0, 0) < 0)
        return -1;
    (void)addrlen;
    struct sock_entry *se = &g_sock_table[fd];
    const struct sockaddr_in *sin = (const struct sockaddr_in *)addr;

    if (proto == SOCK_PROTO_TCP)
        return tcp_connect(handle, sin->sin_addr, be16toh(sin->sin_port));

    /* UDP: store peer address for send/recv and filter RX to it. */
    if (proto == SOCK_PROTO_UDP)
    {
        unsigned long flags = spin_lock_irq(&s_sock_lock);
        if (g_sock_table[fd].in_use)
        {
            g_sock_table[fd].peer_ip = sin->sin_addr;
            g_sock_table[fd].peer_port = be16toh(sin->sin_port);
            spin_unlock_irq(&s_sock_lock, flags);
            return udp_connect(handle, sin->sin_addr,
                               be16toh(sin->sin_port));
        }
        spin_unlock_irq(&s_sock_lock, flags);
        return -1;
    }

    return -1;
}

int sock_listen(int fd)
{
    int proto, handle;
    if (sock_snapshot(fd, &proto, &handle, 0, 0) < 0)
        return -1;
    if (proto == SOCK_PROTO_TCP)
        return tcp_listen(handle);
    return -1;
}

int sock_accept(int fd)
{
    int proto, handle;
    if (sock_snapshot(fd, &proto, &handle, 0, 0) < 0)
        return -1;
    if (proto != SOCK_PROTO_TCP) return -1;

    int child = tcp_accept(handle);
    if (child < 0) return -1;

    /* Wrap the child TCP socket in a new fd. */
    unsigned long flags = spin_lock_irq(&s_sock_lock);
    int new_fd = sock_alloc_locked();
    if (new_fd >= 0)
    {
        g_sock_table[new_fd].proto = SOCK_PROTO_TCP;
        g_sock_table[new_fd].handle = child;
    }
    spin_unlock_irq(&s_sock_lock, flags);
    return new_fd;
}

long sock_send(int fd, const void *buf, size_t len)
{
    int proto, handle;
    ip4_addr_t peer_ip;
    uint16_t peer_port;
    if (sock_snapshot(fd, &proto, &handle, &peer_ip, &peer_port) < 0)
        return -1;
    if (proto == SOCK_PROTO_TCP)
        return tcp_send(handle, buf, len);
    if (proto == SOCK_PROTO_UDP)
        return udp_sendto(handle, peer_ip, peer_port, buf, len);
    return -1;
}

long sock_recv(int fd, void *buf, size_t max)
{
    int proto, handle;
    if (sock_snapshot(fd, &proto, &handle, 0, 0) < 0)
        return -1;
    if (proto == SOCK_PROTO_TCP)
        return tcp_recv(handle, buf, max);
    if (proto == SOCK_PROTO_UDP)
    {
        ip4_addr_t src_ip;
        uint16_t src_port;
        return udp_recvfrom(handle, buf, max, &src_ip, &src_port);
    }
    return -1;
}

int sock_close(int fd)
{
    int proto, handle;
    unsigned long flags = spin_lock_irq(&s_sock_lock);
    if (fd < 0 || fd >= SOCKET_TABLE_SIZE || !g_sock_table[fd].in_use)
    {
        spin_unlock_irq(&s_sock_lock, flags);
        return -1;
    }
    proto = g_sock_table[fd].proto;
    handle = g_sock_table[fd].handle;
    g_sock_table[fd].in_use = 0;
    spin_unlock_irq(&s_sock_lock, flags);

    if (proto == SOCK_PROTO_UDP)
        udp_close(handle);
    else if (proto == SOCK_PROTO_TCP)
        tcp_close(handle);
    return 0;
}

/* Close every socket owned by `pid` (called from thread teardown).
   Previously nothing closed sockets on exit: a process that exited
   without explicit close leaked its fd + transport slot forever, so
   repeated short-lived clients permanently exhausted the tables. */
void sock_close_owner(int pid)
{
    if (pid <= 0)
        return;
    for (int fd = 0; fd < SOCKET_TABLE_SIZE; fd++)
    {
        int proto, handle;
        unsigned long flags = spin_lock_irq(&s_sock_lock);
        if (!g_sock_table[fd].in_use ||
            g_sock_table[fd].owner_pid != pid)
        {
            spin_unlock_irq(&s_sock_lock, flags);
            continue;
        }
        proto = g_sock_table[fd].proto;
        handle = g_sock_table[fd].handle;
        g_sock_table[fd].in_use = 0;
        g_sock_table[fd].owner_pid = 0;
        spin_unlock_irq(&s_sock_lock, flags);
        if (proto == SOCK_PROTO_UDP)
            udp_close(handle);
        else if (proto == SOCK_PROTO_TCP)
            tcp_close(handle);
    }
}
