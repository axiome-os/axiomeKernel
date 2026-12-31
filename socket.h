#ifndef AXIOME_SOCKET_H
#define AXIOME_SOCKET_H

#include <stdint.h>
#include <stddef.h>
#include "net_util.h"

#define AF_INET  2
#define SOCK_DGRAM  2
#define SOCK_STREAM 1

struct sockaddr {
    uint16_t sa_family;
    char     sa_data[14];
};

struct sockaddr_in {
    uint16_t sin_family;
    uint16_t sin_port;
    ip4_addr_t sin_addr;
    char     sin_zero[8];
};

/* Socket table entry — maps an fd to a socket. */
#define SOCKET_TABLE_SIZE 64

enum sock_proto { SOCK_PROTO_NONE = 0, SOCK_PROTO_UDP, SOCK_PROTO_TCP };

struct sock_entry {
    int        in_use;
    int        proto;     /* SOCK_PROTO_UDP / SOCK_PROTO_TCP */
    int        handle;    /* index into udp_sock / tcp_sock table */
    ip4_addr_t peer_ip;   /* connected peer (UDP) */
    uint16_t   peer_port;
    int        owner_pid; /* creating thread (informational) */
    volatile int refcount; /* fd references (dup/fork share entries) */
};

/* Initialise the socket layer. */
void socket_init(void);

/* Entry lifetime (FD_SOCKET integration): create allocates an entry
   with refcount=1 owned by the attaching fd; release drops it. */
int sock_create_entry(int domain, int type, int *entry_out);
void sock_ref_entry(int entry);
void sock_release_entry(int entry);

/* (Socket creation moved to sock_create_entry + fd attach in the
   syscall layer: sockets are FD_SOCKET descriptors now.) */

/* Bind a socket. */
int sock_bind(int fd, const struct sockaddr *addr, int addrlen);

/* Connect (TCP only). */
int sock_connect(int fd, const struct sockaddr *addr, int addrlen);

/* Listen + accept (TCP only). */
int sock_listen(int fd);
int sock_accept(int fd);

/* Send data. */
long sock_send(int fd, const void *buf, size_t len);

/* Send data with an optional destination address (UDP). TCP ignores addr
   and sends on its established connection. */
long sock_sendto(int fd, const void *buf, size_t len,
                 const struct sockaddr *addr, int addrlen);

/* Receive data. */
long sock_recv(int fd, void *buf, size_t max);

/* Receive data, filling addr/addrlen with the sender's address (UDP). */
long sock_recvfrom(int fd, void *buf, size_t max,
                   struct sockaddr *addr, int *addrlen);

/* Half-close: how = 0 (read), 1 (write) or 2 (both). */
int sock_shutdown(int fd, int how);

/* Fill addr with the local address/port bound to the socket. */
int sock_getsockname(int fd, struct sockaddr *addr, int *addrlen);

/* Close a socket. */
int sock_close(int fd);

/* Non-blocking readiness mask (POLLIN/POLLOUT/POLLHUP) for poll(). */
int sock_ready(int fd, int events);

#endif
