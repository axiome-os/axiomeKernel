#ifndef AXIOME_ICMP_H
#define AXIOME_ICMP_H

#include <stdint.h>
#include "net_buf.h"
#include "netdev.h"
#include "net_util.h"

#define ICMP_ECHO_REQUEST 8
#define ICMP_ECHO_REPLY   0
#define ICMP_TIME_EXCEEDED 11

struct icmp_hdr {
    uint8_t  type;
    uint8_t  code;
    uint16_t checksum;
    /* The rest varies by type — for echo: id + seq */
} __attribute__((packed));

struct icmp_echo {
    struct icmp_hdr h;
    uint16_t id;
    uint16_t seq;
    uint8_t  pad[8];
} __attribute__((packed));

/* ICMP transaction types tracked by the single global request state. */
enum icmp_xact_type
{
    ICMP_XACT_NONE = 0,
    ICMP_XACT_ECHO,       /* waiting for an echo reply from g_icmp_dst */
    ICMP_XACT_PROBE,      /* traceroute probe: echo reply or time exceeded */
};

/* Initialise ICMP: registers IP protocol handler. */
void icmp_init(void);

/* Called when an ICMP packet arrives. */
void icmp_rx(struct netdev *dev, ip4_addr_t src, ip4_addr_t dst, struct mbuf *m);

/* Send an ICMP echo request to `dst` (network byte order) and block until a
   matching reply (or `timeout_ms` elapses).  Returns 0 on success and stores
   the round-trip time in microseconds in *rtt_us (may be NULL). */
int icmp_echo(ip4_addr_t dst, uint32_t timeout_ms, uint32_t *rtt_us);

/*
 * Send an ICMP echo request to `dst` with IP TTL forced to `ttl`, and block
 * until a matching reply or `timeout_ms`.  Returns:
 *   0  echo reply received from `dst` (destination reached); *rtt_us set
 *   1  ICMP Time Exceived received from a router; *src_out set to the router
 *   -1 timeout or error.
 * Only one ICMP transaction (ping or probe) can be outstanding at a time.
 */
int icmp_probe(ip4_addr_t dst, uint8_t ttl, uint32_t timeout_ms,
               ip4_addr_t *src_out, uint32_t *rtt_us);

#endif
