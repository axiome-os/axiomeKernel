#include "icmp.h"
#include "ipv4.h"
#include "arp.h"
#include "net_util.h"
#include "string.h"
#include "printk.h"
#include "sched.h"
#include "clock.h"
#include "spinlock.h"

/*
 * ICMP transaction state.  Only one ICMP transaction (ping or traceroute
 * probe) can be outstanding at a time: the id/seq/dst triple is global, so
 * two overlapping pings would otherwise accept/clobber each other's replies.
 * The lock is held across the wait loop (which yields) and is never taken
 * with IRQs off: icmp_rx never takes this lock, so holding it across yields
 * is deadlock-free on a single core.
 */
enum icmp_xact_type g_icmp_state = ICMP_XACT_NONE;
static volatile uint16_t g_icmp_id;
static volatile uint16_t g_icmp_seq;
static volatile int g_icmp_hit;          /* any matching reply received */
static volatile int g_icmp_ttl_exceeded; /* reply was Time Exceeded (probe) */
static volatile ip4_addr_t g_icmp_dst;   /* address we are probing */
static volatile ip4_addr_t g_icmp_src;   /* address that replied */
static volatile uint32_t g_icmp_rtt_us;
static spinlock_t g_icmp_lock = SPINLOCK_INIT;

void icmp_init(void)
{
    ip_proto_register(IP_PROTO_ICMP, (ip_proto_fn)icmp_rx);
}

void icmp_rx(struct netdev *dev, ip4_addr_t src, ip4_addr_t dst, struct mbuf *m)
{
    if (m->len < sizeof(struct icmp_hdr)) { mbuf_free(m); return; }

    struct icmp_hdr *icmph = (struct icmp_hdr *)(m->data + m->data_off);

    /* Verify the ICMP checksum before trusting type/id/seq (valid
       packets fold to a zero ones-complement sum). */
    if (inet_csum(icmph, (uint16_t)m->len) != 0)
    {
        mbuf_free(m);
        return;
    }

    if ((g_icmp_state == ICMP_XACT_ECHO || g_icmp_state == ICMP_XACT_PROBE) &&
        g_icmp_hit == 0 && icmph->type == ICMP_ECHO_REPLY && src == g_icmp_dst &&
        m->len >= sizeof(struct icmp_echo))
    {
        /* Reply to our outstanding echo request. */
        struct icmp_echo *e = (struct icmp_echo *)icmph;
        if (be16toh(e->id) == g_icmp_id && be16toh(e->seq) == g_icmp_seq)
        {
            g_icmp_hit = 1;
            g_icmp_src = src;
        }
    }

    if (icmph->type == ICMP_TIME_EXCEEDED && icmph->code == 0 &&
        g_icmp_state == ICMP_XACT_PROBE && g_icmp_hit == 0)
    {
        /* A router dropped our probe because TTL hit 0.  The ICMP body
           holds the IP header + first 8 bytes of our original datagram;
           match our id/seq in the embedded echo so a stray Time Exceeded
           for someone else's traffic doesn't look like a hop. */
        if (m->len >= 4 + IP_HDR_MIN_LEN + sizeof(struct icmp_hdr))
        {
            struct ipv4_hdr *eiph =
                (struct ipv4_hdr *)(m->data + m->data_off + 4);
            uint8_t e_ihl = (eiph->ver_ihl & 0x0F) * 4;
            if (eiph->ver_ihl >> 4 == 4 && e_ihl >= IP_HDR_MIN_LEN &&
                eiph->protocol == IP_PROTO_ICMP && eiph->dst == g_icmp_dst &&
                m->len >= (size_t)(4 + e_ihl + sizeof(struct icmp_hdr)))
            {
                struct icmp_echo *eicmp =
                    (struct icmp_echo *)(m->data + m->data_off + 4 + e_ihl);
                if (be16toh(eicmp->id) == g_icmp_id &&
                    be16toh(eicmp->seq) == g_icmp_seq)
                {
                    g_icmp_hit = 1;
                    g_icmp_ttl_exceeded = 1;
                    g_icmp_src = src;
                }
            }
        }
    }

    if (icmph->type == ICMP_ECHO_REQUEST)
    {
        /* Rate-limit echo replies: a flood previously triggered a
           clone+ARP+TX per packet synchronously in RX context. */
        static uint64_t last_echo_ns;
        uint64_t now = clock_mono_ns();
        if (now - last_echo_ns < 1000000ULL)   /* < 1 ms since last */
        {
            mbuf_free(m);
            return;
        }
        last_echo_ns = now;
        printk("ICMP: echo request from %d.%d.%d.%d\n",
               ip4_octet(src, 0), ip4_octet(src, 1),
               ip4_octet(src, 2), ip4_octet(src, 3));

        /* Build echo reply: reuse the payload. */
        struct mbuf *reply = mbuf_clone(m);
        if (!reply) { mbuf_free(m); return; }

        struct icmp_hdr *rhdr = (struct icmp_hdr *)(reply->data + reply->data_off);
        rhdr->type = ICMP_ECHO_REPLY;
        rhdr->code = 0;
        rhdr->checksum = 0;
        rhdr->checksum = inet_csum(rhdr, reply->len);

        ipv4_send(dev, src, IP_PROTO_ICMP, reply);
    }
    mbuf_free(m);
}

/*
 * Common guts of icmp_echo and icmp_probe.  `type` selects the transaction
 * kind; `ttl` is forced into the IP header of the outgoing probe.
 */
static int icmp_xact(enum icmp_xact_type type, ip4_addr_t dst, uint8_t ttl,
                     uint32_t timeout_ms, ip4_addr_t *src_out, uint32_t *rtt_us)
{
    /* Claim the global ICMP state. Yield while acquiring: a plain blocking
       spin could deadlock the holder on a single core. */
    while (!spin_trylock(&g_icmp_lock))
        sched_yield();

    struct netdev *dev = netdev_for_ip(dst);
    if (!dev) { spin_unlock(&g_icmp_lock); return -1; }

    struct mbuf *m = mbuf_alloc0();
    if (!m) { spin_unlock(&g_icmp_lock); return -1; }

    uint16_t id = (uint16_t)(clock_mono_ns() & 0xFFFF);
    static uint16_t seq;
    seq++;

    struct icmp_echo *e = (struct icmp_echo *)(m->data + m->data_off);
    e->h.type = ICMP_ECHO_REQUEST;
    e->h.code = 0;
    e->h.checksum = 0;
    e->id = htobe16(id);
    e->seq = htobe16(seq);
    memset(e->pad, 0xAB, sizeof(e->pad));
    e->h.checksum = inet_csum(e, (uint16_t)sizeof(*e));
    m->len = sizeof(*e);

    g_icmp_state = type;
    g_icmp_id = id;
    g_icmp_seq = seq;
    g_icmp_dst = dst;
    g_icmp_hit = 0;
    g_icmp_ttl_exceeded = 0;
    g_icmp_src = 0;
    uint64_t sent_ns = clock_mono_ns();

    int r = ipv4_send_ttl(dev, dst, IP_PROTO_ICMP, ttl, m);
    if (r < 0) { spin_unlock(&g_icmp_lock); return -1; }

    uint64_t deadline = sent_ns + (uint64_t)timeout_ms * 1000000ULL;
    while (!g_icmp_hit && clock_mono_ns() < deadline)
        sched_yield();

    int ret = -1;
    if (g_icmp_hit)
    {
        if (g_icmp_ttl_exceeded)
        {
            if (src_out) *src_out = g_icmp_src;
            ret = 1;   /* an intermediate router replied: hop found */
        }
        else
        {
            if (src_out) *src_out = g_icmp_src;
            if (rtt_us) *rtt_us = (uint32_t)((clock_mono_ns() - sent_ns) / 1000);
            ret = 0;   /* echo reply from the destination itself */
        }
    }
    g_icmp_state = ICMP_XACT_NONE;
    spin_unlock(&g_icmp_lock);
    return ret;
}

int icmp_echo(ip4_addr_t dst, uint32_t timeout_ms, uint32_t *rtt_us)
{
    return icmp_xact(ICMP_XACT_ECHO, dst, 64, timeout_ms, NULL, rtt_us);
}

int icmp_probe(ip4_addr_t dst, uint8_t ttl, uint32_t timeout_ms,
               ip4_addr_t *src_out, uint32_t *rtt_us)
{
    return icmp_xact(ICMP_XACT_PROBE, dst, ttl, timeout_ms, src_out, rtt_us);
}
