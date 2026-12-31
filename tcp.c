#include "tcp.h"
#include "ipv4.h"
#include "net_util.h"
#include "string.h"
#include "printk.h"
#include "sched.h"
#include "slab.h"
#include "clock.h"
#include "spinlock.h"
#include "mutex.h"
#include "random.h"

#define TCP_EPHEMERAL_START 49152
#define TCP_EPHEMERAL_END   65535

static struct tcp_sock g_tcp_socks[TCP_SOCK_MAX];
static uint32_t g_tcp_isn;  /* initial sequence number */
/* Slot-table lock (alloc/bind/close/port assignment only). The TCP
   state machine itself (tcp_rx/timer processing) remains racy across
   CPUs - see docs/smp.md. */
static spinlock_t s_tcp_lock = SPINLOCK_INIT;

/* One recursive sleep mutex serializes the whole TCP state machine.
   Per-socket mutexes deadlocked: loopback delivery nests RX for the
   peer socket inside a send, so thread 1 could hold socket A and want
   B while thread 2 held B and wanted A (classic ABBA). A single lock
   makes that impossible; the state machine is documented as not
   SMP-scalable anyway (docs/smp.md). Recursive because the nesting
   above re-enters the same lock on the same thread. */
static mutex_t g_tcp_mutex;
static struct thread *g_tcp_owner;
static int g_tcp_depth;

static void tcp_sock_lock(struct tcp_sock *ts)
{
    (void)ts;
    struct thread *me = sched_current();
    if (!me)
        me = (struct thread *)(uintptr_t)1;
    if (__atomic_load_n(&g_tcp_owner, __ATOMIC_ACQUIRE) == me)
    {
        g_tcp_depth++;
        return;
    }
    mutex_lock(&g_tcp_mutex);
    __atomic_store_n(&g_tcp_owner, me, __ATOMIC_RELEASE);
    g_tcp_depth = 1;
}

static void tcp_sock_unlock(struct tcp_sock *ts)
{
    (void)ts;
    struct thread *me = sched_current();
    if (!me)
        me = (struct thread *)(uintptr_t)1;
    if (__atomic_load_n(&g_tcp_owner, __ATOMIC_ACQUIRE) != me)
        return;
    if (--g_tcp_depth == 0)
    {
        __atomic_store_n(&g_tcp_owner, (struct thread *)0,
                         __ATOMIC_RELEASE);
        mutex_unlock(&g_tcp_mutex);
    }
}

/* ---- helpers ---- */
static uint32_t tcp_seq_add(uint32_t seq, uint32_t n) { return seq + n; }

/* a <= b in the 32-bit sequence space */
static int tcp_seq_leq(uint32_t a, uint32_t b)
{
    return (int32_t)(b - a) >= 0;
}

static uint32_t tcp_now_ms(void)
{
    return (uint32_t)(clock_mono_ns() / 1000000ULL);
}

/* RFC 6298 RTT estimator. Feed one sample from a segment that was never
   retransmitted (Karn's algorithm), then recompute the RTO. */
static void tcp_rtt_sample(struct tcp_sock *ts, uint32_t rtt_ms)
{
    if (rtt_ms == 0)
        rtt_ms = 1;
    if (ts->srtt_ms == 0)
    {
        ts->srtt_ms = rtt_ms;
        ts->rttvar_ms = rtt_ms / 2;
    }
    else
    {
        int32_t delta = (int32_t)rtt_ms - (int32_t)ts->srtt_ms;
        uint32_t abs_delta = delta < 0 ? (uint32_t)-delta : (uint32_t)delta;
        ts->rttvar_ms = (3 * ts->rttvar_ms + abs_delta) / 4;
        ts->srtt_ms = (7 * ts->srtt_ms + rtt_ms) / 8;
    }

    uint32_t rto = ts->srtt_ms + 4 * ts->rttvar_ms;
    if (rto < TCP_MIN_RTO_MS) rto = TCP_MIN_RTO_MS;
    if (rto > TCP_MAX_RTO_MS) rto = TCP_MAX_RTO_MS;
    ts->rto_ms = rto;
}

/* Block until `pred` turns true.  Busy-waits with sched_yield() (the same
   pattern tty.c uses) instead of suspending inside a syscall, so the main
   thread keeps polling the NIC.  `timeout_ms == (uint64_t)-1` waits forever. */
static int tcp_wait_for(int (*pred)(void *), void *arg, uint64_t timeout_ms)
{
    uint64_t deadline = 0;
    if (timeout_ms != (uint64_t)-1)
        deadline = clock_mono_ns() + timeout_ms * 1000000ULL;

    for (;;)
    {
        if (pred(arg)) return 0;
        if (timeout_ms != (uint64_t)-1 && clock_mono_ns() >= deadline)
            return -1;
        sched_yield();
    }
}

struct tcp_wait_ack {
    struct tcp_sock *ts;
    uint32_t target;   /* sequence number the peer must ACK past */
};

static int pred_tcp_established(void *arg)
{
    struct tcp_sock *ts = (struct tcp_sock *)arg;
    return ts->state == TCP_STATE_ESTABLISHED || ts->state == TCP_STATE_CLOSED;
}

static int pred_tcp_acked(void *arg)
{
    struct tcp_wait_ack *wa = (struct tcp_wait_ack *)arg;
    return tcp_seq_leq(wa->target, wa->ts->snd_una);
}

/* True when the send window (min of congestion and peer window) has room. */
static int pred_tcp_writable(void *arg)
{
    struct tcp_sock *ts = (struct tcp_sock *)arg;
    if (ts->state != TCP_STATE_ESTABLISHED)
        return 1;
    uint32_t inflight = ts->snd_nxt - ts->snd_una;
    uint32_t wnd = ts->cwnd < ts->snd_wnd ? ts->cwnd : ts->snd_wnd;
    return inflight < wnd;
}

static int pred_tcp_accept(void *arg)
{
    struct tcp_sock *parent = (struct tcp_sock *)arg;
    for (int i = 0; i < TCP_SOCK_MAX; i++)
    {
        struct tcp_sock *s = &g_tcp_socks[i];
        if (s->in_use && s->parent == parent && s->state == TCP_STATE_ESTABLISHED &&
            !s->accepted)
            return 1;
    }
    return 0;
}

static int pred_tcp_recv(void *arg)
{
    struct tcp_sock *ts = (struct tcp_sock *)arg;
    return ts->rx_len > 0 || ts->rd_closed ||
           ts->state != TCP_STATE_ESTABLISHED;
}

static struct tcp_sock *tcp_alloc_sock(void)
{
    unsigned long flags = spin_lock_irq(&s_tcp_lock);
    struct tcp_sock *found = 0;
    for (int i = 0; i < TCP_SOCK_MAX; i++)
    {
        if (!g_tcp_socks[i].in_use)
        {
            memset(&g_tcp_socks[i], 0, sizeof(struct tcp_sock));
            g_tcp_socks[i].in_use = 1;
            g_tcp_socks[i].state = TCP_STATE_CLOSED;
            g_tcp_socks[i].rcv_wnd = TCP_WND_SIZE;
            g_tcp_socks[i].snd_wnd = TCP_WND_SIZE;
            g_tcp_socks[i].rto_ms = TCP_INIT_RTO_MS;
            g_tcp_socks[i].cwnd = TCP_INIT_CWND;
            g_tcp_socks[i].ssthresh = TCP_WND_SIZE;
            found = &g_tcp_socks[i];
            break;
        }
    }
    spin_unlock_irq(&s_tcp_lock, flags);
    return found;
}

/* Caller holds s_tcp_lock. */
static uint16_t tcp_ephemeral_port_locked(void)
{
    static uint16_t next = TCP_EPHEMERAL_START;
    for (int tries = 0; tries < TCP_EPHEMERAL_END - TCP_EPHEMERAL_START; tries++)
    {
        if (next >= TCP_EPHEMERAL_END)
            next = TCP_EPHEMERAL_START;
        next++;

        uint16_t p = next;
        int taken = 0;
        for (int i = 0; i < TCP_SOCK_MAX; i++)
        {
            if (g_tcp_socks[i].in_use && g_tcp_socks[i].local_port == p)
            {
                taken = 1;
                break;
            }
        }
        if (!taken) return p;
    }
    return 0;
}

/* Compute the TCP checksum (pseudo-header + header + payload).  The payload
   may be split across chained mbufs, so it is accumulated streaming rather
   than copied into a flat buffer. */
static uint16_t tcp_csum(ip4_addr_t src, ip4_addr_t dst,
                         struct mbuf *hdr_m, struct mbuf *data, size_t tcp_len)
{
    uint32_t sum = 0;
    sum = csum_acc(sum, &src, 4);
    sum = csum_acc(sum, &dst, 4);
    const uint8_t proto[2] = { 0, IP_PROTO_TCP };   /* zero + protocol */
    sum = csum_acc(sum, proto, 2);
    uint16_t len16 = htobe16((uint16_t)tcp_len);
    sum = csum_acc(sum, &len16, 2);

    struct tcp_hdr *th = (struct tcp_hdr *)(hdr_m->data + hdr_m->data_off);
    uint16_t saved = th->checksum;
    th->checksum = 0;
    sum = csum_acc(sum, th, TCP_HDR_LEN);
    th->checksum = saved;

    if (data && tcp_len > TCP_HDR_LEN)
        sum = mbuf_csum_acc(sum, data, 0, tcp_len - TCP_HDR_LEN);

    return csum_finish(sum);
}

/* Send a TCP segment (header, optionally chained to `data` payload). */
static int tcp_send_seg(struct tcp_sock *ts, uint8_t flags,
                        uint32_t seq, uint32_t ack, uint16_t wnd,
                        struct mbuf *data)
{
    struct netdev *dev = ts->dev;
    if (!dev) { if (data) mbuf_free(data); return -1; }

    struct mbuf *hdr_m = mbuf_alloc0();
    if (!hdr_m) { if (data) mbuf_free(data); return -1; }

    struct tcp_hdr *th = (struct tcp_hdr *)(hdr_m->data + hdr_m->data_off);
    th->sport = htobe16(ts->local_port);
    th->dport = htobe16(ts->remote_port);
    th->seq = htobe32(seq);
    th->ack = htobe32(ack);
    th->data_off = 0x50;  /* 5 * 4 = 20 bytes */
    th->flags = flags;
    th->window = htobe16(wnd);
    th->checksum = 0;
    th->urgent = 0;

    hdr_m->len = TCP_HDR_LEN;

    size_t data_len = data ? mbuf_total_len(data) : 0;
    if (data)
        hdr_m->next_seg = data;

    size_t tcp_len = TCP_HDR_LEN + data_len;
    th->checksum = tcp_csum(dev->ip, ts->remote_ip, hdr_m, data, tcp_len);

    return ipv4_send(dev, ts->remote_ip, IP_PROTO_TCP, hdr_m);
}

static void tcp_enter_state(struct tcp_sock *ts, int state)
{
    ts->state = state;
}

/* Drop all segments from the retransmit queue. */
static void tcp_flush_tx_queue(struct tcp_sock *ts)
{
    while (ts->tx_queue)
    {
        struct tcp_seg *seg = ts->tx_queue;
        ts->tx_queue = seg->next;
        if (seg->m) mbuf_free(seg->m);
        kfree(seg);
    }
    ts->tx_queue_len = 0;
}

/* Free a socket slot completely (closing-state expiry, abortive
   close): flush queues, drop RX chain, release for reuse. */
static void tcp_free_slot(struct tcp_sock *ts)
{
    struct mbuf *rx = ts->rx_buf;
    ts->rx_buf = 0;
    ts->rx_len = 0;
    tcp_flush_tx_queue(ts);
    while (rx)
    {
        struct mbuf *m = rx;
        rx = m->next_seg;
        mbuf_free_single(m);
    }
    ts->in_use = 0;
    ts->state = TCP_STATE_CLOSED;
    ts->parent = 0;
    ts->accepted = 0;
    ts->syn_deadline_ns = 0;
}

static void tcp_arm_close_deadline(struct tcp_sock *ts)
{
    ts->syn_deadline_ns = clock_mono_ns() + 30ULL * 1000 * 1000 * 1000;
}

/* ---- public API ---- */

void tcp_init(void)
{
    memset(g_tcp_socks, 0, sizeof(g_tcp_socks));
    /* Random ISN base (was the constant 0x12345678, +1000 per connect:
       trivially predictable, aiding blind injection). alloc steps
       atomically from here. */
    if (random_fill(&g_tcp_isn, sizeof(g_tcp_isn)) != 0)
        g_tcp_isn = 0x9E3779B9u ^ (uint32_t)(clock_mono_ns() >> 16);
    ip_proto_register(IP_PROTO_TCP, (ip_proto_fn)tcp_rx);
}

int tcp_socket(void)
{
    struct tcp_sock *ts = tcp_alloc_sock();
    if (!ts) return -1;
    ts->local_port = 0;
    ts->dev = netdev_first();
    /* Return index. */
    for (int i = 0; i < TCP_SOCK_MAX; i++)
        if (&g_tcp_socks[i] == ts) return i;
    return -1;
}

int tcp_bind(int sock, uint16_t port)
{
    if (sock < 0 || sock >= TCP_SOCK_MAX) return -1;
    unsigned long flags = spin_lock_irq(&s_tcp_lock);
    struct tcp_sock *ts = &g_tcp_socks[sock];
    if (!ts->in_use)
    {
        spin_unlock_irq(&s_tcp_lock, flags);
        return -1;
    }
    ts->local_port = port;
    spin_unlock_irq(&s_tcp_lock, flags);
    return 0;
}

int tcp_connect(int sock, ip4_addr_t dst_ip, uint16_t dst_port)
{
    if (sock < 0 || sock >= TCP_SOCK_MAX) return -1;
    struct tcp_sock *ts = &g_tcp_socks[sock];
    if (!ts->in_use) return -1;

    /* Route through the device that owns the destination subnet (so
       127.0.0.x goes out "lo", not the NIC). */
    struct netdev *dev = netdev_for_ip(dst_ip);
    if (!dev) return -1;
    ts->dev = dev;

    if (ts->local_port == 0)
    {
        unsigned long pf = spin_lock_irq(&s_tcp_lock);
        if (ts->local_port == 0)
            ts->local_port = tcp_ephemeral_port_locked();
        spin_unlock_irq(&s_tcp_lock, pf);
    }
    if (ts->local_port == 0) return -1;

    ts->remote_ip = dst_ip;
    ts->remote_port = dst_port;
    ts->snd_nxt = __atomic_add_fetch(&g_tcp_isn, 1000, __ATOMIC_ACQ_REL) - 1000;
    ts->snd_una = ts->snd_nxt;
    tcp_enter_state(ts, TCP_STATE_SYN_SENT);

    /* Send SYN. Advance snd_nxt BEFORE transmitting: loopback
       delivery is synchronous, so the peer's SYN+ACK is processed
       re-entrantly inside tcp_send_seg, and the SYN_SENT handler
       requires ack == snd_nxt (ISN+1). Incrementing only after the
       send returns made loopback connects always time out. */
    {
        uint32_t syn_seq = ts->snd_nxt;
        ts->snd_nxt = tcp_seq_add(ts->snd_nxt, 1);
        tcp_send_seg(ts, TCP_SYN, syn_seq, 0, TCP_WND_SIZE, 0);
    }

    printk("TCP: connecting to %d.%d.%d.%d:%d (SYN sent, sport %u)\n",
           ip4_octet(dst_ip, 0), ip4_octet(dst_ip, 1),
           ip4_octet(dst_ip, 2), ip4_octet(dst_ip, 3), dst_port,
           ts->local_port);

    /* Block until ESTABLISHED or timeout. */
    tcp_wait_for(pred_tcp_established, ts, 10000);

    if (ts->state == TCP_STATE_ESTABLISHED)
        return 0;

    tcp_enter_state(ts, TCP_STATE_CLOSED);
    return -1;
}

int tcp_listen(int sock)
{
    if (sock < 0 || sock >= TCP_SOCK_MAX) return -1;
    struct tcp_sock *ts = &g_tcp_socks[sock];
    if (!ts->in_use) return -1;
    tcp_enter_state(ts, TCP_STATE_LISTEN);
    return 0;
}

int tcp_accept(int sock)
{
    if (sock < 0 || sock >= TCP_SOCK_MAX) return -1;
    struct tcp_sock *parent = &g_tcp_socks[sock];
    if (!parent->in_use || parent->state != TCP_STATE_LISTEN)
        return -1;

    /* Wait until a child reaches ESTABLISHED. */
    if (tcp_wait_for(pred_tcp_accept, parent, 10000) != 0)
        return -1;

    /* Claim the child atomically: previously nothing marked it
       accepted, so every accept() returned the SAME child (two
       acceptors aliased one connection). */
    {
        unsigned long flags = spin_lock_irq(&s_tcp_lock);
        for (int i = 0; i < TCP_SOCK_MAX; i++)
        {
            struct tcp_sock *ts = &g_tcp_socks[i];
            if (ts->in_use && ts->parent == parent &&
                ts->state == TCP_STATE_ESTABLISHED && !ts->accepted)
            {
                ts->accepted = 1;
                spin_unlock_irq(&s_tcp_lock, flags);
                return i;
            }
        }
        spin_unlock_irq(&s_tcp_lock, flags);
    }
    return -1;
}

int tcp_send(int sock, const void *buf, size_t len)
{
    if (sock < 0 || sock >= TCP_SOCK_MAX) return -1;
    struct tcp_sock *ts = &g_tcp_socks[sock];
    if (!ts->in_use || ts->state != TCP_STATE_ESTABLISHED || ts->wr_closed)
        return -1;

    size_t sent = 0;
    const uint8_t *p = (const uint8_t *)buf;

    while (sent < len && ts->state == TCP_STATE_ESTABLISHED)
    {
        tcp_sock_lock(ts);
        /* Respect the send window (min of congestion and peer window):
           pipeline segments instead of stop-and-wait per segment. */
        uint32_t inflight = ts->snd_nxt - ts->snd_una;
        uint32_t wnd = ts->cwnd < ts->snd_wnd ? ts->cwnd : ts->snd_wnd;
        if (inflight >= wnd)
        {
            tcp_sock_unlock(ts);
            if (tcp_wait_for(pred_tcp_writable, ts, 10000) != 0)
                return (int)sent;
            continue;
        }

        size_t chunk = len - sent;
        if (chunk > TCP_MSS) chunk = TCP_MSS;

        struct mbuf *m = mbuf_alloc0();
        if (!m)
        {
            tcp_sock_unlock(ts);
            return (int)sent;
        }
        memcpy(m->data + m->data_off, p + sent, chunk);
        m->len = chunk;

        /* Keep a copy for retransmission before the payload is consumed by
           the TX path. */
        struct tcp_seg *seg = (struct tcp_seg *)kmalloc(sizeof(*seg));
        if (seg)
        {
            seg->m = mbuf_clone(m);
            if (!seg->m) { kfree(seg); seg = 0; }
        }

        /* seq is read under the lock: with several segments in flight
           two senders on the same socket would otherwise duplicate it. */
        uint32_t seq = ts->snd_nxt;
        /* Advance snd_nxt and enqueue the retransmit copy BEFORE
           transmitting, in sequence order (tail append). The old
           code sent first - on loopback the peer's ACK was processed
           nested inside tcp_send_seg before the seg was even queued,
           so acked segments entered the queue as unACKed and were
           retransmitted as duplicates - and prepended (LIFO), which
           broke head-only partial-ACK removal. */
        ts->snd_nxt = tcp_seq_add(ts->snd_nxt, chunk);
        if (seg)
        {
            seg->seq = seq;
            seg->len = chunk;
            seg->rexmit_time = tcp_now_ms();
            seg->rexmit_count = 0;
            seg->next = 0;
            if (!ts->tx_queue)
                ts->tx_queue = seg;
            else
            {
                struct tcp_seg *tail = ts->tx_queue;
                while (tail->next) tail = tail->next;
                tail->next = seg;
            }
            ts->tx_queue_len++;
            if (ts->tx_queue_len == 1)
                ts->rtx_at_ms = tcp_now_ms() + ts->rto_ms;
        }

        int r = tcp_send_seg(ts, TCP_ACK | TCP_PSH, seq, ts->rcv_nxt,
                             TCP_WND_SIZE, m);
        if (r < 0)
        {
            /* Unlink our copy if it is still queued (a nested ACK may
               already have removed and freed it - then `seg` dangles
               and identity search simply won't find it... but
               comparing against a freed pointer is itself the hazard:
               only unlink when found by identity scan, and never
               dereference seg after a successful send). */
            if (seg)
            {
                struct tcp_seg **pp = &ts->tx_queue;
                while (*pp && *pp != seg)
                    pp = &(*pp)->next;
                if (*pp == seg)
                {
                    *pp = seg->next;
                    if (seg->m) mbuf_free(seg->m);
                    kfree(seg);
                    if (ts->tx_queue_len > 0) ts->tx_queue_len--;
                }
            }
            ts->snd_nxt = seq; /* nothing went out: allow retry */
            tcp_sock_unlock(ts);
            return (int)sent;
        }
        tcp_sock_unlock(ts);
        sent += chunk;
    }

    /* Keep blocking-send semantics: return only once the bytes handed
       to the stack are ACKed (or the connection dies / times out). */
    if (sent > 0 && ts->state == TCP_STATE_ESTABLISHED)
    {
        struct tcp_wait_ack wa;
        wa.ts = ts;
        wa.target = ts->snd_nxt;
        tcp_wait_for(pred_tcp_acked, &wa, 10000);
    }
    return (int)sent;
}

int tcp_readable(int sock)
{
    if (sock < 0 || sock >= TCP_SOCK_MAX)
        return 0;
    struct tcp_sock *ts = &g_tcp_socks[sock];
    unsigned long flags = spin_lock_irq(&s_tcp_lock);
    int r = ts->in_use &&
            (ts->rx_len > 0 || ts->rd_closed ||
             ts->state != TCP_STATE_ESTABLISHED);
    spin_unlock_irq(&s_tcp_lock, flags);
    return r;
}

int tcp_recv(int sock, void *buf, size_t max)
{
    if (sock < 0 || sock >= TCP_SOCK_MAX) return -1;
    struct tcp_sock *ts = &g_tcp_socks[sock];
    if (!ts->in_use) return -1;

    tcp_wait_for(pred_tcp_recv, ts, (uint64_t)-1);

    if (ts->rx_len == 0) return 0; /* connection closed */

    tcp_sock_lock(ts);
    size_t n = ts->rx_len;
    if (n > max) n = max;

    /* Copy out of rx_buf chain. */
    size_t copied = mbuf_copyout(buf, n, ts->rx_buf, 0);

    /* Consume from rx_buf. */
    size_t consumed = copied;
    while (consumed > 0 && ts->rx_buf)
    {
        struct mbuf *m = ts->rx_buf;
        if (consumed >= m->len)
        {
            consumed -= m->len;
            ts->rx_buf = m->next_seg;
            /* Detach before freeing: mbuf_free(m) would free the whole
               remaining chain, leaving rx_buf dangling into the pool. */
            mbuf_free_single(m);
        }
        else
        {
            m->data_off += consumed;
            m->len -= consumed;
            consumed = 0;
        }
    }
    ts->rx_len -= copied;
    tcp_sock_unlock(ts);

    return (int)copied;
}

int tcp_close(int sock)
{
    if (sock < 0 || sock >= TCP_SOCK_MAX) return -1;
    struct tcp_sock *slot = &g_tcp_socks[sock];

    /* Check liveness under the slot lock, then DROP it before taking
       the sleepable TCP mutex: holding a spinlock with IRQs off while
       waiting on a mutex stalls timer ticks (watchdog "cpu0 timer
       ticks stalled") whenever the mutex is contended. */
    unsigned long flags = spin_lock_irq(&s_tcp_lock);
    if (!slot->in_use)
    {
        spin_unlock_irq(&s_tcp_lock, flags);
        return -1;
    }
    spin_unlock_irq(&s_tcp_lock, flags);

    tcp_sock_lock(slot);
    if (!slot->in_use)
    {
        tcp_sock_unlock(slot);
        return -1;
    }
    int st = slot->state;
    struct thread *waiter = slot->wait_recv;
    slot->wait_recv = 0;

    if (st == TCP_STATE_LISTEN)
    {
        /* Detach children (they become independent) and free now. */
        flags = spin_lock_irq(&s_tcp_lock);
        for (int i = 0; i < TCP_SOCK_MAX; i++)
            if (g_tcp_socks[i].parent == slot)
                g_tcp_socks[i].parent = 0;
        spin_unlock_irq(&s_tcp_lock, flags);
        tcp_free_slot(slot);
        tcp_sock_unlock(slot);
        if (waiter) sched_wake(waiter);
        return 0;
    }

    int closing = (st == TCP_STATE_ESTABLISHED || st == TCP_STATE_CLOSE_WAIT ||
                   st == TCP_STATE_FIN_WAIT_1 || st == TCP_STATE_FIN_WAIT_2 ||
                   st == TCP_STATE_TIME_WAIT || st == TCP_STATE_LAST_ACK ||
                   st == TCP_STATE_CLOSING);
    if (!closing)
    {
        /* CLOSED/SYN_SENT/SYN_RECEIVED: abortive close, free now. */
        tcp_free_slot(slot);
        tcp_sock_unlock(slot);
        if (waiter) sched_wake(waiter);
        return 0;
    }

    /* Graceful close on the REAL slot (the old code cleared in_use
       under lock and drove the FIN handshake on a stack snapshot:
       the peer's ACK/FIN matched no socket, there was no TIME_WAIT
       protection, and CLOSE_WAIT (the normal peer-first close) sent
       no FIN at all). Set the closing state under lock first so a
       nested loopback ACK sees FIN_WAIT_1/LAST_ACK, then send FIN
       from a stack copy. The slot stays allocated until the closing
       handshake completes or the tick deadline expires. */
    struct tcp_sock snap = *slot;
    if (st == TCP_STATE_ESTABLISHED)
    {
        tcp_enter_state(slot, TCP_STATE_FIN_WAIT_1);
        slot->snd_nxt = tcp_seq_add(slot->snd_nxt, 1); /* FIN seq */
    }
    else if (st == TCP_STATE_CLOSE_WAIT)
    {
        tcp_enter_state(slot, TCP_STATE_LAST_ACK);
        slot->snd_nxt = tcp_seq_add(slot->snd_nxt, 1);
    }
    tcp_arm_close_deadline(slot);
    tcp_sock_unlock(slot);

    if (st == TCP_STATE_ESTABLISHED || st == TCP_STATE_CLOSE_WAIT)
    {
        tcp_send_seg(&snap, TCP_ACK | TCP_FIN, snap.snd_nxt, snap.rcv_nxt,
                     TCP_WND_SIZE, 0);
    }
    if (waiter)
        sched_wake(waiter);
    return 0;
}

int tcp_shutdown(int sock, int how)
{
    if (sock < 0 || sock >= TCP_SOCK_MAX) return -1;
    struct tcp_sock *ts = &g_tcp_socks[sock];
    if (!ts->in_use) return -1;

    int send_fin = 0;
    struct tcp_sock snap;
    tcp_sock_lock(ts);

    if (how == 0 || how == 2)   /* SHUT_RD */
    {
        ts->rd_closed = 1;
        if (ts->wait_recv)
        {
            sched_wake(ts->wait_recv);
            ts->wait_recv = 0;
        }
    }

    if (how == 1 || how == 2)   /* SHUT_WR: send FIN, keep reading */
    {
        ts->wr_closed = 1;
        if (ts->state == TCP_STATE_ESTABLISHED)
        {
            snap = *ts;
            tcp_enter_state(ts, TCP_STATE_FIN_WAIT_1);
            ts->snd_nxt = tcp_seq_add(ts->snd_nxt, 1);
            tcp_arm_close_deadline(ts);
            send_fin = 1;
        }
        else if (ts->state == TCP_STATE_CLOSE_WAIT)
        {
            snap = *ts;
            tcp_enter_state(ts, TCP_STATE_LAST_ACK);
            ts->snd_nxt = tcp_seq_add(ts->snd_nxt, 1);
            tcp_arm_close_deadline(ts);
            send_fin = 1;
        }
    }
    tcp_sock_unlock(ts);

    if (send_fin)
        tcp_send_seg(&snap, TCP_ACK | TCP_FIN, snap.snd_nxt, snap.rcv_nxt,
                     TCP_WND_SIZE, 0);
    return 0;
}

void tcp_local_addr(int sock, ip4_addr_t *ip, uint16_t *port)
{
    if (sock < 0 || sock >= TCP_SOCK_MAX) return;
    struct tcp_sock *ts = &g_tcp_socks[sock];
    if (!ts->in_use) return;
    if (ip) *ip = ts->dev ? ts->dev->ip : 0;
    if (port) *port = ts->local_port;
}

/* ---- RX: state machine ---- */

void tcp_rx(struct netdev *dev, ip4_addr_t src, ip4_addr_t dst, struct mbuf *m)
{
    (void)dst;

    if (m->len < TCP_HDR_LEN) { mbuf_free(m); return; }

    struct tcp_hdr *th = (struct tcp_hdr *)(m->data + m->data_off);
    uint16_t sport = be16toh(th->sport);
    uint16_t dport = be16toh(th->dport);
    uint32_t seq = be32toh(th->seq);
    uint32_t ack = be32toh(th->ack);
    uint8_t  flags = th->flags;
    uint16_t wnd = be16toh(th->window);
    int ihl = ((th->data_off >> 4) & 0x0F) * 4;

    /* Validate before subtracting: ihl>m->len underflowed payload_len
       to ~2^64, wrapped past the rx_len cap, and copied kernel memory
       out to userspace on recv. ihl<20 reinterprets header bytes. */
    if (ihl < TCP_HDR_LEN || (size_t)ihl > m->len)
    {
        mbuf_free(m);
        return;
    }
    /* Verify the TCP checksum (pseudo-header + segment as received).
       Previously no transport checksum was checked anywhere on RX,
       so malformed/spoofed segments were fed straight to the state
       machine. Valid packets fold to 0xFFFF including the csum field. */
    {
        uint32_t sum = 0;
        sum = csum_acc(sum, &src, 4);
        sum = csum_acc(sum, &dst, 4);
        const uint8_t proto2[2] = { 0, IP_PROTO_TCP };
        sum = csum_acc(sum, proto2, 2);
        uint16_t l16 = htobe16((uint16_t)m->len);
        sum = csum_acc(sum, &l16, 2);
        sum = csum_acc(sum, m->data + m->data_off, m->len);
        if (csum_fold(sum) != 0xFFFF)
        {
            mbuf_free(m);
            return;
        }
    }
    size_t payload_len = m->len - ihl;
    m->data_off += ihl;
    m->len = payload_len;

    /* Find socket for this connection. */
    struct tcp_sock *ts = 0;
    for (int i = 0; i < TCP_SOCK_MAX; i++)
    {
        struct tcp_sock *s = &g_tcp_socks[i];
        if (s->in_use && s->local_port == dport &&
            s->remote_port == sport && s->remote_ip == src)
        {
            ts = s;
            break;
        }
    }

    /* If no match, check LISTEN sockets for passive open. */
    if (!ts)
    {
        for (int i = 0; i < TCP_SOCK_MAX; i++)
        {
            struct tcp_sock *s = &g_tcp_socks[i];
            if (s->in_use && s->state == TCP_STATE_LISTEN &&
                s->local_port == dport)
            {
                /* Passive open is for SYNs only: previously ANY packet
                   (ACK/data/RST/empty) to a listening port allocated a
                   half-open child - a one-packet-type SYN-flood slot
                   exhaustion with no timeout. */
                if (!(flags & TCP_SYN) || (flags & (TCP_ACK | TCP_RST)))
                    break;
                /* Create a child socket. */
                struct tcp_sock *child = tcp_alloc_sock();
                if (!child) { mbuf_free(m); return; }
                child->local_port = dport;
                child->remote_port = sport;
                child->remote_ip = src;
                child->dev = dev;
                child->parent = s;
                child->snd_nxt = __atomic_add_fetch(&g_tcp_isn, 1000,
                                                     __ATOMIC_ACQ_REL) - 1000;
                child->syn_deadline_ns =
                    clock_mono_ns() + 30ULL * 1000 * 1000 * 1000;
                /* The child starts in CLOSED, so drive the passive open
                   explicitly: enter SYN_RECEIVED and emit the SYN+ACK here
                   instead of falling into the state machine below (which
                   would see CLOSED and drop the SYN). */
                child->rcv_nxt = tcp_seq_add(seq, 1);
                tcp_enter_state(child, TCP_STATE_SYN_RECEIVED);
                /* Advance snd_nxt before sending (see tcp_connect):
                   the client's ACK is processed nested inside the
                   send on loopback and must satisfy ack == snd_nxt. */
                {
                    uint32_t syn_seq = child->snd_nxt;
                    child->snd_nxt = tcp_seq_add(child->snd_nxt, 1);
                    tcp_send_seg(child, TCP_SYN | TCP_ACK, syn_seq,
                                 child->rcv_nxt, TCP_WND_SIZE, 0);
                }
                mbuf_free(m);
                return;
            }
        }
    }

    if (!ts) { mbuf_free(m); return; }

    /* ---- State machine (per-socket lock held) ---- */
    tcp_sock_lock(ts);
    switch (ts->state)
    {
    case TCP_STATE_CLOSED:
        if (flags & TCP_RST) { mbuf_free(m); m = 0; }
        break;

    case TCP_STATE_LISTEN:
        if (flags & TCP_SYN)
        {
            ts->syn_deadline_ns =
                clock_mono_ns() + 30ULL * 1000 * 1000 * 1000;
            ts->rcv_nxt = tcp_seq_add(seq, 1);
            tcp_enter_state(ts, TCP_STATE_SYN_RECEIVED);
            {
                uint32_t syn_seq = ts->snd_nxt;
                ts->snd_nxt = tcp_seq_add(ts->snd_nxt, 1);
                tcp_send_seg(ts, TCP_SYN | TCP_ACK, syn_seq, ts->rcv_nxt,
                             TCP_WND_SIZE, 0);
            }
        }
        break;

    case TCP_STATE_SYN_SENT:
        if (flags & TCP_SYN && flags & TCP_ACK && ack == ts->snd_nxt)
        {
            ts->rcv_nxt = tcp_seq_add(seq, 1);
            ts->snd_una = ack;
            tcp_enter_state(ts, TCP_STATE_ESTABLISHED);
            tcp_send_seg(ts, TCP_ACK, ts->snd_nxt, ts->rcv_nxt,
                         TCP_WND_SIZE, 0);
            printk("TCP: connection established (client)\n");
        }
        else if (flags & TCP_RST)
        {
            tcp_enter_state(ts, TCP_STATE_CLOSED);
        }
        break;

    case TCP_STATE_SYN_RECEIVED:
        if ((flags & TCP_ACK) && ack == ts->snd_nxt)
        {
            ts->snd_una = ack;
            ts->snd_wnd = wnd;
            tcp_enter_state(ts, TCP_STATE_ESTABLISHED);
            printk("TCP: connection established (server)\n");
        }
        break;

    case TCP_STATE_ESTABLISHED:
        /* RST with the exact expected seq tears the connection down
           (previously RST was ignored here and recv blocked forever);
           off-seq RSTs are dropped. */
        if ((flags & TCP_RST) && seq == ts->rcv_nxt)
        {
            tcp_enter_state(ts, TCP_STATE_CLOSED);
            if (ts->wait_recv)
            {
                sched_wake(ts->wait_recv);
                ts->wait_recv = 0;
            }
            mbuf_free(m);
            m = 0;
            break;
        }

        /* Process ACK: only in-window ACKs (snd_una <= ack <= snd_nxt)
           may advance snd_una. The old unconditional assignment let a
           spoofed ACK with ack=0xFFFFFFFF flush the retransmit queue
           and satisfy senders. Queue removal scans by sequence (the
           queue is kept in seq order by tcp_send). */
        if ((flags & TCP_ACK) && tcp_seq_leq(ack, ts->snd_nxt) &&
            tcp_seq_leq(ts->snd_una, ack))
        {
            uint32_t old_una = ts->snd_una;
            ts->snd_wnd = wnd;

            if (ack != old_una)
            {
                ts->snd_una = ack;

                struct tcp_seg **pp = &ts->tx_queue;
                int sampled = 0;
                while (*pp)
                {
                    struct tcp_seg *seg = *pp;
                    if (tcp_seq_leq(tcp_seq_add(seg->seq, seg->len), ack))
                    {
                        /* Karn: a retransmitted segment's ACK is
                           ambiguous, never sample it. */
                        if (!sampled && seg->rexmit_count == 0)
                        {
                            tcp_rtt_sample(ts, tcp_now_ms() - seg->rexmit_time);
                            sampled = 1;
                        }
                        *pp = seg->next;
                        if (seg->m) mbuf_free(seg->m);
                        kfree(seg);
                        if (ts->tx_queue_len > 0) ts->tx_queue_len--;
                    }
                    else
                        pp = &seg->next;
                }

                /* Congestion window: slow start below ssthresh,
                   congestion avoidance above (RFC 5681). */
                uint32_t acked = ack - old_una;
                if (ts->in_fast_recovery)
                {
                    if (tcp_seq_leq(ts->recover, ack))
                    {
                        /* Full ACK: exit recovery, deflate to ssthresh. */
                        ts->cwnd = ts->ssthresh;
                        ts->in_fast_recovery = 0;
                    }
                    else
                    {
                        /* Partial ACK (NewReno): another hole is
                           outstanding at snd_una. Retransmit the new
                           head and stay in recovery. Set cwnd before
                           sending: loopback delivery re-enters this
                           socket and may already have exited recovery. */
                        ts->cwnd = ts->ssthresh + 3 * TCP_MSS;
                        struct tcp_seg *head = ts->tx_queue;
                        if (head)
                        {
                            struct mbuf *clone = head->m ? mbuf_clone(head->m) : 0;
                            uint32_t rseq = head->seq;
                            head->rexmit_time = tcp_now_ms();
                            head->rexmit_count++;
                            ts->rtx_at_ms = tcp_now_ms() + ts->rto_ms;
                            tcp_send_seg(ts, TCP_ACK | TCP_PSH, rseq,
                                         ts->rcv_nxt, TCP_WND_SIZE, clone);
                        }
                    }
                }
                else if (ts->cwnd < ts->ssthresh)
                    ts->cwnd += acked < TCP_MSS ? acked : TCP_MSS;
                else
                    ts->cwnd += (TCP_MSS * TCP_MSS) / ts->cwnd;
                if (ts->cwnd > TCP_MAX_CWND) ts->cwnd = TCP_MAX_CWND;

                ts->dupacks = 0;
                /* New data ACKed: restart the retransmission timer. */
                ts->rtx_at_ms = ts->tx_queue ? tcp_now_ms() + ts->rto_ms : 0;
            }
            else if (payload_len == 0 && ts->tx_queue &&
                     !(flags & (TCP_SYN | TCP_FIN)))
            {
                /* Duplicate ACK: the peer is missing something. Three of
                   them trigger fast retransmit (RFC 5681). */
                ts->dupacks++;
                if (ts->dupacks == 3)
                {
                    uint32_t flight = ts->snd_nxt - ts->snd_una;
                    ts->ssthresh = flight / 2;
                    if (ts->ssthresh < 2 * TCP_MSS)
                        ts->ssthresh = 2 * TCP_MSS;
                    ts->cwnd = ts->ssthresh + 3 * TCP_MSS;
                    ts->in_fast_recovery = 1;
                    ts->recover = ts->snd_nxt;

                    struct tcp_seg *head = ts->tx_queue;
                    struct mbuf *clone = head->m ? mbuf_clone(head->m) : 0;
                    uint32_t rseq = head->seq;
                    head->rexmit_time = tcp_now_ms();
                    head->rexmit_count++;
                    ts->rtx_at_ms = tcp_now_ms() + ts->rto_ms;
                    tcp_send_seg(ts, TCP_ACK | TCP_PSH, rseq, ts->rcv_nxt,
                                 TCP_WND_SIZE, clone);
                }
                else if (ts->dupacks > 3 && ts->in_fast_recovery)
                {
                    /* Each extra dupack means one segment left the
                       network: inflate the window (fast recovery). */
                    ts->cwnd += TCP_MSS;
                    if (ts->cwnd > TCP_MAX_CWND) ts->cwnd = TCP_MAX_CWND;
                }
            }
        }

        /* Process incoming data with sequence validation. The old code
           appended every payload in arrival order and advanced rcv_nxt
           by payload_len regardless of seq: duplicates, reordering and
           injected bytes entered the app stream verbatim. */
        size_t fin_skip = 0;
        if (payload_len > 0)
        {
            size_t skip = 0;
            int accept = 1;
            if ((int32_t)(seq - ts->rcv_nxt) > 0)
            {
                /* Future segment (gap): no reassembly buffer; drop the
                   payload and ACK what we have - the peer resends in
                   order. */
                accept = 0;
            }
            else if (ts->rcv_nxt != seq)
            {
                /* Retransmit/overlap: trim the already-received prefix. */
                skip = (size_t)(ts->rcv_nxt - seq);
                if (skip >= payload_len)
                    accept = 0;   /* pure duplicate */
            }
            if (accept)
            {
                fin_skip = skip;
                if (skip)
                {
                    m->data_off += skip;
                    m->len -= skip;
                    payload_len -= skip;
                }
                ts->rcv_nxt = tcp_seq_add(ts->rcv_nxt, payload_len);

                if (ts->rx_len + payload_len <= 65536)
                {
                    m->next = 0;
                    m->next_seg = 0;
                    if (!ts->rx_buf)
                        ts->rx_buf = m;
                    else
                    {
                        struct mbuf *tail = ts->rx_buf;
                        while (tail->next_seg) tail = tail->next_seg;
                        tail->next_seg = m;
                    }
                    ts->rx_len += payload_len;
                    m = 0; /* don't free below */

                    if (ts->wait_recv)
                    {
                        sched_wake(ts->wait_recv);
                        ts->wait_recv = 0;
                    }
                }
            }

            /* Send ACK for the data (current rcv_nxt either way). */
            tcp_send_seg(ts, TCP_ACK, ts->snd_nxt, ts->rcv_nxt,
                         TCP_WND_SIZE, 0);
        }

        /* FIN consumes a sequence number only when it lands exactly at
           rcv_nxt (after any in-order data above). */
        if ((flags & TCP_FIN) && seq + payload_len + fin_skip == ts->rcv_nxt)
        {
            ts->rcv_nxt = tcp_seq_add(ts->rcv_nxt, 1);
            tcp_send_seg(ts, TCP_ACK, ts->snd_nxt, ts->rcv_nxt,
                         TCP_WND_SIZE, 0);
            tcp_enter_state(ts, TCP_STATE_CLOSE_WAIT);
        }
        break;

    case TCP_STATE_FIN_WAIT_1:
        if ((flags & TCP_ACK) && tcp_seq_leq(ack, ts->snd_nxt) &&
            tcp_seq_leq(ts->snd_una, ack))
        {
            ts->snd_una = ack;
            if (ack == ts->snd_nxt)
            {
                if (flags & TCP_FIN)
                {
                    ts->rcv_nxt = tcp_seq_add(ts->rcv_nxt, 1);
                    tcp_send_seg(ts, TCP_ACK, ts->snd_nxt, ts->rcv_nxt,
                                 TCP_WND_SIZE, 0);
                    tcp_enter_state(ts, TCP_STATE_TIME_WAIT);
                    tcp_arm_close_deadline(ts);
                }
                else
                {
                    tcp_enter_state(ts, TCP_STATE_FIN_WAIT_2);
                    tcp_arm_close_deadline(ts);
                }
            }
        }
        break;

    case TCP_STATE_FIN_WAIT_2:
        if (flags & TCP_FIN)
        {
            ts->rcv_nxt = tcp_seq_add(ts->rcv_nxt, 1);
            tcp_send_seg(ts, TCP_ACK, ts->snd_nxt, ts->rcv_nxt,
                         TCP_WND_SIZE, 0);
            tcp_enter_state(ts, TCP_STATE_TIME_WAIT);
            tcp_arm_close_deadline(ts);
        }
        break;

    case TCP_STATE_TIME_WAIT:
        /* Stale/duplicated segments during 2MSL: drop silently. The
           tick frees the slot at the deadline (previously ANY packet
           closed it instantly, defeating TIME_WAIT). */
        break;

    case TCP_STATE_CLOSE_WAIT:
        /* Peer closed; we can still send. Just drop everything. */
        break;

    case TCP_STATE_LAST_ACK:
        if ((flags & TCP_ACK) && ack == ts->snd_nxt)
        {
            tcp_free_slot(ts);
        }
        break;

    case TCP_STATE_CLOSING:
        if ((flags & TCP_ACK) && ack == ts->snd_nxt)
        {
            ts->snd_una = ack;
            tcp_enter_state(ts, TCP_STATE_TIME_WAIT);
            tcp_arm_close_deadline(ts);
        }
        break;
    }

    tcp_sock_unlock(ts);
    if (m) mbuf_free(m);
}

void tcp_tick(uint32_t ticks_ms)
{
    static int syn_wait[TCP_SOCK_MAX];
    /* Retransmission check: scan all active connections. */
    for (int i = 0; i < TCP_SOCK_MAX; i++)
    {
        struct tcp_sock *ts = &g_tcp_socks[i];
        if (!ts->in_use) continue;
        tcp_sock_lock(ts);
        if (!ts->in_use)
        {
            tcp_sock_unlock(ts);
            continue;
        }

        /* SYN_SENT retransmit: if we're still in SYN_SENT after a while,
           resend the SYN. */
        if (ts->state == TCP_STATE_SYN_SENT)
        {
            /* Simple timeout: after ~2 seconds, give up. */
            syn_wait[i]++;
            if (syn_wait[i] > 20)
            {
                tcp_send_seg(ts, TCP_SYN, ts->snd_nxt - 1, 0,
                             TCP_WND_SIZE, 0);
                if (syn_wait[i] > 60)
                {
                    tcp_enter_state(ts, TCP_STATE_CLOSED);
                    syn_wait[i] = 0;
                }
            }
        }
        else
        {
            syn_wait[i] = 0;
        }

        /* Half-open expiry: SYN_RECEIVED children that never complete
           the handshake are freed (previously immortal - 32 slots
           exhausted by one flood, permanently). */
        if (ts->state == TCP_STATE_SYN_RECEIVED &&
            ts->syn_deadline_ns &&
            clock_mono_ns() > ts->syn_deadline_ns)
        {
            ts->in_use = 0;
            ts->state = TCP_STATE_CLOSED;
            ts->parent = 0;
        }

        /* Closing-state expiry: FIN_WAIT/LAST_ACK/CLOSING/TIME_WAIT
           slots are freed at their deadline (30 s from entry). */
        if ((ts->state == TCP_STATE_FIN_WAIT_1 ||
             ts->state == TCP_STATE_FIN_WAIT_2 ||
             ts->state == TCP_STATE_LAST_ACK ||
             ts->state == TCP_STATE_CLOSING ||
             ts->state == TCP_STATE_TIME_WAIT) &&
            ts->syn_deadline_ns &&
            clock_mono_ns() > ts->syn_deadline_ns)
        {
            tcp_free_slot(ts);
            tcp_sock_unlock(ts);
            continue;
        }

        /* Retransmission timeout for the oldest unACKed segment:
           collapse the congestion window, back off the RTO, resend the
           head only (go-back-N is driven by cumulative ACKs). */
        struct tcp_seg *head = ts->tx_queue;
        if (head && ts->rtx_at_ms &&
            (int32_t)(ticks_ms - ts->rtx_at_ms) >= 0 &&
            head->rexmit_count < TCP_RETX_MAX)
        {
            uint32_t flight = ts->snd_nxt - ts->snd_una;
            ts->ssthresh = flight / 2;
            if (ts->ssthresh < 2 * TCP_MSS)
                ts->ssthresh = 2 * TCP_MSS;
            ts->cwnd = TCP_MSS;
            ts->dupacks = 0;
            ts->in_fast_recovery = 0;

            ts->rto_ms *= 2;
            if (ts->rto_ms > TCP_MAX_RTO_MS) ts->rto_ms = TCP_MAX_RTO_MS;
            ts->rtx_at_ms = ticks_ms + ts->rto_ms;

            struct mbuf *clone = head->m ? mbuf_clone(head->m) : 0;
            uint32_t rseq = head->seq;
            head->rexmit_time = ticks_ms;
            head->rexmit_count++;
            tcp_send_seg(ts, TCP_ACK | TCP_PSH, rseq, ts->rcv_nxt,
                         TCP_WND_SIZE, clone);
        }
        tcp_sock_unlock(ts);
    }
}