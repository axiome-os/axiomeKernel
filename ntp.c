#include "ntp.h"
#include "udp.h"
#include "clock.h"
#include "sched.h"
#include "string.h"

/* NTP timestamps: seconds since 1900 in the high 32 bits, fraction in
   the low 32. Unix time starts 2208988800 s later. */
#define NTP_PKT_LEN 48
#define NTP_UNIX_DELTA 2208988800ULL

static void utc_now_ntp(uint8_t *out)
{
    uint64_t sec, nsec;
    clock_wall_ns(&sec, &nsec);
    int64_t tz = clock_get_tz_offset();
    uint64_t utc_sec = sec - (uint64_t)tz;
    uint32_t frac = (uint32_t)(((nsec % 1000000000ULL) << 32) / 1000000000ULL);
    uint32_t s = (uint32_t)(utc_sec + NTP_UNIX_DELTA);
    out[0] = (uint8_t)(s >> 24);
    out[1] = (uint8_t)(s >> 16);
    out[2] = (uint8_t)(s >> 8);
    out[3] = (uint8_t)s;
    out[4] = (uint8_t)(frac >> 24);
    out[5] = (uint8_t)(frac >> 16);
    out[6] = (uint8_t)(frac >> 8);
    out[7] = (uint8_t)frac;
}

/* NTP timestamp -> microseconds since the Unix epoch. */
static int64_t ntp_to_us(const uint8_t *p)
{
    uint32_t s = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                 ((uint32_t)p[2] << 8) | (uint32_t)p[3];
    uint32_t f = ((uint32_t)p[4] << 24) | ((uint32_t)p[5] << 16) |
                 ((uint32_t)p[6] << 8) | (uint32_t)p[7];
    if (s < 0x80000000u)
        return 0;   /* pre-1968 / unset */
    int64_t unix_sec = (int64_t)s - (int64_t)NTP_UNIX_DELTA;
    return unix_sec * 1000000LL + (int64_t)(((uint64_t)f * 1000000ULL) >> 32);
}

int ntp_sync(ip4_addr_t server, uint16_t port, uint32_t timeout_ms,
             int64_t *offset_us)
{
    int sock = udp_socket();
    if (sock < 0)
        return -1;

    uint8_t req[NTP_PKT_LEN];
    memset(req, 0, sizeof(req));
    req[0] = 0x23;   /* LI=0, version 4, mode 3 (client) */
    utc_now_ntp(req + 40);   /* transmit timestamp T1 */
    int64_t t1 = ntp_to_us(req + 40);

    if (udp_sendto(sock, server, port, req, sizeof(req)) < 0)
    {
        udp_close(sock);
        return -1;
    }

    uint64_t deadline = clock_mono_ns() + (uint64_t)timeout_ms * 1000000ULL;
    uint8_t resp[128];
    int rc = -1;
    while (clock_mono_ns() < deadline)
    {
        if (udp_datagram_ready(sock) <= 0)
        {
            sched_yield();
            continue;
        }
        ip4_addr_t src;
        uint16_t sport;
        int n = udp_recvfrom(sock, resp, sizeof(resp), &src, &sport);
        if (n < NTP_PKT_LEN || (resp[0] & 0x7) != 4)
            continue;   /* not a server reply: keep waiting */
        int orig_match = 1;
        for (int i = 0; i < 8; i++)
            if (resp[24 + i] != req[40 + i]) { orig_match = 0; break; }
        if (!orig_match)
            continue;   /* originate mismatch: not our reply */

        uint8_t t4buf[8];
        utc_now_ntp(t4buf);
        int64_t t2 = ntp_to_us(resp + 32);   /* server receive */
        int64_t t3 = ntp_to_us(resp + 40);   /* server transmit */
        int64_t t4 = ntp_to_us(t4buf);
        if (t2 == 0 || t3 == 0)
            continue;
        if (offset_us)
            *offset_us = ((t2 - t1) + (t3 - t4)) / 2;
        rc = 0;
        break;
    }

    udp_close(sock);
    return rc;
}
