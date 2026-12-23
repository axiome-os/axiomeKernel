#ifndef AXIOME_NTP_H
#define AXIOME_NTP_H

#include <stdint.h>
#include "net_util.h"

/* Query an NTP server (SNTP client, RFC 4330).
   server    : resolver address (network order)
   port      : 123 for real servers
   timeout_ms: give up after this long
   offset_us : out, server time minus local time in microseconds
   Returns 0 on success, -1 on timeout/send failure. */
int ntp_sync(ip4_addr_t server, uint16_t port, uint32_t timeout_ms,
             int64_t *offset_us);

#endif
