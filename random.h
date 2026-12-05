#ifndef AXIOME_RANDOM_H
#define AXIOME_RANDOM_H

#include <stddef.h>
#include <stdint.h>

/* Seed the CSPRNG from hardware/system entropy (idempotent).
   Called automatically on the first random_fill() if not called. */
void random_seed(void);

/* Fill buf[0..len) with CSPRNG bytes (ChaCha20, RFC 8439). Returns 0
   on success; -EAGAIN (=-11) if the CSPRNG has not been seeded. */
int random_fill(void *buf, size_t len);

#endif
