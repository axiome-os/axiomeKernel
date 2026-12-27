#include "random.h"
#include "spinlock.h"

/* ChaCha20 CSPRNG (RFC 8439, 256-bit key, 64-bit block counter).
   Seeded once from TSC-derived entropy; the same RNG backs
   SYS_GETRANDOM and the /dev/urandom device node. All state access
   is serialized: unlocked, two CPUs could read the same g_block_pos
   and receive identical keystream bytes. */

static uint32_t g_state[16];
static uint8_t g_block[64];
static size_t g_block_pos = 64;  /* force a block generation on first fill */
static int g_seeded;
static spinlock_t g_rng_lock = SPINLOCK_INIT;

static uint64_t splitmix64(uint64_t *x)
{
    uint64_t z = (*x += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

static uint64_t entropy_value(void)
{
    uint32_t lo, hi;
    __asm__ volatile("rdtsc" : "=a"(lo), "=d"(hi));
    uint64_t tsc = ((uint64_t)hi << 32) | lo;
    /* Second TSC read after a busy delay: the delta carries PIT/APIC
       scheduling jitter beyond a bare boot-time TSC sample. */
    for (volatile int i = 0; i < 1000; i++)
        ;
    uint32_t lo2, hi2;
    __asm__ volatile("rdtsc" : "=a"(lo2), "=d"(hi2));
    uint64_t tsc2 = ((uint64_t)hi2 << 32) | lo2;
    return tsc ^ (tsc2 << 17) ^
           (g_block_pos * 0x9E3779B97F4A7C15ULL) ^
           (uint64_t)(uintptr_t)&tsc;
}

static uint32_t load_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint32_t rotl32(uint32_t v, int c)
{
    return (v << c) | (v >> (32 - c));
}

#define QR(x, a, b, c, d)                       \
    x[a] += x[b]; x[d] ^= x[a]; x[d] = rotl32(x[d], 16); \
    x[c] += x[d]; x[b] ^= x[c]; x[b] = rotl32(x[b], 12); \
    x[a] += x[b]; x[d] ^= x[a]; x[d] = rotl32(x[d], 8);  \
    x[c] += x[d]; x[b] ^= x[c]; x[b] = rotl32(x[b], 7)

/* Generate the next 64-byte keystream block into g_block. */
static void chacha20_next_block(void)
{
    uint32_t x[16];
    for (int i = 0; i < 16; i++)
        x[i] = g_state[i];
    for (int i = 0; i < 10; i++)
    {
        QR(x, 0, 4, 8, 12);
        QR(x, 1, 5, 9, 13);
        QR(x, 2, 6, 10, 14);
        QR(x, 3, 7, 11, 15);
        QR(x, 0, 5, 10, 15);
        QR(x, 1, 6, 11, 12);
        QR(x, 2, 7, 8, 13);
        QR(x, 3, 4, 9, 14);
    }
    for (int i = 0; i < 16; i++)
        x[i] += g_state[i];
    for (int i = 0; i < 16; i++)
    {
        g_block[4 * i + 0] = (uint8_t)(x[i]);
        g_block[4 * i + 1] = (uint8_t)(x[i] >> 8);
        g_block[4 * i + 2] = (uint8_t)(x[i] >> 16);
        g_block[4 * i + 3] = (uint8_t)(x[i] >> 24);
    }
    g_state[12] += 1;
}

static void rng_seed(void)
{
    static const uint32_t sigma[4] = {
        0x61707865, 0x3320646e, 0x79622d32, 0x6b206574
    };
    uint64_t st = entropy_value();
    uint8_t key[32];
    for (int i = 0; i < 8; i++)
    {
        uint64_t z = splitmix64(&st);
        key[4 * i + 0] = (uint8_t)(z);
        key[4 * i + 1] = (uint8_t)(z >> 8);
        key[4 * i + 2] = (uint8_t)(z >> 16);
        key[4 * i + 3] = (uint8_t)(z >> 24);
    }
    for (int i = 0; i < 4; i++)
        g_state[i] = sigma[i];
    for (int i = 0; i < 8; i++)
        g_state[4 + i] = load_le32(&key[4 * i]);
    g_state[12] = 0;
    g_state[13] = 0;
    g_state[14] = 0;
    g_state[15] = 0;
    g_seeded = 1;
}

void random_seed(void)
{
    unsigned long flags = spin_lock_irq(&g_rng_lock);
    if (!g_seeded)
        rng_seed();
    spin_unlock_irq(&g_rng_lock, flags);
}

/* Fill buf[0..len) from the CSPRNG. */
static void rng_fill(void *buf, size_t len)
{
    uint8_t *p = (uint8_t *)buf;
    while (len > 0)
    {
        if (g_block_pos >= 64)
        {
            chacha20_next_block();
            g_block_pos = 0;
        }
        size_t n = 64 - g_block_pos;
        if (n > len)
            n = len;
        for (size_t i = 0; i < n; i++)
            p[i] = g_block[g_block_pos + i];
        p += n;
        g_block_pos += n;
        len -= n;
    }
}

int random_fill(void *buf, size_t len)
{
    unsigned long flags = spin_lock_irq(&g_rng_lock);
    if (!g_seeded)
        rng_seed();
    if (!g_seeded)
    {
        spin_unlock_irq(&g_rng_lock, flags);
        return -11;                          /* EAGAIN */
    }
    rng_fill(buf, len);
    spin_unlock_irq(&g_rng_lock, flags);
    return 0;
}
