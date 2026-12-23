#include <stddef.h>

/* Word-wise copies: the old byte loops made every bulk copy (scanout
   present, disk, network) several times slower than the hardware
   minimum. Unaligned 8-byte accesses are fine on x86_64. */
typedef unsigned long long ax_mem_word __attribute__((may_alias));

void *memcpy(void *dst, const void *src, size_t n)
{
    unsigned char *d = (unsigned char *)dst;
    const unsigned char *s = (const unsigned char *)src;
    while (n >= 16)
    {
        ((ax_mem_word *)d)[0] = ((const ax_mem_word *)s)[0];
        ((ax_mem_word *)d)[1] = ((const ax_mem_word *)s)[1];
        d += 16;
        s += 16;
        n -= 16;
    }
    while (n >= 8)
    {
        *(ax_mem_word *)d = *(const ax_mem_word *)s;
        d += 8;
        s += 8;
        n -= 8;
    }
    while (n--)
        *d++ = *s++;
    return dst;
}

void *memset(void *dst, int c, size_t n)
{
    unsigned char *d = (unsigned char *)dst;
    ax_mem_word w = (unsigned char)c;
    w |= w << 8;
    w |= w << 16;
    w |= w << 32;
    while (n >= 16)
    {
        ((ax_mem_word *)d)[0] = w;
        ((ax_mem_word *)d)[1] = w;
        d += 16;
        n -= 16;
    }
    while (n >= 8)
    {
        *(ax_mem_word *)d = w;
        d += 8;
        n -= 8;
    }
    while (n--)
        *d++ = (unsigned char)c;
    return dst;
}

size_t strlen(const char *s)
{
    size_t i = 0;
    while (s[i])
        i++;
    return i;
}

int strcmp(const char *a, const char *b)
{
    while (*a && *a == *b)
    {
        a++;
        b++;
    }
    return (int)(unsigned char)*a - (int)(unsigned char)*b;
}

int strncmp(const char *a, const char *b, size_t n)
{
    for (size_t i = 0; i < n; i++)
    {
        if (a[i] != b[i])
            return (int)(unsigned char)a[i] - (int)(unsigned char)b[i];
        if (a[i] == 0)
            return 0;
    }
    return 0;
}

char *strcpy(char *dst, const char *src)
{
    char *d = dst;
    while ((*d++ = *src++) != 0)
        ;
    return dst;
}

char *strncpy(char *dst, const char *src, size_t n)
{
    size_t i = 0;
    for (; i < n && src[i]; i++)
        dst[i] = src[i];
    for (; i < n; i++)
        dst[i] = 0;
    return dst;
}
