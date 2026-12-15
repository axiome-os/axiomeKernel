#include "bc_format.h"
#include <stdint.h>

static void emit_str(bc_putc_fn putc, void *arg, const char *s, int width)
{
    int len = 0;
    for (const char *p = s; *p; p++)
        len++;
    for (int i = len; i < width; i++)
        putc(arg, ' ');
    while (*s)
        putc(arg, *s++);
}

void bc_vformat(bc_putc_fn putc, void *arg, const char *fmt, va_list ap)
{
    if (!putc || !fmt)
        return;
    for (const char *p = fmt; *p; p++) {
        if (*p != '%') {
            putc(arg, *p);
            continue;
        }
        p++;
        if (!*p)
            break;
        int zero_pad = 0;
        if (*p == '0') {
            zero_pad = 1;
            p++;
        }
        int width = 0;
        while (*p >= '0' && *p <= '9') {
            width = width * 10 + (*p - '0');
            p++;
        }
        int long_mod = 0;
        while (*p == 'l') {
            long_mod = 1;
            p++;
        }
        switch (*p) {
        case 'd':
        case 'i': {
            long val = long_mod ? (long)va_arg(ap, long)
                                : (long)(int)va_arg(ap, int);
            int neg = val < 0;
            unsigned long u = neg ? (unsigned long)(-val) : (unsigned long)val;
            char buf[24];
            int len = 0;
            if (u == 0)
                buf[len++] = '0';
            while (u) {
                buf[len++] = (char)('0' + (u % 10));
                u /= 10;
            }
            for (int i = 0, j = len - 1; i < j; i++, j--) {
                char t = buf[i];
                buf[i] = buf[j];
                buf[j] = t;
            }
            if (neg && zero_pad)
                putc(arg, '-');
            for (int i = len + (neg ? 1 : 0); i < width; i++)
                putc(arg, zero_pad ? '0' : ' ');
            if (neg && !zero_pad)
                putc(arg, '-');
            for (int i = 0; i < len; i++)
                putc(arg, buf[i]);
            break;
        }
        case 'u': {
            unsigned long u = long_mod ? va_arg(ap, unsigned long)
                                       : (unsigned long)va_arg(ap, unsigned int);
            char buf[24];
            int len = 0;
            if (u == 0)
                buf[len++] = '0';
            while (u) {
                buf[len++] = (char)('0' + (u % 10));
                u /= 10;
            }
            for (int i = 0, j = len - 1; i < j; i++, j--) {
                char t = buf[i];
                buf[i] = buf[j];
                buf[j] = t;
            }
            for (int i = len; i < width; i++)
                putc(arg, zero_pad ? '0' : ' ');
            for (int i = 0; i < len; i++)
                putc(arg, buf[i]);
            break;
        }
        case 'x':
        case 'X': {
            unsigned long u = long_mod ? va_arg(ap, unsigned long)
                                       : (unsigned long)va_arg(ap, unsigned int);
            const char *digits = (*p == 'X') ? "0123456789ABCDEF"
                                             : "0123456789abcdef";
            char buf[18];
            int len = 0;
            if (u == 0)
                buf[len++] = '0';
            while (u) {
                buf[len++] = digits[u & 0xF];
                u >>= 4;
            }
            for (int i = 0, j = len - 1; i < j; i++, j--) {
                char t = buf[i];
                buf[i] = buf[j];
                buf[j] = t;
            }
            for (int i = len; i < width; i++)
                putc(arg, zero_pad ? '0' : ' ');
            for (int i = 0; i < len; i++)
                putc(arg, buf[i]);
            break;
        }
        case 'p': {
            unsigned long u = va_arg(ap, unsigned long);
            putc(arg, '0');
            putc(arg, 'x');
            char buf[18];
            int len = 0;
            if (u == 0)
                buf[len++] = '0';
            while (u) {
                buf[len++] = "0123456789abcdef"[u & 0xF];
                u >>= 4;
            }
            for (int i = len - 1; i >= 0; i--)
                putc(arg, buf[i]);
            break;
        }
        case 's': {
            const char *s = va_arg(ap, const char *);
            emit_str(putc, arg, s ? s : "(null)", width);
            break;
        }
        case 'c':
            putc(arg, (char)va_arg(ap, int));
            break;
        case '%':
            putc(arg, '%');
            break;
        default:
            putc(arg, '%');
            putc(arg, *p);
            break;
        }
    }
}

void bc_format(bc_putc_fn putc, void *arg, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    bc_vformat(putc, arg, fmt, ap);
    va_end(ap);
}
