#include "debugmode.h"

static int g_debug;
static int g_splash = 1;
static int g_force_fb;
static int g_watchdog_enabled = 1;
static int g_watchdog_timeout_sec = 30;
static int g_watchdog_panic;
static int g_hungtask_timeout_sec = 120;
static int g_hungtask_panic;
static int g_oom_enabled = 1;
static int g_oom_panic;
static int g_bugcheck_restart = 1;
static int g_bugcheck_restart_delay_sec = 10;
static int g_bugcheck_dump = 1;

static int parse_uint(const char *s, int def)
{
    if (!s || !*s)
        return def;
    int v = 0;
    int any = 0;
    while (*s >= '0' && *s <= '9') {
        v = v * 10 + (*s - '0');
        s++;
        any = 1;
        if (v > 100000)
            break;
    }
    return any ? v : def;
}

static int token_is(const char *s, const char *a, const char *b,
                    const char *c)
{
    /* Compare a NUL/space-terminated token against up to three spellings. */
    const char *alts[3] = { a, b, c };
    for (int i = 0; i < 3; i++) {
        const char *p = s;
        const char *q = alts[i];
        if (!q)
            continue;
        while (*p && *p != ' ' && *p != '\t' && *p == *q) {
            p++;
            q++;
        }
        if ((!*p || *p == ' ' || *p == '\t') && *q == '\0')
            return 1;
    }
    return 0;
}

static int bool_value(const char *value, int def)
{
    if (!value || !*value)
        return def;
    if (value[0] == '1' || value[0] == 'y' || value[0] == 'Y' ||
        value[0] == 't' || value[0] == 'T')
        return 1;
    if (value[0] == '0' || value[0] == 'n' || value[0] == 'N' ||
        value[0] == 'f' || value[0] == 'F')
        return 0;
    return def;
}

void kernel_debug_init(const char *cmdline)
{
    const char *p = cmdline;

    g_debug = 0;
    g_splash = 1;
    g_force_fb = 0;
    g_watchdog_enabled = 1;
    g_watchdog_timeout_sec = 30;
    g_watchdog_panic = 0;
    g_hungtask_timeout_sec = 120;
    g_hungtask_panic = 0;
    g_oom_enabled = 1;
    g_oom_panic = 0;
    g_bugcheck_restart = 1;
    g_bugcheck_restart_delay_sec = 10;
    g_bugcheck_dump = 1;
    if (!p)
        return;

    while (*p) {
        while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')
            p++;
        if (!*p)
            break;
        const char *start = p;
        while (*p && *p != ' ' && *p != '\t' && *p != '\n' && *p != '\r')
            p++;
        const char *end = p;

        char tok[96];
        int n = 0;
        for (const char *q = start; q < end && n < (int)sizeof(tok) - 1; q++)
            tok[n++] = *q;
        tok[n] = '\0';

        char *eq = 0;
        for (char *q = tok; *q; q++)
            if (*q == '=') { eq = q; break; }

        if (eq) {
            *eq = '\0';
            const char *value = eq + 1;
            if (token_is(tok, "debug", 0, 0))
                g_debug = bool_value(value, 1);
            else if (token_is(tok, "splash", 0, 0))
                g_splash = bool_value(value, 1);
            else if (token_is(tok, "watchdog", 0, 0))
                g_watchdog_enabled = bool_value(value, 1);
            else if (token_is(tok, "watchdog.timeout", 0, 0))
                g_watchdog_timeout_sec = parse_uint(value, 30);
            else if (token_is(tok, "watchdog.panic", 0, 0))
                g_watchdog_panic = bool_value(value, 0);
            else if (token_is(tok, "hungtask.timeout", 0, 0))
                g_hungtask_timeout_sec = parse_uint(value, 120);
            else if (token_is(tok, "hungtask.panic", 0, 0))
                g_hungtask_panic = bool_value(value, 0);
            else if (token_is(tok, "oom.kill", 0, 0))
                g_oom_enabled = bool_value(value, 1);
            else if (token_is(tok, "oom.panic", 0, 0))
                g_oom_panic = bool_value(value, 0);
            else if (token_is(tok, "bugcheck.restart", 0, 0))
                g_bugcheck_restart = bool_value(value, 1);
            else if (token_is(tok, "bugcheck.restart_delay", 0, 0)) {
                int d = parse_uint(value, 10);
                g_bugcheck_restart_delay_sec = d > 60 ? 60 : d;
            } else if (token_is(tok, "bugcheck.dump", 0, 0))
                g_bugcheck_dump = bool_value(value, 1);
        } else {
            if (token_is(tok, "debug", "debugon", 0))
                g_debug = 1;
            else if (token_is(tok, "nodebug", "debugoff", 0))
                g_debug = 0;
            else if (token_is(tok, "nosplash", "nospash", 0))
                g_splash = 0;
        }
    }
}

int kernel_debug_mode(void)
{
    return g_debug;
}

int kernel_debug_fb(void)
{
    return g_debug || g_force_fb;
}

void kernel_debug_force_fb(int on)
{
    g_force_fb = on != 0;
}

int kernel_splash_enabled(void)
{
    return g_splash;
}

int kernel_watchdog_enabled(void)
{
    return g_watchdog_enabled;
}

int kernel_watchdog_timeout_sec(void)
{
    return g_watchdog_timeout_sec;
}

int kernel_watchdog_panic(void)
{
    return g_watchdog_panic;
}

int kernel_hungtask_timeout_sec(void)
{
    return g_hungtask_timeout_sec;
}

int kernel_hungtask_panic(void)
{
    return g_hungtask_panic;
}

int kernel_oom_enabled(void)
{
    return g_oom_enabled;
}

int kernel_oom_panic(void)
{
    return g_oom_panic;
}

int kernel_bugcheck_restart(void)
{
    return g_bugcheck_restart;
}

int kernel_bugcheck_restart_delay_sec(void)
{
    return g_bugcheck_restart_delay_sec;
}

int kernel_bugcheck_dump(void)
{
    return g_bugcheck_dump;
}
