#ifndef AXIOME_DEBUGMODE_H
#define AXIOME_DEBUGMODE_H

/* Kernel debug mode (axboot.cfg `debug=1`).
 *
 * When enabled, printk() mirrors kernel log output to the framebuffer.
 * When disabled (the default), printk() only reaches the serial console and
 * the /var/log/kernel.log ring; the graphical boot splash stays clean.
 * Panics always force framebuffer output. */
void kernel_debug_init(const char *cmdline);
int  kernel_debug_mode(void);
int  kernel_debug_fb(void);
void kernel_debug_force_fb(int on);

/* `splash=0` / `nosplash` in the command line disables the graphical splash
   even when debug mode is off. */
int  kernel_splash_enabled(void);

/* Watchdog / hung-task knobs (watchdog=, watchdog.timeout=, watchdog.panic=,
 * hungtask.timeout=, hungtask.panic=). Defaults: watchdog on, 30 s
 * heartbeat timeout warn-only; hung-task 120 s warn-only. Panic variants
 * are opt-in (hungtask.panic=1, watchdog.panic=1). */
int kernel_watchdog_enabled(void);
int kernel_watchdog_timeout_sec(void);
int kernel_watchdog_panic(void);
int kernel_hungtask_timeout_sec(void);
int kernel_hungtask_panic(void);

/* OOM killer knobs (oom.kill=1 default on, oom.panic=0). */
int kernel_oom_enabled(void);
int kernel_oom_panic(void);

/* Bugcheck restart knobs (bugcheck.restart=1 default on,
 * bugcheck.restart_delay=<s> default 10, bugcheck.dump=1 default on).
 * With restart on: dump -> screen -> notice delay -> acpi_reboot. */
int kernel_bugcheck_restart(void);
int kernel_bugcheck_restart_delay_sec(void);
int kernel_bugcheck_dump(void);

#endif /* AXIOME_DEBUGMODE_H */
