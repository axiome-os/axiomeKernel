#include "serial.h"
#include "printk.h"
#include "debugmode.h"
#include "splash.h"
#include "axboot.h"
#include "framebuffer.h"
#include "pmm.h"
#include "apic.h"
#include "clock.h"
#include "cmos.h"
#include "rtc_efi.h"
#include "tss.h"
#include "ioapic.h"
#include "keyboard.h"
#include "tty.h"
#include "vfs.h"
#include "pci.h"
#include "driver.h"
#include "mouse.h"
#include "softirq.h"
#include "vmm.h"
#include "slab.h"
#include "sched.h"
#include "syscall.h"
#include "elf.h"
#include "ide.h"
#include "fat32.h"
#include "axiomefs.h"
#include "axfs2.h"
#include "security.h"
#include "netdev.h"
#include "socket.h"
#include "loopback.h"
#include "tcp.h"
#include "arp.h"
#include "module.h"
#include "acpi.h"
#include "mmap.h"
#include "hal/cshim.h"
#include "hal/hal_bootinfo.h"
#include "gfx/manager.h"
#include "xhci.h"
#include "cpu.h"
#include "smp.h"
#include "bugcheck/bugcheck.h"
#include "watchdog.h"

void axboot_parse(struct axboot_info *info);
void isr_init(void);

/* Load the init program from the root partition and start it as PID 1.
   The buffer is freed after exec_user_program() copies it into the new
   address space. */
static void exec_init_from_disk(void)
{
    uint8_t *buf = 0;
    size_t size = 0;
    if (vfs_read_file("/bin/init", &buf, &size) != 0)
    {
        printk("Init: cannot load /bin/init from disk\n");
        return;
    }
    printk("Init: loaded %lu bytes from /bin/init\n", size);
    exec_user_program(buf, size, "init");    kfree(buf);}

/* Respawn the userspace init process after it has exited. */
void kernel_respawn_init(void)
{
    printk("Init: respawning userspace init\n");
    exec_init_from_disk();
}

void kmain(struct axboot_info *info)
{
    /* Per-CPU storage + GS base for the BSP, before anything can run on
       (or query) a CPU context. Parses smp=/maxcpus=/x2apic= switches. */
    cpu_init_early(info ? info->cmdline : "");

    hal_init();
#ifdef CONFIG_SERIAL
    serial_init(COM1);
#endif

    /* Read debug/splash switches from the axboot kernel command line before
       the first printk so debug mode applies to the whole boot. */
    kernel_debug_init(info ? info->cmdline : "");
    fb_configure_cmdline(info ? info->cmdline : "");

    printk("axiomeOS booting...\n");

    axboot_parse(info);

    pmm_init();
    vmm_init();
    fb_init_buffers();
    /* Paint the logo + progress bar as soon as the back-buffer exists.  With
       debug mode on this is a no-op so the framebuffer can be a log console. */
    splash_show();
    acpi_init(acpi_rsdp_addr);
    splash_set_progress(300);

    /* Boot environment as seen through the HAL (filled by the boot glue,
       e.g. mb2.c). */
    struct hal_bootinfo *bi = hal_bootinfo();

    if (bi->framebuffer_present && kernel_debug_mode())
    {
        printk("Hello, axiomeOS!\n");
        printk("Framebuffer active\n");
    }
    else if (!bi->framebuffer_present)
    {
        printk("No framebuffer available\n");
    }

    void *p = pmm_alloc_frame();
    printk("PMM: allocated frame at 0x%lx\n", (unsigned long)p);
    if (p)
    {
        pmm_free_frame(p);
        printk("PMM: freed\n");
    }

    slab_init();

    printk("--- Phase 4: Memory stress test ---\n");
    {
        uint64_t before = pmm_free_count();
        void *ptrs[32];
        int n;
        for (n = 0; n < 32; n++)
        {
            ptrs[n] = kmalloc(64);
            if (!ptrs[n]) break;
            *(volatile uint64_t *)ptrs[n] = 0xCAFEBABE;
        }
        printk("Slab: allocated %d objects (64 bytes each)\n", n);

        for (int i = 0; i < n; i++)
        {
            if (*(volatile uint64_t *)ptrs[i] != 0xCAFEBABE)
                printk("  ERROR: data corruption at ptr[%d]\n", i);
            kfree(ptrs[i]);
        }
        uint64_t after = pmm_free_count();
        printk("Slab: freed all, frames before=%lu after=%lu\n", before, after);

        uint64_t phys = (uint64_t)pmm_alloc_frame();
        if (phys)
        {
            void *mapped = vmm_mmap_phys(phys, 1, MMU_WRITE);
            printk("VMM: mapped phys 0x%lx -> virt %p\n", phys, mapped);
            if (mapped)
            {
                *(volatile uint64_t *)mapped = 0xDEADBEEF;
                printk("VMM: wrote 0x%lx to mapped region, readback=0x%lx\n",
                       0xDEADBEEFull, *(volatile uint64_t *)mapped);
            }
            pmm_free_frame((void *)phys);
        }

        uint64_t demand_virt = 0xFFFFFE8000000000ULL;
        uint64_t dp_page = (uint64_t)pmm_alloc_frame();
        if (dp_page)
        {
            if (vmm_map_page(demand_virt, dp_page, MMU_WRITE) == 0)
            {
                *(volatile char *)demand_virt = 'D';
                uint64_t mapped = vmm_virt_to_phys(demand_virt);
                printk("VMM: demand-mapped 0x%lx -> phys 0x%lx (readback '%c')\n",
                       demand_virt, mapped, *(volatile char *)demand_virt);
            }
            else
                printk("VMM: demand map failed\n");
        }
    }
    printk("--- Phase 4: memory test done ---\n");
    splash_set_progress(360);

    tss_init();
    isr_init();
    /* Map EFI runtime services pages and read GetTime() now that the IDT is
       live and vmm_mmap_phys() is available.  Must be before hal_timer_start()
       changes any APIC state, and well before IRQs are enabled. */
    rtc_efi_init();
    hal_timer_start(0x10000);
    /* Start the periodic timer at the calibrated 1 ms period (count=0). */
    apic_timer_start(0);
    ioapic_init();
    keyboard_init();
    tty_init();
#ifdef CONFIG_SERIAL
    serial_init_input();
#endif
    mouse_init();
    splash_set_progress(430);

    /* Enable IRQs and calibrate the APIC tick rate here, before sched_init
       spawns threads: the calibration busy-waits on PIT windows and must
       run unpreempted (with threads live it can starve and hang boot right
       after the "APIC: tick" marker). The timer handler is NULL-safe before
       sched_init (sched_tick and signal delivery guard current==NULL), and
       no user thread exists yet to be interrupted. */
    printk("APIC: tick");
    hal_cpu_irq_enable();
    apic_calibrate_post_irq();

    sched_init();

    /* Deliberate-fault self-test for bugcheck verification. Opt-in via
     * the bugtest= cmdline token only (see bugcheck/selftest.c). */
    bugcheck_selftest_start(info ? info->cmdline : 0);

    syscall_init();

    /* Bring up application processors now that the scheduler, IDT, LAPIC
       calibration and slab/PMM are live. APs start parked/idle; the BSP
       keeps booting even if an AP fails to come online. */
    smp_init();

    /* x2APIC mode is switched only after the SMP INIT/SIPI sequence
       (see apic_switch_x2apic): in x2APIC mode the MMIO ICR
       registers are reserved. */
    apic_switch_x2apic();

    vfs_init();

    procfs_init();

    pci_init();
    splash_set_progress(500);

    /* Graphics stack: GOP is already live via fb_*. Intel/Bochs stay off.
       virtio-gpu, when present, takes the QEMU scanout; fb_flush then
       forwards dirty rects with TRANSFER+FLUSH. */
    gfx_init();
    printk("gfx: active='%s'\n", gfx_active_name());
    fb_start_flush_thread();
    splash_set_progress(580);

    /* Network stack init: mbuf pool, loopback, protocol handlers.
       Must come before driver_init() because e1000 probe needs mbufs. */
    net_init();
    socket_init();
    splash_set_progress(650);

    driver_init();
    devfs_init();
    module_init_subsys();
    splash_set_progress(720);

    fat32_automount();

    /* Mount the AXFS2 persistent root from partition 1 of the
       boot disk (second MBR partition, 0-indexed) and parse
       /etc/passwd from it into the in-kernel user database.
       Fall back to axiomefs. Try IDE first, then USB MSC
       (flash drive). */
    if (axfs2_mount_part(0, 0, 1, "/") != 0) {
        if (axiomefs_mount_part(0, 0, 1, "/") != 0) {
            for (int i = 0; i < 16; i++) {
                struct block_dev *bd = xhci_get_block_dev(i);
                if (!bd) break;
                if (axfs2_mount_block(bd, 1, "/") == 0)
                    break;
                if (axiomefs_mount_block(bd, 1, "/") == 0)
                    break;
            }
        }
    }
    security_init();
    splash_set_progress(820);

    klog_init_late();
    splash_set_progress(880);

    uint64_t sys_ret = syscall_dispatch(SYS_PRINT, (uint64_t)"hello from syscall dispatch", 0, 0, 0, 0, 0);
    printk("Syscall dispatch returned: %lu\n", sys_ret);

    exec_init_from_disk();
    splash_set_progress(950);
    /* Hand over a clean screen before the main loop, so the shell cannot
       paint its first output on top of a splash that is about to be cleared. */
    splash_hide();
    uint64_t yield_count = 0;
    /* IRQs were enabled and the APIC tick rate calibrated much earlier
       (before sched_init); see the call site after mouse_init(). */

    /* Determine boot epoch:
       1. Try EFI runtime services GetTime() — precise UTC from firmware RTC.
       2. Fall back to BUILD_TIME_UNIX (compile-time timestamp) if EFI
          is unavailable or returns an error. */
    uint64_t boot_unix = rtc_efi_get_unix();
    if (boot_unix == 0)
    {
        boot_unix = BUILD_TIME_UNIX;
        printk("Clock: EFI time unavailable, using build timestamp\n");
    }
    else
    {
        printk("Clock: using EFI RTC time\n");
    }

    /* Read timezone offset from /System/Configuration/timezone.
       File format: a single signed integer, seconds east of UTC (e.g. "10800").
       Falls back to the build-host offset (BUILD_TZ_OFFSET_SEC) if absent. */
    int64_t tz_offset = (int64_t)BUILD_TZ_OFFSET_SEC;
    {
        uint8_t *tz_buf = 0;
        size_t   tz_len = 0;
        if (vfs_read_file("/System/Configuration/timezone", &tz_buf, &tz_len) == 0
            && tz_buf && tz_len > 0)
        {
            int64_t v = 0;
            int neg = 0;
            size_t i = 0;
            if (tz_buf[i] == '-') { neg = 1; i++; }
            else if (tz_buf[i] == '+') { i++; }
            for (; i < tz_len && tz_buf[i] >= '0' && tz_buf[i] <= '9'; i++)
                v = v * 10 + (tz_buf[i] - '0');
            tz_offset = neg ? -v : v;
            kfree(tz_buf);
            printk("Clock: timezone from config: %ld s\n", (long)tz_offset);
        }
        else
        {
            printk("Clock: timezone from build default: %ld s\n", (long)tz_offset);
        }
    }
    clock_init(boot_unix, tz_offset);
    watchdog_start();
    klog_flush();
    klog_start_thread();   /* periodic flushes now on klogd (below) */
    sched_yield();    while (1)
    {
        watchdog_heartbeat();
        softirq_poll();
        netdev_poll_all();
        xhci_poll();

        yield_count++;
        if ((yield_count % 50) == 0)
        {
            arp_tick();
            tcp_tick((uint32_t)(clock_mono_ns() / 1000000ULL));
        }
        if ((yield_count % 5) == 0)
        {
            /* klog flushing moved to the klogd thread: a wedged disk
               must not stall this heartbeat-supervised loop. */
            fb_flush();
            sched_yield();
        }

        hal_cpu_halt();
    }
}
