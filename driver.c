#include "driver.h"
#include "slab.h"
#include "printk.h"
#include "string.h"
#include "ide.h"
#include "serial.h"
#include "framebuffer.h"
#include "vmm.h"
#include "sched.h"
#include "xhci.h"
#include "input.h"
#include "pty.h"
#include "drm/drm.h"
#include "drm/axw_dev.h"
#include "aluminium.h"
#include "random.h"
#include <stddef.h>
#include <axdrivers/axdrv.h>
#include <axdrivers/kernel/core/axdrv_core.h>
#include <axdrivers/pci.h>
#include <axdrivers/usb.h>

static struct driver *g_drivers;
static struct device *g_devices;

static void dname(char *dst, const char *src)
{
    int i = 0;
    for (; src[i] && i < 31; i++)
        dst[i] = src[i];
    dst[i] = 0;
}

/* ---------------------------------------------------------------- *
 * Registry
 *
 * Legacy registrations are mirrored in the axdrivers core
 * (struct axdrv_driver / struct axdrv_device) so that the new
 * model, matching and lifecycle are available; the legacy API
 * stays for compatibility.
 * ---------------------------------------------------------------- */

/* FNV-1a of a string: a stable placeholder device id for legacy devices
   that have no bus id. */
static uint64_t name_hash(const char *s)
{
    uint64_t h = 1469598103934665603ULL;
    for (; *s; s++)
    {
        h ^= (uint64_t)(uint8_t)*s;
        h *= 1099511628211ULL;
    }
    return h;
}

/* Convert a legacy struct driver into the axdrivers driver model.
   The legacy match fields become one axdrv_id; match_flags selects
   which fields must match. */
static struct axdrv_id legacy_driver_id(const struct driver *d)
{
    struct axdrv_id id;
    memset(&id, 0, sizeof(id));
    id.match_flags = AXDRV_MATCH_NONE;
    if (d->vendor != DRV_ANY)
    {
        id.vendor_id = d->vendor;
        id.match_flags |= AXDRV_MATCH_VENDOR;
    }
    if (d->device != DRV_ANY)
    {
        id.device_id = d->device;
        id.match_flags |= AXDRV_MATCH_DEVICE;
    }
    if (d->pci_class != (uint8_t)(DRV_ANY & 0xFF))
    {
        id.class_code = d->pci_class;
        id.match_flags |= AXDRV_MATCH_CLASS;
    }
    if (d->pci_subclass != (uint8_t)(DRV_ANY & 0xFF))
    {
        id.subclass = d->pci_subclass;
        id.match_flags |= AXDRV_MATCH_SUBCLASS;
    }
    return id;
}

static int axdrv_legacy_probe(struct axdrv_device *dev);

static struct axdrv_driver *legacy_driver_to_axdrv(struct driver *d)
{
    struct axdrv_driver *a = (struct axdrv_driver *)kmalloc(sizeof(*a));
    if (!a)
        return 0;
    memset(a, 0, sizeof(*a));
    a->name = d->name;
    struct axdrv_id *ids = (struct axdrv_id *)kmalloc(sizeof(struct axdrv_id));
    if (!ids)
    {
        kfree(a);
        return 0;
    }
    ids[0] = legacy_driver_id(d);
    a->ids = ids;
    a->id_count = 1;
    /* Legacy drivers only implement the legacy probe for now; the
       new ops callbacks (start/stop/remove/suspend/resume) stay
       NULL, which the lifecycle code treats as "nothing to do". */
    a->ops = (struct axdrv_driver_ops *)kmalloc(sizeof(struct axdrv_driver_ops));
    if (!a->ops)
    {
        kfree(ids);
        kfree(a);
        return 0;
    }
    memset(a->ops, 0, sizeof(*a->ops));
    a->ops->probe = axdrv_legacy_probe;
    return a;
}

void driver_register(struct driver *d)
{
    d->next = g_drivers;
    g_drivers = d;
    struct axdrv_driver *a = legacy_driver_to_axdrv(d);
    if (a)
        axdrv_driver_register(a);
}

void driver_unregister(struct driver *d)
{
    if (d == g_drivers)
    {
        g_drivers = d->next;
        d->next = 0;
    }
    else
    {
        for (struct driver *p = g_drivers; p && p->next; p = p->next)
        {
            if (p->next == d)
            {
                p->next = d->next;
                d->next = 0;
                break;
            }
        }
    }
    struct axdrv_driver *a = axdrv_driver_find(d->name);
    if (a)
    {
        /* axdrv_driver_unregister() destroys the devices owned by
           the driver first (remove() runs through
           axdrv_device_destroy). */
        axdrv_driver_unregister(a);
    }
}

void device_register(struct device *d)
{
    d->next = g_devices;
    g_devices = d;
    struct axdrv_device *ad = (struct axdrv_device *)kmalloc(sizeof(*ad));
    if (ad)
    {
        memset(ad, 0, sizeof(*ad));
        ad->id = name_hash(d->name);
        ad->bus = AXDRV_BUS_NONE;
        ad->state = AXDRV_STATE_DISCOVERED;
        ad->driver = 0;
        ad->bus_device = 0;
        ad->driver_data = d;
        ad->parent = 0;
        axdrv_device_register(ad);
    }
}

struct device *device_find(const char *name)
{
    for (struct device *d = g_devices; d; d = d->next)
        if (strcmp(d->name, name) == 0)
            return d;
    return 0;
}

int device_enumerate(struct device **out, int max)
{
    int n = 0;
    for (struct device *d = g_devices; d && n < max; d = d->next)
        out[n++] = d;
    return n;
}

static struct driver *driver_find_by_name(const char *name);

/* Probe adapter for the axdrivers ops of a legacy driver: the legacy
   probe takes a struct pci_device*, while the new ops take the
   axdrv_device (whose bus_device is the PCI function). */
static int axdrv_legacy_probe(struct axdrv_device *dev)
{
    if (!dev || !dev->driver || !dev->driver->name)
        return 1;
    struct driver *legacy = driver_find_by_name(dev->driver->name);
    if (!legacy || !legacy->probe)
        return 1;
    struct pci_device *pdev = (struct pci_device *)dev->bus_device;
    if (!pdev)
        return 1;
    return legacy->probe(pdev);
}

/* Find a legacy driver by name (used to run its probe for a matched
   axdrv_driver). */
static struct driver *driver_find_by_name(const char *name)
{
    for (struct driver *d = g_drivers; d; d = d->next)
        if (strcmp(d->name, name) == 0)
            return d;
    return 0;
}

/* Ensure a legacy struct driver exists for an axdrv_driver (created
   from its ids). Used to set pci_device.owner and keep legacy
   lookups working for drivers that registered through the new
   API only. */
static struct driver *driver_legacy_for_axdrv(const struct axdrv_driver *a)
{
    struct driver *d = driver_find_by_name(a->name);
    if (d)
        return d;
    struct axdrv_driver *ad = axdrv_driver_find(a->name);
    if (!ad)
        return 0;
    d = (struct driver *)kmalloc(sizeof(*d));
    if (!d)
        return 0;
    memset(d, 0, sizeof(*d));
    d->name = ad->name;
    for (size_t i = 0; i < ad->id_count; i++)
    {
        if (ad->ids[i].match_flags & AXDRV_MATCH_VENDOR)
            d->vendor = ad->ids[i].vendor_id;
        if (ad->ids[i].match_flags & AXDRV_MATCH_DEVICE)
            d->device = ad->ids[i].device_id;
        if (ad->ids[i].match_flags & AXDRV_MATCH_CLASS)
            d->pci_class = ad->ids[i].class_code;
        if (ad->ids[i].match_flags & AXDRV_MATCH_SUBCLASS)
            d->pci_subclass = ad->ids[i].subclass;
    }
    d->probe = 0;
    d->next = g_drivers;
    g_drivers = d;
    return d;
}

/* Get (or create) the axdrv_device for a PCI function. */
static struct axdrv_device *axdrv_device_for_pci(struct pci_device *pdev)
{
    uint64_t dev_id = ((uint64_t)pdev->vendor << 32) | (uint64_t)pdev->device;
    struct axdrv_device *ad = axdrv_device_find_by_id(dev_id);
    if (!ad)
        ad = axdrv_device_create(dev_id, AXDRV_BUS_PCI, pdev);
    return ad;
}

/* ---- Bus adapter accessors (public axdrivers/pci.h, usb.h) ---- */

void *axdrv_pci_bus_device(struct axdrv_device *dev)
{
    if (!dev || dev->bus != AXDRV_BUS_PCI)
        return 0;
    return dev->bus_device;
}

uint64_t axdrv_pci_dev_id(const struct axdrv_device *dev)
{
    if (!dev || dev->bus != AXDRV_BUS_PCI)
        return 0;
    return dev->id;
}

void *axdrv_usb_bus_device(struct axdrv_device *dev)
{
    if (!dev || dev->bus != AXDRV_BUS_USB)
        return 0;
    return dev->bus_device;
}

/* ---------------------------------------------------------------- *
 * Probe matching
 * ---------------------------------------------------------------- */
int driver_probe_pci(struct pci_device *pdev)
{
    /* Already claimed by a driver. Probing again would re-run hardware
       initialisation (and re-print "bound"): every .kxt init and every
       rescan walks the whole PCI list, so this must be a silent no-op. */
    if (pdev->owner)
        return 1;
    struct axdrv_id pci_id;
    memset(&pci_id, 0, sizeof(pci_id));
    pci_id.vendor_id = pdev->vendor;
    pci_id.device_id = pdev->device;
    pci_id.class_code = pdev->class_code;
    pci_id.subclass = pdev->subclass;
    pci_id.prog_if = pdev->prog_if;
    pci_id.match_flags = AXDRV_MATCH_ALL;

    struct axdrv_driver *drv = axdrv_driver_match(&pci_id);
    if (!drv)
        return 0;

    /* The axdrv_device for this PCI function (created if needed). */
    struct axdrv_device *ad = axdrv_device_for_pci(pdev);
    if (!ad)
        return 0;
    ad->driver = drv;

    /* Run the probe: through the driver's new ops->probe adapter when
       the driver implements the new model, otherwise through the
       legacy probe. */
    int result;
    if (drv->ops && drv->ops->probe)
        result = drv->ops->probe(ad);
    else
    {
        struct driver *legacy = driver_find_by_name(drv->name);
        if (!legacy || !legacy->probe)
            result = 0;
        else
            result = legacy->probe(pdev);
    }
    if (result < 0)
        return 0;

    struct driver *legacy = driver_legacy_for_axdrv(drv);
    if (legacy)
        pdev->owner = legacy;
    printk("DRV: %s bound to %x:%x\n", drv->name,
           (int)pdev->vendor, (int)pdev->device);
    axdrv_device_set_state(ad, AXDRV_STATE_MATCHED);
    return 1;
}

void driver_probe_all(void)
{
    for (struct pci_device *p = pci_first(); p; p = p->next)
    {
        /* Every enumerated PCI function gets an axdrv_device, even
           if no driver claims it (state DISCOVERED). */
        (void)axdrv_device_for_pci(p);
        driver_probe_pci(p);
    }
}

/* 12.9 Hotplug: re-enumerate the PCI bus and probe only what is new.
   pci_init() rebuilds the device list from scratch, so owners recorded on
   the old structs are re-attached by bus/dev/func first — otherwise every
   rescan would re-run all hardware init (and re-print every "bound" line).
   Functions that appear for the first time stay unclaimed and get probed. */
void driver_rescan(void)
{
    struct { uint8_t bus, dev, func; struct driver *owner; } keep[64];
    int n = 0;
    for (struct pci_device *p = pci_first(); p && n < 64; p = p->next)
    {
        if (!p->owner)
            continue;
        keep[n].bus = p->bus; keep[n].dev = p->dev;
        keep[n].func = p->func; keep[n].owner = p->owner;
        n++;
    }
    pci_init();
    for (struct pci_device *p = pci_first(); p; p = p->next)
        for (int i = 0; i < n; i++)
            if (p->bus == keep[i].bus && p->dev == keep[i].dev &&
                p->func == keep[i].func)
            {
                p->owner = keep[i].owner;
                break;
            }
    driver_probe_all();
}

/* ---------------------------------------------------------------- *
 * Device operations for built-in / working devices
 * ---------------------------------------------------------------- */
static long zero_read(struct device *d, uint64_t off, void *buf, size_t len)
{
    (void)d; (void)off;
    memset(buf, 0, len);
    return (long)len;
}
static long zero_write(struct device *d, uint64_t off, const void *buf, size_t len)
{
    (void)d; (void)off; (void)buf;
    return (long)len;
}

/* urandom: the kernel CSPRNG. Shares the RNG with SYS_GETRANDOM. */
static long urandom_read(struct device *d, uint64_t off, void *buf, size_t len)
{
    (void)d; (void)off;
    random_fill(buf, len);
    return (long)len;
}

static long urandom_write(struct device *d, uint64_t off, const void *buf, size_t len)
{
    (void)d; (void)off; (void)buf;
    return (long)len;   /* discard (Linux accepts writes to /dev/urandom) */
}

/* null: reads as EOF, writes are discarded. */
static long null_read(struct device *d, uint64_t off, void *buf, size_t len)
{
    (void)d; (void)off; (void)buf; (void)len;
    return 0;
}

static long null_write(struct device *d, uint64_t off, const void *buf, size_t len)
{
    (void)d; (void)off; (void)buf;
    return (long)len;
}

/* ttyS0: the platform serial console through the HAL serial API. */
static long tty_read(struct device *d, uint64_t off, void *buf, size_t len)
{
    (void)d; (void)off;
    size_t got = 0;
    while (got < len)
    {
        if (!serial_rx_ready(COM1))
            break;
        ((char *)buf)[got++] = serial_getc(COM1);
    }
    return (long)got;
}
static long tty_write(struct device *d, uint64_t off, const void *buf, size_t len)
{
    (void)d; (void)off;
    for (size_t i = 0; i < len; i++)
    {
        char c = ((const char *)buf)[i];
        if (c == '\n') serial_putchar(COM1, '\r');
        serial_putchar(COM1, c);
    }
    return (long)len;
}

/* Block device backed by the legacy ATA driver (ide.c). */
static long ideblk_read(struct device *d, uint64_t off, void *buf, size_t len)
{
    struct block_dev *bd = (struct block_dev *)d->priv;
    if (!bd || !bd->present) return -1;
    uint64_t lba = off >> 9;
    uint32_t nsec = (uint32_t)((len + 511) >> 9);
    uint8_t *tmp = (uint8_t *)kmalloc(nsec * 512);
    if (!tmp) return -1;
    if (blk_read(bd, lba, nsec, tmp) != 0) { kfree(tmp); return -1; }
    size_t got = len; if (got > nsec * 512) got = nsec * 512;
    memcpy(buf, tmp, got);
    kfree(tmp);
    return (long)got;
}
static long ideblk_write(struct device *d, uint64_t off, const void *buf, size_t len)
{
    struct block_dev *bd = (struct block_dev *)d->priv;
    if (!bd || !bd->present) return -1;
    uint64_t lba = off >> 9;
    uint32_t nsec = (uint32_t)((len + 511) >> 9);
    uint8_t *tmp = (uint8_t *)kmalloc(nsec * 512);
    if (!tmp) return -1;
    memcpy(tmp, buf, len);
    if (blk_write(bd, lba, nsec, tmp) != 0) { kfree(tmp); return -1; }
    kfree(tmp);
    return (long)len;
}

/* ---------------------------------------------------------------- *
 * Built-in drivers
 * ---------------------------------------------------------------- */
static int ata_probe(struct pci_device *pdev)
{
    (void)pdev;
    /* Register one /dev/ideN node per present IDE drive so userspace
     * can address any of them (e.g. the install target). */
    static struct block_dev devs[4];
    int n = ide_probe(devs, 4);
    for (int i = 0; i < n; i++)
    {
        char nm[8];
        nm[0] = 'i'; nm[1] = 'd'; nm[2] = 'e';
        nm[3] = (char)('0' + i);
        nm[4] = 0;
        if (device_find(nm))
            continue;
        struct device *d = (struct device *)kmalloc(sizeof(struct device));
        if (!d)
            continue;
        memset(d, 0, sizeof(*d));
        dname(d->name, nm);
        d->major = 3; d->minor = i; d->type = DEV_BLOCK;
        d->total_sectors = devs[i].total_sectors;
        d->drv = 0; d->priv = &devs[i];
        d->ops.read = ideblk_read;
        d->ops.write = ideblk_write;
        device_register(d);
        printk("DRV: %s -> /dev/%s (%lu sectors)\n",
               nm, nm, (unsigned long)devs[i].total_sectors);
    }
    return n > 0 ? 0 : -1;
}

/* ---- fb0 device (framebuffer) ---- */
static long fb_read(struct device *d, uint64_t off, void *buf, size_t len)
{
    (void)d;
    if (!fb_active())
        return -1;
    /* Not meaningful for a framebuffer, but allow reading back pixels. */
    return -1;
}

static long fbdev_write(struct device *d, uint64_t off, const void *buf, size_t len)
{
    (void)d; (void)off;
    if (!fb_active())
        return -1;
    fb_write((const char *)buf);
    return (long)len;
}

static long fb_mmap(struct device *d, uint64_t off, uint64_t virt, size_t len, uint64_t flags)
{
    (void)d;
    (void)flags;
    if (!fb_active())
        return -1;
    struct thread *t = sched_current();
    if (!t || !t->mmu)
        return -1;
    /* Bound [off, off+len) to the framebuffer: fb_addr()+off otherwise
       translates ANY kernel VA (identity map / kernel half) and maps
       arbitrary physical frames RW into userspace. */
    uint64_t fb_bytes = (uint64_t)fb_pitch() * (uint64_t)fb_height();
    if (off > fb_bytes || (uint64_t)len > fb_bytes - off)
        return -1;
    size_t pages = (len + PAGE_SIZE - 1) >> PAGE_SHIFT;
    for (size_t i = 0; i < pages; i++)
    {
        uint64_t va = (uint64_t)(uintptr_t)fb_addr() + off + i * PAGE_SIZE;
        uint64_t pa = vmm_virt_to_phys(va);
        if (!pa)
            return -1;
        if (vmm_map_page_in(t->mmu, virt + i * PAGE_SIZE, pa,
                             MMU_USER | MMU_WRITE | MMU_SHARED) < 0)
            return -1;
    }
    return 0;
}

static struct dev_ops fb_ops = {
    .read  = fb_read,
    .write = fbdev_write,
    .mmap  = fb_mmap,
};

static int vga_probe(struct pci_device *pdev)
{
    (void)pdev;
    if (device_find("fb0"))
        return 0;
    if (!fb_active())
        return 0;
    struct device *d = (struct device *)kmalloc(sizeof(struct device));
    memset(d, 0, sizeof(*d));
    dname(d->name, "fb0");
    d->major = 29; d->minor = 0; d->type = DEV_CHAR;
    d->ops = fb_ops;
    device_register(d);
    printk("DRV: fb0 -> /Devices/fb0 (framebuffer %ux%u)\n",
           fb_width(), fb_height());
    return 0;
}

/* NOTE: the NVMe and AHCI (SATA) drivers are built into the kernel image
   (modules/nvme.c and modules/sata.c compiled with AXIOME_BUILTIN_DRIVER,
   registered below). They used to ship as loadable .kxt modules; moving them
   in-kernel guarantees the boot disk drivers are present before init runs,
   with no dependence on /System/Extensions or the module loader. */

static struct driver ata_drv = {
    .name = "ata-ide", .vendor = DRV_ANY, .device = DRV_ANY,
    .pci_class = 0x01, .pci_subclass = 0x01, .probe = ata_probe,
};
static struct driver xhci_drv = {
    .name = "xhci", .vendor = DRV_ANY, .device = DRV_ANY,
    .pci_class = 0x0C, .pci_subclass = 0x03, .probe = xhci_probe,
};
static struct driver vga_drv = {
    .name = "vga", .vendor = 0x1234, .device = 0x1111,
    .pci_class = DRV_ANY, .pci_subclass = DRV_ANY, .probe = vga_probe,
};

/* NOTE: the e1000 NIC driver is no longer compiled into the kernel. It ships
   as a loadable module (kernel/modules/e1000.kxt) and is loaded at runtime
   via the .kxt framework (insmod/kxtload). See module.h / module.c. */

/* ---------------------------------------------------------------- *
 * Bootstrap
 * ---------------------------------------------------------------- */
void driver_init(void)
{
    driver_register(&ata_drv);
    driver_register(&xhci_drv);
    driver_register(&vga_drv);
    sata_driver_init();
    nvme_driver_init();
    virtio_net_driver_init();
    rtl8168_driver_init();

    /* Static character devices (no PCI dependence). File-scope statics:
       the old kmalloc'd registrations could silently vanish when the
       early heap was exhausted during boot probe (observed as
       /dev/urandom and /dev/zero lookups failing with ENOENT). */
    static struct device null_dev = {
        .major = 1, .minor = 3, .type = DEV_CHAR,
        .ops = { .read = null_read, .write = null_write },
    };
    dname(null_dev.name, "null");
    device_register(&null_dev);

    static struct device zero_dev = {
        .major = 1, .minor = 5, .type = DEV_CHAR,
        .ops = { .read = zero_read, .write = zero_write },
    };
    dname(zero_dev.name, "zero");
    device_register(&zero_dev);

    static struct device tty_dev = {
        .major = 4, .minor = 0, .type = DEV_CHAR,
        .ops = { .read = tty_read, .write = tty_write },
    };
    dname(tty_dev.name, "ttyS0");
    device_register(&tty_dev);

    static struct device urandom_dev = {
        .major = 1, .minor = 9, .type = DEV_CHAR,
        .ops = { .read = urandom_read, .write = urandom_write },
    };
    dname(urandom_dev.name, "urandom");
    device_register(&urandom_dev);

    /* DRM/KMS/GEM core: registers /dev/dri/card0, wraps GOP as KMS device. */
    drm_init();

    /* AXW display protocol device: /devices/axw0 */
    axw_dev_init();

    /* Aluminium graphics API device: /devices/aluminium0 */
    aluminium_init();

    /* Unified GUI input queue (keyboard + mouse for GUI clients). */
    input_init();

    /* Pseudoterminals (/devices/ptmx + /devices/pts0..3). */
    pty_init();

    printk("DRV: framework initialized\n");

    /* Probe drivers against the devices enumerated by pci_init(). */
    driver_probe_all();
}
