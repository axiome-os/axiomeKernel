#include "module.h"
#include "printk.h"
#include "slab.h"
#include "string.h"
#include "pmm.h"
#include "vmm.h"
#include "pci.h"
#include "netdev.h"
#include "net_buf.h"
#include "dhcp.h"
#include "driver.h"
#include "ioapic.h"
#include "hal/cshim.h"
#include <axdrivers/axdrv.h>
#include <axdrivers/resource.h>
#include <axdrivers/mmio.h>
#include <axdrivers/irq.h>
#include <axdrivers/dma.h>
#include <axdrivers/pci.h>
#include <axdrivers/usb.h>

/* ===========================================================================
 * Exported kernel symbols available to .kxt modules.
 *
 * Every symbol a module may reference must be listed here exactly once, with
 * a definition visible in this translation unit (so &sym resolves at final
 * link).  The KSYM macro places a {name, address} record into the .ksymtab
 * section, which module.c scans at load time.
 * =========================================================================== */

/* Diagnostics / memory. */
KSYM(printk);
KSYM(kmalloc);
KSYM(kfree);
KSYM(memcpy);
KSYM(memset);
KSYM(strcpy);
KSYM(strlen);

/* Physical / virtual memory. */
KSYM(pmm_alloc_frame);
KSYM(pmm_alloc_frames);
KSYM(pmm_free_frame);
KSYM(pmm_free_frames);
KSYM(vmm_mmap_phys);
KSYM(vmm_unmap_page);
KSYM(vmm_map_page);

/* HAL CPU control (used by shared spinlock.h in modules). */
KSYM(hal_cpu_save_irq);
KSYM(hal_cpu_restore_irq);
KSYM(hal_cpu_pause);

/* PCI bus access. */
KSYM(pci_read32);
KSYM(pci_write32);
KSYM(pci_bar_addr);
KSYM(pci_first);

/* Driver framework. */
KSYM(driver_register);
KSYM(driver_unregister);
KSYM(driver_probe_pci);
KSYM(driver_probe_all);
KSYM(device_register);
KSYM(device_find);

/* axdrivers core (registry, matching, lifecycle). */
KSYM(axdrv_driver_register);
KSYM(axdrv_driver_unregister);
KSYM(axdrv_driver_find);
KSYM(axdrv_driver_match);
KSYM(axdrv_device_register);
KSYM(axdrv_device_unregister);
KSYM(axdrv_device_find_by_id);
KSYM(axdrv_id_match);
KSYM(axdrv_id_specificity);
KSYM(axdrv_device_create);
KSYM(axdrv_device_destroy);
KSYM(axdrv_device_set_state);
KSYM(axdrv_driver_probe);
KSYM(axdrv_driver_start);
KSYM(axdrv_driver_stop);
KSYM(axdrv_driver_remove);
KSYM(axdrv_driver_suspend);
KSYM(axdrv_driver_resume);
KSYM(axdrv_pci_bus_device);
KSYM(axdrv_pci_dev_id);
KSYM(axdrv_usb_bus_device);
KSYM(axdrv_resource_create);
KSYM(axdrv_resource_register);
KSYM(axdrv_resource_unregister);
KSYM(axdrv_resource_find_by_id);
KSYM(axdrv_resource_find_in_use);
KSYM(axdrv_resource_destroy);
KSYM(axdrv_device_add_resource);
KSYM(axdrv_device_remove_resource);
KSYM(axdrv_device_release_all_resources);
KSYM(axdrv_mmio_map);
KSYM(axdrv_mmio_release);
KSYM(axdrv_irq_acquire);
KSYM(axdrv_irq_release);
KSYM(axdrv_dma_alloc);
KSYM(axdrv_dma_release);

/* Network stack. */
KSYM(netdev_register);
KSYM(netdev_register_poll);
KSYM(netdev_unregister_poll);
KSYM(netdev_rx_poll);
KSYM(mbuf_alloc);
KSYM(mbuf_free);
KSYM(mbuf_total_len);
KSYM(dhcp_start);

/* Interrupt control. */
KSYM(ioapic_mask);
