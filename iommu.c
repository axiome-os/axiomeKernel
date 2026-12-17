#include "iommu.h"
#include "acpi.h"
#include "printk.h"

static enum iommu_state s_iommu_state = IOMMU_STATE_UNAVAILABLE;

void iommu_init(void)
{
    int count = acpi_dmar_unit_count();
    if (count <= 0)
    {
        s_iommu_state = IOMMU_STATE_UNAVAILABLE;
        printk("IOMMU: no supported DMAR units; DMA isolation unavailable\n");
        return;
    }

    /* A DMAR table only describes hardware. Until VT-d registers, root/context
       tables, invalidation, and per-device domains are configured and
       verified, hardware presence must not be treated as isolation. */
    s_iommu_state = IOMMU_STATE_DISCOVERED;
    printk("IOMMU: discovered %d DMAR unit(s); translation is not enabled, "
           "DMA isolation unavailable\n", count);
}

enum iommu_state iommu_get_state(void)
{
    return s_iommu_state;
}

int iommu_device_isolated(const struct axdrv_device *device)
{
    (void)device;
    /* Deliberately fail closed until the implementation can prove a PCI
       requester ID is attached to a live, isolated translation domain. */
    return 0;
}
