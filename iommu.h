#ifndef AXIOME_IOMMU_H
#define AXIOME_IOMMU_H

struct axdrv_device;

enum iommu_state {
    IOMMU_STATE_UNAVAILABLE = 0,
    IOMMU_STATE_DISCOVERED,
    IOMMU_STATE_READY
};

/* Discover firmware-described remapping hardware. This stage never enables
   translation; READY is reserved for a future fully configured backend. */
void iommu_init(void);
enum iommu_state iommu_get_state(void);

/* True only after a device is attached to a verified isolated domain.
   Currently fails closed for every device. */
int iommu_device_isolated(const struct axdrv_device *device);

#endif
