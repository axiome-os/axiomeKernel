#include "x86_hal.h"
extern "C" {
#include "../mmu.h"
}

namespace hal {
namespace x86_64 {
namespace {

/* MMIO mapping for x86_64: identity-map the 2 MiB huge page that contains
   `phys`, in the PD table of its window (pd_table, pd_table1, pd_table2
   or pd_table3 depending on where the address falls). The old code
   always patched pd_table3, so MMIO outside the 3-4 GiB window corrupted
   unrelated entries and left the rest unmapped. phys >= 4 GiB is covered
   by the PDP 1 GiB (PDPE) identity windows installed by mmu_arch_init(). */
class X86Mmio final : public IMmio
{
public:
    void *map_phys(uint64_t phys, size_t size) override
    {
        (void)size;
        mmu_identity_map_chunk(phys);
        cpu().tlb_flush();
        return (void *)(uintptr_t)phys;
    }
};

alignas(X86Mmio) static uint8_t g_storage[sizeof(X86Mmio)];

} /* namespace */

IMmio *x86_mmio_create(void)
{
    return new (g_storage) X86Mmio();
}

} /* namespace x86_64 */
} /* namespace hal */
