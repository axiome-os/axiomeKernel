#include "x86_hal.h"
#include "../../../apic.h"
#include "../../../ioapic.h"

extern "C" int module_addr_dying(void *);

namespace hal {
namespace x86_64 {
namespace {

struct IrqSlot
{
    IrqHandlerFn fn;
    void        *ctx;
};

/* APIC/IOAPIC-backed interrupt controller for x86_64. */
class X86IrqController final : public IIrqController
{
public:
    X86IrqController()
    {
        for (int i = 0; i < 256; i++)
        {
            slots_[i].fn = nullptr;
            slots_[i].ctx = nullptr;
        }
    }

    int register_handler(int vector, IrqHandlerFn fn, void *ctx) override
    {
        if (vector < 0 || vector > 255)
            return -1;
        /* Publish ctx first, fn last (release): a racing dispatch
           must never pair the new fn with a stale ctx. */
        slots_[vector].ctx = ctx;
        __atomic_store_n((void **)&slots_[vector].fn, (void *)fn,
                         __ATOMIC_RELEASE);
        return 0;
    }

    int unregister_handler(int vector) override
    {
        if (vector < 0 || vector > 255)
            return -1;
        __atomic_store_n((void **)&slots_[vector].fn, (void *)nullptr,
                         __ATOMIC_RELEASE);
        slots_[vector].ctx = nullptr;
        return 0;
    }

    void dispatch(int vector, void *frame) override
    {
        (void)frame;
        if (vector < 0 || vector > 255)
            return;
        /* Load once: the old code read fn twice, so a concurrent
           unregister between the check and the call invoked a null
           or half-published handler. */
        IrqHandlerFn fn = (IrqHandlerFn)__atomic_load_n(
            (void **)&slots_[vector].fn, __ATOMIC_ACQUIRE);
        if (fn)
        {
            /* Module quiesce: handlers belonging to a dying module
               are skipped (and EOI'd) so unload never frees code
               under an in-flight interrupt. */
            if (module_addr_dying((void *)fn))
            {
                apic_eoi();
                return;
            }
            void *ctx = slots_[vector].ctx;
            fn(ctx, frame);
        }
        else
        {
            /* No handler: still EOI, or the LAPIC ISR bit stays set
               forever and every priority <= this vector is blocked. */
            apic_eoi();
        }
    }

    void eoi(void) override
    {
        apic_eoi();
    }

    void mask(int irq, int masked) override
    {
        ioapic_mask((unsigned int)irq, masked ? 1 : 0);
    }

    void route(int irq, uint8_t vector, int masked) override
    {
        ioapic_set_entry((unsigned int)irq, vector, 0, masked);
    }

private:
    IrqSlot slots_[256];
};

alignas(X86IrqController) static uint8_t g_storage[sizeof(X86IrqController)];

} /* namespace */

IIrqController *x86_irq_create(void)
{
    return new (g_storage) X86IrqController();
}

} /* namespace x86_64 */
} /* namespace hal */
