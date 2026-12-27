/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * nullisa-vmxnet3-pt.c — QEMU PCI device exposing true VMware VMXNET3
 * (15ad:07b0, rev 0x01, 8-vector MSI-X) hardware passthrough backed by
 * bm_vmxnet3_pt in libEngine_el1.a.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/main-loop.h"
#include "qemu/atomic.h"
#include "qemu/bitops.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/msi.h"
#include "hw/pci/msix.h"
#include "qom/object.h"

#define TYPE_NULLISA_VMXNET3_PT "nullisa-vmxnet3-pt"
OBJECT_DECLARE_SIMPLE_TYPE(NullisaVmxnet3PtState, NULLISA_VMXNET3_PT)

#define VMXNET3_PT_VENDOR_ID    0x15ADU
#define VMXNET3_PT_DEVICE_ID    0x07B0U
#define VMXNET3_PT_BAR0_SIZE    0x1000ULL /* PT registers (4 KiB) */
#define VMXNET3_PT_BAR1_SIZE    0x1000ULL /* VD registers (4 KiB) */
#define VMXNET3_PT_BAR2_SIZE    0x2000ULL /* MSI-X table + PBA (8 KiB) */
#define VMXNET3_PT_MSIX_VECS    8U

extern bool     engine_el1_vmxnet3_probe(void) __attribute__((weak));
extern bool     engine_el1_vmxnet3_activate(void (*irq_vec_cb)(void *opaque, unsigned vec),
                                            void *irq_opaque) __attribute__((weak));
extern void     engine_el1_vmxnet3_shutdown(void) __attribute__((weak));
extern void     engine_el1_vmxnet3_reset_guest(void) __attribute__((weak));
extern bool     engine_el1_vmxnet3_active(void) __attribute__((weak));
extern bool     engine_el1_vmxnet3_irq_pending(void) __attribute__((weak));
extern uint32_t engine_el1_vmxnet3_bar_read(unsigned bar_idx, uint32_t off, int size)
    __attribute__((weak));
extern void     engine_el1_vmxnet3_bar_write(unsigned bar_idx, uint32_t off, int size,
                                             uint32_t val) __attribute__((weak));
extern void     engine_el1_vmxnet3_set_bars(uint64_t bar0_gpa, uint64_t bar1_gpa, bool mem_en)
    __attribute__((weak));

struct NullisaVmxnet3PtState {
    PCIDevice parent_obj;

    MemoryRegion bar0_mr;
    MemoryRegion bar1_mr;
    MemoryRegion msix_mr;
    QEMUBH *irq_bh;

    bool activated;
    bool irq_asserted;
    uint32_t pending_vecs;
};

static void vmxnet3_deliver_irqs_bql(NullisaVmxnet3PtState *s)
{
    if (!s->activated) {
        return;
    }
    PCIDevice *pdev = PCI_DEVICE(s);
    uint32_t mask = qatomic_xchg(&s->pending_vecs, 0);

    if (msix_enabled(pdev)) {
        if (s->irq_asserted) {
            s->irq_asserted = false;
            pci_set_irq(pdev, 0);
        }
        while (mask) {
            unsigned v = ctz32(mask);
            mask &= mask - 1;
            if (v < VMXNET3_PT_MSIX_VECS) {
                msix_notify(pdev, v);
            }
        }
    } else if (msi_enabled(pdev)) {
        if (s->irq_asserted) {
            s->irq_asserted = false;
            pci_set_irq(pdev, 0);
        }
        if (mask) {
            msi_notify(pdev, 0);
        }
    } else {
        bool pending = (mask != 0) ||
                       (engine_el1_vmxnet3_irq_pending && engine_el1_vmxnet3_irq_pending());
        if (pending != s->irq_asserted) {
            s->irq_asserted = pending;
            pci_set_irq(pdev, pending ? 1 : 0);
        }
    }
}

/* May be invoked from shadow_pt IRQ thread (no BQL) OR inside bar_access (with BQL). */
static void vmxnet3_irq_vec_cb(void *opaque, unsigned vec)
{
    NullisaVmxnet3PtState *s = opaque;
    if (!s || !s->irq_bh || vec >= VMXNET3_PT_MSIX_VECS) {
        return;
    }
    qatomic_or(&s->pending_vecs, 1U << vec);
    qemu_bh_schedule(s->irq_bh);
}

static void vmxnet3_irq_bh_cb(void *opaque)
{
    vmxnet3_deliver_irqs_bql((NullisaVmxnet3PtState *)opaque);
}

static uint64_t vmxnet3_bar0_read(void *opaque, hwaddr addr, unsigned size)
{
    NullisaVmxnet3PtState *s = opaque;
    if (!s->activated || !engine_el1_vmxnet3_bar_read) {
        return 0;
    }
    return (uint64_t)engine_el1_vmxnet3_bar_read(0, (uint32_t)addr, (int)size);
}

static void vmxnet3_bar0_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    NullisaVmxnet3PtState *s = opaque;
    if (!s->activated || !engine_el1_vmxnet3_bar_write) {
        return;
    }
    engine_el1_vmxnet3_bar_write(0, (uint32_t)addr, (int)size, (uint32_t)val);
}

static uint64_t vmxnet3_bar1_read(void *opaque, hwaddr addr, unsigned size)
{
    NullisaVmxnet3PtState *s = opaque;
    if (!s->activated || !engine_el1_vmxnet3_bar_read) {
        return 0;
    }
    uint32_t v = engine_el1_vmxnet3_bar_read(1, (uint32_t)addr, (int)size);
    /* BAR1 offset 0x38 (word 14) is ICR: clears INTx pending latch. */
    if (addr == 0x38) {
        PCIDevice *pdev = PCI_DEVICE(s);
        if (!msix_enabled(pdev) && !msi_enabled(pdev) && s->irq_asserted &&
            engine_el1_vmxnet3_irq_pending && !engine_el1_vmxnet3_irq_pending()) {
            s->irq_asserted = false;
            pci_set_irq(pdev, 0);
        }
    }
    return (uint64_t)v;
}

static void vmxnet3_bar1_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    NullisaVmxnet3PtState *s = opaque;
    if (!s->activated || !engine_el1_vmxnet3_bar_write) {
        return;
    }
    engine_el1_vmxnet3_bar_write(1, (uint32_t)addr, (int)size, (uint32_t)val);
}

static const MemoryRegionOps vmxnet3_bar0_ops = {
    .read = vmxnet3_bar0_read,
    .write = vmxnet3_bar0_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static const MemoryRegionOps vmxnet3_bar1_ops = {
    .read = vmxnet3_bar1_read,
    .write = vmxnet3_bar1_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void vmxnet3_sync_bars(NullisaVmxnet3PtState *s)
{
    if (!engine_el1_vmxnet3_set_bars) {
        return;
    }
    PCIDevice *pdev = PCI_DEVICE(s);
    uint16_t cmd = pci_get_word(pdev->config + PCI_COMMAND);
    pcibus_t b0 = pci_get_bar_addr(pdev, 0);
    pcibus_t b1 = pci_get_bar_addr(pdev, 1);
    engine_el1_vmxnet3_set_bars(b0 != PCI_BAR_UNMAPPED ? (uint64_t)b0 : 0ULL,
                                b1 != PCI_BAR_UNMAPPED ? (uint64_t)b1 : 0ULL,
                                s->activated && (cmd & PCI_COMMAND_MEMORY) &&
                                b0 != PCI_BAR_UNMAPPED && b1 != PCI_BAR_UNMAPPED);
}

static void vmxnet3_write_config(PCIDevice *pdev, uint32_t addr, uint32_t val, int len)
{
    NullisaVmxnet3PtState *s = NULLISA_VMXNET3_PT(pdev);
    bool was_msix = msix_enabled(pdev);
    bool was_msi = msi_enabled(pdev);
    pci_default_write_config(pdev, addr, val, len);
    vmxnet3_sync_bars(s);
    if (was_msix != msix_enabled(pdev) || was_msi != msi_enabled(pdev)) {
        vmxnet3_deliver_irqs_bql(s);
    }
}

static void vmxnet3_realize(PCIDevice *pdev, Error **errp)
{
    NullisaVmxnet3PtState *s = NULLISA_VMXNET3_PT(pdev);

    pci_config_set_interrupt_pin(pdev->config, 1); /* INTA# */

    memory_region_init_io(&s->bar0_mr, OBJECT(s), &vmxnet3_bar0_ops, s,
                          "nullisa-vmxnet3-pt-bar0", VMXNET3_PT_BAR0_SIZE);
    memory_region_init_io(&s->bar1_mr, OBJECT(s), &vmxnet3_bar1_ops, s,
                          "nullisa-vmxnet3-pt-bar1", VMXNET3_PT_BAR1_SIZE);
    memory_region_init(&s->msix_mr, OBJECT(s),
                       "nullisa-vmxnet3-pt-msix", VMXNET3_PT_BAR2_SIZE);

    pci_register_bar(pdev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->bar0_mr);
    pci_register_bar(pdev, 1, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->bar1_mr);
    pci_register_bar(pdev, 2, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->msix_mr);

    if (msi_init(pdev, 0x50, 1, true, false, errp) < 0) {
        return;
    }
    if (msix_init(pdev, VMXNET3_PT_MSIX_VECS,
                  &s->msix_mr, 2, 0x0000,
                  &s->msix_mr, 2, 0x1000,
                  0x80, errp) < 0) {
        msi_uninit(pdev);
        return;
    }
    for (unsigned i = 0; i < VMXNET3_PT_MSIX_VECS; i++) {
        msix_vector_use(pdev, i);
    }

    s->irq_bh = qemu_bh_new(vmxnet3_irq_bh_cb, s);

    if (engine_el1_vmxnet3_activate &&
        engine_el1_vmxnet3_activate(vmxnet3_irq_vec_cb, s)) {
        s->activated = true;
        vmxnet3_sync_bars(s);
        fprintf(stderr, "[VMXNET3-PT] QEMU PCI device ACTIVE (15ad:07b0, 8 MSI-X vectors)\n");
    } else {
        fprintf(stderr, "[VMXNET3-PT] hardware activation failed (device dormant)\n");
    }
}

static void vmxnet3_reset_hold(Object *obj, ResetType type)
{
    NullisaVmxnet3PtState *s = NULLISA_VMXNET3_PT(obj);
    (void)type;
    if (s->activated && engine_el1_vmxnet3_reset_guest) {
        engine_el1_vmxnet3_reset_guest();
    }
    qatomic_set(&s->pending_vecs, 0);
    s->irq_asserted = false;
    pci_set_irq(PCI_DEVICE(s), 0);
}

static void vmxnet3_exit(PCIDevice *pdev)
{
    NullisaVmxnet3PtState *s = NULLISA_VMXNET3_PT(pdev);
    if (s->irq_bh) {
        qemu_bh_delete(s->irq_bh);
        s->irq_bh = NULL;
    }
    if (s->activated && engine_el1_vmxnet3_shutdown) {
        engine_el1_vmxnet3_shutdown();
        s->activated = false;
    }
    for (unsigned i = 0; i < VMXNET3_PT_MSIX_VECS; i++) {
        msix_vector_unuse(pdev, i);
    }
    msix_uninit(pdev, &s->msix_mr, &s->msix_mr);
    msi_uninit(pdev);
}

static void vmxnet3_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    (void)data;

    k->realize = vmxnet3_realize;
    k->exit = vmxnet3_exit;
    k->config_write = vmxnet3_write_config;
    k->vendor_id = VMXNET3_PT_VENDOR_ID;
    k->device_id = VMXNET3_PT_DEVICE_ID;
    k->subsystem_vendor_id = VMXNET3_PT_VENDOR_ID;
    k->subsystem_id = VMXNET3_PT_DEVICE_ID;
    k->revision = 0x01;
    k->class_id = PCI_CLASS_NETWORK_ETHERNET;

    dc->desc = "NuLLiSA VMware VMXNET3 Hardware Passthrough";
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    rc->phases.hold = vmxnet3_reset_hold;
}

static const TypeInfo nullisa_vmxnet3_pt_info = {
    .name          = TYPE_NULLISA_VMXNET3_PT,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(NullisaVmxnet3PtState),
    .class_init    = vmxnet3_class_init,
    .interfaces    = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void nullisa_vmxnet3_pt_register_types(void)
{
    type_register_static(&nullisa_vmxnet3_pt_info);
}

type_init(nullisa_vmxnet3_pt_register_types)
