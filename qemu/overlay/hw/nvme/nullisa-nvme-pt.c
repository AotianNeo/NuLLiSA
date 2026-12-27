/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * nullisa-nvme-pt.c — QEMU PCI device exposing true NVMe (class 01:08:02)
 * hardware passthrough backed by bm_nvme_pt in libEngine_el1.a.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/main-loop.h"
#include "qemu/atomic.h"
#include "qemu/bitops.h"
#include "qemu/host-utils.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/msi.h"
#include "hw/pci/msix.h"
#include "qom/object.h"

#define TYPE_NULLISA_NVME_PT "nullisa-nvme-pt"
OBJECT_DECLARE_SIMPLE_TYPE(NullisaNvmePtState, NULLISA_NVME_PT)

#define NVME_PT_DEFAULT_VENDOR  0x15ADU
#define NVME_PT_DEFAULT_DEVICE  0x07F0U
#define NVME_PT_MIN_BAR0_SIZE   0x4000ULL
#define NVME_PT_MAX_BAR0_SIZE   0x10000ULL
#define NVME_PT_MSIX_BAR_SIZE   0x2000ULL
#define NVME_PT_MSIX_VECS       16U

extern bool     engine_el1_nvme_probe(uint32_t *pci_id_out, uint32_t *bar0_len_out)
    __attribute__((weak));
extern bool     engine_el1_nvme_activate(void (*irq_vec_cb)(void *opaque, unsigned vec),
                                         void *irq_opaque) __attribute__((weak));
extern void     engine_el1_nvme_shutdown(void) __attribute__((weak));
extern void     engine_el1_nvme_reset_guest(void) __attribute__((weak));
extern bool     engine_el1_nvme_active(void) __attribute__((weak));
extern bool     engine_el1_nvme_irq_pending(void) __attribute__((weak));
extern uint32_t engine_el1_nvme_bar0_size(void) __attribute__((weak));
extern uint64_t engine_el1_nvme_bar_read(unsigned bar_idx, uint32_t off, int size)
    __attribute__((weak));
extern void     engine_el1_nvme_bar_write(unsigned bar_idx, uint32_t off, int size,
                                          uint64_t val) __attribute__((weak));

struct NullisaNvmePtState {
    PCIDevice parent_obj;

    MemoryRegion bar0_mr;
    MemoryRegion msix_mr;
    QEMUBH *irq_bh;

    bool activated;
    bool irq_asserted;
    uint32_t pending_vecs;
};

static void nvme_deliver_irqs_bql(NullisaNvmePtState *s)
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
            if (v < NVME_PT_MSIX_VECS) {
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
                       (engine_el1_nvme_irq_pending && engine_el1_nvme_irq_pending());
        if (pending != s->irq_asserted) {
            s->irq_asserted = pending;
            pci_set_irq(pdev, pending ? 1 : 0);
        }
    }
}

static void nvme_irq_vec_cb(void *opaque, unsigned vec)
{
    NullisaNvmePtState *s = opaque;
    if (!s || !s->irq_bh || vec >= NVME_PT_MSIX_VECS) {
        return;
    }
    qatomic_or(&s->pending_vecs, 1U << vec);
    qemu_bh_schedule(s->irq_bh);
}

static void nvme_irq_bh_cb(void *opaque)
{
    nvme_deliver_irqs_bql((NullisaNvmePtState *)opaque);
}

static uint64_t nvme_bar0_read(void *opaque, hwaddr addr, unsigned size)
{
    NullisaNvmePtState *s = opaque;
    if (!s->activated || !engine_el1_nvme_bar_read) {
        return 0;
    }
    return engine_el1_nvme_bar_read(0, (uint32_t)addr, (int)size);
}

static void nvme_bar0_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    NullisaNvmePtState *s = opaque;
    if (!s->activated || !engine_el1_nvme_bar_write) {
        return;
    }
    engine_el1_nvme_bar_write(0, (uint32_t)addr, (int)size, val);

    PCIDevice *pdev = PCI_DEVICE(s);
    if (!msix_enabled(pdev) && !msi_enabled(pdev) && s->irq_asserted &&
        engine_el1_nvme_irq_pending && !engine_el1_nvme_irq_pending()) {
        s->irq_asserted = false;
        pci_set_irq(pdev, 0);
    }
}

static const MemoryRegionOps nvme_bar0_ops = {
    .read = nvme_bar0_read,
    .write = nvme_bar0_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 8,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 8,
    },
};

static void nvme_write_config(PCIDevice *pdev, uint32_t addr, uint32_t val, int len)
{
    NullisaNvmePtState *s = NULLISA_NVME_PT(pdev);
    bool was_msix = msix_enabled(pdev);
    bool was_msi = msi_enabled(pdev);
    pci_default_write_config(pdev, addr, val, len);
    if (was_msix != msix_enabled(pdev) || was_msi != msi_enabled(pdev)) {
        nvme_deliver_irqs_bql(s);
    }
}

static void nvme_realize(PCIDevice *pdev, Error **errp)
{
    NullisaNvmePtState *s = NULLISA_NVME_PT(pdev);
    uint32_t pci_id = 0;
    uint32_t bar0_len = 0;

    if (engine_el1_nvme_probe && engine_el1_nvme_probe(&pci_id, &bar0_len)) {
        uint16_t vid = (uint16_t)(pci_id & 0xFFFFU);
        uint16_t did = (uint16_t)(pci_id >> 16);
        if (vid && vid != 0xFFFFU && did && did != 0xFFFFU) {
            pci_config_set_vendor_id(pdev->config, vid);
            pci_config_set_device_id(pdev->config, did);
            pci_set_word(pdev->config + PCI_SUBSYSTEM_VENDOR_ID, vid);
            pci_set_word(pdev->config + PCI_SUBSYSTEM_ID, did);
        }
    }

    uint64_t bar0_sz = bar0_len ? pow2ceil(bar0_len) : NVME_PT_MAX_BAR0_SIZE;
    if (bar0_sz < NVME_PT_MIN_BAR0_SIZE) {
        bar0_sz = NVME_PT_MIN_BAR0_SIZE;
    }
    if (bar0_sz > NVME_PT_MAX_BAR0_SIZE) {
        bar0_sz = NVME_PT_MAX_BAR0_SIZE;
    }

    pci_config_set_prog_interface(pdev->config, 0x02); /* NVM Express */
    pci_config_set_interrupt_pin(pdev->config, 1);     /* INTA# */

    memory_region_init_io(&s->bar0_mr, OBJECT(s), &nvme_bar0_ops, s,
                          "nullisa-nvme-pt-bar0", bar0_sz);
    memory_region_init(&s->msix_mr, OBJECT(s),
                       "nullisa-nvme-pt-msix", NVME_PT_MSIX_BAR_SIZE);

    pci_register_bar(pdev, 0,
                     PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64,
                     &s->bar0_mr);
    pci_register_bar(pdev, 4, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->msix_mr);

    if (msi_init(pdev, 0x50, 1, true, false, errp) < 0) {
        return;
    }
    if (msix_init(pdev, NVME_PT_MSIX_VECS,
                  &s->msix_mr, 4, 0x0000,
                  &s->msix_mr, 4, 0x1000,
                  0x80, errp) < 0) {
        msi_uninit(pdev);
        return;
    }
    for (unsigned i = 0; i < NVME_PT_MSIX_VECS; i++) {
        msix_vector_use(pdev, i);
    }

    s->irq_bh = qemu_bh_new(nvme_irq_bh_cb, s);

    if (engine_el1_nvme_activate &&
        engine_el1_nvme_activate(nvme_irq_vec_cb, s)) {
        s->activated = true;
        fprintf(stderr, "[NVMe-PT] QEMU PCI device ACTIVE (%04x:%04x, bar0=%" PRIu64 " KiB, %u MSI-X)\n",
                pci_get_word(pdev->config + PCI_VENDOR_ID),
                pci_get_word(pdev->config + PCI_DEVICE_ID),
                bar0_sz >> 10, NVME_PT_MSIX_VECS);
    } else {
        fprintf(stderr, "[NVMe-PT] hardware activation failed (device dormant)\n");
    }
}

static void nvme_reset_hold(Object *obj, ResetType type)
{
    NullisaNvmePtState *s = NULLISA_NVME_PT(obj);
    (void)type;
    if (s->activated && engine_el1_nvme_reset_guest) {
        engine_el1_nvme_reset_guest();
    }
    qatomic_set(&s->pending_vecs, 0);
    s->irq_asserted = false;
    pci_set_irq(PCI_DEVICE(s), 0);
}

static void nvme_exit(PCIDevice *pdev)
{
    NullisaNvmePtState *s = NULLISA_NVME_PT(pdev);
    if (s->irq_bh) {
        qemu_bh_delete(s->irq_bh);
        s->irq_bh = NULL;
    }
    if (s->activated && engine_el1_nvme_shutdown) {
        engine_el1_nvme_shutdown();
        s->activated = false;
    }
    for (unsigned i = 0; i < NVME_PT_MSIX_VECS; i++) {
        msix_vector_unuse(pdev, i);
    }
    msix_uninit(pdev, &s->msix_mr, &s->msix_mr);
    msi_uninit(pdev);
}

static void nvme_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    (void)data;

    k->realize = nvme_realize;
    k->exit = nvme_exit;
    k->config_write = nvme_write_config;
    k->vendor_id = NVME_PT_DEFAULT_VENDOR;
    k->device_id = NVME_PT_DEFAULT_DEVICE;
    k->subsystem_vendor_id = NVME_PT_DEFAULT_VENDOR;
    k->subsystem_id = NVME_PT_DEFAULT_DEVICE;
    k->revision = 0x00;
    k->class_id = 0x0108; /* PCI_CLASS_STORAGE_EXPRESS */

    dc->desc = "NuLLiSA NVMe Hardware Passthrough";
    set_bit(DEVICE_CATEGORY_STORAGE, dc->categories);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    rc->phases.hold = nvme_reset_hold;
}

static const TypeInfo nullisa_nvme_pt_info = {
    .name          = TYPE_NULLISA_NVME_PT,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(NullisaNvmePtState),
    .class_init    = nvme_class_init,
    .interfaces    = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void nullisa_nvme_pt_register_types(void)
{
    type_register_static(&nullisa_nvme_pt_info);
}

type_init(nullisa_nvme_pt_register_types)
