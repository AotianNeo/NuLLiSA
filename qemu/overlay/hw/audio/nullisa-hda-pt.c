/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * nullisa-hda-pt.c — QEMU PCI device exposing true Intel/VMware HD Audio
 * hardware passthrough backed by bm_hda_pt in libEngine_el1.a.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/main-loop.h"
#include "qemu/atomic.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/msi.h"
#include "qom/object.h"

#define TYPE_NULLISA_HDA_PT "nullisa-hda-pt"
OBJECT_DECLARE_SIMPLE_TYPE(NullisaHdaPtState, NULLISA_HDA_PT)

#define HDA_PT_VENDOR_DEFAULT  0x15ADU
#define HDA_PT_DEVICE_DEFAULT  0x1977U
#define HDA_PT_BAR0_SIZE       0x4000ULL /* 16 KiB HDA MMIO */

extern bool     engine_el1_hda_probe(uint32_t *pci_id_out) __attribute__((weak));
extern bool     engine_el1_hda_activate(void (*irq_cb)(void *opaque), void *irq_opaque)
    __attribute__((weak));
extern void     engine_el1_hda_shutdown(void) __attribute__((weak));
extern void     engine_el1_hda_reset_guest(void) __attribute__((weak));
extern bool     engine_el1_hda_active(void) __attribute__((weak));
extern uint32_t engine_el1_hda_pci_id(void) __attribute__((weak));
extern bool     engine_el1_hda_irq_pending(void) __attribute__((weak));
extern uint64_t engine_el1_hda_mmio_read(uint32_t off, int size) __attribute__((weak));
extern void     engine_el1_hda_mmio_write(uint32_t off, int size, uint64_t val)
    __attribute__((weak));
extern void     engine_el1_hda_set_bar0(uint64_t bar0_gpa, bool mem_en, bool msi_en)
    __attribute__((weak));

struct NullisaHdaPtState {
    PCIDevice parent_obj;

    MemoryRegion mmio_mr;
    QEMUBH *irq_bh;

    bool activated;
    bool irq_asserted;
    uint32_t msi_edge;
};

static NullisaHdaPtState *g_hda_dev;

static void hda_update_irq_bql(NullisaHdaPtState *s)
{
    if (!s->activated || !engine_el1_hda_irq_pending ||
        !engine_el1_hda_active || !engine_el1_hda_active()) {
        return;
    }
    PCIDevice *pdev = PCI_DEVICE(s);
    bool pending = engine_el1_hda_irq_pending();
    uint32_t edge = qatomic_xchg(&s->msi_edge, 0);

    if (msi_enabled(pdev)) {
        if (s->irq_asserted) {
            s->irq_asserted = false;
            pci_set_irq(pdev, 0);
        }
        if (edge || pending) {
            msi_notify(pdev, 0);
        }
    } else {
        if (pending != s->irq_asserted) {
            s->irq_asserted = pending;
            pci_set_irq(pdev, pending ? 1 : 0);
        }
    }
}

void nullisa_hda_pt_sync_irq(void);
void nullisa_hda_pt_sync_irq(void)
{
    NullisaHdaPtState *s = g_hda_dev;
    if (!s || !s->activated || !s->irq_asserted) {
        return;
    }
    PCIDevice *pdev = PCI_DEVICE(s);
    if (msi_enabled(pdev) || !engine_el1_hda_irq_pending) {
        return;
    }
    if (!engine_el1_hda_irq_pending()) {
        s->irq_asserted = false;
        pci_set_irq(pdev, 0);
    }
}

static void hda_irq_notify_cb(void *opaque)
{
    NullisaHdaPtState *s = opaque;
    if (!s || !s->irq_bh) {
        return;
    }
    qatomic_set(&s->msi_edge, 1);
    qemu_bh_schedule(s->irq_bh);
}

static void hda_irq_bh_cb(void *opaque)
{
    hda_update_irq_bql((NullisaHdaPtState *)opaque);
}

static uint64_t hda_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    NullisaHdaPtState *s = opaque;
    if (!s->activated || !engine_el1_hda_mmio_read) {
        return 0;
    }
    return engine_el1_hda_mmio_read((uint32_t)addr, (int)size);
}

static void hda_mmio_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    NullisaHdaPtState *s = opaque;
    if (!s->activated || !engine_el1_hda_mmio_write) {
        return;
    }
    engine_el1_hda_mmio_write((uint32_t)addr, (int)size, val);

    PCIDevice *pdev = PCI_DEVICE(s);
    if (!msi_enabled(pdev) && s->irq_asserted && engine_el1_hda_irq_pending) {
        if (!engine_el1_hda_irq_pending()) {
            s->irq_asserted = false;
            pci_set_irq(pdev, 0);
        }
    }
}

static const MemoryRegionOps hda_mmio_ops = {
    .read = hda_mmio_read,
    .write = hda_mmio_write,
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

static void hda_sync_bar0(NullisaHdaPtState *s)
{
    if (!engine_el1_hda_set_bar0) {
        return;
    }
    PCIDevice *pdev = PCI_DEVICE(s);
    uint16_t cmd = pci_get_word(pdev->config + PCI_COMMAND);
    pcibus_t bar0 = pci_get_bar_addr(pdev, 0);
    engine_el1_hda_set_bar0(bar0 != PCI_BAR_UNMAPPED ? (uint64_t)bar0 : 0ULL,
                            s->activated && (cmd & PCI_COMMAND_MEMORY) &&
                            bar0 != PCI_BAR_UNMAPPED,
                            msi_enabled(pdev));
}

static void hda_write_config(PCIDevice *pdev, uint32_t addr, uint32_t val, int len)
{
    NullisaHdaPtState *s = NULLISA_HDA_PT(pdev);
    bool was_msi = msi_enabled(pdev);
    pci_default_write_config(pdev, addr, val, len);
    hda_sync_bar0(s);
    if (was_msi != msi_enabled(pdev)) {
        hda_update_irq_bql(s);
    }
}

static void hda_realize(PCIDevice *pdev, Error **errp)
{
    NullisaHdaPtState *s = NULLISA_HDA_PT(pdev);
    uint32_t pci_id = (HDA_PT_DEVICE_DEFAULT << 16) | HDA_PT_VENDOR_DEFAULT;

    if (engine_el1_hda_probe && engine_el1_hda_probe(&pci_id) && pci_id != 0) {
        uint16_t vid = (uint16_t)(pci_id & 0xFFFFU);
        uint16_t did = (uint16_t)((pci_id >> 16) & 0xFFFFU);
        pci_config_set_vendor_id(pdev->config, vid);
        pci_config_set_device_id(pdev->config, did);
        pci_set_word(pdev->config + PCI_SUBSYSTEM_VENDOR_ID, vid);
        pci_set_word(pdev->config + PCI_SUBSYSTEM_ID, did);
    }

    pci_config_set_prog_interface(pdev->config, 0x00);
    pci_config_set_interrupt_pin(pdev->config, 1); /* INTA# */
    pdev->wmask[0x40] = 0x07; /* TCSEL */

    if (msi_init(pdev, 0x60, 1, true, false, errp) < 0) {
        return;
    }

    memory_region_init_io(&s->mmio_mr, OBJECT(s), &hda_mmio_ops, s,
                          "nullisa-hda-pt-mmio", HDA_PT_BAR0_SIZE);
    pci_register_bar(pdev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->mmio_mr);

    s->irq_bh = qemu_bh_new(hda_irq_bh_cb, s);
    g_hda_dev = s;

    if (engine_el1_hda_activate && engine_el1_hda_activate(hda_irq_notify_cb, s)) {
        s->activated = true;
        hda_sync_bar0(s);
        uint32_t live_id = engine_el1_hda_pci_id ? engine_el1_hda_pci_id() : pci_id;
        if (live_id != 0) {
            uint16_t vid = (uint16_t)(live_id & 0xFFFFU);
            uint16_t did = (uint16_t)((live_id >> 16) & 0xFFFFU);
            pci_config_set_vendor_id(pdev->config, vid);
            pci_config_set_device_id(pdev->config, did);
            pci_set_word(pdev->config + PCI_SUBSYSTEM_VENDOR_ID, vid);
            pci_set_word(pdev->config + PCI_SUBSYSTEM_ID, did);
        }
        fprintf(stderr, "[HDA-PT] QEMU PCI device ACTIVE (id=%04x:%04x)\n",
                pci_get_word(pdev->config + PCI_VENDOR_ID),
                pci_get_word(pdev->config + PCI_DEVICE_ID));
    } else {
        fprintf(stderr, "[HDA-PT] hardware activation failed (device dormant)\n");
    }
}

static void hda_reset_hold(Object *obj, ResetType type)
{
    NullisaHdaPtState *s = NULLISA_HDA_PT(obj);
    (void)type;
    if (s->activated && engine_el1_hda_reset_guest) {
        engine_el1_hda_reset_guest();
    }
    qatomic_set(&s->msi_edge, 0);
    s->irq_asserted = false;
    pci_set_irq(PCI_DEVICE(s), 0);
}

static void hda_exit(PCIDevice *pdev)
{
    NullisaHdaPtState *s = NULLISA_HDA_PT(pdev);
    if (g_hda_dev == s) {
        g_hda_dev = NULL;
    }
    if (s->irq_bh) {
        qemu_bh_delete(s->irq_bh);
        s->irq_bh = NULL;
    }
    if (s->activated && engine_el1_hda_shutdown) {
        engine_el1_hda_shutdown();
        s->activated = false;
    }
    msi_uninit(pdev);
}

static void hda_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    (void)data;

    k->realize = hda_realize;
    k->exit = hda_exit;
    k->config_write = hda_write_config;
    k->vendor_id = HDA_PT_VENDOR_DEFAULT;
    k->device_id = HDA_PT_DEVICE_DEFAULT;
    k->subsystem_vendor_id = HDA_PT_VENDOR_DEFAULT;
    k->subsystem_id = HDA_PT_DEVICE_DEFAULT;
    k->revision = 0x01;
    k->class_id = 0x0403; /* PCI_CLASS_MULTIMEDIA_HD_AUDIO */

    dc->desc = "NuLLiSA HD Audio Hardware Passthrough";
    set_bit(DEVICE_CATEGORY_SOUND, dc->categories);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    rc->phases.hold = hda_reset_hold;
}

static const TypeInfo nullisa_hda_pt_info = {
    .name          = TYPE_NULLISA_HDA_PT,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(NullisaHdaPtState),
    .class_init    = hda_class_init,
    .interfaces    = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void nullisa_hda_pt_register_types(void)
{
    type_register_static(&nullisa_hda_pt_info);
}

type_init(nullisa_hda_pt_register_types)
