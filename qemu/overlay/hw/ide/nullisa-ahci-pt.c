/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * nullisa-ahci-pt.c — QEMU PCI device exposing true VMware SATA AHCI
 * (00:11.0, 15ad:07e0) hardware passthrough backed by bm_ahci_pt in
 * libEngine_el1.a. Strictly masks out host ESP Port 0 while exposing
 * all online guest SATA ports (Port 1..31) with zero-copy shadow PRDTs.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/main-loop.h"
#include "qemu/timer.h"
#include "qemu/atomic.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/msi.h"
#include "hw/core/qdev-properties.h"
#include "qom/object.h"

#define TYPE_NULLISA_AHCI_PT "nullisa-ahci-pt"
OBJECT_DECLARE_SIMPLE_TYPE(NullisaAhciPtState, NULLISA_AHCI_PT)

#define AHCI_PT_VENDOR_ID   0x15ADU
#define AHCI_PT_DEVICE_ID   0x07E0U
#define AHCI_PT_BAR5_SIZE   0x2000ULL /* 8 KiB AHCI ABAR (32 ports) */
#define AHCI_PT_POLL_MS     4

extern bool     engine_el1_ahci_probe(void) __attribute__((weak));
extern bool     engine_el1_ahci_activate(uint32_t expose_port_mask,
                                         void (*irq_cb)(void *opaque),
                                         void *irq_opaque) __attribute__((weak));
extern void     engine_el1_ahci_shutdown(void) __attribute__((weak));
extern void     engine_el1_ahci_reset_guest(void) __attribute__((weak));
extern bool     engine_el1_ahci_active(void) __attribute__((weak));
extern uint32_t engine_el1_ahci_port_mask(void) __attribute__((weak));
extern uint32_t engine_el1_ahci_port_sig(unsigned port) __attribute__((weak));
extern void     engine_el1_ahci_set_pci_state(uint16_t cmd_reg, bool msi_enabled)
    __attribute__((weak));
extern void     engine_el1_ahci_set_bar5(uint64_t bar5_gpa, bool mem_en)
    __attribute__((weak));
extern bool     engine_el1_ahci_irq_pending(void) __attribute__((weak));
extern bool     engine_el1_ahci_needs_poll(void) __attribute__((weak));
extern void     engine_el1_ahci_poll(void) __attribute__((weak));
extern uint64_t engine_el1_ahci_reg_read(uint32_t off, int size) __attribute__((weak));
extern void     engine_el1_ahci_reg_write(uint32_t off, int size, uint64_t val)
    __attribute__((weak));

struct NullisaAhciPtState {
    PCIDevice parent_obj;

    MemoryRegion abar_mr;
    QEMUBH *irq_bh;
    QEMUTimer *poll_timer;

    uint32_t port_mask;
    bool activated;
    bool irq_asserted;
    uint32_t msi_edge;
};

static NullisaAhciPtState *g_ahci_dev;

/* Exported for nullisa-fwswitch.c so Boot Picker and SeaBIOS know our slot & ports. */
bool nullisa_ahci_pt_fwswitch_info(uint8_t *pci_slot_out, uint32_t *port_mask_out);
bool nullisa_ahci_pt_fwswitch_info(uint8_t *pci_slot_out, uint32_t *port_mask_out)
{
    NullisaAhciPtState *s = g_ahci_dev;
    if (!s || !s->activated || !engine_el1_ahci_active || !engine_el1_ahci_active()) {
        return false;
    }
    PCIDevice *pdev = PCI_DEVICE(s);
    if (pci_slot_out) {
        *pci_slot_out = (uint8_t)PCI_SLOT(pdev->devfn);
    }
    if (port_mask_out) {
        *port_mask_out = engine_el1_ahci_port_mask ? engine_el1_ahci_port_mask() : 0U;
    }
    return true;
}

static void ahci_sync_pci_state(NullisaAhciPtState *s)
{
    PCIDevice *pdev = PCI_DEVICE(s);
    uint16_t cmd = pci_get_word(pdev->config + PCI_COMMAND);
    pcibus_t bar5 = pci_get_bar_addr(pdev, 5);
    static uint16_t last_cmd = 0xFFFFU;
    static pcibus_t last_bar5 = PCI_BAR_UNMAPPED;
    if ((cmd & 6U) && bar5 != PCI_BAR_UNMAPPED && (cmd != last_cmd || bar5 != last_bar5)) {
        last_cmd = cmd;
        last_bar5 = bar5;
        fprintf(stderr, "[AHCI-PT] guest PCI cmd=0x%04x bar5=0x%" PRIx64 " msi=%d\n",
                cmd, (uint64_t)bar5, msi_enabled(pdev) ? 1 : 0);
    }
    if (engine_el1_ahci_set_pci_state) {
        engine_el1_ahci_set_pci_state(cmd, msi_enabled(pdev));
    }
    if (engine_el1_ahci_set_bar5) {
        engine_el1_ahci_set_bar5(bar5 != PCI_BAR_UNMAPPED ? (uint64_t)bar5 : 0ULL,
                                 s->activated && (cmd & PCI_COMMAND_MEMORY) &&
                                 bar5 != PCI_BAR_UNMAPPED);
    }
}

static void ahci_update_irq_bql(NullisaAhciPtState *s)
{
    if (!s->activated || !engine_el1_ahci_irq_pending ||
        !engine_el1_ahci_active || !engine_el1_ahci_active()) {
        return;
    }
    PCIDevice *pdev = PCI_DEVICE(s);
    bool pending = engine_el1_ahci_irq_pending();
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

void nullisa_ahci_pt_sync_irq(void);
void nullisa_ahci_pt_sync_irq(void)
{
    NullisaAhciPtState *s = g_ahci_dev;
    if (!s || !s->activated || !s->irq_asserted) {
        return;
    }
    PCIDevice *pdev = PCI_DEVICE(s);
    if (msi_enabled(pdev) || !engine_el1_ahci_irq_pending) {
        return;
    }
    if (!engine_el1_ahci_irq_pending()) {
        s->irq_asserted = false;
        pci_set_irq(pdev, 0);
    }
}

static void ahci_irq_notify_cb(void *opaque)
{
    NullisaAhciPtState *s = opaque;
    if (!s || !s->irq_bh) {
        return;
    }
    qatomic_set(&s->msi_edge, 1);
    qemu_bh_schedule(s->irq_bh);
}

static void ahci_irq_bh_cb(void *opaque)
{
    ahci_update_irq_bql((NullisaAhciPtState *)opaque);
}

static void ahci_poll_timer_cb(void *opaque)
{
    NullisaAhciPtState *s = opaque;
    if (s->activated && engine_el1_ahci_active && engine_el1_ahci_active()) {
        if (engine_el1_ahci_needs_poll && engine_el1_ahci_needs_poll() &&
            engine_el1_ahci_poll) {
            engine_el1_ahci_poll();
            ahci_update_irq_bql(s);
            if (s->poll_timer) {
                timer_mod(s->poll_timer,
                          qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + AHCI_PT_POLL_MS);
            }
            return;
        }
    }
    /* Slow fallback check in case host IRQ wait fails later. */
    if (s->poll_timer) {
        timer_mod(s->poll_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 250);
    }
}

static uint64_t ahci_abar_read(void *opaque, hwaddr addr, unsigned size)
{
    NullisaAhciPtState *s = opaque;
    if (!s->activated || !engine_el1_ahci_reg_read) {
        return 0;
    }
    return engine_el1_ahci_reg_read((uint32_t)addr, (int)size);
}

static void ahci_abar_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    NullisaAhciPtState *s = opaque;
    if (!s->activated || !engine_el1_ahci_reg_write) {
        return;
    }
    engine_el1_ahci_reg_write((uint32_t)addr, (int)size, val);

    PCIDevice *pdev = PCI_DEVICE(s);
    if (!msi_enabled(pdev) && s->irq_asserted && engine_el1_ahci_irq_pending) {
        if (!engine_el1_ahci_irq_pending()) {
            s->irq_asserted = false;
            pci_set_irq(pdev, 0);
        }
    }
}

static const MemoryRegionOps ahci_abar_ops = {
    .read = ahci_abar_read,
    .write = ahci_abar_write,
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

static void ahci_write_config(PCIDevice *pdev, uint32_t addr, uint32_t val, int len)
{
    NullisaAhciPtState *s = NULLISA_AHCI_PT(pdev);
    bool was_msi = msi_enabled(pdev);
    pci_default_write_config(pdev, addr, val, len);
    ahci_sync_pci_state(s);
    if (was_msi != msi_enabled(pdev)) {
        ahci_update_irq_bql(s);
    }
}

static void ahci_realize(PCIDevice *pdev, Error **errp)
{
    NullisaAhciPtState *s = NULLISA_AHCI_PT(pdev);

    pci_config_set_prog_interface(pdev->config, 0x01); /* AHCI 1.0 */
    pci_config_set_interrupt_pin(pdev->config, 1);     /* INTA# */

    if (msi_init(pdev, 0x80, 1, true, false, errp) < 0) {
        return;
    }

    memory_region_init_io(&s->abar_mr, OBJECT(s), &ahci_abar_ops, s,
                          "nullisa-ahci-pt-abar", AHCI_PT_BAR5_SIZE);
    pci_register_bar(pdev, 5, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->abar_mr);

    s->irq_bh = qemu_bh_new(ahci_irq_bh_cb, s);
    s->poll_timer = timer_new_ms(QEMU_CLOCK_REALTIME, ahci_poll_timer_cb, s);
    g_ahci_dev = s;

    ahci_sync_pci_state(s);
    if (engine_el1_ahci_activate &&
        engine_el1_ahci_activate(s->port_mask, ahci_irq_notify_cb, s)) {
        s->activated = true;
        ahci_sync_pci_state(s);
        uint32_t mask = engine_el1_ahci_port_mask ? engine_el1_ahci_port_mask() : 0U;
        fprintf(stderr, "[AHCI-PT] QEMU PCI device ACTIVE (15ad:07e0 slot=0x%x PI=0x%x)\n",
                (unsigned)PCI_SLOT(pdev->devfn), mask);
        timer_mod(s->poll_timer, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 250);
    } else {
        fprintf(stderr, "[AHCI-PT] hardware activation failed (device dormant)\n");
    }
}

static void ahci_reset_hold(Object *obj, ResetType type)
{
    NullisaAhciPtState *s = NULLISA_AHCI_PT(obj);
    (void)type;
    if (s->activated && engine_el1_ahci_reset_guest) {
        engine_el1_ahci_reset_guest();
    }
    ahci_sync_pci_state(s);
    qatomic_set(&s->msi_edge, 0);
    s->irq_asserted = false;
    pci_set_irq(PCI_DEVICE(s), 0);
}

static void ahci_exit(PCIDevice *pdev)
{
    NullisaAhciPtState *s = NULLISA_AHCI_PT(pdev);
    if (g_ahci_dev == s) {
        g_ahci_dev = NULL;
    }
    if (s->poll_timer) {
        timer_free(s->poll_timer);
        s->poll_timer = NULL;
    }
    if (s->irq_bh) {
        qemu_bh_delete(s->irq_bh);
        s->irq_bh = NULL;
    }
    if (s->activated && engine_el1_ahci_shutdown) {
        engine_el1_ahci_shutdown();
        s->activated = false;
    }
    msi_uninit(pdev);
}

static const Property ahci_props[] = {
    DEFINE_PROP_UINT32("port-mask", NullisaAhciPtState, port_mask, 0),
};

static void ahci_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    (void)data;

    k->realize = ahci_realize;
    k->exit = ahci_exit;
    k->config_write = ahci_write_config;
    k->vendor_id = AHCI_PT_VENDOR_ID;
    k->device_id = AHCI_PT_DEVICE_ID;
    k->subsystem_vendor_id = AHCI_PT_VENDOR_ID;
    k->subsystem_id = AHCI_PT_DEVICE_ID;
    k->revision = 0x00;
    k->class_id = PCI_CLASS_STORAGE_SATA;

    dc->desc = "NuLLiSA VMware SATA AHCI Hardware Passthrough";
    device_class_set_props(dc, ahci_props);
    set_bit(DEVICE_CATEGORY_STORAGE, dc->categories);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    rc->phases.hold = ahci_reset_hold;
}

static const TypeInfo nullisa_ahci_pt_info = {
    .name          = TYPE_NULLISA_AHCI_PT,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(NullisaAhciPtState),
    .class_init    = ahci_class_init,
    .interfaces    = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void nullisa_ahci_pt_register_types(void)
{
    type_register_static(&nullisa_ahci_pt_info);
}

type_init(nullisa_ahci_pt_register_types)
