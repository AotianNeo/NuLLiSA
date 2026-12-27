/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * nullisa-e1000-pt.c — QEMU PCI device exposing true Intel E1000/E1000E
 * (8086:10d3/100f/100e) hardware passthrough backed by bm_e1000_pt in
 * libEngine_el1.a.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/main-loop.h"
#include "qemu/timer.h"
#include "hw/pci/pci_device.h"
#include "qom/object.h"

#define TYPE_NULLISA_E1000_PT "nullisa-e1000-pt"
OBJECT_DECLARE_SIMPLE_TYPE(NullisaE1000PtState, NULLISA_E1000_PT)

#define E1000_PT_VENDOR_ID      0x8086U
#define E1000_PT_DEFAULT_DEVICE 0x10D3U
#define E1000_PT_BAR0_SIZE      0x20000ULL /* 128 KiB MMIO */
#define E1000_PT_BAR1_SIZE      0x20ULL    /* 32B I/O */
#define E1000_PT_POLL_MS        4

extern bool     engine_el1_e1000_probe(uint32_t *pci_id_out) __attribute__((weak));
extern bool     engine_el1_e1000_activate(void (*irq_cb)(void *opaque),
                                          void *irq_opaque) __attribute__((weak));
extern void     engine_el1_e1000_shutdown(void) __attribute__((weak));
extern void     engine_el1_e1000_reset_guest(void) __attribute__((weak));
extern bool     engine_el1_e1000_active(void) __attribute__((weak));
extern void     engine_el1_e1000_set_pci_state(uint16_t cmd_reg) __attribute__((weak));
extern bool     engine_el1_e1000_irq_pending(void) __attribute__((weak));
extern void     engine_el1_e1000_poll(void) __attribute__((weak));
extern uint64_t engine_el1_e1000_mmio_read(uint32_t off, int size) __attribute__((weak));
extern void     engine_el1_e1000_mmio_write(uint32_t off, int size, uint64_t val)
    __attribute__((weak));
extern uint32_t engine_el1_e1000_io_read(uint32_t off, int size) __attribute__((weak));
extern void     engine_el1_e1000_io_write(uint32_t off, int size, uint32_t val)
    __attribute__((weak));

struct NullisaE1000PtState {
    PCIDevice parent_obj;

    MemoryRegion mmio_mr;
    MemoryRegion io_mr;
    QEMUBH *irq_bh;
    QEMUTimer *poll_timer;

    bool activated;
    bool irq_asserted;
};

static NullisaE1000PtState *g_e1000_dev;

static void e1000_update_irq_bql(NullisaE1000PtState *s)
{
    if (!s->activated || !engine_el1_e1000_irq_pending ||
        !engine_el1_e1000_active || !engine_el1_e1000_active()) {
        return;
    }
    bool pending = engine_el1_e1000_irq_pending();
    if (pending != s->irq_asserted) {
        s->irq_asserted = pending;
        pci_set_irq(PCI_DEVICE(s), pending ? 1 : 0);
    }
}

void nullisa_e1000_pt_sync_irq(void);
void nullisa_e1000_pt_sync_irq(void)
{
    NullisaE1000PtState *s = g_e1000_dev;
    if (!s || !s->activated || !s->irq_asserted || !engine_el1_e1000_irq_pending) {
        return;
    }
    if (!engine_el1_e1000_irq_pending()) {
        s->irq_asserted = false;
        pci_set_irq(PCI_DEVICE(s), 0);
    }
}

static void e1000_irq_notify_cb(void *opaque)
{
    NullisaE1000PtState *s = opaque;
    if (s && s->irq_bh) {
        qemu_bh_schedule(s->irq_bh);
    }
}

static void e1000_irq_bh_cb(void *opaque)
{
    e1000_update_irq_bql((NullisaE1000PtState *)opaque);
}

static void e1000_poll_timer_cb(void *opaque)
{
    NullisaE1000PtState *s = opaque;
    if (s->activated && engine_el1_e1000_active && engine_el1_e1000_active()) {
        if (engine_el1_e1000_poll) {
            engine_el1_e1000_poll();
        }
        e1000_update_irq_bql(s);
    }
    if (s->poll_timer) {
        timer_mod(s->poll_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + E1000_PT_POLL_MS);
    }
}

static uint64_t e1000_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    NullisaE1000PtState *s = opaque;
    if (!s->activated || !engine_el1_e1000_mmio_read) {
        return 0;
    }
    uint64_t v = engine_el1_e1000_mmio_read((uint32_t)addr, (int)size);
    if ((addr == 0xC0 || addr == 0xC8) && s->irq_asserted) {
        e1000_update_irq_bql(s);
    }
    return v;
}

static void e1000_mmio_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    NullisaE1000PtState *s = opaque;
    if (!s->activated || !engine_el1_e1000_mmio_write) {
        return;
    }
    engine_el1_e1000_mmio_write((uint32_t)addr, (int)size, val);
    e1000_update_irq_bql(s);
}

static uint64_t e1000_io_read(void *opaque, hwaddr addr, unsigned size)
{
    NullisaE1000PtState *s = opaque;
    if (!s->activated || !engine_el1_e1000_io_read) {
        return 0;
    }
    return (uint64_t)engine_el1_e1000_io_read((uint32_t)addr, (int)size);
}

static void e1000_io_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    NullisaE1000PtState *s = opaque;
    if (!s->activated || !engine_el1_e1000_io_write) {
        return;
    }
    engine_el1_e1000_io_write((uint32_t)addr, (int)size, (uint32_t)val);
    e1000_update_irq_bql(s);
}

static const MemoryRegionOps e1000_mmio_ops = {
    .read = e1000_mmio_read,
    .write = e1000_mmio_write,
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

static const MemoryRegionOps e1000_io_ops = {
    .read = e1000_io_read,
    .write = e1000_io_write,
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

static void e1000_write_config(PCIDevice *pdev, uint32_t addr, uint32_t val, int len)
{
    pci_default_write_config(pdev, addr, val, len);
    if (engine_el1_e1000_set_pci_state) {
        engine_el1_e1000_set_pci_state(pci_get_word(pdev->config + PCI_COMMAND));
    }
}

static void e1000_realize(PCIDevice *pdev, Error **errp)
{
    NullisaE1000PtState *s = NULLISA_E1000_PT(pdev);
    uint32_t pci_id = 0;
    (void)errp;

    if (engine_el1_e1000_probe && engine_el1_e1000_probe(&pci_id)) {
        uint16_t vid = (uint16_t)(pci_id & 0xFFFFU);
        uint16_t did = (uint16_t)(pci_id >> 16);
        if (vid && vid != 0xFFFFU && did && did != 0xFFFFU) {
            pci_config_set_vendor_id(pdev->config, vid);
            pci_config_set_device_id(pdev->config, did);
            pci_set_word(pdev->config + PCI_SUBSYSTEM_VENDOR_ID, vid);
            pci_set_word(pdev->config + PCI_SUBSYSTEM_ID, did);
        }
    }

    pci_config_set_interrupt_pin(pdev->config, 1); /* INTA# */

    memory_region_init_io(&s->mmio_mr, OBJECT(s), &e1000_mmio_ops, s,
                          "nullisa-e1000-pt-mmio", E1000_PT_BAR0_SIZE);
    memory_region_init_io(&s->io_mr, OBJECT(s), &e1000_io_ops, s,
                          "nullisa-e1000-pt-io", E1000_PT_BAR1_SIZE);

    pci_register_bar(pdev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->mmio_mr);
    pci_register_bar(pdev, 1, PCI_BASE_ADDRESS_SPACE_IO, &s->io_mr);

    s->irq_bh = qemu_bh_new(e1000_irq_bh_cb, s);
    s->poll_timer = timer_new_ms(QEMU_CLOCK_REALTIME, e1000_poll_timer_cb, s);
    g_e1000_dev = s;

    if (engine_el1_e1000_activate &&
        engine_el1_e1000_activate(e1000_irq_notify_cb, s)) {
        s->activated = true;
        if (engine_el1_e1000_set_pci_state) {
            engine_el1_e1000_set_pci_state(pci_get_word(pdev->config + PCI_COMMAND));
        }
        fprintf(stderr, "[E1000-PT] QEMU PCI device ACTIVE (%04x:%04x)\n",
                pci_get_word(pdev->config + PCI_VENDOR_ID),
                pci_get_word(pdev->config + PCI_DEVICE_ID));
        timer_mod(s->poll_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + E1000_PT_POLL_MS);
    } else {
        fprintf(stderr, "[E1000-PT] hardware activation failed (device dormant)\n");
    }
}

static void e1000_reset_hold(Object *obj, ResetType type)
{
    NullisaE1000PtState *s = NULLISA_E1000_PT(obj);
    (void)type;
    if (s->activated && engine_el1_e1000_reset_guest) {
        engine_el1_e1000_reset_guest();
    }
    s->irq_asserted = false;
    pci_set_irq(PCI_DEVICE(s), 0);
}

static void e1000_exit(PCIDevice *pdev)
{
    NullisaE1000PtState *s = NULLISA_E1000_PT(pdev);
    if (g_e1000_dev == s) {
        g_e1000_dev = NULL;
    }
    if (s->poll_timer) {
        timer_free(s->poll_timer);
        s->poll_timer = NULL;
    }
    if (s->irq_bh) {
        qemu_bh_delete(s->irq_bh);
        s->irq_bh = NULL;
    }
    if (s->activated && engine_el1_e1000_shutdown) {
        engine_el1_e1000_shutdown();
        s->activated = false;
    }
}

static void e1000_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    (void)data;

    k->realize = e1000_realize;
    k->exit = e1000_exit;
    k->config_write = e1000_write_config;
    k->vendor_id = E1000_PT_VENDOR_ID;
    k->device_id = E1000_PT_DEFAULT_DEVICE;
    k->subsystem_vendor_id = E1000_PT_VENDOR_ID;
    k->subsystem_id = E1000_PT_DEFAULT_DEVICE;
    k->revision = 0x00;
    k->class_id = PCI_CLASS_NETWORK_ETHERNET;

    dc->desc = "NuLLiSA Intel E1000/E1000E Hardware Passthrough";
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    rc->phases.hold = e1000_reset_hold;
}

static const TypeInfo nullisa_e1000_pt_info = {
    .name          = TYPE_NULLISA_E1000_PT,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(NullisaE1000PtState),
    .class_init    = e1000_class_init,
    .interfaces    = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void nullisa_e1000_pt_register_types(void)
{
    type_register_static(&nullisa_e1000_pt_info);
}

type_init(nullisa_e1000_pt_register_types)
