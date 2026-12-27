/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * nullisa-svga3-pt.c — QEMU PCI device exposing a WHQL-clean VMware SVGA2
 * (15ad:0405, SUBSYS_040515AD, REV_00) facade backed by real VMware Fusion
 * ARM64 SVGA3 (15ad:0406) hardware passthrough in libEngine_el1.a.
 *
 * Paired with `-vga none -device ramfb -device nullisa-svga3-pt` under OVMF:
 *   - OVMF GOP draws boot UI into `ramfb` (not a PCI GPU -> zero dual-GPU
 *     conflict in Windows Device Manager).
 *   - `linux-drm-display.c` mirrors `ramfb` frames through SVGA3 BAR2 until
 *     Windows loads native VMware Tools `vm3dmp.sys` and takes over 3D scanout.
 *   - Supports deferred activation when Boot Picker preloads QEMU with `-S`
 *     so `vmwgfx` stays bound for the Boot Picker until handoff (`GO`).
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/main-loop.h"
#include "qemu/timer.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/msi.h"
#include "hw/core/qdev-properties.h"
#include "qom/object.h"
#include "ui/linux-drm-display.h"

#define TYPE_NULLISA_SVGA3_PT "nullisa-svga3-pt"
OBJECT_DECLARE_SIMPLE_TYPE(NullisaSvga3PtState, NULLISA_SVGA3_PT)

#define SVGA_VENDOR_ID      0x15AD
#define SVGA2_DEVICE_ID     0x0405
#define SVGA2_IO_SIZE       0x10
#define SVGA2_FIFO_SIZE     0x00200000ULL /* 2 MiB virtual FIFO */
#define SVGA2_VRAM_DEFAULT  0x08000000ULL /* 128 MiB fallback */
#define SVGA3_POLL_MS       50

/* Weak imports from libEngine_el1.a so non-x86_64/tool targets link cleanly. */
extern bool engine_el1_svga3_probe(uint64_t *vram_size_out, bool *vram_pref_out)
    __attribute__((weak));
extern bool engine_el1_svga3_activate(uint32_t scr_w, uint32_t scr_h,
                                      void (*irq_cb)(void *opaque), void *irq_opaque)
    __attribute__((weak));
extern void engine_el1_svga3_shutdown(void) __attribute__((weak));
extern void engine_el1_svga3_reset_guest(void) __attribute__((weak));
extern bool engine_el1_svga3_active(void) __attribute__((weak));
extern void engine_el1_svga3_set_bars(uint16_t cmd_reg, uint16_t io_base,
                                      uint64_t bar1_gpa, uint64_t bar2_gpa)
    __attribute__((weak));
extern void engine_el1_svga3_set_msi(bool enabled) __attribute__((weak));
extern bool engine_el1_svga3_irq_pending(void) __attribute__((weak));
extern void engine_el1_svga3_poll(void) __attribute__((weak));
extern uint32_t engine_el1_svga3_io_read(uint32_t off, int size) __attribute__((weak));
extern void engine_el1_svga3_io_write(uint32_t off, int size, uint32_t val)
    __attribute__((weak));
extern uint64_t engine_el1_svga3_vram_read(uint64_t off, int size) __attribute__((weak));
extern void engine_el1_svga3_vram_write(uint64_t off, int size, uint64_t val)
    __attribute__((weak));
extern uint64_t engine_el1_svga3_fifo_read(uint64_t off, int size) __attribute__((weak));
extern void engine_el1_svga3_fifo_write(uint64_t off, int size, uint64_t val)
    __attribute__((weak));

struct NullisaSvga3PtState {
    PCIDevice parent_obj;

    MemoryRegion io_mr;
    MemoryRegion vram_mr;
    MemoryRegion fifo_mr;

    uint32_t xres;
    uint32_t yres;
    uint64_t vram_size;
    bool vram_pref;
    bool activated;
    bool irq_asserted;

    QEMUBH *irq_bh;
    QEMUTimer *poll_timer;
};

static NullisaSvga3PtState *g_svga3_dev;

static void svga3_update_irq_bql(NullisaSvga3PtState *s)
{
    if (!engine_el1_svga3_irq_pending || !engine_el1_svga3_active ||
        !engine_el1_svga3_active()) {
        return;
    }
    PCIDevice *pdev = PCI_DEVICE(s);
    bool pending = engine_el1_svga3_irq_pending();
    if (msi_enabled(pdev)) {
        if (s->irq_asserted) {
            s->irq_asserted = false;
            pci_set_irq(pdev, 0);
        }
        if (pending) {
            msi_notify(pdev, 0);
        }
    } else {
        s->irq_asserted = pending;
        pci_set_irq(pdev, pending ? 1 : 0);
    }
}

/*
 * Fast BQL-held INTx deassertion hook called right before APIC EOI broadcast.
 * EL1 bm_selector_io() handles SVGA_IRQSTATUS_PORT W1C ACKs without exiting to
 * QEMU svga3_io_write(); syncing here lowers the IOAPIC GSI before EOI so
 * level-triggered INTx never re-fires in a storm until poll_timer runs.
 */
void nullisa_svga3_pt_sync_irq(void);
void nullisa_svga3_pt_sync_irq(void)
{
    NullisaSvga3PtState *s = g_svga3_dev;
    if (!s || !s->activated || !s->irq_asserted) {
        return;
    }
    PCIDevice *pdev = PCI_DEVICE(s);
    if (msi_enabled(pdev) || !engine_el1_svga3_irq_pending) {
        return;
    }
    if (!engine_el1_svga3_irq_pending()) {
        s->irq_asserted = false;
        pci_set_irq(pdev, 0);
    }
}

/* Called from bm_svga3_pt IRQ/VSync threads WITHOUT QEMU BQL. */
static void svga3_irq_notify_cb(void *opaque)
{
    NullisaSvga3PtState *s = opaque;
    if (s && s->irq_bh) {
        qemu_bh_schedule(s->irq_bh);
    }
}

static void svga3_irq_bh_cb(void *opaque)
{
    NullisaSvga3PtState *s = opaque;
    svga3_update_irq_bql(s);
}

static void svga3_poll_timer_cb(void *opaque)
{
    NullisaSvga3PtState *s = opaque;
    if (s->activated && engine_el1_svga3_poll && engine_el1_svga3_active &&
        engine_el1_svga3_active()) {
        PCIDevice *pdev = PCI_DEVICE(s);
        if (!msi_enabled(pdev)) {
            engine_el1_svga3_poll();
            bool pending = engine_el1_svga3_irq_pending();
            if (pending != s->irq_asserted) {
                s->irq_asserted = pending;
                pci_set_irq(pdev, pending ? 1 : 0);
            }
        }
    }
    if (s->poll_timer) {
        timer_mod(s->poll_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + SVGA3_POLL_MS);
    }
}

static void svga3_sync_pci_state(NullisaSvga3PtState *s)
{
    PCIDevice *pdev = PCI_DEVICE(s);
    uint16_t cmd = pci_get_word(pdev->config + PCI_COMMAND);
    pcibus_t b0 = pci_get_bar_addr(pdev, 0);
    pcibus_t b1 = pci_get_bar_addr(pdev, 1);
    pcibus_t b2 = pci_get_bar_addr(pdev, 2);

    uint16_t io_base = (b0 != PCI_BAR_UNMAPPED && b0 <= 0xFFFFU) ? (uint16_t)b0 : 0U;
    uint64_t bar1_gpa = (b1 != PCI_BAR_UNMAPPED) ? (uint64_t)b1 : 0ULL;
    uint64_t bar2_gpa = (b2 != PCI_BAR_UNMAPPED) ? (uint64_t)b2 : 0ULL;

    static uint16_t last_cmd = 0xFFFFU, last_io = 0xFFFFU;
    static uint64_t last_b1 = ~0ULL, last_b2 = ~0ULL;
    if ((cmd & 3U) && io_base && bar1_gpa &&
        (cmd != last_cmd || io_base != last_io || bar1_gpa != last_b1 || bar2_gpa != last_b2)) {
        last_cmd = cmd; last_io = io_base; last_b1 = bar1_gpa; last_b2 = bar2_gpa;
        fprintf(stderr, "[SVGA3-PT] guest PCI bars cmd=0x%04x io=0x%04x bar1=0x%" PRIx64 " bar2=0x%" PRIx64 " msi=%d\n",
                cmd, io_base, bar1_gpa, bar2_gpa, msi_enabled(pdev) ? 1 : 0);
    }

    if (engine_el1_svga3_set_bars) {
        engine_el1_svga3_set_bars(cmd, io_base, bar1_gpa, bar2_gpa);
    }
    if (engine_el1_svga3_set_msi) {
        engine_el1_svga3_set_msi(msi_enabled(pdev));
    }
}

static bool svga3_activate_now(NullisaSvga3PtState *s)
{
    if (s->activated) {
        return true;
    }
    if (!engine_el1_svga3_activate) {
        fprintf(stderr, "[SVGA3-PT] engine_el1_svga3_activate unavailable\n");
        return false;
    }
    svga3_sync_pci_state(s);
    if (!engine_el1_svga3_activate(s->xres, s->yres, svga3_irq_notify_cb, s)) {
        fprintf(stderr, "[SVGA3-PT] hardware activation failed\n");
        return false;
    }
    s->activated = true;
    svga3_sync_pci_state(s);
    if (s->poll_timer) {
        timer_mod(s->poll_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + SVGA3_POLL_MS);
    }
    return true;
}

bool nullisa_svga3_pt_handoff_activate(void)
{
    if (!g_svga3_dev) {
        return false;
    }
    return svga3_activate_now(g_svga3_dev);
}

static uint64_t svga3_io_read(void *opaque, hwaddr addr, unsigned size)
{
    (void)opaque;
    if (!engine_el1_svga3_io_read) {
        return (size == 1) ? 0xFFULL : (size == 2 ? 0xFFFFULL : 0xFFFFFFFFULL);
    }
    return (uint64_t)engine_el1_svga3_io_read((uint32_t)addr, (int)size);
}

static void svga3_io_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    NullisaSvga3PtState *s = opaque;
    if (!engine_el1_svga3_io_write) {
        return;
    }
    engine_el1_svga3_io_write((uint32_t)addr, (int)size, (uint32_t)val);
    /* Immediately reflect INTx deassertion on IRQSTATUS W1C or IRQMASK writes. */
    PCIDevice *pdev = PCI_DEVICE(s);
    if (!msi_enabled(pdev) && engine_el1_svga3_irq_pending &&
        (addr == 8 || addr == 1)) {
        bool pending = engine_el1_svga3_irq_pending();
        if (pending != s->irq_asserted) {
            s->irq_asserted = pending;
            pci_set_irq(pdev, pending ? 1 : 0);
        }
    }
}

static const MemoryRegionOps svga3_io_ops = {
    .read = svga3_io_read,
    .write = svga3_io_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
        .unaligned = true,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
        .unaligned = true,
    },
};

static uint64_t svga3_vram_read(void *opaque, hwaddr addr, unsigned size)
{
    (void)opaque;
    if (!engine_el1_svga3_vram_read) {
        return 0;
    }
    return engine_el1_svga3_vram_read((uint64_t)addr, (int)size);
}

static void svga3_vram_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    (void)opaque;
    if (!engine_el1_svga3_vram_write) {
        return;
    }
    engine_el1_svga3_vram_write((uint64_t)addr, (int)size, val);
}

static const MemoryRegionOps svga3_vram_ops = {
    .read = svga3_vram_read,
    .write = svga3_vram_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 8,
        .unaligned = true,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 8,
        .unaligned = true,
    },
};

static uint64_t svga3_fifo_read(void *opaque, hwaddr addr, unsigned size)
{
    (void)opaque;
    if (!engine_el1_svga3_fifo_read) {
        return 0;
    }
    return engine_el1_svga3_fifo_read((uint64_t)addr, (int)size);
}

static void svga3_fifo_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    (void)opaque;
    if (!engine_el1_svga3_fifo_write) {
        return;
    }
    engine_el1_svga3_fifo_write((uint64_t)addr, (int)size, val);
}

static const MemoryRegionOps svga3_fifo_ops = {
    .read = svga3_fifo_read,
    .write = svga3_fifo_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 8,
        .unaligned = true,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 8,
        .unaligned = true,
    },
};

static void svga3_write_config(PCIDevice *pdev, uint32_t addr, uint32_t val, int len)
{
    NullisaSvga3PtState *s = NULLISA_SVGA3_PT(pdev);
    bool was_msi = msi_enabled(pdev);
    pci_default_write_config(pdev, addr, val, len);
    svga3_sync_pci_state(s);
    if (was_msi != msi_enabled(pdev)) {
        svga3_update_irq_bql(s);
    }
}

static void svga3_realize(PCIDevice *pdev, Error **errp)
{
    NullisaSvga3PtState *s = NULLISA_SVGA3_PT(pdev);

    if (s->xres == 0) s->xres = 1280;
    if (s->yres == 0) s->yres = 800;
    s->vram_size = SVGA2_VRAM_DEFAULT;
    s->vram_pref = true;

    if (engine_el1_svga3_probe) {
        uint64_t probed_sz = 0;
        bool probed_pref = true;
        if (engine_el1_svga3_probe(&probed_sz, &probed_pref)) {
            if (probed_sz >= 0x01000000ULL && probed_sz <= 0x20000000ULL) {
                s->vram_size = probed_sz;
            }
            s->vram_pref = probed_pref;
            fprintf(stderr, "[SVGA3-PT] probed host 15ad:0406 vram=%" PRIu64 " MiB pref=%d\n",
                    s->vram_size >> 20, s->vram_pref ? 1 : 0);
        } else {
            fprintf(stderr, "[SVGA3-PT] host 15ad:0406 not found during probe\n");
        }
    }

    pci_config_set_interrupt_pin(pdev->config, 1); /* INTA# */
    if (msi_init(pdev, 0x40, 1, true, false, errp) < 0) {
        return;
    }

    memory_region_init_io(&s->io_mr, OBJECT(s), &svga3_io_ops, s,
                          "svga3-pt-io", SVGA2_IO_SIZE);
    memory_region_init_io(&s->vram_mr, OBJECT(s), &svga3_vram_ops, s,
                          "svga3-pt-vram", s->vram_size);
    memory_region_init_io(&s->fifo_mr, OBJECT(s), &svga3_fifo_ops, s,
                          "svga3-pt-fifo", SVGA2_FIFO_SIZE);

    pci_register_bar(pdev, 0, PCI_BASE_ADDRESS_SPACE_IO, &s->io_mr);
    pci_register_bar(pdev, 1,
                     PCI_BASE_ADDRESS_SPACE_MEMORY |
                     (s->vram_pref ? PCI_BASE_ADDRESS_MEM_PREFETCH : 0),
                     &s->vram_mr);
    pci_register_bar(pdev, 2, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->fifo_mr);

    s->irq_bh = qemu_bh_new(svga3_irq_bh_cb, s);
    s->poll_timer = timer_new_ms(QEMU_CLOCK_REALTIME, svga3_poll_timer_cb, s);
    g_svga3_dev = s;

    svga3_activate_now(s);
}

static void svga3_reset_hold(Object *obj, ResetType type)
{
    NullisaSvga3PtState *s = NULLISA_SVGA3_PT(obj);
    (void)type;
    if (s->activated && engine_el1_svga3_reset_guest) {
        engine_el1_svga3_reset_guest();
    }
    svga3_sync_pci_state(s);
    s->irq_asserted = false;
    pci_set_irq(PCI_DEVICE(s), 0);
}

static void svga3_exit(PCIDevice *pdev)
{
    NullisaSvga3PtState *s = NULLISA_SVGA3_PT(pdev);
    if (g_svga3_dev == s) {
        g_svga3_dev = NULL;
    }
    if (s->poll_timer) {
        timer_free(s->poll_timer);
        s->poll_timer = NULL;
    }
    if (s->irq_bh) {
        qemu_bh_delete(s->irq_bh);
        s->irq_bh = NULL;
    }
    if (s->activated && engine_el1_svga3_shutdown) {
        engine_el1_svga3_shutdown();
        s->activated = false;
    }
    msi_uninit(pdev);
}

static const Property svga3_props[] = {
    DEFINE_PROP_UINT32("xres", NullisaSvga3PtState, xres, 1280),
    DEFINE_PROP_UINT32("yres", NullisaSvga3PtState, yres, 800),
};

static void svga3_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = svga3_realize;
    k->exit = svga3_exit;
    k->config_write = svga3_write_config;
    k->vendor_id = SVGA_VENDOR_ID;
    k->device_id = SVGA2_DEVICE_ID;
    k->subsystem_vendor_id = SVGA_VENDOR_ID;
    k->subsystem_id = SVGA2_DEVICE_ID;
    k->revision = 0x00;
    k->class_id = PCI_CLASS_DISPLAY_VGA;

    dc->desc = "NuLLiSA VMware SVGA2/3 Hardware Passthrough";
    device_class_set_props(dc, svga3_props);
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    rc->phases.hold = svga3_reset_hold;
}

static const TypeInfo nullisa_svga3_pt_info = {
    .name          = TYPE_NULLISA_SVGA3_PT,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(NullisaSvga3PtState),
    .class_init    = svga3_class_init,
    .interfaces    = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void nullisa_svga3_pt_register_types(void)
{
    type_register_static(&nullisa_svga3_pt_info);
}

type_init(nullisa_svga3_pt_register_types)
