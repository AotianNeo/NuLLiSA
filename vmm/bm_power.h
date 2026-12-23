#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

typedef struct {
    uint8_t present, online, state, reserved;
    uint32_t rate, remaining, voltage, design, full, design_voltage, spare;
} PowerSupply;
_Static_assert(sizeof(PowerSupply) == 32, "CPWR layout");

typedef struct {
    PowerSupply supply;
    uint32_t status, enable;
    uint64_t last_irq;
} PowerEvents;

static inline void power_update(PowerEvents *p, PowerSupply s) {
    const PowerSupply *old = &p->supply;
    if (old->present != s.present || old->online != s.online ||
        old->state != s.state || old->remaining != s.remaining ||
        old->full != s.full || old->design != s.design)
        p->status |= 1;
    p->supply = s;
}

static inline uint32_t power_read(PowerEvents *p, unsigned port, int size) {
    uint32_t v = 0;
    const void *base = &p->status;
    unsigned offset = port - 0x620, len = 8;
    if (port >= 0x630) {
        base = &p->supply;
        offset = port - 0x630;
        len = sizeof p->supply;
    }
    if (size > 0 && size <= 4 && offset < len && (unsigned)size <= len-offset)
        memcpy(&v,(const uint8_t *)base+offset,size);
    return v;
}

static inline void power_write(PowerEvents *p, unsigned port, int size, uint32_t v) {
    for (int i=0; i<size && i<4 && port<0x628; ++i, ++port, v>>=8) {
        unsigned shift = (port & 3)*8;
        if (port < 0x624) p->status &= ~((v & 255u)<<shift);
        else p->enable = (p->enable & ~(255u<<shift)) | ((v & 255u)<<shift);
    }
}

// IRQ9 is dedicated to SCI. Sample the level again until W1C, limiting
// repeated delivery while the guest ISR is still servicing the line.
static inline uint32_t power_irq(PowerEvents *p, uint16_t sts, uint16_t en,
                                 uint64_t route, uint64_t now, uint64_t interval) {
    if (!(sts & en) && !(p->status & p->enable)) {
        p->last_irq = 0;
        return 0;
    }
    if ((route & 0x10000) || (route & 255)<16 ||
        (p->last_irq && now-p->last_irq < interval)) return 0;
    p->last_irq = now;
    return route & 255;
}
void bm_pc_supply(PowerSupply s);
void bm_pc_button(bool sleep_button);
