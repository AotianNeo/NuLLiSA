// Single-BSP firmware interpreter. Scalar instruction semantics are shared in
// origin with bm_bios_csm.c. All platform actions go through the caller.
#include "bm_fw_exec.h"
#include "bm_ram_map.h"
#include "xstate.h"
#include "Zydis.h"
#include <inttypes.h>
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

typedef uint8_t B;
typedef uint32_t U;
typedef uint64_t Q;
typedef __uint128_t Vec;
typedef ZydisDecodedOperand Op;
enum { CACHE_SIZE = 65536 };
#ifdef BM_FW_EXEC_TEST_X64
enum { REG_COUNT = 16 };
#else
enum { REG_COUNT = 8 };
#endif

typedef struct {
    Q phys_pc;
    ZydisDecodedInstruction ins;
    Op ops[4];
    B bytes[16], len, mode_key;
    bool valid;
} Decode;

typedef struct {
    BmBiosCpu cpu;
    Q gpr[REG_COUNT];
    Vec xmm[REG_COUNT];
    Q mm[8];
    double st[8];
    U mxcsr;
    B tags;
    B *ram;
    Q low, high, tsc;
    const BmFwExecOps *bus;
    void *opaque;
    BmFwExecStats stats;
    jmp_buf exit;
    U start, linear;
    uint16_t cs;
    bool shadow;
    ZydisDecoder dec[4];
#ifdef BM_FW_EXEC_TEST_X64
    ZydisDecoder long_dec;
    bool long_code;
#endif
    Decode *current;
    Decode cache[CACHE_SIZE];
} Engine;

#define c (e->cpu)
#define o (e->current->ops)
#define z (e->current->ins)
#define reg(x) ZYDIS_REGISTER_##x
#define M(x) ZYDIS_MNEMONIC_##x
#define A e->gpr[0]
#define C e->gpr[1]
#define D e->gpr[2]
#define R e->gpr[3]
#define S e->gpr[4]
#define P e->gpr[5]
#define I e->gpr[6]
#define J e->gpr[7]
#define F c.f
#define lo(x) ((B)(x))
#define hi(x) ((B)((x) >> 8))
#define word(x) ((uint16_t)(x))
#define put(x, v, n) ((x) = ((n) >= 4 ? 0 : ((x) & ~mask(n))) | ((Q)(v) & mask(n)))
#define ax(v) put(A, v, 2)
#define ah(v) (A = (A & ~0xff00ULL) | ((Q)lo(v) << 8))

static inline Q mask(int n) {
    return n >= 8 ? UINT64_MAX : (1ULL << (8 * n)) - 1;
}
static inline int64_t sx(Q x, int n) {
    return n == 1 ? (int8_t)x : n == 2 ? (int16_t)x : n == 4 ? (int32_t)x : (int64_t)x;
}

static _Noreturn void fault(Engine *e, const char *why) {
    BmFwExecStats *st = &e->stats;
    st->fault_pc = e->linear;
    st->fault_cs = e->cs;
    st->fault_eip = e->start;
    const Decode *d = e->current;
    char raw[33] = {0};
    if (d) {
        st->fault_opcode = d->ins.opcode;
        for (int i = 0; i < d->len; i++)
            snprintf(raw + 2 * i, 3, "%02x", d->bytes[i]);
    }
    const char *name = d ? ZydisMnemonicGetString(d->ins.mnemonic) : NULL;
    snprintf(st->fault_reason, sizeof st->fault_reason, "%s %s [%s]", why, name ? name : "fetch", raw);
    fprintf(stderr, "fw_exec: pc=%08x %04x:%08x %s (step %" PRIu64 ")\n", e->linear, e->cs, e->start,
            st->fault_reason, st->steps);
    longjmp(e->exit, BM_FW_FAULT);
}

static inline bool stopped(Engine *e) {
    return e->bus->should_stop && e->bus->should_stop(e->opaque);
}

// Called only with spans contained in a single page. PAM slices are at
// least 16 KiB. Read-enable and write-enable are independent.
static inline B *direct(Engine *e, Q g, bool write) {
    if (g >= 0xa0000 && g < 0x100000) {
        if (g < 0xc0000) {
            if (write ? e->bus->mem_write != NULL : e->bus->mem_read != NULL)
                return NULL;
        } else {
            bool (*enabled)(void *, Q) = write ? e->bus->is_low_ram_write : e->bus->is_low_ram_read;
            if (enabled && !enabled(e->opaque, g))
                return NULL;
        }
    }
    Q off = bm_gpa_to_ram_off(g, e->low, e->high);
    return off == UINT64_MAX ? NULL : e->ram + off;
}

static inline bool split(Engine *e, Q g, int n) {
    return (g & 4095) + n > 4096 ||
           (bm_gpa_is_ram(g, e->low, e->high) && !bm_gpa_is_ram(g + n - 1, e->low, e->high));
}

static Q phys_read(Engine *e, Q g, int n) {
    Q v = 0;
    if (split(e, g, n)) {
        for (int i = 0; i < n; ++i)
            v |= phys_read(e, g + i, 1) << (8 * i);
        return v;
    }
    B *p = direct(e, g, false);
    if (p)
        memcpy(&v, p, n);
    else if (e->bus->mem_read)
        v = e->bus->mem_read(e->opaque, g, n);
    else if (e->bus->fetch_rom) {
        const B *rom = e->bus->fetch_rom(e->opaque, g, n);
        if (rom)
            memcpy(&v, rom, n);
        else
            v = UINT64_MAX;
    } else
        v = UINT64_MAX;
    return v & mask(n);
}

static void phys_write(Engine *e, Q g, Q v, int n) {
    if (split(e, g, n)) {
        for (int i = 0; i < n; ++i)
            phys_write(e, g + i, v >> (8 * i), 1);
        return;
    }
    B *p = direct(e, g, true);
    if (p)
        memcpy(p, &v, n);
    else if (e->bus->mem_write)
        e->bus->mem_write(e->opaque, g, n, v & mask(n));
}

// Walk physical tables, including the 32-byte-aligned PAE PDPT. Firmware
// runs at CPL0. A missing mapping stops the interpreter at the referring PC.
static Q walk(Engine *e, U va, bool write) {
    bool pae = c.cr[4] & 32, ia32e = c.efer & 1024;
    int size = pae ? 8 : 4;
    Q table = c.cr[3] & (pae && !ia32e ? ~31u : ~4095u);
    for (int shift = ia32e ? 39 : pae ? 30 : 22;; shift -= pae ? 9 : 10) {
        Q slot = table + (((Q)va >> shift) & (pae ? 511 : 1023)) * size;
        Q ent = phys_read(e, slot, size);
        bool large =
            (ent & 128) && (pae ? shift == 21 || (ia32e && shift == 30) : shift == 22 && (c.cr[4] & 16));
        bool leaf = shift == 12 || large;
        if (!(ent & 1)) {
            c.cr[2] = va;
            fault(e, "page not present");
        }
        if (shift != 30 || ia32e) {
            Q updated = ent | 32 | (leaf && write ? 64 : 0);
            if (updated != ent)
                phys_write(e, slot, updated, size);
        }
        table = ent & 0x000ffffffffff000ULL;
        if (leaf) {
            Q offset = (1ULL << shift) - 1;
            if (shift == 22)
                table |= (ent & 0x1fe000) << 19;
            return (table & ~offset) | (va & offset);
        }
    }
}

static inline Q translate(Engine *e, U va, bool write) {
    return c.cr[0] >> 31 ? walk(e, va, write) : va;
}

static Q rd(Engine *e, U va, int n) {
    if ((va & 4095) + n <= 4096)
        return phys_read(e, translate(e, va, false), n);
    Q v = 0;
    for (int i = 0; i < n; i++)
        v |= phys_read(e, translate(e, va + i, false), 1) << (8 * i);
    return v;
}

static void wr(Engine *e, U va, Q v, int n) {
    if ((va & 4095) + n <= 4096)
        phys_write(e, translate(e, va, true), v, n);
    else
        for (int i = 0; i < n; i++)
            phys_write(e, translate(e, va + i, true), v >> (8 * i), 1);
}

static const B *fetch(Engine *e, Q g, B *buf, int len) {
    const B *p = direct(e, g, false);
    if (p && !split(e, g, len))
        return p;
    if (!p && e->bus->fetch_rom && (p = e->bus->fetch_rom(e->opaque, g, len)))
        return p;
    for (int i = 0; i < len; i++) {
        if (!e->bus->mem_read && !direct(e, g + i, false)) {
            p = e->bus->fetch_rom ? e->bus->fetch_rom(e->opaque, g + i, 1) : NULL;
            if (!p)
                fault(e, "unmapped fetch");
            buf[i] = *p;
        } else
            buf[i] = phys_read(e, g + i, 1);
    }
    return buf;
}

static void decode(Engine *e) {
    U pc = e->linear;
    Q g = translate(e, pc, false);
    U mode = ((c.s[1].attr >> 14) & 1) | ((c.s[2].attr >> 13) & 2);
    ZydisDecoder *decoder = &e->dec[mode];
#ifdef BM_FW_EXEC_TEST_X64
    if (e->long_code) {
        decoder = &e->long_dec;
        mode = 4;
    }
#endif
    Decode *d = &e->cache[(g ^ (g >> 16) ^ (g >> 32) ^ (mode * 0x9e37)) & (CACHE_SIZE - 1)];
    B buf[16];
    int avail = 4096 - (pc & 4095);
    if (avail > 15)
        avail = 15;
    const B *code = fetch(e, g, buf, avail);
    e->current = d;
    if (d->valid && d->phys_pc == g && d->mode_key == mode && d->len <= avail &&
        !memcmp(code, d->bytes, d->len)) {
        ++e->stats.cache_hits;
        return;
    }
    ++e->stats.cache_misses;
    d->valid = false;
    Op operands[ZYDIS_MAX_OPERAND_COUNT] = {0};
    if (!ZYAN_SUCCESS(ZydisDecoderDecodeFull(decoder, code, avail, &d->ins, operands))) {
        // Do not touch the following page unless decoding actually needs it.
        memcpy(d->bytes, code, avail);
        d->len = avail;
        if (avail == 15)
            fault(e, "invalid decode");
        const B *next = fetch(e, translate(e, pc + avail, false), buf, 15 - avail);
        memcpy(d->bytes + avail, next, 15 - avail);
        d->len = 15;
        if (!ZYAN_SUCCESS(ZydisDecoderDecodeFull(decoder, d->bytes, 15, &d->ins, operands)))
            fault(e, "invalid decode");
    } else
        memcpy(d->bytes, code, d->ins.length);
    d->len = d->ins.length;
    memcpy(d->ops, operands, sizeof d->ops);
    d->phys_pc = g;
    d->mode_key = mode;
    d->valid = d->ins.operand_count_visible <= 4;
}

static bool descriptor(Engine *e, uint16_t sel, Q *d) {
    U off = sel & ~7u;
    if (!(sel & ~3) || off + 7 > ((sel & 4) ? c.s[6].limit : c.gl))
        return false;
    *d = rd(e, ((sel & 4) ? c.s[6].base : c.gdt) + off, 8);
    return true;
}

static U limit(Q d) {
    U n = word(d) | ((d >> 32) & 0xf0000);
    return d & (1ULL << 55) ? (n << 12) | 4095 : n;
}

static void seg(Engine *e, int i, uint16_t sel) {
    BiosSegment *s = c.s + i;
    s->sel = sel;
    if (!(c.cr[0] & 1)) {
        // Reload the base only on a segment write. Retain unreal-mode limits.
        s->base = sel * 16;
        return;
    }
    if (!(sel & ~3)) {
        if (i == 1 || i == 7)
            fault(e, "null selector");
        *s = (BiosSegment){.sel = sel};
        return;
    }
    Q d;
    if (!descriptor(e, sel, &d) || !(d & (1ULL << 47)))
        fault(e, "invalid selector");
    s->base = ((d >> 16) & 0xffffff) | ((d >> 32) & 0xff000000);
    s->attr = (d >> 40) & 0xf0ff;
    s->limit = limit(d);
    if (i == 7) {
        s->attr |= 2;
        wr(e, c.gdt + (sel & ~7) + 5, s->attr, 1);
    }
}

static void update_lma(Engine *e) {
    bool active = (c.cr[0] >> 31) && (c.efer & 256) && (c.cr[4] & 32);
    c.efer = (c.efer & ~1024ULL) | (active ? 1024 : 0);
}

static Q rv(Engine *e, int r, bool set, Q v) {
    if (!r)
        return 0;
    if (r >= reg(ES) && r <= reg(GS)) {
        r -= reg(ES);
        if (set) {
            seg(e, r, v);
            if (r == 2)
                e->shadow = true;
        }
        return c.s[r].sel;
    }
    if (r >= reg(CR0) && r <= reg(CR4)) {
        r -= reg(CR0);
        if (set) {
            c.cr[r] = v;
            update_lma(e);
        }
        return c.cr[r];
    }
    if (r >= reg(DR0) && r <= reg(DR7)) {
        r -= reg(DR0);
        if (set)
            c.dr[r] = v;
        return c.dr[r];
    }
#ifdef BM_FW_EXEC_TEST_X64
    if (r == reg(RIP) || r == reg(EIP))
        return c.ip;
#endif
    int n = r >= reg(RAX) ? 8 : r >= reg(EAX) ? 4 : r >= reg(AX) ? 2 : 1;
    r -= n == 8 ? reg(RAX) : n == 4 ? reg(EAX) : n == 2 ? reg(AX) : reg(AL);
    if (n == 1 && r >= 4) {
        r -= 4;
        if (r < 4) {
            if (set)
                e->gpr[r] = (e->gpr[r] & ~65280ULL) | ((Q)lo(v) << 8);
            return hi(e->gpr[r]);
        }
    }
    if ((U)r >= REG_COUNT)
        fault(e, "invalid register");
    if (set)
        put(e->gpr[r], v, n);
    return e->gpr[r] & mask(n);
}

static Q ea(Engine *e, const Op *a, bool base) {
    Q x = a->mem.disp.value;
    if (a->mem.base)
        x += rv(e, a->mem.base, false, 0);
    if (a->mem.index)
        x += rv(e, a->mem.index, false, 0) * a->mem.scale;
    x &= mask(z.address_width / 8);
    if (base && a->mem.segment >= reg(ES) && a->mem.segment <= reg(GS))
        x += c.s[a->mem.segment - reg(ES)].base;
    return x;
}

static Q val(Engine *e, const Op *a) {
    switch (a->type) {
    case ZYDIS_OPERAND_TYPE_IMMEDIATE: return a->imm.value.u;
    case ZYDIS_OPERAND_TYPE_REGISTER: return rv(e, a->reg.value, false, 0);
    case ZYDIS_OPERAND_TYPE_MEMORY:
        if (a->size <= 64)
            return rd(e, ea(e, a, true), a->size / 8);
        break;
    default: break;
    }
    fault(e, "invalid scalar source");
}

static void store(Engine *e, const Op *a, Q v) {
    if (a->type == ZYDIS_OPERAND_TYPE_REGISTER)
        rv(e, a->reg.value, true, v);
    else if (a->type == ZYDIS_OPERAND_TYPE_MEMORY && a->size <= 64)
        wr(e, ea(e, a, true), v, a->size / 8);
    else
        fault(e, "invalid scalar destination");
}

static int stack(Engine *e) {
#ifdef BM_FW_EXEC_TEST_X64
    if (e->long_code)
        return 8;
#endif
    return c.s[2].attr & 0x4000 ? 4 : 2;
}
static void push(Engine *e, Q v, int n) {
    put(S, S - n, stack(e));
    wr(e, c.s[2].base + (S & mask(stack(e))), v, n);
}
static Q pop(Engine *e, int n) {
    Q x = rd(e, c.s[2].base + (S & mask(stack(e))), n);
    put(S, S + n, stack(e));
    return x;
}

static void flag(Engine *e, U bit, bool v) {
    F = v ? F | bit : F & ~bit;
}
static void szp(Engine *e, Q v, int n) {
    flag(e, 4, !__builtin_parity(lo(v)));
    flag(e, 64, !(v & mask(n)));
    flag(e, 128, sx(v, n) < 0);
}

static Q mathop(Engine *e, Q x, Q y, int n, bool sub, bool carry) {
    Q m = mask(n), sign = m / 2 + 1;
    x &= m;
    y &= m;
    Q v = (sub ? x - y - carry : x + y + carry) & m;
    flag(e, 1, sub ? x < y || (carry && x == y) : v < x || (carry && v == x));
    flag(e, 2048, (x ^ v) & (sub ? x ^ y : ~(x ^ y)) & sign);
    flag(e, 16, (x ^ y ^ v) & 16);
    szp(e, v, n);
    return v;
}

static U port_in(Engine *e, uint16_t p, int n) {
    U x = e->bus->io_read ? e->bus->io_read(e->opaque, p, n) : p == 0x402 ? 0xe9 : ~0u;
    return x & mask(n);
}

static void port_out(Engine *e, uint16_t p, int n, U x) {
    if (p == 0x402 && e->bus->on_debugcon)
        e->bus->on_debugcon(e->opaque, (char)x);
    if (e->bus->io_write)
        e->bus->io_write(e->opaque, p, n, x & mask(n));
    if ((p == 0x64 && lo(x) == 0xfe) || (p == 0xcf9 && lo(x) == 6))
        longjmp(e->exit, stopped(e) ? BM_FW_STOPPED : BM_FW_RESET);
}

// Jcc, SETcc and CMOVcc encode the same condition in their low nibble.
static bool cond(Engine *e, int code) {
    bool cf = F & 1, zf = F & 64, sf = F & 128, of = F & 2048;
    bool a[] = {of, cf, zf, cf || zf, sf, F & 4, sf != of, zf || sf != of};
    return a[(code >> 1) & 7] ^ (code & 1);
}

static void interrupt(Engine *e, U v) {
    if (v > 255)
        fault(e, "invalid interrupt vector");
    if (c.cr[0] & 1) {
        if ((c.efer & 1024) || v * 8 + 7 > c.il)
            fault(e, "invalid interrupt gate");
        Q gate = rd(e, c.idt + v * 8, 8);
        U type = (gate >> 40) & 15;
        if (!(gate & (1ULL << 47)) || (type != 6 && type != 7 && type != 14 && type != 15))
            fault(e, "invalid interrupt gate");
        int width = type >= 14 ? 4 : 2;
        push(e, F, width);
        push(e, c.s[1].sel, width);
        push(e, c.ip, width);
        F &= ~(type & 1 ? 256 : 768);
        seg(e, 1, gate >> 16);
        c.ip = word(gate) | (width == 4 ? (gate >> 32) & 0xffff0000 : 0);
        return;
    }
    if (v * 4 + 3 > c.il)
        fault(e, "invalid interrupt gate");
    push(e, F, 2);
    push(e, c.s[1].sel, 2);
    push(e, c.ip, 2);
    F &= ~768;
    seg(e, 1, rd(e, c.idt + 4 * v + 2, 2));
    c.ip = rd(e, c.idt + 4 * v, 2);
}
// Address size selects the index/count width independently of the data width.
static void strings(Engine *e, int op) {
    int n = (op & 1) ? z.operand_width / 8 : 1, a = z.address_width / 8, d = F & 1024 ? -n : n;
    bool rep = z.attributes & (ZYDIS_ATTRIB_HAS_REP | ZYDIS_ATTRIB_HAS_REPE | ZYDIS_ATTRIB_HAS_REPNE),
         ne = z.attributes & ZYDIS_ATTRIB_HAS_REPNE;
    int si = 3;
    for (int i = 0; i < 6; i++)
        if (z.attributes & (ZYDIS_ATTRIB_HAS_SEGMENT_CS << i))
            si = (int[]){1, 2, 3, 0, 4, 5}[i];
    Q count = rep ? C & mask(a) : 1;
    while (count) {
        U src = c.s[si].base + (I & mask(a)), dst = c.s[0].base + (J & mask(a));
        bool cmp = false;
        switch (op & 254) {
        case 108: wr(e, dst, port_in(e, word(D), n), n); break;
        case 110: port_out(e, word(D), n, rd(e, src, n)); break;
        case 164: wr(e, dst, rd(e, src, n), n); break;
        case 166:
            mathop(e, rd(e, src, n), rd(e, dst, n), n, true, false);
            cmp = true;
            break;
        case 170: wr(e, dst, A, n); break;
        case 172: put(A, rd(e, src, n), n); break;
        case 174:
            mathop(e, A, rd(e, dst, n), n, true, false);
            cmp = true;
            break;
        }
        if ((op & 254) == 110 || (op >= 164 && op <= 167) || (op & 254) == 172)
            put(I, I + d, a);
        if ((op & 254) != 110 && (op & 254) != 172)
            put(J, J + d, a);
        --count;
        if (rep)
            put(C, count, a);
        if (cmp && !!(F & 64) == ne)
            break;
        if (count && !(count & 4095) && stopped(e)) {
            c.ip = e->start;
            longjmp(e->exit, BM_FW_STOPPED);
        }
    }
}

#define X val(e, &o[0])
#define Y val(e, &o[1])
#define SET(v) store(e, &o[0], v)

static void multiply(Engine *e, int n, bool sign) {
    int k = z.operand_count_visible;
    Q x = k == 1 ? A : k == 2 ? X : Y;
    Q y = k == 1 ? X : k == 2 ? Y : val(e, &o[2]);
    Vec prod = sign ? (Vec)((__int128)sx(x, n) * sx(y, n)) : (Vec)(x & mask(n)) * y;
    bool ov = sign ? prod != (Vec)sx(prod, n) : prod > mask(n);
    flag(e, 1, ov);
    flag(e, 2048, ov);
    if (k > 1)
        SET(prod);
    else if (n == 1)
        ax(prod);
    else {
        put(A, prod, n);
        put(D, prod >> (8 * n), n);
    }
}

static void divide(Engine *e, int n, bool sign) {
    Vec num = n == 1 ? word(A) : ((Vec)(D & mask(n)) << (8 * n)) | (A & mask(n));
    Q x = X;
    if (!x)
        fault(e, "divide by zero");
    Vec q, r;
    if (sign) {
        __int128 t = n == 8 ? (__int128)num : sx(num, n * 2), d = sx(x, n);
        if (num == ((Vec)1 << 127) && d == -1)
            fault(e, "divide overflow");
        q = t / d;
        r = t % d;
        if (q != (Vec)sx(q, n))
            fault(e, "divide overflow");
    } else {
        q = num / x;
        r = num % x;
        if (q > mask(n))
            fault(e, "divide overflow");
    }
    if (n == 1)
        ax((r << 8) | lo(q));
    else {
        put(A, q, n);
        put(D, r, n);
    }
}

static Vec vector_read(Engine *e, const Op *a) {
    if (a->type == ZYDIS_OPERAND_TYPE_REGISTER) {
        U r = a->reg.value;
        if (r >= reg(XMM0) && r < reg(XMM0) + REG_COUNT)
            return e->xmm[r - reg(XMM0)];
        if (r >= reg(MM0) && r <= reg(MM7))
            return e->mm[r - reg(MM0)];
    }
    if (a->type == ZYDIS_OPERAND_TYPE_MEMORY && a->size == 128) {
        U p = ea(e, a, true);
        Q low = rd(e, p, 8);
        return low | ((Vec)rd(e, p + 8, 8) << 64);
    }
    return val(e, a);
}

static void vector_write(Engine *e, const Op *a, Vec v) {
    if (a->type == ZYDIS_OPERAND_TYPE_REGISTER) {
        U r = a->reg.value;
        if (r >= reg(XMM0) && r < reg(XMM0) + REG_COUNT) {
            e->xmm[r - reg(XMM0)] = v;
            return;
        }
        if (r >= reg(MM0) && r <= reg(MM7)) {
            e->mm[r - reg(MM0)] = v;
            e->tags = 255;
            return;
        }
    }
    if (a->type == ZYDIS_OPERAND_TYPE_MEMORY && a->size == 128) {
        U p = ea(e, a, true);
        wr(e, p, v, 8);
        wr(e, p + 8, v >> 64, 8);
    } else
        store(e, a, v);
}

static void simd(Engine *e) {
    U m = z.mnemonic;
    Vec x, y = vector_read(e, &o[1]), v = 0;
    int bits = o[0].size, w = 8;
    switch (m) {
    case M(MOVDQA):
    case M(MOVDQU):
    case M(MOVAPS):
    case M(MOVUPS):
    case M(MOVAPD):
    case M(MOVUPD):
    case M(MOVNTPS):
    case M(MOVNTPD):
    case M(MOVNTDQ):
    case M(MOVNTI):
    case M(MOVNTQ): vector_write(e, &o[0], y); return;
    case M(MOVD):
    case M(MOVQ):
    case M(MOVSS):
    case M(MOVSD): {
        Q low = (m == M(MOVD) || m == M(MOVSS)) ? UINT32_MAX : UINT64_MAX;
        y &= low;
        if ((m == M(MOVSS) || m == M(MOVSD)) && o[0].type == ZYDIS_OPERAND_TYPE_REGISTER &&
            o[1].type == ZYDIS_OPERAND_TYPE_REGISTER)
            y |= vector_read(e, &o[0]) & ~(Vec)low;
        vector_write(e, &o[0], y);
        return;
    }
    case M(PMOVMSKB):
        for (int i = 0; i < o[1].size / 8; i++)
            v |= ((y >> (8 * i + 7)) & 1) << i;
        SET(v);
        return;
    default: break;
    }
    x = vector_read(e, &o[0]);
    switch (m) {
    case M(PXOR):
    case M(XORPS):
    case M(XORPD): v = x ^ y; break;
    case M(POR):
    case M(ORPS):
    case M(ORPD): v = x | y; break;
    case M(PAND):
    case M(ANDPS):
    case M(ANDPD): v = x & y; break;
    case M(PANDN):
    case M(ANDNPS):
    case M(ANDNPD): v = ~x & y; break;
    case M(PSHUFD):
    case M(PSHUFLW):
    case M(PSHUFHW):
    case M(PSHUFW): {
        U imm = val(e, &o[2]);
        w = m == M(PSHUFD) ? 32 : 16;
        int off = m == M(PSHUFHW) ? 64 : 0;
        v = y;
        for (int i = 0; i < 4; i++, imm >>= 2) {
            Vec lane = mask(w / 8);
            v &= ~(lane << (off + i * w));
            v |= ((y >> (off + (imm & 3) * w)) & lane) << (off + i * w);
        }
        break;
    }
    case M(PSLLDQ):
    case M(PSRLDQ):
        if (y < 16)
            v = m == M(PSLLDQ) ? x << (8 * y) : x >> (8 * y);
        break;
    case M(PALIGNR): {
        int shift = 8 * lo(val(e, &o[2]));
        if (shift < 2 * bits)
            v = shift >= bits ? x >> (shift - bits) : shift ? (y >> shift) | (x << (bits - shift)) : y;
        break;
    }
    default:
        switch (m) {
        case M(PCMPEQW):
        case M(PSLLW):
        case M(PSRLW):
        case M(PSRAW):
        case M(PADDW):
        case M(PSUBW):
        case M(PUNPCKLWD):
        case M(PUNPCKHWD): w = 16; break;
        case M(PCMPEQD):
        case M(PSLLD):
        case M(PSRLD):
        case M(PSRAD):
        case M(PADDD):
        case M(PSUBD):
        case M(PUNPCKLDQ):
        case M(PUNPCKHDQ): w = 32; break;
        case M(PCMPEQQ):
        case M(PSLLQ):
        case M(PSRLQ):
        case M(PADDQ):
        case M(PSUBQ):
        case M(PUNPCKLQDQ):
        case M(PUNPCKHQDQ): w = 64; break;
        case M(PCMPEQB):
        case M(PADDB):
        case M(PSUBB):
        case M(PMINUB):
        case M(PMAXUB):
        case M(PUNPCKLBW):
        case M(PUNPCKHBW): break;
        default: fault(e, "unimplemented SIMD");
        }
        for (int i = 0; i < bits; i += w) {
            Q lm = mask(w / 8), a = (x >> i) & lm, b = (y >> i) & lm, r, count = (Q)y;
            switch (m) {
            case M(PCMPEQB):
            case M(PCMPEQW):
            case M(PCMPEQD):
            case M(PCMPEQQ): r = -(a == b); break;
            case M(PSLLW):
            case M(PSLLD):
            case M(PSLLQ): r = count < (U)w ? a << count : 0; break;
            case M(PSRLW):
            case M(PSRLD):
            case M(PSRLQ): r = count < (U)w ? a >> count : 0; break;
            case M(PSRAW):
            case M(PSRAD): r = sx(a, w / 8) >> (count < (U)w ? count : (U)w - 1); break;
            case M(PADDB):
            case M(PADDW):
            case M(PADDD):
            case M(PADDQ): r = a + b; break;
            case M(PSUBB):
            case M(PSUBW):
            case M(PSUBD):
            case M(PSUBQ): r = a - b; break;
            case M(PMINUB): r = a < b ? a : b; break;
            case M(PMAXUB): r = a > b ? a : b; break;
            default: {
                bool high =
                    m == M(PUNPCKHBW) || m == M(PUNPCKHWD) || m == M(PUNPCKHDQ) || m == M(PUNPCKHQDQ);
                r = (((i / w) & 1) ? y : x) >> ((high ? bits / 2 : 0) + (i / (2 * w)) * w);
                break;
            }
            }
            v |= (Vec)(r & lm) << i;
        }
    }
    vector_write(e, &o[0], v);
}

// The physical x87 stack is indexed by TOP. FXSAVE writes logical ST(i)
// order and an abridged physical tag word.
static int top(Engine *e) {
    return (c.fsw >> 11) & 7;
}
static void set_top(Engine *e, int i) {
    c.fsw = (c.fsw & ~0x3800) | ((i & 7) << 11);
}

static double read_float(Engine *e, U p, int n) {
    Q bits = rd(e, p, n == 4 ? 4 : 8);
    if (n == 4) {
        U u = bits;
        float f;
        memcpy(&f, &u, 4);
        return f;
    }
    if (n == 10) {
        U se = rd(e, p + 8, 2);
        U exp = se & 32767;
        double d = exp == 32767 ? (bits << 1 ? NAN : INFINITY) : ldexp((double)bits, (int)exp - 16383 - 63);
        return se & 32768 ? -d : d;
    }
    double d;
    memcpy(&d, &bits, 8);
    return d;
}

static void write_float(Engine *e, U p, int n, double d) {
    Q bits;
    if (n == 4) {
        float f = d;
        U u;
        memcpy(&u, &f, 4);
        wr(e, p, u, 4);
    } else if (n == 10) {
        int exp = 0;
        double fraction = frexp(fabs(d), &exp);
        bits = !isfinite(d) ? (isnan(d) ? 3ULL << 62 : 1ULL << 63) : (Q)ldexp(fraction, 64);
        U se = d == 0 ? 0 : !isfinite(d) ? 32767 : exp + 16382;
        wr(e, p, bits, 8);
        wr(e, p + 8, se | (signbit(d) ? 32768 : 0), 2);
    } else {
        memcpy(&bits, &d, 8);
        wr(e, p, bits, 8);
    }
}

static void fxstate(Engine *e, U p, bool save) {
    if (save) {
        for (int i = 0; i < 512; i += 8)
            wr(e, p + i, 0, 8);
        wr(e, p, c.fcw, 2);
        wr(e, p + 2, c.fsw, 2);
        wr(e, p + 4, e->tags, 1);
        wr(e, p + 24, e->mxcsr, 4);
        wr(e, p + 28, 0xffff, 4);
    } else {
        c.fcw = rd(e, p, 2);
        c.fsw = rd(e, p + 2, 2);
        e->tags = rd(e, p + 4, 1);
        e->mxcsr = rd(e, p + 24, 4);
    }
    for (int i = 0; i < 8; i++) {
        int j = (top(e) + i) & 7;
        U a = p + 32 + 16 * i, b = p + 160 + 16 * i;
        if (save) {
            write_float(e, a, 10, e->st[j]);
            wr(e, b, e->xmm[i], 8);
            wr(e, b + 8, e->xmm[i] >> 64, 8);
        } else {
            e->st[j] = read_float(e, a, 10);
            e->xmm[i] = rd(e, b, 8) | ((Vec)rd(e, b + 8, 8) << 64);
        }
    }
}

static void x87(Engine *e) {
    U m = z.mnemonic;
    bool mem = o[0].type == ZYDIS_OPERAND_TYPE_MEMORY;
    int t = top(e), i = t, n = o[0].size / 8;
    U p = mem ? ea(e, &o[0], true) : 0;
    if (!mem && o[0].type == ZYDIS_OPERAND_TYPE_REGISTER)
        i = (t + (int)o[0].reg.value - reg(ST0)) & 7;
    double d = e->st[t];
    if (m == M(FXCH)) {
        e->st[t] = e->st[i];
        e->st[i] = d;
        return;
    }
    if (m == M(FLD) || m == M(FILD) || m == M(FLDZ) || m == M(FLD1)) {
        d = m == M(FLDZ)   ? 0
            : m == M(FLD1) ? 1
            : m == M(FILD) ? (double)sx(rd(e, p, n), n)
            : mem          ? read_float(e, p, n)
                           : e->st[i];
        set_top(e, t - 1);
        e->st[top(e)] = d;
        e->tags |= 1 << top(e);
        return;
    }
    if (m == M(FISTP) || m == M(FIST) || m == M(FISTTP)) {
        int rounding = m == M(FISTTP) ? 3 : (c.fcw >> 10) & 3;
        d = rounding == 0 ? nearbyint(d) : rounding == 1 ? floor(d) : rounding == 2 ? ceil(d) : trunc(d);
        Q bound = 1ULL << (8 * n - 1);
        if (!(d >= -(double)bound && d < (double)bound)) {
            c.fsw |= 1;
            wr(e, p, bound, n);
        } else
            wr(e, p, (int64_t)d, n);
    } else if (mem)
        write_float(e, p, n, d);
    else
        e->st[i] = d;
    if (m != M(FST) && m != M(FIST)) {
        e->tags &= ~(1 << t);
        set_top(e, t + 1);
    }
}

static void step(Engine *e) {
    decode(e);
    c.ip += z.length;
    U op = z.opcode, m = z.mnemonic, p;
    Q x, y, v;
    int n = o[0].size / 8, b = z.operand_width / 8, a = z.address_width / 8;
    if (z.opcode_map == ZYDIS_OPCODE_MAP_DEFAULT &&
        ((op >= 164 && op <= 175 && op != 168 && op != 169) || (op >= 108 && op <= 111))) {
        strings(e, op);
        return;
    }
    if (z.meta.category == ZYDIS_CATEGORY_CMOV) {
        y = Y;
        if (cond(e, op))
            SET(y);
        return;
    }
    if (z.meta.category == ZYDIS_CATEGORY_SETCC) {
        SET(cond(e, op));
        return;
    }
    if (z.meta.category == ZYDIS_CATEGORY_COND_BR) {
        bool take;
        if (op >= 224 && op <= 227) {
            if (op != 227)
                put(C, C - 1, a);
            take = (C & mask(a)) != 0;
            if (op == 227)
                take = !take;
            else if (op != 226)
                take &= !!(F & 64) == (op == 225);
        } else
            take = cond(e, op);
        if (take)
            c.ip = (c.ip + X) & mask(b);
        return;
    }
    switch (m) {
    case M(MOV):
    case M(MOVZX): SET(Y); break;
    case M(MOVSXD):
    case M(MOVSX): SET(sx(Y, o[1].size / 8)); break;
    case M(LEA): SET(ea(e, &o[1], false)); break;
    case M(XCHG):
        x = X;
        y = Y;
        SET(y);
        store(e, &o[1], x);
        break;
    case M(PUSH): push(e, X, b); break;
    case M(POP):
        x = pop(e, b);
        SET(x);
        break;
    case M(PUSHFQ):
    case M(PUSHF):
    case M(PUSHFD): push(e, F, b); break;
    case M(POPFQ):
    case M(POPF):
    case M(POPFD): put(F, pop(e, b) | 2, b); break;
    case M(PUSHA):
    case M(PUSHAD):
        x = S;
        for (int i = 0; i < 8; i++)
            push(e, i == 4 ? x : e->gpr[i], b);
        break;
    case M(POPA):
    case M(POPAD):
        for (int i = 7; i >= 0; i--) {
            x = pop(e, b);
            if (i != 4)
                put(e->gpr[i], x, b);
        }
        break;
    case M(LDS):
    case M(LES):
    case M(LSS):
    case M(LGS):
    case M(LFS):
        p = ea(e, &o[1], true);
        if (m == M(LSS))
            e->shadow = true;
        x = rd(e, p, b);
        seg(e, m == M(LDS) ? 3 : m == M(LES) ? 0 : m == M(LSS) ? 2 : m == M(LGS) ? 5 : 4, rd(e, p + b, 2));
        SET(x);
        break;
    case M(AAA):
    case M(AAS):
        x = (A & 15) > 9 || (F & 16);
        if (x)
            ax(A + (m == M(AAA) ? 262 : -262));
        A &= ~240ULL;
        flag(e, 1, x);
        flag(e, 16, x);
        break;
    case M(DAA):
    case M(DAS):
        x = lo(A);
        y = F & 1;
        v = (A & 15) > 9 || (F & 16);
        if (v)
            put(A, A + (m == M(DAA) ? 6 : -6), 1);
        flag(e, 16, v);
        if (x > 153 || y) {
            put(A, A + (m == M(DAA) ? 96 : -96), 1);
            flag(e, 1, 1);
        } else
            flag(e, 1, m == M(DAS) && v && x < 6);
        szp(e, A, 1);
        break;
    case M(AAM):
    case M(AAD):
        x = e->current->bytes[z.length - 1];
        if (m == M(AAM)) {
            if (!x)
                fault(e, "invalid operand");
            ax((lo(A) / x << 8) | (lo(A) % x));
        } else
            ax(lo(hi(A) * x + A));
        szp(e, A, 1);
        break;
    case M(XGETBV):
        if (xcr_fault(c.cr[4], 0, C, 0, A, D))
            fault(e, "invalid operand");
        A = c.xcr0;
        D = c.xcr0 >> 32;
        break;
    case M(XSETBV):
        if (xcr_fault(c.cr[4], 0, C, 1, A, D))
            fault(e, "invalid operand");
        c.xcr0 = ((Q)D << 32) | A;
        break;
    case M(CBW): ax((int8_t)A); break;
    case M(CWDE): A = (U)(int16_t)A; break;
    case M(CWD): put(D, -(A >> 15 & 1), 2); break;
    case M(CDQE): A = (int32_t)A; break;
    case M(CQO): D = -(A >> 63); break;
    case M(CDQ): D = -((U)A >> 31); break;
    case M(BSWAP): SET(n == 8 ? __builtin_bswap64(X) : __builtin_bswap32(X)); break;
    case M(LAHF): ah(F); break;
    case M(SAHF): F = (F & ~213u) | (hi(A) & 213); break;
    case M(XLAT):
        put(A, rd(e, c.s[o[0].mem.segment - reg(ES)].base + ((R + lo(A)) & mask(a)), 1), 1);
        break;
    case M(ADD):
    case M(ADC):
    case M(SUB):
    case M(SBB):
    case M(CMP):
    case M(XADD):
        x = X;
        y = Y;
        v = mathop(e, x, y, n, m == M(SUB) || m == M(SBB) || m == M(CMP),
                   (m == M(ADC) || m == M(SBB)) && (F & 1));
        if (m == M(XADD) && o[0].type == ZYDIS_OPERAND_TYPE_REGISTER) {
            store(e, &o[1], x);
            SET(v);
        } else {
            if (m != M(CMP))
                SET(v);
            if (m == M(XADD))
                store(e, &o[1], x);
        }
        break;
    case M(CMPXCHG):
        x = X;
        if (mathop(e, A, x, n, true, 0))
            put(A, x, n);
        else
            SET(Y);
        break;
    case M(AND):
    case M(OR):
    case M(XOR):
    case M(TEST):
        x = X;
        y = Y;
        v = m == M(OR) ? x | y : m == M(XOR) ? x ^ y : x & y;
        F &= ~2049;
        szp(e, v, n);
        if (m != M(TEST))
            SET(v);
        break;
    case M(INC):
    case M(DEC):
        x = F & 1;
        SET(mathop(e, X, 1, n, m == M(DEC), 0));
        flag(e, 1, x);
        break;
    case M(NOT): SET(~X); break;
    case M(NEG): SET(mathop(e, 0, X, n, 1, 0)); break;
    case M(MUL):
    case M(IMUL): multiply(e, n, m == M(IMUL)); break;
    case M(DIV):
    case M(IDIV): divide(e, n, m == M(IDIV)); break;
    case M(CMPXCHG8B): {
        p = ea(e, &o[0], true);
        Q old = rd(e, p, 8);
        bool eq = old == ((D << 32) | (U)A);
        flag(e, 64, eq);
        if (eq)
            wr(e, p, (C << 32) | (U)R, 8);
        else {
            A = (U)old;
            D = old >> 32;
        }
        break;
    }
    case M(SHL):
    case M(SHR):
    case M(SAR):
    case M(ROL):
    case M(ROR):
    case M(RCL):
    case M(RCR):
    case M(SHLD):
    case M(SHRD): {
        bool dbl = m == M(SHLD) || m == M(SHRD),
             left = m == M(SHL) || m == M(ROL) || m == M(RCL) || m == M(SHLD),
             rot = m == M(ROL) || m == M(ROR) || m == M(RCL) || m == M(RCR);
        int count = val(e, &o[dbl ? 2 : 1]) & (n == 8 ? 63 : 31);
        if (m == M(RCL) || m == M(RCR))
            count %= 8 * n + 1;
        if (!count)
            break;
        Q orig = X;
        v = orig;
        y = dbl ? Y : 0;
        U s = 8 * n - 1;
        while (count--) {
            Q cf = left ? v >> s : v & 1, add = dbl                          ? (left ? y >> s : y & 1)
                                                : m == M(SAR)                ? v >> s
                                                : m == M(RCL) || m == M(RCR) ? F & 1
                                                : rot                        ? cf
                                                                             : 0;
            v = left ? ((v << 1) | add) & mask(n) : (v >> 1) | (add << s);
            y = left ? (y << 1) & mask(n) : y >> 1;
            flag(e, 1, cf);
        }
        flag(e, 2048,
             ((v >> s) ^ (left                            ? F
                          : (m == M(SHR) || m == M(SHRD)) ? orig >> s
                          : m == M(SAR)                   ? v >> s
                                                          : v >> (s - 1))) &
                 1);
        if (!rot)
            szp(e, v, n);
        SET(v);
        break;
    }
    case M(BT):
    case M(BTS):
    case M(BTR):
    case M(BTC): {
        Op target = o[0];
        y = Y;
        if (o[0].type == ZYDIS_OPERAND_TYPE_MEMORY && o[1].type == ZYDIS_OPERAND_TYPE_REGISTER)
            target.mem.disp.value += (sx(y, n) >> (n == 2 ? 4 : n == 4 ? 5 : 6)) * n;
        x = val(e, &target);
        v = 1ULL << (y & (n * 8 - 1));
        flag(e, 1, x & v);
        if (m != M(BT))
            store(e, &target, m == M(BTS) ? x | v : m == M(BTR) ? x & ~v : x ^ v);
        break;
    }
    case M(BSF):
    case M(BSR):
        y = Y;
        flag(e, 64, !y);
        if (y)
            SET(m == M(BSF) ? __builtin_ctzll(y) : 63 - __builtin_clzll(y));
        break;
    case M(TZCNT):
    case M(LZCNT):
        y = Y;
        v = !y ? n * 8 : m == M(TZCNT) ? __builtin_ctzll(y) : __builtin_clzll(y) - (64 - 8 * n);
        flag(e, 1, !y);
        flag(e, 64, !v);
        SET(v);
        break;
    case M(POPCNT):
        y = Y;
        F &= ~0x8d5;
        flag(e, 64, !y);
        SET(__builtin_popcountll(y));
        break;
    case M(CALL):
    case M(JMP): {
        bool far = z.meta.branch_type == ZYDIS_BRANCH_TYPE_FAR;
        if (o[0].type == ZYDIS_OPERAND_TYPE_POINTER) {
            x = o[0].ptr.offset;
            y = o[0].ptr.segment;
        } else if (far) {
            p = ea(e, &o[0], true);
            x = rd(e, p, b);
            y = rd(e, p + b, 2);
        } else {
            x = X;
            if (o[0].type == ZYDIS_OPERAND_TYPE_IMMEDIATE)
                x += c.ip;
            y = 0;
        }
        if (m == M(CALL)) {
            if (far)
                push(e, c.s[1].sel, b);
            push(e, c.ip, b);
        }
        if (far)
            seg(e, 1, y);
        c.ip = x & mask(b);
        break;
    }
    case M(RET):
        c.ip = pop(e, b);
        if (z.meta.branch_type == ZYDIS_BRANCH_TYPE_FAR)
            seg(e, 1, pop(e, b));
        if (z.operand_count_visible)
            put(S, S + X, stack(e));
        break;
    case M(IRET):
    case M(IRETD):
        c.ip = pop(e, b);
        seg(e, 1, pop(e, b));
        put(F, pop(e, b) | 2, b);
        break;
    case M(INT): interrupt(e, X); break;
    case M(INT3): interrupt(e, 3); break;
    case M(INTO):
        if (F & 2048)
            interrupt(e, 4);
        break;
    case M(ENTER):
        push(e, P, b);
        x = S;
        y = Y & 31;
        if (y) {
            for (U i = 1; i < y; i++)
                push(e, rd(e, c.s[2].base + ((P - i * b) & mask(stack(e))), b), b);
            push(e, x, b);
        }
        put(P, x, b);
        put(S, S - X, stack(e));
        break;
    case M(LEAVE):
        put(S, P, stack(e));
        put(P, pop(e, b), b);
        break;
    case M(CLC):
    case M(STC):
    case M(CLI):
    case M(STI):
    case M(CLD):
    case M(STD):
        if (m == M(STI) && !(F & 512))
            e->shadow = true;
        flag(e, op < 250 ? 1 : op < 252 ? 512 : 1024, op & 1);
        break;
    case M(CMC): F ^= 1; break;
    case M(LGDT):
    case M(LIDT):
        p = ea(e, &o[0], true);
        x = rd(e, p, 2);
        y = rd(e, p + 2, b == 2 ? 3 : 4);
        if (m == M(LGDT)) {
            c.gdt = y;
            c.gl = x;
        } else {
            c.idt = y;
            c.il = x;
        }
        break;
    case M(SGDT):
    case M(SIDT):
        p = ea(e, &o[0], true);
        wr(e, p, m == M(SGDT) ? c.gl : c.il, 2);
        wr(e, p + 2, m == M(SGDT) ? c.gdt : c.idt, b == 8 ? 8 : 4);
        break;
    case M(LLDT):
    case M(LTR): seg(e, m == M(LTR) ? 7 : 6, X); break;
    case M(STR):
    case M(SLDT): SET(c.s[m == M(STR) ? 7 : 6].sel); break;
    case M(SMSW): SET(c.cr[0]); break;
    case M(LMSW): c.cr[0] = (c.cr[0] & ~14u) | (X & 15); break;
    case M(CLTS): c.cr[0] &= ~8; break;
    case M(BOUND): {
        p = ea(e, &o[1], true);
        int64_t idx = sx(X, n);
        if (idx < sx(rd(e, p, n), n) || idx > sx(rd(e, p + n, n), n)) {
            c.ip = e->start;
            interrupt(e, 5);
        }
        break;
    }
    case M(LAR):
    case M(LSL):
    case M(VERR):
    case M(VERW): {
        bool verify = m == M(VERR) || m == M(VERW);
        U sel = word(verify ? X : Y);
        Q desc = 0;
        bool valid = descriptor(e, sel, &desc);
        U access = (desc >> 40) & 255, type = access & 15;
        if (!(access & 16)) {
            valid &= !verify && !!(((m == M(LAR) ? 0x1a3e : 0xa0e) >> type) & 1);
        } else if (verify) {
            valid &= m == M(VERW) ? (type & 10) == 2 : !(type & 8) || (type & 2);
        }
        if ((access & 28) != 28)
            valid &= (sel & 3) <= ((access >> 5) & 3);
        if (valid && !verify)
            SET(m == M(LAR) ? (desc >> 32) & 0xf0ff00 : limit(desc));
        flag(e, 64, valid);
        break;
    }
    case M(RDMSR):
    case M(WRMSR): {
        bool write = m == M(WRMSR);
        Q t = (D << 32) | (U)A;
        if (write) {
            if (C == 0xc0000080) {
                c.efer = t;
                update_lma(e);
            }
            if (C == 0x1b)
                c.apic = t;
            if (e->bus->wrmsr)
                e->bus->wrmsr(e->opaque, C, t);
        } else {
            t = e->bus->rdmsr ? e->bus->rdmsr(e->opaque, C) : 0;
            if (C == 0xc0000080)
                t = c.efer;
            if (C == 0x1b)
                t = c.apic;
            A = (U)t;
            D = t >> 32;
        }
        break;
    }
    case M(CPUID): {
        U r[4] = {0};
        if (e->bus->cpuid)
            e->bus->cpuid(e->opaque, A, C, r);
        if (A == 1)
            r[2] = (r[2] & ~(1u << 27)) | ((c.cr[4] & (1u << 18)) << 9);
        if (A == 13 && !C && r[0])
            xstate_cpuid(0, c.xcr0, r);
        A = r[0];
        R = r[1];
        C = r[2];
        D = r[3];
        break;
    }
    case M(RDTSC):
    case M(RDTSCP):
        e->tsc += 100000;
        x = e->tsc + e->stats.steps * 100;
        A = (U)x;
        D = x >> 32;
        if (m == M(RDTSCP))
            C = 0;
        break;
    case M(IN): SET(port_in(e, Y, n)); break;
    case M(OUT): port_out(e, X, o[1].size / 8, Y); break;
    case M(FNINIT):
        c.fcw = 0x37f;
        c.fsw = 0;
        e->tags = 0;
        break;
    case M(FNSTCW): SET(c.fcw); break;
    case M(FLDCW): c.fcw = X; break;
    case M(FNSTSW): SET(c.fsw); break;
    case M(FNCLEX): c.fsw &= 0x7f00; break;
    case M(EMMS): e->tags = 0; break;
    case M(FILD):
    case M(FISTP):
    case M(FIST):
    case M(FISTTP):
    case M(FLD):
    case M(FSTP):
    case M(FST):
    case M(FXCH):
    case M(FLDZ):
    case M(FLD1): x87(e); break;
    case M(FXSAVE):
    case M(FXRSTOR): fxstate(e, ea(e, &o[0], true), m == M(FXSAVE)); break;
    case M(LDMXCSR): e->mxcsr = X; break;
    case M(STMXCSR): SET(e->mxcsr); break;
    case M(HLT): {
        int irq = e->bus->poll_irq ? e->bus->poll_irq(e->opaque, true) : -1;
        if (stopped(e) || !(F & 512) || !e->bus->poll_irq)
            longjmp(e->exit, BM_FW_STOPPED);
        // A platform can advance time on each halted poll. If should_stop is
        // provided (interactive VMM), wait until an IRQ arrives or stop is
        // requested; otherwise bound headless unit-test waits.
        for (int retry = 0; irq < 0 && (e->bus->should_stop || retry < 100); retry++) {
            nanosleep(&(struct timespec){.tv_nsec = 1000000}, NULL);
            irq = e->bus->poll_irq(e->opaque, true);
            if (stopped(e))
                longjmp(e->exit, BM_FW_STOPPED);
        }
        if (irq < 0)
            longjmp(e->exit, BM_FW_STOPPED);
        interrupt(e, irq);
        break;
    }
    case M(NOP):
    case M(PAUSE):
    case M(INVD):
    case M(CLFLUSH):
    case M(CLFLUSHOPT):
    case M(WBINVD):
    case M(INVLPG):
    case M(MFENCE):
    case M(LFENCE):
    case M(SFENCE):
    case M(FWAIT):
    case M(ENDBR32):
    case M(ENDBR64):
    case M(PREFETCH):
    case M(PREFETCHIT0):
    case M(PREFETCHIT1):
    case M(PREFETCHNTA):
    case M(PREFETCHT0):
    case M(PREFETCHT1):
    case M(PREFETCHT2):
    case M(PREFETCHW):
    case M(PREFETCHWT1): break;
    default:
        if (z.operand_count_visible >= 2 && ((o[0].type == ZYDIS_OPERAND_TYPE_REGISTER &&
                                              o[0].reg.value >= reg(MM0) && o[0].reg.value <= reg(XMM15)) ||
                                             (o[1].type == ZYDIS_OPERAND_TYPE_REGISTER &&
                                              o[1].reg.value >= reg(MM0) && o[1].reg.value <= reg(XMM15)) ||
                                             m == M(MOVNTI)))
            simd(e);
        else
            fault(e, "unimplemented");
    }
}

static int execute(Engine *e, Q max_steps) {
    int status = setjmp(e->exit);
    if (status) {
        if (status == BM_FW_FAULT)
            c.ip = e->start;
        return status;
    }
    while (e->stats.steps < max_steps) {
        if (stopped(e))
            return BM_FW_STOPPED;
        e->current = NULL;
        e->start = c.ip;
        e->linear = c.s[1].base + c.ip;
        e->cs = c.s[1].sel;
        if ((F & 512) && !e->shadow && e->bus->poll_irq) {
            int irq = e->bus->poll_irq(e->opaque, false);
            if (irq >= 0) {
                interrupt(e, irq);
                e->start = c.ip;
                e->linear = c.s[1].base + c.ip;
                e->cs = c.s[1].sel;
            }
        }
        e->shadow = false;
        ++e->stats.steps;
        step(e);
#ifdef BM_FW_EXEC_TEST_X64
        if (e->long_code)
            continue;
#endif
        if ((c.cr[0] & 0x80000001u) == 0x80000001u && (c.efer & 0x400) && (c.s[1].attr & 0x2000)) {
            e->stats.handoff_rip = c.ip;
            return BM_FW_HANDOFF_LONG64;
        }
    }
    return stopped(e) ? BM_FW_STOPPED : BM_FW_MAX_STEPS;
}

static int run(B *ram, Q top_gpa, const BmFwExecOps *ops, void *opaque, BmBiosCpu *out_cpu, Q max_steps,
               BmFwExecStats *stats, const BmBiosCpu *resume) {
    if (stats)
        *stats = (BmFwExecStats){0};
    if (!ram || !ops || !out_cpu) {
        if (stats)
            snprintf(stats->fault_reason, sizeof stats->fault_reason, "invalid argument");
        return BM_FW_FAULT;
    }
    Engine *e = calloc(1, sizeof *e);
    if (!e) {
        if (stats)
            snprintf(stats->fault_reason, sizeof stats->fault_reason, "engine allocation failed");
        return BM_FW_FAULT;
    }
    e->ram = ram;
    e->low = bm_low(top_gpa);
    e->high = bm_high(top_gpa);
    e->bus = ops;
    e->opaque = opaque;
    c = (BmBiosCpu){.ip = 0xfff0,
                    .dr = {[6] = 0xffff0ff0, [7] = 0x400},
                    .f = 2,
                    .cr = {0x60000010},
                    .il = 0x3ff,
                    .gl = 0xffff,
                    .fcw = 0x37f,
                    .xcr0 = 1,
                    .apic = 0xfee00900};
    D = 0x600;
    for (int i = 0; i < 8; i++)
        c.s[i] = (BiosSegment){0, 0xffff, 0, i == 6 ? 0x82 : i == 7 ? 0x8b : 0x93};
    c.s[1] = (BiosSegment){0xffff0000, 0xffff, 0xf000, 0x9b};
    e->mxcsr = 0x1f80;
    for (int i = 0; i < 4; i++)
        ZydisDecoderInit(&e->dec[i], i & 1 ? ZYDIS_MACHINE_MODE_LEGACY_32 : ZYDIS_MACHINE_MODE_LEGACY_16,
                         i & 2 ? ZYDIS_STACK_WIDTH_32 : ZYDIS_STACK_WIDTH_16);
#ifdef BM_FW_EXEC_TEST_X64
    if (resume) {
        c = *resume;
        for (int i = 0; i < 8; i++)
            e->gpr[i] = c.r[i];
        ZydisDecoderInit(&e->long_dec, ZYDIS_MACHINE_MODE_LONG_64, ZYDIS_STACK_WIDTH_64);
        e->long_code = true;
    }
#else
    (void)resume;
#endif
    int rc = execute(e, max_steps);
    for (int i = 0; i < 8; i++)
        c.r[i] = e->gpr[i];
    *out_cpu = c;
    if (stats)
        *stats = e->stats;
    free(e);
    return rc;
}

#ifndef BM_FW_EXEC_TEST_X64
int bm_fw_exec_run_stats(B *ram, Q ram_top, const BmFwExecOps *ops, void *opaque, BmBiosCpu *out_cpu,
                         Q max_steps, BmFwExecStats *stats) {
    return run(ram, ram_top, ops, opaque, out_cpu, max_steps, stats, NULL);
}

int bm_fw_exec_run(B *ram, Q ram_top, const BmFwExecOps *ops, void *opaque, BmBiosCpu *out_cpu,
                   Q max_steps) {
    return bm_fw_exec_run_stats(ram, ram_top, ops, opaque, out_cpu, max_steps, NULL);
}

#else
// The staged X64 OVMF enters long mode in its reset vector. Only the live
// test continues into its low-4-GiB identity-mapped SEC and PEI modules.
int bm_fw_test_continue(B *ram, Q ram_top, const BmFwExecOps *ops, void *opaque, BmBiosCpu *cpu,
                        Q max_steps, BmFwExecStats *stats) {
    return run(ram, ram_top, ops, opaque, cpu, max_steps, stats, cpu);
}
#endif
