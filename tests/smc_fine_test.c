// Link real translator and monitor SMC paths, without booting a guest.
#include <assert.h>
#include "../vendor_hh/CEngine/translate.c"

#define KBASE 0xffff800000000000ULL
#define HIGH (13ULL << 30)
#define TARGET 0x10000ULL
#define WRITER 0x20000ULL
#define SECOND 0x31000ULL
#define PRIV(off) ((void *)(cfg.priv + (off)))
#define RAM(gpa) ((void *)ram_at(gpa))
static EngineCtx *c;
static u32 *smc_gate;
static u64 *smc_stats;
static u16 *smc_code_lines;
static u8 *page_info;
static unsigned resets;
static u64 vector_regs[32][2];
static BlockEntry writer_block;
static struct { u64 smc_single_arm; u32 smc_busy_retries; } local_cpu, *me = &local_cpu;
static void mon_fp_save_all(void *buf) { memcpy(buf, vector_regs, sizeof vector_regs); }
static void reset_all_return_stacks(void) { ++resets; }
static bool canonical(u64 va) { return (u64)((i64)(va << 16) >> 16) == va; }
static bool is_direct(u64 pa) { return page_info[pa >> 12] & PI_DIRECT; }
static bool in_code_cache(u64 addr, u32 size) {
    return addr >= PRIV_VA + OFF_CC && addr + size <= PRIV_VA + OFF_CC + CC_SIZE;
}
#define smp (c->vcpu_count > 1)
static bool bulk_rep;
static bool in_rep_stub(u64 pc) { return bulk_rep && pc == c->elr; }
static bool in_t2_code_region(u64 pc) { return false; }
static BlockEntry *find_block(u64 pc) {
    assert(pc == (bulk_rep ? c->x[R_LR] - 4 : c->elr));
    return &writer_block;
}
typedef struct { bool ok; u64 gpa; } Walk;
static u64 physical(u64 va) {
    u64 off = va - KBASE;
    if ((off & ~4095ULL) == TARGET + 4096) return SECOND + (off & 4095);
    return off;
}
static Walk x86_walk(u64 cr3, u64 va, u32 access, bool ad) {
    assert(cr3 == 4096 && ((access == 16 && !ad) || (access == 2 && ad)));
    u64 pa = physical(va);
    return (Walk){is_ram(pa), pa};
}
static void hostcall(u64 code) {
    assert(code == HC_SMC && c->req_a[1] == KILL_STORE && *smc_gate == ~0u);
    assert(c->req_a[2] && c->req_a[2] <= 32);
    if (c->req_a[2] <= 16 && c->req_a[3] != ~0U)
        c->req_r[0] = tr_smc_around_writer(c->req_a[0], c->req_a[2], c->req_a[3], c->req_a[4]);
    else
        tr_invalidate_frame_ex(c->req_a[0], KILL_STORE, c->req_a[2], c->req_a[3]);
}
#include "smc_monitor.inc"

static HostBlock *translate_at(u64 pa) {
    u64 va = KBASE + pa;
    // A terminating near jump. The translator may keep decoder lookahead.
    memcpy(ram_at(pa), "\xe9\xfb\x1f\0\0", 5);
    TrResult r = tr_translate(0, 4096, 0, false, va, false);
    assert(r.arm && !r.unprotected && !r.fetch_fault_va);
    HostBlock *b = block_at(cc_host(r.arm) - cc_base);
    assert(b && !b->dead && b->frame[0] == (pa & ~4095ULL));
    return b;
}
static void use_writer(HostBlock *hb) {
    writer_block.arm_off = hb->entry_word;
    writer_block.rip = hb->rip;
}
static bool attempt(u32 word, u64 address, u64 far, bool *retry) {
    c->elr = (u64)&word;
    c->x[1] = address;
    u64 old_pc = c->elr;
    bool ok = smc_emulate_store(far, physical(far), writer_block.rip, retry);
    assert(c->elr == old_pc + (ok && !*retry && !me->smc_busy_retries ? 4 : 0));
    return ok;
}
static void store_at(u32 word, u64 off, unsigned killed, bool second_far) {
    u64 address = KBASE + off, far = second_far ? (address | 4095) + 1 : address;
    u64 before = smc_kills(), bucket = smc_stats[killed != 0];
    unsigned rs = resets;
    bool retry = false;
    assert(attempt(word, address, far, &retry) && !retry);
    assert(!*smc_gate && smc_kills() - before == killed);
    assert(smc_stats[killed != 0] == bucket + 1 && resets == rs + !!killed);
    assert(page_info[physical(far) >> 12] & PI_CODE);
}
static void check_masks(void) {
    // Compare all unaligned positions and both 64-bit halves to a byte oracle.
    for (unsigned off = 0; off < 4096; ++off) {
        u64 m[2] = {0};
        for (unsigned n = 1; n <= 32 && off+n <= 4096; ++n) {
            unsigned line = (off + n - 1) >> 5;
            m[line >> 6] |= 1ULL << (line & 63);
            assert(m[0] == smc_half_mask(0, off, n) && m[1] == smc_half_mask(1, off, n));
        }
    }
}
// Reproduce a publication between a failed gate acquisition and retry.
static pthread_barrier_t publication;
static void *publish_peer(void *unused) {
    tr_set_walk_mode(0);
    smc_enter(smc_gate);
    pthread_barrier_wait(&publication);
    pthread_barrier_wait(&publication);
    HostBlock *peer = translate_at(TARGET + 1792);
    __atomic_fetch_sub(smc_gate, 1, __ATOMIC_SEQ_CST);
    return peer;
}

int main(void) {
    check_masks();
    TrConfig tc = {.priv = calloc(1, PRIV_SIZE), .ram_size = HIGH + (2U << 20),
                   .precise_flags = true, .stub_lookup = PRIV_VA + OFF_STUBS};
    tc.ram = mmap(NULL, tc.ram_size, PROT_READ | PROT_WRITE, MAP_ANONYMOUS | MAP_PRIVATE, -1, 0);
    assert(tc.priv && tc.ram != MAP_FAILED);
    page_info = tc.priv + OFF_PAGEINFO;
    memset(page_info, PI_RAM | PI_CODE, tc.ram_size >> 12);
    *(u64 *)(tc.ram + 4096 + 256*8) = 8192 | 7;
    *(u64 *)(tc.ram + 8192) = 12288 | 7;
    *(u64 *)(tc.ram + 12288) = 0x87;
    *(u64 *)(tc.ram + 8192 + 13*8) = HIGH | 0x87;
    c = (void *)(tc.priv + OFF_CTX);
    c->vcpu_count = 8;
    c->cr3 = 4096;
    tr_init(&tc);
    tr_set_walk_mode(0);
    smc_gate = PRIV(OFF_SMC_GATE);
    smc_stats = PRIV(OFF_SMC_STATS);
    smc_code_lines = PRIV(OFF_SMC_LINES);
    HostBlock *writer = translate_at(WRITER);
    use_writer(writer);
    HostBlock *a = translate_at(TARGET + 16), *b = translate_at(TARGET + 32);
    HostBlock *d = translate_at(TARGET + 128), *e = translate_at(TARGET + 2048);
    const u32 strx = 0xf9000020, strw = 0xb9000020;
    c->x[0] = 0x1122334455667788ULL;
    u64 calls = c->stat_smc;
    store_at(strx, TARGET + 80, 0, false); // same coarse lane, clear fine bit
    assert(c->stat_smc == calls);
    store_at(strw, TARGET + 48, 0, false); // same fine bit, disjoint bytes
    assert(c->stat_smc == calls + 1 && !a->dead && !b->dead && !d->dead && !e->dead);
    puts("PASS mixed page, fine miss and exact false positive");
    store_at(strx, TARGET + 129, 1, false);
    assert(!a->dead && !b->dead && d->dead && !e->dead);
    assert(!smc_may_overlap(TARGET >> 12, 128, 8));
    puts("PASS 1 of 4 retired, survivor masks rebuilt");
    // A jump at 16 reads through byte 30. Place a real instruction at 31.
    HostBlock *left = translate_at(TARGET + 29);
    store_at(strx, TARGET + 31, 2, false);
    assert(left->dead && b->dead && !a->dead && !e->dead);
    assert(!memcmp(ram_at(TARGET+31), &c->x[0], 8));
    puts("PASS misaligned STR across 32-byte boundary");
    HostBlock *last = translate_at(TARGET + 4091), *next = translate_at(SECOND);
    HostBlock *other = translate_at(SECOND + 256);
    bool retry = false;
    page_info[SECOND >> 12] |= PI_PT;
    assert(!attempt(strw, KBASE + TARGET + 4094, KBASE + TARGET + 4094, &retry));
    assert(!last->dead && !next->dead && !*smc_gate);
    page_info[SECOND >> 12] &= ~PI_PT;
    store_at(strw, TARGET + 4094, 2, true);
    assert(last->dead && next->dead && !other->dead && !e->dead);
    assert(!memcmp(ram_at(TARGET+4094), &c->x[0], 2));
    assert(!memcmp(ram_at(SECOND), (u8 *)&c->x[0]+2, 2));
    puts("PASS split store, second-page FAR, noncontiguous frames and failed preflight");
    memset(vector_regs[0], 0xab, 16);
    memset(vector_regs[2], 0xcd, 16);
    HostBlock *q = translate_at(TARGET + 2064);
    store_at(0x3d800020, TARGET + 2047, 1, false); // STR Q0,[X1]
    assert(e->dead && !q->dead && !memcmp(ram_at(TARGET+2047), vector_regs[0], 16));
    HostBlock *q2 = translate_at(TARGET + 2090);
    store_at(0xad000820, TARGET + 2063, 2, false); // STP Q0,Q2,[X1]
    assert(q->dead && q2->dead && !a->dead);
    assert(!memcmp(ram_at(TARGET+2063), vector_regs[0], 16));
    assert(!memcmp(ram_at(TARGET+2079), vector_regs[2], 16));
    c->x[2] = 123;
    store_at(0xa8810820, TARGET + 512, 0, false); // STP X0,X2,[X1],#16
    assert(c->x[1] == KBASE + TARGET + 528 && *(u64 *)ram_at(TARGET+520) == 123);
    puts("PASS SIMD 16/32 and GPR pair writeback");
    HostBlock *high = translate_at(HIGH + 32);
    HostBlock *keep = translate_at(HIGH + 192);
    assert(smc_may_overlap(HIGH >> 12, 32, 4));
    store_at(strw, HIGH + 33, 1, false);
    assert(high->dead && !keep->dead);
    puts("PASS 13 GiB physical frame without fine table");
    use_writer(a);
    HostBlock *victim = translate_at(TARGET + 1024);
    store_at(strw, TARGET + 1025, 1, false);
    assert(victim->dead && !a->dead && smc_stats[5] == 1);
    assert(attempt(strw, KBASE+TARGET+16, KBASE+TARGET+16, &retry) && retry);
    assert(!a->dead && !*smc_gate);
    smc_enter(smc_gate);
    retry = false;
    for (unsigned i = 0; i < 2; ++i) {
        assert(attempt(strw, KBASE+TARGET+16, KBASE+TARGET+16, &retry));
        assert(me->smc_busy_retries == i+1 && !retry && !a->dead);
    }
    assert(!attempt(strw, KBASE+TARGET+16, KBASE+TARGET+16, &retry));
    assert(*smc_gate == 1 && !a->dead);
    __atomic_fetch_sub(smc_gate, 1, __ATOMIC_SEQ_CST);
    assert(!attempt(0xc8007c20, KBASE+TARGET+16, KBASE+TARGET+16, &retry)); // STXR
    puts("PASS same-page writer, self overlap, bounded busy gate and exclusive rejection");
    TrResult one = tr_translate(0, 4096, 0, false, a->rip, true);
    assert(one.arm);
    HostBlock *once = block_at(cc_host(one.arm) - cc_base);
    assert(!once->registered);
    use_writer(once);
    me->smc_single_arm = one.arm;
    HostBlock *spare = translate_at(TARGET + 768);
    store_at(strw, TARGET + 16, 2, false);
    assert(a->dead && once->dead && !spare->dead);
    me->smc_single_arm = 0;
    puts("PASS protected one-instruction retry retires both overlapping entries");
    use_writer(writer);
    HostBlock *tail = translate_at(TARGET + 4080);
    HostBlock *head = translate_at(SECOND + 8);
    store_at(0xad000820, TARGET + 4081, 2, false);
    assert(tail->dead && head->dead && !spare->dead && !other->dead);
    assert(!memcmp(ram_at(TARGET + 4081), vector_regs[0], 15));
    assert(*ram_at(SECOND) == 0xab && !memcmp(ram_at(SECOND+1), vector_regs[2], 16));
    tail = translate_at(0x40ffb);
    head = translate_at(0x41000);
    assert(tr_invalidate_frame_ex(0x40ffe, KILL_STORE, 4, ~0U) == 2);
    assert(tail->dead && head->dead);
    puts("PASS split SIMD pair with first-page FAR and contiguous physical range");
    for (unsigned i = 0; i < 32; ++i) {
        HostBlock *hot = translate_at(TARGET + 256);
        store_at(strw, TARGET + 256, 1, false);
        assert(hot->dead && !spare->dead);
    }
    puts("PASS 32 repeated overlaps preserve disjoint code and write protection");
    bulk_rep = true;
    c->x[R_LR] = 0x1234;
    HostBlock *rep_victim = translate_at(TARGET + 1536);
    store_at(0xa9000820, TARGET + 1533, 1, false);
    assert(rep_victim->dead && !writer->dead);
    bulk_rep = false;
    puts("PASS REP pair uses its caller as writer");
    pthread_t thread;
    assert(!pthread_barrier_init(&publication, NULL, 2));
    assert(!pthread_create(&thread, NULL, publish_peer, NULL));
    pthread_barrier_wait(&publication);
    u64 ea = KBASE + TARGET + 1792;
    assert(attempt(strw, ea, ea, &retry) && me->smc_busy_retries && !retry);
    assert(*ram_at(TARGET + 1792) == 0);
    pthread_barrier_wait(&publication);
    void *result;
    assert(!pthread_join(thread, &result));
    pthread_barrier_destroy(&publication);
    HostBlock *peer = result;
    assert(!peer->dead);
    store_at(strw, TARGET + 1792, 1, false);
    assert(peer->dead && !writer->dead && !spare->dead);
    puts("PASS peer publication before retry is observed and invalidated");
}
