#!/bin/sh
# Exercise the production decoder and VRAM bounds with a synthetic register file.
set -eu
cd /ws
{
cat <<'C'
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <stdatomic.h>
#include <pthread.h>
typedef uint64_t u64;
typedef int64_t i64;
typedef uint32_t u32;
typedef uint8_t u8;
static struct {u64 x[32];} regs, *c=&regs;
static u64 vectors[32][2];
#define mon_fp_save_all(dst) memcpy(dst,vectors,sizeof vectors)
#define canonical(a) ((a)<0x800000000000ULL)
static pthread_mutex_t g_mem_lock=PTHREAD_MUTEX_INITIALIZER;
static _Atomic u64 g_bar1_gpa=0xe8000000;
static u8 g_bar2[32];
static u64 g_bar2_len=sizeof g_bar2,g_bar2_writes;
#define bm_svga3_pt_active() true
C
sed -n '/^static bool decode_pt_wide_store(/,/^}/p' vendor_hh/Monitor/monitor.c
sed -n '/^bool bm_svga3_pt_store(/,/^}/p' vmm/bm_svga3_pt.c
cat <<'C'
int main(void) {
    u8 buf[32];
    u32 n,rn;
    u64 ea;
    bool wb;
    i64 delta;
    c->x[1]=4096;
    vectors[0][0]=123;
    vectors[0][1]=456;
    assert(decode_pt_wide_store(0x3d800020,4096,buf,&n,&ea,&rn,&wb,&delta,NULL));
    assert(n==16 && ea==4096 && !wb);
    c->x[1]=4112;
    assert(decode_pt_wide_store(0x3c9f0020,4096,buf,&n,&ea,&rn,&wb,&delta,NULL));
    assert(n==16 && ea==4096 && !wb);
    assert(bm_svga3_pt_store(g_bar1_gpa+16,buf,n));
    assert(!memcmp(g_bar2+16,vectors[0],16));
    assert(!bm_svga3_pt_store(g_bar1_gpa+17,buf,n));
    assert(!bm_svga3_pt_store(0xfec00000,buf,n));
    assert(!decode_pt_wide_store(0x3dc00020,4096,buf,&n,&ea,&rn,&wb,&delta,NULL));
    puts("wide store PASS");
}
C
} >/tmp/mmio.c
clang -Wall -Wextra -Werror -Wno-pointer-bool-conversion /tmp/mmio.c -o /tmp/mmio
/tmp/mmio
