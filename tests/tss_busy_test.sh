#!/bin/sh
set -eu
cd /ws
{
cat <<'C'
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
typedef uint64_t u64;
typedef uint32_t u32;
typedef uint8_t u8;
static struct { u64 cr3,gdtr_base; } cpu,*c=&cpu;
static u8 ram[8192];
typedef struct {bool ok; u64 gpa;} Walk;
static Walk x86_walk(u64 cr3,u64 va,u32 access,bool update) {
    assert(!cr3 && access==2 && update);
    return (Walk){true,va};
}
#define is_ram(gpa) ((gpa)<sizeof ram)
#define RAM(gpa) (ram+(gpa))
C
sed -n '/^static bool mark_tss_busy(/,/^}/p' vendor_hh/Monitor/monitor.c
cat <<'C'
int main(void) {
    cpu.gdtr_base=4096-5-64;
    for (int cycle=0;cycle<3;cycle++) {
        ram[4096]=0x89;
        assert(mark_tss_busy(64,0x89ULL<<40));
        assert(ram[4096]==0x8b && !ram[4095] && !ram[4097]);
    }
    puts("LTR busy bit PASS");
}
C
} >/tmp/tss.c
clang -Wall -Wextra -Werror /tmp/tss.c -o /tmp/tss
/tmp/tss
