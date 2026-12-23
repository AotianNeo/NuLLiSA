#!/bin/sh
# Exercise the actual monitor cases with eight separate CPU contexts.
set -eu
cd /ws
python3 - <<'PY'
from pathlib import Path
m = Path('vendor_hh/Monitor/monitor.c').read_text()
_, read, write = m.split('case MSR_TSC_AUX:')
read, write = [s.split('case MSR_KGS:')[0] for s in (read, write)]
rdtscp = m.split('if (n == SVC_RDTSCP)')[1].split('break;')[0]
Path('/tmp/aux.c').write_text('''
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
typedef uint32_t u32;
typedef uint64_t u64;
static struct { u32 tsc_aux; u64 x[3]; } cpus[8], *c;
static bool read_aux(u64 *v) {''' + read + '''}
static bool write_aux(u64 v) {''' + write + '''}
static void rdtscp_aux(void) {''' + rdtscp + '''}
int main(void) {
    for (int i=0; i<8; i++) {
        c = &cpus[i];
        assert(write_aux(0x80000000u+i));
    }
    for (int i=7; i>=0; i--) {
        c = &cpus[i];
        u64 v;
        assert(!write_aux(1ULL<<32));
        assert(read_aux(&v) && v==0x80000000u+i);
        c->x[1]=UINT64_MAX;
        rdtscp_aux();
        assert(c->x[1]==v);
    }
    puts("TSC_AUX monitor isolation and RDTSCP PASS");
}
''')
PY
clang -Wall -Wextra -Werror /tmp/aux.c -o /tmp/aux
/tmp/aux
