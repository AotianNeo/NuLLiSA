#!/bin/bash
# Exercise the monitor's actual flood predicates on synthetic mirror pages.
set -euo pipefail
cd /ws
tmp=$(mktemp -d)

cat >"$tmp/test.c" <<'C'
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
typedef uint64_t u64;
typedef uint32_t u32;
typedef struct {u32 level, writes, view; u64 *parent;} ShadowDesc;
static ShadowDesc desc[2];
static u64 pages[2][512];
static u64 *pool_page(u32 i) {assert(i<2); return pages[i];}
#define PTE_X_MARK (1ULL << 55)
static struct {bool keeper;} views[1];
static struct {
 bool keeper_inactive_guard, profile_mmu_observations;
 u64 stat_keeper_inactive_suppressed, stat_keeper_inactive_threshold_fallbacks;
 u64 stat_mmu_flood_decisions[6];
} context, *c=&context;
C
sed -n '/^#define PT_FLOOD_WRITES /,/^#define X_ARCH_UPPER /{ /^#define X_ARCH_UPPER /!p; }' vendor_hh/Monitor/monitor.c >>"$tmp/test.c"
cat >>"$tmp/test.c" <<'C'
int main(void) {
 ShadowDesc *d=&desc[1];
 d->parent=pages[0];
 for(d->level=1;d->level<4;d->level++) {
  d->writes=0;
  for(u32 i=0;i<PT_FLOOD_WRITES;i++)assert(!pt_flood_decision(d,true));
  assert(pt_flood_decision(d,true)==(d->level<3));
  d->writes=PT_FLOOD_WRITES;
  assert(pt_flood_decision(d,false)==(d->level<3));
  pages[1][511]=1;
  d->writes=0;
  for(u32 i=0;i<512;i++)assert(!pt_flood_decision(d,i%2));
  assert(pt_flood_decision(d,false)==(d->level<3));
  pages[1][511]=0;
 }
 d->level=0;
 for(int i=0;i<512;i++) {
  d->writes=PT_FLOOD_WRITES-2;
  pages[1][i]=PTE_X_MARK;
  assert(!pt_flood_decision(d,false));
  assert(!pt_flood_decision(d,true));
  assert(!pt_flood_decision(d,true));
  assert(d->writes==65);
  d->writes=512;
  assert(pt_flood_decision(d,true));
  pages[1][i]=0;
  d->writes=0;
 }
 assert(pt_flood_decision(d,true));
 d->writes=0;
 for(u32 i=0;i<PT_FLOOD_WRITES;i++)assert(!pt_flood_decision(d,false));
 assert(pt_flood_decision(d,false));
 for(int i=0;i<102;i++)pages[1][i]=PTE_X_MARK;
 d->writes=512;
 for(int i=0;i<2048;i++)assert(!pt_flood_decision(d,i%2));
 for(int i=2;i<102;i++)pages[1][i]=0;
 d->writes=512;
 assert(pt_flood_decision(d,false));
 d->parent=0;
 assert(!pt_flood_decision(d,true));
 return 0;
}
C
clang -std=c11 -Wall -Wextra -Werror -O2 "$tmp/test.c" -o "$tmp/test"
"$tmp/test"
echo 'SUITE monitor_flood PASS'
