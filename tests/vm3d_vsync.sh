set -eu
cd /ws
clang -O2 -march=armv8.5-a+crc -ffixed-x18 -pthread -D_GNU_SOURCE -Ivmm/linux_compat -Ivendor_hh/CEngine/include -Ivendor_hh/CEngine -Ivendor_hh/CEngine/third_party/{zydis,box64} -Ivmm -Ikmod -include vmm/linux_compat/linux_pthread_compat.h -DZYDIS_STATIC_BUILD -DZYCORE_STATIC_BUILD -Wno-format tests/vm3d_vsync.c /out/vmm_obj/{emit_*,x86_decode,z_*,tier2,aot_cache,tr_profile,latency}.o -lm -o /tmp/storm
timeout 90 /tmp/storm
SERIAL=1 timeout 90 /tmp/storm
