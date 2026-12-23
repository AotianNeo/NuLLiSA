set -eu
cd "$(dirname "$0")"
zig cc -target x86_64-windows-gnu -O2 -s -mavx2 -mfma -mbmi -mbmi2 -mf16c -mlzcnt -mmovbe -mxsave -maes -mpclmul -lpowrprof live.c live.S vectors.c -o ../../build/wave2b/win_avx2_probe.exe
