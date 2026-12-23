set -eu
cd /ws/tests/avx2_bmi2_test
flags="-O2 -ffreestanding -mavx2 -mfma -mbmi -mbmi2 -mf16c -mlzcnt -mmovbe -maes -mpclmul"
sed -e 's/\.word 1,0x7e00/.word 48,0x7e00/' -e '/^lm:$/q' ../bios.S >/tmp/start.S
cat guest.S >>/tmp/start.S
clang -target x86_64-none-elf -c /tmp/start.S -o /tmp/start.o
clang -target x86_64-none-elf $flags -mno-red-zone -c vectors.c -o /tmp/v.o
ld.lld -Ttext=0x7c00 --oformat=binary /tmp/start.o /tmp/v.o -o /out/wave2b/guest.img
test $(stat -c%s /out/wave2b/guest.img) -le 25088
truncate -s16M /out/wave2b/guest.img
cat >/tmp/k.def <<'DEF'
LIBRARY KERNEL32.dll
EXPORTS
CreateThread
WaitForMultipleObjects
GetExitCodeThread
SwitchToThread
GetStdHandle
WriteFile
ExitProcess
DEF
llvm-dlltool -m i386:x86-64 -d /tmp/k.def -l /tmp/k.lib
for src in probe vectors;do
 clang -target x86_64-pc-windows-msvc $flags -c "$src.c" -o "/tmp/$src.obj"
done
lld-link /entry:entry /nodefaultlib /subsystem:console /out:../win_avx2_probe.exe /tmp/probe.obj /tmp/vectors.obj /tmp/k.lib
