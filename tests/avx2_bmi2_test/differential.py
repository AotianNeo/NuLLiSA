"""Run inside the builder with Alpine qemu-x86_64 installed.
Emit x86-only reference vectors and bootable disks for EL1 comparison.
"""
from pathlib import Path
import subprocess as sp
import random
root=Path(__file__).resolve().parent
out=Path('/out/wave2b')
cases=[]
def add(s):
    cases.append(s)
for order in (132,213,231):
    for op in ('fmadd','fmsub','fnmadd','fnmsub','fmaddsub','fmsubadd'):
        for kind in ('ps','pd','ss','sd'):
            if kind[0]=='s' and op in ('fmaddsub','fmsubadd'): continue
            for r in ('xmm','ymm') if kind[0]=='p' else ('xmm',):
                add(f'v{op}{order}{kind} {r}0,{r}1,{r}2')
for r in ('xmm','ymm'):
    def binary(names,imm=''):
        for name in names.split():
            add(f'v{name} {r}0,{r}1,{r}2{imm}')
    def unary(names,imm=''):
        for name in names.split():
            add(f'v{name} {r}0,{r}2{imm}')
    for suf in ('ps','pd'):
        binary(' '.join(x+suf for x in 'add sub mul div min max hadd hsub addsub and andn or xor unpckl unpckh permil'.split()))
        unary('sqrt'+suf)
        unary('round'+suf,',2')
        binary('shuf'+suf+' blend'+suf,',5')
        binary('blendv'+suf,','+r+'3')
        for i in range(32):
            binary('cmp'+suf,','+str(i))
    unary('movaps movups movapd movupd movdqa movdqu movshdup movsldup movddup cvtps2dq cvttps2dq cvtdq2ps')
    binary('dpps',',255')
    for suf in 'bwdq':
        binary(' '.join(x+suf for x in 'padd psub pcmpeq pcmpgt'.split()))
        add(f'vpbroadcast{suf} {r}0,xmm2')
    binary('punpcklbw punpcklwd punpckldq punpcklqdq punpckhbw punpckhwd punpckhdq punpckhqdq')
    for suf in 'bwd':
        unary('pabs'+suf)
        binary('psign'+suf)
        for sign in 'su':
            binary('pmin'+sign+suf+' pmax'+sign+suf)
    for suf in 'bw':
        binary(' '.join(x+suf for x in 'padds paddus psubs psubus pavg'.split()))
    for suf in 'wdq':
        for op in ('psll','psrl','psra'):
            if suf=='q' and op=='psra': continue
            add(f'v{op}{suf} {r}0,{r}1,xmm2')
            add(f'v{op}{suf} {r}0,{r}1,3')
            if suf!='w': binary(op+'v'+suf)
    for sign in 'sz':
        for pair in ('bw','bd','bq','wd','wq','dq'):
            add(f'vpmov{sign}x{pair} {r}0,xmm2')
    binary('pmullw pmulhw pmulhuw pmulld pmuldq pmuludq pmulhrsw pmaddwd pmaddubsw pand pandn por pxor psadbw pshufb packsswb packuswb packssdw packusdw phaddw phaddd phaddsw phsubw phsubd phsubsw')
    unary('pshufd pshuflw pshufhw',',27')
    unary('pslldq psrldq',',3')
    binary('pblendw pblendd palignr mpsadbw',',7')
    binary('pblendvb',','+r+'3')
    add(f'vcvtph2ps {r}0,xmm2')
    for i in range(5): add(f'vcvtps2ph xmm0,{r}2,{i}')
    add(f'vbroadcastss {r}0,xmm2')
    add(f'vcvtps2pd {r}0,xmm2')
    add(f'vcvtdq2pd {r}0,xmm2')
    for op in ('cvtpd2ps','cvtpd2dq','cvttpd2dq'):
        add(f'v{op} xmm0,{r}2')
for suf in ('ss','sd'):
    for op in 'add sub mul div min max sqrt mov'.split():
        add(f'v{op}{suf} xmm0,xmm1,xmm2')
    add(f'vround{suf} xmm0,xmm1,xmm2,2')
    for i in range(32): add(f'vcmp{suf} xmm0,xmm1,xmm2,{i}')
for op in 'aesenc aesenclast aesdec aesdeclast cvtss2sd cvtsd2ss movhlps movlhps'.split():
    add(f'v{op} xmm0,xmm1,xmm2')
for i in (0,1,16,17): add(f'vpclmulqdq xmm0,xmm1,xmm2,{i}')
for line in ('aesimc xmm0,xmm2','aeskeygenassist xmm0,xmm2,1','phminposuw xmm0,xmm2',
             'perm2i128 ymm0,ymm1,ymm2,33','perm2f128 ymm0,ymm1,ymm2,33',
             'permd ymm0,ymm1,ymm2','permps ymm0,ymm1,ymm2','permq ymm0,ymm2,27',
             'permpd ymm0,ymm2,27','insertf128 ymm0,ymm1,xmm2,1','inserti128 ymm0,ymm1,xmm2,1',
             'extractf128 xmm0,ymm2,1','extracti128 xmm0,ymm2,1','broadcastsd ymm0,xmm2',
             'dppd xmm0,xmm1,xmm2,51','insertps xmm0,xmm1,xmm2,17'):
    add('v'+line)
boot=(root.parent/'bios.S').read_text().split('lm:\n')[0].replace('.word 1,0x7e00','.word 62,0x7e00')+'lm:\n'
rng=random.Random(1234)
for group,start in enumerate(range(0,len(cases),220)):
    batch=cases[start:start+220]
    (out/f'diff{group}.txt').write_text('\n'.join(batch)+'\n')
    # Normal, finite positive inputs for both single and double precision.
    values=[rng.randrange(0x3e800000,0x40600000) for _ in range(32)]
    body='run:\n lea rbx,[rip+values]\n'
    for i,line in enumerate(batch):
        body+=''.join(f' vmovdqu ymm{j},[rbx+{32*j}]\n' for j in range(4))
        body+=f' {line}\n vmovdqu [rdi+{32*i}],ymm0\n'
    body+=' ret\nvalues: .long '+','.join(map(str,values))+'\n'
    size=len(batch)*32
    Path('ref.S').write_text(f'''.intel_syntax noprefix
.global _start
_start:
 sub rsp,{size}
 mov rdi,rsp
 call run
 mov rsi,rsp
 mov eax,1
 mov edi,1
 mov edx,{size}
 syscall
 mov eax,60
 xor edi,edi
 syscall
'''+body)
    flags=['clang','-target','x86_64-none-elf','-mavx2','-mfma','-mbmi','-mbmi2','-mf16c','-mlzcnt','-mmovbe','-c']
    sp.run(flags+['ref.S','-o','ref.o'],check=True)
    sp.run(['ld.lld','ref.o','-o','ref'],check=True)
    ref=sp.check_output(['qemu-x86_64','-cpu','max','./ref'])
    assert len(ref)==size
    Path('expect').write_bytes(ref)
    Path('check.S').write_text(boot+f'''
 mov rsp,0x70000
 mov rax,cr4
 or eax,0x40000
 mov cr4,rax
 xor ecx,ecx
 xor edx,edx
 mov eax,7
 xsetbv
 mov edi,0x30000
 call run
 mov edi,0x30000
 lea rsi,[rip+expect]
 xor ebp,ebp
next:
 mov ecx,32
 repe cmpsb
 je good
 add rsi,rcx
 add rdi,rcx
 mov al,35
 out 0xe9,al
 mov eax,ebp
 shr eax,4
 add al,65
 out 0xe9,al
 mov eax,ebp
 and eax,15
 add al,65
 out 0xe9,al
 mov al,10
 out 0xe9,al
good:
 inc ebp
 cmp ebp,{len(batch)}
 jb next
 lea rsi,[rip+msg]
print:
 lodsb
 out 0xe9,al
 test al,al
 jnz print
 cli
 hlt
msg: .asciz "DIFF-END\\nDIFF-END\\nDIFF-END\\n"
'''+body+'expect: .incbin "expect"\n')
    disk=out/f'diff{group}.img'
    sp.run(flags+['check.S','-o','check.o'],check=True)
    sp.run(['ld.lld','-Ttext=0x7c00','--oformat=binary','check.o','-o',disk],check=True)
    print(group,len(batch),disk.stat().st_size)
    assert disk.stat().st_size<=63*512
    sp.run(['truncate','-s16M',disk],check=True)
