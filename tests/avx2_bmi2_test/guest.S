 mov rsp,0x70000
 mov rdi,0x20000
 xor eax,eax
 mov ecx,512
 rep stosq
 lea rax,[rip+ud]
 mov [0x20060],ax
 mov dword ptr [0x20062],0x8e000018
 lea rax,[rip+gp]
 mov [0x200d0],ax
 mov dword ptr [0x200d2],0x8e000018
 lidt [rip+idt]
 mov r14b,64
 mov eax,7
 xor ecx,ecx
 cpuid
 and ebx,0x128
 mov r13d,ebx
 cmp ebx,0x128
 je scalar
 test ebx,ebx
 jnz fail
scalar:
 mov eax,1
 cpuid
 and ecx,0x3c401000
 test r13d,r13d
 jz disabled
 cmp ecx,0x34401000
 jne fail
 jmp cpuext
disabled:
 test ecx,ecx
 jnz fail
cpuext:
 mov eax,0x80000001
 cpuid
 and ecx,32
 setnz bl
 test r13d,r13d
 setnz al
 cmp al,bl
 jne fail
 mov ecx,2
checkd:
 push rcx
 mov eax,13
 cpuid
 or eax,ebx
 or eax,ecx
 or eax,edx
 setnz al
 pop rcx
 test r13d,r13d
 setnz bl
 cmp al,bl
 jne fail
 dec ecx
 jns checkd
 xor ecx,ecx
 // Ubuntu 12.04.5 libc uses legacy PCMPESTRI before AVX is enabled.
 mov eax,16
 mov edx,16
 pxor xmm1,xmm1
 pcmpestri xmm1,[rdi+16],8
 test ecx,ecx
 jnz fail
 mov r14b,65
 mov r15d,6
 xgetbv
 test r15d,r15d
 jnz fail
 mov r14b,66
 mov rax,cr4
 or eax,0x40000
 mov r15d,13
 mov cr4,rax
 mov rax,cr4
 test eax,0x40000
 jz off
 test r13d,r13d
 jz fail
 xor r15d,r15d
 xor ecx,ecx
 xor edx,edx
 mov r14b,67
 mov eax,5
 mov r15d,13
 xsetbv
 test r15d,r15d
 jnz fail
 mov ecx,1
 mov r15d,13
 xgetbv
 test r15d,r15d
 jnz fail
 xor ecx,ecx
 mov r14b,68
 mov eax,3
 xsetbv
 xgetbv
 cmp eax,3
 jne fail
 mov r14b,69
 mov eax,7
 xsetbv
 xgetbv
 cmp eax,7
 jne fail
 mov r14b,70
 mov edi,0x30001
 mov r15d,13
 xsave [rdi]
 test r15d,r15d
 jnz fail
 mov edi,0x30000
 vpcmpeqd ymm0,ymm0,ymm0
 pxor xmm0,xmm0
 xsave64 [rdi]
 cmp qword ptr [rdi+512],7
 jne fail
 cmp qword ptr [rdi+576],-1
 jne fail
 cmp qword ptr [rdi+160],0
 jne fail
 mov qword ptr [rdi+520],1
 mov r15d,13
 xrstor [rdi]
 test r15d,r15d
 jnz fail
 mov qword ptr [rdi+520],0
 mov r14b,71
 vpxor xmm0,xmm0,xmm0
 vmovdqu [rdi+896],ymm0
 cmp qword ptr [rdi+912],0
 jne fail
 mov r14b,72
 xrstor64 [rdi]
 vmovdqu [rdi+896],ymm0
 cmp qword ptr [rdi+912],-1
 jne fail
 mov r14b,73
 vzeroupper
 mov eax,4
 xsaveopt64 [rdi]
 cmp qword ptr [rdi+576],0
 jne fail
 cmp qword ptr [rdi+512],7
 jne fail
 mov r14b,74
 mov qword ptr [rdi+512],0
 mov eax,7
 vpcmpeqd ymm0,ymm0,ymm0
 xrstor64 [rdi]
 vptest ymm0,ymm0
 jnz fail
 mov r14b,75
 vzeroall
 mov edi,1234
 call vectors
 lea r14d,[rax+48]
 test eax,eax
 jnz fail
 lea rsi,[rip+passmsg]
 jmp print
ud:
 cmp r15d,6
 jne fail
 jmp skip
gp:
 cmp r15d,13
 jne fail
 add rsp,8
skip:
 add qword ptr [rsp],3
 xor r15d,r15d
 iretq
off:
 test r13d,r13d
 jnz fail
 lea rsi,[rip+offmsg]
 jmp print
fail:
 mov al,r14b
 out 0xe9,al
 out 0xe9,al
 out 0xe9,al
 lea rsi,[rip+failmsg]
print:
 lodsb
 out 0xe9,al
 test al,al
 jnz print
 cli
 hlt
idt: .word 4095
 .quad 0x20000
passmsg: .asciz "W2B-PASS\nW2B-PASS\nW2B-PASS\n"
failmsg: .asciz "W2B-FAIL\nW2B-FAIL\nW2B-FAIL\n"
offmsg: .asciz "W2B-OFF\nW2B-OFF\nW2B-OFF\n"
