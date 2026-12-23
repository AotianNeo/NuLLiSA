#ifdef S3_CASP
.code64
casp_test:
 // Windows resume updates aligned list heads on formerly active PT frames.
 // Use two unused PML4 slots to force the monitored CASPAL path.
 xor eax,eax
 xor edx,edx
 mov ebx,0x20
 mov ecx,0x42
 lock cmpxchg16b [0x10500]
 jne failed
 lock cmpxchg16b [0x10500]
 je failed
 cmp eax,0x20
 jne failed
 cmp edx,0x42
 jne failed
 jmp casp_done
ok: .asciz "S3-RESUME-LM-OK\n"
.code16
#else
// Included by bios.S after the first real -> protected -> long mode transition.
 cmp dword ptr [0x180000],0x57534d52
 je resumed
 mov rax,0x2052545020445352
 cmp [0xf0000],rax
 jne failed
 mov rdi,[0xf0018]
 cmp dword ptr [rdi],0x54445358
 jne failed
 mov rdi,[rdi+36]
 cmp dword ptr [rdi],0x50434146
 jne failed
 mov rbx,[rdi+132]
 cmp dword ptr [rbx],0x53434146
 jne failed
 mov rdi,[rdi+140]
 cmp dword ptr [rdi],0x54445344
 jne failed
 cmp dword ptr [rdi+37],0x5f33535f
 jne failed
 cmp dword ptr [rdi+49],0x5f35535f
 jne failed
#if S3_64
 lea rax,[rip+lm]
 mov [rbx+24],rax
#else
 // Copy an absolute far jump to the shared protected mode bootstrap.
 mov byte ptr [0x6000],0xea
 mov word ptr [0x6001],offset wake_setup
 mov word ptr [0x6003],0
 mov dword ptr [rbx+12],0x6000
#endif
 mov dword ptr [0x180000],0x57534d52
 mov dx,0x604
 mov ax,0x2400
 out dx,ax
failed:
 hlt
 jmp failed
resumed:
 jmp casp_test
casp_done:
 mov dx,0x600
 in ax,dx
 and ax,0x8100
 cmp ax,0x8100
 jne failed
 out dx,ax
 in ax,dx
 test ax,0x8100
 jnz failed
 lea rsi,[rip+ok]
again:
 lodsb
 out 0xe9,al
 test al,al
 jnz again
 jmp failed
#endif
