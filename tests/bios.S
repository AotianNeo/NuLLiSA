.intel_syntax noprefix
.code16
.global _start
_start:
 ljmp 0, offset boot
boot:
 cli
 xor ax,ax
 mov ds,ax
 mov ss,ax
 mov es,ax
 mov sp,0x7000
 mov ax,0xe42
 int 0x10
 cmp dl,0xe0
 jne hdd
 mov si,0x600
 mov ax,0x4b01
 int 0x13
 jc bad
 mov eax,[0x604]
 inc eax
 mov [dap+8],eax
hdd:
 mov si,offset dap
 mov ah,0x42
 int 0x13
 jc bad
 ljmp 0,0x7e00
bad:
 int 0x18
dap:
 .byte 16,0
 .word 1,0x7e00,0
 .quad 1
#ifdef S3
#define S3_CASP
#include "s3_guest.S"
#undef S3_CASP
#else
ok: .asciz "JIT64-RSDP-MADT8-OK\n"
#endif
.org 510
 .word 0xaa55
stage:
 mov eax,0xe820
 mov edx,0x534d4150
 xor ebx,ebx
 mov ecx,24
 mov di,0x500
 int 0x15
 jc bad
 cmp dword ptr [0x508],0x9fc00
 jne bad
 mov ax,0x2401
 int 0x15
 jc bad
 mov ax,0xb101
 int 0x1a
 jc bad
 cmp edx,0x20494350
 jne bad
wake_setup:
 lgdt [gdtr]
 mov eax,cr0
 or eax,1
 mov cr0,eax
 ljmp 8,offset pm
.align 8
gdt:
 .quad 0,0xcf9a000000ffff,0xcf92000000ffff,0xaf9a000000ffff
gdtr:
 .word 31
 .long gdt
.code32
pm:
 mov ax,16
 mov ds,ax
 mov ss,ax
 mov es,ax
 mov edi,0x10000
 xor eax,eax
 mov ecx,5120
 rep stosd
 mov dword ptr [0x10000],0x11003
 mov dword ptr [0x11000],0x12003
 mov dword ptr [0x12000],0x13003
#ifndef S3
 // Optical ACPI tables are in the reserved RAM tail above the bzImage.
 mov dword ptr [0x11018],0x14003
 mov dword ptr [0x147c0],0xdf000083
#endif
 mov edi,0x13000
 mov eax,3
 mov ecx,512
pt:
 stosd
 add edi,4
 add eax,4096
 loop pt
 mov dword ptr [0x13ff8],0xfebf0003
 mov eax,0x10000
 mov cr3,eax
 mov eax,0x620
 mov cr4,eax
 mov ecx,0xc0000080
 rdmsr
 or eax,0x100
 wrmsr
 mov eax,cr0
 or eax,0x80000000
 mov cr0,eax
 ljmp 24,offset lm
.code64
lm:
#ifdef S3
#include "s3_guest.S"
#else
 mov rax,0x2052545020445352
 cmp [0xf0000],rax
 jne fail
 mov rdi,[0xf0018]
 cmp dword ptr [rdi],0x54445358
 jne fail
 mov rdi,[rdi+44]
 cmp dword ptr [rdi],0x43495041
 jne fail
 add rdi,44
 mov ecx,8
check:
 cmp word ptr [rdi],0x0800
 jne fail
 cmp dword ptr [rdi+4],1
 jne fail
 add rdi,8
 loop check
 jmp pci
fail:
 hlt
 jmp fail
pci:
 mov dx,0xcf8
 mov eax,0x80001000
 out dx,eax
 mov dx,0xcfc
 in eax,dx
#ifdef RETRY
 cmp eax,-1
 je verify_ide
#endif
 cmp eax,0x29228086
 jne fail
#ifdef RETRY
 mov al,0xfe
 out 0x64,al
 jmp fail
#elif defined(LIVE)
 mov dx,0x1f6
 mov al,0xa0
 out dx,al
 mov dx,0x1f7
 mov al,0xec
 out dx,al
#else
 mov dx,0xcf8
 mov eax,0x80001004
 out dx,eax
 mov dx,0xcfe
 mov ax,0xffff
 out dx,ax
 mov dx,0xcfc
 in ax,dx
 cmp ax,6
 jne fail
 mov dx,0xcf8
 mov eax,0x80001000
 out dx,eax
 mov dword ptr [0x1ff004],0x80000000
#endif
verify_ide:
 mov dx,0xcfc
 in eax,dx
#if defined(RETRY) || defined(LIVE)
 cmp eax,-1
#else
 cmp eax,0x29228086
#endif
 jne fail
 mov dx,0xcf8
 mov eax,0x80000900
 out dx,eax
 mov dx,0xcfc
 in eax,dx
#if defined(RETRY) || defined(LIVE)
 cmp eax,0x70108086
#else
 cmp eax,-1
#endif
 jne fail
 // Repeat in case a concurrent console diagnostic splits a marker.
 mov ecx,3
report:
 lea rsi,[rip+ok]
again:
 lodsb
 out 0xe9,al
 test al,al
 jnz again
 loop report
 cli
 hlt
#endif
.org 1024
