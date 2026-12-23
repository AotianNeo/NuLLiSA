.text
.globl live_switch
live_switch:
 push %rsi
 push %rdi
 sub $200,%rsp
 mov %rcx,%rsi
 mov %rdx,%rdi
 .irp n,6,7,8,9,10,11,12,13,14,15
 vmovdqu %xmm\n,32+16*(\n-6)(%rsp)
 .endr
 .irp n,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15
 vmovdqu 32*\n(%rsi),%ymm\n
 .endr
 test %r8,%r8
 jz 2f
 // A second thread pinned to this CPU must run to clear the request.
 movl $1,(%r8)
1:
 cmpl $0,(%r8)
 jne 1b
 mov $1,%eax
 jmp 3f
2:
 call SwitchToThread
3:
 .irp n,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15
 vmovdqu %ymm\n,32*\n(%rdi)
 .endr
 pxor %xmm0,%xmm0
 vmovdqu %ymm0,512(%rdi)
 vpxor %xmm1,%xmm1,%xmm1
 vmovdqu %ymm1,544(%rdi)
 .irp n,6,7,8,9,10,11,12,13,14,15
 vmovdqu 32+16*(\n-6)(%rsp),%xmm\n
 .endr
 vzeroupper
 add $200,%rsp
 pop %rdi
 pop %rsi
 ret
