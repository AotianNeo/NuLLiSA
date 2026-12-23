#include <immintrin.h>
#include <cpuid.h>
typedef void *Handle;
typedef unsigned long Dword;
#define API __declspec(dllimport)
API Handle CreateThread(void*,unsigned long long,Dword (*)(void*),void*,Dword,Dword*);
API Dword WaitForMultipleObjects(Dword,Handle*,int,Dword);
API int GetExitCodeThread(Handle,Dword*);
API int SwitchToThread(void);
API Handle GetStdHandle(Dword);
API int WriteFile(Handle,const void*,Dword,Dword*,void*);
API __declspec(noreturn) void ExitProcess(Dword);
int vectors(unsigned);
static __declspec(noreturn) void finish(Dword rc,const char *s) {
    Dword n=0,w;
    while(s[n]) ++n;
    WriteFile(GetStdHandle(-11),s,n,&w,0);
    ExitProcess(rc);
}
static Dword worker(void *id) {
    unsigned seed=(unsigned)(unsigned long long)id;
    int rc=vectors(seed);
    if(rc) return rc;
    for(int i=0;i<128;i++) {
        SwitchToThread();
        // YMM upper halves are caller-saved on Win64. Keep the live pattern
        // across a preemptible spin interval with no intervening ABI calls.
        __m256i v=_mm256_set1_epi32(seed+i), copy=v;
        __asm__ volatile("mov $200000, %%ecx\n1: dec %%ecx\njnz 1b"
                         : "+x"(copy) :: "ecx","cc","memory");
        if(_mm256_movemask_epi8(_mm256_cmpeq_epi8(copy,v))!=-1) return 20;
    }
    return 0;
}
void entry(void) {
    unsigned a,b,c,d;
    __cpuid(1,a,b,c,d);
    if((c&0x3c401000)!=0x3c401000) finish(1,"FAIL leaf 1\r\n");
    __cpuid_count(7,0,a,b,c,d);
    if((b&0x128)!=0x128) finish(2,"FAIL leaf 7\r\n");
    __cpuid(0x80000001,a,b,c,d);
    if(!(c&32) || _xgetbv(0)!=7) finish(3,"FAIL ABM/XCR0\r\n");
    Handle threads[8];
    for(unsigned i=0;i<8;i++) {
        threads[i]=CreateThread(0,0,worker,(void*)(unsigned long long)(i+1),0,0);
        if(!threads[i]) finish(4,"FAIL CreateThread\r\n");
    }
    if(WaitForMultipleObjects(8,threads,1,0xffffffff)) finish(5,"FAIL wait\r\n");
    for(unsigned i=0;i<8;i++) {
        Dword rc;
        if(!GetExitCodeThread(threads[i],&rc)||rc) finish(6,"FAIL worker\r\n");
    }
    finish(0,"PASS CPUID XCR0=7 threads=8 iterations=32768\r\n");
}
int _fltused;
