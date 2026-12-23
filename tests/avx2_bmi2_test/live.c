#include <windows.h>
#include <stdio.h>
#include <powrprof.h>
#include <immintrin.h>
#include <cpuid.h>
int vectors(unsigned);
int live_switch(unsigned*,unsigned*,volatile LONG*);
static volatile LONG request[8];
static unsigned preempt[8], volatile_changed[8];
static DWORD WINAPI partner(void *arg){
 unsigned id=(unsigned)(uintptr_t)arg;
 if(!SetThreadAffinityMask(GetCurrentThread(),1u<<id))return 1;
 while(request[id]!=-1){
   InterlockedCompareExchange(&request[id],0,1);
   Sleep(1);
 }
 return 0;
}
static HANDLE gate;
static LONG ready;
static unsigned yielded[8];
static DWORD WINAPI worker(void *arg){
 unsigned id=(unsigned)(uintptr_t)arg;
 InterlockedIncrement(&ready);
 WaitForSingleObject(gate,INFINITE);
 if(!SetThreadAffinityMask(GetCurrentThread(),1u<<id))return 46;
 HANDLE other=CreateThread(NULL,0,partner,arg,0,NULL);
 if(!other)return 47;
 unsigned src[128],dst[144];
 int *buf=NULL;
 for(uintptr_t a=0x20000000+id*65536;!buf&&a<0x70000000;a+=0x100000)
   buf=VirtualAlloc((void*)a,4096,MEM_RESERVE|MEM_COMMIT,PAGE_READWRITE);
 if(!buf)return 45;
 for(unsigned i=0;i<4096;i++){
   unsigned n=(id+1)*10000+i;
   __m256i m=_mm256_setr_epi32(-1,0,-1,0,-1,0,-1,0);
   __m256i v=_mm256_set1_epi32(n);
   __asm__ volatile("":"+x"(v),"+x"(m));
   _mm256_maskstore_epi32(buf,m,_mm256_add_epi32(v,v));
   __m256i r=_mm256_maskload_epi32(buf,m);
   if(_mm256_movemask_epi8(_mm256_cmpeq_epi32(r,_mm256_and_si256(m,_mm256_set1_epi32(n*2))))!=-1)return 40;
   __m256i ix=_mm256_setr_epi32((int)(intptr_t)buf,0,(int)(intptr_t)buf+8,0,
                                  (int)(intptr_t)buf+16,0,(int)(intptr_t)buf+24,0);
   __asm__ volatile("":"+x"(ix));
   __m256i g=_mm256_mask_i32gather_epi32(_mm256_setzero_si256(),0,ix,m,1);
   if(_mm256_movemask_epi8(_mm256_cmpeq_epi32(g,r))!=-1)return 41;
   __m256 f=_mm256_mask_i32gather_ps(_mm256_setzero_ps(),0,ix,_mm256_castsi256_ps(m),1);
   if(_mm256_movemask_epi8(_mm256_cmpeq_epi32(_mm256_castps_si256(f),r))!=-1)return 42;
   __m256 full=_mm256_cvtph_ps(_mm256_cvtps_ph(_mm256_set1_ps((float)(n&1023)),0));
   if(_mm256_movemask_ps(_mm256_cmp_ps(full,_mm256_set1_ps((float)(n&1023)),0))!=255)return 43;
   if(i%32==0){
     for(int j=0;j<128;j++)src[j]=0xa5010000u^(n*257+j);
     if(!(i%256)){
       live_switch(src,dst,&request[id]);
       for(int j=0;j<128;j++)if(src[j]!=dst[j])return 100+j;
       for(int j=0;j<16;j++)if(dst[128+j]!=(j>=4&&j<8?src[j]:0))return 44;
       preempt[id]++;
     }
     yielded[id]+=!!live_switch(src,dst,NULL);
     int changed=0;
     for(int j=0;j<128;j++)if(src[j]!=dst[j]){
       if(j>=48 || (j%8)>=4)return 300+j;
       changed=1;
     }
     volatile_changed[id]+=changed;
     Sleep(1);
   }
 }
 InterlockedExchange(&request[id],-1);
 WaitForSingleObject(other,INFINITE);
 CloseHandle(other);
 for(int j=0;j<3;j++){int e=vectors(513*id+j+1);if(e)return e;}
 return 0;
}
int main(int argc,char **argv){
 if(argc==2 && !strcmp(argv[1],"sleep"))return !SetSuspendState(FALSE,FALSE,FALSE);
 setvbuf(stdout,NULL,_IONBF,0);
 unsigned a,b,c,d,bad=0;
#define LEAF(l,s) __cpuid_count(l,s,a,b,c,d);printf("CPUID %x.%u %08x %08x %08x %08x\n",l,s,a,b,c,d)
 LEAF(1,0);bad+=(c&0x3c401000)!=0x3c401000;
 LEAF(7,0);bad+=(b&0x128)!=0x128;
 LEAF(0xd,0);bad+=a!=7||b!=832||c!=832||d;
 LEAF(0xd,1);bad+=a!=1||b||c||d;
 LEAF(0xd,2);bad+=a!=256||b!=576||c||d;
 LEAF(0x80000001,0);bad+=!(c&32);
 unsigned long long x=_xgetbv(0),w=GetEnabledXStateFeatures();
 MEMORYSTATUSEX mem={sizeof(mem)};GlobalMemoryStatusEx(&mem);
 printf("RAM=%.2f GiB\n",mem.ullTotalPhys/1073741824.0);
 printf("XCR0=%#llx EnabledXState=%#llx PF_XSAVE=%d PF_AVX=%d PF_AVX2=%d CPUs=%lu\n",x,w,IsProcessorFeaturePresent(17),IsProcessorFeaturePresent(39),IsProcessorFeaturePresent(40),GetActiveProcessorCount(0xffff));
 bad+=x!=7||!(w&4)||!IsProcessorFeaturePresent(17)||GetActiveProcessorCount(0xffff)!=8;
 fflush(stdout);
 HANDLE h[8];gate=CreateEventA(NULL,TRUE,FALSE,NULL);
 for(int i=0;i<8;i++)if(!(h[i]=CreateThread(NULL,0,worker,(void*)(uintptr_t)i,0,NULL)))return 2;
 while(InterlockedCompareExchange(&ready,8,8)!=8)Sleep(1);
 SetEvent(gate);
 if(WaitForMultipleObjects(8,h,TRUE,INFINITE))return 3;
 for(int i=0;i<8;i++){DWORD rc=1;GetExitCodeThread(h[i],&rc);bad+=!!rc;
 printf("thread %d %s rc=%lu YMM0-15=%u/16 yielded=%u/128 volatileXMMchanged=%u/128\n",i,rc?"FAIL":"PASS",rc,preempt[i],yielded[i],volatile_changed[i]);}
 printf("mismatches=%u %s\n",bad,bad?"FAIL":"PASS");return !!bad;
}
