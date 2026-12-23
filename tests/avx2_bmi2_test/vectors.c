#include <immintrin.h>
typedef unsigned long long U;
static volatile float a=0x1.000002p0f,b=0x1.fffffcp-1f,c=-1.0f;
static volatile int data[8]={10,11,12,13,14,15,16,17};
#include "extra.h"
#include "scalar.h"
int vectors(unsigned seed) {
    int e=scalars(seed);
    if(e) return e;
    e=edges();
    if(e) return e;
    for (int i=0;i<4096;i++) {
        seed=seed*1664525u+1013904223u;
        U x=((U)seed<<32)|~seed, mask=x^(x>>13);
        U dep=0,ext=0;
        unsigned n=0;
        for(unsigned j=0;j<64;j++) if((mask>>j)&1) {
            dep|=((x>>n)&1)<<j;
            ext|=((x>>j)&1)<<n++;
        }
        if(_pdep_u64(x,mask)!=dep || _pext_u64(x,mask)!=ext) return 1;
        U low=_blsi_u64(mask);
        if(!low || (low&(low-1)) || (mask&(low-1))) return 2;
        __m256 v=_mm256_fmadd_ps(_mm256_set1_ps(a),_mm256_set1_ps(b),_mm256_set1_ps(c));
        if(_mm256_movemask_ps(_mm256_cmp_ps(v,_mm256_set1_ps(-0x1p-46f),0))!=255) return 3;
        __m256i idx=_mm256_loadu_si256((const void*)indices);
        __asm__ volatile("" : "+x"(idx));
        __m256i g=_mm256_i32gather_epi32((const int*)data,idx,4);
        __m256i p=_mm256_permutevar8x32_epi32(g,idx);
        __m256i sh=_mm256_sllv_epi32(p,_mm256_loadu_si256((const void*)shift));
        int out[8];
        _mm256_storeu_si256((void*)out,sh);
        for(int j=0;j<8;j++) if(out[j]!=(10+j)<<(7-j)) return 4;
        __m128i h=_mm256_cvtps_ph(_mm256_set1_ps(a),2);
        if(_mm_extract_epi16(h,0)!=0x3c01 || _mm_cvtss_f32(_mm_cvtph_ps(h))!=0x1.004p0f) return 5;
    }
    return 0;
}
