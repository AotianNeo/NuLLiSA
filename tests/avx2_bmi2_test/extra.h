/* Lane classes in each nibble: equal, less, greater, unordered. */
static volatile float cmpdata[8]={1,0,2,__builtin_nanf(""),1,0,2,__builtin_nanf("")};
static volatile int indices[8]={7,6,5,4,3,2,1,0};
static volatile int shift[8]={7,6,5,4,3,2,1,0};
static int edges(void) {
    __m256 x=_mm256_loadu_ps((const float*)cmpdata), y=_mm256_set1_ps(1);
    __asm__ volatile("" : "+x"(x));
#define CMP(i,m) do { __m256 result; __asm__ volatile("vcmpps %3,%2,%1,%0":"=x"(result):"x"(x),"x"(y),"i"(i)); if(_mm256_movemask_ps(result)!=(m)*17) return 6; } while(0)
#define BLOCK(i) CMP(i,1); CMP(i+1,2); CMP(i+2,3); CMP(i+3,8); \
    CMP(i+4,14); CMP(i+5,13); CMP(i+6,12); CMP(i+7,7); \
    CMP(i+8,9); CMP(i+9,10); CMP(i+10,11); CMP(i+11,0); \
    CMP(i+12,6); CMP(i+13,5); CMP(i+14,4); CMP(i+15,15)
    BLOCK(0);
    BLOCK(16);
    __m256 z=_mm256_set1_ps(a);
#define HALF(i,m) if(_mm_extract_epi16(_mm256_cvtps_ph(z,i),0)!=(m)) return 7
    HALF(0,0x3c00);
    HALF(1,0x3c00);
    HALF(2,0x3c01);
    HALF(3,0x3c00);
    unsigned orig=_mm_getcsr();
    for(int i=0;i<4;i++) {
        _mm_setcsr((orig&~0x6000)|(i<<13));
        __asm__ volatile("" : "+x"(z));
        __m128i h=_mm256_cvtps_ph(z,4);
        _mm_setcsr(orig);
        if(_mm_extract_epi16(h,0)!=0x3c00+(i==2)) return 8;
    }
    __m128i zero=_mm_setzero_si128();
    __asm__ volatile("" : "+x"(zero));
    __m128i aes=_mm_aesenc_si128(zero,zero);
    if(_mm_movemask_epi8(_mm_cmpeq_epi8(aes,_mm_set1_epi8(0x63)))!=65535) return 9;
    __m128i t=_mm_set_epi64x(0,11);
    __asm__ volatile("" : "+x"(t));
    __m128i p=_mm_clmulepi64_si128(t,t,0);
    if(_mm_cvtsi128_si64(p)!=69 || _mm_extract_epi64(p,1)!=0) return 10;
#ifndef _WIN32
    // Only the first two MiB are mapped by the payload.
    __m256i mask=_mm256_setr_epi32(-1,0,0,0,0,0,0,0);
    __m256i idx=_mm256_setr_epi32(0,0x100000,0,0,0,0,0,0);
    __asm__ volatile("" : "+x"(mask),"+x"(idx));
    int *end=(int*)0x1feffc;
    _mm256_maskstore_epi32(end,mask,_mm256_set1_epi32(71));
    __m256i r=_mm256_maskload_epi32(end,mask);
    if(_mm256_extract_epi32(r,0)!=71 || _mm256_extract_epi32(r,1)) return 11;
    r=_mm256_mask_i32gather_epi32(_mm256_setzero_si256(),(int*)data,idx,mask,4);
    if(_mm256_extract_epi32(r,0)!=10 || _mm256_extract_epi32(r,1)) return 12;
#endif
    return 0;
}
