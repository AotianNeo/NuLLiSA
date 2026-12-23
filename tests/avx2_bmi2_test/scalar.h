/* AT&T syntax. Seed flags with CMP and snapshot before any reference work. */
#define EXEC(insn,expected,mask,flags,err) do { \
    U f; __typeof__(x) got; \
    __asm__ volatile("cmp %[x],%[x]\n\t" insn "\n\tpushfq\n\tpopq %[f]" \
      : [out]"=&r"(got),[f]"=&r"(f) : [x]"r"(x),[y]"r"(y) : "cc","memory"); \
    __typeof__(x) want=(expected); if(got!=want || (f&(mask))!=(U)(flags)) return err; \
} while(0)
#define BFLAGS(v,carry) ((carry)|((v)==0?64:0)|(((v)>>(width-1))?128:0))
#define BMI(insn,res,cf,err) EXEC(insn,res,0x8c1,BFLAGS(want,cf),err)
#define KEEP(insn,res,err) EXEC(insn,res,0x8d5,0x44,err)
#define COUNT(insn,res,err) EXEC(insn,res,65,(x==0)|((want==0)?64:0),err)
#define MOVBE_TEST(T) do { \
    T src=seed,rev=0,dst,mem=0; U f; \
    for(unsigned k=0;k<sizeof(T);k++) rev=(rev<<8)|((src>>(8*k))&255); \
    __asm__ volatile("cmp %3,%3\n movbe %3,%1\n movbe %4,%0\n pushfq\n popq %2" \
      :"=&r"(dst),"+m"(mem),"=&r"(f):"r"(src),"m"(src):"cc","memory"); \
    if(mem!=rev || dst!=rev || (f&0x8d5)!=0x44) return 13; \
} while(0)
static int scalars(U seed) {
    for(unsigned i=0;i<1024;i++) {
        seed=seed*6364136223846793005ULL+1;
        MOVBE_TEST(unsigned short);
        MOVBE_TEST(unsigned);
        MOVBE_TEST(U);
#define RUN(T,S) { \
        T x=i<4?(T[]){0,1,(T)-1,(T)1<<(sizeof(T)*8-1)}[i]:(T)seed; \
        T y=(seed>>32 & ~(U)255) | (i&255); \
        unsigned width=sizeof(T)*8, k=y&255, count=k&(width-1); \
        T tmp=x, lz=width,tz=width; \
        while(tmp) { lz--; tmp>>=1; } \
        for(tmp=x;tmp;tmp<<=1) tz--; \
        COUNT("lzcnt %[x],%[out]",lz,14); \
        COUNT("tzcnt %[x],%[out]",tz,15); \
        BMI("andn %[y],%[x],%[out]",(~x)&y,0,16); \
        BMI("blsi %[x],%[out]",x&-x,x!=0,17); \
        BMI("blsr %[x],%[out]",x&(x-1),x==0,18); \
        BMI("blsmsk %[x],%[out]",x^(x-1),x==0,19); \
        BMI("bzhi %[y],%[x],%[out]",k>=width?x:x&(((T)1<<k)-1),k>=width,20); \
        unsigned len=(y>>8)&255; \
        T val=k>=width?0:x>>k; \
        if(len<width) val&=((T)1<<len)-1; \
        EXEC("bextr %[y],%[x],%[out]",val,0x841,val?0:64,21); \
        KEEP("shlx %[y],%[x],%[out]",x<<count,22); \
        KEEP("shrx %[y],%[x],%[out]",x>>count,23); \
        KEEP("sarx %[y],%[x],%[out]",(S)x>>count,24); \
        KEEP("rorx $13,%[x],%[out]",(x>>13)|(x<<(width-13)),25); \
        T dep=0,ext=0; unsigned n=0; \
        for(unsigned j=0;j<width;j++) if((y>>j)&1) { \
            dep|=((x>>n)&1)<<j; ext|=((x>>j)&1)<<n++; \
        } \
        KEEP("pdep %[y],%[x],%[out]",dep,26); \
        KEEP("pext %[y],%[x],%[out]",ext,27); \
        T hi,lo,alias; U f; \
        __asm__ volatile("cmp %4,%4\n mulx %5,%0,%1\n mulx %5,%2,%2\n pushfq\n popq %3" \
            :"=&r"(lo),"=&r"(hi),"=&r"(alias),"=&r"(f):"d"(x),"r"(y):"cc","memory"); \
        unsigned __int128 prod=(unsigned __int128)x*y; \
        if(hi!=(T)(prod>>width) || alias!=hi || lo!=(T)prod || (f&0x8d5)!=0x44) return 28; \
}
        RUN(unsigned,int)
        RUN(U,long long)
        {
            unsigned short x=i?(unsigned short)seed:0,y=0,lz=16,tz=16;
            for(unsigned short tmp=x;tmp;tmp>>=1) lz--;
            for(unsigned short tmp=x;tmp;tmp<<=1) tz--;
            COUNT("lzcnt %[x],%[out]",lz,29);
            COUNT("tzcnt %[x],%[out]",tz,30);
        }
    }
    return 0;
}
