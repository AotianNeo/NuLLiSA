/* Disposable x64 UEFI fixture for a guest with at least 512 MiB of high RAM.
 * Only run in isolation. ExitBootServices relinquishes the firmware map. */
typedef unsigned long long U;
static void put(char ch) { __asm__ volatile("outb %0,%w1"::"a"(ch),"d"(0x3f8)); }
static U ticks(void) {
    unsigned a,d;
    __asm__ volatile("lfence; rdtsc" : "=a"(a),"=d"(d)::"memory");
    return ((U)d<<32)|a;
}
U efi_main(void *image,void **sys) {
    typedef U (*Exit)(void*,U);
    ((Exit*)sys[12])[29](image,0);
    volatile unsigned char *p=(void*)0x100000000ULL;
    for (U i=0;i<(512ULL<<20);i+=4096) p[i]=1;
    for (int trial=0;trial<5;++trial) {
        unsigned sum=0;
        U start=ticks();
        for (int r=0;r<128;r++)
            for (U i=0;i<(512ULL<<20);i+=4096) sum+=p[i];
        U dt=ticks()-start;
        put('\n');put(sum==(1<<24)?'T':'E');put('=');
        for (U d=10000000000ULL;d;d/=10) put('0'+(dt/d)%10);
        put('\n');
    }
    for (;;) __asm__ volatile("hlt");
}
