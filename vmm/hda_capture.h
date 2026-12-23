/* Diagnostic build only. One audio-thread producer, one disk consumer.
 * Fixed 1 KiB records. No file IO or allocation on the FIFO thread. */
#include <linux/fs.h>
typedef struct {
    uint64_t ns;
    int32_t type, frames, delay, avail, result, ack, late, seq;
    Frame pcm[246];
} Tap;
_Static_assert(sizeof(Tap)==1024, "capture layout");
static Tap ring[4096];
static _Atomic unsigned put, get;
static int tapfd=-1;
static unsigned serial;
static void *drain_tap(void *unused) {
    unsigned off=4096;
    while(off+65536<=134217728) {
        unsigned i=atomic_load(&get);
        if(atomic_load(&put)-i<64) { usleep(10000); continue; }
        if(pwrite(tapfd,&ring[i%4096],65536,off)!=65536) break;
        off+=65536;
        atomic_store(&get,i+64);
        if(!(i%1024)) fdatasync(tapfd);
    }
    return NULL;
}
static void start_tap(void) {
    char magic[16];
    uint64_t bytes;
    int fd=open("/dev/sdc",O_RDWR|O_CLOEXEC|O_EXCL);
    if(fd<0) return;
    if(ioctl(fd,BLKGETSIZE64,&bytes)||bytes!=134217728||
       pread(fd,magic,16,0)!=16||memcmp(magic,"CHIMERA_PCM_CAP",16)) { close(fd); return; }
    tapfd=fd;
    pthread_t t;
    if(pthread_create(&t,NULL,drain_tap,NULL)) { close(fd); tapfd=-1; return; }
    fprintf(stderr,"[HDA] tap ready\n");
}
static unsigned tap_ack,tap_late;
static void tap(int type,const Frame *data,unsigned n,int delay,int avail,int result) {
    if(tapfd<0) return;
    uint64_t stamp=now_ns();
    do {
        unsigned i=atomic_load(&put), len=n>246?246:n;
        ++serial;
        if(i-atomic_load(&get)>=4096) return;
        Tap *r=&ring[i%4096];
        r->ns=stamp; r->type=type; r->frames=len; r->delay=delay; r->avail=avail;
        r->result=result; r->ack=tap_ack; r->late=tap_late; r->seq=serial;
        if(len) { memcpy(r->pcm,data,len*4); data+=len; }
        atomic_store(&put,i+1);
        type=-abs(type); n-=len;
    } while(n);
}
