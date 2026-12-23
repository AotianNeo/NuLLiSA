#include "linux_backends.h"
#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <time.h>

static pthread_barrier_t ready;
static void *sleeper(void *arg) {
    int cpu = (int)(uintptr_t)arg;
    uint64_t seq = linux_wake_seq_cpu(cpu);
    pthread_barrier_wait(&ready);
    linux_wait_idle_cpu_us_seq(cpu, 150000, seq);
    assert(linux_wake_seq_cpu(cpu) == seq + (cpu == 3));
    return NULL;
}
int main(void) {
    pthread_t t[8];
    linux_idle_init(8);
    assert(!pthread_barrier_init(&ready, NULL, 9));
    struct timespec a,b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    for (int i = 0; i < 8; ++i) assert(!pthread_create(&t[i],NULL,sleeper,(void *)(uintptr_t)i));
    pthread_barrier_wait(&ready);
    linux_wake_cpu(3);
    for (int i = 0; i < 8; ++i) pthread_join(t[i],NULL);
    clock_gettime(CLOCK_MONOTONIC, &b);
    long ms = (b.tv_sec-a.tv_sec)*1000+(b.tv_nsec-a.tv_nsec)/1000000;
    assert(ms >= 149);
    linux_wake_all();
    for (int i = 0; i < 8; ++i) assert(linux_wake_seq_cpu(i) == (uint64_t)(1+(i==3)));
    printf("PASS cpu3 targeted, seven untouched, timeout %ld ms, global wake 8/8\n",ms);
}
