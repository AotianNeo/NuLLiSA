#include <assert.h>
#include <dirent.h>
#include "linux_pthread_compat.h"

/* Exercise the production parser, without opening the VMM or booting a VM. */
#define main unused_vmm_main
#include "../vmm/chimeravm_vmm.c"
#undef main

static int hosts;
static const char *cmdline;
static unsigned bound;
static bool live;

void bm_pci_pt_add_optin(const char *bdf) { (void)bdf; assert(0); }

long __wrap_sysconf(int name) {
    assert(name == _SC_NPROCESSORS_ONLN);
    return hosts;
}

FILE *__wrap_fopen(const char *path, const char *mode) {
    assert(!strcmp(path, "/proc/cmdline") && !strcmp(mode, "r"));
    return cmdline ? fmemopen((void *)cmdline, strlen(cmdline), "r") : NULL;
}

DIR *__real_opendir(const char *);
DIR *__wrap_opendir(const char *path) {
    assert(!strcmp(path, "/proc/irq"));
    return __real_opendir("irq");
}

int __real_pthread_setaffinity_np(pthread_t, size_t, const cpu_set_t *);
int __wrap_pthread_setaffinity_np(pthread_t thread, size_t size, const cpu_set_t *mask) {
    assert(pthread_equal(thread, pthread_self()) && size == sizeof *mask);
    if (live) return __real_pthread_setaffinity_np(thread, size, mask);
    unsigned online = 0;
    for (int i = 0; i < hosts; ++i)
        if (CPU_ISSET(i, mask)) online |= 1u << i;
    if (!online) return EINVAL;
    bound = online;
    return 0;
}

static void parse(int requested) {
    char number[16];
    snprintf(number, sizeof number, "%d", requested);
    char *argv[] = {"vmm", "--cpus", number, NULL};
    const char *disk, *net;
    parse_cmdline_flags(requested ? 3 : 1, argv, &disk, &net);
}

static void check_topology(bool enabled) {
    int first = enabled && hosts > 1;
    int capacity = hosts - first;
    unsigned housekeeping = 0;
    for (unsigned hint = 1; hint <= 5; ++hint) {
        bound = 0;
        bm_pin_worker(hint);
        unsigned cpu = !enabled && hint < (unsigned)hosts ? hint : 0;
        assert(bound == (1u << cpu));
        housekeeping |= bound;
    }
    bound = 0;
    assert(!linux_background_affinity());
    unsigned background = enabled || hosts == 1 ? 1 : ((1u << hosts) - 1) & 0x1e;
    assert(bound == background);
    housekeeping |= bound;

    /* The SVGA S3 worker explicitly tries to put itself back on 1..4. */
    cpu_set_t vsync;
    CPU_ZERO(&vsync);
    for (int i = 1; i <= 4; ++i) CPU_SET(i, &vsync);
    bound = 0;
    assert(!pthread_setaffinity_np(pthread_self(), sizeof vsync, &vsync));
    assert(bound == background);
    housekeeping |= bound;
    if (first) assert(housekeeping == 1);

    int counts[] = {0, 1, capacity, hosts, hosts + 2, CHIMERA_MAX_VCPUS + 1};
    for (unsigned i = 0; i < sizeof counts / sizeof counts[0]; ++i) {
        parse(counts[i]);
        int expected = counts[i] ? counts[i] : capacity;
        if (expected > CHIMERA_MAX_VCPUS) expected = CHIMERA_MAX_VCPUS;
        assert(g_ncpus == expected && g_topology.host_cpus == hosts);
        assert(linux_vcpu_host_cpu(g_topology, 0) == first);
        unsigned guests = 0, tpr[CHIMERA_MAX_VCPUS] = {0};
        for (int k = 0; k < g_ncpus; ++k) {
            int cpu = linux_vcpu_host_cpu(g_topology, k);
            assert(cpu == first + k % capacity);
            assert(!linux_pin_host_cpu(cpu) && bound == (1u << cpu));
            guests |= bound;
            assert(bm_irq_pick(1u << k, tpr, g_ncpus, 0) == k);
        }
        if (first) assert(!(guests & housekeeping));
        if (!counts[i]) assert(guests == ((1u << hosts) - 1) - first);
    }
}

static int woken;
void linux_wake_cpu(int cpu) { woken = cpu; }

static void check_msi_route(void) {
    /* A sparse mapping backs only the guest contexts touched by interrupt delivery. */
    g_priv = mmap(NULL, OFF_CTX_END, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    assert(g_priv != MAP_FAILED);
    parse(0);
    assert(g_ncpus == 5);
    bm_msi_init(2, 0, -1, post_message);
    uint32_t vector = 0x61, enable = 1;
    assert(bm_msi_cfg(2, 0x8c, 2, true, &vector));
    assert(bm_msi_cfg(2, 0x82, 1, true, &enable));
    for (int k = 0; k < g_ncpus; ++k) {
        g_ap_started[k] = 1;
        uint32_t addr = 0xfee00000u | ((unsigned)k << 12);
        assert(bm_msi_cfg(2, 0x84, 4, true, &addr));
        woken = -1;
        assert(bm_msi_signal(2));
        assert(woken == k && linux_vcpu_host_cpu(g_topology, k) == k + 1);
        assert(ctx_for_cpu(k)->apic_host_irr[vector >> 5] == (1u << (vector & 31)));
    }
    woken = -1;
    irq_fast_notify();
    assert(woken == 0);
    assert(!munmap(g_priv, OFF_CTX_END));
    g_priv = NULL;
}

static void check_live_affinity(void) {
    cpu_set_t available, actual;
    assert(!pthread_getaffinity_np(pthread_self(), sizeof available, &available));
    if (!CPU_ISSET(0, &available) || !CPU_ISSET(1, &available)) {
        puts("Live affinity skipped (requires Docker CPUs 0 and 1)");
        return;
    }
    live = true;
    assert(!unsetenv("CHIMERA_RESERVE_CPU0"));
    for (int i = 0; i < 2; ++i) {
        assert(!linux_pin_host_cpu(linux_vcpu_host_cpu(linux_cpu_plan(2, 0), 0)));
        assert(sched_getcpu() == 1);
        if (i) bm_pin_worker(5);
        else assert(!linux_background_affinity());
        assert(!pthread_getaffinity_np(pthread_self(), sizeof actual, &actual));
        assert(CPU_COUNT(&actual) == 1 && CPU_ISSET(0, &actual));
    }
    assert(!__real_pthread_setaffinity_np(pthread_self(), sizeof available, &available));
    puts("Live Docker BSP -> background and PCI affinity PASS");
}

int main(void) {
    const int sizes[] = {1, 2, 4, 6, 8};
    for (unsigned i = 0; i < sizeof sizes / sizeof sizes[0]; ++i) {
        hosts = sizes[i];
        assert(!unsetenv("CHIMERA_RESERVE_CPU0"));
        check_topology(true);
        assert(!setenv("CHIMERA_RESERVE_CPU0", "1", 1));
        check_topology(true);
        assert(!setenv("CHIMERA_RESERVE_CPU0", "0", 1));
        check_topology(false);
    }
    assert(!unsetenv("CHIMERA_RESERVE_CPU0"));
    assert(linux_cpu_plan(-1, 0).guest_vcpus == 1);
    assert(linux_cpu_plan(64, 0).guest_vcpus == CHIMERA_MAX_VCPUS);
    hosts = 6;
    cmdline = "console=ttyS0 chimeravm_cpus=4 quiet";
    parse(0);
    assert(g_ncpus == 4);
    parse(2);
    assert(g_ncpus == 2);
    cmdline = NULL;
    check_msi_route();
    check_live_affinity();
    puts("CPU topology, CLI, worker masks and guest IRQ destinations PASS");
}
