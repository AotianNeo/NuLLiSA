#include "../kmod/bm_ram_map.h"
/*
 * bm_e1000.c — Virtual Intel PRO/1000 MT (82540EM, PCI 0:3.0, 8086:100E, GSI 10)
 * bridged directly to bm_host_net (PD 27 live virtio-net 1af4:1000 @ 0x14010000).
 * Works out-of-the-box with Windows 10 inbox Intel PRO/1000 driver (zero extra install!).
 */
#include "bm_e1000.h"
#include "bm_host_net.h"
#include "fb_console.h"
#include "linux_backends.h"
#include <pthread.h>
#include <string.h>

/* E1000 MMIO registers */
#define E1000_CTRL      0x0000U
#define E1000_STATUS    0x0008U
#define E1000_EECD      0x0010U
#define E1000_EERD      0x0014U
#define E1000_CTRL_EXT  0x0018U
#define E1000_FLA       0x001CU
#define E1000_MDIC      0x0020U
#define E1000_FCAL      0x0028U
#define E1000_FCAH      0x002CU
#define E1000_FCT       0x0030U
#define E1000_VET       0x0038U
#define E1000_ICR       0x00C0U
#define E1000_ITR       0x00C4U
#define E1000_ICS       0x00C8U
#define E1000_IMS       0x00D0U
#define E1000_IMC       0x00D8U
#define E1000_RCTL      0x0100U
#define E1000_FCTTV     0x0170U
#define E1000_TCTL      0x0400U
#define E1000_TIPG      0x0410U
#define E1000_PBA       0x1000U
#define E1000_RDBAL     0x2800U
#define E1000_RDBAH     0x2804U
#define E1000_RDLEN     0x2808U
#define E1000_RDH       0x2810U
#define E1000_RDT       0x2818U
#define E1000_RDTR      0x2820U
#define E1000_RXDCTL    0x2828U
#define E1000_RADV      0x282CU
#define E1000_TDBAL     0x3800U
#define E1000_TDBAH     0x3804U
#define E1000_TDLEN     0x3808U
#define E1000_TDH       0x3810U
#define E1000_TDT       0x3818U
#define E1000_TIDV      0x3820U
#define E1000_TXDCTL    0x3828U
#define E1000_TADV      0x382CU
#define E1000_RXCSUM    0x5000U
#define E1000_MTA_BASE  0x5200U
#define E1000_RAL0      0x5400U
#define E1000_RAH0      0x5404U
#define E1000_MANC      0x5820U
#define E1000_LEDCTL    0x0E00U

#define ICR_TXDW  (1U << 0)
#define ICR_TXQE  (1U << 1)
#define ICR_LSC   (1U << 2)
#define ICR_RXDMT (1U << 4)
#define ICR_RXO   (1U << 6)
#define ICR_RXT0  (1U << 7)

static pthread_mutex_t g_e1000_mu = PTHREAD_MUTEX_INITIALIZER;
static void    (*g_irq_notify)(void) = NULL;
static bool      g_irq_pend = false;
static bool      g_rx_ready = false;

static uint8_t  *g_ram = 0;
static uint64_t  g_ram_size = 0;
static uint8_t   g_mac[6] = {0x00, 0x1C, 0x42, 0x79, 0x47, 0x7A};
static uint32_t  g_pci_cmd = 0x0007U;
static uint32_t  g_bar0 = (uint32_t)BM_E1000_BAR0_DEFAULT;
static uint32_t  g_bar1 = BM_E1000_BAR1_DEFAULT;
static uint32_t  g_io_addr = 0;

static uint16_t  g_eeprom[256];
static uint16_t  g_phy[32];
static uint32_t  g_ctrl = 0x00000040U; /* SLU */
static uint32_t  g_ctrl_ext = 0;
static uint32_t  g_eecd = 0x00000700U; /* PRES | AUTO_RD | SIZE (93C66 256w, 8-bit addr) */
static uint32_t  g_ee_shift = 0, g_ee_bits = 0, g_ee_reading = 0, g_ee_out = 0, g_ee_out_bit = 0;
static uint32_t  g_eerd = 0;
static uint32_t  g_mdic = 0;
static uint32_t  g_icr = 0, g_ims = 0, g_itr = 0;
static uint32_t  g_rctl = 0, g_tctl = 0, g_tipg = 0x0060200AU;
static uint32_t  g_rdbal = 0, g_rdbah = 0, g_rdlen = 0, g_rdh = 0, g_rdt = 0, g_rdtr = 0, g_rxdctl = 0, g_radv = 0;
static uint32_t  g_tdbal = 0, g_tdbah = 0, g_tdlen = 0, g_tdh = 0, g_tdt = 0, g_tidv = 0, g_txdctl = 0, g_tadv = 0;
static uint32_t  g_pba = 0x00100030U, g_rxcsum = 0, g_vet = 0x8100U, g_manc = 0, g_ledctl = 0;
static uint32_t  g_mta[128];
static uint32_t  g_ra[32]; /* 16 RAL/RAH pairs */

/* Extended TX context state (82540EM DTYP=0 checksum offload) */
static uint8_t   g_tx_buf[16384];
static uint32_t  g_tx_len = 0;
static uint8_t   g_tx_ipcss = 0, g_tx_ipcso = 0, g_tx_tucss = 0, g_tx_tucso = 0;
static uint16_t  g_tx_ipcse = 0, g_tx_tucse = 0, g_tx_mss = 1460;
static uint8_t   g_tx_popts = 0;
static uint32_t  g_tx_tucse_is_tcp = 0;

static uint16_t ipv4_hdr_csum(const uint8_t *ip, uint32_t ihl) {
    uint32_t sum = 0;
    for (uint32_t i = 0; i < ihl; i += 2) {
        if (i == 10) continue;
        sum += ((uint32_t)ip[i] << 8) | ip[i + 1];
    }
    while (sum >> 16) sum = (sum & 0xFFFFU) + (sum >> 16);
    return (uint16_t)(~sum);
}

static uint16_t tcp_ipv4_csum(const uint8_t *ip, uint32_t ihl, const uint8_t *tcp, uint32_t tlen) {
    (void)ihl;
    uint32_t sum = 0;
    /* Pseudo-header: src IP, dst IP, 0, proto(6), tcp len */
    for (uint32_t i = 12; i < 20; i += 2) sum += ((uint32_t)ip[i] << 8) | ip[i + 1];
    sum += 6U + tlen;
    for (uint32_t i = 0; i + 1 < tlen; i += 2) {
        if (i == 16) continue;
        sum += ((uint32_t)tcp[i] << 8) | tcp[i + 1];
    }
    if (tlen & 1U) sum += (uint32_t)tcp[tlen - 1] << 8;
    while (sum >> 16) sum = (sum & 0xFFFFU) + (sum >> 16);
    return (uint16_t)(~sum);
}

static bool tx_send_tso_or_raw(uint8_t *buf, uint32_t len) {
    if (len <= 1514U) return bm_host_net_send(buf, len);
    if (len >= 54U && buf[12] == 0x08 && buf[13] == 0x00 && buf[23] == 6) {
        uint32_t ihl = (uint32_t)(buf[14] & 0x0FU) * 4U;
        if (ihl < 20U || 14U + ihl + 20U > len) return false;
        uint32_t th_off = 14U + ihl;
        uint32_t doff = (uint32_t)(buf[th_off + 12] >> 4) * 4U;
        if (doff < 20U || th_off + doff >= len) return false;
        uint32_t hdr = th_off + doff;
        uint32_t payload = len - hdr;
        uint32_t mss = (g_tx_mss >= 64U && g_tx_mss <= 1460U) ? g_tx_mss : 1460U;
        if (hdr + mss > 1514U) mss = 1514U - hdr;
        uint16_t ip_id = (uint16_t)(((uint16_t)buf[18] << 8) | buf[19]);
        uint32_t seq = ((uint32_t)buf[th_off + 4] << 24) | ((uint32_t)buf[th_off + 5] << 16) |
                       ((uint32_t)buf[th_off + 6] << 8) | buf[th_off + 7];
        uint8_t orig_flags = buf[th_off + 13];
        uint8_t seg[1536];
        uint32_t off = 0;
        bool ok = true;
        while (off < payload) {
            uint32_t chunk = (payload - off > mss) ? mss : (payload - off);
            bool last = (off + chunk == payload);
            memcpy(seg, buf, hdr);
            memcpy(seg + hdr, buf + hdr + off, chunk);
            uint32_t ip_tot = ihl + doff + chunk;
            seg[16] = (uint8_t)(ip_tot >> 8); seg[17] = (uint8_t)(ip_tot & 0xFFU);
            seg[18] = (uint8_t)(ip_id >> 8);  seg[19] = (uint8_t)(ip_id & 0xFFU);
            uint32_t s = seq + off;
            seg[th_off + 4] = (uint8_t)(s >> 24); seg[th_off + 5] = (uint8_t)(s >> 16);
            seg[th_off + 6] = (uint8_t)(s >> 8);  seg[th_off + 7] = (uint8_t)(s & 0xFFU);
            uint8_t fl = orig_flags;
            if (!last) fl &= (uint8_t)~0x09U; /* clear FIN/PSH on non-last */
            if (off > 0) fl &= (uint8_t)~0x80U; /* clear CWR after first */
            seg[th_off + 13] = fl;
            uint16_t ics = ipv4_hdr_csum(seg + 14, ihl);
            seg[24] = (uint8_t)(ics >> 8); seg[25] = (uint8_t)(ics & 0xFFU);
            uint16_t tcs = tcp_ipv4_csum(seg + 14, ihl, seg + th_off, doff + chunk);
            seg[th_off + 16] = (uint8_t)(tcs >> 8); seg[th_off + 17] = (uint8_t)(tcs & 0xFFU);
            if (!bm_host_net_send(seg, hdr + chunk)) ok = false;
            off += chunk;
            ip_id++;
        }
        return ok;
    }
    return false;
}

static void csum_add_range(uint8_t *buf, uint32_t pkt_len, uint32_t start, uint32_t end, uint32_t out_off) {
    if (end == 0 || end >= pkt_len) end = pkt_len - 1U;
    if (start >= pkt_len || out_off + 2U > pkt_len || end < start) return;
    uint32_t sum = 0;
    uint32_t i = start;
    while (i + 1U <= end) {
        sum += ((uint32_t)buf[i] << 8) | (uint32_t)buf[i + 1U];
        i += 2U;
    }
    if (i == end) sum += ((uint32_t)buf[i] << 8);
    while (sum >> 16) sum = (sum & 0xFFFFU) + (sum >> 16);
    uint16_t res = (uint16_t)(~sum);
    buf[out_off]     = (uint8_t)(res >> 8);
    buf[out_off + 1] = (uint8_t)(res & 0xFFU);
}
static uint8_t   g_rx_buf[2048];
static uint64_t  g_tx_cnt = 0, g_rx_cnt = 0, g_tx_drop = 0, g_rx_drop = 0;
static uint64_t  g_cfg_r = 0, g_cfg_w = 0, g_mmio_r = 0, g_mmio_w = 0;
static uint32_t  g_last_reg = 0;
static void pkt_log(const char *dir, const uint8_t *p, uint32_t len) { (void)dir; (void)p; (void)len; }
static void e_tr(const char *tag, uint32_t r, uint32_t v) { (void)tag; (void)r; (void)v; }

void bm_e1000_set_irq_notify(void (*fn)(void)) {
    __atomic_store_n(&g_irq_notify, fn, __ATOMIC_RELEASE);
}

static inline void e1000_fire_irq_notify(void) {
    void (*fn)(void) = __atomic_load_n(&g_irq_notify, __ATOMIC_ACQUIRE);
    if (fn) fn();
    else linux_wake_signal();
}

static inline void e1000_sync_shadows_locked(void) {
    bool pend = (g_icr & g_ims) != 0;
    uint32_t ndesc = g_rdlen / 16U;
    bool rx_ok = (g_ram != NULL) && ((g_rctl & 2U) != 0) && (ndesc > 1U) &&
                 (g_rdh != g_rdt) && !((((g_rdh + 1U) % ndesc) == g_rdt) && ((g_icr & ICR_RXO) != 0));
    __atomic_store_n(&g_irq_pend, pend, __ATOMIC_RELEASE);
    __atomic_store_n(&g_rx_ready, rx_ok, __ATOMIC_RELEASE);
}

static void build_eeprom(void) {
    memset(g_eeprom, 0, sizeof(g_eeprom));
    g_eeprom[0] = (uint16_t)g_mac[0] | ((uint16_t)g_mac[1] << 8);
    g_eeprom[1] = (uint16_t)g_mac[2] | ((uint16_t)g_mac[3] << 8);
    g_eeprom[2] = (uint16_t)g_mac[4] | ((uint16_t)g_mac[5] << 8);
    g_eeprom[0x03] = 0x0000U;
    g_eeprom[0x0A] = 0x0000U; /* INIT_CONTROL1 */
    g_eeprom[0x0B] = 0x001EU; /* Subsystem ID */
    g_eeprom[0x0C] = 0x8086U; /* Subsystem Vendor ID */
    g_eeprom[0x0D] = 0x100EU; /* Device ID */
    g_eeprom[0x0F] = 0x0400U; /* INIT_CONTROL2 */
    uint16_t sum = 0;
    for (int i = 0; i < 0x3F; i++) sum = (uint16_t)(sum + g_eeprom[i]);
    g_eeprom[0x3F] = (uint16_t)(0xBABA - sum);
}

static void init_phy(void) {
    memset(g_phy, 0, sizeof(g_phy));
    g_phy[0]  = 0x1140U; /* BMCR: Auto-neg enable, full duplex, 1000M */
    g_phy[1]  = 0x796DU; /* BMSR: Link up, AN complete */
    g_phy[2]  = 0x0141U; /* PHY ID1 (Marvell 88E1011) */
    g_phy[3]  = 0x0C20U; /* PHY ID2 */
    g_phy[4]  = 0x0DE1U; /* ANAR */
    g_phy[5]  = 0x45E1U; /* ANLPAR */
    g_phy[9]  = 0x0200U; /* 1000BASE-T Ctrl */
    g_phy[10] = 0x3800U; /* 1000BASE-T Status: FD ok */
    g_phy[16] = 0x0060U; /* PSSR */
    g_phy[17] = 0xAC00U; /* Link up, 1000 Mbps FD */
}

static void e1000_reset_regs(void) {
    g_ctrl = 0x00000040U;
    g_ctrl_ext = 0;
    g_icr = 0; g_ims = 0;
    g_rctl = 0; g_tctl = 0;
    g_rdbal = g_rdbah = g_rdlen = g_rdh = g_rdt = 0;
    g_tdbal = g_tdbah = g_tdlen = g_tdh = g_tdt = 0;
    g_tx_len = 0;
    memset(g_mta, 0, sizeof(g_mta));
    memset(g_ra, 0, sizeof(g_ra));
    g_ra[0] = (uint32_t)g_mac[0] | ((uint32_t)g_mac[1] << 8) | ((uint32_t)g_mac[2] << 16) | ((uint32_t)g_mac[3] << 24);
    g_ra[1] = (uint32_t)g_mac[4] | ((uint32_t)g_mac[5] << 8) | (1U << 31); /* AV=1 */
    e1000_sync_shadows_locked();
}

void bm_e1000_init(uint8_t *ram, uint64_t ram_size, const uint8_t mac[6]) {
    pthread_mutex_lock(&g_e1000_mu);
    g_ram = ram;
    g_ram_size = ram_size;
    if (mac) memcpy(g_mac, mac, 6);
    build_eeprom();
    init_phy();
    e1000_reset_regs();
    __atomic_store_n(&g_pci_cmd, g_pci_cmd, __ATOMIC_RELEASE);
    __atomic_store_n(&g_bar0, g_bar0, __ATOMIC_RELEASE);
    __atomic_store_n(&g_bar1, g_bar1, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&g_e1000_mu);
    fb_console_puts("[E1000] 8086:100E @ 0:3.0 BAR0=");
    fb_console_put_hex(BM_E1000_BAR0_DEFAULT);
    fb_console_puts(" GSI=10\n");
}

static void set_icr(uint32_t bits) {
    g_icr |= bits;
    e1000_sync_shadows_locked();
}

static uint32_t rx_buf_size(void) {
    uint32_t bsz = (g_rctl >> 16) & 3U;
    uint32_t bsex = (g_rctl >> 25) & 1U;
    if (!bsex) {
        if (bsz == 0) return 2048;
        if (bsz == 1) return 1024;
        if (bsz == 2) return 512;
        return 256;
    } else {
        if (bsz == 1) return 16384;
        if (bsz == 2) return 8192;
        if (bsz == 3) return 4096;
        return 2048;
    }
}

static bool rx_match_filter(const uint8_t *pkt, uint32_t len) {
    if (len < 6) return false;
    if (g_rctl & (1U << 3)) return true; /* UPE: unicast promisc */
    bool is_bcast = (pkt[0]==0xFF && pkt[1]==0xFF && pkt[2]==0xFF && pkt[3]==0xFF && pkt[4]==0xFF && pkt[5]==0xFF);
    if (is_bcast) return (g_rctl & (1U << 15)) != 0; /* BAM */
    if (pkt[0] & 1U) {
        if (g_rctl & (1U << 4)) return true; /* MPE: multicast promisc */
        return true; /* allow multicast for IPv6/mDNS/DHCP friendliness */
    }
    for (int i = 0; i < 16; i++) {
        uint32_t rah = g_ra[i * 2 + 1];
        if (!(rah & (1U << 31))) continue;
        uint32_t ral = g_ra[i * 2];
        uint8_t addr[6] = {
            (uint8_t)ral, (uint8_t)(ral >> 8), (uint8_t)(ral >> 16), (uint8_t)(ral >> 24),
            (uint8_t)rah, (uint8_t)(rah >> 8)
        };
        if (memcmp(pkt, addr, 6) == 0) return true;
    }
    return false;
}

static void tx_process(void) {
    if (!(g_tctl & 2U)) return; /* TCTL.EN */
    if (!g_ram || g_tdlen < 16) return;
    uint64_t base = ((uint64_t)g_tdbah << 32) | g_tdbal;
    uint32_t ndesc = g_tdlen / 16U;
    if (ndesc == 0 || g_tdt >= ndesc) return;

    int limit = 64;
    while (g_tdh != g_tdt && limit-- > 0) {
        uint64_t dpa = base + (uint64_t)g_tdh * 16ULL;
        if (!bm_span(dpa,16,g_ram_size)) break;
        uint8_t *d = g_ram + dpa;
        uint64_t addr = *(uint64_t *)(d + 0);
        uint32_t dw2  = *(uint32_t *)(d + 8);
        uint32_t dw3  = *(uint32_t *)(d + 12);
        uint8_t  cmd  = (uint8_t)(dw2 >> 24);
        bool     dext = (cmd & 0x20U) != 0;

        if (dext && ((dw2 >> 20) & 0xFU) == 0U) {
            /* Context descriptor: capture IP/TCP/UDP checksum offload + MSS */
            g_tx_ipcss = d[0]; g_tx_ipcso = d[1]; g_tx_ipcse = *(uint16_t *)(d + 2);
            g_tx_tucss = d[4]; g_tx_tucso = d[5]; g_tx_tucse = *(uint16_t *)(d + 6);
            g_tx_tucse_is_tcp = (dw2 >> 24) & 1U;
            uint16_t mss = *(uint16_t *)(d + 14);
            if (mss >= 64U && mss <= 1460U) g_tx_mss = mss;
            if (cmd & 0x08U) d[12] |= 0x01U;
        } else {
            uint32_t len = dext ? (dw2 & 0xFFFFFU) : (dw2 & 0xFFFFU);
            if (g_tx_len == 0) g_tx_popts = dext ? d[13] : 0;
            else if (dext) g_tx_popts |= d[13];
            if (len > 0 && bm_span(addr,len,g_ram_size) && g_tx_len + len <= sizeof(g_tx_buf)) {
                memcpy(g_tx_buf + g_tx_len, g_ram + addr, len);
                g_tx_len += len;
            }
            if (cmd & 0x01U) { /* EOP */
                if (g_tx_len > 0) {
                    if (g_tx_len <= 1514U) {
                        if (g_tx_popts & 0x01U)
                            csum_add_range(g_tx_buf, g_tx_len, g_tx_ipcss, g_tx_ipcse, g_tx_ipcso);
                        if (g_tx_popts & 0x02U)
                            csum_add_range(g_tx_buf, g_tx_len, g_tx_tucss, g_tx_tucse, g_tx_tucso);
                    }
                    if (tx_send_tso_or_raw(g_tx_buf, g_tx_len)) g_tx_cnt++;
                    else g_tx_drop++;
                    g_tx_len = 0;
                    g_tx_popts = 0;
                }
            }
            if (cmd & 0x08U) { /* RS */
                d[12] |= 0x01U; /* DD */
                set_icr(ICR_TXDW);
            }
        }
        (void)dw3;
        g_tdh = (g_tdh + 1U) % ndesc;
    }
    if (g_tdh == g_tdt) set_icr(ICR_TXQE);
}

void bm_e1000_poll(void) {
    if (!__atomic_load_n(&g_rx_ready, __ATOMIC_ACQUIRE) || !bm_host_net_ready()) return;
    if (pthread_mutex_trylock(&g_e1000_mu) != 0) return;

    if (!g_ram || !(g_rctl & 2U) || g_rdlen < 16 || g_rdh == g_rdt) {
        e1000_sync_shadows_locked();
        pthread_mutex_unlock(&g_e1000_mu);
        return;
    }
    uint64_t base = ((uint64_t)g_rdbah << 32) | g_rdbal;
    uint32_t ndesc = g_rdlen / 16U;
    if (ndesc == 0) {
        e1000_sync_shadows_locked();
        pthread_mutex_unlock(&g_e1000_mu);
        return;
    }

    bool was_pend = g_irq_pend;
    int budget = 8;
    bool got = false;
    while (budget-- > 0) {
        uint32_t next_h = (g_rdh + 1U) % ndesc;
        if (next_h == g_rdt) {
            set_icr(ICR_RXO);
            break;
        }
        int flen = bm_host_net_recv(g_rx_buf, 1536);
        if (flen <= 0) break;
        if (!rx_match_filter(g_rx_buf, (uint32_t)flen)) continue;

        uint64_t dpa = base + (uint64_t)g_rdh * 16ULL;
        if (!bm_span(dpa,16,g_ram_size)) break;
        uint8_t *d = g_ram + dpa;
        uint64_t baddr = *(uint64_t *)(d + 0);
        uint32_t maxb = rx_buf_size();
        uint32_t out_len = (uint32_t)flen;
        if (!(g_rctl & (1U << 26)) && out_len + 4U <= sizeof(g_rx_buf)) {
            /* If SECRC is clear, hardware appends 4-byte FCS so guest doesn't trim payload! */
            memset(g_rx_buf + out_len, 0, 4);
            out_len += 4U;
        }
        uint32_t cpy = (out_len < maxb) ? out_len : maxb;
        if (bm_span(baddr,cpy,g_ram_size)) {
            pkt_log("RX", g_rx_buf, (uint32_t)flen);
            memcpy(g_ram + baddr, g_rx_buf, cpy);
            *(uint16_t *)(d + 8) = (uint16_t)cpy;
            *(uint16_t *)(d + 10) = 0; /* checksum */
            d[12] = 0x03U;             /* DD | EOP */
            d[13] = 0;                 /* errors */
            *(uint16_t *)(d + 14) = 0; /* special */
            g_rdh = next_h;
            g_rx_cnt++;
            got = true;
        } else {
            g_rx_drop++;
        }
    }
    if (got) set_icr(ICR_RXT0);
    else e1000_sync_shadows_locked();
    bool notify = g_irq_pend && (!was_pend || got);
    pthread_mutex_unlock(&g_e1000_mu);
    if (notify) e1000_fire_irq_notify();
}

static uint32_t reg_read32(uint32_t off) {
    off &= 0x1FFFFU;
    if (off >= E1000_MTA_BASE && off < E1000_MTA_BASE + 512) return g_mta[(off - E1000_MTA_BASE) >> 2];
    if (off >= E1000_RAL0 && off < E1000_RAL0 + 128) return g_ra[(off - E1000_RAL0) >> 2];
    switch (off) {
    case E1000_CTRL:     return g_ctrl;
    case E1000_STATUS:   return bm_host_net_link_up() ? 0x00080083U : 0x00080081U; /* LU=1, FD=1, 1000M */
    case E1000_EECD:     return g_eecd | 0x00000700U; /* PRES | AUTO_RD | SIZE (93C66) */
    case E1000_EERD:     return g_eerd;
    case E1000_CTRL_EXT: return g_ctrl_ext;
    case E1000_FLA:      return 0;
    case E1000_MDIC:     return g_mdic;
    case E1000_ICR: {
        uint32_t v = g_icr;
        if (v != 0) {
            g_icr = 0;
            e1000_sync_shadows_locked();
        }
        return v;
    }
    case E1000_ITR:      return g_itr;
    case E1000_IMS:      return g_ims;
    case E1000_RCTL:     return g_rctl;
    case E1000_TCTL:     return g_tctl;
    case E1000_TIPG:     return g_tipg;
    case E1000_PBA:      return g_pba;
    case E1000_RDBAL:    return g_rdbal;
    case E1000_RDBAH:    return g_rdbah;
    case E1000_RDLEN:    return g_rdlen;
    case E1000_RDH:      return g_rdh;
    case E1000_RDT:      return g_rdt;
    case E1000_RDTR:     return g_rdtr;
    case E1000_RXDCTL:   return g_rxdctl;
    case E1000_RADV:     return g_radv;
    case E1000_TDBAL:    return g_tdbal;
    case E1000_TDBAH:    return g_tdbah;
    case E1000_TDLEN:    return g_tdlen;
    case E1000_TDH:      return g_tdh;
    case E1000_TDT:      return g_tdt;
    case E1000_TIDV:     return g_tidv;
    case E1000_TXDCTL:   return g_txdctl;
    case E1000_TADV:     return g_tadv;
    case E1000_RXCSUM:   return g_rxcsum;
    case E1000_VET:      return g_vet;
    case E1000_MANC:     return g_manc;
    case E1000_LEDCTL:   return g_ledctl;
    default:             return 0;
    }
}

static void reg_write32(uint32_t off, uint32_t v) {
    off &= 0x1FFFFU;
    if (off >= E1000_MTA_BASE && off < E1000_MTA_BASE + 512) { g_mta[(off - E1000_MTA_BASE) >> 2] = v; return; }
    if (off >= E1000_RAL0 && off < E1000_RAL0 + 128) { g_ra[(off - E1000_RAL0) >> 2] = v; return; }
    switch (off) {
    case E1000_CTRL:
        if (v & (1U << 26)) e1000_reset_regs(); /* RST */
        else g_ctrl = v;
        break;
    case E1000_EECD: {
        uint32_t old = g_eecd;
        uint32_t nxt = (v & 0x00000047U) | 0x00000700U; /* keep REQ/DI/CS/SK, set PRES|AUTO_RD|SIZE */
        if (v & 0x40U) nxt |= 0x80U;                    /* REQ -> immediate GNT */
        if (!(v & 0x02U)) {                             /* CS low: reset 93C66 Microwire */
            g_ee_shift = g_ee_bits = g_ee_reading = g_ee_out = g_ee_out_bit = 0;
        } else if (!(old & 0x01U) && (v & 0x01U)) {     /* rising edge of SK while CS=1 */
            if (!g_ee_reading) {
                uint32_t di = (v >> 2) & 1U;
                g_ee_shift = ((g_ee_shift << 1) | di) & 0x7FFU;
                g_ee_bits++;
                if (g_ee_bits == 11 && (g_ee_shift & 0x700U) == 0x600U) {
                    g_ee_reading = 1;
                    g_ee_out = g_eeprom[g_ee_shift & 0xFFU];
                    g_ee_out_bit = 16;
                } else if (g_ee_shift == 0 && g_ee_bits > 0) {
                    g_ee_bits = 0; /* ignore leading 0s before start bit */
                }
            } else if (g_ee_out_bit > 0) {
                g_ee_out_bit--;
            }
        }
        if (g_ee_reading && g_ee_out_bit < 16 && ((g_ee_out >> g_ee_out_bit) & 1U))
            nxt |= 0x08U; /* DO */
        g_eecd = nxt;
        break;
    }
    case E1000_EERD: {
        uint32_t addr = (v >> 8) & 0x3FU;
        uint32_t data = g_eeprom[addr];
        g_eerd = (data << 16) | (addr << 8) | 0x10U | (v & 1U); /* DONE=bit 4 (82540EM) */
        break;
    }
    case E1000_CTRL_EXT: g_ctrl_ext = v; break;
    case E1000_MDIC: {
        uint32_t reg = (v >> 16) & 0x1FU;
        uint32_t op  = (v >> 26) & 3U;
        if (op == 2U) { /* READ */
            g_mdic = (v & 0x0FFF0000U) | g_phy[reg] | (1U << 28); /* READY */
        } else if (op == 1U) { /* WRITE */
            g_phy[reg] = (uint16_t)(v & 0xFFFFU);
            g_mdic = v | (1U << 28);
        } else {
            g_mdic = v | (1U << 28);
        }
        break;
    }
    case E1000_ICR:      g_icr &= ~v; break;
    case E1000_ITR:      g_itr = v; break;
    case E1000_ICS:      g_icr |= v; break;
    case E1000_IMS:      g_ims |= v; break;
    case E1000_IMC:      g_ims &= ~v; break;
    case E1000_RCTL:     g_rctl = v; break;
    case E1000_TCTL:     g_tctl = v; break;
    case E1000_TIPG:     g_tipg = v; break;
    case E1000_PBA:      g_pba = v; break;
    case E1000_RDBAL:    g_rdbal = v & ~0xFU; break;
    case E1000_RDBAH:    g_rdbah = v; break;
    case E1000_RDLEN:    g_rdlen = v & ~0x7FU; break;
    case E1000_RDH:      g_rdh = v; break;
    case E1000_RDT:      g_rdt = v; break;
    case E1000_RDTR:     g_rdtr = v; break;
    case E1000_RXDCTL:   g_rxdctl = v; break;
    case E1000_RADV:     g_radv = v; break;
    case E1000_TDBAL:    g_tdbal = v & ~0xFU; break;
    case E1000_TDBAH:    g_tdbah = v; break;
    case E1000_TDLEN:    g_tdlen = v & ~0x7FU; break;
    case E1000_TDH:      g_tdh = v; break;
    case E1000_TDT:      g_tdt = v; tx_process(); break;
    case E1000_TIDV:     g_tidv = v; break;
    case E1000_TXDCTL:   g_txdctl = v; break;
    case E1000_TADV:     g_tadv = v; break;
    case E1000_RXCSUM:   g_rxcsum = v; break;
    case E1000_VET:      g_vet = v; break;
    case E1000_MANC:     g_manc = v; break;
    case E1000_LEDCTL:   g_ledctl = v; break;
    default: break;
    }
    e1000_sync_shadows_locked();
}

uint32_t bm_e1000_pci_read(uint32_t reg, int size) {
    pthread_mutex_lock(&g_e1000_mu);
    g_cfg_r++;
    uint32_t val = 0;
    switch (reg & ~3U) {
    case 0x00: val = 0x100E8086U; break; /* Intel 82540EM PRO/1000 MT */
    case 0x04: val = (0x00100000U << 0) | (g_pci_cmd & 0xFFFFU); break; /* CAP list bit? 0x00000000 */
    case 0x08: val = 0x02000003U; break; /* Ethernet controller, rev 3 */
    case 0x0C: val = 0x00000000U; break;
    case 0x10: val = g_bar0; break;      /* BAR0: 128 KiB MMIO */
    case 0x14: val = g_bar1 | 1U; break; /* BAR1: 64 B I/O */
    case 0x2C: val = 0x001E8086U; break; /* Subsys Intel PRO/1000 MT */
    case 0x3C: val = 0x0000010AU; break; /* INTA#, IRQ 10 */
    default:   val = 0; break;
    }
    pthread_mutex_unlock(&g_e1000_mu);
    if ((reg & ~3U) == 0x04) val &= ~0x00100000U;
    val >>= ((reg & 3U) * 8U);
    if (size == 1) return val & 0xFFU;
    if (size == 2) return val & 0xFFFFU;
    return val;
}

void bm_e1000_pci_write(uint32_t reg, int size, uint32_t val) {
    pthread_mutex_lock(&g_e1000_mu);
    g_cfg_w++;
    e_tr("CW", (reg << 8) | (uint32_t)size, val);
    if (reg == 0x04 && size >= 1) {
        __atomic_store_n(&g_pci_cmd, (g_pci_cmd & ~0xFFU) | (val & 0x07U), __ATOMIC_RELEASE);
    } else if (reg == 0x05) {
        /* high byte of command register: ignore */
    } else if (reg == 0x06 || reg == 0x07) {
        /* PCI_STATUS write-1-to-clear: do NOT clobber g_pci_cmd! */
    } else if (reg == 0x10 && size == 4) {
        uint32_t nb0 = (val == 0xFFFFFFFFU) ? ~(uint32_t)(BM_E1000_BAR0_SIZE - 1U)
                                            : (val & ~(uint32_t)(BM_E1000_BAR0_SIZE - 1U));
        __atomic_store_n(&g_bar0, nb0, __ATOMIC_RELEASE);
    } else if (reg == 0x14 && size == 4) {
        uint32_t nb1 = (val == 0xFFFFFFFFU) ? (~(uint32_t)(BM_E1000_BAR1_SIZE - 1U) | 1U)
                                            : ((val & ~(uint32_t)(BM_E1000_BAR1_SIZE - 1U)) | 1U);
        __atomic_store_n(&g_bar1, nb1, __ATOMIC_RELEASE);
    }
    pthread_mutex_unlock(&g_e1000_mu);
}

bool bm_e1000_mmio_hit(uint64_t gpa) {
    if (!(__atomic_load_n(&g_pci_cmd, __ATOMIC_ACQUIRE) & 2U)) return false;
    uint64_t base = (uint64_t)(__atomic_load_n(&g_bar0, __ATOMIC_ACQUIRE) & ~0xFU);
    return base != 0 && gpa >= base && gpa < base + BM_E1000_BAR0_SIZE;
}
uint64_t bm_e1000_mmio_read(uint64_t gpa, int size) {
    pthread_mutex_lock(&g_e1000_mu);
    g_mmio_r++;
    uint32_t base = g_bar0 & ~0xFU;
    uint32_t off = (uint32_t)(gpa - base);
    g_last_reg = off;
    uint32_t v = reg_read32(off);
    pthread_mutex_unlock(&g_e1000_mu);
    if (off == 0x0000 || off == 0x0008 || off == 0x0014 ||
        off == 0x0020 || off == 0x00D0 || off == 0x5400 || off == 0x5404)
        e_tr("MR", off, v);
    if (size == 1) return v & 0xFFU;
    if (size == 2) return v & 0xFFFFU;
    return v;
}
void bm_e1000_mmio_write(uint64_t gpa, int size, uint64_t val) {
    (void)size;
    pthread_mutex_lock(&g_e1000_mu);
    bool was_pend = g_irq_pend;
    g_mmio_w++;
    uint32_t base = g_bar0 & ~0xFU;
    uint32_t off = (uint32_t)(gpa - base);
    g_last_reg = off;
    if (off != 0x0010) e_tr("MW", off, (uint32_t)val);
    reg_write32(off, (uint32_t)val);
    bool notify = (!was_pend && g_irq_pend);
    pthread_mutex_unlock(&g_e1000_mu);
    if (notify) e1000_fire_irq_notify();
}

bool bm_e1000_io_hit(uint16_t port) {
    if (!(__atomic_load_n(&g_pci_cmd, __ATOMIC_ACQUIRE) & 1U)) return false;
    uint32_t base = __atomic_load_n(&g_bar1, __ATOMIC_ACQUIRE) & ~0x3U;
    return base != 0 && port >= base && (uint32_t)port < base + BM_E1000_BAR1_SIZE;
}
uint32_t bm_e1000_io_read(uint16_t port, int size) {
    (void)size;
    pthread_mutex_lock(&g_e1000_mu);
    uint32_t off = (uint32_t)port - (g_bar1 & ~0x3U);
    uint32_t v = 0;
    if (off == 0) v = g_io_addr;
    else if (off == 4) v = reg_read32(g_io_addr);
    pthread_mutex_unlock(&g_e1000_mu);
    return v;
}
void bm_e1000_io_write(uint16_t port, int size, uint32_t val) {
    (void)size;
    pthread_mutex_lock(&g_e1000_mu);
    bool was_pend = g_irq_pend;
    uint32_t off = (uint32_t)port - (g_bar1 & ~0x3U);
    if (off == 0) g_io_addr = val;
    else if (off == 4) reg_write32(g_io_addr, val);
    bool notify = (!was_pend && g_irq_pend);
    pthread_mutex_unlock(&g_e1000_mu);
    if (notify) e1000_fire_irq_notify();
}

bool bm_e1000_irq_pending(void) {
    return __atomic_load_n(&g_irq_pend, __ATOMIC_ACQUIRE);
}

void bm_e1000_dump_stats(void) {
    pthread_mutex_lock(&g_e1000_mu);
    uint32_t cmd = g_pci_cmd, b0 = g_bar0, lr = g_last_reg, ims = g_ims, icr = g_icr;
    uint64_t cr = g_cfg_r, cw = g_cfg_w, mr = g_mmio_r, mw = g_mmio_w;
    uint64_t tx = g_tx_cnt, rx = g_rx_cnt, txd = g_tx_drop, rxd = g_rx_drop;
    pthread_mutex_unlock(&g_e1000_mu);

    fb_console_puts("[E1000] cmd="); fb_console_put_hex(cmd);
    fb_console_puts(" b0="); fb_console_put_hex(b0);
    fb_console_puts(" cfg="); fb_console_put_dec(cr);
    fb_console_putc('/'); fb_console_put_dec(cw);
    fb_console_puts(" mm="); fb_console_put_dec(mr);
    fb_console_putc('/'); fb_console_put_dec(mw);
    fb_console_puts(" lr="); fb_console_put_hex(lr);
    fb_console_puts(" ims="); fb_console_put_hex(ims);
    fb_console_puts(" icr="); fb_console_put_hex(icr);
    fb_console_puts(" tx="); fb_console_put_dec(tx);
    fb_console_puts(" rx="); fb_console_put_dec(rx);
    fb_console_puts(" drp="); fb_console_put_dec(txd);
    fb_console_putc('/'); fb_console_put_dec(rxd);
    fb_console_putc('\n');
}
