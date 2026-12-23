#pragma once
#include <stdint.h>
#include <stdbool.h>

#define BM_HOST_NET_BUS  0U
#define BM_HOST_NET_DEV  5U
#define BM_HOST_NET_FN   0U
#define BM_HOST_NET_BAR0 0x14010000ULL

bool bm_host_net_init(void);
bool bm_host_net_ready(void);
void bm_host_net_get_mac(uint8_t mac[6]);
bool bm_host_net_link_up(void);
bool bm_host_net_send(const void *frame, uint32_t len);
int  bm_host_net_recv(void *dst, uint32_t max_len);
void bm_host_net_dump_stats(void);
