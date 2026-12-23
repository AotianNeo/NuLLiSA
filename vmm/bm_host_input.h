#pragma once
#include <stdint.h>
#include <stdbool.h>
bool bm_host_input_psci_hvc(void);
void bm_host_input_poll(void);
void bm_host_input_dump_stats(void);
void bm_host_system_reset(bool poweroff);
