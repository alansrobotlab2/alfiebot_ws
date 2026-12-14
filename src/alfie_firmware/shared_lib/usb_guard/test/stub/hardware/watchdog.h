#pragma once
#include <stdint.h>
struct watchdog_hw_t { uint32_t scratch[8]; }; extern watchdog_hw_t g_wd;
#define watchdog_hw (&g_wd)
struct Reboot{}; inline void watchdog_reboot(uint32_t,uint32_t,uint32_t){ throw Reboot(); }
