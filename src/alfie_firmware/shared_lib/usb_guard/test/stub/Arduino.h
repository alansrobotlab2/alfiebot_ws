#pragma once
#include <stdint.h>
extern uint32_t g_now; inline uint32_t millis(){ return g_now; }
inline void tight_loop_contents(){}
