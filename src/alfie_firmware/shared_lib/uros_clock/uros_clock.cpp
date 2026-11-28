#include "uros_clock.h"

#include <time.h>
#include <pico/time.h>

// Linked in place of clock_gettime() by -Wl,--wrap=clock_gettime, so every
// caller (micro-XRCE-DDS, rcutils, rmw_microros) gets the SDK 64-bit timer.
// The clock id is ignored, as in micro_ros_platformio's version: monotonic and
// realtime are both time since boot here; epoch time comes from the agent sync.
extern "C" int __wrap_clock_gettime(clockid_t, struct timespec *tp)
{
    const uint64_t us = time_us_64();
    tp->tv_sec  = (time_t)(us / 1000000ULL);
    tp->tv_nsec = (long)((us % 1000000ULL) * 1000ULL);
    return 0;
}
