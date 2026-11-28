/**
 * @file uros_clock.h
 * @brief Replacement for micro_ros_platformio's Arduino clock_gettime().
 *
 * Shared by every Alfie pico (pulled in via `lib_extra_dirs = ../shared_lib`).
 * Include this header from the board's ros_interface so PlatformIO links the
 * library, and add both build flags to platformio.ini:
 *
 *     -DALFIE_UROS_CLOCK_WRAP
 *     -Wl,--wrap=clock_gettime
 *
 * Why: micro_ros_platformio (platform_code/arduino/clock_gettime.cpp, pinned
 * commit ed22dfe) extends the 32-bit micros() as
 *     m + rollover * 4294967295        // 2^32 - 1, should be 2^32
 * so micro-ROS time loses 1 us against the real timer at every micros() wrap
 * (every 71.58 min). micro-ROS times its serial reads with that clock while the
 * read itself waits on Arduino millis(). During the 6th wrap (7h09m30s to
 * 8h21m05s of uptime) the 6 us lag falls between two few-us code-path offsets
 * after each millisecond tick, so every 1 ms read measures 0 ms elapsed and the
 * wait only ends when a byte arrives. Uncommanded boards then publish state at
 * ~20-25 Hz instead of 50 Hz; any incoming command masks it.
 *
 * Reproduced and verified 2026-11-27 with picoarmdriver env:right_wrap (timer
 * preset to just before the 6th wrap): stock math with the counter at 6 stalled
 * at ~21 Hz, the same math with 2^32 and this time_us_64() clock held 50.0 Hz.
 *
 * This version reads the SDK 64-bit timer directly: no wrap counter, nothing to
 * miss, and the same time base as millis().
 */
#pragma once

#ifndef ALFIE_UROS_CLOCK_WRAP
#error "uros_clock: add -DALFIE_UROS_CLOCK_WRAP and -Wl,--wrap=clock_gettime to build_flags"
#endif
