/**
 * @file usb_guard.h
 * @brief Reboot the board when its USB link to the Orin is gone for too long.
 *
 * Shared by every Alfie pico (pulled in via `lib_extra_dirs = ../shared_lib`).
 * Include this header from the board's main.cpp and call usbGuardUpdate() from
 * the core 0 loop. Nothing else to set up.
 *
 * Why: on 2026-12-08 tilting the robot by hand rebooted the back board (likely
 * a loose supply or USB lead), and afterwards it never enumerated again
 * ("device descriptor read/64, error -110", "not accepting address", the
 * kernel's hub-port power cycle did not help: the board runs from the robot
 * supply, not VBUS). Its firmware ran on - LED dim blue, waiting for the
 * agent - but nothing on the Orin could reach it, so it needed a person to
 * pull power. The head board, on the same hub, was lost the same way.
 *
 * The guard counts the link as healthy while the device is configured by the
 * host (tud_mounted) and either suspended or still seeing the host's 1 ms
 * start-of-frame (the SOF frame number advances). Anything else for
 * USB_GUARD_TIMEOUT_MS reboots the chip through the watchdog. Consecutive guard
 * reboots double the timeout (10 s, 20 s, 40 s ... capped at
 * USB_GUARD_MAX_TIMEOUT_MS), counted in a watchdog scratch register that
 * survives the reboot and is cleared at power-on and once the link is healthy,
 * so a board on a powered-down Orin does not reboot every 10 s.
 *
 * Before that, a cheaper step for one failure in particular. On 2026-12-09 the
 * back board went silent three times (16:33:03, 16:57:34, 17:00:01). The Orin
 * saw no unplug; the first time it logged stall and transfer errors on the
 * board's bulk IN endpoint, the other two times nothing. The firmware ran on,
 * and the guard rebooted the board exactly 10 s later each time. The board
 * enumerated at once after every reboot, which points at the board's own USB
 * controller being stuck rather than at the hub or cable (RP2040-E15: the
 * device state machine cannot recover from a corrupt packet where it expects
 * an ACK; TinyUSB's workaround only covers one way of getting there). Each
 * reboot cost the back its calibration, and its BNO085 did not come back.
 *
 * A stuck controller shows as: still configured, bus not idle (not suspended),
 * yet the SOF frame number stands still. After USB_GUARD_REATTACH_MS of that
 * the guard drops the D+ pull-up for USB_GUARD_REATTACH_OFF_MS and raises it
 * again. The host sees an unplug and a plug, resets the bus and enumerates the
 * board again, and a bus reset is what frees the controller (a host-side USB
 * reset did on 2026-12-07). The firmware keeps running: calibration, IMU and
 * motor state are kept, the micro-ROS session reconnects by itself. One more
 * try USB_GUARD_REATTACH_RETRY_MS later, then the reboot timeout decides.
 * Nothing here blocks; the pull-up is raised by a later call.
 *
 * What it deliberately does NOT do: reboot because the micro-ROS agent is
 * missing. Bringup being stopped is normal, and rebooting then cost the back
 * board its calibration (commit 21c6ca5 removed exactly that). A link that is
 * enumerated but no longer carrying data (2026-12-07) is handled on the Orin by
 * alfie_bringup pico_link_monitor, with a USB reset that keeps the firmware
 * running.
 *
 * Safety: every board already goes limp / stops 500 ms after its last command
 * (WATCHDOG_TIMEOUT_MS), so a guard reboot 10 s into a dead link adds no new
 * motion. The back board does lose its calibration on any reboot and needs
 * robot_init (or low/calibrate_back) again.
 *
 * usbGuardRebootCount() returns how many guard reboots in a row led to this
 * boot (0 = power-on or a healthy link before), for boards that want to report
 * it.
 */
#pragma once

#include <stdint.h>

#ifndef USB_GUARD_TIMEOUT_MS
#define USB_GUARD_TIMEOUT_MS      10000   ///< link unhealthy this long -> reboot
#endif
#ifndef USB_GUARD_MAX_TIMEOUT_MS
#define USB_GUARD_MAX_TIMEOUT_MS  300000  ///< backoff cap
#endif
#ifndef USB_GUARD_REATTACH_MS
#define USB_GUARD_REATTACH_MS       1000  ///< configured, bus busy, no SOF this long -> re-attach
#endif
#ifndef USB_GUARD_REATTACH_RETRY_MS
#define USB_GUARD_REATTACH_RETRY_MS 3000  ///< same, measured from a re-attach that did not help
#endif
#ifndef USB_GUARD_REATTACH_OFF_MS
#define USB_GUARD_REATTACH_OFF_MS    250  ///< pull-up off this long (hub debounce is 100 ms)
#endif
#ifndef USB_GUARD_REATTACH_MAX
#define USB_GUARD_REATTACH_MAX         2  ///< re-attaches per unhealthy spell
#endif

/** Call often (every loop pass is fine) from core 0. Never returns if it reboots. */
void usbGuardUpdate(void);

/** Consecutive guard reboots that preceded this boot; 0 after power-on. */
uint32_t usbGuardRebootCount(void);
