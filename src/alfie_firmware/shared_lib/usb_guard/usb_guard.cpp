#include "usb_guard.h"

#include <Arduino.h>
#include <tusb.h>
#include <hardware/structs/usb.h>
#include <hardware/watchdog.h>

// Watchdog scratch 0-3 are free for applications (the SDK and bootrom use
// 4-7). They survive a watchdog reboot and are cleared by power-on reset.
#define USB_GUARD_SCRATCH   0
#define USB_GUARD_MAGIC     0xA1F1E000u
#define USB_GUARD_MAGIC_MSK 0xFFFFF000u

static bool     s_init = false;
static uint32_t s_count = 0;          // guard reboots in a row before this boot (reported)
static uint32_t s_streak = 0;         // same, but cleared once the link is healthy
static uint32_t s_timeout_ms = USB_GUARD_TIMEOUT_MS;
static uint32_t s_last_ok_ms = 0;
static uint32_t s_last_sof = 0xFFFFFFFFu;
static uint32_t s_last_sof_ms = 0;

static void guardInit(void)
{
    const uint32_t v = watchdog_hw->scratch[USB_GUARD_SCRATCH];
    s_count = ((v & USB_GUARD_MAGIC_MSK) == USB_GUARD_MAGIC) ? (v & 0xFFFu) : 0;
    s_streak = s_count;
    uint64_t t = (uint64_t)USB_GUARD_TIMEOUT_MS << (s_streak > 8 ? 8 : s_streak);
    s_timeout_ms = t > USB_GUARD_MAX_TIMEOUT_MS ? USB_GUARD_MAX_TIMEOUT_MS : (uint32_t)t;
    s_last_ok_ms = s_last_sof_ms = millis();
    s_init = true;
}

uint32_t usbGuardRebootCount(void)
{
    if (!s_init) {
        guardInit();
    }
    return s_count;
}

void usbGuardUpdate(void)
{
    if (!s_init) {
        guardInit();
    }
    const uint32_t now = millis();

    // The SOF frame number advances every 1 ms while the host is talking to us.
    const uint32_t sof = usb_hw->sof_rd & USB_SOF_RD_BITS;
    if (sof != s_last_sof) {
        s_last_sof = sof;
        s_last_sof_ms = now;
    }

    const bool sof_alive = (now - s_last_sof_ms) < 100;
    const bool healthy = tud_mounted() && (tud_suspended() || sof_alive);

    if (healthy) {
        s_last_ok_ms = now;
        if (s_streak != 0) {
            // Link proven good: the next failure starts from the short timeout.
            watchdog_hw->scratch[USB_GUARD_SCRATCH] = 0;
            s_streak = 0;
            s_timeout_ms = USB_GUARD_TIMEOUT_MS;
        }
        return;
    }

    if (now - s_last_ok_ms >= s_timeout_ms) {
        const uint32_t next = s_streak < 0xFFFu ? s_streak + 1 : s_streak;
        watchdog_hw->scratch[USB_GUARD_SCRATCH] = USB_GUARD_MAGIC | next;
        watchdog_reboot(0, 0, 0);
        while (true) {
            tight_loop_contents();
        }
    }
}
