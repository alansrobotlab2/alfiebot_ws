// Host test of usb_guard.cpp against stubbed hardware (test/stub). Run with
// test/run.sh; it needs only g++. Each scenario runs in its own process, as
// the guard keeps its state in statics.
//
// Time advances in 1 ms loop passes, one usbGuardUpdate() call each, the way
// the boards call it. The host's SOF counter ticks once per pass while
// sof_running is set.

#include <cstdio>
#include <cstdlib>

#include "Arduino.h"
#include "hardware/structs/usb.h"
#include "hardware/watchdog.h"
#include "tusb.h"
#include "usb_guard.h"

uint32_t g_now = 0;
bool g_mounted = false, g_suspended = false, g_pullup = true;
int g_connects = 0, g_disconnects = 0;
usb_hw_t g_usb = {0};
watchdog_hw_t g_wd = {{0}};

static bool sof_running = true;
static int fails = 0;

#define CHECK(c, msg) \
    do { if (!(c)) { printf("  FAIL %s (t=%u)\n", msg, g_now); fails++; } } while (0)

// Advance dt ms. Returns true if the guard rebooted the board.
static bool run(uint32_t dt)
{
    try {
        for (uint32_t i = 0; i < dt; i++) {
            g_now++;
            if (sof_running) {
                g_usb.sof_rd = (g_usb.sof_rd + 1) & 0x7ff;
            }
            usbGuardUpdate();
        }
    } catch (Reboot &) {
        return true;
    }
    return false;
}

int main(int, char **argv)
{
    const int scen = atoi(argv[1]);

    // Every scenario starts from a healthy, configured link.
    g_mounted = true;
    CHECK(!run(5000), "healthy link rebooted");
    CHECK(g_disconnects == 0, "healthy link was re-attached");

    if (scen == 1) {
        // Stuck controller, freed by the host's bus reset after one re-attach.
        sof_running = false;
        const uint32_t s0 = g_now;
        uint32_t td = 0, ta = 0;
        for (int i = 0; i < 2000; i++) {
            run(1);
            if (!td && g_disconnects == 1) td = g_now - s0;
            if (!ta && g_connects == 1) ta = g_now - s0;
        }
        printf("1: detach at %u ms, attach at %u ms\n", td, ta);
        CHECK(td >= 1000 && td <= 1002, "detach not at ~1000 ms");
        CHECK(ta - td >= 250 && ta - td <= 251, "attach not 250 ms later");
        CHECK(g_disconnects == 1, "second detach within 2 s");
        g_mounted = false;                    // bus reset: unconfigured
        sof_running = true;
        CHECK(!run(300), "reboot during enumeration");
        CHECK(g_disconnects == 1, "detach while unconfigured");
        g_mounted = true;                     // SET_CONFIGURATION
        CHECK(!run(60000), "reboot after recovery");
        CHECK(g_disconnects == 1 && g_connects == 1, "extra re-attach");
        sof_running = false;                  // a later lockup gets a fresh quota
        run(1300);
        CHECK(g_disconnects == 2 && g_connects == 2, "second spell not handled");
    } else if (scen == 2) {
        // Stuck for good: two re-attaches, then the reboot.
        sof_running = false;
        const uint32_t t0 = g_now;
        bool rb = false;
        int d_at[16] = {0}, last = 0;
        for (int i = 0; i < 20000 && !rb; i++) {
            rb = run(1);
            if (g_disconnects != last) {
                last = g_disconnects;
                d_at[last & 15] = g_now - t0;
            }
        }
        const uint32_t tr = g_now - t0;
        printf("2: detach at %d and %d ms, reboot at %u ms, scratch %08x\n",
               d_at[1], d_at[2], tr, g_wd.scratch[0]);
        // 10 s after the last healthy pass, which is 100 ms after the last SOF.
        CHECK(rb && tr >= 10000 && tr < 10110, "reboot not ~10 s after the link died");
        CHECK(g_disconnects == 2 && g_connects == 2, "expected 2 re-attaches");
        CHECK(d_at[2] - d_at[1] >= 3250, "retry sooner than 3 s after the attach");
        CHECK(g_pullup, "rebooted with the pull-up off");
        CHECK(g_wd.scratch[0] == 0xA1F1E001u, "reboot count not stored");
    } else if (scen == 3) {
        // Never configured again (host gone, or failing to enumerate): the
        // pull-up is left alone, reboot at 10 s as before.
        g_mounted = false;
        const uint32_t t0 = g_now;
        bool rb = false;
        for (int i = 0; i < 20000 && !rb; i++) rb = run(1);
        printf("3: reboot at %u ms, detach %d\n", g_now - t0, g_disconnects);
        CHECK(rb && g_now - t0 == 10000, "reboot not at 10 s");
        CHECK(g_disconnects == 0, "re-attach while unconfigured");
    } else if (scen == 4) {
        // Suspended (Orin off, port disabled by the hub): healthy for ever.
        sof_running = false;
        g_suspended = true;
        CHECK(!run(60000), "reboot while suspended");
        CHECK(g_disconnects == 0, "re-attach while suspended");
    } else if (scen == 5) {
        // Loop blocked for 2048 ms, so by chance the same frame number is read
        // again: one long gap, not a counter that stands still.
        for (int k = 0; k < 5; k++) {
            g_now += 2048;
            try { usbGuardUpdate(); } catch (Reboot &) { CHECK(false, "reboot"); }
            run(50);
        }
        CHECK(g_disconnects == 0, "re-attach after a blocked loop");
    } else if (scen == 6) {
        // SOF missing for 600 ms, then back: below every threshold.
        sof_running = false;
        run(600);
        sof_running = true;
        CHECK(!run(5000), "reboot");
        CHECK(g_disconnects == 0, "re-attach for a 600 ms gap");
    } else {
        printf("unknown scenario %d\n", scen);
        return 2;
    }

    printf("%d: %s\n", scen, fails ? "FAILED" : "pass");
    return fails != 0;
}
