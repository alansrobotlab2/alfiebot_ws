/**
 * @file main.cpp
 * @brief RP2040-Zero arm driver — dual-core.
 *
 *   Core 0 (setup/loop):   serial-bus servos + status LED
 *   Core 1 (setup1/loop1): micro-ROS comms (ArmCmd in / ArmState out)
 *
 * Hardware:
 *   - 7 Feetech ST/SMS bus servos (6 logical joints; shoulder-pitch is a
 *     mirrored 2-servo coupled pair) on a Waveshare Bus Servo Adapter A over
 *     UART0 (GP0=TX / GP1=RX), 1 Mbps.
 *   - onboard WS2812 status/heartbeat LED (GP16).
 *
 * The same firmware runs on both arms; the board reads its unique serial at boot
 * (armSelectSide) to become the left or right arm.
 *
 * @author Alfie Bot Project
 */

#include <Arduino.h>
#include "config.h"
#include "usb_guard.h"
#include "driverboard.h"
#include "servo_control.h"
#include "arm_control.h"
#include "status_led.h"
#include "ros_interface.h"

// Global shared state (declared extern in driverboard.h).
DriverBoard b;

#ifdef DEBUG_TIMER_PRESET_US
// Debug only (env:right_wrap): start the 64-bit µs timer at a chosen uptime so
// timer-wrap behaviour reproduces in minutes instead of hours (regression test
// for shared_lib/uros_clock; see uros_clock.h). Runs as an early
// constructor, before setup() and before USB or anything else schedules an
// alarm. TIMELW must be written first; the TIMEHW write latches both halves.
#include <hardware/structs/timer.h>
__attribute__((constructor(101))) static void debugPresetTimer(void)
{
    const uint64_t t = (uint64_t)(DEBUG_TIMER_PRESET_US);
    timer_hw->timelw = (uint32_t)t;
    timer_hw->timehw = (uint32_t)(t >> 32);
}
#endif

// =============================================================================
// CORE 0 — servo bus, status LED
// =============================================================================
void setup()
{
    Serial.begin(SERIAL_BAUD_RATE);

    // Serial bus servos on UART0 (GP0=TX / GP1=RX, the default pinset). Pins are
    // set explicitly before begin() so the mapping is unambiguous.
    // Grow the RX FIFO before begin(): a 7-servo sync-read reply is a back-to-back
    // burst of ~147 bytes, which overflows the earlephilhower default 32-byte RX
    // buffer and drops feedback. 256 absorbs the whole batch.
    Serial1.setTX(SERVO_UART_TX);
    Serial1.setRX(SERVO_UART_RX);
    Serial1.setFIFOSize(256);
    Serial1.begin(SERVO_BAUD);
    b.st.pSerial = &Serial1;

    // Decide left vs right from the Pico serial before anything uses polarity
    // or the ROS namespace.
    armSelectSide();

    b.statusLED.begin();

    // Give the bus a moment, then sync the mirror to the servos' present state.
    delay(50);
    initServoState();
}

void loop()
{
    // Reboot if the USB link to the Orin is gone (shared_lib/usb_guard).
    usbGuardUpdate();

    static uint32_t last_servo_tick = 0;
    uint32_t now = millis();

    if (now - last_servo_tick >= SERVO_LOOP_PERIOD_MS) {
        last_servo_tick = now;

        updateServoStatus();   // sync-read feedback -> mBuf
        updateServoActive();   // sync-write pos/speed/accel/torque (enabled servos)
        updateServoIdle();     // sync-write torque-off (disabled servos)
        serviceMemoryRequest();// one-shot register read parked by the ROS service
    }

    // analogReadTemp() blocks ~1 ms, so keep it off the servo tick and slow.
    static uint32_t last_temp_tick = 0;
    if (now - last_temp_tick >= BOARD_TEMP_PERIOD_MS) {
        last_temp_tick = now;
        b.board_temp = (uint8_t)constrain(analogReadTemp() + 0.5f, 0.0f, 255.0f);
    }

    updateStatusLED();         // rewrites the LED only on a heartbeat step change
    delay(1);
}

// =============================================================================
// CORE 1 — micro-ROS
// =============================================================================
void setup1()
{
    delay(1000);               // let Core 0 bring hardware up + select side first
    initializeRosInterface();
}

void loop1()
{
    // Drift-free 100 Hz tick: EXECUTE_AT_RATE_MS advances the deadline by a fixed
    // ROS_TASK_PERIOD_MS instead of resetting it to "now", so the task's own
    // run-time no longer stretches the true period.
    EXECUTE_AT_RATE_MS(ROS_TASK_PERIOD_MS, rosStateMachineTask());

    delay(1);
}
