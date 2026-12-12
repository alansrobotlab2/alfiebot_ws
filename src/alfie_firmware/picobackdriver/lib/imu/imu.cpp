/**
 * @file imu.cpp
 * @brief BNO085 IMU driver wrapper implementation (SparkFun BNO08x library)
 *
 * Start-up and recovery
 * ---------------------
 * Until 2026-12-09 this file called the library's begin() once at boot and,
 * when that failed, never talked to the sensor again. That day usb_guard
 * rebooted the board twice and the IMU was all-zero after both reboots, while
 * it had worked after power-on. Why begin() fails then was not measured; the
 * difference is that the BNO085 keeps its power through an RP2040 reboot, so
 * begin() meets a sensor in the middle of streaming, and it probes the address
 * exactly once before it resets anything. A second hole: the check for "the
 * sensor was reset, enable the reports again" sat inside the loop that only
 * runs when a report arrives, and after a reset none does.
 *
 * Now:
 *  - A full start (startSensor) pulses the reset line, waits for the sensor to
 *    boot and clears the I2C bus before it calls begin(), so begin() always
 *    meets the sensor in the same state as after power-on. Boot tries it
 *    IMU_INIT_ATTEMPTS times.
 *  - While running, IMU_STALE_MS without a report zeroes the published data
 *    (the Orin treats an all-zero IMU as "no IMU"; a frozen gyro reading would
 *    be integrated as a real turn) and pulses the reset line, without blocking.
 *    The reset event then enables the reports again.
 *  - If that does not bring reports back, or boot never got a session, a full
 *    start is tried again with a backoff, IMU_REINIT_MIN_MS doubling to
 *    IMU_REINIT_MAX_MS. It blocks Core 0 for about 1 s, so imuUpdate() only
 *    does it when the caller says the actuator is stopped.
 *  - I2C transfers time out after IMU_I2C_TIMEOUT_MS instead of the Wire
 *    default of 1 s, which was 1 s of no motor control per stuck transfer.
 *
 * The library's own unbounded wait (sh2_getProdIds) and its debug print into
 * the micro-ROS serial stream are patched out by fix_bno08x.py.
 *
 * @author Alfie Bot Project
 */

#include "imu.h"
#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
#include "../../include/config.h"

// BNO085 sensor instance (owns the SHTP protocol state)
static BNO08x myIMU;

enum ImuPhase : uint8_t {
    IMU_DOWN,        ///< No session with the sensor: a full start is needed
    IMU_STREAMING,   ///< Session open, reports expected
    IMU_RESET_LOW,   ///< Recovery: reset line held low
    IMU_RESET_WAIT,  ///< Recovery: reset released, waiting for reports
};

static ImuPhase phase = IMU_DOWN;
static uint32_t phase_ms = 0;                         ///< When the recovery phase began
static uint32_t last_event_ms = 0;                    ///< Last sensor report
static uint32_t next_init_ms = 0;                     ///< Earliest next full start
static uint32_t init_backoff_ms = IMU_REINIT_MIN_MS;  ///< Wait after the next failed full start

/**
 * @brief (Re)enable the desired BNO085 sensor reports
 */
static void enableReports(void) {
    // All reports at 50 Hz (IMU_REPORT_INTERVAL_MS). Running both fused-quaternion
    // reports plus gyro/accel at 50 Hz keeps the polled 100 kHz I2C load below the
    // pre-decouple design, avoiding Core 0 overruns that would halve the BackState
    // publish rate.
    myIMU.enableRotationVector(IMU_REPORT_INTERVAL_MS);      // fused quaternion (mag-referenced)
    myIMU.enableGameRotationVector(IMU_REPORT_INTERVAL_MS);  // fused quaternion, NO magnetometer
    myIMU.enableGyro(IMU_REPORT_INTERVAL_MS);                // calibrated gyro (rad/s)
    myIMU.enableAccelerometer(IMU_REPORT_INTERVAL_MS);       // accel incl. gravity (m/s^2)
}

/**
 * @brief Zero the snapshot, which is how "no IMU data" is published
 */
static void clearData(volatile ImuData_t &out) {
    out.qw = 0.0f;      out.qx = 0.0f;      out.qy = 0.0f;      out.qz = 0.0f;
    out.game_qw = 0.0f; out.game_qx = 0.0f; out.game_qy = 0.0f; out.game_qz = 0.0f;
    out.gyro_x = 0.0f;  out.gyro_y = 0.0f;  out.gyro_z = 0.0f;
    out.accel_x = 0.0f; out.accel_y = 0.0f; out.accel_z = 0.0f;
    out.valid = false;
}

/**
 * @brief Free an I2C bus that the sensor is holding, then restart the bus driver
 *
 * A transfer cut short (the RP2040 reset in the middle of a byte) leaves the
 * slave waiting to clock out the rest with SDA low, and every address after
 * that fails. Up to nine clock pulses let it finish; a STOP ends the transfer.
 * Pins are only ever driven low or released, as on a real open-drain bus.
 */
static void busClear(void) {
    Wire.end();
    pinMode(IMU_I2C_SDA_PIN, INPUT_PULLUP);
    pinMode(IMU_I2C_SCL_PIN, INPUT_PULLUP);
    for (uint8_t i = 0; i < 9 && digitalRead(IMU_I2C_SDA_PIN) == LOW; i++) {
        pinMode(IMU_I2C_SCL_PIN, OUTPUT);
        digitalWrite(IMU_I2C_SCL_PIN, LOW);
        delayMicroseconds(5);
        pinMode(IMU_I2C_SCL_PIN, INPUT_PULLUP);
        delayMicroseconds(5);
    }
    pinMode(IMU_I2C_SDA_PIN, OUTPUT);
    digitalWrite(IMU_I2C_SDA_PIN, LOW);
    delayMicroseconds(5);
    pinMode(IMU_I2C_SDA_PIN, INPUT_PULLUP);  // SDA rising while SCL is high = STOP
    delayMicroseconds(5);
    Wire.begin();                            // keeps the clock and timeout set in imuInit()
}

/**
 * @brief Full start: reset the sensor, clear the bus, open the session, enable reports
 *
 * Blocks for about 1 s (IMU_BOOT_MS plus the library's own waits).
 */
static bool startSensor(void) {
    // begin() probes the address once, before it resets the sensor, and gives
    // up on a NACK. So hand it a sensor that has just been reset and has had
    // time to boot, on a bus known to be free.
    pinMode(IMU_RESET_PIN, OUTPUT);
    digitalWrite(IMU_RESET_PIN, LOW);
    delay(IMU_RESET_LOW_MS);
    digitalWrite(IMU_RESET_PIN, HIGH);
    delay(IMU_BOOT_MS);
    busClear();

    // begin() owns the reset line (GP11) from here; INT is not wired, so we poll.
    if (!myIMU.begin(IMU_I2C_ADDR, Wire, -1, IMU_RESET_PIN)) {
        return false;
    }
    enableReports();
    return true;
}

bool imuInit(void) {
    // Configure I2C0 pins BEFORE Wire.begin() (required by earlephilhower RP2040 core)
    Wire.setSDA(IMU_I2C_SDA_PIN);
    Wire.setSCL(IMU_I2C_SCL_PIN);
    Wire.begin();
    Wire.setClock(IMU_I2C_CLOCK_HZ);
    // true: on a timeout Wire also runs its own bus recovery and restarts.
    Wire.setTimeout(IMU_I2C_TIMEOUT_MS, true);

    for (uint8_t i = 0; i < IMU_INIT_ATTEMPTS; i++) {
        if (startSensor()) {
            phase = IMU_STREAMING;
            last_event_ms = millis();
            return true;
        }
    }

    // Not fatal: imuUpdate() keeps trying.
    phase = IMU_DOWN;
    init_backoff_ms = IMU_REINIT_MIN_MS;
    next_init_ms = millis() + init_backoff_ms;
    return false;
}

bool imuUpdate(volatile ImuData_t &out, bool may_block) {
    const uint32_t now = millis();

    if (phase == IMU_DOWN) {
        if (may_block && (int32_t)(now - next_init_ms) >= 0) {
            if (startSensor()) {
                phase = IMU_STREAMING;
                last_event_ms = millis();
                init_backoff_ms = IMU_REINIT_MIN_MS;
            } else {
                next_init_ms = millis() + init_backoff_ms;
                init_backoff_ms = min(init_backoff_ms * 2, (uint32_t)IMU_REINIT_MAX_MS);
            }
        }
        return false;
    }

    if (phase == IMU_RESET_LOW) {
        if (now - phase_ms >= IMU_RESET_LOW_MS) {
            digitalWrite(IMU_RESET_PIN, HIGH);
            phase = IMU_RESET_WAIT;
            phase_ms = now;
        }
        return false;
    }

    if (phase == IMU_RESET_WAIT && now - phase_ms < IMU_BOOT_MS) {
        return false;  // still booting: it would only NACK
    }

    bool updated = false;

    // Read the reports queued since the last call.
    for (uint8_t n = 0; n < IMU_MAX_EVENTS_PER_POLL && myIMU.getSensorEvent(); n++) {
        switch (myIMU.getSensorEventID()) {
            case SENSOR_REPORTID_ROTATION_VECTOR:
                out.qw = myIMU.getQuatReal();
                out.qx = myIMU.getQuatI();
                out.qy = myIMU.getQuatJ();
                out.qz = myIMU.getQuatK();
                out.valid = true;
                updated = true;
                break;

            case SENSOR_REPORTID_GAME_ROTATION_VECTOR:
                // Compass-free fused quaternion (gyro + accel only). Published in
                // place of the rotation vector while nearby motor current would
                // corrupt the magnetometer (see publishOdometry decouple logic).
                out.game_qw = myIMU.getGameQuatReal();
                out.game_qx = myIMU.getGameQuatI();
                out.game_qy = myIMU.getGameQuatJ();
                out.game_qz = myIMU.getGameQuatK();
                updated = true;
                break;

            case SENSOR_REPORTID_GYROSCOPE_CALIBRATED:
                out.gyro_x = myIMU.getGyroX();
                out.gyro_y = myIMU.getGyroY();
                out.gyro_z = myIMU.getGyroZ();
                updated = true;
                break;

            case SENSOR_REPORTID_ACCELEROMETER:
                out.accel_x = myIMU.getAccelX();
                out.accel_y = myIMU.getAccelY();
                out.accel_z = myIMU.getAccelZ();
                updated = true;
                break;

            default:
                break;
        }
    }

    // A reset (the pulse below, or a brownout) wipes the report configuration.
    // Checked here and not in the loop: after a reset no report arrives, so the
    // loop body never runs.
    if (myIMU.wasReset()) {
        enableReports();
    }

    if (updated) {
        last_event_ms = now;
        phase = IMU_STREAMING;
        return true;
    }

    if (phase == IMU_STREAMING) {
        if (now - last_event_ms >= IMU_STALE_MS) {
            clearData(out);
            pinMode(IMU_RESET_PIN, OUTPUT);
            digitalWrite(IMU_RESET_PIN, LOW);
            phase = IMU_RESET_LOW;
            phase_ms = now;
        }
    } else if (now - phase_ms >= IMU_RESET_WAIT_MS) {
        // IMU_RESET_WAIT ran out: the reset pulse was not enough.
        phase = IMU_DOWN;
        next_init_ms = now;
    }
    return false;
}
