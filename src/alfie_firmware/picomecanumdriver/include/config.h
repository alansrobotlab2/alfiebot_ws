/**
 * @file config.h
 * @brief Configuration file for RP2040 Mecanum Drive Robot Base
 * 
 * This file contains all configuration defines for a complete mecanum drive
 * robot implementation including pin assignments, communication settings,
 * physical dimensions, and operational parameters.
 * 
 * @author Alfie Bot Project
 * @date 2025-10-24
 */

#ifndef CONFIG_H
#define CONFIG_H

// =============================================================================
// HARDWARE CONFIGURATION
// =============================================================================

/**
 * @brief Serial Communication Configuration
 */
#define SERIAL_BAUD_RATE        1000000 ///< Serial port baud rate (matches micro-ROS agent on /dev/ttyAlfieD)
#define SERIAL_TIMEOUT_MS       1000    ///< Serial communication timeout

/**
 * @brief Status LED Configuration
 * The RP2040-Zero's only onboard LED is a single WS2812 RGB on GPIO16,
 * driven via Adafruit NeoPixel (there is no plain digital LED).
 */
#define STATUS_LED_PIN          16           ///< WS2812 (NeoPixel) data pin
#define LED_BRIGHTNESS          64           ///< WS2812 brightness (0-255); green at full is very bright



// =============================================================================
// HIWONDER 4-CHANNEL ENCODER MOTOR DRIVER (I2C)
// =============================================================================

/**
 * @brief Hiwonder motor driver I2C bus configuration
 * The RP2040-Zero talks to the Hiwonder controller over I2C on GP10/GP11.
 * GP10/GP11 are the RP2040's I2C1 pins, so the driver must use the Wire1
 * instance (not Wire / I2C0). Keep HIWONDER_WIRE in sync with the pins:
 *   I2C0 (Wire):  SDA on GP0/4/8/12/16/20,  SCL on GP1/5/9/13/17/21
 *   I2C1 (Wire1): SDA on GP2/6/10/14/18/26, SCL on GP3/7/11/15/19/27
 */
#define HIWONDER_WIRE           Wire1       ///< Arduino I2C instance (Wire=I2C0, Wire1=I2C1)
#define I2C_SDA_PIN             10          ///< I2C1 SDA (to Hiwonder SDA)
#define I2C_SCL_PIN             11          ///< I2C1 SCL (to Hiwonder SCL)
#define I2C_FREQ_HZ             400000      ///< I2C bus speed (400 kHz)
#define HIWONDER_I2C_ADDR       0x34        ///< Hiwonder controller 7-bit I2C address

/**
 * @brief Hiwonder controller register map
 * Standard Hiwonder 4-channel encoder motor controller register set.
 */
#define HIWONDER_REG_ADC_BAT            0   ///< R: battery voltage, 2 bytes LE (mV)
#define HIWONDER_REG_MOTOR_TYPE         20  ///< W: motor type (1 byte)
#define HIWONDER_REG_ENCODER_POLARITY   21  ///< W: encoder polarity (1 byte, 0/1)
#define HIWONDER_REG_FIXED_PWM          31  ///< W: open-loop PWM, 4x int8 (-100..100)  [unused]
#define HIWONDER_REG_FIXED_SPEED        51  ///< W: closed-loop speed, 4x int8 (pulses/10ms)
#define HIWONDER_REG_ENCODER_TOTAL      60  ///< R: accumulated counts, 4x int32 LE (16 bytes)

/**
 * @brief Hiwonder motor configuration
 */
#define HIWONDER_MOTOR_TYPE         3       ///< 3 = JGB37-520 (12V geared encoder motor)
#define HIWONDER_ENCODER_POLARITY   0       ///< 0/1; flip if all wheels count backward
#define HIWONDER_MAX_SPEED          100     ///< int8 saturation for FIXED_SPEED register (pulses/10ms)
#define HIWONDER_CONTROL_PERIOD_MS  10      ///< FIXED_SPEED units are pulses per this window (10 ms)



// =============================================================================
// ROBOT PHYSICAL DIMENSIONS
// =============================================================================

/**
 * @brief Wheels, gearing and encoders: the distance the base moves per count
 *
 * The Hiwonder controller reports accumulated encoder counts (reg 60) and
 * takes closed-loop speed targets (reg 51) in counts per 10 ms. One number
 * ties both to the floor: METRES_PER_COUNT. The commands and the odometry
 * both use it, so a commanded 0.1 m/s is 0.1 m/s on the floor and is reported
 * as 0.1 m/s.
 *
 * Measured on the robot 2026-12-06 with alfie_bringup's odom_check (tape for
 * straight runs, the BNO085 gyro checked against a floor mark for turns):
 * 6.20e-5 m per count, i.e. 16120 counts per metre. With the motor the
 * controller is set up for (HIWONDER_MOTOR_TYPE 3: JGB37-520 12 V 110 RPM,
 * 90:1, 11-pulse ring read in quadrature = 3960 counts per wheel turn) that
 * is a rolling diameter of 78.2 mm for the nominal 80 mm wheels.
 *
 * Until that date this file said 169:1 and 80 mm, which is 1.83x fewer metres
 * per count: the base drove about twice as far and as fast as it was told,
 * and reported about 60 % of it.
 *
 * To recalibrate: `odom_check drive --distance 1.5` with a tape; multiply
 * WHEEL_DIAMETER_MM by the "real / wheel" it prints.
 */
#define WHEEL_DIAMETER_MM       78.2    ///< Rolling diameter (mm), measured; the wheels are nominally 80
#define GEAR_RATIO              90.0    ///< Gearbox reduction (motor:wheel)
#define ENCODER_PPR             11      ///< Encoder pulses per motor revolution (magnetic ring)
#define ENCODER_COUNTS_PER_REV  (ENCODER_PPR * 4)  ///< Quadrature (4x) counts per motor revolution
#define COUNTS_PER_WHEEL_REV    ((float)ENCODER_COUNTS_PER_REV * GEAR_RATIO)  ///< 3960
#define METRES_PER_COUNT        ((float)(PI * WHEEL_DIAMETER_MM / 1000.0) / COUNTS_PER_WHEEL_REV)

/**
 * @brief Rotation lever arm: wheel travel per radian the base turns
 *
 * For ideal mecanum wheels this is half the wheelbase plus half the track
 * (85.25 + 91.5 = 176.75 mm). Measured against the gyro it is 170.8 mm: the
 * base turns 3.5 % further than the geometry says for the same wheel travel.
 * Used for commands and odometry alike.
 *
 * To recalibrate: `odom_check spin`; divide by the "wheel / gyro" it prints.
 */
#define WHEELBASE_LENGTH_MM     170.5   ///< Distance between front and rear axles (mm)
#define WHEELBASE_WIDTH_MM      183.0   ///< Distance between left and right wheels (mm)
#define ROTATION_LEVER_MM       170.8   ///< Measured; geometric would be (length + width) / 2

/**
 * @brief Speed the controller really holds, per unit of speed target
 *
 * The controller's closed loop runs a little faster than the target it is
 * given: with a target of N counts per 10 ms the encoders count
 * HIWONDER_SPEED_GAIN x N. The targets are divided by it.
 *
 * Checked 2026-12-06 with `odom_check steady` on this value: at 0.1, 0.2 and
 * 0.3 m/s and at 0.3 and 0.6 rad/s, both directions, the settled speed was
 * 1.003x to 1.005x the target that was actually written, the same at every
 * speed. What is left against the command is the target being a whole number
 * of counts: 0.1 m/s is 15.65 counts, 16 are sent, and he does 0.1027 m/s.
 *
 * To recalibrate: `odom_check steady` (settled speed against the command);
 * multiply by the "wheels / commanded" it prints for straight runs.
 */
#define HIWONDER_SPEED_GAIN     1.03f

/// A wheel cannot count faster than the controller's speed limit allows
/// (HIWONDER_MAX_SPEED counts per window); 3x that is taken as a corrupt read.
#define ODOM_MAX_COUNTS_PER_S   (3.0f * HIWONDER_MAX_SPEED * 1000.0f / HIWONDER_CONTROL_PERIOD_MS)



// =============================================================================
// MOTION CONTROL PARAMETERS
// =============================================================================

/**
 * @brief Maximum Velocities and Accelerations
 */
#define MAX_LINEAR_VELOCITY_MPS     1.0     ///< Maximum linear velocity (m/s)
#define MAX_ANGULAR_VELOCITY_RPS    2.0     ///< Maximum angular velocity (rad/s)
#define MAX_LINEAR_ACCELERATION     2.0     ///< Maximum linear acceleration (m/s²)
#define MAX_ANGULAR_ACCELERATION    4.0     ///< Maximum angular acceleration (rad/s²)

/**
 * @brief PID Controller Parameters
 */
#define PID_KP                  1.0     ///< Proportional gain
#define PID_KI                  0.1     ///< Integral gain
#define PID_KD                  0.05    ///< Derivative gain
#define PID_OUTPUT_LIMIT        255     ///< PID output limit (matches PWM range)
#define PID_INTEGRAL_LIMIT      100     ///< Integral windup limit

/**
 * @brief Control Loop Timing
 */
#define CONTROL_LOOP_PERIOD_MS  2       ///< Control loop period in milliseconds (500 Hz)
#define CONTROL_LOOP_FREQ_HZ    (1000 / CONTROL_LOOP_PERIOD_MS)  ///< Control frequency



// =============================================================================
// SAFETY AND LIMITS
// =============================================================================

/**
 * @brief Safety Parameters
 */
#define WATCHDOG_TIMEOUT_MS     500     ///< Watchdog timeout for safety stop
#define EMERGENCY_STOP_DECEL    5.0     ///< Emergency stop deceleration (m/s²)
#define MIN_BATTERY_VOLTAGE     10.5    ///< Minimum battery voltage (V)
#define MAX_MOTOR_TEMP_C        80      ///< Maximum motor temperature (°C)

/**
 * @brief Error Codes
 */
#define ERROR_NONE              0x00    ///< No error
#define ERROR_INVALID_COMMAND   0x01    ///< Invalid command received
#define ERROR_MOTOR_FAULT       0x02    ///< Motor driver fault
#define ERROR_ENCODER_FAULT     0x03    ///< Encoder fault
#define ERROR_LOW_BATTERY       0x04    ///< Low battery voltage
#define ERROR_OVERTEMPERATURE   0x05    ///< Motor overtemperature
#define ERROR_COMMUNICATION     0x06    ///< Communication timeout



// =============================================================================
// MATHEMATICAL CONSTANTS
// =============================================================================

#ifndef PI
#define PI                      3.14159265358979323846  ///< Pi constant
#endif

#ifndef RAD_TO_DEG
#define RAD_TO_DEG              (180.0 / PI)            ///< Radians to degrees conversion
#endif

#ifndef DEG_TO_RAD
#define DEG_TO_RAD              (PI / 180.0)            ///< Degrees to radians conversion
#endif

#define MM_TO_M                 0.001                   ///< Millimeters to meters conversion
#define M_TO_MM                 1000.0                  ///< Meters to millimeters conversion



// =============================================================================
// DEBUG AND DEVELOPMENT
// =============================================================================

/**
 * @brief Debug Configuration
 */
#define DEBUG_ENABLED           1       ///< Enable debug output (0=off, 1=on)
#define DEBUG_MOTOR_CONTROL     1       ///< Debug motor control (0=off, 1=on)
#define DEBUG_ODOMETRY          1       ///< Debug odometry calculations (0=off, 1=on)
#define DEBUG_SERIAL_COMM       1       ///< Debug serial communication (0=off, 1=on)

/**
 * @brief Development Flags
 */
#define SIMULATE_ENCODERS       0       ///< Simulate encoder input for testing (0=off, 1=on)
#define ENABLE_MOTOR_SAFETY     1       ///< Enable motor safety checks (0=off, 1=on)
#define ENABLE_BATTERY_MONITOR  1       ///< Enable battery monitoring (0=off, 1=on)



// =============================================================================
// ROS STATE MACHINE CONFIGURATION
// =============================================================================

/**
 * @brief ROS Agent Connection States
 */
typedef enum {
    WAITING_AGENT = 0,      ///< Waiting for micro-ROS agent connection
    AGENT_AVAILABLE,        ///< Agent is available, attempting to create entities
    AGENT_CONNECTED,        ///< Agent connected and entities created successfully
    AGENT_DISCONNECTED      ///< Agent disconnected, cleanup needed
} RosAgentState_t;

/**
 * @brief ROS node namespace (matches the head/back boards). Topics are declared
 * relative so they resolve under it: mecanumdrive -> /alfie/low/mecanumdrive,
 * mecanumstate -> /alfie/low/mecanumstate. The node lives at
 * /alfie/low/mecanum_drive_controller.
 */
#define NAMESPACE "alfie/low"

/**
 * @brief ROS State Machine Timing Configuration
 */
#define ROS_TASK_FREQUENCY_HZ   100     ///< ROS task frequency (Hz)
#define ROS_TASK_PERIOD_MS      10      ///< ROS task period (ms) = 1000/FREQUENCY
#define STATE_PUBLISH_PERIOD_MS 20      ///< Outbound MecanumState publish cadence (50 Hz)
#define BOARD_TEMP_PERIOD_MS    1000    ///< Core 0 RP2040 die temperature read (1 Hz)
#define AGENT_PING_INTERVAL_MS  100     ///< Interval to ping agent when waiting (ms)
#define AGENT_HEALTH_CHECK_MS   200     ///< Interval to check connection health (ms)
#define AGENT_PING_TIMEOUT_MS   50      ///< Timeout for agent ping when waiting (ms)

// Health check while CONNECTED: rmw_uros_ping_agent BLOCKS the whole ROS loop
// (including the odometry publisher) for up to timeout*attempts, so keep a single
// short attempt and tolerate consecutive misses instead. Old config (100ms x 10)
// stalled the loop up to 1s per check whenever the agent replied slowly, which
// collapsed the published state rate (observed on the arms: ~15-20 Hz).
#define AGENT_HEALTH_TIMEOUT_MS 25      ///< Timeout for health check ping (ms)
#define AGENT_PING_ATTEMPTS     1       ///< Number of ping attempts when waiting
#define AGENT_HEALTH_ATTEMPTS   1       ///< Single attempt; misses tolerated below
// Consecutive failed health pings before declaring AGENT_DISCONNECTED
// (10 x 200ms cycle = ~2s of unresponsive agent, same effective latency as before).
#define AGENT_HEALTH_MAX_MISSES 10

// No reboot-on-long-wait: rebooting every board the moment bringup started its
// agents re-enumerated all of them at once and knocked the USB hub offline
// (taking the mic and camera with it). A long idle is reconnected normally.

/**
 * @brief Utility macro for executing code at specific intervals
 * @param interval_ms Interval in milliseconds
 * @param code Code to execute
 */
#define EXECUTE_EVERY_N_MS(interval_ms, code) \
    do { \
        static uint32_t last_execution = 0; \
        uint32_t current_time = millis(); \
        if (current_time - last_execution >= interval_ms) { \
            last_execution = current_time; \
            code; \
        } \
    } while(0)

/**
 * @brief Run @p code on a fixed cadence of @p interval_ms (drift-free).
 *
 * Unlike EXECUTE_EVERY_N_MS, which resets its deadline to "now" (so the task's
 * own run-time stretches the true period), this advances the deadline by exactly
 * @p interval_ms, keeping the long-run average rate exact. If the loop falls more
 * than one interval behind (e.g. after an agent stall) the deadline is clamped
 * forward so it never fires a catch-up burst. Signed comparison tolerates the
 * millis() wraparound.
 */
#define EXECUTE_AT_RATE_MS(interval_ms, code) \
    do { \
        static uint32_t next_deadline_ms = 0; \
        uint32_t now_ms = millis(); \
        if ((int32_t)(now_ms - next_deadline_ms) >= 0) { \
            next_deadline_ms += (uint32_t)(interval_ms); \
            if ((int32_t)(now_ms - next_deadline_ms) >= 0) { \
                next_deadline_ms = now_ms + (uint32_t)(interval_ms); \
            } \
            code; \
        } \
    } while(0)

#endif // CONFIG_H