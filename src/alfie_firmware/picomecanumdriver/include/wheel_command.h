/**
 * @file wheel_command.h
 * @brief Body velocity command -> the controller's four speed targets
 *
 * The other half of wheel_odometry.h, with the same wheel order
 * [FL, FR, RL, RR], the same body frame (+x forward, +y left, +z CCW) and the
 * same two constants (metres per count, rotation lever arm), so that what is
 * commanded is what the odometry then reports. No Arduino dependencies:
 * test/native/test_wheel_odometry.cpp drives one from the other.
 */

#ifndef WHEEL_COMMAND_H
#define WHEEL_COMMAND_H

#include <math.h>
#include <stdint.h>

/**
 * @brief Inverse mecanum kinematics (X-roller layout)
 *
 * Strafe (y) is a DIAGONAL wheel pattern [FL-, FR+, RL+, RR-]; rotation (z)
 * is a SIDE pattern [FL-, FR+, RL-, RR+]. (Verified on hardware 2026-07-13:
 * the earlier RL/RR terms had y and w swapped, which made strafe rotate the
 * robot and rotate strafe it.)
 *
 * @param lever_m  wheel travel per radian of base rotation (m)
 * @param wheel_mps  out: wheel rim speeds (m/s)
 */
inline void mecanumWheelSpeeds(float vx, float vy, float wz, float lever_m,
                               float wheel_mps[4]) {
    wheel_mps[0] = vx - vy - wz * lever_m; // FL
    wheel_mps[1] = vx + vy + wz * lever_m; // FR
    wheel_mps[2] = vx + vy - wz * lever_m; // RL
    wheel_mps[3] = vx - vy + wz * lever_m; // RR
}

/**
 * @brief Wheel speeds -> speed targets for the controller's register
 *
 * If any wheel would exceed @p limit, all four are scaled down together: the
 * base then goes slower in the direction it was told, where clamping each
 * wheel on its own would bend the path.
 *
 * @param targets_per_mps  register units per m/s of wheel speed
 * @param limit            largest target the register takes
 * @return the factor the command was scaled by (1 unless it hit the limit)
 */
inline float wheelSpeedTargets(const float wheel_mps[4], float targets_per_mps,
                               int limit, int8_t targets[4]) {
    float want[4], largest = 0.0f;
    for (int i = 0; i < 4; i++) {
        want[i] = wheel_mps[i] * targets_per_mps;
        if (fabsf(want[i]) > largest) {
            largest = fabsf(want[i]);
        }
    }
    float scale = largest > (float)limit ? (float)limit / largest : 1.0f;
    for (int i = 0; i < 4; i++) {
        long t = lroundf(want[i] * scale);
        if (t > limit) t = limit;       // NaN or rounding: never past the register
        if (t < -limit) t = -limit;
        targets[i] = (int8_t)t;
    }
    return scale;
}

#endif // WHEEL_COMMAND_H
