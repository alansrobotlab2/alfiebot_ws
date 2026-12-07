/**
 * @file wheel_odometry.h
 * @brief Mecanum odometry from accumulated encoder counts
 *
 * No Arduino dependencies, so it also builds on the host:
 * test/native/test_wheel_odometry.cpp.
 *
 * Why this exists (measured 2026-12-06 with alfie_bringup's odom_check): the
 * first odometry divided each 2-3 ms count difference by a millis() time step
 * to get a wheel velocity, then multiplied that velocity by another millis()
 * time step to get the pose, and published whichever velocity sample was
 * current. A count difference over a time step known to +-1 ms in 2-3 is a
 * noisy number with a positive bias, so the reported velocity ran 8 % to 26 %
 * above the truth from one drive to the next.
 *
 * Here the pose comes from the counts alone: every count moves the robot a
 * fixed distance, so no time step enters it and nothing is lost or invented
 * between reads. The velocity is the distance over the last WINDOW reads
 * divided by the microseconds they took.
 *
 * Wheel order is [FL, FR, RL, RR]; body frame +x forward, +y left, +z CCW.
 */

#ifndef WHEEL_ODOMETRY_H
#define WHEEL_ODOMETRY_H

#include <math.h>
#include <stdint.h>

class WheelOdometry {
public:
    /** Reads the velocity is taken over (~65 ms at the 370 Hz the loop runs). */
    static const int WINDOW = 24;
    /** Readings in a row that must look wrong before the counters are taken
     *  to have restarted (controller reset) instead of one read being corrupt. */
    static const int GLITCHES_TO_REBASE = 3;

    // Pose in the odom frame (m, m, rad). Double: the yaw only grows.
    double x, y, yaw;
    // Body-frame velocity over the last WINDOW reads (m/s, m/s, rad/s)
    float vx, vy, wz;
    // Readings rejected so far (diagnostics)
    uint32_t rejected;

    /**
     * @param metres_per_count  distance the robot moves per encoder count of one wheel
     * @param lever_m           rotation lever arm: half the wheelbase + half the track (m)
     * @param max_counts_per_s  fastest a wheel can count; anything beyond is a bad read
     */
    WheelOdometry(float metres_per_count, float lever_m, float max_counts_per_s)
        : x(0.0), y(0.0), yaw(0.0), vx(0.0f), vy(0.0f), wz(0.0f), rejected(0),
          m_per_count_(metres_per_count), lever_m_(lever_m),
          max_counts_per_s_(max_counts_per_s), have_baseline_(false),
          glitches_(0), last_us_(0) {
        for (int i = 0; i < 4; i++) {
            last_counts_[i] = 0;
        }
        clearWindow(0);
    }

    /** Take @p counts as the starting point (no motion is credited for it). */
    void rebase(const int32_t counts[4], uint32_t now_us) {
        for (int i = 0; i < 4; i++) {
            last_counts_[i] = counts[i];
        }
        last_us_ = now_us;
        have_baseline_ = true;
        glitches_ = 0;
        clearWindow(now_us);
        vx = vy = wz = 0.0f;
    }

    /**
     * @brief Account for a new reading of the four accumulated counters
     * @param counts  accumulated counts [FL, FR, RL, RR], forward positive
     * @param now_us  micros() when they were read (wraps every 71 minutes: fine)
     * @return false if the reading was rejected (pose and velocity unchanged)
     */
    bool update(const int32_t counts[4], uint32_t now_us) {
        if (!have_baseline_) {
            rebase(counts, now_us);
            return true;
        }

        // Unsigned subtraction: right across the int32 counter wrap.
        int32_t d[4];
        uint32_t elapsed_us = now_us - last_us_;
        float limit = max_counts_per_s_ * ((float)elapsed_us * 1e-6f) + 64.0f;
        bool plausible = true;
        for (int i = 0; i < 4; i++) {
            d[i] = (int32_t)((uint32_t)counts[i] - (uint32_t)last_counts_[i]);
            if (fabsf((float)d[i]) > limit) {
                plausible = false;
            }
        }
        if (!plausible) {
            // One corrupt read: keep the old baseline, so the next good read
            // still covers the whole gap. Several in a row: the controller's
            // counters restarted; start again from where they are now.
            rejected++;
            if (++glitches_ >= GLITCHES_TO_REBASE) {
                rebase(counts, now_us);
            }
            return false;
        }
        glitches_ = 0;
        for (int i = 0; i < 4; i++) {
            last_counts_[i] = counts[i];
        }
        last_us_ = now_us;

        // Wheel travel (m) -> body-frame step (inverse of mecanumDriveKinematics)
        double w0 = d[0] * (double)m_per_count_, w1 = d[1] * (double)m_per_count_;
        double w2 = d[2] * (double)m_per_count_, w3 = d[3] * (double)m_per_count_;
        double dx = (w0 + w1 + w2 + w3) / 4.0;
        double dy = (-w0 + w1 + w2 - w3) / 4.0;
        double dyaw = (-w0 + w1 - w2 + w3) / (4.0 * (double)lever_m_);

        // Pose: the step is taken at the heading halfway through it.
        double mid = yaw + dyaw / 2.0;
        x += dx * cos(mid) - dy * sin(mid);
        y += dx * sin(mid) + dy * cos(mid);
        yaw += dyaw;

        // Velocity: body-frame path over the window / the time it took.
        path_x_ += dx;
        path_y_ += dy;
        path_yaw_ += dyaw;
        Sample &oldest = ring_[head_];      // the entry WINDOW reads ago
        uint32_t span_us = now_us - oldest.us;
        if (span_us > 0) {
            double span_s = (double)span_us * 1e-6;
            vx = (float)((path_x_ - oldest.x) / span_s);
            vy = (float)((path_y_ - oldest.y) / span_s);
            wz = (float)((path_yaw_ - oldest.yaw) / span_s);
        }
        oldest.x = path_x_;
        oldest.y = path_y_;
        oldest.yaw = path_yaw_;
        oldest.us = now_us;
        head_ = (head_ + 1) % WINDOW;
        return true;
    }

private:
    struct Sample {
        double x, y, yaw;   // body-frame path travelled up to this read
        uint32_t us;
    };

    void clearWindow(uint32_t now_us) {
        path_x_ = path_y_ = path_yaw_ = 0.0;
        for (int i = 0; i < WINDOW; i++) {
            ring_[i].x = ring_[i].y = ring_[i].yaw = 0.0;
            ring_[i].us = now_us;
        }
        head_ = 0;
    }

    float m_per_count_, lever_m_, max_counts_per_s_;
    bool have_baseline_;
    int glitches_;
    int32_t last_counts_[4];
    uint32_t last_us_;
    double path_x_, path_y_, path_yaw_;
    Sample ring_[WINDOW];
    int head_;
};

#endif // WHEEL_ODOMETRY_H
