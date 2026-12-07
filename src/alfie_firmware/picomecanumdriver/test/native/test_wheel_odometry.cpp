/**
 * Host test of include/wheel_odometry.h against a simulated controller:
 *
 *   g++ -std=c++17 -O1 -Wall -I include test/native/test_wheel_odometry.cpp -o /tmp/t && /tmp/t
 *
 * The simulated loop reads the counters the way Core 0 does (a 1 ms delay per
 * pass, an update once 2 ms of millis() have gone by, ~0.65 ms of I2C per
 * update), from a controller that refreshes its count register continuously
 * or only every 10 ms (the new odometry must cope with either).
 *
 * It also runs the estimator this replaced (count difference / millis step,
 * sampled at 50 Hz) on the same readings. With a continuous register that one
 * reads 10-16 % fast, which is what odom_check measured on the robot
 * (2026-12-06: 8 % to 26 % above the command, changing from run to run).
 */
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

#include "wheel_odometry.h"

static const double M_PER_COUNT = 6.59e-5;     // 0.2513 m / 7436 counts x 1.95
static const double LEVER_M = 0.17675;
static const double MAX_CPS = 30000.0;

struct Result {
    double x, y, yaw;                   // new estimator pose
    double v_mean, v_min, v_max;        // new: the velocity component, sampled at 50 Hz
    double old_v_mean;                  // old estimator, same samples
    double old_pose;                    // old estimator's integrated pose component
};

/** Drive with wheel count rates @p cps (counts/s) for @p seconds. */
static Result drive(const double cps[4], double seconds, double register_period_us,
                    unsigned seed, int component /* 0 x, 1 y, 2 yaw */) {
    srand(seed);
    WheelOdometry odom((float)M_PER_COUNT, (float)LEVER_M, (float)MAX_CPS);
    double t = 1234.0 + rand() % 1000;          // us
    double end = t + seconds * 1e6, start = t;
    double last_control_ms = floor(t / 1000);
    double next_sample = t + 500e3;             // skip the start-up
    Result r = {0, 0, 0, 0, 1e9, -1e9, 0, 0};
    int samples = 0;
    // the old estimator's state
    int32_t old_counts[4] = {0, 0, 0, 0};
    double old_enc_ms = floor(t / 1000), old_odom_ms = floor(t / 1000), old_v = 0, old_pose = 0;
    bool first = true;

    while (t < end) {
        t += 1000.0 + rand() % 60;              // delay(1) and the rest of loop()
        if (floor(t / 1000) - last_control_ms >= 2) {
            last_control_ms = floor(t / 1000);
            t += 480.0 + rand() % 80;           // the I2C read of 16 bytes
            double seen = register_period_us > 0
                ? floor((t - start) / register_period_us) * register_period_us : (t - start);
            int32_t counts[4];
            for (int i = 0; i < 4; i++) {
                counts[i] = (int32_t)floor(cps[i] * seen * 1e-6);
            }
            odom.update(counts, (uint32_t)t);

            // --- what the firmware did before ---
            double now_ms = floor(t / 1000);
            if (first) {
                first = false;
            } else if (now_ms - old_enc_ms > 0) {
                double dt = (now_ms - old_enc_ms) / 1000.0;
                double w[4];
                for (int i = 0; i < 4; i++) {
                    w[i] = (counts[i] - old_counts[i]) * M_PER_COUNT / dt;
                }
                old_v = component == 0 ? (w[0] + w[1] + w[2] + w[3]) / 4
                      : component == 1 ? (-w[0] + w[1] + w[2] - w[3]) / 4
                      : (-w[0] + w[1] - w[2] + w[3]) / (4 * LEVER_M);
            }
            for (int i = 0; i < 4; i++) {
                old_counts[i] = counts[i];
            }
            old_enc_ms = now_ms;
            t += 150.0 + rand() % 40;           // the I2C write of the speeds
            double odom_ms = floor(t / 1000);
            if (odom_ms - old_odom_ms >= 2) {
                old_pose += (odom_ms - old_odom_ms) / 1000.0 * old_v;
                old_odom_ms = odom_ms;
            }
        }
        if (t >= next_sample) {                 // Core 1 publishing at 50 Hz
            next_sample += 20e3;
            double v = component == 0 ? odom.vx : component == 1 ? odom.vy : odom.wz;
            r.v_mean += v;
            r.old_v_mean += old_v;
            if (v < r.v_min) r.v_min = v;
            if (v > r.v_max) r.v_max = v;
            samples++;
        }
    }
    r.v_mean /= samples;
    r.old_v_mean /= samples;
    r.x = odom.x; r.y = odom.y; r.yaw = odom.yaw;
    r.old_pose = old_pose;
    return r;
}

#define NEAR(a, b, tol) (fabs((a) - (b)) <= (tol))

int main() {
    setvbuf(stdout, NULL, _IONBF, 0);       // so a failed assert does not swallow the table
    // 0.2 m/s real forward = 3035 counts/s on every wheel
    const double v = 0.2, c = v / M_PER_COUNT;
    const double fwd[4] = {c, c, c, c};
    const double left[4] = {-c, c, c, -c};
    const double w = 0.6, cw = w * LEVER_M / M_PER_COUNT;       // 0.6 rad/s CCW
    const double ccw[4] = {-cw, cw, -cw, cw};

    printf("%-36s %10s %8s %12s   %s\n", "", "pose", "v mean", "v range", "before: v mean / pose");
    double old_lo = 1e9, old_hi = -1e9;
    for (double period : {0.0, 10000.0}) {
        // Continuous register: steady to 3 %. A 10 ms register hands over its
        // counts in lumps, so single samples ripple, but the mean holds.
        const double mean_tol = period > 0 ? 0.03 : 0.01, ripple = period > 0 ? 0.25 : 0.03;
        for (unsigned seed = 1; seed <= 4; seed++) {
            Result f = drive(fwd, 5.0, period, seed, 0);
            // Pose: exact up to one register refresh of travel.
            assert(NEAR(f.x, v * 5.0, v * 0.012) && NEAR(f.y, 0, 1e-3) && NEAR(f.yaw, 0, 1e-3));
            assert(NEAR(f.v_mean, v, v * mean_tol));
            assert(f.v_min > v * (1 - ripple) && f.v_max < v * (1 + ripple));
            printf("forward 0.2 m/s, register %-10s %8.3f m %8.3f  %.3f-%.3f",
                   period > 0 ? "10 ms" : "continuous", f.x, f.v_mean, f.v_min, f.v_max);
            if (period > 0) {
                printf("\n");
            } else {
                printf("   %.3f / %.3f m\n", f.old_v_mean, f.old_pose);
                if (f.old_v_mean / v < old_lo) old_lo = f.old_v_mean / v;
                if (f.old_v_mean / v > old_hi) old_hi = f.old_v_mean / v;
            }
        }
        Result s = drive(left, 5.0, period, 7, 1);
        assert(NEAR(s.y, v * 5.0, v * 0.012) && NEAR(s.x, 0, 1e-3) && NEAR(s.v_mean, v, v * mean_tol));
        Result t = drive(ccw, 5.0, period, 9, 2);
        assert(NEAR(t.yaw, w * 5.0, w * 0.012) && NEAR(t.x, 0, 1e-3) && NEAR(t.v_mean, w, w * mean_tol));
        printf("turn 0.6 rad/s,  register %-10s %8.3f rad %6.3f  %.3f-%.3f\n",
               period > 0 ? "10 ms" : "continuous", t.yaw, t.v_mean, t.v_min, t.v_max);
    }
    printf("before, the forward velocity read %.0f %% to %.0f %% fast (continuous register)\n",
           (old_lo - 1) * 100, (old_hi - 1) * 100);
    assert(old_lo > 1.05);      // the fault this replaces is really there in the simulation

    // A quarter circle: forward while turning ends where geometry says.
    {
        WheelOdometry o((float)M_PER_COUNT, (float)LEVER_M, (float)MAX_CPS);
        const double radius = 0.5, speed = 0.2, rate = speed / radius;
        int32_t counts[4] = {0, 0, 0, 0};
        o.update(counts, 0);
        for (int i = 1; i <= 3927; i++) {       // pi/2 / 0.4 rad/s = 3.927 s in 1 ms steps
            double tt = i * 1e-3;
            double lin = speed * tt / M_PER_COUNT, rot = rate * tt * LEVER_M / M_PER_COUNT;
            int32_t now[4] = {(int32_t)floor(lin - rot), (int32_t)floor(lin + rot),
                              (int32_t)floor(lin - rot), (int32_t)floor(lin + rot)};
            o.update(now, (uint32_t)(i * 1000));
        }
        assert(NEAR(o.x, radius, 0.002) && NEAR(o.y, radius, 0.002) && NEAR(o.yaw, M_PI / 2, 0.002));
    }

    // One corrupt read costs nothing; a counter restart is picked up after three.
    {
        WheelOdometry o((float)M_PER_COUNT, (float)LEVER_M, (float)MAX_CPS);
        int32_t a[4] = {1000, 1000, 1000, 1000}, bad[4] = {1000, 0x5A5A5A5A, 1000, 1000};
        int32_t b[4] = {1020, 1020, 1020, 1020};
        assert(o.update(a, 0));
        assert(!o.update(bad, 3000) && o.x == 0.0);
        assert(o.update(b, 6000) && NEAR(o.x, 20 * M_PER_COUNT, 1e-9));
        int32_t zero[4] = {0, 0, 0, 0}, moved[4] = {30, 30, 30, 30};
        assert(!o.update(zero, 9000) && !o.update(zero, 12000) && !o.update(zero, 15000));
        assert(o.rejected == 4);
        assert(o.update(moved, 18000) && NEAR(o.x, 50 * M_PER_COUNT, 1e-9));
    }

    // The int32 counters and micros() both wrap without a jump.
    {
        WheelOdometry o((float)M_PER_COUNT, (float)LEVER_M, (float)MAX_CPS);
        int32_t a[4] = {INT32_MAX - 5, INT32_MAX - 5, INT32_MAX - 5, INT32_MAX - 5};
        int32_t b[4] = {INT32_MIN + 4, INT32_MIN + 4, INT32_MIN + 4, INT32_MIN + 4};
        o.update(a, 0xFFFFFF00u);
        assert(o.update(b, 0x00000A00u) && NEAR(o.x, 10 * M_PER_COUNT, 1e-9));
        assert(o.vx > 0 && o.vx < 1.0f);
    }

    // Stopped: the velocity goes to exactly zero once the window has passed.
    {
        WheelOdometry o((float)M_PER_COUNT, (float)LEVER_M, (float)MAX_CPS);
        int32_t c0[4] = {0, 0, 0, 0}, c1[4] = {50, 50, 50, 50};
        o.update(c0, 0);
        o.update(c1, 3000);
        assert(o.vx > 0);
        for (int i = 2; i < 2 + WheelOdometry::WINDOW; i++) {
            o.update(c1, (uint32_t)(i * 3000));
        }
        assert(o.vx == 0.0f && o.vy == 0.0f && o.wz == 0.0f);
    }
    printf("all passed\n");
    return 0;
}
