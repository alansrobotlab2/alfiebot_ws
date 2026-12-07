#!/usr/bin/env python3
"""
odom_check: measure the base's real turn and distance against the wheel
odometry and the command, to calibrate the mecanum kinematics and the EKF.

    ros2 run alfie_bringup odom_check spin            # 360 deg CCW then CW
    ros2 run alfie_bringup odom_check drive           # 1.0 m forward, then back
    ros2 run alfie_bringup odom_check drive --distance 1.5 --measured 0.98

spin:  turns by the GYRO (BNO085, trusted: its integral matches the chip's own
       quaternion), at a commanded 0.3 rad/s, and reports per direction the
       gyro, wheel-odometry and commanded angles. Put a tape mark under the
       front of the base first: it should end facing the mark.
drive: drives by the WHEEL odometry at 0.1 m/s; measure the real distance
       with a tape (or pass --measured) for the linear scale.

Needs room (spin: 0.5 m around; drive: the distance ahead, then back) and the
e-stop clear. Commands go to cmd/base/nav (mux priority 40), so the joystick or
VR takes over at any time; Ctrl-C stops the base. Don't run it with Nav2
driving.

Measured 2026-12-06: the base moves 1.98x what it is commanded, turning and
straight. That is left alone (GR00T and teleoperation were recorded with it;
the nav guard scales Nav2's commands), so expect gyro/commanded and
real/commanded near 1.98. The wheel odometry should match reality: wheel/gyro
and real/wheel near 1.00 with the drive board firmware of that date (0.60 and
1.5-1.65 before it). See the README, "Odometry".
"""
import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

# Firmware geometry (picomecanumdriver config.h): rotation lever arm lx + ly.
LEVER_M = (0.1705 + 0.183) / 2.0
SETTLE_S = 2.0


class OdomCheck(Node):
    def __init__(self):
        super().__init__('odom_check')
        self.pub = self.create_publisher(Twist, '/alfie/cmd/base/nav', 10)
        self.gyro = self.wheel_wz = self.wheel_vx = 0.0
        self.t_imu = self.t_odom = None
        self.int = {'gyro': 0.0, 'wheel_yaw': 0.0, 'wheel_x': 0.0}
        self.create_subscription(Imu, '/alfie/imu', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/alfie/low/odom', self._on_odom,
                                 qos_profile_sensor_data)

    def _on_imu(self, m):
        now = time.monotonic()
        if self.t_imu is not None:
            self.int['gyro'] += m.angular_velocity.z * (now - self.t_imu)
        self.t_imu, self.gyro = now, m.angular_velocity.z

    def _on_odom(self, m):
        now = time.monotonic()
        if self.t_odom is not None:
            dt = now - self.t_odom
            self.int['wheel_yaw'] += m.twist.twist.angular.z * dt
            self.int['wheel_x'] += m.twist.twist.linear.x * dt
        self.t_odom = now
        self.wheel_vx, self.wheel_wz = m.twist.twist.linear.x, m.twist.twist.angular.z

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_inputs(self):
        end = time.monotonic() + 5.0          # discovery is slow on a loaded Orin
        while time.monotonic() < end and (self.t_imu is None or self.t_odom is None):
            self.spin_for(0.1)
        if self.t_imu is None or self.t_odom is None:
            missing = [n for n, t in (('/alfie/imu', self.t_imu),
                                      ('/alfie/low/odom', self.t_odom)) if t is None]
            sys.exit(f'no data on {", ".join(missing)}: is the bringup running?')

    def send(self, vx=0.0, wz=0.0):
        t = Twist()
        t.linear.x, t.angular.z = vx, wz
        self.pub.publish(t)

    def run_until(self, vx, wz, done, timeout_s):
        """Command (vx, wz) at 20 Hz until done() or timeout, then stop and settle.
        Returns (commanded integral of vx, of wz, timed out)."""
        cmd_x = cmd_z = 0.0
        start = last = time.monotonic()
        timed_out = False
        try:
            while not done():
                now = time.monotonic()
                if now - start > timeout_s:
                    timed_out = True
                    break
                self.send(vx, wz)
                cmd_x += vx * (now - last)
                cmd_z += wz * (now - last)
                last = now
                self.spin_for(0.05)
        finally:
            for _ in range(10):
                self.send()
                self.spin_for(0.05)
        self.spin_for(SETTLE_S)          # let it coast to a stop; keep integrating
        return cmd_x, cmd_z, timed_out

    def reset(self):
        for k in self.int:
            self.int[k] = 0.0


def spin(node, args):
    target = math.radians(args.angle)
    rows = []
    for sign, name in ((1, 'CCW'), (-1, 'CW')):
        input(f'\n{name} {args.angle:.0f} deg at {args.rate} rad/s commanded. Mark the floor '
              'under the front of the base, clear 0.5 m around, Enter to go (Ctrl-C to quit) ')
        node.reset()
        # Stop a little early: the base lags ~0.2 s and keeps turning while it slows.
        early = 0.2 * args.rate * 1.95
        _, cmd, timed_out = node.run_until(
            0.0, sign * args.rate, lambda: abs(node.int['gyro']) >= target - early,
            timeout_s=4 * target / args.rate)
        g, w = node.int['gyro'], node.int['wheel_yaw']
        rows.append((name, g, w, cmd))
        print(f'  gyro {math.degrees(g):+7.1f} deg   wheel odometry {math.degrees(w):+7.1f} deg   '
              f'commanded {math.degrees(cmd):+7.1f} deg' + ('   (TIMED OUT)' if timed_out else ''))
        print(f'  -> it should now face the mark again, {math.degrees(abs(g) - target):+.1f} deg '
              'past it by the gyro. If not, the gyro scale is off (tell Claude by how much).')
    g = sum(abs(r[1]) for r in rows)
    w = sum(abs(r[2]) for r in rows)
    c = sum(abs(r[3]) for r in rows)
    print(f'\nwheel/gyro {w / g:.3f}   gyro/commanded {g / c:.3f}')
    if abs(w / g - 1.0) > 0.05:
        print(f'The wheel odometry {"under" if w < g else "over"}-reports turns by '
              f'{abs(1 - w / g) * 100:.0f} %. If straight runs are right (drive: real/wheel '
              f'near 1.00), the rotation lever arm is {LEVER_M * w / g * 1000:.1f} mm, not '
              f'{LEVER_M * 1000:.1f} mm; if they are off by the same factor, it is the '
              'firmware\'s ODOM_DISTANCE_SCALE. The EKF takes yaw from the gyro either way.')
    else:
        print('The wheel odometry turns match the gyro.')


def drive(node, args):
    for sign, name in ((1, 'forward'), (-1, 'back')):
        input(f'\n{name} {args.distance:.2f} m by wheel odometry, commanded {args.speed} m/s '
              f'(he moves at about twice that). Clear {args.distance + 0.5:.1f} m {name}, '
              'mark the floor, Enter to go ')
        node.reset()
        started = time.monotonic()

        def done():
            # This leg ends on the wheel odometry: if that stays at zero the
            # base would run on to the timeout, so give up after 1.5 s.
            if time.monotonic() - started > 1.5 and abs(node.int['wheel_x']) < 0.01:
                raise RuntimeError('the wheel odometry is not moving: stopped. Check '
                                   '/alfie/low/odom while pushing the base by hand.')
            return abs(node.int['wheel_x']) >= args.distance
        cmd, _, timed_out = node.run_until(
            sign * args.speed, 0.0, done, timeout_s=3 * args.distance / args.speed)
        w = node.int['wheel_x']
        print(f'  wheel odometry {w:+.3f} m   commanded {cmd:+.3f} m   gyro turned '
              f'{math.degrees(node.int["gyro"]):+.1f} deg' + ('   (TIMED OUT)' if timed_out else ''))
        measured = args.measured
        if measured is None:
            text = input('  measured with a tape (m, Enter to skip): ')
            try:                    # "0.91", "0.91 m", "0.91m"
                measured = float(text.lower().replace('m', '').strip() or 'nan')
            except ValueError:
                print(f'  could not read "{text}" as metres')
                measured = float('nan')
        if not math.isnan(measured):
            print(f'  real/wheel {measured / abs(w):.3f}   real/commanded {measured / abs(cmd):.3f}')


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('test', choices=('spin', 'drive'))
    p.add_argument('--angle', type=float, default=360.0, help='spin: degrees per direction')
    p.add_argument('--rate', type=float, default=0.3, help='spin: commanded rad/s')
    p.add_argument('--distance', type=float, default=1.0, help='drive: metres each way')
    p.add_argument('--speed', type=float, default=0.1, help='drive: m/s')
    p.add_argument('--measured', type=float, default=None, help='drive: tape-measured metres')
    args = p.parse_args()
    rclpy.init()
    node = OdomCheck()
    try:
        node.wait_inputs()
        (spin if args.test == 'spin' else drive)(node, args)
    except KeyboardInterrupt:
        print('\nstopped')
    except RuntimeError as e:
        print(f'\n{e}')
    except EOFError:
        print('\nnothing to read Enter from: run this in a terminal of its own. '
              'The base was not moved.')
    finally:
        for _ in range(5):
            node.send()
            time.sleep(0.02)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
