#!/usr/bin/env python3
"""
odom_check: measure the base's real turn and distance against the wheel
odometry and the command, to calibrate the mecanum kinematics and the EKF.

    ros2 run alfie_bringup odom_check spin            # 360 deg CCW then CW
    ros2 run alfie_bringup odom_check drive           # 1.0 m forward, then back
    ros2 run alfie_bringup odom_check drive --distance 1.5 --measured 0.98
    ros2 run alfie_bringup odom_check steady          # does he do what he is told?

spin:  turns by the GYRO (BNO085, trusted: its integral matches the chip's own
       quaternion), at a commanded 0.6 rad/s, and reports per direction the
       gyro, wheel-odometry and commanded angles. Put a tape mark under the
       front of the base first: it should end facing the mark.
drive: drives by the WHEEL odometry at 0.2 m/s; measure the real distance
       with a tape (or pass --measured) for the linear scale.
steady: holds each of --speeds (forward, then back) and each of --rates (CCW,
       then CW) and compares the SETTLED wheel speed, and for turns the gyro,
       with the command. The totals of spin and drive include starting and
       coasting, which is several percent of a short run; this leaves them
       out. Needs the wheel odometry to be right first (spin and drive).

Needs room (spin: 0.5 m around; drive: the distance ahead, then back) and the
e-stop clear. Commands go to cmd/base/nav (mux priority 40), so the joystick or
VR takes over at any time; Ctrl-C stops the base. Don't run it with Nav2
driving.

Every ratio it prints should be near 1.00: the drive board's commands and
odometry are both real distances (picomecanumdriver config.h, calibrated with
this tool 2026-12-06; before that the base moved 1.98x what it was told and
reported 60 % of it). Each summary names the firmware constant to change when
a ratio is off. See the README, "Odometry".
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

# picomecanumdriver config.h, for the advice printed when a ratio is off.
LEVER_MM = 170.8                # ROTATION_LEVER_MM
WHEEL_MM = 78.2                 # WHEEL_DIAMETER_MM
SETTLE_S = 2.0


class OdomCheck(Node):
    def __init__(self):
        super().__init__('odom_check')
        self.pub = self.create_publisher(Twist, '/alfie/cmd/base/nav', 10)
        self.gyro = self.wheel_wz = self.wheel_vx = 0.0
        self.t_imu = self.t_odom = None
        self.rec = None             # (time, wheel vx, wheel wz, gyro) while recording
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
        if self.rec is not None:
            self.rec.append((now, self.wheel_vx, self.wheel_wz, self.gyro))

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
        _, cmd, timed_out = node.run_until(
            0.0, sign * args.rate,
            lambda: abs(node.int['gyro']) >= target - 0.2 * abs(node.gyro),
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
    if abs(w / g - 1.0) > 0.02:
        print(f'The wheel odometry {"under" if w < g else "over"}-reports turns by '
              f'{abs(1 - w / g) * 100:.1f} %. If straight runs are right (drive: real/wheel '
              f'near 1.00), the firmware\'s ROTATION_LEVER_MM should be '
              f'{LEVER_MM * w / g:.1f}, not {LEVER_MM:.1f}; if they are off by the same '
              'factor, it is WHEEL_DIAMETER_MM. The EKF takes yaw from the gyro either way.')
    else:
        print('The wheel odometry turns match the gyro.')
    if abs(g / c - 1.0) > 0.03:
        print(f'He turns {g / c:.2f}x what he is told. If wheel/gyro is right, that is the '
              'firmware\'s HIWONDER_SPEED_GAIN: see `odom_check steady`.')


def drive(node, args):
    for sign, name in ((1, 'forward'), (-1, 'back')):
        input(f'\n{name} {args.distance:.2f} m by wheel odometry at {args.speed} m/s. '
              f'Clear {args.distance + 0.5:.1f} m {name}, mark the floor, Enter to go ')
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
            ratio = measured / abs(w)
            print(f'  real/wheel {ratio:.3f}   real/commanded {measured / abs(cmd):.3f}')
            if abs(ratio - 1.0) > 0.02:
                print(f'  -> if both legs agree, the firmware\'s WHEEL_DIAMETER_MM should be '
                      f'{WHEEL_MM * ratio:.1f}, not {WHEEL_MM:.1f}')


SETTLE_SKIP_S = 1.0             # steady: left out of each hold while he gets up to speed
HOLD_MAX_S = 8.0


def hold(node, vx, wz, done):
    """Command (vx, wz) until done() or HOLD_MAX_S; the mean wheel speed, wheel
    turn rate and gyro rate after SETTLE_SKIP_S, with the seconds they cover."""
    node.reset()
    node.rec = []
    start = time.monotonic()

    def finished():
        if vx and time.monotonic() - start > 1.5 and abs(node.int['wheel_x']) < 0.01:
            raise RuntimeError('the wheel odometry is not moving: stopped.')
        return done()
    try:
        node.run_until(vx, wz, finished, timeout_s=HOLD_MAX_S)
    finally:
        rec, node.rec = node.rec, None
    # run_until settles for SETTLE_S after the command ends, with ten zero
    # commands (0.5 s) before that: neither belongs to the hold.
    end = time.monotonic() - SETTLE_S - 0.5
    rows = [r for r in rec if start + SETTLE_SKIP_S <= r[0] <= end]
    if len(rows) < 25:
        return None
    n = len(rows)
    return (sum(r[1] for r in rows) / n, sum(r[2] for r in rows) / n,
            sum(r[3] for r in rows) / n, rows[-1][0] - rows[0][0])


def steady(node, args):
    speeds = [float(v) for v in args.speeds.split(',') if v.strip()]
    rates = [float(v) for v in args.rates.split(',') if v.strip()]
    distance = args.distance or 1.2
    angle = math.radians(min(args.angle, 180.0))
    input(f'\nsteady: forward and back up to {distance:.1f} m at {speeds} m/s commanded, then '
          f'turns of up to {math.degrees(angle):.0f} deg at {rates} rad/s. Clear '
          f'{distance + 0.5:.1f} m ahead and 0.5 m around, Enter to go (Ctrl-C to stop) ')
    print('   commanded        wheels   wheels/commanded        gyro   gyro/commanded   settled s')
    ratios = []
    for v in speeds:
        for sign in (1, -1):
            got = hold(node, sign * v, 0.0, lambda: abs(node.int['wheel_x']) >= distance)
            if got is None:
                print(f'  {sign * v:+.3f} m/s      too short to settle')
                continue
            ratios.append(got[0] / (sign * v))
            print(f'  {sign * v:+.3f} m/s    {got[0]:+.4f}        {ratios[-1]:.3f}'
                  f'{"":>32}{got[3]:.1f}')
    for w in rates:
        for sign in (1, -1):
            got = hold(node, 0.0, sign * w,
                       lambda: abs(node.int['gyro']) >= angle - 0.2 * abs(node.gyro))
            if got is None:
                print(f'  {sign * w:+.3f} rad/s    too short to settle')
                continue
            ratios.append(got[2] / (sign * w))
            print(f'  {sign * w:+.3f} rad/s  {got[1]:+.4f}        {got[1] / (sign * w):.3f}     '
                  f'{got[2]:+.4f}        {ratios[-1]:.3f}          {got[3]:.1f}')
    if ratios:
        print(f'\nHe does {min(ratios):.2f}x to {max(ratios):.2f}x what he is told (wheels for '
              'straight runs, gyro for turns). 1.00 is right; if the wheel odometry is '
              'right (spin, drive) and this is not, multiply the firmware\'s '
              'HIWONDER_SPEED_GAIN by the straight-run figure.')


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('test', choices=('spin', 'drive', 'steady'))
    p.add_argument('--speeds', default='0.1,0.2,0.3', help='steady: commanded m/s, each')
    p.add_argument('--rates', default='0.3,0.6', help='steady: commanded rad/s, each')
    p.add_argument('--angle', type=float, default=360.0, help='spin: degrees per direction')
    p.add_argument('--rate', type=float, default=0.6, help='spin: commanded rad/s')
    p.add_argument('--distance', type=float, default=None,
                   help='metres each way (drive: 1.0, steady: at most 1.2)')
    p.add_argument('--speed', type=float, default=0.2, help='drive: m/s')
    p.add_argument('--measured', type=float, default=None, help='drive: tape-measured metres')
    args = p.parse_args()
    rclpy.init()
    node = OdomCheck()
    try:
        node.wait_inputs()
        if args.test == 'drive' and args.distance is None:
            args.distance = 1.0
        {'spin': spin, 'drive': drive, 'steady': steady}[args.test](node, args)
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
