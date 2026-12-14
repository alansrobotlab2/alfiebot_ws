#!/usr/bin/env python3
"""
odom_check: measure the base's real turn and distance against the wheel
odometry and the command, to calibrate the mecanum kinematics and the EKF.

    ros2 run alfie_bringup odom_check spin            # 360 deg CCW then CW
    ros2 run alfie_bringup odom_check drive           # 1.0 m forward, then back
    ros2 run alfie_bringup odom_check drive --distance 1.5 --measured 0.98
    ros2 run alfie_bringup odom_check steady          # does he do what he is told?
    ros2 run alfie_bringup odom_check turns           # 5 turns, checked with the camera
    ros2 run alfie_bringup odom_check turns --turns 5 --rate 0.3 --cw --by wheel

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
turns: turns --turns times on the spot by the gyro (--by wheel: by the wheel
       odometry) and measures with the camera where he really ended up
       (camera_turn.py), so the gyro, the BNO085's own fused heading, the
       wheels and the EKF are each compared with the REAL turn. This is what
       can see a gyro scale error: 0.5 % is 1.8 deg in one turn and 9 deg in
       five. By the gyro he should end facing where he started. Needs the
       depth pipeline (`ros2 run alfie_depth depth`) and something with detail
       0.3 to 4 m in front of him; the head is held straight ahead meanwhile.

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

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu

# picomecanumdriver config.h, for the advice printed when a ratio is off.
LEVER_MM = 170.8                # ROTATION_LEVER_MM
WHEEL_MM = 78.2                 # WHEEL_DIAMETER_MM
SETTLE_S = 2.0


DEPTH = '/alfie/depth'
STOP_EARLY = 0.007              # rad: turns by the gyro coasts 0.4 deg from its slowest rate


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class OdomCheck(Node):
    def __init__(self):
        # TF is on /alfie/tf (turns looks up where the camera sits on the base).
        super().__init__('odom_check', cli_args=[
            '--ros-args', '-r', '/tf:=/alfie/tf', '-r', '/tf_static:=/alfie/tf_static'])
        self.pub = self.create_publisher(Twist, '/alfie/cmd/base/nav', 10)
        self.gyro = self.wheel_wz = self.wheel_vx = 0.0
        self.t_imu = self.t_odom = None
        self.rec = None             # (time, wheel vx, wheel wz, gyro) while recording
        # wheel_pose and chip are sums of the steps of a heading (the drive
        # board's pose, the BNO085's fused quaternion), so nothing is lost
        # between messages; ekf likewise once turns subscribes to it.
        self.int = {'gyro': 0.0, 'wheel_yaw': 0.0, 'wheel_x': 0.0,
                    'wheel_pose': 0.0, 'chip': 0.0, 'ekf': 0.0}
        self.last_yaw = {}
        self.chip_kind = None       # which quaternion the back board sends (it can switch)
        self.chip_switched = False
        self.tilt = []              # gyro x, y while recording (rocking)
        self.create_subscription(Imu, '/alfie/imu', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/alfie/low/odom', self._on_odom,
                                 qos_profile_sensor_data)

    def _on_imu(self, m):
        now = time.monotonic()
        if self.t_imu is not None:
            self.int['gyro'] += m.angular_velocity.z * (now - self.t_imu)
        self.t_imu, self.gyro = now, m.angular_velocity.z
        # imu_bridge marks the compass-free quaternion with covariance -1; its
        # yaw and the compass one's are unrelated, so a switch is not a step.
        kind = m.orientation_covariance[0] < 0
        if kind != self.chip_kind:
            self.chip_switched = self.chip_kind is not None
            self.chip_kind = kind
            self.last_yaw.pop('chip', None)
        self._step('chip', _yaw(m.orientation))
        if self.rec is not None:
            self.tilt.append((m.angular_velocity.x, m.angular_velocity.y))

    def _step(self, key, yaw):
        if key in self.last_yaw:
            self.int[key] += _wrap(yaw - self.last_yaw[key])
        self.last_yaw[key] = yaw

    def _on_odom(self, m):
        now = time.monotonic()
        if self.t_odom is not None:
            dt = now - self.t_odom
            self.int['wheel_yaw'] += m.twist.twist.angular.z * dt
            self.int['wheel_x'] += m.twist.twist.linear.x * dt
        self.t_odom = now
        self._step('wheel_pose', _yaw(m.pose.pose.orientation))
        self.wheel_vx, self.wheel_wz = m.twist.twist.linear.x, m.twist.twist.angular.z
        if self.rec is not None:
            self.rec.append((now, self.wheel_vx, self.wheel_wz, self.gyro))

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_inputs(self):
        end = time.monotonic() + 10.0         # discovery is slow on a loaded Orin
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
        self.chip_switched = False

    # --- turns: the camera, where it sits on the base, the head held still ---

    def enable_camera(self):
        from alfie_msgs.msg import HeadCmd, ServoCmd
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CameraInfo, Image
        from tf2_ros import Buffer, TransformListener
        self.image = self.depth = self.k = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        # Reliable: best-effort loses most multi-MB images between processes.
        big = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, f'{DEPTH}/left/image_resize',
                                 lambda m: setattr(self, 'image', m), big)
        self.create_subscription(Image, f'{DEPTH}/depth',
                                 lambda m: setattr(self, 'depth', m), big)
        self.create_subscription(
            CameraInfo, f'{DEPTH}/left/camera_info_resize',
            lambda m: setattr(self, 'k', np.array(m.k).reshape(3, 3)), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/alfie/odom',
                                 lambda m: self._step('ekf', _yaw(m.pose.pose.orientation)), 50)
        # The head straight ahead through the mux's "nav" head input (above the
        # agent and idle, below VR): a head that follows someone mid-run takes
        # the scene out of view. Eyes off.
        head = HeadCmd()
        for i in range(3):
            servo = ServoCmd()
            servo.enabled, servo.target_location = True, 0.0
            servo.target_speed, servo.target_acceleration = 1.5, 4.0
            head.servos[i] = servo
        head.eye_pwm = [0, 0]
        pub = self.create_publisher(HeadCmd, '/alfie/cmd/head/nav', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(0.1, lambda: pub.publish(head))

    def view(self):
        """A fresh (gray image, depth, K, base_footprint <- camera) for camera_turn."""
        from rclpy.time import Time

        from alfie_bringup.camera_turn import pose_matrix
        self.image = self.depth = None
        end = time.monotonic() + 8.0
        while time.monotonic() < end and (self.image is None or self.depth is None
                                          or self.k is None):
            self.spin_for(0.05)
        if self.image is None or self.depth is None or self.k is None:
            raise RuntimeError(f'no image, depth or camera_info on {DEPTH}: is the depth '
                               'pipeline running (ros2 run alfie_depth depth)?')
        im, dm = self.image, self.depth
        if dm.encoding != '32FC1':
            raise RuntimeError(f'{DEPTH}/depth is {dm.encoding}, expected 32FC1')
        channels = len(im.data) // (im.height * im.width)
        gray = np.frombuffer(im.data, np.uint8).reshape(im.height, im.width, channels)
        gray = gray[:, :, :3].mean(axis=2).astype(np.uint8) if channels >= 3 else gray[:, :, 0]
        depth = np.frombuffer(dm.data, np.float32).reshape(dm.height, dm.width)
        end = time.monotonic() + 3.0
        while True:
            try:
                tf = self.buffer.lookup_transform('base_footprint', im.header.frame_id,
                                                  Time.from_msg(im.header.stamp))
                break
            except Exception as e:      # any TF2 exception: keep waiting
                if time.monotonic() > end:
                    raise RuntimeError(f'no TF base_footprint <- {im.header.frame_id}: {e}')
                self.spin_for(0.05)
        t, q = tf.transform.translation, tf.transform.rotation
        return (gray.copy(), depth.copy(), self.k.copy(),
                pose_matrix((t.x, t.y, t.z), (q.x, q.y, q.z, q.w)))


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


def turns(node, args):
    from alfie_bringup import camera_turn

    goal = abs(args.turns) * 2 * math.pi
    sign, name = (-1, 'CW') if args.cw else (1, 'CCW')
    node.enable_camera()
    if not args.yes:
        input(f'\n{args.turns:g} turns {name} at {args.rate} rad/s by the '
              f'{"gyro" if args.by == "gyro" else "wheel odometry"}, about '
              f'{goal / args.rate + 15:.0f} s. Face him at something with detail 0.3 to 4 m '
              'away, clear 0.5 m around, Enter to go (Ctrl-C to quit) ')
    node.spin_for(4.0)              # the head settles straight ahead
    start = node.view()
    node.reset()
    node.rec, node.tilt = [], []
    key = 'gyro' if args.by == 'gyro' else 'wheel_pose'
    began = time.monotonic()
    timed_out = False
    try:
        while True:
            left = goal - abs(node.int[key])
            if left <= (STOP_EARLY if args.by == 'gyro' else 0.0):
                break
            if time.monotonic() - began > 1.5 * goal / args.rate + 40:
                timed_out = True
                break
            if time.monotonic() - began > 3.0 and abs(node.int[key]) < 0.02:
                raise RuntimeError(f'the {"gyro" if args.by == "gyro" else "wheel odometry"} '
                                   'is not turning: stopped.')
            # By the gyro the last degrees are taken slowly, to stop on the angle.
            rate = min(args.rate, max(0.05, 0.8 * left)) if args.by == 'gyro' else args.rate
            node.send(0.0, sign * rate)
            node.spin_for(0.05)
    finally:
        for _ in range(10):
            node.send()
            node.spin_for(0.05)
    node.spin_for(2.5)
    took = time.monotonic() - began
    rock, node.rec = node.tilt, None
    end = node.view()
    got = {k: math.degrees(node.int[k]) for k in ('gyro', 'chip', 'wheel_pose', 'ekf')}
    seen = camera_turn.turn_between(start, end)
    back = camera_turn.turn_between(end, start)
    print(f'\n{args.turns:g} turns {name} at {args.rate} rad/s by the '
          f'{"gyro" if args.by == "gyro" else "wheel odometry"}, {took:.0f} s'
          + ('   (TIMED OUT)' if timed_out else ''))
    real = None
    if seen is None:
        print('camera: could not match the view at the end with the one at the start, so '
              'the real turn is not known. Face him at something with more detail.')
    else:
        off, shift, inliers, matches = seen
        # The camera gives the turn within +-180 deg; the wheels say which lap.
        real = got['wheel_pose'] + _wrap(math.radians(off - got['wheel_pose'])) * 180 / math.pi
        print(f'camera: he ended {off:+.2f} deg from where he started, {shift[0]:+.3f} m '
              f'forward and {shift[1]:+.3f} m left of it ({inliers} of {matches} matches'
              + ('' if back is None else f'; the other way round {-back[0]:+.2f} deg') + ')')
        if back is not None and abs(off + back[0]) > 0.5:
            print('  the two directions disagree by more than 0.5 deg: do not trust this run.')
        if abs(off) > 15:
            print('  more than 15 deg from the start the camera reads up to 2 % of that off.')
        print(f'  real turn        {real:+9.2f} deg')
    for label, k in (('gyro (/alfie/imu)', 'gyro'), ('BNO085 heading', 'chip'),
                     ('wheel odometry', 'wheel_pose'), ('EKF (/alfie/odom)', 'ekf')):
        line = f'  {label:<17}{got[k]:+9.2f} deg'
        if real:
            line += f'   {got[k] - real:+6.2f} deg   {100 * (got[k] - real) / real:+.2f} %'
        if k == 'chip' and node.chip_switched:
            line += '   (the board switched quaternion: not valid)'
        print(line)
    if rock:
        gx, gy = np.std([r[0] for r in rock]), np.std([r[1] for r in rock])
        print(f'  rocking: gyro x, y {gx:.3f}, {gy:.3f} rad/s rms (0.02-0.04 on 2026-12-08)')
    if real and seen is not None:
        ratio = real / got['gyro']
        if abs(ratio - 1.0) > 0.002:
            print(f'The gyro reads {abs(1 - 1 / ratio) * 100:.2f} % '
                  f'{"low" if ratio > 1 else "high"}. If more runs, both directions, agree: '
                  f"multiply imu_bridge's yaw_rate_scale by {ratio:.4f}.")
        else:
            print('The gyro is within 0.2 % of the real turn (one run scatters about 0.1 %).')
        wheel = got['wheel_pose'] / real
        if abs(wheel - 1.0) > 0.02:
            print(f'The wheel odometry reads {wheel:.3f}x the real turn: the firmware\'s '
                  f'ROTATION_LEVER_MM should be {LEVER_MM * wheel:.1f}, not {LEVER_MM:.1f}.')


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
    p.add_argument('test', choices=('spin', 'drive', 'steady', 'turns'))
    p.add_argument('--speeds', default='0.1,0.2,0.3', help='steady: commanded m/s, each')
    p.add_argument('--rates', default='0.3,0.6', help='steady: commanded rad/s, each')
    p.add_argument('--angle', type=float, default=360.0, help='spin: degrees per direction')
    p.add_argument('--rate', type=float, default=None,
                   help='commanded rad/s (spin: 0.6, turns: 0.3)')
    p.add_argument('--turns', type=float, default=5.0, help='turns: how many')
    p.add_argument('--cw', action='store_true', help='turns: clockwise')
    p.add_argument('--by', choices=('gyro', 'wheel'), default='gyro',
                   help='turns: what decides when the turns are done')
    p.add_argument('--yes', action='store_true', help='turns: go without waiting for Enter')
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
        if args.rate is None:
            args.rate = 0.3 if args.test == 'turns' else 0.6
        {'spin': spin, 'drive': drive, 'steady': steady, 'turns': turns}[args.test](node, args)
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
