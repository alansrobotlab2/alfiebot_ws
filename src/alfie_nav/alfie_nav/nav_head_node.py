#!/usr/bin/env python3
"""
nav_head: eyes where Alfie is going while Nav2 drives.

Alfie's only depth sensor is the stereo pair in his head. Looking level, the
lowest ray (45 deg down) meets the floor 1 m ahead, so anything low closer than
that is invisible; and the idle behavior turns the head toward faces and sounds.
While a NavigateToPose / NavigateThroughPoses goal is executing, this node takes
the head (command mux source "nav", above the agent and idle, below GR00T/VR)
and points it where the base is about to go. The guard lets the base translate
only where the camera has just looked (lookahead.py), so the two belong
together.

    standing or turning in place: along the planned path lookahead_m
        ahead, as far round as the neck goes (turn_yaw_rad). The head gets
        there before the base does, and holds the view still while the base
        turns under it. Level before he first drives; after that pitched
        down as when driving, until he has stood pause_down_s, so a pause to
        turn onto the path does not leave the guard waiting for the head to
        tip down again (it held him ~1 s at every restart, 2026-12-14).
    driving: along the direction the base is asked to move (forward, or
        backward for Nav2's backup recovery), at most drive_yaw_rad into the
        path's bend, so the strip ahead stays in the image. Pitched
        look_down_rad down (0.4 rad = 23 deg, the head's travel: the floor
        shows from ~0.5 m ahead), with a level glance of glance_s every
        glance_every_s for what stands farther off and for the features
        RTAB-Map localizes with (the floor has few).

"Asked to move" is Nav2's smoothed velocity (cmd_vel_smoothed), before the
guard: the base only starts once the head has looked.

When no goal is active it publishes nothing and the mux hands the head back.
It also stands aside while ``head_yield`` (std_msgs/Bool, true) keeps arriving,
YIELD_S after each: the agent's follow-me keeps the eyes on the person it
follows, since losing sight of them ends the follow.
always:=true holds the pose regardless (e.g. to test or to measure depth).

Head conventions (idle_behavior / alfie_agent head_motion): HeadCmd servos
[yaw, pitch, roll], radians, servo yaw = -bearing (bearing + = robot's left),
pitch + = down.
"""

import math
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from alfie_msgs.msg import HeadCmd, ServoCmd
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from alfie_nav.lookahead import TRANSLATING

YAW_SIGN = -1.0
ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
YIELD_S = 1.0       # a head_yield holds the head off this long
MOVING = TRANSLATING    # m/s asked of the base: from this on he is driving (the guard's)
DRIVE_HOLD_S = 1.0  # ... and stays "driving" this long after (MPPI pauses to turn)


def path_bearing(points, x, y, yaw, lookahead):
    """Bearing (rad, + = left of the robot's heading) of the first path point
    at least ``lookahead`` from (x, y), or of the last point; None if empty.
    ``points`` are (x, y) in the same frame as the robot pose."""
    if not points:
        return None
    target = points[-1]
    # Start from the point nearest the robot, so a path behind us is skipped.
    near = min(range(len(points)), key=lambda i: math.hypot(points[i][0] - x, points[i][1] - y))
    for px, py in points[near:]:
        if math.hypot(px - x, py - y) >= lookahead:
            target = (px, py)
            break
    dx, dy = target[0] - x, target[1] - y
    if math.hypot(dx, dy) < 1e-3:
        return 0.0
    return math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi)


def gaze_bearing(path, travel, last, drive_yaw, turn_yaw):
    """Bearing (rad, + = left of the base's heading) to look along.

    ``path``: bearing of the path ahead, None without a plan. ``travel``:
    direction the base is asked to translate in (0 forward, pi backward), None
    while it stands or turns in place. ``last``: the bearing looked along so
    far, which decides the side when the target is right behind (the neck
    stops at +-turn_yaw and does not go round)."""
    if travel is None:
        want = 0.0 if path is None else path
    else:
        bend = 0.0 if path is None else math.remainder(path - travel, 2 * math.pi)
        want = math.remainder(travel + max(-drive_yaw, min(drive_yaw, bend)), 2 * math.pi)
    if abs(want) > turn_yaw:
        side = last if abs(last) > math.pi / 2 else want
        want = math.copysign(turn_yaw, side)
    return want


def gaze_pitch(driving_s, look_down, glance_every, glance_s, paused_s=None, pause_down_s=0.0):
    """Head pitch (rad, + = down) after ``driving_s`` of driving (None: not
    driving). Down while he drives, with a level glance at the end of every
    ``glance_every`` seconds. Standing or turning: still down if he drove
    ``paused_s`` ago (None: not yet this goal) and that is under
    ``pause_down_s``, otherwise level."""
    if driving_s is None:
        return look_down if paused_s is not None and paused_s < pause_down_s else 0.0
    if glance_s > 0.0 and driving_s % glance_every >= glance_every - glance_s:
        return 0.0
    return look_down


class NavHead(Node):
    def __init__(self, buffer=None):
        super().__init__('nav_head')
        p = self.declare_parameter
        self.look_down = float(p('look_down_rad', 0.4).value)
        # 0.45 rad either side of the travel direction keeps the strip the
        # base sweeps inside the 108 deg image (guard: within 40 deg).
        self.drive_yaw = float(p('drive_yaw_rad', 0.45).value)
        self.turn_yaw = float(p('turn_yaw_rad', 3.0).value)
        self.glance_every = float(p('glance_every_s', 4.0).value)
        self.glance_s = float(p('glance_s', 0.8).value)
        self.pause_down = float(p('pause_down_s', 8.0).value)
        self.lookahead = float(p('lookahead_m', 1.0).value)
        self.speed = float(p('speed', 1.5).value)
        self.always = bool(p('always', False).value)
        self.base = p('base_frame', 'base_footprint').value
        rate = float(p('rate_hz', 20.0).value)

        # nav_helpers passes one TF buffer for all three nodes: in Python each
        # listener costs ~10 % of a core deserializing /alfie/tf.
        if buffer is None:
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
        else:
            self.buffer, self.listener = buffer, None
        self.goals = {}             # action name -> any goal active
        self.path = None            # (frame, [(x, y)])
        self.yaw_cmd = 0.0
        self.travel = None          # direction asked of the base, None when not translating
        self.asked_t = 0.0          # when a translation was last asked for
        self.driving_since = None
        self.was_active = False
        self.yield_until = 0.0
        self.was_yielding = False

        for action in ('navigate_to_pose', 'navigate_through_poses'):
            self.create_subscription(
                GoalStatusArray, f'{action}/_action/status',
                lambda m, a=action: self._on_status(a, m), 10)
        self.create_subscription(Path, 'plan', self._on_plan, 10)
        self.create_subscription(Bool, 'head_yield', self._on_yield, 10)
        self.create_subscription(Twist, 'cmd_vel_smoothed', self._on_cmd, 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(HeadCmd, '/alfie/cmd/head/nav', qos)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            f'nav_head: eyes where the base is going while navigating, '
            f'{math.degrees(self.look_down):.0f} deg down while it drives'
            f'{" (always)" if self.always else ""}')

    def _on_status(self, action, msg):
        self.goals[action] = any(s.status in ACTIVE for s in msg.status_list)

    def _on_yield(self, msg):
        if msg.data:
            self.yield_until = time.monotonic() + YIELD_S

    def _on_cmd(self, msg):
        if math.hypot(msg.linear.x, msg.linear.y) >= MOVING:
            self.travel = math.atan2(msg.linear.y, msg.linear.x)
            self.asked_t = time.monotonic()

    def _on_plan(self, msg):
        self.path = (msg.header.frame_id, [(ps.pose.position.x, ps.pose.position.y)
                                           for ps in msg.poses])

    def _bearing(self):
        """Bearing of the path ahead, None without a plan."""
        if self.path is None or not self.path[1]:
            return None
        frame, points = self.path
        try:
            tf = self.buffer.lookup_transform(frame, self.base, Time())
        except TransformException:
            return self.yaw_cmd * YAW_SIGN   # keep looking where we were
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return path_bearing(points, t.x, t.y, yaw, self.lookahead)

    def _tick(self):
        active = self.always or any(self.goals.values())
        if active != self.was_active:
            self.get_logger().info('taking the head: eyes on the path' if active
                                   else 'goal done: head back to idle')
            self.was_active = active
            if not active:
                self.path = None
                self.driving_since = None
                self.asked_t = 0.0      # the next goal starts level
        if not active:
            return
        yielding = time.monotonic() < self.yield_until
        if yielding != self.was_yielding:
            self.get_logger().info('head left to the agent (following someone)' if yielding
                                   else 'eyes back on the path')
            self.was_yielding = yielding
        if yielding:
            return
        now = time.monotonic()
        if now - self.asked_t > DRIVE_HOLD_S:
            self.travel = self.driving_since = None
        elif self.driving_since is None:
            self.driving_since = now
        bearing = gaze_bearing(self._bearing(), self.travel, self.yaw_cmd * YAW_SIGN,
                               self.drive_yaw, self.turn_yaw)
        pitch = gaze_pitch(None if self.driving_since is None else now - self.driving_since,
                           self.look_down, self.glance_every, self.glance_s,
                           None if self.asked_t == 0.0 else now - self.asked_t, self.pause_down)
        self.yaw_cmd = YAW_SIGN * bearing
        cmd = HeadCmd()
        for i, target in enumerate((self.yaw_cmd, pitch, 0.0)):
            s = ServoCmd()
            s.enabled = True
            s.target_location = float(target)
            s.target_speed = self.speed
            s.target_acceleration = 4.0
            s.target_torque = 0.0
            cmd.servos[i] = s
        cmd.eye_pwm = [0, 0]   # eyes travel on the eyes channel
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = NavHead()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
