#!/usr/bin/env python3
"""
nav_head: eyes on the path while Nav2 drives.

Alfie's only depth sensor is the stereo pair in his head. Looking level, the
lowest ray (44 deg down) meets the floor 1 m ahead, so anything low closer than
that is invisible; and the idle behavior turns the head toward faces and sounds.
While a NavigateToPose / NavigateThroughPoses goal is executing, this node takes
the head (command mux source "nav", above the agent and idle, below GR00T/VR):

    pitch: look_down_rad down (0.4 rad = 23 deg, the head's travel), so the floor
           shows from ~0.4 m ahead and fills the image where depth is accurate
    yaw:   toward the planned path lookahead_m ahead, within +-max_yaw_rad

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
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

YAW_SIGN = -1.0
ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
YIELD_S = 1.0       # a head_yield holds the head off this long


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


class NavHead(Node):
    def __init__(self, buffer=None):
        super().__init__('nav_head')
        p = self.declare_parameter
        self.look_down = float(p('look_down_rad', 0.4).value)
        self.max_yaw = float(p('max_yaw_rad', 0.8).value)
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
        self.was_active = False
        self.yield_until = 0.0
        self.was_yielding = False

        for action in ('navigate_to_pose', 'navigate_through_poses'):
            self.create_subscription(
                GoalStatusArray, f'{action}/_action/status',
                lambda m, a=action: self._on_status(a, m), 10)
        self.create_subscription(Path, 'plan', self._on_plan, 10)
        self.create_subscription(Bool, 'head_yield', self._on_yield, 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(HeadCmd, '/alfie/cmd/head/nav', qos)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            f'nav_head: look {math.degrees(self.look_down):.0f} deg down along the path '
            f'while navigating{" (always)" if self.always else ""}')

    def _on_status(self, action, msg):
        self.goals[action] = any(s.status in ACTIVE for s in msg.status_list)

    def _on_yield(self, msg):
        if msg.data:
            self.yield_until = time.monotonic() + YIELD_S

    def _on_plan(self, msg):
        self.path = (msg.header.frame_id, [(ps.pose.position.x, ps.pose.position.y)
                                           for ps in msg.poses])

    def _bearing(self):
        if self.path is None or not self.path[1]:
            return 0.0
        frame, points = self.path
        try:
            tf = self.buffer.lookup_transform(frame, self.base, Time())
        except TransformException:
            return self.yaw_cmd * YAW_SIGN   # keep looking where we were
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        b = path_bearing(points, t.x, t.y, yaw, self.lookahead)
        return 0.0 if b is None else b

    def _tick(self):
        active = self.always or any(self.goals.values())
        if active != self.was_active:
            self.get_logger().info('taking the head: eyes on the path' if active
                                   else 'goal done: head back to idle')
            self.was_active = active
            if not active:
                self.path = None
        if not active:
            return
        yielding = time.monotonic() < self.yield_until
        if yielding != self.was_yielding:
            self.get_logger().info('head left to the agent (following someone)' if yielding
                                   else 'eyes back on the path')
            self.was_yielding = yielding
        if yielding:
            return
        bearing = max(-self.max_yaw, min(self.max_yaw, self._bearing()))
        self.yaw_cmd = YAW_SIGN * bearing
        cmd = HeadCmd()
        for i, target in enumerate((self.yaw_cmd, self.look_down, 0.0)):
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
