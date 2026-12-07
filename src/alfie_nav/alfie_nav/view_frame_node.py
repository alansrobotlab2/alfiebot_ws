#!/usr/bin/env python3
"""
view_footprint: the camera's view, flattened onto the floor.

RTAB-Map adds a node to the map when its base frame has moved RGBD/LinearUpdate
or turned RGBD/AngularUpdate. Tracked on base_footprint, a head-only sweep never
counts: the images are placed correctly (the TF chain includes the neck), but no
new views are kept. This node publishes a frame RTAB-Map can track instead:

    base_footprint -> view_footprint
      position: the left optical frame's x, y, at floor height (z = 0)
      yaw:      the optical axis's heading in the floor plane
      roll = pitch = 0  (planar, so Reg/Force3DoF and the 2D grid still hold)

So turning the head (or the base) turns view_footprint, and RTAB-Map keeps a
view every 6 deg of either. Nav2 still drives base_footprint; map -> odom is the
same transform whichever frame RTAB-Map tracks.

Looking nearly straight up or down leaves no usable heading; the last one is
held until the camera levels out again.
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

MIN_LEVEL = 0.3   # |optical axis projected on the floor|: below ~17 deg off vertical


def view_yaw(q, last_yaw):
    """Heading (rad) of the camera's optical axis (+z) in the parent's x-y plane."""
    x, y, z, w = q
    # Third column of the rotation matrix = the rotated +z axis.
    ax = 2.0 * (x * z + w * y)
    ay = 2.0 * (y * z - w * x)
    if math.hypot(ax, ay) < MIN_LEVEL:
        return last_yaw
    return math.atan2(ay, ax)


class ViewFrame(Node):
    def __init__(self, buffer=None):
        super().__init__('view_frame')
        self.base = self.declare_parameter('base_frame', 'base_footprint').value
        self.camera = self.declare_parameter('camera_frame', 'left_camera_optical_frame').value
        self.child = self.declare_parameter('view_frame', 'view_footprint').value
        rate = float(self.declare_parameter('rate_hz', 30.0).value)

        # nav_helpers passes one TF buffer for all three nodes: in Python each
        # listener costs ~10 % of a core deserializing /alfie/tf.
        if buffer is None:
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
        else:
            self.buffer, self.listener = buffer, None
        self.broadcaster = TransformBroadcaster(self)
        self.yaw = 0.0
        self.last_stamp = None
        self.warned = False
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(f'{self.base} -> {self.child} (heading of {self.camera})')

    def _tick(self):
        try:
            tf = self.buffer.lookup_transform(self.base, self.camera, Time())
        except TransformException as e:
            if not self.warned:
                self.get_logger().warn(f'waiting for {self.base} -> {self.camera}: {e}')
                self.warned = True
            return
        stamp = tf.header.stamp
        if self.last_stamp == (stamp.sec, stamp.nanosec):
            return   # nothing new; don't republish the same instant
        self.last_stamp = (stamp.sec, stamp.nanosec)

        r = tf.transform.rotation
        self.yaw = view_yaw((r.x, r.y, r.z, r.w), self.yaw)
        out = TransformStamped()
        out.header.stamp = stamp
        out.header.frame_id = self.base
        out.child_frame_id = self.child
        out.transform.translation.x = tf.transform.translation.x
        out.transform.translation.y = tf.transform.translation.y
        out.transform.rotation.z = math.sin(self.yaw / 2.0)
        out.transform.rotation.w = math.cos(self.yaw / 2.0)
        self.broadcaster.sendTransform(out)


def main(args=None):
    rclpy.init(args=args)
    node = ViewFrame()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
