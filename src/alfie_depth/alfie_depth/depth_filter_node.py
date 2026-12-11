#!/usr/bin/env python3
"""
Depth clean-up between DisparityToDepth and everything that reads the depth.

    depth_raw --edge filter--> depth          (guard, senses, RTAB-Map, navigation)
                          \--motion gate--> depth_mapped   (nvblox only)

Edge filter. A learned stereo net (ESS, FoundationStereo) smooths depth across an
object's silhouette, so the pixels at a depth jump land in the air between the
object and what is behind it ("flying pixels"). A valid pixel whose depth differs
from a 4-neighbour by more than ``edge_rel`` of its own depth is dropped, and the
drop is grown by ``edge_dilate_px``. Surfaces seen at a slant change far less than
that per pixel: the floor from 1.1 m high changes < 1% per pixel out to 3 m at
960x576, a wall seen at 80 degrees ~2%. ``edge_rel`` is per pixel, so the same
setting removes about twice the slope on the half-resolution (wide) stream.

Motion gate. While the head pans or the base turns, the frame is motion-blurred
(stereo matching gets worse) and any error in the stamp puts it in the map at the
wrong angle. The camera's rotation rate in ``odom`` over the last ``gate_window_s``
is read from TF (head and base together); above ``max_map_rate`` the frame is
not passed to nvblox. The live consumers still get every frame on ``depth``. If
TF has no answer the frame is passed (nvblox then decides).

Invalid pixels are 0 (as RTAB-Map and nvblox expect; the Python consumers drop
both 0 and NaN).
"""

import math

import numpy as np
import cv2
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformException, TransformListener


def edge_mask(z, edge_rel, dilate_px):
    """True where a valid pixel sits on a depth jump (see module docstring)."""
    valid = np.isfinite(z) & (z > 0)
    zz = np.where(valid, z, 0.0).astype(np.float32)
    bad = np.zeros(z.shape, bool)
    # horizontal and vertical neighbour pairs, both valid
    for a, b, va, vb in ((zz[:, 1:], zz[:, :-1], valid[:, 1:], valid[:, :-1]),
                         (zz[1:, :], zz[:-1, :], valid[1:, :], valid[:-1, :])):
        both = va & vb
        jump = np.abs(a - b)
        # compare with the nearer of the two depths: both pixels are marked
        lim = edge_rel * np.minimum(a, b)
        hit = both & (jump > lim)
        if a.shape[1] != z.shape[1]:          # horizontal pairs
            bad[:, 1:] |= hit
            bad[:, :-1] |= hit
        else:                                 # vertical pairs
            bad[1:, :] |= hit
            bad[:-1, :] |= hit
    if dilate_px > 0 and bad.any():
        k = np.ones((2 * dilate_px + 1, 2 * dilate_px + 1), np.uint8)
        bad = cv2.dilate(bad.astype(np.uint8), k).astype(bool)
    return bad & valid


def rotation_angle(q1, q2):
    """Angle (rad) of the rotation between two unit quaternions (x, y, z, w)."""
    d = abs(sum(a * b for a, b in zip(q1, q2)))
    return 2.0 * math.acos(min(1.0, d))


class DepthFilterNode(Node):
    def __init__(self):
        super().__init__('depth_filter')
        self.declare_parameter('edge_filter', True)
        self.declare_parameter('edge_rel', 0.05)
        self.declare_parameter('edge_dilate_px', 1)
        self.declare_parameter('motion_gate', True)
        self.declare_parameter('max_map_rate', 1.0)       # rad/s
        self.declare_parameter('gate_window_s', 0.1)
        self.declare_parameter('fixed_frame', 'odom')
        self.declare_parameter('stats_period_s', 30.0)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self._edge = gp('edge_filter')
        self._edge_rel = gp('edge_rel')
        self._dilate = int(gp('edge_dilate_px'))
        self._gate = gp('motion_gate')
        self._max_rate = gp('max_map_rate')
        self._window = Duration(seconds=gp('gate_window_s'))
        self._fixed = gp('fixed_frame')

        self._tf = Buffer(cache_time=Duration(seconds=5.0))
        self._tf_listener = TransformListener(self._tf, self)

        # Reliable, like DisparityToDepth: RTAB-Map subscribes reliable, and the
        # best-effort subscribers (nvblox, guard, senses) take a reliable publisher.
        out_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST)
        self._pub = self.create_publisher(Image, 'depth', out_qos)
        self._pub_map = self.create_publisher(Image, 'depth_mapped', out_qos)
        # Reliable in: a 960x576 float depth is 2.2 MB, and best-effort lost
        # 60% of them between processes (measured 2026-12-11: 2.9 of 7.2 Hz).
        self.create_subscription(Image, 'depth_raw', self._on_depth, out_qos)

        self._n = self._gated = self._no_tf = 0
        self._removed = 0.0
        self.create_timer(gp('stats_period_s'), self._stats)
        self.get_logger().info(
            f'depth_filter: edges {"on" if self._edge else "off"} (rel {self._edge_rel}, '
            f'dilate {self._dilate}), map gate {"on" if self._gate else "off"} '
            f'(> {self._max_rate} rad/s)')

    def _rate(self, frame, stamp):
        """Camera rotation rate (rad/s) in the fixed frame, or None without TF."""
        t = Time.from_msg(stamp)
        try:
            a = self._tf.lookup_transform(self._fixed, frame, t)
            b = self._tf.lookup_transform(self._fixed, frame, t - self._window)
        except TransformException:
            return None
        qa, qb = a.transform.rotation, b.transform.rotation
        ang = rotation_angle((qa.x, qa.y, qa.z, qa.w), (qb.x, qb.y, qb.z, qb.w))
        return ang / (self._window.nanoseconds * 1e-9)

    def _on_depth(self, msg):
        self._n += 1
        out = msg
        if self._edge and msg.encoding == '32FC1':
            z = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
            bad = edge_mask(z, self._edge_rel, self._dilate)
            if bad.any():
                z = z.copy()
                z[bad] = 0.0
                out = Image(header=msg.header, height=msg.height, width=msg.width,
                            encoding=msg.encoding, is_bigendian=msg.is_bigendian,
                            step=msg.step, data=z.tobytes())
                self._removed += bad.mean()
        self._pub.publish(out)

        if self._gate:
            rate = self._rate(msg.header.frame_id, msg.header.stamp)
            if rate is None:
                self._no_tf += 1
            elif rate > self._max_rate:
                self._gated += 1
                return
        self._pub_map.publish(out)

    def _stats(self):
        if not self._n:
            return
        self.get_logger().info(
            f'{self._n} frames: edge filter removed {100 * self._removed / self._n:.1f}% '
            f'of pixels; {self._gated} held back from the map (turning), '
            f'{self._no_tf} without TF')
        self._n = self._gated = self._no_tf = 0
        self._removed = 0.0


def main(args=None):
    rclpy.init(args=args)
    node = DepthFilterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
