#!/usr/bin/env python3
r"""
Depth clean-up between DisparityToDepth and everything that reads the depth.

    depth_raw --edge filter, self filter--> depth    (guard, senses, RTAB-Map, navigation)
                                     \--motion gate--> depth_mapped   (nvblox only)

Edge filter. A learned stereo net (ESS, FoundationStereo) smooths depth across an
object's silhouette, so the pixels at a depth jump land in the air between the
object and what is behind it ("flying pixels"). A valid pixel whose depth differs
from a 4-neighbour by more than ``edge_rel`` of its own depth is dropped, and the
drop is grown by ``edge_dilate_px``. Surfaces seen at a slant change far less than
that per pixel: the floor from 1.1 m high changes < 1% per pixel out to 3 m at
960x576, a wall seen at 80 degrees ~2%. ``edge_rel`` is per pixel, so the same
setting removes about twice the slope on the half-resolution (wide) stream.

Self filter. Depth points inside Alfie's own body column (a box around
base_footprint, ``body_box``) are Alfie himself: his shoulders or arms when the
head turns and looks down, or noise right under the cameras. Nothing else can
be where he stands, so they are dropped. Mapped, one such cell put Alfie's own
spot inside an obstacle in nvblox; Nav2 then refused every goal from there and
every recovery said "Collision Ahead" (2026-12-11, come here / follow me). If
TF has no answer for a frame it is not filtered.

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
from sensor_msgs.msg import CameraInfo, Image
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


def body_mask(z, k, rot, trans, box):
    """True where a valid depth pixel's point lies inside ``box`` =
    (x_lo, x_hi, y_lo, y_hi, z_lo, z_hi), all in the body frame. ``k`` =
    (fx, fy, cx, cy) of the depth image; ``rot``/``trans`` take camera
    (optical) coordinates into the body frame."""
    h, w = z.shape
    fx, fy, cx, cy = k
    rx = (np.arange(w, dtype=np.float32) - cx) / fx
    ry = (np.arange(h, dtype=np.float32) - cy) / fy
    valid = np.isfinite(z) & (z > 0)
    zz = np.where(valid, z, 0.0).astype(np.float32)
    inside = valid
    for axis, lo, hi in ((0, box[0], box[1]), (1, box[2], box[3]), (2, box[4], box[5])):
        r = rot[axis]
        # body coordinate = z * (r0 * rx + r1 * ry + r2) + t
        coef = r[0] * rx[None, :] + r[1] * ry[:, None] + r[2]
        c = zz * coef + trans[axis]
        inside = inside & (c > lo) & (c < hi)
    return inside


def quat_matrix(q):
    """Rotation matrix of a unit quaternion (x, y, z, w)."""
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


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
        self.declare_parameter('self_filter', True)
        self.declare_parameter('body_frame', 'base_footprint')
        # Chassis and wheels +-0.124 x +-0.116 m, tucked shoulders +-0.138 m
        # (nav2.yaml footprint), with ~5 cm to spare; floor to above the
        # shoulders. Arms reaching forward stick out of it.
        self.declare_parameter('body_box', [-0.18, 0.18, -0.20, 0.20, 0.03, 1.3])
        self.declare_parameter('motion_gate', True)
        self.declare_parameter('max_map_rate', 1.0)       # rad/s
        self.declare_parameter('gate_window_s', 0.1)
        self.declare_parameter('fixed_frame', 'odom')
        self.declare_parameter('stats_period_s', 30.0)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self._edge = gp('edge_filter')
        self._edge_rel = gp('edge_rel')
        self._dilate = int(gp('edge_dilate_px'))
        self._self = gp('self_filter')
        self._body = gp('body_frame')
        self._box = [float(v) for v in gp('body_box')]
        self._k = None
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
        # The intrinsics of the depth image (the network's size)
        self.create_subscription(CameraInfo, 'left/camera_info_resize', self._on_info, out_qos)

        self._n = self._gated = self._no_tf = self._self_frames = self._self_px = 0
        self._removed = 0.0
        self.create_timer(gp('stats_period_s'), self._stats)
        self.get_logger().info(
            f'depth_filter: edges {"on" if self._edge else "off"} (rel {self._edge_rel}, '
            f'dilate {self._dilate}), self filter {"on" if self._self else "off"} '
            f'({self._body} box {self._box}), map gate {"on" if self._gate else "off"} '
            f'(> {self._max_rate} rad/s)')

    def _on_info(self, msg):
        self._k = (msg.p[0], msg.p[5], msg.p[2], msg.p[6])

    def _self_mask(self, z, msg):
        """Pixels that are Alfie himself, or None (no intrinsics or TF yet)."""
        if self._k is None:
            return None
        try:
            tf = self._tf.lookup_transform(self._body, msg.header.frame_id,
                                           Time.from_msg(msg.header.stamp))
        except TransformException:
            return None
        q, t = tf.transform.rotation, tf.transform.translation
        return body_mask(z, self._k, quat_matrix((q.x, q.y, q.z, q.w)),
                         (t.x, t.y, t.z), self._box)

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
        if (self._edge or self._self) and msg.encoding == '32FC1':
            z = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
            bad = (edge_mask(z, self._edge_rel, self._dilate) if self._edge
                   else np.zeros(z.shape, bool))
            if self._self:
                me = self._self_mask(z, msg)
                if me is not None and me.any():
                    self._self_frames += 1
                    self._self_px += int(me.sum())
                    bad |= me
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
            f'of pixels; {self._self_frames} saw Alfie himself ({self._self_px} px removed); '
            f'{self._gated} held back from the map (turning), {self._no_tf} without TF')
        self._n = self._gated = self._no_tf = self._self_frames = self._self_px = 0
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
