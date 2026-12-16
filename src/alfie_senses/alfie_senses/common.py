"""
ROS helpers shared by body_node and objects_node: the camera frames a
NanoOWL detection ran on (matched by stamp), and turning image points into
3D points on the map with the depth image and TF.

The depth image (alfie_depth, 960x576 32FC1 in left_camera_optical_frame) is
the rectified full-resolution left eye, so a normalized point of the full eye
is approximately the same normalized point in depth (as the agent's Eyes).
"""
import collections
import threading

import numpy as np
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from tf2_ros import Buffer, TransformException, TransformListener

DEPTH_MATCH_S = 0.25


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def quat_matrix(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class FrameBuffer:
    """The last ~3 s of a compressed camera stream, to find the exact frame a
    detection (``Detections.header``) was run on."""

    def __init__(self, node, topic, keep=90):
        self.frames = collections.deque(maxlen=keep)
        node.create_subscription(CompressedImage, topic, lambda m: self.frames.append(m),
                                 QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))

    def find(self, header):
        want = stamp_ns(header)
        for m in reversed(list(self.frames)):
            if stamp_ns(m.header) == want:
                return m
        return None


class DepthLocator:
    def __init__(self, node, depth_topic='/alfie/depth/depth',
                 info_topic='/alfie/depth/left/camera_info_resize', keep=8):
        self.node = node
        self.buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.buffer, node)
        self._lock = threading.Lock()
        self._depth = collections.deque(maxlen=keep)   # (t, img, frame_id)
        self._k = None
        node.create_subscription(CameraInfo, info_topic, self._on_info, qos_profile_sensor_data)
        # Reliable: best-effort loses most 2.2 MB depth frames between processes.
        node.create_subscription(Image, depth_topic, self._on_depth,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))

    def _on_info(self, msg):
        self._k = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def _on_depth(self, msg):
        if msg.encoding != '32FC1':
            return
        img = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
        with self._lock:
            self._depth.append((stamp_s(msg.header), img, msg.header.frame_id))

    def frame_at(self, t, within=DEPTH_MATCH_S):
        """(img, frame_id, t) of the depth image nearest t, or None if none
        is ``within`` seconds of it."""
        with self._lock:
            frames = list(self._depth)
        if not frames or self._k is None:
            return None
        dt, img, frame = min(frames, key=lambda f: abs(f[0] - t))
        if abs(dt - t) > within:
            return None
        return img, frame, dt

    def point(self, depth, u, v, half=(0.02, 0.02), lo=0.3, hi=8.0):
        """Camera-frame 3D point at normalized (u, v): the median depth of a
        patch ``half`` (normalized half-sizes) around it. None if empty."""
        img = depth[0]
        h, w = img.shape
        fx, fy, cx, cy = self._k
        x, y = u * w, v * h
        u0, u1 = int(max(0, x - half[0] * w)), int(min(w, x + half[0] * w + 1))
        v0, v1 = int(max(0, y - half[1] * h)), int(min(h, y + half[1] * h + 1))
        patch = img[v0:v1, u0:u1]
        vals = patch[np.isfinite(patch) & (patch > lo) & (patch < hi)]
        if vals.size < 3:
            return None
        z = float(np.median(vals))
        return np.array([(x - cx) / fx * z, (y - cy) / fy * z, z])

    def transform(self, target, depth, points):
        """Points (N, 3) of the depth frame into ``target`` at its stamp, or None."""
        _, frame, t = depth
        sec = int(t)
        try:
            tf = self.buffer.lookup_transform(target, frame,
                                              Time(seconds=sec, nanoseconds=int((t - sec) * 1e9)),
                                              timeout=Duration(seconds=0.05))
        except TransformException:
            return None
        q, tr = tf.transform.rotation, tf.transform.translation
        r = quat_matrix((q.x, q.y, q.z, q.w))
        return np.asarray(points, float) @ r.T + np.array([tr.x, tr.y, tr.z])

    def world(self, depth, points, frames=('map', 'odom')):
        """(frame, points in it) for the first of ``frames`` TF knows."""
        for f in frames:
            out = self.transform(f, depth, points)
            if out is not None:
                return f, out
        return None, None
