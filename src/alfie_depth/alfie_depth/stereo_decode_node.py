#!/usr/bin/env python3
"""
Stereo front end for the depth pipeline.

Pairs the camera node's compressed ``left_wide`` / ``right_wide`` JPEGs, throttles
them to ``rate_hz``, decodes both to ``bgr8`` and publishes them together with the
calibrated ``CameraInfo`` on ``left|right/image_raw`` + ``left|right/camera_info``,
all carrying ONE stamp. Isaac ROS rectify / ESS sync on exact stamps, and the camera
node stamps each eye on its own GStreamer branch (~1 ms apart, same sensor frame),
so the right eye is restamped with the left eye's stamp.

Throttling here (not downstream) keeps the decode, rectify, ESS and nvblox load at
``rate_hz`` while the camera keeps running at 30 fps for GR00T.

Calibration comes from the standard camera_calibration YAMLs (see
alfie_bringup/config/stereo_calibration). With ``allow_uncalibrated`` the node
instead fabricates a pinhole model (``uncalibrated_hfov_deg``, ``uncalibrated_baseline_m``,
no distortion) so the pipeline can be smoke-tested before calibration — that
depth is NOT metric. The baseline defaults to the URDF's (CAD) value.
"""

import math
import os

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Bool, String

from alfie_bringup.stereo_camera_info_pub import load_camera_info
from alfie_bringup.gpu_mode import ATTENDING, IDLE, REPLYING, ModeFollower
from alfie_bringup.groot_busy import GrootBusy
from alfie_bringup.spin import spin
from alfie_depth.urdf_geometry import stereo_baseline_m

PAIR_TOLERANCE_S = 0.010  # eyes are ~1 ms apart; frame period is 33 ms
FALLBACK_BASELINE_M = 0.06  # only if the URDF can't be read


def fabricated_info(width, height, hfov_deg, baseline_m, frame_id, right):
    fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    cx, cy = width / 2.0, height / 2.0
    info = CameraInfo()
    info.header.frame_id = frame_id
    info.width, info.height = width, height
    info.distortion_model = 'plumb_bob'
    info.d = [0.0] * 5
    info.k = [fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [fx, 0.0, cx, -fx * baseline_m if right else 0.0,
              0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return info


def period_ns(rate_hz):
    """Least time between pairs for ``rate_hz``, with half a camera frame of slack."""
    return int(1e9 / rate_hz) - int(0.015 * 1e9)


class StereoDecodeNode(Node):
    def __init__(self):
        super().__init__('stereo_decode')

        self.declare_parameter('left_topic', '/alfie/stereo_camera/left_wide/image_raw/compressed')
        self.declare_parameter('right_topic', '/alfie/stereo_camera/right_wide/image_raw/compressed')
        self.declare_parameter('left_yaml', '')
        self.declare_parameter('right_yaml', '')
        self.declare_parameter('left_frame_id', 'left_camera_optical_frame')
        self.declare_parameter('right_frame_id', 'right_camera_optical_frame')
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('allow_uncalibrated', False)
        self.declare_parameter('uncalibrated_hfov_deg', 100.0)
        # 0 = the URDF's baseline (distance between the two optical frames)
        self.declare_parameter('uncalibrated_baseline_m', 0.0)
        # The camera node stamps a frame when it reaches its appsink, after the
        # exposure, USB transfer and MJPEG pipeline; joint states and odometry are
        # stamped on arrival too, but sooner after the motion they describe. nvblox
        # and RTAB-Map look up the camera pose at the depth stamp, so a frame
        # stamped late is placed with a pose from after it was taken, smearing the
        # map while the head pans or the base turns. Every output is stamped
        # stamp_offset_s earlier than the camera's stamp (measured: see
        # scripts/camera_lag.py).
        self.declare_parameter('stamp_offset_s', 0.0)
        # Rate while a GR00T run is in progress (GPU shared with the policy, see
        # groot_busy.py); 0 = rate_hz throughout. Keep it above 1/45 Hz: the
        # depth supervisor restarts a pipeline that is silent for 45 s.
        self.declare_parameter('groot_rate_hz', 0.0)
        # Publish nothing at all while a GR00T run is in progress, so the
        # policy has the GPU (depth and nvblox only work on what this sends).
        # Overrides groot_rate_hz. The supervisor knows GR00T runs too and
        # does not take the silence for a stall (supervise.py).
        self.declare_parameter('pause_during_groot', True)
        self.declare_parameter('groot_client', '/alfie/groot_client')
        # The stereo network is the GPU's biggest constant load, so outside
        # driving it runs only as often as someone needs depth (gpu_mode.py).
        # 0 = rate_hz; never faster than rate_hz. Without gpu_mode: rate_hz.
        # follow_gpu_mode can be switched while running, to compare.
        self.declare_parameter('follow_gpu_mode', True)
        self.declare_parameter('idle_rate_hz', 2.0)
        # alfie_senses places people with it (body_node.DEPTH_STILL_S).
        self.declare_parameter('attending_rate_hz', 4.0)
        # Not 0: after 15 s without RTAB-Map updates the agent takes RTAB-Map
        # for restarted and forgets that it is localized, and after 45 s the
        # supervisor takes the pipeline for stalled.
        self.declare_parameter('replying_rate_hz', 0.5)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self._offset_ns = int(round(gp('stamp_offset_s') * 1e9))
        self._left_frame = gp('left_frame_id')
        self._right_frame = gp('right_frame_id')
        # Half a camera frame of slack so 10 Hz on a 30 fps stream is every 3rd
        # frame (99.9 ms), not every 4th.
        self._period_ns = period_ns(gp('rate_hz'))
        groot_rate = gp('groot_rate_hz')
        self._groot_period_ns = period_ns(groot_rate) if groot_rate > 0 else self._period_ns
        self._mode_period_ns = {
            mode: period_ns(gp(name)) for mode, name in (
                (IDLE, 'idle_rate_hz'), (ATTENDING, 'attending_rate_hz'),
                (REPLYING, 'replying_rate_hz')) if gp(name) > 0}
        self._gpu = ModeFollower(self)
        self._groot = GrootBusy()
        self._was_busy = False
        self._groot_pause = gp('pause_during_groot')
        self._allow_uncalibrated = gp('allow_uncalibrated')
        self._hfov = gp('uncalibrated_hfov_deg')
        self._baseline = gp('uncalibrated_baseline_m')
        if self._baseline <= 0:
            self._baseline = stereo_baseline_m() or FALLBACK_BASELINE_M

        self._left_info = self._load(gp('left_yaml'), self._left_frame, 'left')
        self._right_info = self._load(gp('right_yaml'), self._right_frame, 'right')
        if self._left_info is None or self._right_info is None:
            if not self._allow_uncalibrated:
                raise RuntimeError(
                    'stereo calibration missing; run the F1 calibration or set '
                    'allow_uncalibrated:=true for a NON-metric smoke test')
            self.get_logger().warn(
                f'UNCALIBRATED: fabricating pinhole CameraInfo (hfov {self._hfov} deg, '
                f'baseline {self._baseline * 1000:.1f} mm) on the first frame. Depth is not metric.')
            self._left_info = self._right_info = None  # filled in by _check_size

        # Reliable: the Isaac ROS rectify nodes subscribe RELIABLE and would
        # silently drop a best-effort publisher.
        self._pubs = {
            side: (self.create_publisher(Image, f'{side}/image_raw', 2),
                   self.create_publisher(CameraInfo, f'{side}/camera_info', 2))
            for side in ('left', 'right')
        }
        self._last_left = None
        self._last_right = None
        self._last_pub_ns = 0
        self._size_checked = False

        self.create_subscription(CompressedImage, gp('left_topic'),
                                 self._on_left, qos_profile_sensor_data)
        self.create_subscription(CompressedImage, gp('right_topic'),
                                 self._on_right, qos_profile_sensor_data)
        if groot_rate > 0 or self._groot_pause:
            ctl = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
            client = gp('groot_client')
            self.create_subscription(
                Bool, f'{client}/activate',
                lambda m: self._groot.on_activate(m.data, self._now_s()), ctl)
            self.create_subscription(
                String, f'{client}/status',
                lambda m: self._groot.on_status(m.data, self._now_s()), ctl)
        self.get_logger().info(
            f'stereo_decode up at {gp("rate_hz")} Hz'
            + (', paused during GR00T runs' if self._groot_pause
               else f', {groot_rate} Hz during GR00T runs' if groot_rate > 0 else ''))

    def _load(self, path, frame_id, side):
        if not path or not os.path.isfile(path):
            self.get_logger().warn(f'{side} calibration YAML missing ("{path}")')
            return None
        info = load_camera_info(path, frame_id)
        self.get_logger().info(f'loaded {side} calibration: {path} ({info.width}x{info.height})')
        return info

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _wait_ns(self):
        """The least time between pairs for what Alfie is doing now."""
        mode = self._gpu.state() if self.get_parameter('follow_gpu_mode').value else None
        if mode is None:
            return self._period_ns
        return max(self._period_ns, self._mode_period_ns.get(mode.mode, 0))

    def _on_left(self, msg):
        self._last_left = msg
        self._try_pair()

    def _on_right(self, msg):
        self._last_right = msg
        self._try_pair()

    def _try_pair(self):
        left, right = self._last_left, self._last_right
        if left is None or right is None:
            return
        t_left = Time.from_msg(left.header.stamp).nanoseconds
        t_right = Time.from_msg(right.header.stamp).nanoseconds
        if abs(t_left - t_right) > PAIR_TOLERANCE_S * 1e9:
            return
        self._last_left = self._last_right = None
        busy = self._groot.busy(self._now_s())
        if busy != self._was_busy:
            self._was_busy = busy
            self.get_logger().info(
                ('GR00T run started: depth paused' if self._groot_pause
                 else 'GR00T run started: depth slowed down') if busy
                else 'GR00T run over: depth back to full rate')
        if busy and self._groot_pause:
            return
        if t_left - self._last_pub_ns < (self._groot_period_ns if busy else self._wait_ns()):
            return
        self._last_pub_ns = t_left

        left_img = cv2.imdecode(np.frombuffer(left.data, np.uint8), cv2.IMREAD_COLOR)
        right_img = cv2.imdecode(np.frombuffer(right.data, np.uint8), cv2.IMREAD_COLOR)
        if left_img is None or right_img is None:
            self.get_logger().warn('JPEG decode failed', throttle_duration_sec=5.0)
            return
        if not self._size_checked:
            self._check_size(left_img.shape[1], left_img.shape[0])

        stamp = Time(nanoseconds=t_left - self._offset_ns).to_msg()
        for side, img, info in (('left', left_img, self._left_info),
                                ('right', right_img, self._right_info)):
            image_pub, info_pub = self._pubs[side]
            image_pub.publish(self._to_image(img, stamp, info.header.frame_id))
            info.header.stamp = stamp
            info_pub.publish(info)

    def _check_size(self, width, height):
        self._size_checked = True
        if self._left_info is None:
            self._left_info = fabricated_info(width, height, self._hfov, self._baseline,
                                              self._left_frame, right=False)
            self._right_info = fabricated_info(width, height, self._hfov, self._baseline,
                                               self._right_frame, right=True)
        elif (self._left_info.width, self._left_info.height) != (width, height):
            self.get_logger().error(
                f'calibration is {self._left_info.width}x{self._left_info.height} but the '
                f'stream is {width}x{height}; recalibrate at the stream resolution')

    @staticmethod
    def _to_image(img, stamp, frame_id):
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.height, msg.width = img.shape[:2]
        msg.encoding = 'bgr8'
        msg.step = img.shape[1] * 3
        msg.data = img.tobytes()
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = StereoDecodeNode()
    try:
        spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
