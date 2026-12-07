#!/usr/bin/env python3
"""
guard: keeps Nav2 out of no-go zones and away from drop-offs.

  * Keepout — publishes the no-go zones of the map (keepout.py,
    ``~/alfie_maps/<map>.keepout.json``) as a mask for Nav2's KeepoutFilter
    (``keepout_mask`` + ``costmap_filter_info``, latched), re-drawn whenever
    the file changes. Draw a zone in Foxglove with "Publish point" (corners in
    order, on ``/clicked_point``), then ``ros2 service call
    /alfie/nav/keepout/save std_srvs/srv/Trigger`` (``keepout/undo`` drops the
    corners so far).
  * Drop-offs — looks for floor that falls away in the depth image (drops.py)
    and publishes those cells on ``drops`` (PointCloud2, an obstacle source of
    both costmaps).
  * Velocity gate — sits between Nav2's velocity smoother
    (``cmd_vel_smoothed``) and the command mux (``/alfie/cmd/base/nav``):
    translation toward a drop seen in the last ``drop_memory_s`` within 0.8 m
    is zeroed, turning in place still passes. If this node dies, Nav2 cannot
    drive: it fails safe.
    The gate also corrects the scale of Nav2's commands (``cmd_scale_angular``,
    ``cmd_scale_linear``): the base moves further than it is told.
"""
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, Twist
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from alfie_nav import drops as dr
from alfie_nav import keepout as ko


def _tf_matrix(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    return dr.quat_matrix((q.x, q.y, q.z, q.w)), np.array([t.x, t.y, t.z])


class Guard(Node):
    def __init__(self, buffer=None):
        super().__init__('guard')
        p = self.declare_parameter
        self.map_name = p('map', 'home').value
        self.base = p('base_frame', 'base_footprint').value
        self.odom = p('odom_frame', 'odom').value
        self.drops_on = bool(p('drops_enabled', True).value)
        self.stride = int(p('depth_stride', 4).value)
        self.memory_s = float(p('drop_memory_s', 10.0).value)
        rate = float(p('drop_rate_hz', 5.0).value)
        # The base moves 1.98x what it is told (odom_check, 2026-12-06: turns
        # 1.98 by the gyro, which the tape mark confirmed; 1.97 forward and 1.98
        # back by tape). GR00T and teleoperation were recorded at that scale, so
        # the firmware stays as it is and only Nav2's commands are corrected,
        # here. Strafing was not measured; it gets the linear factor.
        self.scale_lin = float(p('cmd_scale_linear', 0.505).value)
        self.scale_ang = float(p('cmd_scale_angular', 0.505).value)

        # nav_helpers passes one TF buffer for all three nodes: in Python each
        # listener costs ~10 % of a core deserializing /alfie/tf.
        if buffer is None:
            self.buffer = Buffer(cache_time=Duration(seconds=10.0))
            self.listener = TransformListener(self.buffer, self)
        else:
            self.buffer, self.listener = buffer, None
        self._lock = threading.Lock()

        # --- keepout ---
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.zones = ko.ZoneStore(ko.map_path(self.map_name))
        self.mask_pub = self.create_publisher(OccupancyGrid, 'keepout_mask', latched)
        self.info_pub = self.create_publisher(CostmapFilterInfo, 'costmap_filter_info', latched)
        info = CostmapFilterInfo()
        info.header.frame_id = 'map'
        info.type = 0                   # keepout
        info.filter_mask_topic = '/alfie/nav/keepout_mask'
        info.base, info.multiplier = 0.0, 1.0
        self.info_pub.publish(info)
        self._publish_mask()
        self.create_timer(1.0, self._check_zones)
        self.draft = []
        self.create_subscription(PointStamped, '/clicked_point', self._on_click, 10)
        self.create_service(Trigger, 'keepout/save', self._save_draft)
        self.create_service(Trigger, 'keepout/undo', self._undo_draft)

        # --- drops ---
        self.k = None
        self.depth = None                # latest depth msg
        self.tracker = dr.DropTracker(memory_s=self.memory_s)
        self.blocked = False
        self.drop_pub = self.create_publisher(PointCloud2, 'drops', 10)
        if self.drops_on:
            self.create_subscription(CameraInfo, '/alfie/depth/left/camera_info_resize',
                                     self._on_info, qos_profile_sensor_data)
            self.create_subscription(Image, '/alfie/depth/depth', self._on_depth,
                                     qos_profile_sensor_data)
            self.create_timer(1.0 / rate, self._process)

        # --- velocity gate ---
        cmd_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.cmd_pub = self.create_publisher(Twist, '/alfie/cmd/base/nav', cmd_qos)
        self.create_subscription(Twist, 'cmd_vel_smoothed', self._on_cmd, 10)
        self.get_logger().info(
            f'guard: {len(self.zones.zones())} no-go zone(s) on map {self.map_name!r}; '
            f'drop-off guard {"on" if self.drops_on else "off"}')

    # --- keepout ------------------------------------------------------------------------

    def _publish_mask(self):
        zones = self.zones.zones()
        data, (x0, y0), w, h = ko.render(zones)
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = 0.05
        grid.info.width, grid.info.height = w, h
        grid.info.origin.position.x, grid.info.origin.position.y = x0, y0
        grid.info.origin.orientation.w = 1.0
        grid.data = data.ravel().tolist()
        self.mask_pub.publish(grid)
        self.get_logger().info(f'keepout: {len(zones)} zone(s): {", ".join(zones) or "none"}')

    def _check_zones(self):
        if self.zones.reload():
            self._publish_mask()

    def _on_click(self, msg):
        if msg.header.frame_id not in ('map', ''):
            try:
                tf = self.buffer.lookup_transform('map', msg.header.frame_id, Time())
            except TransformException as e:
                self.get_logger().warn(f'keepout: point not in map frame ({e})')
                return
            r, t = _tf_matrix(tf)
            x, y, _ = r @ np.array([msg.point.x, msg.point.y, msg.point.z]) + t
        else:
            x, y = msg.point.x, msg.point.y
        self.draft.append((float(x), float(y)))
        self.get_logger().info(f'keepout: corner {len(self.draft)} at ({x:.2f}, {y:.2f}); '
                               'call keepout/save when done')

    def _save_draft(self, req, resp):
        try:
            name = self.zones.add(f'drawn {len(self.zones.zones()) + 1}', self.draft)
        except ValueError as e:
            resp.success, resp.message = False, str(e)
            return resp
        self.draft = []
        self._publish_mask()
        resp.success, resp.message = True, f'saved no-go zone {name!r}'
        return resp

    def _undo_draft(self, req, resp):
        n, self.draft = len(self.draft), []
        resp.success, resp.message = True, f'dropped {n} corner(s)'
        return resp

    # --- drops --------------------------------------------------------------------------

    def _on_info(self, msg):
        self.k = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def _on_depth(self, msg):
        self.depth = msg

    def _process(self):
        msg, self.depth = self.depth, None
        if msg is None or self.k is None or msg.encoding != '32FC1':
            return
        stamp = Time.from_msg(msg.header.stamp)
        try:
            to_base = self.buffer.lookup_transform(self.base, msg.header.frame_id, stamp,
                                                   timeout=Duration(seconds=0.05))
            to_odom = self.buffer.lookup_transform(self.odom, self.base, stamp,
                                                   timeout=Duration(seconds=0.05))
        except TransformException:
            return
        img = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
        pts = dr.depth_points(img, self.k, self.stride)
        r, t = _tf_matrix(to_base)
        cells = dr.find_drops(pts @ r.T + t)
        now = time.monotonic()
        with self._lock:
            if len(cells):
                ro, to = _tf_matrix(to_odom)
                self.tracker.add((np.c_[cells, np.zeros(len(cells))] @ ro.T + to)[:, :2], now)
            confirmed = self.tracker.confirmed(now)
        if len(confirmed):
            self.get_logger().warn(f'drop-off: {len(confirmed)} confirmed cell(s)',
                                   throttle_duration_sec=2.0)
            cloud = point_cloud2.create_cloud_xyz32(
                Header(stamp=msg.header.stamp, frame_id=self.odom),
                [(float(x), float(y), 0.1) for x, y in confirmed])
            self.drop_pub.publish(cloud)

    def _drops_in_base(self):
        with self._lock:
            xy = self.tracker.confirmed(time.monotonic())
        if not len(xy):
            return np.zeros((0, 2))
        try:
            tf = self.buffer.lookup_transform(self.base, self.odom, Time())
        except TransformException:
            return np.zeros((0, 2))
        r, t = _tf_matrix(tf)
        return (np.c_[xy, np.zeros(len(xy))] @ r.T + t)[:, :2]

    # --- velocity gate ------------------------------------------------------------------

    def _on_cmd(self, msg):
        vx, vy, wz, blocked = dr.gate(msg.linear.x, msg.linear.y, msg.angular.z,
                                      self._drops_in_base())
        if blocked != self.blocked:
            self.blocked = blocked
            (self.get_logger().warn if blocked else self.get_logger().info)(
                'drop-off ahead: holding Nav2 back' if blocked else 'way clear again')
        out = Twist()
        out.linear.x, out.linear.y = float(vx) * self.scale_lin, float(vy) * self.scale_lin
        out.angular.z = float(wz) * self.scale_ang
        self.cmd_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = Guard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
