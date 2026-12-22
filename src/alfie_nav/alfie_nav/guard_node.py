#!/usr/bin/env python3
"""
guard: keeps Nav2 out of no-go zones, away from drop-offs, and from driving
where Alfie has not looked.

  * Keepout — publishes the no-go zones of the map (keepout.py,
    ``~/alfie_maps/<map>.keepout.json``) as a mask for Nav2's KeepoutFilter
    (``keepout_mask`` + ``costmap_filter_info``, latched), re-drawn whenever
    the file changes. Draw a zone in Foxglove with "Publish point" (corners in
    order, on ``/alfie/clicked_point`` or ``/clicked_point``), then ``ros2 service call
    /alfie/nav/keepout/save std_srvs/srv/Trigger`` (``keepout/undo`` drops the
    corners so far).
  * Drop-offs — looks for floor that falls away in the depth image (drops.py)
    and publishes those cells on ``drops`` (PointCloud2, an obstacle source of
    both costmaps).
  * Look before driving (lookahead.py) — every depth frame is kept for a few
    seconds as where the camera looked and what stood there. A translation
    passes only along a direction the camera has just looked at, floor
    included, and slows, then stops, in front of anything the live depth
    shows in the way. ``path_check`` (std_msgs/String) says which.
  * Velocity gate — sits between Nav2's velocity smoother
    (``cmd_vel_smoothed``) and the command mux (``/alfie/cmd/base/nav``):
    translation toward a drop seen in the last ``drop_memory_s`` within 0.8 m
    is zeroed, and so is one the look-ahead does not clear; turning in place
    always passes. If this node dies, Nav2 cannot drive: it fails safe.
  * E-stop — when command_mux's e-stop latches (``/alfie/estop_state``: stop
    button, joystick, a fault trip) every Nav2 goal is cancelled, and so is one
    that starts driving while it is latched. The mux already drops the
    velocities; this keeps Nav2 from driving on the moment the latch clears.
  * Localization log — when RTAB-Map's map -> odom correction moves Alfie on
    the map by more than a step (a relocalization after he was carried, or a
    wrong match), one line says how far and where to, so the journal has the
    time it happened.
  * Where he stood — the base's map pose is kept in
    ``~/alfie_maps/<map>.pose.json`` (each 2 cm or 1 deg). In localization
    mode (``restore_pose``) a restarted nav starts him there. RTAB-Map keeps
    a pose of its own, but of view_footprint, which turns with the head: it
    puts that frame back where it was, so a head turned differently from when
    nav stopped turned the whole map by the difference (60 deg on 2026-12-14,
    the idle head had looked away). The guard gives RTAB-Map the saved base
    pose through ``initialpose``, as a view pose for the head as it is now,
    and gives it again if the head moved before RTAB-Map took it. The file
    also has the odometry pose at the time, so a move made while nav was down
    is added on: the idle body turn faced a talker during a nav restart
    (2026-12-14), and the old pose put him back 26 deg off. Wheel odometry
    restarts with the bringup, so the move is used only from the same boot
    and if it is under ``ODOM_MOVE_MAX_M`` (carried, the wheels see nothing,
    but the gyro sees him turned). The localizer (localizer_node.py) checks
    the result against what the camera sees, and puts him elsewhere the same
    way (``put_at``) when he is not there.
"""
from collections import deque
import json
import math
import os
import threading
import time

from action_msgs.srv import CancelGoal
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Empty, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from alfie_nav import drops as dr
from alfie_nav import keepout as ko
from alfie_nav import lookahead as la

YIELD_S = 1.0       # as nav_head: a head_yield lends the head this long


MAP_SHIFT_M, MAP_SHIFT_RAD = 0.3, 0.2    # a relocalization, not a loop closure's nudge
POSE_SAVE_M, POSE_SAVE_RAD = 0.02, math.radians(1.0)    # write the pose file this often
POSE_OK_M, POSE_OK_RAD = 0.05, math.radians(3.0)        # restored: this close to the file
RESTORE_EVERY_S, RESTORE_TRIES = 3.0, 5                 # RTAB-Map takes it at its next update (1 Hz)
ODOM_MOVE_MAX_M = 1.5        # a bigger move since the save: odometry restarted, not him


def pose_path(map_name, map_dir='~/alfie_maps'):
    return os.path.join(os.path.expanduser(map_dir), f'{map_name}.pose.json')


def load_pose(path):
    """(x, y, yaw) of the base on the map from ``path``, or None."""
    try:
        with open(path) as f:
            d = json.load(f)
        return float(d['x']), float(d['y']), float(d['yaw'])
    except (OSError, ValueError, KeyError, TypeError):
        return None


def load_pose_odom(path):
    """(odom pose (x, y, yaw), boot id) saved with the pose, or None."""
    try:
        with open(path) as f:
            d = json.load(f)
        return tuple(float(v) for v in d['odom'][:3]), str(d['boot'])
    except (OSError, ValueError, KeyError, TypeError, IndexError):
        return None


def boot_id():
    try:
        with open('/proc/sys/kernel/random/boot_id') as f:
            return f.read().strip()
    except OSError:
        return ''


def save_pose(path, pose, odom=None, boot=None):
    x, y, yaw = pose
    d = {'x': round(x, 4), 'y': round(y, 4), 'yaw': round(yaw, 5),
         'time': time.strftime('%Y-%m-%d %H:%M:%S')}
    if odom is not None:
        d['odom'] = [round(odom[0], 4), round(odom[1], 4), round(odom[2], 5)]
        d['boot'] = boot if boot is not None else boot_id()
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(d, f)
    os.replace(tmp, path)


def pose_diff(a, b):
    """Distance (m) and absolute turn (rad) between two (x, y, yaw)."""
    return math.hypot(b[0] - a[0], b[1] - a[1]), abs(math.remainder(b[2] - a[2], 2 * math.pi))


def _pose2d(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    return t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def on_map(fix, odom_pose):
    """Where a robot at ``odom_pose`` (x, y, yaw in odom) is on the map under
    the map -> odom correction ``fix`` (x, y, yaw)."""
    fx, fy, fa = fix
    x, y, a = odom_pose
    return (fx + x * math.cos(fa) - y * math.sin(fa),
            fy + x * math.sin(fa) + y * math.cos(fa),
            math.remainder(fa + a, 2 * math.pi))


def relative(a, b):
    """Pose ``b`` seen from pose ``a`` (both x, y, yaw in one frame)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return c * dx + s * dy, -s * dx + c * dy, math.remainder(b[2] - a[2], 2 * math.pi)


def moved_since(saved, saved_odom, odom_now, max_m=ODOM_MOVE_MAX_M):
    """The saved map pose with what odometry says he did since, or None when
    odometry can't be trusted for it (a move over ``max_m``: it restarted)."""
    step = relative(saved_odom, odom_now)
    if math.hypot(step[0], step[1]) > max_m:
        return None
    return on_map(saved, step)


def map_shift(old, new, odom_pose):
    """How far (m, rad) a change of the map -> odom correction moves a robot
    standing at ``odom_pose``. A turn of the correction far from odom's origin
    moves him a long way, so the corrections are compared where he is."""
    a, b = on_map(old, odom_pose), on_map(new, odom_pose)
    return math.hypot(b[0] - a[0], b[1] - a[1]), abs(math.remainder(b[2] - a[2], 2 * math.pi))


def _where(pose):
    return f'({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f} deg)'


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
        # The depth arrives at ~7.5 Hz; the timer takes the latest frame, so
        # at 10 Hz every frame is looked at.
        rate = float(p('drop_rate_hz', 10.0).value)
        self.look_on = bool(p('look_enabled', True).value)
        self.look_stride = int(p('look_stride', 2).value)
        self.quiet_rtabmap = bool(p('quiet_rtabmap', True).value)
        self.view = p('view_frame', 'view_footprint').value
        self.restore = bool(p('restore_pose', False).value)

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
        # Foxglove's "Publish point". The bringup's foxglove_bridge remaps
        # /clicked_point to /alfie/clicked_point; RViz and others use the bare name.
        for topic in ('/clicked_point', '/alfie/clicked_point'):
            self.create_subscription(PointStamped, topic, self._on_click, 10)
        self.create_service(Trigger, 'keepout/save', self._save_draft)
        self.create_service(Trigger, 'keepout/undo', self._undo_draft)

        # --- drops ---
        self.k = None
        self.depth = None                # latest depth msg
        self.tracker = dr.DropTracker(memory_s=self.memory_s)
        self.blocked = False
        self.drop_pub = self.create_publisher(PointCloud2, 'drops', 10)
        if self.drops_on or self.look_on:
            self.create_subscription(CameraInfo, '/alfie/depth/left/camera_info_resize',
                                     self._on_info, qos_profile_sensor_data)
            # Reliable: best-effort loses most 2.2 MB depth frames between processes.
            self.create_subscription(Image, '/alfie/depth/depth', self._on_depth,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
            self.create_timer(1.0 / rate, self._process)

        # --- look before driving ---
        self.frames = deque(maxlen=32)   # la.Frame, DOWN_FRESH_S of them at 7.5 Hz is 19
        self.yield_until = 0.0
        self.held = None                 # why the look-ahead holds the base back, if it does
        self.check_pub = self.create_publisher(String, 'path_check', 10)
        self.check_sent = (None, 0.0)
        self.create_subscription(Bool, 'head_yield', self._on_yield, 10)

        # --- velocity gate ---
        cmd_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.cmd_pub = self.create_publisher(Twist, '/alfie/cmd/base/nav', cmd_qos)
        self.create_subscription(Twist, 'cmd_vel_smoothed', self._on_cmd, 10)
        # --- e-stop ---
        self.estopped = False
        self.cancel_t = 0.0
        self.cancel_clis = [self.create_client(CancelGoal, f'{action}/_action/cancel_goal')
                            for action in ('navigate_to_pose', 'navigate_through_poses')]
        self.create_subscription(Bool, '/alfie/estop_state', self._on_estop, latched)
        # --- localization log ---
        self.map_fix = None
        # --- where he stood ---
        self.pose_file = pose_path(self.map_name)
        self.saved_pose = load_pose(self.pose_file)
        self.restore_to = self.saved_pose if self.restore else None
        self.restore_odom = load_pose_odom(self.pose_file) if self.restore else None
        self.boot = boot_id()
        self.saved_has_odom = False
        self.restore_tries, self.restore_t = 0, 0.0
        self.restore_ok = (POSE_OK_M, POSE_OK_RAD)
        self.put = None                  # (pose, m, rad) from the localizer's thread
        self.pose_warned = False
        self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)
        self.create_timer(1.0, self._check_map_fix)
        # --- RTAB-Map's own log ---
        # RTAB-Map writes its own warnings (ULogger) straight to the console,
        # past the ROS log level: while localizing it rejects a loop closure
        # almost every update, one line a second. Its log_error service
        # raises that logger to errors; asked again whenever RTAB-Map
        # (re)appears, since a respawned one starts at warnings.
        self.rtab_quieted = False
        if self.quiet_rtabmap:
            self.rtab_log = self.create_client(Empty, 'rtabmap/log_error')
            self.create_timer(5.0, self._quiet_rtabmap)

        self.get_logger().info(
            f'guard: {len(self.zones.zones())} no-go zone(s) on map {self.map_name!r}; '
            f'drop-off guard {"on" if self.drops_on else "off"}, '
            f'look before driving {"on" if self.look_on else "off"}')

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
        r, t = _tf_matrix(to_base)
        ro, to = _tf_matrix(to_odom)
        now = time.monotonic()
        if self.look_on:
            self._look(img, msg.header.frame_id, stamp, r, t, ro, to, now)
        if not self.drops_on:
            return
        pts = dr.depth_points(img, self.k, self.stride)
        cells = dr.find_drops(pts @ r.T + t)
        with self._lock:
            if len(cells):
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

    # --- localization log ---------------------------------------------------------------

    def _check_map_fix(self):
        try:
            fix = _pose2d(self.buffer.lookup_transform('map', self.odom, Time()))
            odom_pose = _pose2d(self.buffer.lookup_transform(self.odom, self.base, Time()))
        except TransformException:
            return
        old, self.map_fix = self.map_fix, fix
        pose = on_map(fix, odom_pose)
        if old is None:
            self.get_logger().info(f'localization: on the map at {_where(pose)}')
        else:
            dist, turn = map_shift(old, fix, odom_pose)
            if dist > MAP_SHIFT_M or turn > MAP_SHIFT_RAD:
                self.get_logger().warn(
                    f'localization: RTAB-Map moved Alfie {dist:.2f} m, '
                    f'{math.degrees(turn):.0f} deg on the map, to {_where(pose)}')
        if self.put is not None:
            (self.restore_to, *ok), self.put = self.put, None
            self.restore_ok, self.restore_odom = tuple(ok), None
            self.restore_tries, self.restore_t = 0, 0.0
        if self.restore_to is not None:
            if self.restore_odom is not None:
                self._add_odom_move(odom_pose)
            self._restore(pose)
        else:
            self._keep_pose(pose, odom_pose)

    def _add_odom_move(self, odom_pose):
        """Once: add to the pose to restore what odometry saw him do since it was
        saved (nav was down meanwhile)."""
        (saved_odom, boot), self.restore_odom = self.restore_odom, None
        if boot != self.boot:
            return
        moved = moved_since(self.restore_to, saved_odom, odom_pose)
        if moved is None:
            self.get_logger().info('localization: odometry restarted since the pose was '
                                   'saved; restoring it as saved')
            return
        dist, turn = pose_diff(self.restore_to, moved)
        if dist > 0.02 or turn > math.radians(1.0):
            self.get_logger().info(
                f'localization: he moved {dist:.2f} m, turned {math.degrees(turn):.0f} deg '
                f'while nav was down (odometry): restoring {_where(moved)}')
        self.restore_to = moved

    def put_at(self, pose, ok_m, ok_rad):
        """Have RTAB-Map start again from base pose ``pose`` (any thread). Done
        once it has him within ``ok_m``, ``ok_rad`` of it: the pose is a rough
        one, and what RTAB-Map makes of it is better."""
        self.put = (tuple(pose), ok_m, ok_rad)

    def restoring(self):
        return self.put is not None or self.restore_to is not None

    def _keep_pose(self, pose, odom_pose=None):
        # A file from before odometry was kept, or a restore just done: write
        # it now, not at the next move (a turn before that must be added on).
        if self.saved_pose is not None and self.saved_has_odom:
            dist, turn = pose_diff(self.saved_pose, pose)
            if dist < POSE_SAVE_M and turn < POSE_SAVE_RAD:
                return
        try:
            save_pose(self.pose_file, pose, odom_pose, self.boot)
            self.saved_pose = pose
            self.saved_has_odom = odom_pose is not None
        except OSError as e:
            if not self.pose_warned:
                self.get_logger().warn(f'could not save the pose to {self.pose_file}: {e}')
                self.pose_warned = True

    def _restore(self, pose):
        """Put the base back where the pose file has it (see the module doc)."""
        dist, turn = pose_diff(pose, self.restore_to)
        rough = self.restore_ok != (POSE_OK_M, POSE_OK_RAD)
        if dist < self.restore_ok[0] and turn < self.restore_ok[1]:
            self.get_logger().info(
                f'localization: {"put where the camera says he is" if rough else "back where he stood when nav stopped"}'
                f', {_where(pose)}')
            self.restore_ok = (POSE_OK_M, POSE_OK_RAD)
            self.restore_to, self.saved_pose = None, pose
            return
        now = time.monotonic()
        if now - self.restore_t < RESTORE_EVERY_S:
            return
        if self.restore_tries >= RESTORE_TRIES:
            self.get_logger().warn(
                f'localization: could not put him back at {_where(self.restore_to)} '
                f'(RTAB-Map has him at {_where(pose)}); left to RTAB-Map')
            self.restore_to, self.restore_ok = None, (POSE_OK_M, POSE_OK_RAD)
            return
        try:
            head = _pose2d(self.buffer.lookup_transform(self.base, self.view, Time()))
        except TransformException:
            return
        vx, vy, va = on_map(self.restore_to, head)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = vx, vy
        msg.pose.pose.orientation.z = math.sin(va / 2)
        msg.pose.pose.orientation.w = math.cos(va / 2)
        self.initial_pub.publish(msg)
        self.restore_tries += 1
        self.restore_t = now
        self.get_logger().info(
            f'localization: starting him '
            f'{"where the camera says he is" if rough else "where he stood when nav stopped"}, '
            f'{_where(self.restore_to)}, not at {_where(pose)} (try {self.restore_tries})')

    def _quiet_rtabmap(self):
        ready = self.rtab_log.service_is_ready()
        if ready and not self.rtab_quieted:
            self.rtab_log.call_async(Empty.Request())
            self.get_logger().info("RTAB-Map's own log set to errors only")
        self.rtab_quieted = ready

    # --- look before driving ------------------------------------------------------------

    def _on_yield(self, msg):
        if msg.data:
            self.yield_until = time.monotonic() + YIELD_S

    def _camera_rate(self, frame, stamp):
        """The camera's rotation rate (rad/s, head and base together) over the
        0.1 s before ``stamp``; None if TF cannot say."""
        try:
            a = self.buffer.lookup_transform(self.odom, frame, stamp - Duration(seconds=0.1))
            b = self.buffer.lookup_transform(self.odom, frame, stamp)
        except TransformException:
            return None
        qa, qb = a.transform.rotation, b.transform.rotation
        dot = abs(qa.x * qb.x + qa.y * qb.y + qa.z * qb.z + qa.w * qb.w)
        return 2.0 * math.acos(min(1.0, dot)) / 0.1

    def _look(self, img, frame, stamp, r, t, ro, to, now):
        """Keep one depth frame: where the camera looked, and the obstacle
        cells it showed (odom). ``r, t`` take the camera to the base, ``ro,
        to`` the base to odom, both at the frame's stamp."""
        pts = dr.depth_points(img, self.k, self.look_stride) @ r.T + t
        cells = la.obstacle_cells(pts)
        if len(cells):
            cells = (np.c_[cells, np.zeros(len(cells))] @ ro.T + to)[:, :2]
        yaw, pitch = la.camera_gaze((ro @ r)[:, 2])
        rate = self._camera_rate(frame, stamp)
        self.frames.append(la.Frame(now, yaw, rate is not None and rate <= la.MAX_RATE,
                                    pitch >= la.DOWN_MIN, cells))

    def _look_gate(self, vx, vy, wz):
        """(vx, vy, wz) as far as the live depth clears the translation, and
        why it was cut (None if it was not). See lookahead.scale_twist."""
        speed = math.hypot(vx, vy)
        if speed < la.TRANSLATING:
            return vx, vy, wz, None
        try:
            tf = self.buffer.lookup_transform(self.odom, self.base, Time())
        except TransformException:
            return 0.0, 0.0, 0.0, 'no odometry'
        q, p = tf.transform.rotation, tf.transform.translation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        now = time.monotonic()
        travel = yaw + math.atan2(vy, vx)
        free, why = la.check(self.frames, now, (p.x, p.y), travel,
                             need_gaze=now >= self.yield_until)
        out = la.scale_twist(vx, vy, wz, free)
        if out == (vx, vy, wz):
            return vx, vy, wz, None
        if why is None:
            # The agent reads this (alfie_agent blocked.py).
            side = la.side(self.frames, now, (p.x, p.y), travel, free) if vx > 0 else ''
            why = (f'obstacle {free:.2f} m {"ahead" if vx >= 0 else "behind"}'
                   + (f', on the {side}' if side else ''))
        return (*out, why)

    def _report(self, why):
        """Log when the look-ahead starts or stops holding the base back, and
        say so on path_check (on change, and once a second)."""
        kind = None if why is None else why.split(' ')[0]
        if kind != self.held:
            self.held = kind
            if why is None:
                self.get_logger().info('look-ahead: way clear')
            else:
                self.get_logger().info(f'look-ahead: holding Nav2 back ({why})')
        now = time.monotonic()
        text = why or 'clear'
        if text.split(' ')[0] != self.check_sent[0] or now - self.check_sent[1] > 1.0:
            self.check_sent = (text.split(' ')[0], now)
            self.check_pub.publish(String(data=text))

    # --- velocity gate ------------------------------------------------------------------

    def _on_estop(self, msg):
        self.estopped = bool(msg.data)
        if self.estopped:
            self.cancel_t = 0.0
            self._cancel_goals('e-stop engaged')

    def _cancel_goals(self, why):
        """End every Nav2 goal (at most once a second)."""
        now = time.monotonic()
        if now - self.cancel_t < 1.0:
            return
        self.cancel_t = now
        for cli in self.cancel_clis:
            if cli.service_is_ready():
                cli.call_async(CancelGoal.Request())   # no id, no stamp: all goals
        self.get_logger().warn(f'{why}: Nav2 goals cancelled')

    def _on_cmd(self, msg):
        if self.estopped:
            if msg.linear.x or msg.linear.y or msg.angular.z:
                self._cancel_goals('a goal started driving while e-stopped')
            self.cmd_pub.publish(Twist())
            return
        vx, vy, wz, blocked = dr.gate(msg.linear.x, msg.linear.y, msg.angular.z,
                                      self._drops_in_base())
        if blocked != self.blocked:
            self.blocked = blocked
            # Two statements: rclpy refuses one call site that logs at two
            # severities, and that exception took all of nav_helpers down the
            # first time a drop cleared (2026-12-12).
            if blocked:
                self.get_logger().warn('drop-off ahead: holding Nav2 back')
            else:
                self.get_logger().info('drop-off: way clear again')
        if self.look_on and not blocked:
            vx, vy, wz, why = self._look_gate(vx, vy, wz)
            if math.hypot(msg.linear.x, msg.linear.y) >= la.TRANSLATING:
                self._report(why)
        out = Twist()
        out.linear.x, out.linear.y, out.angular.z = float(vx), float(vy), float(wz)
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
