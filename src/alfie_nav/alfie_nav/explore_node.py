#!/usr/bin/env python3
"""
explore: Alfie builds the map himself.

Needs alfie_nav running in MAPPING mode (RTAB-Map extending the map); explore
mode also needs Nav2 (the default):

    ros2 launch alfie_nav nav.launch.py map:=home                    # mapping + Nav2
    ros2 run alfie_nav explore                                       # explore the house
    ros2 run alfie_nav explore --ros-args -p mode:=look_around       # map this room only

look_around ("map this room"): from where he stands, the head sweeps all the way
round twice, level (walls, furniture, the features RTAB-Map localizes with) and
pitched down (the floor near him, which a level gaze misses inside ~1 m),
holding still at every 45 deg stop. RTAB-Map tracks view_footprint, which
turns with the head, so every stop adds a view. The base does not move.

explore: look around, then repeat: pick the best reachable frontier in
/alfie/nav/map (alfie_nav.frontiers: free space bordering unknown, scored by
size against path length), drive there with Nav2 (nav_head keeps the eyes on
the path), look around. Ends when no frontier is left, at max_minutes or
max_goals, or after max_failures goals in a row fail; then drives back to where
it started (return_home), which also closes the loop for RTAB-Map.

VR, the joystick and GR00T outrank Nav2 in the command mux: taking the controls
stalls the current goal, which then fails and is skipped. Ctrl+C cancels the
goal and stops. Progress: /alfie/nav/explore/status (std_msgs/String) and the
current target on /alfie/nav/explore/goal (PoseStamped).
"""

import math
import signal
import threading
import time

import numpy as np
import rclpy
import requests
from action_msgs.msg import GoalStatus
from alfie_msgs.msg import HeadCmd, HeadState, ServoCmd
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from alfie_nav import keepout as ko
from alfie_nav.frontiers import Grid, find_frontiers, look_around_plan
from alfie_nav.places import PlaceStore, map_path as places_path

YAW, PITCH = 0, 1          # HeadCmd / HeadState servo order


class Stopped(Exception):
    pass


def confident_room(data, margin=0.1):
    """The room alfie_room's /classify is sure of (a clear lead over the
    runner-up, as the agent's identify_room), else None."""
    if data.get('unknown') or not data.get('room'):
        return None
    if data.get('score', 0.0) - data.get('runner_up_score', 0.0) < margin:
        return None
    return data['room']


class Explore(Node):
    def __init__(self):
        super().__init__('explore', namespace='/alfie/nav')
        p = self.declare_parameter
        self.mode = p('mode', 'explore').value
        self.max_minutes = float(p('max_minutes', 20.0).value)
        self.max_goals = int(p('max_goals', 40).value)
        self.max_failures = int(p('max_failures', 4).value)
        self.return_home = bool(p('return_home', True).value)
        self.goal_timeout = float(p('goal_timeout_s', 120.0).value)
        self.clearance = float(p('clearance_m', 0.25).value)
        self.min_frontier = float(p('min_frontier_m', 0.4).value)
        self.distance_weight = float(p('distance_weight', 0.5).value)
        self.pitches = [float(v) for v in p('look_pitches', [0.0, 0.35]).value]
        self.step_deg = float(p('look_step_deg', 45.0).value)
        self.dwell = float(p('look_dwell_s', 1.2).value)     # RTAB-Map runs at 1 Hz
        self.head_speed = float(p('head_speed', 1.5).value)
        self.settle_tol = float(p('settle_tol_rad', 0.05).value)
        self.stop_timeout = float(p('stop_timeout_s', 4.0).value)
        self.base = p('base_frame', 'base_footprint').value
        # Name the rooms on the way: at every look-around the level views go to
        # alfie_room, and a confident match becomes a place on the map.
        self.label_rooms = bool(p('label_rooms', True).value)
        self.room_url = str(p('room_url', 'http://localhost:8182').value).rstrip('/')
        map_name = str(p('map', 'home').value)
        self.places = PlaceStore(places_path(map_name))
        # The map's no-go zones (the guard's file, re-read when it changes):
        # Nav2 refuses goals in them, so explore does not pick any there.
        self.zones = ko.ZoneStore(ko.map_path(map_name))
        if self.mode not in ('explore', 'look_around'):
            raise SystemExit(f"mode must be 'explore' or 'look_around', not {self.mode!r}")

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.map = None
        self.map_stamp = 0.0
        self.head = None            # (yaw, pitch) measured
        self.head_target = None     # (yaw, pitch) commanded while looking around
        self.stop = threading.Event()
        self.goal_handle = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self._on_map, latched)
        fast = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(HeadState, '/alfie/low/headstate', self._on_head, fast)
        self.head_pub = self.create_publisher(HeadCmd, '/alfie/cmd/head/nav', fast)
        self.status_pub = self.create_publisher(String, 'explore/status', 10)
        self.goal_pub = self.create_publisher(PoseStamped, 'explore/goal', 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # command_mux's e-stop (stop button, joystick, a fault trip) ends the run:
        # a cancelled goal alone would only send us on to the next one.
        self.create_subscription(Bool, '/alfie/estop_state', self._on_estop, latched)
        self.create_timer(0.05, self._publish_head)
        # Depth at its full rate for the map, also while he looks round between
        # goals (alfie_bringup gpu_mode).
        self.looking_pub = self.create_publisher(Bool, '/alfie/gpu/looking', 5)
        self.create_timer(1.0, lambda: self.looking_pub.publish(Bool(data=True)))

    # --- inputs -----------------------------------------------------------------

    def _on_map(self, msg):
        self.map = msg
        self.map_stamp = time.monotonic()

    def _on_head(self, msg):
        self.head = (msg.servos[YAW].current_location, msg.servos[PITCH].current_location)

    def _on_estop(self, msg):
        if msg.data and not self.stop.is_set():
            self.say('e-stop engaged: stopping')
            handle = self.goal_handle
            if handle is not None:
                handle.cancel_goal_async()
            self.stop.set()

    def _publish_head(self):
        if self.head_target is None:
            return
        cmd = HeadCmd()
        for i, target in enumerate((self.head_target[0], self.head_target[1], 0.0)):
            s = ServoCmd()
            s.enabled = True
            s.target_location = float(target)
            s.target_speed = self.head_speed
            s.target_acceleration = 4.0
            s.target_torque = 0.0
            cmd.servos[i] = s
        cmd.eye_pwm = [0, 0]
        self.head_pub.publish(cmd)

    def say(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def _sleep(self, seconds):
        if self.stop.wait(seconds):
            raise Stopped()

    def robot_pose(self):
        """(x, y, yaw) of the base in the map frame, or None."""
        try:
            tf = self.buffer.lookup_transform('map', self.base, Time())
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def grid(self):
        m = self.map
        data = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
        o = m.info.origin.position
        return Grid(data, m.info.resolution, (o.x, o.y))

    # --- behaviours ---------------------------------------------------------------

    def wait_ready(self):
        self.say(f'{self.mode}: waiting for the map, TF and head state')
        need_nav = self.mode == 'explore'
        while True:
            missing = [what for what, ok in (
                ('map (is alfie_nav running in mapping mode?)', self.map is not None),
                ('map -> base_footprint TF', self.robot_pose() is not None),
                ('head state', self.head is not None),
                ('Nav2 navigate_to_pose', not need_nav or self.nav.server_is_ready()),
            ) if not ok]
            if not missing:
                return
            self.get_logger().info(f'waiting for: {", ".join(missing)}',
                                   throttle_duration_sec=5.0)
            self._sleep(0.5)

    def look_around(self):
        plan = look_around_plan(self.pitches, self.step_deg)
        self.say(f'looking around: {len(plan)} stops')
        started, unsettled, views = time.monotonic(), 0, []
        try:
            for yaw, pitch in plan:
                self.head_target = (yaw, pitch)
                if not self._settle(yaw, pitch):
                    unsettled += 1
                self._sleep(self.dwell)
                if self.label_rooms and pitch == self.pitches[0]:
                    view = self._room('/capture', {'fresh': True, 'label': f'explore {yaw:+.2f}'})
                    if view and 'capture' in view:
                        views.append(view['capture'])
        finally:
            self.head_target = None     # the mux hands the head back
        self.say(f'looked around in {time.monotonic() - started:.0f} s'
                 + (f' ({unsettled} stops did not settle)' if unsettled else ''))
        if views:
            self._label_room(views)

    def _room(self, path, payload):
        """POST to alfie_room's HTTP service; the JSON reply or None."""
        try:
            r = requests.post(self.room_url + path, json=payload, timeout=(3, 20))
            data = r.json()
        except (requests.RequestException, ValueError) as e:
            self.get_logger().warn(f'room recognition unavailable ({e}); not naming rooms',
                                   throttle_duration_sec=60.0)
            return None
        return data if isinstance(data, dict) and not data.get('error') else None

    def _label_room(self, views):
        data = self._room('/classify', {'captures': views})
        pose = self.robot_pose()
        if not data or pose is None:
            return
        room = confident_room(data)
        if room is None:
            self.say(f'room here: not sure ({data.get("room")}, '
                     f'{data.get("score", 0):.2f} vs {data.get("runner_up_score", 0):.2f})')
            return
        self.places.add(room, pose[0], pose[1], pose[2], src='explore')
        self.say(f'this is the {room}: marked on the map')

    def _settle(self, yaw, pitch):
        """True once the head is within settle_tol of the target for 0.15 s."""
        end = time.monotonic() + self.stop_timeout
        since = None
        while time.monotonic() < end:
            h = self.head
            if h and abs(h[0] - yaw) < self.settle_tol and abs(h[1] - pitch) < self.settle_tol:
                since = since or time.monotonic()
                if time.monotonic() - since >= 0.15:
                    return True
            else:
                since = None
            self._sleep(0.03)
        self.get_logger().warn(f'head did not settle at yaw {yaw:+.2f} pitch {pitch:+.2f} '
                               f'(at {self.head})')
        return False

    def navigate(self, x, y, yaw, label):
        """Drive to (x, y, yaw) in map; True if Nav2 reports success."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.goal_pub.publish(goal.pose)
        self.say(f'driving to {label} ({x:+.2f}, {y:+.2f})')

        sent = self.nav.send_goal_async(goal)
        while not sent.done():
            self._sleep(0.05)
        handle = sent.result()
        if handle is None or not handle.accepted:
            self.say(f'{label}: Nav2 rejected the goal')
            return False
        self.goal_handle = handle
        result = handle.get_result_async()
        end = time.monotonic() + self.goal_timeout
        try:
            while not result.done():
                if time.monotonic() > end:
                    self.say(f'{label}: timed out after {self.goal_timeout:.0f} s, cancelling')
                    handle.cancel_goal_async()
                    return False
                self._sleep(0.1)
        finally:
            self.goal_handle = None
        status = result.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.say(f'{label}: Nav2 ended with status {status}')
        return status == GoalStatus.STATUS_SUCCEEDED

    def explore(self):
        start = self.robot_pose()
        zones = self.zones.zones()
        self.say(f'no-go zones on this map: {", ".join(zones) or "none"}')
        deadline = time.monotonic() + self.max_minutes * 60.0
        self.look_around()
        avoid, reached, failures = [], 0, 0
        for n in range(1, self.max_goals + 1):
            if time.monotonic() > deadline:
                self.say(f'time is up ({self.max_minutes:.0f} min)')
                break
            # Let RTAB-Map fold the last look-around into the map.
            seen = self.map_stamp
            wait_end = time.monotonic() + 3.0
            while self.map_stamp == seen and time.monotonic() < wait_end:
                self._sleep(0.1)
            pose = self.robot_pose()
            if pose is None:
                self._sleep(1.0)
                continue
            grid, zones = self.grid(), self.zones.zones()
            frontiers = find_frontiers(
                grid, pose[:2], clearance_m=self.clearance, min_size_m=self.min_frontier,
                distance_weight=self.distance_weight, avoid=avoid,
                blocked=ko.mask_on(zones, grid.origin, grid.resolution, grid.data.shape))
            if not frontiers:
                self.say('no frontiers left: the reachable space is mapped')
                break
            f = frontiers[0]
            self.get_logger().info(
                f'{len(frontiers)} frontiers outside the {len(zones)} no-go zone(s); '
                f'best {f.size_m:.1f} m wide, {f.distance_m:.1f} m away (score {f.score:+.2f})')
            ok = self.navigate(f.goal[0], f.goal[1], f.yaw, f'frontier {n}')
            avoid.append(f.goal)        # visited or failed: either way, not again
            if ok:
                reached, failures = reached + 1, 0
                self.look_around()
            else:
                failures += 1
                if failures >= self.max_failures:
                    self.say(f'{failures} goals in a row failed: stopping')
                    break
        else:
            self.say(f'reached max_goals ({self.max_goals})')
        self.say(f'explored: {reached} frontiers reached, {len(avoid) - reached} skipped')
        if self.return_home and start is not None:
            self.navigate(start[0], start[1], start[2], 'the start')

    def run(self):
        try:
            self.wait_ready()
            if self.mode == 'look_around':
                self.look_around()
            else:
                self.explore()
            self.say('done')
        except Stopped:
            pass
        except Exception as e:  # noqa: BLE001 - report, then let main() exit
            self.get_logger().error(f'explore failed: {e!r}')
        finally:
            self.head_target = None

    def shutdown(self):
        self.stop.set()
        self.head_target = None
        if self.goal_handle is not None:
            self.get_logger().info('cancelling the current goal')
            fut = self.goal_handle.cancel_goal_async()
            end = time.monotonic() + 2.0
            while not fut.done() and time.monotonic() < end:
                time.sleep(0.05)


def main(args=None):
    # Our own Ctrl+C: rclpy's handler would shut the context down before the
    # active Nav2 goal could be cancelled, leaving the robot driving.
    # SIGTERM too (the agent or a launch stops it that way), and set explicitly:
    # a process started in the background inherits SIGINT ignored.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    node = Explore()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    worker = threading.Thread(target=node.run, daemon=True)
    worker.start()
    try:
        while worker.is_alive() and not stop.is_set():
            worker.join(timeout=0.2)
        if stop.is_set():
            node.get_logger().info('stopping')
            node.shutdown()
            worker.join(timeout=3.0)
    except ExternalShutdownException:
        node.shutdown()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
