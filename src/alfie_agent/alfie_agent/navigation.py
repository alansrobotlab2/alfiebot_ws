"""
navigation — the agent's ROS-side handles for errands (errand.py).

  * ``Navigation`` — where Alfie is on the map (TF map -> base_footprint),
    whether RTAB-Map has recognized where he is (a loop closure in ``nav/info``),
    and driving there through Nav2's ``nav/navigate_to_pose`` action
    (alfie_nav, run with ``launch_nav:=true`` on the house map). Also owns the
    named places of that map and its rooms (alfie_nav.rooms), and follows
    alfie_nav's localizer, which checks where he is after a start and after he
    has been carried.
  * ``Eyes`` — the people and dogs face_node / pet_node see (``faces``,
    ``pets``), recorded as last-seen positions on the map whenever Alfie knows
    where he is, and placed on the map from the depth image while an errand is
    looking for someone.

Callbacks run on the node's executor; the errand thread only reads what they
stored (under a lock) and polls action futures, never spins.
"""
from collections import deque
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import BackUp, DriveOnHeading, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid
from rtabmap_msgs.msg import Info
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from alfie_msgs.msg import Bodies, Faces, Pets
from alfie_agent import head_motion as hm
from alfie_agent.errand import Sighting, STOPPED, match_name
from alfie_nav.progress import Progress

from alfie_agent.blocked import Blocked

WIDE_HFOV_DEG = 104.0
GUESS_M = 2.0              # distance assumed when depth has nothing at a box
MIN_SCORE = 0.6            # unnamed detections less sure than this are ignored
DEPTH_MATCH_S = 0.25       # a depth frame this close to a sighting's stamp
# Real widths (m) a box can have, measured with depth: anything else is a
# false detection (a lamp, a picture of a face, a doorway).
PLAUSIBLE_WIDTH_M = {'person': (0.07, 0.45), 'pet': (0.12, 1.3)}
# The localizer's states (alfie_nav localizer_node.py) in which he does not know
# where he is; in the first three it is finding out.
LOOKING = ('moved', 'checking', 'looking')
ASKED_S = 3.0              # ... and this long after asking it to
DOUBT = LOOKING + ('lost',)
FRESH_MAP_IDS = 3          # RTAB-Map's first node ids: a map started from scratch
# Following someone: Nav2's stock tree that replans at 1 Hz with no recoveries.
# The default tree spins 90 deg and backs up when a goal can't be planned,
# which turns the eyes away from the person; a blocked follow goal should fail
# at once so the errand can pick a nearer one.
FOLLOW_BT = 'navigate_w_replanning_time.xml'
# Small moves (nudge): m/s, and rad/s only to bound the time allowed. The
# velocity smoother allows 0.10 back and 0.25 forward; he can't go sideways.
BACK_MPS, FORWARD_MPS, TURN_RPS = 0.08, 0.15, 0.4
COLLISION = (BackUp.Result.COLLISION_AHEAD, DriveOnHeading.Result.COLLISION_AHEAD,
             Spin.Result.COLLISION_AHEAD)
NEAR_THEM_M = 1.7          # this near someone, what is close ahead belongs to them
CLOSE = 'close to them'
NUDGE_SLACK_S = 8.0        # on top of twice the time the move should take


def stock_bt(name):
    """Full path of one of nav2_bt_navigator's behavior trees, '' if not found
    (the navigator then runs its default tree)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('nav2_bt_navigator'),
                            'behavior_trees', name)
    except Exception:
        return ''
    return path if os.path.exists(path) else ''


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _rotate(q, v):
    """Rotate vector v by quaternion q (geometry_msgs Quaternion)."""
    x, y, z, w = q.x, q.y, q.z, q.w
    vx, vy, vz = v
    # t = 2 q_vec x v ; v' = v + w t + q_vec x t
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


class Navigation:
    def __init__(self, node, places, zones=None, objects=None, action='nav/navigate_to_pose',
                 map_frame='map', base_frame='base_footprint'):
        self.node = node
        self.places = places
        self.zones = zones          # alfie_nav.keepout.ZoneStore (the guard draws them)
        self.objects = objects      # alfie_nav.objects.ObjectStore (alfie_senses objects_node)
        self.map_frame, self.base_frame = map_frame, base_frame
        self.buffer = Buffer(cache_time=Duration(seconds=10.0))
        # TF (~45 Hz of messages) on its own node and thread, off the agent's
        # executor; Alfie's TF lives on /alfie/tf.
        self._tf_node = rclpy.create_node(
            f'agent_tf_listener_{os.getpid()}', use_global_arguments=False,
            cli_args=['--ros-args', '-r', '/tf:=/alfie/tf', '-r', '/tf_static:=/alfie/tf_static'],
            start_parameter_services=False, enable_rosout=False)
        self.listener = TransformListener(self.buffer, self._tf_node, spin_thread=True)
        self.client = ActionClient(node, NavigateToPose, action)
        # The behavior server's own moves, in odom: they need no map.
        self._moves = {'back': ActionClient(node, BackUp, 'nav/backup'),
                       'forward': ActionClient(node, DriveOnHeading, 'nav/drive_on_heading'),
                       'turn': ActionClient(node, Spin, 'nav/spin')}
        self._lock = threading.Lock()
        self.follow_bt = stock_bt(FOLLOW_BT)
        self._seq, self._state = 0, None      # the latest go_nowait goal and its end
        self._stopped = 0                     # _seq when stop() last ran
        # nav_head (alfie_nav) leaves the head alone while these keep coming.
        self._yield = node.create_publisher(Bool, 'nav/head_yield', 1)
        self._localized = False
        self._info_t, self._ref_id = None, None
        self._where = None                    # the localizer's latest state
        self._asked_t = -math.inf             # when we last asked it to look
        self._grid = None                     # the planning map, for where to stand in a room
        node.create_subscription(Info, 'nav/info', self._on_info, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, 'nav/localization', self._on_localization, latched)
        node.create_subscription(OccupancyGrid, 'nav/map_planning', self._on_grid, latched)
        self._localize = node.create_client(Trigger, 'nav/localize')
        self._blocked = Blocked()             # what the guard says is in his way
        self.on_blocked = None                # called with what to say about it
        node.create_subscription(String, 'nav/path_check', self._on_path_check, 10)

    def _on_path_check(self, msg):
        say = self._blocked.update(msg.data, time.monotonic())
        if say:
            self.node.get_logger().warn(f'nav: held back for a while ({msg.data})')
            if self.on_blocked is not None:
                self.on_blocked(say)

    def _on_info(self, msg):
        """RTAB-Map's per-update info. A restart (a gap, or node ids going
        back) forgets the match; a loop closure to the map is a match; so is a
        brand-new map (node ids from 1), which is its own map.

        Not nav/localization_pose: RTAB-Map publishes it on every update,
        matched or not. Not proximity links either: those are only searched
        near where RTAB-Map already thinks Alfie is, so they can't show that
        guess is right (one was accepted 130 deg off, 2026-12-11)."""
        now = time.monotonic()
        with self._lock:
            first = self._info_t is None
            restarted = (first or now - self._info_t > 15.0
                         or (self._ref_id is not None and msg.ref_id < self._ref_id))
            if restarted:
                self._localized = 0 < msg.ref_id <= FRESH_MAP_IDS
                if not first:
                    self._where = None        # its localizer started over too
                # (first: it is we who started. The localizer's latched word is
                # here already and it does not repeat it: dropping it left him
                # "lost" after every restart of the agent alone, 2026-12-21.)
            if msg.loop_closure_id > 0:
                self._localized = True
            self._info_t, self._ref_id = now, msg.ref_id

    def _on_localization(self, msg):
        try:
            state = json.loads(msg.data).get('state')
        except (ValueError, AttributeError):
            return
        with self._lock:
            self._where = state

    def _on_grid(self, msg):
        info = msg.info
        data = np.array(msg.data, np.int8)
        if data.size == info.width * info.height:
            self._grid = (data.reshape(info.height, info.width),
                          (info.origin.position.x, info.origin.position.y), info.resolution)

    def grid(self):
        """The planning map as (cells, origin, resolution), or None."""
        return self._grid

    def localized(self):
        """He knows where he is on the map: the localizer says so, or, when
        there is none (mapping mode, or it can't tell yet), RTAB-Map has
        matched what he sees to the map since it started."""
        with self._lock:
            if self._where == 'ok':
                return True
            return self._localized and self._where not in DOUBT

    def localizing(self):
        """The localizer is finding out where he is (it has the head), or was
        asked to a moment ago."""
        with self._lock:
            return self._where in LOOKING or time.monotonic() - self._asked_t < ASKED_S

    def localize(self):
        """Have the localizer find out where he is. False when there is none,
        or it can't start (no camera, no alfie_room): then looking round is up
        to us. Not having heard from it (None) is a reason to ask."""
        with self._lock:
            if self._where in LOOKING:
                return True
            if self._where not in ('ok', 'lost', None) or not self._localize.service_is_ready():
                return False
            self._asked_t = time.monotonic()
        self._localize.call_async(Trigger.Request())
        return True

    def room_here(self):
        """The drawn room he is in, or None (not in one, or not sure where)."""
        pose = self.pose() if self.localized() else None
        here = getattr(self.places, 'room_here', None)
        return here(pose[0], pose[1]) if pose is not None and here is not None else None

    def ready(self):
        if not self.client.server_is_ready():
            return ("Navigation isn't running. It starts with the bringup's "
                    "launch_nav:=true, on a map built beforehand.")
        if self.pose() is None:
            return "I don't know where I am on the map yet."
        return None

    def pose(self):
        """(x, y, yaw) of base_footprint in the map, or None."""
        try:
            tf = self.buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        t = tf.transform.translation
        return (t.x, t.y, _yaw(tf.transform.rotation))

    def to_map(self, frame, point, stamp):
        """A point in ``frame`` at ``stamp`` (rclpy Time) -> map (x, y), or None."""
        for when in (stamp, Time()):
            try:
                tf = self.buffer.lookup_transform(self.map_frame, frame, when)
                break
            except TransformException:
                tf = None
        if tf is None:
            return None
        r = _rotate(tf.transform.rotation, point)
        t = tf.transform.translation
        return (t.x + r[0], t.y + r[1])

    def _goal(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def go_nowait(self, x, y, yaw):
        """Send a goal without waiting (following someone): a new one replaces
        the last; stop() cancels it; follow_state() says how it ended. Runs
        FOLLOW_BT, so a goal that can't be planned fails instead of spinning."""
        with self._lock:
            self._seq += 1
            seq, self._state = self._seq, None
        if not self.client.server_is_ready():
            with self._lock:
                self._state = 'failed'
            return
        goal = self._goal(x, y, yaw)
        goal.behavior_tree = self.follow_bt
        self.node.get_logger().info(f'nav: follow goal ({x:.2f}, {y:.2f})')
        sent = self.client.send_goal_async(goal)

        def ended(fut, seq=seq):
            res = fut.result()
            status = res.status if res is not None else GoalStatus.STATUS_UNKNOWN
            with self._lock:
                # Still the latest goal, so not cancelled by stop() or replaced
                # by a newer one: a cancel here is someone else's.
                if seq == self._seq:
                    self._state = {GoalStatus.STATUS_SUCCEEDED: 'arrived',
                                   GoalStatus.STATUS_CANCELED: 'stopped'}.get(status, 'failed')

        def keep(fut, seq=seq):
            handle = fut.result()
            with self._lock:
                current = seq == self._seq
                stopped = self._stopped > seq and self._stopped == self._seq
                if current:
                    self._handle = handle
                    if handle is None or not handle.accepted:
                        self._state = 'failed'
            if handle is not None and handle.accepted:
                if current:
                    handle.get_result_async().add_done_callback(ended)
                elif stopped:       # stop() came before the navigator answered
                    handle.cancel_goal_async()
                # (a newer goal: the navigator preempts this one by itself)
        sent.add_done_callback(keep)

    def follow_state(self):
        """How the latest go_nowait goal ended: 'arrived', 'failed' (couldn't
        plan or drive there, or refused), 'stopped' (cancelled by someone
        else: the Map Editor's Stop, the guard), or None (still going, or
        stopped by stop())."""
        with self._lock:
            return self._state

    def yield_head(self):
        """Ask nav_head to leave the head to us for the next second (following:
        the eyes stay on the person, not on the path)."""
        self._yield.publish(Bool(data=True))

    def stop(self):
        with self._lock:
            self._seq += 1
            self._state, self._stopped = None, self._seq
            handle, self._handle = getattr(self, '_handle', None), None
        if handle is not None:
            handle.cancel_goal_async()

    def go(self, x, y, yaw, cancelled, near=None):
        """Drive to (x, y, yaw) on the map, for as long as he keeps getting
        closer (alfie_nav progress.py). Blocks the calling (task) thread.
        'arrived', 'cancelled' (by ``cancelled``), STOPPED, or why not.

        ``near`` (x, y): someone he is walking up to. Within NEAR_THEM_M of
        them, something close ahead (the guard's live depth) is their chair,
        their desk or themselves: he stops there, 'arrived', while he still has
        the room to turn round and leave."""
        if not self.client.wait_for_server(timeout_sec=2.0):
            return "navigation isn't running"
        goal = self._goal(x, y, yaw)
        self.node.get_logger().info(f'nav: goal ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg)')
        progress = Progress(time.monotonic())

        def feedback(msg):
            progress.update(msg.feedback.distance_remaining, time.monotonic())

        def give_up():
            if near is not None and self._blocked.close(time.monotonic()):
                at = self.pose()
                if at is not None and math.hypot(near[0] - at[0], near[1] - at[1]) < NEAR_THEM_M:
                    return CLOSE
            return "I got stuck and wasn't getting any closer" \
                if progress.stuck(time.monotonic()) else None

        why, res = self._run_action(
            self.client, goal, cancelled, feedback=feedback,
            give_up=give_up)
        if why == CLOSE:
            self.node.get_logger().info('nav: close enough to them, something is just ahead')
            return 'arrived'
        if why != 'failed':
            if why not in ('arrived', 'cancelled'):
                left = 'no path' if progress.best is None else f'{progress.best:.1f} m left'
                self.node.get_logger().warn(f'nav: gave up on ({x:.2f}, {y:.2f}), {left}: {why}')
            return why
        msg = getattr(res.result, 'error_msg', '') if res is not None else ''
        return ('the way was blocked, maybe a closed door, or I got stuck'
                + (f' ({msg})' if msg else ''))

    @staticmethod
    def _run_action(client, goal, cancelled, timeout_s=math.inf, feedback=None, give_up=None):
        """Send a goal and wait for its end: ('arrived' | 'cancelled' | 'failed'
        | why not, the result response or None). ``give_up()`` says why to
        stop waiting, or None."""
        sent = client.send_goal_async(goal, feedback_callback=feedback)

        def drop(fut):             # given up on before the server answered it
            handle = fut.result()
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
        deadline = time.monotonic() + 10.0
        while not sent.done():
            if cancelled() or time.monotonic() > deadline:
                why = 'cancelled' if cancelled() else 'the navigator did not answer'
                sent.add_done_callback(drop)
                return why, None
            time.sleep(0.05)
        handle = sent.result()
        if handle is None or not handle.accepted:
            return 'the navigator refused the goal', None
        result = handle.get_result_async()
        deadline = time.monotonic() + timeout_s
        while not result.done():
            why = 'cancelled' if cancelled() else \
                'it took too long' if time.monotonic() > deadline else give_up and give_up()
            if why:
                stop = handle.cancel_goal_async()
                end = time.monotonic() + 3.0
                while not stop.done() and time.monotonic() < end:
                    time.sleep(0.05)
                return why, None
            time.sleep(0.1)
        res = result.result()
        status = res.status if res is not None else GoalStatus.STATUS_UNKNOWN
        if status == GoalStatus.STATUS_SUCCEEDED:
            return 'arrived', res
        if status == GoalStatus.STATUS_CANCELED:
            return STOPPED, res
        return 'failed', res

    # --- small moves: no map, no planning ---------------------------------------------

    def can_nudge(self):
        """None, or why small moves can't run."""
        if all(c.server_is_ready() for c in self._moves.values()):
            return None
        return "Navigation isn't running, and I need it to move even a little."

    def nudge(self, kind, amount, cancelled):
        """Move 'back' / 'forward' by metres, or 'turn' by radians (CCW+), in a
        straight line from where he stands. Blocks the calling (task) thread.

        alfie_nav's guard lets him drive only where the head has just looked,
        so look that way first. Returns ('arrived' | 'cancelled' | why, how far
        he got)."""
        client = self._moves[kind]
        moved = [0.0]
        if kind == 'turn':
            goal, speed = Spin.Goal(), TURN_RPS
            goal.target_yaw = float(amount)

            def feedback(msg):
                moved[0] = abs(msg.feedback.angular_distance_traveled)
        else:
            goal = BackUp.Goal() if kind == 'back' else DriveOnHeading.Goal()
            speed = BACK_MPS if kind == 'back' else FORWARD_MPS
            goal.target.x, goal.speed = abs(float(amount)), speed

            def feedback(msg):
                moved[0] = abs(msg.feedback.distance_traveled)
        allowed = 2.0 * abs(amount) / speed + NUDGE_SLACK_S
        goal.time_allowance = Duration(seconds=allowed).to_msg()
        self.node.get_logger().info(f'nav: {kind} {amount:+.2f}')
        why, res = self._run_action(client, goal, cancelled, allowed + 2.0, feedback)
        if why == 'failed':
            code = getattr(res.result, 'error_code', 0) if res is not None else 0
            self.node.get_logger().warn(
                f'nav: {kind} failed, code {code} {getattr(res.result, "error_msg", "")}')
            why = "something is in the way" if code in COLLISION else \
                "something is close by, or I couldn't see the floor well enough"
        return why, moved[0]


class Eyes:
    """Faces and dogs in view, for errands, and last-seen bookkeeping.

    ``list_faces()`` / ``list_pets()`` return ``{name: samples}`` (or an error
    dict), as the people tools' backend; ``head_yaw()`` the current servo yaw.
    """

    def __init__(self, node, nav, list_faces, list_pets, head_yaw):
        self.node, self.nav = node, nav
        self._list_faces, self._list_pets = list_faces, list_pets
        self._head_yaw = head_yaw
        self._lock = threading.Lock()
        self.on_named = None                   # (name, kind) -> None, for watches
        self.on_bodies = None                  # ([body dict]) -> None, for senses
        self._pointed = None                   # (wall t, x, y, name) on the map
        self._sightings = deque(maxlen=400)
        self._depth = deque(maxlen=6)          # (stamp s, HxW float32, frame_id)
        self._info = None                      # (fx, fy, cx, cy, w, h)
        self._depth_sub = self._info_sub = None
        # Depth runs slowly while nobody needs it (alfie_bringup gpu_mode). An
        # errand that looks for someone does, from start() to stop(): said at
        # once and repeated, as gpu_mode forgets it after 3 s.
        self._looking = node.create_publisher(Bool, 'gpu/looking', 5)
        node.create_timer(1.0, self._still_looking)
        node.create_subscription(Faces, 'faces', self._on_faces, qos_profile_sensor_data)
        node.create_subscription(Pets, 'pets', self._on_pets, qos_profile_sensor_data)
        node.create_subscription(Bodies, 'bodies', self._on_bodies, qos_profile_sensor_data)

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    # --- names ----------------------------------------------------------------------

    def known(self, name):
        """(canonical name, 'person' | 'pet') of an enrolled face or dog, or None."""
        names = {}
        for kind, lister in (('person', self._list_faces), ('pet', self._list_pets)):
            try:
                listed = lister() or {}
            except Exception:   # noqa: BLE001 - a missing service just means none
                listed = {}
            if isinstance(listed, dict) and 'error' not in listed:
                for n in listed:
                    names.setdefault(n, (n, kind))
        return match_name(name, names)

    # --- sightings ------------------------------------------------------------------

    def _add(self, stamp, items, kind):
        yaw = self._head_yaw()
        t = stamp.sec + stamp.nanosec * 1e-9
        got = [Sighting(name=i.name, kind=kind,
                        box=(float(i.x0), float(i.y0), float(i.x1), float(i.y1)),
                        stamp=t, head_yaw=float(yaw) if yaw is not None else 0.0,
                        extra={'track': int(i.track_id)})
               for i in items if i.name or i.score >= MIN_SCORE]
        with self._lock:
            self._sightings.extend(got)
        named = [s.name for s in got if s.name]
        if named and self.on_named is not None:
            for s in got:
                if s.name:
                    self.on_named(s.name, s.kind)
        if named and self.nav.localized():
            pose = self.nav.pose()
            if pose is not None:
                for n in named:
                    self.nav.places.saw(n, pose[0], pose[1])

    def _on_faces(self, msg):
        if msg.faces:
            self._add(msg.header.stamp, msg.faces, 'person')

    def _on_pets(self, msg):
        if msg.pets:
            self._add(msg.header.stamp, msg.pets, 'pet')

    def _on_bodies(self, msg):
        """Whole bodies (alfie_senses body_node): sightings of kind 'body' that
        carry their map position, plus gestures for senses."""
        yaw = self._head_yaw()
        yaw = float(yaw) if yaw is not None else 0.0
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        got, gest = [], []
        for b in msg.bodies:
            box = (float(b.x0), float(b.y0), float(b.x1), float(b.y1))
            extra = {'track': ('body', int(b.track_id))}
            if b.has_position and b.frame_id == 'map':
                extra['xy'] = (float(b.x), float(b.y))
            if b.point_valid and b.frame_id == 'map' and b.pointing:
                self._pointed = (time.time(), float(b.point_x), float(b.point_y), b.name)
            got.append(Sighting(name=b.name, kind='body', box=box, stamp=t, head_yaw=yaw,
                                extra=extra))
            cx = (box[0] + box[2]) / 2.0
            bearing_deg, _ = hm.image_offset_to_angles(cx, 0.5, WIDE_HFOV_DEG)
            gest.append({'track': int(b.track_id), 'name': b.name, 'waving': b.waving,
                         'lying': b.lying, 'pointing': b.pointing,
                         'bearing': math.radians(bearing_deg) + hm.YAW_SIGN * yaw})
        with self._lock:
            self._sightings.extend(got)
        if self.on_bodies is not None:
            self.on_bodies(gest)

    def pointed(self, max_age_s=20.0):
        """(x, y, name) on the map someone pointed at lately, or None."""
        p = self._pointed
        if p is None or time.time() - p[0] > max_age_s:
            return None
        return p[1], p[2], p[3]

    def detections(self, since):
        with self._lock:
            return [s for s in self._sightings if s.stamp >= since]

    # --- depth while looking ----------------------------------------------------------

    def _still_looking(self):
        if self._depth_sub is not None:
            self._looking.publish(Bool(data=True))

    def start(self):
        self._looking.publish(Bool(data=True))
        if self._depth_sub is None:
            self._info_sub = self.node.create_subscription(
                CameraInfo, '/alfie/depth/left/camera_info_resize', self._on_info,
                qos_profile_sensor_data)
            self._depth_sub = self.node.create_subscription(
                Image, '/alfie/depth/depth', self._on_depth,
                # Reliable: best-effort loses most 2.2 MB depth frames between processes.
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))

    def stop(self):
        for sub in (self._depth_sub, self._info_sub):
            if sub is not None:
                self.node.destroy_subscription(sub)
        self._depth_sub = self._info_sub = None
        self._looking.publish(Bool(data=False))
        with self._lock:
            self._depth.clear()

    def _on_info(self, msg):
        with self._lock:
            self._info = (msg.k[0], msg.k[4], msg.k[2], msg.k[5], msg.width, msg.height)

    def _on_depth(self, msg):
        if msg.encoding != '32FC1':
            return
        img = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self._lock:
            self._depth.append((t, img, msg.header.frame_id))

    def locate(self, s):
        """Map (x, y) of a sighting: depth at its box, else GUESS_M along its
        bearing. None when depth shows the box is no face or dog (wrong size)."""
        with self._lock:
            frames, info = list(self._depth), self._info
        if s.extra.get('xy') is not None:          # a body: body_node measured it
            return s.extra['xy']
        cx, cy = (s.box[0] + s.box[2]) / 2.0, (s.box[1] + s.box[3]) / 2.0
        if frames and info is not None:
            t, img, frame = min(frames, key=lambda f: abs(f[0] - s.stamp))
            if abs(t - s.stamp) <= DEPTH_MATCH_S:
                got = self._depth_point(img, frame, t, info, s.box, cx, cy)
                if got is not None:
                    xy, width_m = got
                    lo, hi = PLAUSIBLE_WIDTH_M.get(s.kind, (0.0, math.inf))
                    if not lo <= width_m <= hi:
                        return None        # not a real face / dog
                    return xy
        robot = self.nav.pose()
        if robot is None:
            return None
        bearing_deg, _ = hm.image_offset_to_angles(cx, cy, WIDE_HFOV_DEG)
        heading = robot[2] + hm.YAW_SIGN * s.head_yaw + math.radians(bearing_deg)
        return (robot[0] + GUESS_M * math.cos(heading), robot[1] + GUESS_M * math.sin(heading))

    def _depth_point(self, img, frame, t, info, box, cx, cy):
        fx, fy, px, py, w, h = info
        h, w = img.shape
        bw, bh = (box[2] - box[0]) * w, (box[3] - box[1]) * h
        u, v = cx * w, cy * h
        u0, u1 = int(max(0, u - bw / 4)), int(min(w, u + bw / 4 + 1))
        v0, v1 = int(max(0, v - bh / 4)), int(min(h, v + bh / 4 + 1))
        patch = img[v0:v1, u0:u1]
        vals = patch[np.isfinite(patch) & (patch > 0.3) & (patch < 8.0)]
        if vals.size < 5:
            return None
        z = float(np.median(vals))
        point = ((u - px) / fx * z, (v - py) / fy * z, z)
        sec = int(t)
        xy = self.nav.to_map(frame, point, Time(seconds=sec, nanoseconds=int((t - sec) * 1e9)))
        return None if xy is None else (xy, bw / fx * z)
