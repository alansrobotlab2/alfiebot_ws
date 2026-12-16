#!/usr/bin/env python3
"""
localizer: does Alfie know where he is? Checked when nav starts and when he has
been carried, with the room camera's help.

RTAB-Map localizes by feature matches: exact, but with the head still it can go
minutes without one, it keeps him where he was picked up when he is carried
(the wheels never turned), and it looks for him near where it thinks he is.
alfie_room can tell roughly where a picture was taken from the views the map
was built from (map_views.py): to about a metre, from a few views, anywhere on
the map. So the camera says where to look and RTAB-Map settles it:

  1. When: at the start (the guard has put him back where he stood, which is
     wrong if he was moved while nav was down), when he has been moved (the
     gyro feels him turn or tilt with the wheels still, then rest), and when
     asked (``localize``).
  2. One look: if the view fits the pose he has, that is that (right poses
     pass 70 % of the time, wrong ones 2 to 6 %). Nothing moves.
  3. Otherwise he looks all the way round. If the views agree on the pose he
     has, it was right. If they agree on another, RTAB-Map is started there
     (the guard's ``put_at``) and he keeps looking until RTAB-Map has matched
     something near it. Only then does he know where he is.

While it is in doubt the agent starts no errand that needs the map, and the Map
Editor sends him nowhere. It never moves the base.

  localization   latched std_msgs/String, JSON: {"state", "by", "why", "room",
                 "pose"}; states:
      starting   nothing checked yet (waiting for the camera, TF, alfie_room)
      moved      someone is carrying him (Nav2's goals are cancelled)
      checking   comparing a look with the map
      looking    looking round (mux source "nav" has the head)
      ok         ``by`` glance | look-around | rtabmap
      lost       ``why``; a later RTAB-Map match can still settle it
  localize       std_srvs/Trigger: check now

Nothing is done while a GR00T policy runs (the GPU and the head are its), a
Nav2 goal runs (nav_head has the head) or the e-stop is latched (the head is
limp). Runs inside nav_helpers, in localization mode only: while a map is being
made there is nothing to compare with. The procedure has its own thread; the
guard's velocity gate shares the executor and must never wait for it.
"""
import json
import threading
import time

import requests
from action_msgs.msg import GoalStatus, GoalStatusArray
from alfie_msgs.msg import HeadCmd, HeadState, ServoCmd
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rtabmap_msgs.msg import Info
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import TransformException

from alfie_nav import localizer as lo
from alfie_nav.guard_node import _pose2d, _where, on_map, relative
from alfie_nav.rooms import RoomStore, map_path, room_at

ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
RECHECK_S = 10.0     # lost: a match is looked into at most this often


class Interrupted(Exception):
    """Something else needs the head, he was moved again, or nav is stopping."""


class Localizer(Node):
    def __init__(self, guard):
        super().__init__('localizer')
        p = self.declare_parameter
        self.enabled = bool(p('localize', False).value)      # nav.launch.py: localization mode
        self.map_name = str(p('map', 'home').value)
        self.look_round = bool(p('look_around', True).value)
        self.room_url = str(p('room_url', 'http://localhost:8182').value).rstrip('/')
        self.base = p('base_frame', 'base_footprint').value
        self.view = p('view_frame', 'view_footprint').value
        self.odom = p('odom_frame', 'odom').value
        self.head_speed = float(p('head_speed', 1.5).value)
        self.stop_timeout = float(p('stop_timeout_s', 4.0).value)
        self.passes = int(p('look_passes', 3).value)
        self.guard, self.buffer = guard, guard.buffer
        self.rooms = RoomStore(map_path(self.map_name))

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, 'localization', latched)
        self.state, self.why = 'off', ''
        self.proposal = None            # map -> odom by the camera, not yet confirmed
        self._said = None
        if not self.enabled:
            self._set('off', why='mapping: no fixed map to find him on')
            return

        self.head = None
        self.head_target = None
        self.groot = self.estop = False
        self.goals = {}
        self.matched = 0.0              # when RTAB-Map last matched a view (monotonic)
        self.rechecked = 0.0
        self.updates = 0                # RTAB-Map updates so far
        self.detector = lo.MovedDetector()
        self._wake = threading.Condition()
        self._asked = 'nav started'
        self._stop = threading.Event()

        fast = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        imu_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Imu, '/alfie/imu', self._on_imu, imu_qos)
        self.create_subscription(Odometry, '/alfie/low/odom_cov', self._on_wheels, fast)
        self.create_subscription(HeadState, '/alfie/low/headstate', self._on_head, fast)
        self.create_subscription(Info, 'info', self._on_info, 10)
        self.create_subscription(String, '/alfie/groot_client/status', self._on_groot, fast)
        self.create_subscription(Bool, '/alfie/estop_state',
                                 lambda m: setattr(self, 'estop', bool(m.data)), latched)
        for action in ('navigate_to_pose', 'navigate_through_poses'):
            self.create_subscription(
                GoalStatusArray, f'{action}/_action/status',
                lambda m, a=action: self.goals.__setitem__(
                    a, any(s.status in ACTIVE for s in m.status_list)), 10)
        self.head_pub = self.create_publisher(HeadCmd, '/alfie/cmd/head/nav', fast)
        self.create_service(Trigger, 'localize', self._on_localize)
        self.create_timer(0.05, self._publish_head)
        self.create_timer(0.1, self._check_moved)
        self._set('starting')
        self.thread = threading.Thread(target=self._run, name='localizer', daemon=True)
        self.thread.start()

    # --- what others see --------------------------------------------------------------

    def why_not_go(self):
        """Why he should not be sent to a place on the map now, or None."""
        return {'starting': "he hasn't checked where he is yet",
                'moved': 'he is being carried',
                'checking': 'he is checking where he is',
                'looking': 'he is looking round to see where he is',
                'lost': f"he doesn't know where he is ({self.why})"}.get(self.state)

    def _set(self, state, by=None, why=''):
        self.state, self.why = state, why
        pose = self._base_pose()
        out = {'state': state, 'by': by, 'why': why, 'room': None, 'pose': None}
        if pose is not None:
            out['pose'] = [round(v, 3) for v in pose]
            if state == 'ok':
                out['room'] = room_at(self.rooms.rooms(), pose[0], pose[1])
        self.state_pub.publish(String(data=json.dumps(out)))
        said = (state, by, why)
        if said != self._said:
            self._said = said
            where = f' at {_where(pose)}' if pose is not None and state in ('ok', 'lost') else ''
            room = f' in the {out["room"]}' if out['room'] else ''
            text = (f'localizer: {state}{room}{where}' + (f', by {by}' if by else '')
                    + (f' ({why})' if why else ''))
            if state == 'lost':
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)

    # --- inputs (executor) --------------------------------------------------------------

    def _on_imu(self, m):
        w = m.angular_velocity
        self.detector.imu(time.monotonic(), w.x, w.y, w.z)

    def _on_wheels(self, m):
        v = m.twist.twist
        self.detector.wheels(time.monotonic(), v.linear.x, v.linear.y, v.angular.z)

    def _on_head(self, m):
        self.head = (m.servos[0].current_location, m.servos[1].current_location)

    def _on_groot(self, m):
        try:
            st = json.loads(m.data or '{}')
        except ValueError:
            return
        self.groot = bool(st.get('active')) or st.get('state') in ('ACTIVE', 'CONNECTING')

    def _on_info(self, m):
        self.updates += 1
        if m.loop_closure_id > 0 or m.proximity_detection_id > 0:
            now = time.monotonic()
            self.matched = now
            # Worth a look only if it says something new: a match found all over
            # the map, or one where the camera put him. One found near the pose
            # he already has proves nothing, and asking again and again would
            # in the end get a yes for a wrong pose.
            if self.state == 'lost' and now - self.rechecked > RECHECK_S and (
                    m.loop_closure_id > 0 or self.proposal is not None):
                self.rechecked = now
                self._ask('RTAB-Map matched a view')

    def check_now(self):
        """Someone wants to know (the Map Editor). ValueError when it can't."""
        if not self.enabled:
            raise ValueError('a map is being made: there is none to find him on yet')
        self._ask('asked')

    def _on_localize(self, req, resp):
        self._ask('asked')
        resp.success, resp.message = True, f'{self.state}; checking, see nav/localization'
        return resp

    def _check_moved(self):
        got = self.detector.update(time.monotonic())
        if got == 'moved':
            self.proposal = None
            self._set('moved', why='turned or tilted with the wheels still')
            if any(self.goals.values()):
                self.guard._cancel_goals('picked up')
        elif got == 'settled':
            self._ask('he was moved')

    def _publish_head(self):
        target = self.head_target
        if target is None:
            return
        cmd = HeadCmd()
        for i, v in enumerate((target, 0.0, 0.0)):
            s = ServoCmd()
            s.enabled = True
            s.target_location = float(v)
            s.target_speed = self.head_speed
            s.target_acceleration = 4.0
            s.target_torque = 0.0
            cmd.servos[i] = s
        cmd.eye_pwm = [0, 0]
        self.head_pub.publish(cmd)

    # --- helpers (thread) ---------------------------------------------------------------

    def _ask(self, why):
        with self._wake:
            self._asked = why
            self._wake.notify_all()

    def _busy(self):
        if self.groot:
            return 'a GR00T task is running'
        if any(self.goals.values()):
            return 'he is driving somewhere'
        if self.estop:
            return 'the e-stop is on'
        return None

    def _sleep(self, seconds):
        """Wait, unless there is a reason to stop."""
        end = time.monotonic() + seconds
        while True:
            if self._stop.is_set() or self.detector.moving or self._busy():
                raise Interrupted()
            left = end - time.monotonic()
            if left <= 0:
                return
            time.sleep(min(0.05, left))

    def _pose(self, parent, child, stamp_ns=None):
        """(x, y, yaw) from TF (at a frame's stamp when given), or None."""
        when = Time() if stamp_ns is None else Time(nanoseconds=stamp_ns)
        try:
            return _pose2d(self.buffer.lookup_transform(
                parent, child, when, timeout=Duration(seconds=0.0 if stamp_ns is None else 0.3)))
        except TransformException:
            return None

    def _base_pose(self):
        return self._pose('map', self.base)

    def _room(self, path, body):
        """POST to alfie_room; its reply ({"error": ...} when it can't answer)."""
        try:
            data = requests.post(self.room_url + path, json=body, timeout=(3, 20)).json()
            return data if isinstance(data, dict) else {'error': 'a reply that is no object'}
        except (requests.RequestException, ValueError) as e:
            return {'error': f'room recognition is unavailable ({type(e).__name__})'}

    # --- the procedure (thread) ---------------------------------------------------------

    def _run(self):
        while not self._stop.is_set():
            with self._wake:
                while self._asked is None and not self._stop.is_set():
                    self._wake.wait(1.0)
                why, self._asked = self._asked, None
            if self._stop.is_set():
                return
            try:
                self._find_out(why)
            except Interrupted:
                with self._wake:
                    if self._asked is None and not self.detector.moving:
                        self._asked = why       # again, once whatever it was is over
            except Exception as e:   # noqa: BLE001 - a thread that dies tells nobody
                self.get_logger().error(f'localizer: failed ({type(e).__name__}: {e})')
                self._set('lost', why='the check failed')
            finally:
                self.head_target = None         # the mux hands the head back

    def _wait_ready(self):
        """Until there is something to compare and nothing in the way."""
        while True:
            waiting = self._busy() or (
                'the guard is putting him back' if self.guard.restoring() else None) or (
                'no position from RTAB-Map yet' if self._base_pose() is None else None)
            view = None
            if waiting is None:
                view = self._room('/view', {})
                waiting = view.get('error')
            if waiting is None:
                return view
            self.get_logger().info(f'localizer: waiting ({waiting})', throttle_duration_sec=30.0)
            end = time.monotonic() + 2.0
            while time.monotonic() < end:
                if self._stop.is_set() or self.detector.moving:
                    raise Interrupted()
                time.sleep(0.05)

    def _find_out(self, why):
        if self.state != 'starting':
            self._set('checking', why=why)
        view = self._wait_ready()
        self._set('checking', why=why)
        if self._confirmed():
            return
        if self._glance(view):
            self.proposal = None
            self._set('ok', by='glance')
            return
        if why.startswith('RTAB-Map'):      # its match does not fit what he sees
            self._set('lost', why="RTAB-Map's match doesn't look right")
            return
        if not self.look_round:
            self._set('lost', why="what he sees doesn't fit the pose he has")
            return
        self._look_round()

    def _glance(self, view):
        """Does one view fit the pose he has?"""
        pose = self._pose('map', self.view, view['stamp_ns'])
        if pose is None:
            return False
        got = self._room('/check', {'view': view['view'], 'pose': pose})
        self.get_logger().info(
            f'localizer: a look from {_where(pose)} '
            + (got['error'] if 'error' in got else
               f'{"fits" if got["agrees"] else "does not settle it"} (similarity there '
               f'{got["here"]}, best {got["similarity"]} at {_where(got["best"])})'))
        return bool(got.get('agrees'))

    def _confirmed(self, since=0.0):
        """Has RTAB-Map matched something near where the camera put him? Says ok
        if so."""
        fix = self.proposal
        if fix is None or self.matched <= since or self.guard.restoring():
            return False
        pose, odom_pose = self._base_pose(), self._pose(self.odom, self.base)
        if pose is None or odom_pose is None:
            return False
        if not lo.same_place(pose, on_map(fix, odom_pose), lo.CONFIRM_M, lo.CONFIRM_RAD):
            return False
        self.proposal = None
        self._set('ok', by='rtabmap')
        return True

    def _turn_head(self, yaw):
        """Head to ``yaw``; False if it did not get there."""
        self.head_target = yaw
        end, since = time.monotonic() + self.stop_timeout, None
        while time.monotonic() < end:
            h = self.head
            if h is not None and abs(h[0] - yaw) < 0.05 and abs(h[1]) < 0.08:
                since = since or time.monotonic()
                if time.monotonic() - since >= 0.15:
                    return True
            else:
                since = None
            self._sleep(0.03)
        return False

    def _look_round(self):
        self._set('looking', why='a look ahead did not settle it')
        views, start, put_t, stuck = [], None, None, 0
        stops = lo.sweep_stops()
        for round_ in range(self.passes):
            for k, yaw in enumerate(stops):
                if not self._turn_head(yaw):
                    stuck += 1
                    if stuck >= 3:
                        self._set('lost', why="he can't turn his head to look round")
                        return
                    continue
                if put_t is None:
                    got = self._room('/view', {})
                    seen = None if 'error' in got else \
                        self._pose(self.odom, self.view, got['stamp_ns'])
                    if seen is not None:
                        # Seen from where the base stood at the first view, by
                        # odometry: the body may turn meanwhile.
                        start = start or self._pose(self.odom, self.base, got['stamp_ns'])
                        if start is not None:
                            views.append({'view': got['view'], 'from_base': relative(start, seen)})
                    put_t = self._decide(views, start, last=k == len(stops) - 1)
                    if put_t == 'done':
                        return
                else:
                    # RTAB-Map looks once a second: hold still for two.
                    seen_by = self.updates + 2
                    end = time.monotonic() + 3.0
                    while self.updates < seen_by and time.monotonic() < end:
                        self._sleep(0.05)
                    if self._confirmed(since=put_t):
                        return
            if put_t is None:
                self._set('lost', why="he looked round and can't tell where this is")
                return
        self._set('lost', why="RTAB-Map can't confirm where the camera says he is")

    def _decide(self, views, start, last):
        """After each view: None (look on), 'done' (he is where he thought), or
        when RTAB-Map was told to start somewhere else."""
        if len(views) < lo.MIN_VIEWS:
            return None
        fix = self._room('/locate', {'views': views})
        if 'error' in fix or not lo.believe(fix, len(views), last):
            return None
        here = self._pose(self.odom, self.base)
        pose = self._base_pose()
        if here is None or pose is None:
            return None
        by_camera = on_map(lo.correction(fix['pose'], start), here)
        self.get_logger().info(
            f'localizer: {len(views)} views put him at {_where(by_camera)} (lead {fix["lead"]}); '
            f'RTAB-Map has him at {_where(pose)}')
        if lo.same_place(by_camera, pose):
            self.proposal = None
            self._set('ok', by='look-around')
            return 'done'
        self.proposal = lo.correction(fix['pose'], start)
        self.guard.put_at(by_camera, lo.PUT_OK_M, lo.PUT_OK_RAD)
        return time.monotonic()

    def destroy_node(self):
        if self.enabled:
            self._stop.set()
            with self._wake:
                self._wake.notify_all()
            self.thread.join(timeout=2.0)
        super().destroy_node()

