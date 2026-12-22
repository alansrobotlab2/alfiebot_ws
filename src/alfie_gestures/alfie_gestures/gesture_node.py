"""
gesture_node — Alfie's expressive gestures and idle arm postures.

Plays clips from the gesture library (clips/*.yaml, authored in the gesture
editor) through the command_mux as source ``gesture``, and keeps the arms in a
rest posture (folded or hanging) when nothing else uses them. Runs in the
``hw`` service group, so an agent or LLM restart can't leave an arm raised.

Asking for a gesture
  gesture/play (String, JSON {"id", "name", "mirror", "speed", "amplitude",
        "origin"}) -> gesture/result (String, JSON {"id", "ok", "message",
        "duration", "play_id"}): a clip by name ("wave"), mirrored, faster or
        slower; "rest:folded" / "rest:hanging" for a posture; "stop" to send
        what plays home. ``duration`` is seconds until the arms are back at
        rest. (JSON topics rather than a service so alfie_msgs, loaded by every
        running node, needn't be rebuilt.)
  gesture/cue (String, JSON {"turn", "text", "gesture" | "style"})
        play when TTS starts saying ``text`` (it publishes tts/clause_start):
        the agent's <g:NAME> reply markers and the reply's voice style
        (``style_gestures`` maps a style to a clip, at most once per
        ``style_cooldown_s``). Pending cues are dropped on a barge-in.
  gesture/stop (Empty)
        send everything home now (the voice stop).

What it refuses: anything while the e-stop is latched or a GR00T task runs;
a clip whose tracks a higher source is driving (VR, servotool, the editor, an
item held after a task, Nav2 looking ahead); a clip with arms while the base
is moving or a Nav2 goal runs (unless the clip says ``while_driving``); a clip
that would collide or reach below the floor from where the robot is now.

Postures (config/postures.yaml)
  * Settling: an arm is only let go of at a rest posture, where it stays with
    the torque off.
  * Idle postures (``idle_postures_enabled``): ``active_posture`` while people
    are around (speech heard or spoken in the last ``quiet_after_s``),
    ``quiet_posture`` after that and from the start; both hanging. Folded is
    not reliably limp-stable: on 2026-12-21 the arms sagged and were folded
    again over and over. It is what is left when the back is too low to hang
    (with the back watch's margin, so the two can't take turns). Changed only when the arms are free, have
    been for ``idle_holdoff_s``, and the robot is not driving and has had no
    Nav2 goal for ``idle_holdoff_s``.
  * Nav posture (``nav_posture``, hanging): while a Nav2 goal runs
    (navigate_to_pose / navigate_through_poses), free arms go there (the
    ``rest_<posture>`` clip, played while driving) and stay. Folded forearms
    reach ~0.23 m past the footprint Nav2 plans with and into the camera's
    view of the floor ahead, and folded is not limp-stable under the base's
    stops: the arms folded at every stall of a goal (nav's commands quiet
    1.5 s looked like parked), the guard read them as an obstacle and held
    him, and they sagged and folded again (2026-12-14).
  * Catch: when a source in ``catch_sources`` (VR, a held item, GR00T) lets go
    of an arm that is still torqued away from a posture, the arm is taken
    within a few hundred ms and settled to the nearest posture instead of
    falling when the board's watchdog drops its torque.
  * Back watch: hanging arms need the back above the posture's minimum (from
    the meshes: hands clear of the wheels and the floor). If the back heads
    below it while an arm hangs and the arms are free, the arm is folded. A
    fold that would collide is retried every tick but logged once. While the
    back reports itself uncalibrated (a board reboot: it reads 0 m wherever
    it is) the back watch, back rest and idle postures all wait.
  * Rest clips: idle posture changes and rest:<posture> play the clip
    ``rest_<posture>`` (authored in the editor like any gesture); the catch
    and the back watch, which can't wait, move straight there.

Back rest (``back_rest_enabled``, ``back_rest`` 0.34 m = robot_init's
back_height): clips are authored at the rest height. While a higher source
drives the back (a task, VR, servotool, the editor, a held item) the back is
left alone and a gesture plays from where it is, if that's collision-free.
Once nothing has driven it for ``idle_holdoff_s`` the back goes back to rest;
a gesture asked for before then takes the back to rest in its lead-in (the
back is slow: ~1 s per 4 cm) and leaves it there.

Status: gesture/status (String, JSON, latched): what plays, each arm's
posture, and the last thing refused.
"""
import ast
import copy
import json
import re
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String
from geometry_msgs.msg import Twist
from action_msgs.msg import GoalStatus, GoalStatusArray

from alfie_msgs.msg import RobotLowState, Speaking

from alfie_gestures import clip as C
from alfie_gestures import model as M
from alfie_gestures import trajectory as T
from alfie_gestures.geometry import Collider
from alfie_gestures.library import Library
from alfie_gestures.performer import Performer, SourceWatch

# Higher-priority mux sources per track (command_mux.yaml): while one of
# these publishes, the gesture node keeps off that track.
HIGHER = {
    'left_arm': ['init', 'tool', 'editor', 'vr', 'hold', 'groot'],
    'right_arm': ['init', 'tool', 'editor', 'vr', 'hold', 'groot'],
    'head': ['init', 'tool', 'editor', 'vr', 'groot', 'nav'],
    'back': ['init', 'tool', 'editor', 'vr', 'hold', 'groot'],
    'eyes': ['tool', 'editor', 'joy'],
}
DRIVERS = ('nav', 'joy', 'vr', 'groot')
BUSY_WITHIN_S = 0.6        # a higher source that published this recently owns its track
CATCH_GONE_S = 0.25        # a catch source this quiet has let go
DRIVING_HOLDOFF_S = 1.5
NAV_ACTIONS = ('navigate_to_pose', 'navigate_through_poses')
NAV_ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
              GoalStatus.STATUS_CANCELING)
# A goal Nav2 still lists as active counts only while nav's base commands keep
# coming (the guard publishes them throughout a goal, zeros while it holds):
# a Nav2 that died mid-goal never sends the status that ends it.
NAV_STALE_S = 30.0
CUE_TTL_S = 30.0
_TAG = re.compile(r'<[^<>]{1,40}>')


def goal_active(status_list):
    """True when a GoalStatusArray's list has a goal that is still running."""
    return any(s.status in NAV_ACTIVE for s in status_list)


def _norm_text(s):
    return ' '.join(_TAG.sub(' ', s or '').lower().split())


class GestureNode(Node):

    def __init__(self):
        super().__init__('gesture_node')
        g = self.declare_parameter
        g('rate_hz', 50.0)
        g('clips_dir', '')
        g('verbose', False)
        g('arm_torque', 600.0)
        g('gripper_torque', 200.0)
        g('head_torque', 500.0)
        g('rest_hold_s', 0.4)
        # Collisions are tested at every 2nd command (0.04 s, as the editor's
        # preview does): a plan takes 20-60 ms. Every 5th missed brief grazes.
        g('check_stride', 2)
        g('idle_postures_enabled', True)
        g('active_posture', 'hanging')
        g('quiet_posture', 'hanging')     # folded sags once the torque is off
        g('quiet_after_s', 900.0)
        g('idle_holdoff_s', 60.0)
        g('catch_sources', ['hold', 'vr', 'groot'])
        g('nav_posture', 'hanging')          # '' leaves the arms alone during goals
        g('back_watch_margin', 0.03)
        g('back_rest_enabled', True)
        g('back_rest', 0.34)
        g('back_rest_tol', 0.004)   # < a clip's 0.01 m back offset (robot_init settles to 0.005)
        g('style_gestures', ['sad:sigh'])
        g('style_cooldown_s', 300.0)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.verbose = bool(p('verbose'))
        self.idle_enabled = bool(p('idle_postures_enabled'))
        self.active_posture = str(p('active_posture'))
        self.quiet_posture = str(p('quiet_posture'))
        self.quiet_after = float(p('quiet_after_s'))
        self.idle_holdoff = float(p('idle_holdoff_s'))
        self.catch_sources = list(p('catch_sources'))
        self.nav_posture = str(p('nav_posture'))
        self.back_margin = float(p('back_watch_margin'))
        self.back_rest_enabled = bool(p('back_rest_enabled'))
        self.back_rest = float(p('back_rest'))
        self.back_rest_tol = float(p('back_rest_tol'))
        self.style_map = {}
        for item in p('style_gestures'):
            if ':' in item:
                k, v = item.split(':', 1)
                if v.strip():
                    self.style_map[k.strip().lower()] = v.strip()
        self.style_cooldown = float(p('style_cooldown_s'))

        self.robot = M.Robot()
        base_post = T.Postures()
        safe = [dict({a: base_post.poses[n][a][None] for a in M.ARMS},
                     back=np.array([[0.34]])) for n in base_post.names()]
        self.collider = Collider(self.robot, safe_poses=safe)
        self.postures = T.Postures(collider=self.collider)
        for name in (self.active_posture, self.quiet_posture) + \
                ((self.nav_posture,) if self.nav_posture else ()):
            if name not in self.postures.poses:
                raise ValueError(f'unknown posture {name!r} (postures: {self.postures.names()})')
        self.library = Library(p('clips_dir') or None)

        self.perf = Performer(self, 'gesture', self.robot, self.postures, self.collider,
                              arm_torque=float(p('arm_torque')),
                              gripper_torque=float(p('gripper_torque')),
                              head_torque=float(p('head_torque')),
                              rest_hold_s=float(p('rest_hold_s')),
                              check_stride=int(p('check_stride')))
        self._lock = threading.RLock()

        be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        self.watch = SourceWatch(self, HIGHER, be)
        self.estopped = False
        self.groot_active = False
        self.groot_seen = 0.0
        self.driving_until = 0.0
        self.nav_goals = {a: False for a in NAV_ACTIONS}
        self.nav_seen = 0.0        # last base command from nav (any, zeros too)
        self.nav_until = 0.0       # idle postures wait until then after a goal
        self.nav_retry_at = 0.0
        # Quiet until someone speaks
        self.last_activity = -1e9
        self.editor_alive = 0.0
        self.pending = []          # cues: dicts with 'text', 'gesture', 'turn', 't'
        self.style_last = {}
        self.refused = None
        self.arm_free_since = {a: time.monotonic() for a in M.ARMS}
        self.catch_armed = {a: None for a in M.ARMS}   # source that held the arm
        self.idle_retry_at = 0.0
        self.back_uncalibrated = False
        self.back_watch_why = None    # last reason the back watch couldn't fold (logged once)

        self.create_subscription(RobotLowState, 'robotlowstate', self.perf.on_low, be)
        self.create_subscription(Bool, 'estop_state', self._on_estop, latched)
        self.create_subscription(String, 'groot_client/status', self._on_groot,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        for src in DRIVERS:
            self.create_subscription(Twist, f'cmd/base/{src}',
                                     self._on_nav_drive if src == 'nav' else self._on_drive, be)
        for action in NAV_ACTIONS:
            self.create_subscription(GoalStatusArray, f'nav/{action}/_action/status',
                                     lambda m, a=action: self._on_nav_status(a, m), 10)
        self.create_subscription(Speaking, 'speaking', self._on_speaking, be)
        self.create_subscription(Bool, 'vad/speech', self._on_vad, be)
        self.create_subscription(Empty, 'gesture/stop', lambda _m: self.stop('stop'), rel)
        self.create_subscription(String, 'gesture/cue', self._on_cue, rel)
        self.create_subscription(String, 'tts/clause_start', self._on_clause, rel)
        self.create_subscription(Empty, 'barge_in', self._on_barge, be)
        self.create_subscription(Empty, 'tts/stop', self._on_barge, rel)
        self.create_subscription(Empty, 'gesture/editor/alive', self._on_editor, be)
        self.status_pub = self.create_publisher(String, 'gesture/status', latched)
        self.result_pub = self.create_publisher(String, 'gesture/result', rel)
        self.create_subscription(String, 'gesture/play', self._on_play, rel)

        self.create_timer(1.0 / float(p('rate_hz')), self._tick)
        self.create_timer(0.5, self._watch_tick)
        self.create_timer(1.0, self._publish_status)
        good, bad = self.library.all()
        for n, e in bad.items():
            self.get_logger().error(f'clip {n} does not load: {e}')
        self.get_logger().info(
            f'gesture node: {len(good)} clips in {self.library.dir}; postures '
            + ', '.join(f'{n} (back >= {self.postures.min_back[n]:.3f} m)'
                        for n in self.postures.names())
            + f'; idle postures {"on" if self.idle_enabled else "off"} '
            f'({self.active_posture} / {self.quiet_posture} after {self.quiet_after:.0f} s'
            f'{", " + self.nav_posture + " during Nav2 goals" if self.nav_posture else ""})'
            + (f'; back rests at {self.back_rest:.3f} m' if self.back_rest_enabled else ''))

    def _info(self, text):
        if self.verbose:
            self.get_logger().info(text)

    # --- inputs ------------------------------------------------------------------

    def _on_estop(self, msg):
        with self._lock:
            self.estopped = bool(msg.data)
            if self.estopped and self.perf.busy():
                self.perf.drop('e-stop')
                self.get_logger().warn('e-stop: gestures dropped')

    def _on_groot(self, msg):
        try:
            data = ast.literal_eval(msg.data)
        except (ValueError, SyntaxError, MemoryError, RecursionError):
            return
        if isinstance(data, dict):
            self.groot_active = bool(data.get('active')) or \
                data.get('state') in ('ACTIVE', 'CONNECTING')
            self.groot_seen = time.monotonic()

    def _on_drive(self, msg):
        if abs(msg.linear.x) + abs(msg.linear.y) + abs(msg.angular.z) > 1e-3:
            self.driving_until = time.monotonic() + DRIVING_HOLDOFF_S

    def _on_nav_drive(self, msg):
        self.nav_seen = time.monotonic()
        self._on_drive(msg)

    def _on_nav_status(self, action, msg):
        self.nav_goals[action] = goal_active(msg.status_list)

    def _nav_active(self, now=None):
        """A Nav2 goal runs: counts as driving even while the base waits."""
        now = now if now is not None else time.monotonic()
        return any(self.nav_goals.values()) and now - self.nav_seen < NAV_STALE_S

    def _on_speaking(self, msg):
        if msg.is_speaking:
            self.last_activity = time.monotonic()

    def _on_vad(self, msg):
        if msg.data:
            self.last_activity = time.monotonic()

    def _on_editor(self, _msg):
        self.editor_alive = time.monotonic()

    def _on_barge(self, _msg):
        with self._lock:
            self.pending.clear()

    # --- gates ---------------------------------------------------------------------

    def _task_running(self):
        return self.groot_active and time.monotonic() - self.groot_seen < 3.0

    def _blocked(self, tracks, while_driving=False):
        """Why ``tracks`` can't be driven now, or None."""
        if self.estopped:
            return 'the e-stop is on'
        if self._task_running():
            return 'a task is running'
        if self.perf.measured() is None:
            return 'no body state'
        for track in tracks:
            busy = self.watch.fresh(track, BUSY_WITHIN_S)
            if busy:
                return f'{track.replace("_", " ")} is in use ({", ".join(sorted(busy))})'
        if any(t in M.ARMS for t in tracks) and not while_driving:
            if time.monotonic() < self.driving_until:
                return 'the base is moving'
            if self._nav_active():
                return 'a Nav2 goal is running'
        return None

    # --- playing ---------------------------------------------------------------------

    def play(self, name, mirror=False, speed=1.0, amplitude=1.0, origin=''):
        """(ok, message, duration, play_id)."""
        name = (name or '').strip()
        if name == 'stop':
            return (self.stop(origin or 'stop'), 'stopped', 0.0, 0)
        with self._lock:
            if name.startswith('rest:'):
                return self._rest(name[5:], M.ARMS, origin)
            try:
                clip = self.library.get(name)
            except KeyError:
                return (False, f'no gesture {name!r}; gestures: {", ".join(self.library.names())}',
                        0.0, 0)
            except C.ClipError as e:
                return (False, str(e), 0.0, 0)
            if mirror:
                clip = C.mirrored(clip)
            why = self._blocked(list(clip['tracks']), clip['while_driving'])
            if why:
                return self._refuse(name, why, origin)
            start = self.perf.current()
            base = None
            to_rest = self._back_needs_rest(start)
            if self._back_free(start):
                # Nothing holds the back: the clip is authored at the rest
                # height, so its back offsets apply on top of rest and it
                # returns to rest, never to wherever the back happened to be
                # (a clip cut off at its peak would otherwise ratchet the next
                # one up to the 0.35 m stop). A back away from rest goes
                # there in the lead-in.
                base = {'back': [self.back_rest]}
                if to_rest and 'back' not in clip['tracks']:
                    clip = copy.deepcopy(clip)
                    clip['tracks']['back'] = {'relative': True,
                                              'keys': [{'t': 0.0, 'q': [0.0], 'ease': 'ease'}]}
            plan = self.perf.plan_clip(clip, start, speed=speed or 1.0,
                                       amplitude=amplitude or 1.0, base=base)
            bad = T.blocking(plan.issues)
            if bad:
                return self._refuse(name, bad[0]['what'], origin)
            pid = self.perf.start(plan, name=name + (' (mirrored)' if mirror else ''))
            self.get_logger().info(f'gesture {name}{" mirrored" if mirror else ""} '
                                   f'({plan.duration:.1f} s){" for " + origin if origin else ""}'
                                   + (f', back from {float(start["back"][0]):.3f} m to rest'
                                      if to_rest else ''))
            self._publish_status()
            return (True, f'playing {name}', float(plan.duration + self.perf.rest_hold_s), pid)

    def _refuse(self, name, why, origin):
        self.refused = {'name': name, 'why': why, 'origin': origin, 'at': time.time()}
        self.get_logger().info(f'gesture {name} refused: {why}')
        self._publish_status()
        return (False, why, 0.0, 0)

    def _rest(self, posture, arms, origin, quiet=False, use_clip=True, while_driving=False):
        """Arms to a rest posture. Plays the posture's clip (``rest_<posture>``,
        editable in the gesture editor) when there is one; the back watch, which
        can't wait, passes ``use_clip=False`` for the direct move. The nav
        posture passes ``while_driving``: it is wanted because he drives."""
        if posture not in self.postures.poses:
            return (False, f'no posture {posture!r}; postures: {", ".join(self.postures.names())}',
                    0.0, 0)
        why = self._blocked(list(arms), while_driving)
        if why:
            return self._refuse(f'rest:{posture}', why, origin) if not quiet else (False, why, 0.0, 0)
        cur = self.perf.current()
        back = float(cur['back'][0])
        if not self.postures.allowed(posture, back):
            why = (f'{posture} needs the back at {self.postures.min_back[posture]:.2f} m '
                   f'or more (it is at {back:.2f})')
            return self._refuse(f'rest:{posture}', why, origin) if not quiet else (False, why, 0.0, 0)
        targets = {}
        for a in arms:
            if self.postures.classify(a, cur[a]) == posture and a not in self.perf.lanes:
                continue        # already there (and maybe limp): leave it
            targets[a] = self.postures.poses[posture][a].copy()
        if not targets:
            return (True, f'already {posture}', 0.0, 0)
        plan = self._rest_clip_plan(posture, targets, cur) if use_clip else None
        if plan is None:
            plan = T.move_to(cur, targets, self.robot, name=f'rest:{posture}')
            plan.end_postures = {a: posture for a in targets}
            T.check(plan, self.robot, self.collider, cur, stride=self.perf.check_stride)
        bad = T.blocking(plan.issues)
        if bad:
            why = bad[0]['what']
            return self._refuse(f'rest:{posture}', why, origin) if not quiet else (False, why, 0.0, 0)
        pid = self.perf.start(plan, name=f'rest:{posture}')
        self.get_logger().info(f'arms to {posture} ({", ".join(targets)}, {plan.duration:.1f} s)'
                               f'{" for " + origin if origin else ""}')
        return (True, f'moving to {posture}', float(plan.duration + self.perf.rest_hold_s), pid)

    def _rest_clip_plan(self, posture, targets, cur):
        """The plan of clip ``rest_<posture>`` for the arms in ``targets``, or
        None (no such clip, or it doesn't load: the caller moves directly).
        Its other tracks (a glance, the eyes) play only if no higher source
        has them; an arm the clip leaves out goes straight to the posture."""
        name = f'rest_{posture}'
        try:
            clip = copy.deepcopy(self.library.get(name))
        except KeyError:
            return None
        except C.ClipError as e:
            self.get_logger().warn(f'clip {name} does not load ({e}): moving directly')
            return None
        tracks = {}
        for track, spec in clip['tracks'].items():
            if track in M.ARMS:
                if track in targets:
                    tracks[track] = spec
            elif not self.watch.fresh(track, BUSY_WITHIN_S):
                tracks[track] = spec
        for a in targets:
            tracks.setdefault(a, {'relative': False, 'keys': [
                {'t': 0.0, 'q': [float(v) for v in targets[a]], 'ease': 'ease'}]})
        clip['tracks'] = tracks
        plan = self.perf.plan_clip(clip, cur, end=posture)
        plan.name = f'rest:{posture}'
        return plan

    def _back_free_for(self, now=None):
        """Seconds since a higher source last drove the back."""
        now = now if now is not None else time.monotonic()
        seen = [self.watch.last('back', s) for s in HIGHER['back']]
        seen = [t for t in seen if t is not None]
        return now - max(seen) if seen else float('inf')

    def _back_free(self, cur):
        """True when back rest is on and no higher source holds the back."""
        return (self.back_rest_enabled and cur is not None
                and self._back_free_for() >= BUSY_WITHIN_S)

    def _back_needs_rest(self, cur):
        """True when nothing holds the back and it is away from its rest height
        (measured and commanded). Clips are authored at the rest height."""
        if not self._back_free(cur):
            return False
        back = float(cur['back'][0])
        low = self.perf.low
        back_cmd = float(low.back_state.command_position) if low is not None else back
        return (abs(back - self.back_rest) > self.back_rest_tol
                and abs(back_cmd - self.back_rest) > self.back_rest_tol)

    def stop(self, why='stop'):
        with self._lock:
            self.pending.clear()
            if self.perf.busy():
                self.get_logger().info(f'gestures stopped ({why})')
            return self.perf.stop(why=why)

    def _on_play(self, msg):
        try:
            req = json.loads(msg.data)
            if not isinstance(req, dict):
                raise ValueError('not an object')
        except ValueError:
            req = {'name': msg.data}
        try:
            ok, text, dur, pid = self.play(
                str(req.get('name') or ''), mirror=bool(req.get('mirror')),
                speed=float(req.get('speed') or 1.0), amplitude=float(req.get('amplitude') or 1.0),
                origin=str(req.get('origin') or ''))
        except (TypeError, ValueError) as e:
            ok, text, dur, pid = False, f'bad request: {e}', 0.0, 0
        self.result_pub.publish(String(data=json.dumps({
            'id': req.get('id'), 'ok': bool(ok), 'message': text,
            'duration': round(float(dur), 2), 'play_id': int(pid)})))

    # --- cues (spoken markers and styles) -----------------------------------------------

    def _on_cue(self, msg):
        try:
            cue = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(cue, dict):
            return
        gesture = cue.get('gesture')
        if not gesture and cue.get('style'):
            st = str(cue['style']).lower().split()[0] if str(cue['style']).strip() else ''
            gesture = self.style_map.get(st)
            if not gesture:
                return
            now = time.monotonic()
            if now - self.style_last.get(st, -1e9) < self.style_cooldown:
                return
            cue['from_style'] = st
        if not gesture:
            return
        with self._lock:
            turn = cue.get('turn')
            if cue.get('from_style') and any(c['turn'] == turn and not c.get('from_style')
                                             for c in self.pending):
                return              # a marker in this reply beats the style's gesture
            if not cue.get('from_style'):
                self.pending = [c for c in self.pending
                                if not (c['turn'] == turn and c.get('from_style'))]
            self.pending.append({'turn': turn, 'text': _norm_text(cue.get('text')),
                                 'gesture': str(gesture), 'mirror': bool(cue.get('mirror')),
                                 'from_style': cue.get('from_style'), 't': time.monotonic()})
            self._info(f'cue {gesture} on {cue.get("text")!r}')

    def _on_clause(self, msg):
        try:
            data = json.loads(msg.data)
            text = data.get('text') if isinstance(data, dict) else str(data)
        except ValueError:
            text = msg.data
        heard = _norm_text(text)
        if not heard:
            return
        with self._lock:
            now = time.monotonic()
            self.pending = [c for c in self.pending if now - c['t'] < CUE_TTL_S]
            due = [c for c in self.pending
                   if c['text'] and (c['text'] == heard or c['text'].startswith(heard)
                                     or heard.startswith(c['text']))]
            for c in due:
                self.pending.remove(c)
        for c in due:
            ok, why, _, _ = self.play(c['gesture'], mirror=c['mirror'],
                                      origin=f'reply ({c["from_style"]} voice)'
                                      if c['from_style'] else 'reply')
            if ok and c['from_style']:
                self.style_last[c['from_style']] = time.monotonic()

    # --- ticks -------------------------------------------------------------------

    def _tick(self):
        with self._lock:
            if self.estopped:
                return
            if self.perf.busy():
                for track in list(self.perf.lanes):
                    busy = self.watch.fresh(track, 0.1)
                    if busy:
                        self.perf.preempted(track, ', '.join(sorted(busy)))
            self.perf.tick()
            self._catch()
            if self.perf.events:
                for pid, name, what in self.perf.events:
                    if what != 'started':
                        self._info(f'gesture {name}: {what}')
                self.perf.events.clear()

    def _catch(self):
        """Take an arm a catch source just let go of, before it falls."""
        now = time.monotonic()
        for arm in M.ARMS:
            if arm in self.perf.lanes:
                self.catch_armed[arm] = None
                continue
            fresh = self.watch.fresh(arm, CATCH_GONE_S, now)
            if fresh:
                self.arm_free_since[arm] = now
                held = [s for s in self.catch_sources if s in fresh]
                self.catch_armed[arm] = held[0] if held and len(held) == len(fresh) else None
                continue
            src = self.catch_armed[arm]
            if src is None:
                continue
            self.catch_armed[arm] = None
            if self._task_running() or not self.perf.torqued(arm):
                continue
            cur = self.perf.current()
            if cur is None or self.postures.classify(arm, cur[arm]) is not None:
                continue
            name = self.postures.nearest(arm, cur[arm], float(cur['back'][0]))
            plan = T.move_to(cur, {arm: self.postures.poses[name][arm]}, self.robot,
                             name=f'catch:{name}')
            plan.end_postures = {arm: name}
            self.perf.start(plan, name=f'catch:{name}')
            self.get_logger().info(f'{src} let go of the {arm.replace("_", " ")} '
                                   f'away from rest: settling it {name}')

    def _watch_tick(self):
        """Back watch and idle postures (2 Hz)."""
        with self._lock:
            if self.estopped or self._task_running() or self.perf.busy():
                return
            cur = self.perf.measured()
            if cur is None:
                return
            low = self.perf.low
            # An uncalibrated back (it rebooted) reads 0 m wherever it is:
            # every posture check and collision plan from it would be wrong
            if low is not None and not low.back_state.is_calibrated:
                if not self.back_uncalibrated:
                    self.back_uncalibrated = True
                    self.get_logger().warn('back not calibrated (reads 0 m): back watch, back '
                                           'rest and idle postures paused until it is')
                return
            if self.back_uncalibrated:
                self.back_uncalibrated = False
                self.get_logger().info('back calibrated: back watch, back rest and idle '
                                       'postures resumed')
            now = time.monotonic()
            back = float(cur['back'][0])
            back_cmd = float(low.back_state.command_position) if low is not None else back
            free = [a for a in M.ARMS if not self.watch.fresh(a, BUSY_WITHIN_S, now)]
            # Back watch: a hanging arm, the back going below what hanging needs
            hang_min = self.postures.min_back.get('hanging', 0.0)
            hanging = [a for a in free if self.postures.classify(a, cur[a]) == 'hanging']
            if hanging and min(back, back_cmd) < hang_min + self.back_margin:
                ok, why, _, _ = self._rest('folded', hanging, 'back watch', quiet=True,
                                           use_clip=False)
                if ok:
                    self.back_watch_why = None
                    self.get_logger().warn(f'back going to {back_cmd:.2f} m: folding the '
                                           f'hanging arm(s) ({", ".join(hanging)})')
                elif why != self.back_watch_why:
                    # Retried every tick (the back keeps moving), logged once per reason
                    self.back_watch_why = why
                    self.get_logger().warn(f'back going to {back_cmd:.2f} m: can\'t fold the '
                                           f'hanging arm(s) ({", ".join(hanging)}): {why}')
                return
            self.back_watch_why = None
            if self._nav_active(now):
                self.nav_until = now + self.idle_holdoff
                if self.nav_posture and now >= self.nav_retry_at:
                    self._nav_rest(cur, back, free, now)
                return
            if now < self.idle_retry_at:
                return
            if now - self.editor_alive < 10.0 or now < self.driving_until or now < self.nav_until:
                return
            # Back to its rest height once nothing has driven it for a while
            # (a task, VR, servotool or a held item left it elsewhere)
            if self._back_free_for(now) >= self.idle_holdoff and self._back_needs_rest(cur):
                plan = T.move_to(cur, {'back': [self.back_rest]}, self.robot, name='rest:back')
                T.check(plan, self.robot, self.collider, cur, stride=self.perf.check_stride)
                bad = T.blocking(plan.issues)
                if bad:
                    self._info(f'back to rest: {bad[0]["what"]}')
                    self.idle_retry_at = now + 30.0
                    return
                self.perf.start(plan, name='rest:back')
                self.get_logger().info(f'back to rest: {back:.3f} -> {self.back_rest:.3f} m '
                                       f'({plan.duration:.1f} s, idle)')
                return
            if not self.idle_enabled:
                return
            if len(free) < 2 or any(now - self.arm_free_since[a] < self.idle_holdoff for a in M.ARMS):
                return
            want = self.active_posture if now - self.last_activity < self.quiet_after \
                else self.quiet_posture
            want = self._idle_posture(want, back)
            if all(self.postures.classify(a, cur[a]) == want for a in M.ARMS):
                return
            ok, why, _, _ = self._rest(want, M.ARMS, 'idle', quiet=True)
            if not ok:
                self._info(f'idle posture {want}: {why}')
                self.idle_retry_at = now + 30.0

    def _idle_posture(self, want, back):
        """``want``, or what the back's height leaves of it."""
        for name in (want, self.quiet_posture):
            need = self.postures.min_back.get(name, 0.0)
            # With the back watch's margin, so the two can't take turns
            if need <= 0.0 or back >= need + self.back_margin:
                return name
        return 'folded'

    def _nav_rest(self, cur, back, free, now):
        """During a Nav2 goal: free arms not yet in the nav posture go there."""
        posture = self.nav_posture
        arms = [a for a in free if self.postures.classify(a, cur[a]) != posture]
        if not arms or now - self.editor_alive < 10.0:
            return
        # With the back watch's margin, so the two can't take turns
        need = self.postures.min_back.get(posture, 0.0) + self.back_margin
        if back < need:
            self._info(f'nav posture {posture}: the back is at {back:.2f} m, needs {need:.2f}')
            self.nav_retry_at = now + 5.0
            return
        ok, why, _, _ = self._rest(posture, arms, 'nav goal', quiet=True, while_driving=True)
        if not ok:
            self.get_logger().warn(f'nav posture {posture}: {why}', throttle_duration_sec=30.0)
            self.nav_retry_at = now + 5.0

    def _publish_status(self):
        cur = self.perf.measured()
        postures = {}
        if cur is not None:
            for a in M.ARMS:
                postures[a] = self.postures.classify(a, cur[a])
        msg = String()
        msg.data = json.dumps({
            'playing': sorted(set(self.perf.playing().values())),
            'tracks': {t: ln.name for t, ln in self.perf.lanes.items()},
            'postures': postures,
            'limp': {a: not self.perf.torqued(a) for a in M.ARMS} if self.perf.low else {},
            'refused': self.refused,
            'clips': self.library.names(),
        })
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GestureNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
