"""
body — the agent's ROS-side handle on the robot: head, telemetry, GR00T, timers.

agent_node creates one ``Body`` and wires its methods into the tool modules
(tools/robot.py), the same way the `look` and
`clear_estop` tools are wired to ROS callbacks. Tool calls arrive on worker
threads; every method here only touches state under ``_lock`` and publishes,
never spins.

  * **Head** — plays head_motion plans on ``cmd/head/agent`` (HeadCmd), the
    mux source reserved for the agent (priority 30: above idle, below GR00T, VR
    and tools). Republished at 20 Hz while a plan lasts; when it ends the agent
    goes quiet and the idle behavior takes the head back. ``sweep_head`` steps
    a plan through a list of stops (the room tools' look-around), waiting at
    each until the head reports it has settled.
  * **Telemetry** — latest ``robotlowstate`` (servos, back), ``low/headstate``
    and ``low/jetsonstate`` for ``robot_status``.
  * **GR00T** — drives the groot_client's existing control topics:
    ``groot_client/task_description`` (String) then ``groot_client/activate``
    (Bool), and reads ``groot_client/status``. ``stop_all`` (the hard-wired
    stop path) deactivates it, whatever the status last said: the client
    ignores a deactivate while idle, and a status that stopped coming is no
    proof that the policy stopped.
  * **Skills** — ``run_skill(plan)`` runs a plan built by ``skills.resolve``
    from the task registry (alfie_gr00t config/tasks.yaml) on a worker thread:
    start pose, then ``rounds`` x the plan's steps. Each step is one trained
    GR00T task and ends on the client's ``task_done`` (it holds pose once the
    task's done condition is met); the next step is a task-text switch with
    the client left ACTIVE, because deactivating disables the servos and would
    drop whatever is held. The demos chain the same way (a pick ends at the
    trash start pose and a trash at the pick start pose). ``stop_all`` cancels
    it at once: the worker only publishes under ``_lock`` after checking the
    cancel flag.
  * **Errands** — ``run_errand(plan)`` runs an errand skill (errand.py: go to
    a place on the map, find someone, say something, come back) in the same
    task slot, so status, the stop word, the e-stop, VR takeover and the time
    limit work the same way. ``attach_navigation`` wires in navigation.py;
    without it errands refuse to start.
  * **Plans** — while a plan (plan.py, several things in order) runs, ``plan``
    holds it and the body is its own: a task starts only from one of its steps
    (``plan_step``), so a wave or a timer can't cut in between two of them, and
    ``stop_all``, the e-stop and a VR takeover end the whole plan. A trained
    task that ends holding something keeps hold of it for the next step.
  * **Holding** — ``start_hold`` keeps the arms and back where they are on
    the mux's ``hold`` source (an item in hand) until ``release_hold`` or the
    e-stop. While the mux (``mux/state``) says an operator drives an arm or
    the back (VR, servotool, the gesture editor), the hold follows it, so it
    stays where the operator leaves it.
  * **Timers** — ``timer`` tool countdowns; ``announce(text)`` speaks when one
    fires. A repeating one keeps its schedule: the next time is counted from
    when it was due, not from when it ran.
  * **Activity** — every task records what started it (``origin``: who asked,
    a wave, a timer), and ends, stops, policy runs started from outside, watch
    sightings and timer firings go into a short event log. ``activity()`` is
    the snapshot the agent words into each turn (activity.py), so the model
    knows what its body is doing whoever started it; ``on_event(text)`` hears
    each event as it happens (the agent logs it).
"""
import ast
import contextlib
import json
import math
import os
import subprocess
import threading
import time
import uuid
from collections import deque
from types import SimpleNamespace

from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from std_msgs.msg import Bool, Empty, String

from alfie_msgs.msg import (ArmCmd, BackCmd, HeadCmd, HeadState, JetsonState,
                            RobotLowState, ServoCmd)

from alfie_agent import errand
from alfie_agent import head_motion as hm
from alfie_gr00t import task_registry

HEAD_HZ = 20.0
STATE_STALE_S = 3.0

# Room sweep: a stop counts as reached once the head holds within these for
# SWEEP_HOLD_S (rad; pitch is looser, it sags a little under gravity).
SWEEP_YAW_TOL, SWEEP_PITCH_TOL, SWEEP_HOLD_S = 0.05, 0.1, 0.15

BACK_TOL = 0.02
BACK_VEL, BACK_ACCEL = 0.2, 0.1   # as the client / VR teleop; start poses come
#                                   from the task registry (22D order below)
POSE_TOL = 0.05
GRIP_TOL = 0.1
# A start pose not reached in time: up to this many times a joint's tolerance
# off he starts anyway (and says so in the log); further off he does not start.
POSE_GIVE_UP = 3.0
# Servo order of RobotLowState (arms, grippers, head) by name, for messages.
_NAME22 = {i: name.replace("_", " ") for name, i in task_registry.JOINTS.items()}
POSE_JOINTS = [_NAME22[7 + i] for i in range(15)]
# A client that was just activated may be busy connecting; don't call it gone
# before this (its status is 1 Hz and activation can block it).
ACTIVATE_GRACE_S = 10.0
# A status that said "active" and then stopped coming: the policy may still be
# running this long after the last one (groot_maybe_active).
GROOT_UNSURE_S = 20.0
# (speed rad/s, accel rad/s^2, torque raw), as ab_trial.py
ARM_CFG, GRIP_CFG, HEAD_CFG = (0.8, 3.0, 1000.0), (2.0, 8.0, 200.0), (1.0, 3.0, 500.0)
GRIP_SQUEEZE = 0.15     # hold: grippers this much more closed than measured
# The hold outranks these mux sources; any other owner of an arm or the back
# while he holds is an operator (vr, tool, editor, init), and the hold follows.
BELOW_HOLD = ("groot", "gesture", "idle")
MUX_STALE_S = 3.0       # mux/state comes every second; older than this says nothing
WATCH_S = 4 * 3600.0    # a "tell me when you see ..." lasts this long
# The startup sequence as a service (robot_init, systemd/README.md "init"):
# restarting the unit runs it again. home_back uses it instead of moving the
# arms itself: it folds each arm in stages at reduced torque with a stuck
# check, touches the back only once every arm joint is in the tuck, and
# latches the e-stop if anything sticks.
INIT_UNIT = "alfie@init.service"
HOME_TIMEOUT_S = 150.0  # head + two arms + down + up is about a minute
# Mux sources that are a person at the controls: the sequence outranks them
# all (source init), so it is not started under their hands.
OPERATORS = ("vr", "tool", "editor")
# One line per GR00T attempt inside an errand (_log_attempt); '' = not kept.
# The tests point it away from the real one (test/conftest.py).
ATTEMPT_LOG = "~/alfie_logs/groot_attempts.jsonl"
# Being handed something (reach_out, close_hand), right gripper: 0 open, ~0.78
# closed on nothing. It closes in small steps and stops where it lags behind.
GRIP_STEP, GRIP_STEP_S, GRIP_STALL, GRIP_SHUT, GRIP_EMPTY = 0.04, 0.1, 0.15, 0.78, 0.70
REACH_TIMEOUT_S = 8.0
TIMER_MAX_S = 60 * 86400.0
LATE_S = 120.0          # a timer this overdue after a restart was missed
MISSED_AFTER_S = 30.0   # say so once the rest of the stack (TTS) is up
LEARNED_OFF = ("switched off (the GR00T client isn't running). Normal, not a fault: only "
               "picking things up needs it; your head, gestures and driving don't")


class _PoseError(Exception):
    """The start pose was not reached; the text says which joint is how far off."""


def _next_due(due, every_s, now):
    """When a repeating timer that was due at ``due`` comes next: the first
    ``due + k * every_s`` after ``now``, so a late run doesn't move the rest."""
    return due + max(1, math.floor((now - due) / every_s) + 1) * every_s


class Body:
    def __init__(self, node, *, announce, estopped, head_enabled=True,
                 pose_timeout_s=10.0, speech_busy=None, timers_path=None):
        """``announce(text)`` speaks outside a turn; ``estopped()`` -> bool|None;
        ``speech_busy()`` -> True while something is queued or being spoken;
        ``timers_path``: JSON file the timers are kept in across restarts."""
        self.node = node
        self._announce = announce
        self._estopped = estopped
        self._speech_busy = speech_busy
        self.nav = self.eyes = None          # attach_navigation
        self._caller = None                  # () -> {"name", "bearing"} of the last asker
        self._last_origin = None             # where the last errand started
        self.plan = None                     # the plan.Plan he is working through, if any
        self._step = threading.local()       # .now: the plan step this thread carries out
        self._reply_wait = None              # (threading.Event, [text]) while an errand listens
        self._watches = []                   # sighting watches (watch step)
        self._detect = None                  # nanoowl, for errands that look for things
        self._hold = None                    # {"stop": Event, "grip": [l, r]} while holding
        self.notifier = None                 # (text) -> None: push to the user's phone
        # Eyes for the errand steps see / glance, set by agent_node:
        self.picture = None                  # () -> JPEG bytes of the view now, or None
        self.vision = None                   # (question, [jpeg], cancelled) -> answer | None
        self.skill_runner = None             # (name, args) -> result, set by tools/robot.py
        self.hold_pubs = [
            node.create_publisher(ArmCmd, 'cmd/left_arm/hold', QoSProfile(
                depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)),
            node.create_publisher(ArmCmd, 'cmd/right_arm/hold', QoSProfile(
                depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)),
            node.create_publisher(BackCmd, 'cmd/back/hold', QoSProfile(
                depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)),
        ]
        self.pose_timeout_s = float(pose_timeout_s)
        self.head_enabled = head_enabled
        self._lock = threading.Lock()

        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._head_state = None       # (monotonic, [yaw, pitch, roll])
        self._low_state = None        # (monotonic, RobotLowState)
        self._jetson = None           # (monotonic, JetsonState)
        node.create_subscription(HeadState, 'low/headstate', self._on_head, state_qos)
        node.create_subscription(RobotLowState, 'robotlowstate', self._on_low, state_qos)
        node.create_subscription(JetsonState, 'low/jetsonstate', self._on_jetson, state_qos)
        # Who drives what (command_mux: latched, repeated every second).
        self._mux = None              # (monotonic, {subsystem: source or None})
        node.create_subscription(String, 'mux/state', self._on_mux, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # How far the startup sequence is (robot_init: latched), for home_back.
        self._bringup = None          # (monotonic, 'initializing' | ... | 'ready' | 'failed')
        node.create_subscription(String, 'bringup/state', self._on_bringup, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # --- head ---
        cmd_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.head_pub = node.create_publisher(HeadCmd, 'cmd/head/agent', cmd_qos)
        self._plan = None             # (t0 monotonic, frames, end_s, label)
        node.create_timer(1.0 / HEAD_HZ, self._head_tick)

        # --- GR00T ---
        ctl_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST,
                             durability=DurabilityPolicy.VOLATILE)
        self.task_pub = node.create_publisher(String, 'groot_client/task_description', ctl_qos)
        self.activate_pub = node.create_publisher(Bool, 'groot_client/activate', ctl_qos)
        node.create_subscription(String, 'groot_client/status', self._on_groot, ctl_qos)
        self._groot = None            # (monotonic, status dict)
        self._task = None             # the running skill (see run_skill), else None
        self._last = None             # (monotonic, name, outcome) of the last one that ended
        self._events = deque(maxlen=20)   # (monotonic, text): ends, stops, outside runs
        self.on_event = None          # (text) -> None, called for each event as it happens
        self._outside_run = None      # the GR00T task text of a run no task of ours started
        node.create_timer(1.0, self._task_tick)
        # VR operator took over a run (alfie_teleop_vr, latched): the client
        # already stopped itself; cancel the task so a mission doesn't drive
        # the start pose or activate the next stage under the operator.
        node.create_subscription(
            String, 'groot/takeover', self._on_takeover,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # Start pose for a skill, through GR00T's own mux inputs (as ab_trial.py)
        self.pose_pubs = [
            node.create_publisher(ArmCmd, 'cmd/left_arm/groot', state_qos),
            node.create_publisher(ArmCmd, 'cmd/right_arm/groot', state_qos),
            node.create_publisher(HeadCmd, 'cmd/head/groot', state_qos),
            node.create_publisher(BackCmd, 'cmd/back/groot', state_qos),
        ]

        # --- gestures (alfie_gestures gesture_node, in the hw group) ---
        gesture_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.gesture_play_pub = node.create_publisher(String, 'gesture/play', gesture_qos)
        node.create_subscription(String, 'gesture/result', self._on_gesture_result, gesture_qos)
        self._gesture_waits = {}      # request id -> [threading.Event, result dict]
        self.gesture_stop_pub = node.create_publisher(Empty, 'gesture/stop', gesture_qos)
        self.gesture_cue_pub = node.create_publisher(String, 'gesture/cue', gesture_qos)

        # --- timers ---
        self._timers = {}             # label -> monotonic deadline
        # label -> {"skill", "args", "every_s", "retries"}, and while a busy
        # retry waits "due": when the run it retries was due (monotonic)
        self._timer_jobs = {}
        self._timer_says = {}         # label -> what to remind of, instead of "... is done"
        self._timers_path = os.path.expanduser(timers_path) if timers_path else None
        self._missed = []             # what went by while he was off, said once he can talk
        self._missed_at = math.inf
        self._timers_wait = 0.0       # the file was saved after "now": the clock isn't set yet
        self._load_timers()
        node.create_timer(0.5, self._timer_tick)

    # --- state ------------------------------------------------------------------

    def _on_head(self, msg):
        pose = [float(s.current_location) for s in msg.servos[:3]]
        with self._lock:
            self._head_state = (time.monotonic(), pose)

    def _on_low(self, msg):
        with self._lock:
            self._low_state = (time.monotonic(), msg)

    def _on_jetson(self, msg):
        with self._lock:
            self._jetson = (time.monotonic(), msg)

    def _on_mux(self, msg):
        try:
            owners = json.loads(msg.data).get("owners")
        except (ValueError, AttributeError):
            return
        if isinstance(owners, dict):
            with self._lock:
                self._mux = (time.monotonic(), owners)

    def _on_bringup(self, msg):
        with self._lock:
            self._bringup = (time.monotonic(), str(msg.data))

    @staticmethod
    def _fresh(entry):
        return entry is not None and time.monotonic() - entry[0] < STATE_STALE_S

    def head_pose(self):
        """Current [yaw, pitch, roll], or None if the head isn't reporting."""
        with self._lock:
            return list(self._head_state[1]) if self._fresh(self._head_state) else None

    # --- head ---------------------------------------------------------------------

    def _head_ready(self):
        if not self.head_enabled:
            return "head movement is disabled"
        if self._estopped():
            return "the e-stop is engaged"
        if self.task_running():
            return "a task is running and it controls the head"
        if self.head_pose() is None:
            return "the head isn't reporting its position"
        return None

    def look(self, bearing_deg=None, elev_deg=None, relative=True, hold_s=None):
        """Turn the head by/to a bearing and elevation (degrees; + = left / up)."""
        why = self._head_ready()
        if why:
            return {"error": f"can't move my head: {why}"}
        cur = self.head_pose()
        yaw = cur[0] if bearing_deg is None else hm.bearing_to_yaw(bearing_deg, cur[0], relative)
        pitch = cur[1] if elev_deg is None else hm.elevation_to_pitch(elev_deg, cur[1], relative)
        frames, end = hm.look_plan(cur, (yaw, pitch, 0.0),
                                   hold_s if hold_s is not None else hm.DEFAULT_HOLD_S)
        self._start_plan(frames, end, "look")
        return {"ok": True, "yaw_deg": round(math.degrees(frames[0][1])),
                "pitch_deg": round(math.degrees(frames[0][2])), "hold_s": round(end, 1)}

    def knows_person(self, name):
        """The enrolled person or pet called exactly ``name`` (any case), or None."""
        if self.eyes is None:
            return None
        known = self.eyes.known(name)      # takes close spellings too; a thing
        return known[0] if known is not None and \
            errand.normalize(known[0]) == errand.normalize(name) else None

    def look_at_person(self, name="", hold_s=None):
        """Turn the head to someone: whoever made the request being handled (no
        name, or theirs), else ``name`` if in view."""
        caller = {}
        if self._caller is not None:
            try:
                caller = self._caller() or {}
            except Exception:   # noqa: BLE001 - only a hint
                caller = {}
        asker = not name or errand.normalize(name) == errand.normalize(caller.get("name"))
        who = name or caller.get("name") or ""
        bearing = self._bearing_in_view(who)
        if bearing is None and asker:
            bearing = caller.get("bearing")
            if bearing is None and not who:
                bearing = self._bearing_in_view(None)
        if bearing is None:
            return {"found": False, "result": "I can't tell where you are from here."
                    if asker else f"I don't see {name} right now."}
        res = self.look(math.degrees(bearing), -math.degrees(errand.LOOK_PITCH["person"]),
                        relative=False, hold_s=hold_s)
        return res if "error" in res else {**res, "found": True, "target": who or "you"}

    def _bearing_in_view(self, name, max_age_s=1.5):
        """Body-frame bearing (rad, CCW+) of ``name`` in view just now, or with
        None of whoever is nearest the middle of the view; None if nobody."""
        if self.eyes is None or name == "":
            return None
        best = None
        for s in reversed(self.eyes.detections(self.eyes.now() - max_age_s)):
            cx = (s.box[0] + s.box[2]) / 2.0
            deg, _ = hm.image_offset_to_angles(cx, 0.5, 104.0)
            bearing = math.radians(deg) + hm.YAW_SIGN * s.head_yaw
            if name is not None:
                if s.name and errand.normalize(s.name) == errand.normalize(name):
                    return bearing
            elif s.kind != "pet" and (best is None or abs(cx - 0.5) < best[0]):
                best = (abs(cx - 0.5), bearing)
        return best[1] if best else None

    def gesture(self, name):
        why = self._head_ready()
        if why:
            return {"error": f"can't move my head: {why}"}
        try:
            frames, end = hm.gesture_plan(name, self.head_pose())
        except ValueError as e:
            return {"error": str(e)}
        self._start_plan(frames, end, name)
        return {"ok": True, "gesture": name}

    # --- body gestures (alfie_gestures) ---------------------------------------------

    def play_gesture(self, name, mirror=False, origin="agent", timeout=3.0):
        """Play a clip on the gesture node (or "rest:<posture>"). Blocks for
        the answer (not the motion): call it from a worker thread."""
        if self.node.count_subscribers('gesture/play') == 0:
            return {"error": "the gesture player isn't running"}
        rid = uuid.uuid4().hex[:12]
        wait = [threading.Event(), None]
        with self._lock:
            self._gesture_waits[rid] = wait
        self.gesture_play_pub.publish(String(data=json.dumps(
            {"id": rid, "name": str(name), "mirror": bool(mirror), "origin": str(origin)})))
        got = wait[0].wait(timeout)
        with self._lock:
            self._gesture_waits.pop(rid, None)
        if not got or wait[1] is None:
            return {"error": "the gesture player didn't answer"}
        res = wait[1]
        if not res.get("ok"):
            return {"error": f"can't do that now: {res.get('message')}"}
        return {"ok": True, "gesture": name, "seconds": round(float(res.get("duration") or 0), 1)}

    def _on_gesture_result(self, msg):
        try:
            res = json.loads(msg.data)
        except ValueError:
            return
        with self._lock:
            wait = self._gesture_waits.get(res.get("id")) if isinstance(res, dict) else None
        if wait is not None:
            wait[1] = res
            wait[0].set()

    def play_gesture_later(self, name, delay_s=0.0, origin="reflex"):
        """Fire and forget, off the caller's thread (reflexes, callbacks)."""
        def run():
            if delay_s > 0:
                time.sleep(delay_s)
            res = self.play_gesture(name, origin=origin)
            if "error" in res:
                self.node.get_logger().info(f'gesture {name} ({origin}): {res["error"]}')
        threading.Thread(target=run, daemon=True).start()

    def gesture_cue(self, turn, text, gesture=None, style=None):
        """Have the gesture node play ``gesture`` (or the reply style's
        gesture) when TTS starts saying ``text``."""
        cue = {"turn": int(turn or 0), "text": text}
        if gesture:
            cue["gesture"] = gesture
        if style:
            cue["style"] = style
        self.gesture_cue_pub.publish(String(data=json.dumps(cue)))

    def stop_gestures(self):
        self.gesture_stop_pub.publish(Empty())

    def _start_plan(self, frames, end, label, quiet=False):
        plan = (time.monotonic(), frames, end, label)
        with self._lock:
            self._plan = plan
        if not quiet:
            self.node.get_logger().info(f'head: {label} ({end:.1f}s)')
        return plan

    def _plan_is(self, plan):
        with self._lock:
            return self._plan is plan

    def _wait_head(self, plan, yaw, pitch, timeout_s):
        """Wait for the head to hold (yaw, pitch). True once settled, False on
        timeout, None if the plan was cancelled (stop word, e-stop, a task)."""
        deadline = time.monotonic() + timeout_s
        since = None
        while True:
            if not self._plan_is(plan):
                return None
            now = time.monotonic()
            pose = self.head_pose()
            if (pose is not None and abs(pose[0] - yaw) < SWEEP_YAW_TOL
                    and abs(pose[1] - pitch) < SWEEP_PITCH_TOL):
                since = since or now
                if now - since >= SWEEP_HOLD_S:
                    return True
            else:
                since = None
            if now > deadline:
                return False
            time.sleep(0.02)

    def sweep_head(self, yaws, at_stop, pitch=hm.SWEEP_PITCH, settle_s=0.3,
                   stop_timeout_s=5.0):
        """Turn the head through servo ``yaws`` (rad) at ``pitch``, calling
        ``at_stop(yaw)`` once the head has settled at each stop (plus
        ``settle_s`` for the camera to catch up). Blocks the caller (a tool
        thread) for the whole sweep; the 20 Hz head tick does the publishing.

        ``at_stop`` returning False ends the sweep early as a failure, "done"
        ends it early as a success (``stops`` < ``of``). A stop the head
        doesn't reach within ``stop_timeout_s`` is still captured and counted
        in ``unsettled``. The head returns to centre afterwards, unless the
        sweep was cancelled (stop word, e-stop, a task), when it is left be.
        """
        why = self._head_ready()
        if why:
            return {"error": f"can't move my head: {why}"}
        log = self.node.get_logger()
        log.info(f'head: room sweep, {len(yaws)} stops')
        done, unsettled, plan, outcome = 0, 0, None, None
        try:
            for yaw in yaws:
                cur = self.head_pose() or [yaw, pitch, 0.0]
                frames, end = hm.look_plan(cur, (yaw, pitch, 0.0),
                                           hold_s=stop_timeout_s + settle_s + 10.0)
                target_yaw, target_pitch = frames[0][1], frames[0][2]
                plan = self._start_plan(frames, end, "room sweep", quiet=True)
                reached = self._wait_head(plan, target_yaw, target_pitch, stop_timeout_s)
                if reached is None:
                    outcome = "stopped"
                    break
                if not reached:
                    unsettled += 1
                    log.warn(f'room sweep: head did not settle at '
                             f'{math.degrees(target_yaw):.0f} deg')
                time.sleep(settle_s)
                if not self._plan_is(plan):
                    outcome = "stopped"
                    break
                got = at_stop(target_yaw)
                if got is False:
                    outcome = "aborted"
                    break
                done += 1
                if got == "done":           # the caller has what it needs
                    break
                if not self._plan_is(plan):   # stopped while that view was taken
                    outcome = "stopped"
                    break
        finally:
            if plan is not None and self._plan_is(plan):
                cur = self.head_pose() or [0.0, pitch, 0.0]
                self._start_plan(*hm.look_plan(cur, (0.0, pitch, 0.0), hold_s=1.0),
                                 "room sweep: centre", quiet=True)
        res = {"ok": outcome is None, "stops": done, "of": len(yaws),
               "unsettled": unsettled}
        if outcome == "stopped":
            res["error"] = "the sweep was stopped"
        elif outcome == "aborted":
            res["error"] = "the sweep was cut short"
        return res

    def stop_head(self):
        with self._lock:
            had = self._plan is not None
            self._plan = None
        return had

    def head_moving(self):
        with self._lock:
            return self._plan is not None

    def _head_tick(self):
        with self._lock:
            plan = self._plan
            if plan is None:
                return
            t = time.monotonic() - plan[0]
            if t >= plan[2] or self._estopped():
                self._plan = None
                return
        _, yaw, pitch, roll, speed = hm.frame_at(plan[1], t)
        cmd = HeadCmd()
        cmd.servos = [self._servo(yaw, speed), self._servo(pitch, speed),
                      self._servo(roll, speed)]
        cmd.eye_pwm = [0, 0]
        self.head_pub.publish(cmd)

    @staticmethod
    def _servo(location, speed):
        s = ServoCmd()
        s.enabled = True
        s.target_location = float(location)
        s.target_speed = float(speed)
        s.target_acceleration = 4.0
        s.target_torque = 0.0
        return s

    # --- status -----------------------------------------------------------------

    def status(self):
        """A compact, speakable snapshot of the robot's health."""
        out = {}
        est = self._estopped()
        out["estop"] = "unknown" if est is None else ("engaged" if est else "clear")
        with self._lock:
            low = self._low_state[1] if self._fresh(self._low_state) else None
            jet = self._jetson[1] if self._fresh(self._jetson) else None
        if low is not None:
            servos = [s for s in low.servo_state if s.current_voltage > 0.5]
            if servos:
                hot = max(servos, key=lambda s: s.current_temperature)
                out["hottest_servo_c"] = int(hot.current_temperature)
                out["servo_voltage_min"] = round(min(s.current_voltage for s in servos), 1)
                out["servos_reporting"] = f"{len(servos)}/{len(low.servo_state)}"
            out["back"] = ("calibrated" if low.back_state.is_calibrated
                           else "not calibrated (your calibrate_back skill does that)")
            out["back_height_m"] = round(float(low.back_state.current_position), 3)
        else:
            out["motor_boards"] = "not reporting"
        if jet is not None:
            out["cpu_c"] = round(jet.cpu_temp)
            out["gpu_c"] = round(jet.gpu_temp)
            out["ram_used_pct"] = round(jet.ram_usage_percent)
            out["power_w"] = round(jet.power_draw_watts, 1)
            out["wifi"] = (f"{jet.wifi_ssid} {jet.wifi_signal_percent}%"
                           if jet.wifi_connected else "disconnected")
        out["head"] = "reporting" if self.head_pose() is not None else "not reporting"
        with self._lock:
            task = self._task
            learned = self._fresh(self._groot)
        out["doing"] = task["description"] if task is not None else "nothing right now"
        # Not a fault: he said "I can't move, the GR00T client isn't running".
        out["learned_pick_up_tasks"] = "ready" if learned else LEARNED_OFF
        return out

    # --- GR00T task -------------------------------------------------------------

    def _on_groot(self, msg):
        try:
            data = ast.literal_eval(msg.data)   # groot_client publishes str(dict)
        except (ValueError, SyntaxError, MemoryError, RecursionError):
            return
        if not isinstance(data, dict):
            return
        active = bool(data.get("active")) or data.get("state") in ("ACTIVE", "CONNECTING")
        event = None
        with self._lock:
            was = self._fresh(self._groot) and bool(self._groot[1].get("active")
                                                    or self._groot[1].get("state")
                                                    in ("ACTIVE", "CONNECTING"))
            self._groot = (time.monotonic(), data)
            # Only a start counts: a status still active just after one of our
            # own tasks ended is that task winding down.
            if active and not was and self._outside_run is None and self._task is None:
                # Running with no task of ours behind it: ab_trial, an operator.
                self._outside_run = str(data.get("task") or "")
                what = f' "{self._outside_run}"' if self._outside_run else ""
                event = f"the GR00T policy started{what} (started from outside, not by you)"
            elif not active and self._outside_run is not None:
                what = f' "{self._outside_run}"' if self._outside_run else ""
                self._outside_run = None
                event = f"the GR00T policy run{what} ended"
        if event:
            self._event(event)

    def _event(self, text):
        """Note something the body did or that happened to it (any thread)."""
        with self._lock:
            self._events.append((time.monotonic(), text))
        cb = self.on_event
        if cb is not None:
            try:
                cb(text)
            except Exception:   # noqa: BLE001 - a log hook must not break the body
                pass

    @staticmethod
    def _task_name(task):
        """'come over (started because Danny waved at you)', for event texts."""
        origin = task.get("origin")
        return f"{task['description']} (started because {origin})" if origin \
            else task["description"]

    def _origin(self, origin, caller=None):
        """What started a task: ``origin`` as given, else whoever asked."""
        if origin:
            return origin
        if caller is None and self._caller is not None:
            try:
                caller = self._caller() or {}
            except Exception:   # noqa: BLE001 - only a hint
                caller = {}
        name = (caller or {}).get("name") or ""
        return f"{name} asked you" if name else "you were asked"

    def task_running(self):
        with self._lock:
            return self._task is not None

    # --- a plan: several things in order (plan.py) ----------------------------------

    def plan_running(self):
        plan = self.plan
        return plan is not None and plan.running()

    def busy(self):
        """Moving, or between two steps of a plan."""
        return self.task_running() or self.plan_running()

    def here(self):
        """(x, y, yaw) on the map, or None."""
        return self.nav.pose() if self.nav is not None and self.nav.localized() else None

    @contextlib.contextmanager
    def plan_step(self):
        """This thread's tool calls carry out the running plan's current step.
        Yields an object whose ``task`` is the movement they started, if any.
        Once that plan is stopped they can't start one any more."""
        self._step.now = now = SimpleNamespace(task=None, plan=self.plan)
        try:
            yield now
        finally:
            self._step.now = None

    def _plan_refusal(self):
        """Why something other than the plan, or a step of a plan that was
        stopped meanwhile, can't move him now; None if it can."""
        now = getattr(self._step, "now", None)
        if now is not None:
            return None if now.plan is not None and now.plan.running() else \
                {"error": "the plan was stopped"}
        if self.plan_running():
            return {"error": "already doing a task: working through a plan. To change it, "
                             "call plan (add, skip or cancel)", "busy": True}
        return None

    def _note_step(self, task):
        """``task`` was just started: by a step of the plan? A stop that came
        since the check in _plan_refusal found nothing to stop, so look again."""
        now = getattr(self._step, "now", None)
        if now is None:
            return False
        now.task = task
        if now.plan is None or now.plan.ended is not None:
            self.task_stop("stopped")
        return True

    def wait_task(self, task, alive):
        """Block until ``task`` ends: (went well, what was said), or None once
        ``alive()`` is false."""
        while alive():
            if task.get("result") is not None:
                return task["result"]
            time.sleep(0.1)
        return None

    def skip_task(self):
        """Stop what the current step does, and go on with the plan."""
        if self.task_running():
            self.task_stop("skipped")
        self.stop_head()

    def end_plan(self, why):
        """Give up the plan, if one runs; True if it did. Stops nothing itself."""
        plan = self.plan
        if plan is None or not plan.running():
            return False
        plan.end(why)
        return True

    def plan_over(self, plan):
        """The runner is through with ``plan``."""
        if plan.origin is not None:
            self._last_origin = plan.origin
        if self.plan is plan:
            self.plan = None
        asked = f' {plan.who} asked for' if plan.who else ''
        left = plan.left()
        self._event(f'the plan{asked} ("{plan.request}") ' + (
            f'ended early ({plan.ended}), without: {"; ".join(left)}' if left
            else "is done"))

    def _start_refusal(self):
        """Why a task can't start now, as an error dict, or None. ``busy``
        marks the ones that pass by themselves: something else is running
        (a timer's skill is then tried again, see _run_job)."""
        if self._estopped():
            return {"error": "the e-stop is engaged; it has to be cleared first"}
        with self._lock:
            groot = self._groot[1] if self._fresh(self._groot) else None
            running = self._task
        if groot is None:
            return {"error": "the GR00T policy client isn't running "
                             "(launch with launch_groot:=true)"}
        if running is not None:
            return {"error": f"already doing a task: {running['description']}", "busy": True}
        if groot.get("state") not in ("IDLE",):
            return {"error": f"the policy client is {groot.get('state')}, not idle",
                    **({"busy": True} if groot.get("state") in ("ACTIVE", "CONNECTING") else {})}
        return None

    def task_stop(self, why="stopped"):
        with self._lock:
            task, self._task = self._task, None
            if task is not None:
                task["cancel"].set()   # under the lock: the worker publishes nothing after
                self._last = (time.monotonic(), task["description"], why)
                task["result"] = (False, why)
        self.activate_pub.publish(Bool(data=False))
        if task is None:
            return {"ok": True, "result": "no task was running"}
        self.node.get_logger().warn(f'task {why}: "{task["description"]}"')
        self._event(f"{self._task_name(task)} was stopped: {why}")
        return {"ok": True, "result": f"stopped: {task['description']}"}

    def _on_takeover(self, msg):
        with self._lock:
            task, self._task = self._task, None
            if task is not None:
                task["cancel"].set()
                self._last = (time.monotonic(), task["description"],
                              "handed to the VR operator")
        self.end_plan("handed to the VR operator")
        if task is not None:
            self.node.get_logger().warn(
                f'task handed to the VR operator: "{task["description"]}"')
            self._event(f"{self._task_name(task)} was handed to the VR operator")

    def task_status(self):
        with self._lock:
            groot = self._groot[1] if self._fresh(self._groot) else None
            task, last = self._task, self._last
        if groot is None:
            out = {"state": "idle" if task is None else "busy",
                   "learned_pick_up_tasks": LEARNED_OFF}
        else:
            out = {"state": groot.get("state", "unknown").lower(),
                   "active": bool(groot.get("active"))}
        if task is not None:
            out["task"] = task["description"]
            out["started_because"] = task.get("origin") or "unknown"
            out["elapsed_s"] = round(time.monotonic() - task["t0"])
            out["limit_s"] = round(task["limit_s"])
            out["stage"] = task["stage"]
            out["rounds_done"] = task["done"]
            out["rounds"] = task["rounds"]
        if last is not None:
            out["last"] = {"task": last[1], "result": last[2],
                           "ago_s": round(time.monotonic() - last[0])}
        if self.plan_running():
            out["plan"] = self.plan.listing()
        snap = self.activity()
        if snap.get("policy"):
            out["outside_policy_run"] = snap["policy"].get("task") or True
        if snap.get("holding"):
            out["holding"] = True
        if snap.get("watches"):
            out["watching"] = [w["who"] + (f" in the {w['place']}" if w["place"] else "")
                               for w in snap["watches"]]
        if snap.get("recent"):
            out["lately"] = [f"{r['ago_s']} s ago {r['text']}" for r in snap["recent"][-5:]]
        return out

    def activity(self):
        """What the body is doing, for the model (activity.describe words it)."""
        now = time.monotonic()
        with self._lock:
            task, plan, hold = self._task, self._plan, self._hold
            self._watches = [w for w in self._watches if w["until"] > now]
            watches = list(self._watches)
            timers = sorted(self._timers.items(), key=lambda kv: kv[1])
            jobs = dict(self._timer_jobs)
            outside = self._outside_run
            events = list(self._events)
        snap = {}
        if self.plan_running():
            snap["plan"] = self.plan.describe()
        if task is not None:
            snap["task"] = {"what": task["description"], "origin": task.get("origin"),
                            "elapsed_s": now - task["t0"], "stage": task.get("stage"),
                            "limit_s": task["limit_s"]}
        elif outside is not None and self.groot_active():
            snap["policy"] = {"task": outside}
        if plan is not None and plan[3] not in ("errand",):
            snap["head"] = plan[3]
        if hold is not None and not hold.get("empty"):
            snap["holding"] = True
        if watches:
            snap["watches"] = [{"who": w["who"], "place": w["place"],
                                "left_s": w["until"] - now} for w in watches]
        if timers:
            snap["timers"] = [{"label": k, "remaining_s": v - now,
                               "runs": (jobs.get(k) or {}).get("skill")} for k, v in timers]
        if events:
            snap["recent"] = [{"ago_s": round(now - t), "text": text} for t, text in events]
        return snap

    def stop_watching(self, who=None):
        """Cancel "tell me when you see ..." watches: those for ``who``, or the
        only one."""
        with self._lock:
            now = time.monotonic()
            self._watches = [w for w in self._watches if w["until"] > now]
            if not self._watches:
                return {"error": "I'm not watching for anyone"}
            if who:
                gone = [w for w in self._watches
                        if errand.normalize(who) in errand.normalize(w["who"])]
            elif len(self._watches) == 1:
                gone = list(self._watches)
            else:
                return {"error": "I'm watching for more than one; say who: "
                        + ", ".join(w["who"] for w in self._watches)}
            if not gone:
                return {"error": f"I'm not watching for {who}"}
            self._watches = [w for w in self._watches if w not in gone]
        return {"ok": True, "stopped_watching": [w["who"] for w in gone]}

    def _task_tick(self):
        if self._estopped():
            self.end_plan("the e-stop engaged")
        with self._lock:
            task = self._task
        if task is None:
            return
        limit = task["limit_s"]
        if time.monotonic() - task["t0"] > limit:
            self.task_stop("timed out")
            self._announce(f"I stopped {task['description']}; it took longer than "
                           f"{round(limit)} seconds.")
        elif self._estopped():
            self.task_stop("e-stopped")

    # --- skills: plans of GR00T tasks ---------------------------------------------

    def run_skill(self, plan, origin=None):
        """Start a plan from ``skills.resolve`` on a worker thread. ``origin``:
        what started it, worded to follow "because" ("the dinner timer went
        off"); default: whoever asked.

        ``plan``: {"name", "title", "rounds", "say": {progress, done, failed},
        "steps": [task-registry entries, each with "pose" (its start pose) and
        optionally its own "failed" sentence]}.
        """
        rounds, steps = int(plan["rounds"]), plan["steps"]
        if (refusal := self._plan_refusal() or self._start_refusal()):
            return refusal
        if self.holding():
            return {"error": "I'm holding something; say 'let go' first"}
        limit_s = rounds * sum(s["max_s"] * s["attempts"] + self.pose_timeout_s
                               for s in steps) + 30.0
        task = {"description": plan["title"], "t0": time.monotonic(),
                "limit_s": limit_s, "cancel": threading.Event(),
                "stage": "start pose", "rounds": rounds, "done": 0, "plan": plan,
                "origin": self._origin(origin)}
        with self._lock:
            if self._task is not None:
                return {"error": f"already doing a task: {self._task['description']}",
                        "busy": True}
            self._task = task
        # In a plan, what it picked up is for the steps that follow.
        task["keep"] = self._note_step(task) and steps[-1].get("holds_object") \
            and not self.plan.last_step()
        self.stop_head()
        threading.Thread(target=self._mission, args=(task,), name=plan["name"],
                         daemon=True).start()
        self.node.get_logger().warn(f'skill {plan["name"]} started ({task["origin"]}): '
                                    f'{rounds} round(s) of {[s["id"] for s in steps]}')
        return {"ok": True, "started": plan["title"], "rounds": rounds,
                "limit_s": round(limit_s)}

    def _live(self, task, pub, msg):
        """Publish for the mission only while it is still the running task."""
        with self._lock:
            if task["cancel"].is_set() or self._task is not task:
                return False
            pub.publish(msg)
        return True

    def _stage(self, task, name):
        with self._lock:
            task["stage"] = name
        self.node.get_logger().warn(f'{task["description"]}: {name}')

    def _state22(self):
        """The measured joints in the policy's 22D order (base left at 0), or None."""
        with self._lock:
            low = self._low_state[1] if self._fresh(self._low_state) else None
        if low is None:
            return None
        s = [0.0] * 22
        s[6] = float(low.back_state.current_position)
        s[7:13] = [float(low.servo_state[i].current_location) for i in range(6)]
        s[13:19] = [float(low.servo_state[i].current_location) for i in range(6, 12)]
        s[19:22] = [float(low.servo_state[i].current_location) for i in range(12, 15)]
        return s

    def _accepts_timeout(self, step):
        """A timed-out step still counts when its accept_on_timeout clauses hold."""
        clauses, state = step.get("accept_on_timeout"), self._state22()
        return bool(clauses) and state is not None and \
            task_registry.check(clauses, task_registry.state_getter(state))

    def _pose_msgs(self, pose):
        def arm(targets):
            a = ArmCmd()
            a.joint_cmd = [self._servo_cfg(t, GRIP_CFG if i == 5 else ARM_CFG)
                           for i, t in enumerate(targets)]
            return a
        head = HeadCmd()
        head.servos = [self._servo_cfg(t, HEAD_CFG) for t in pose["head"]]
        head.eye_pwm = [0, 0]
        back = BackCmd()
        back.position, back.velocity, back.acceleration = \
            float(pose["back"]), BACK_VEL, BACK_ACCEL
        return [arm(pose["left_arm"]), arm(pose["right_arm"]), head, back]

    @staticmethod
    def _servo_cfg(target, cfg):
        s = ServoCmd()
        s.enabled = True
        s.target_location = float(target)
        s.target_speed, s.target_acceleration, s.target_torque = (float(v) for v in cfg)
        return s

    def _hold_pose(self, task, pose, seconds, until_settled):
        """Publish a start pose at 50 Hz. False if cancelled; else True, or
        with ``until_settled`` True once he is there and None if the time ran
        out first."""
        msgs = self._pose_msgs(pose)
        target = list(pose["left_arm"]) + list(pose["right_arm"]) + list(pose["head"])
        tol = [GRIP_TOL if i in (5, 11) else POSE_TOL for i in range(15)]
        end = time.monotonic() + seconds
        settled = None
        while time.monotonic() < end:
            for pub, msg in zip(self.pose_pubs, msgs):
                if not self._live(task, pub, msg):
                    return False
            if until_settled:
                with self._lock:
                    low = self._low_state[1] if self._fresh(self._low_state) else None
                if low is not None and all(
                        abs(low.servo_state[i].current_location - target[i]) < tol[i]
                        for i in range(15)) and abs(
                        low.back_state.current_position - pose["back"]) < BACK_TOL:
                    settled = settled or time.monotonic()
                    if time.monotonic() - settled > 0.3:
                        return True
                else:
                    settled = None
            task["cancel"].wait(0.02)
        if task["cancel"].is_set():
            return False
        return None if until_settled else True

    def _pose_off(self, pose):
        """The joint furthest from ``pose`` for its tolerance: (error in
        tolerances, name, error, unit); (inf, why, None, None) when the joints
        aren't reporting."""
        with self._lock:
            low = self._low_state[1] if self._fresh(self._low_state) else None
        if low is None or len(low.servo_state) < 15:
            return math.inf, "the arms aren't reporting their position", None, None
        target = list(pose["left_arm"]) + list(pose["right_arm"]) + list(pose["head"])
        back = abs(float(low.back_state.current_position) - float(pose["back"]))
        worst = (back / BACK_TOL, "back", back, "m")
        for i, want in enumerate(target):
            err = abs(float(low.servo_state[i].current_location) - float(want))
            tol = GRIP_TOL if i in (5, 11) else POSE_TOL
            if err / tol > worst[0]:
                worst = (err / tol, POSE_JOINTS[i], err, "rad")
        return worst

    def _pose_reset(self, task, pose, what=None):
        """Deactivate the client and move back, arms and head to a start pose
        (the back too: a stopped client used to drop it to 0). True once
        there, False if cancelled. Not there when the time is up: a little
        off (within POSE_GIVE_UP tolerances) he goes on and notes it; further
        off raises _PoseError, and the policy is not started from there.
        ``what``: the task this is the start of, for that note."""
        self._stage(task, "start pose")
        if not self._live(task, self.activate_pub, Bool(data=False)):
            return False
        task["cancel"].wait(0.3)
        # A folded start pose and an arm hanging (forearm down, elbow > 1 rad):
        # let the gesture node fold it first (a checked, smooth move; it refuses
        # while anything else holds the arms, and then this does it all).
        state = self._state22()
        hanging = state is not None and (state[9] > 1.0 or state[15] > 1.0)
        if hanging and all(float(pose[a][2]) < -1.0 for a in ("left_arm", "right_arm")):
            res = self.play_gesture("rest:folded", origin=f'start of {task["description"]}')
            if res.get("seconds"):
                if task["cancel"].wait(float(res["seconds"]) + 0.2):
                    return False
        got = self._hold_pose(task, pose, self.pose_timeout_s, until_settled=True)
        if got is not None:
            return got
        ratio, joint, err, unit = self._pose_off(pose)
        if ratio <= 1.0:               # there, only never still for long enough
            return True
        if err is None:
            raise _PoseError(f"I couldn't get into the start pose ({joint})")
        if ratio > POSE_GIVE_UP:
            raise _PoseError(f"I couldn't get into the start pose "
                             f"({joint} is {err:.2f} {unit} off)")
        what = what or task["description"]
        self.node.get_logger().warn(
            f'{what}: start pose not reached in {self.pose_timeout_s:.0f} s, '
            f'{joint} is {err:.3f} {unit} off; starting anyway')
        self._event(f"started {what} off its start pose ({joint} {err:.2f} {unit} off)")
        return True

    def _run_stage(self, task, step, activate):
        """Run one GR00T task until the client reports it done.

        Returns "done", "timeout", "cancelled", or a failure reason."""
        text, limit_s = step["text"], step["max_s"]
        t0 = time.monotonic()
        if not self._live(task, self.task_pub, String(data=text)):
            return "cancelled"
        if activate:
            if not self._live(task, self.activate_pub, Bool(data=True)):
                return "cancelled"
            # Keep holding the start pose until the client publishes its own
            if not self._hold_pose(task, step["pose"], 0.3, until_settled=False):
                return "cancelled"
        while True:
            if task["cancel"].wait(0.1):
                return "cancelled"
            if self._estopped():
                return "the e-stop engaged"
            el = time.monotonic() - t0
            with self._lock:
                entry = self._groot if self._fresh(self._groot) else None
            grace = ACTIVATE_GRACE_S if activate else STATE_STALE_S
            if entry is None:
                if el > grace:
                    return "the policy client stopped reporting"
            else:
                recv, g = entry
                state = g.get("state")
                if el > grace and state != "ACTIVE":
                    return f"the policy client went {str(state).lower()}"
                # Only a status sent after the switch counts (it is published at 1 Hz)
                if (el > 2.0 and recv > t0 + 1.5 and state == "ACTIVE"
                        and g.get("task") == text and g.get("task_done")):
                    return "done"
            if el > limit_s:
                return "timeout"

    def _mission(self, task):
        try:
            msg = self._run_plan(task)
        except _PoseError as e:
            msg = f"I stopped {task['description']}: {e}."
        except Exception as e:   # noqa: BLE001 - never leave the client running
            self.node.get_logger().error(f'{task["description"]} crashed: {e!r}')
            msg = "Something went wrong, so I stopped."
        if msg is None:          # cancelled: task_stop already deactivated
            return
        ok = task.get("ok", False)
        if ok and task.get("keep"):
            res = self.start_hold()
            ok = res == "ok"
            msg = "I've got it." if ok else f"I can't keep hold of it: {res}."
        with self._lock:
            if self._task is not task or task["cancel"].is_set():
                return
            task["cancel"].set()
            self._task = None
            self._last = (time.monotonic(), task["description"], msg)
            self.activate_pub.publish(Bool(data=False))
        self.node.get_logger().warn(f'{task["description"]} ended: {msg}')
        self._event(f'{self._task_name(task)} ended: "{msg}"')
        self._announce(msg)
        task["result"] = (ok, msg)
        if msg.startswith(("I stopped", "Something went wrong")):
            # after the client reports idle (its status is 1 Hz)
            self.play_gesture_later("shrug", delay_s=3.0, origin="reflex: task failed")

    def _run_plan(self, task):
        """The sequence; returns what to announce, or None if cancelled."""
        log = self.node.get_logger()
        plan = task["plan"]
        rounds, steps, say = task["rounds"], plan["steps"], plan.get("say") or {}

        def spoken(template, step=None, rnd=0):
            return template.format(count=task["done"], round=rnd, rounds=rounds,
                                   step=(step or {}).get("id", "").replace("_", " "))

        def named(step):
            return step["id"].replace("_", " ")

        if not self._pose_reset(task, steps[0]["pose"], named(steps[0])):
            return None
        active = False
        for rnd in range(1, rounds + 1):
            for i, step in enumerate(steps):
                last_step = rnd == rounds and i == len(steps) - 1
                for attempt in range(1, step["attempts"] + 1):
                    self._stage(task, f"round {rnd} of {rounds}: {step['id']} "
                                      f"(attempt {attempt})")
                    res = self._run_stage(task, step, activate=not active)
                    active = True
                    if res == "cancelled":
                        return None
                    if res == "done":
                        break
                    if res != "timeout":
                        return f"I stopped {task['description']}: {res}."
                    if self._accepts_timeout(step):
                        log.warn(f"{step['id']} timed out but its accept_on_timeout "
                                 "condition holds; counting it")
                        if not step["holds_object"]:
                            # Nothing in hand: safe to start the next step fresh
                            if not last_step:
                                nxt = steps[(i + 1) % len(steps)]
                                if not self._pose_reset(task, nxt["pose"], named(nxt)):
                                    return None
                            active = False
                        break
                    if attempt == step["attempts"]:
                        return spoken(step.get("failed") or say.get("failed")
                                      or "I couldn't finish {step}, so I stopped.",
                                      step, rnd)
                    log.warn(f"{step['id']} timed out; resetting and retrying")
                    if not self._pose_reset(task, step["pose"], named(step)):
                        return None
                    active = False
            with self._lock:
                task["done"] += 1
            if rnd < rounds and say.get("progress"):
                self._announce(spoken(say["progress"], rnd=rnd))
        task["ok"] = True
        return spoken(say.get("done") or "Done.", rnd=rounds)

    # --- errands: go / find / say / return on the house map ---------------------------

    def attach_navigation(self, nav, eyes, caller=None, detect=None):
        """``caller()`` -> {"name": voice name or '', "bearing": rad CCW+ in the
        body frame, or None} of whoever made the current request;
        ``detect(prompt, threshold)`` -> the nanoowl snapshot (find_object)."""
        self.nav, self.eyes, self._caller, self._detect = nav, eyes, caller, detect
        if hasattr(eyes, 'on_named'):
            eyes.on_named = self._on_sighting

    def run_errand(self, plan, caller_override=None, origin=None):
        """Start an errand plan (skills.resolve, kind errand) on a worker thread.
        ``caller_override``: who it is for when not the last speaker (a wave);
        ``origin``: what started it, as for run_skill."""
        if [next(iter(st)) for st in plan["steps"]] == ["release"]:
            # "let go": works with no map, and in the middle of anything.
            res = self.release_hold(why=self._origin(origin))
            return {"ok": True, "say": (plan.get("say") or {}).get("done") or "OK."} \
                if res == "ok" else {"error": res}
        if self.nav is None or self.eyes is None:
            return {"error": "I can't run errands: navigation isn't set up"}
        if self._estopped():
            return {"error": "the e-stop is engaged; it has to be cleared first"}
        if self.groot_active():
            return {"error": "the GR00T policy is running; stop it first", "busy": True}
        if (refusal := self._plan_refusal()):
            return refusal
        with self._lock:
            running = self._task
        if running is not None:
            return {"error": f"already doing a task: {running['description']}", "busy": True}
        kinds = [next(iter(st)) for st in plan["steps"]]
        # see / glance with no eyes: say so now, not after the drive there
        # (after a spot its report stands in, so that errand still runs).
        looks = [k for k in kinds if k in ("see", "glance", "spot", "patrol")]
        if looks and looks[0] in ("see", "glance") and \
                (self.picture is None or self.vision is None):
            return {"error": "I can't go and look right now: my eyes aren't connected "
                             "to the model that sees"}
        if "take" in kinds and self.holding():
            return {"error": "I'm already holding something; say 'let go' first"}
        if "home" in kinds and (why := self._home_refusal()):
            return {"error": why}
        if "hand_over" in kinds and "hold" not in kinds and not self.holding():
            return {"error": "I'm not holding anything"}
        if "task" in kinds:
            with self._lock:
                groot = self._groot[1] if self._fresh(self._groot) else None
            if groot is None or groot.get("state") != "IDLE":
                return {"error": "the GR00T policy client isn't ready" if groot is None
                        else f"the policy client is {str(groot.get('state')).lower()}, not idle"}
            if self.holding():
                return {"error": "I'm holding something; say 'let go' first"}
        try:
            ctx = errand.prepare(plan, self.nav, self.eyes)
        except errand.ErrandError as e:
            return {"error": str(e)}
        # In a plan "come back" means where the plan began, not where the last
        # of its errands did.
        ctx["previous_origin"] = (self.plan.origin if self.plan_running() else None) \
            or self._last_origin
        if caller_override is not None:
            ctx["caller"] = caller_override
        elif self._caller is not None:
            try:
                ctx["caller"] = self._caller() or {}
            except Exception:   # noqa: BLE001 - only a hint
                ctx["caller"] = {}
        if kinds == ["watch"]:                     # nothing to do now
            return self._add_watch(ctx)
        title = errand.fill(plan["title"], ctx)
        task = {"description": title, "t0": time.monotonic(),
                "limit_s": float(plan.get("limit_s") or 900.0),
                "cancel": threading.Event(), "stage": "starting", "rounds": 1,
                "done": 0, "plan": plan, "kind": "errand",
                "origin": self._origin(origin, ctx.get("caller"))}
        with self._lock:
            if self._task is not None:
                return {"error": f"already doing a task: {self._task['description']}",
                        "busy": True}
            self._task = task
        self._note_step(task)
        self.stop_head()
        threading.Thread(target=self._errand, args=(task, ctx), name=plan["name"],
                         daemon=True).start()
        self.node.get_logger().warn(f'errand {plan["name"]} started ({task["origin"]}): {title}')
        out = {"ok": True, "started": title}
        # A skill's say.started: for the model with the start result, where
        # "started" alone reads as done (calibrate_back: "All done!" at once).
        if (note := (plan.get("say") or {}).get("started")):
            out["note"] = errand.fill(note, ctx)
        if ctx.get("place"):
            out["place"] = ctx["place"]
        if "last_seen_ago_min" in ctx:
            out["last_seen"] = f"{ctx['place']}, {ctx['last_seen_ago_min']} min ago"
        return out

    def _errand(self, task, ctx):
        act, ok = _ErrandAct(self, task), False
        kinds = [next(iter(s)) for s in task["plan"]["steps"]]
        try:
            runner = errand.ErrandRunner(self.nav, self.eyes, act)
            msg = runner.run(task["plan"], ctx)
            origin, ok = runner.origin, errand.went_ok(task["plan"], runner.outcome)
            task["saw"] = runner.saw       # its words hold what the vision model wrote
        except Exception as e:   # noqa: BLE001 - the robot must not be left driving
            self.node.get_logger().error(f'{task["description"]} crashed: {e!r}')
            msg, origin = "Something went wrong, so I stopped.", None
        finally:
            act.release_head()
        # "Come back" means back from the last errand that drove somewhere: a
        # small move, taking or letting go of something, a no-go zone leave it be.
        if origin is not None and task["plan"]["name"] != "go_back" and \
                any(k in errand.MOVING for k in kinds):
            self._last_origin = origin
            if self.plan_running() and self.plan.origin is None:
                self.plan.origin = origin      # he didn't know where he was before
        with self._lock:
            self._reply_wait = None
        # A task step leaves the client active. Stood down whatever its status
        # last said: one that stopped coming is how such a step can fail.
        if ("task" in kinds or self.groot_active()) and not self.task_running_other(task):
            self.activate_pub.publish(Bool(data=False))
        if msg is None:          # cancelled: task_stop already said why
            return
        with self._lock:
            if self._task is not task or task["cancel"].is_set():
                return
            task["cancel"].set()
            self._task = None
            self._last = (time.monotonic(), task["description"], msg)
        self.node.get_logger().warn(f'{task["description"]} ended: {msg}')
        self._event(f'{self._task_name(task)} ended: "{msg}"')
        self._announce(msg)
        task["result"] = (ok, msg)

    def task_running_other(self, task):
        with self._lock:
            return self._task is not None and self._task is not task

    # --- errand helpers: answers, GR00T inside an errand, holding, watches ----------------

    def wants_reply(self):
        """An errand is waiting for someone's answer (agent_node routes the next
        transcript here instead of to the LLM)."""
        with self._lock:
            return self._reply_wait is not None

    def give_reply(self, text):
        with self._lock:
            wait = self._reply_wait
        if wait is None:
            return False
        wait[1].append(text)
        wait[0].set()
        return True

    def _listen(self, task, seconds):
        event, got = threading.Event(), []
        with self._lock:
            self._reply_wait = (event, got)
        try:
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                if event.wait(0.1):
                    return " ".join(got)
                if task["cancel"].is_set():
                    return None
            return ""
        finally:
            with self._lock:
                if self._reply_wait is not None and self._reply_wait[0] is event:
                    self._reply_wait = None

    def _errand_task(self, task, task_id):
        """Run one trained GR00T task inside an errand, where Alfie is. 'ok' (the
        client is left ACTIVE: a hold step or the errand's end stands it down),
        None if cancelled, else why not."""
        try:
            tasks = task_registry.load(task_registry.default_path())
        except (OSError, ValueError) as e:
            return f"the task registry didn't load ({e})"
        entry = tasks.by_id(task_id)
        if entry is None:
            return f"I wasn't trained to {task_id.replace('_', ' ')}"
        step = dict(entry, pose=tasks.start_pose(entry))
        try:
            return self._errand_attempts(task, task_id, step)
        except _PoseError as e:        # (the errand's end stands the client down)
            return str(e)

    def _errand_attempts(self, task, task_id, step):
        name = task_id.replace("_", " ")
        if not self._pose_reset(task, step["pose"], name):
            return None
        active = False
        for attempt in range(1, step["attempts"] + 1):
            self._stage(task, f"{task_id} (attempt {attempt})")
            t0 = time.time()
            res = self._run_stage(task, step, activate=not active)
            self._log_attempt(task, task_id, attempt, res, t0)
            active = True
            if res == "cancelled":
                return None
            if res == "done":
                return "ok"
            if res != "timeout":
                return res
            if self._accepts_timeout(step):
                return "ok"
            if attempt < step["attempts"]:
                if not self._pose_reset(task, step["pose"], name):
                    return None
                active = False
        return f"I couldn't {name}"

    def _log_attempt(self, task, task_id, attempt, res, t0):
        """One line per GR00T attempt inside an errand, for the training data:
        ~/alfie_logs/groot_attempts.jsonl (time, errand, task, outcome, place).
        A failed one is the moment for a VR takeover correction."""
        import json
        import os
        place = None
        if self.nav is not None:
            pose = self.nav.pose()
            if pose is not None:
                place = self.nav.places.nearest(pose[0], pose[1])[0]
        line = {"t": round(t0, 1), "duration_s": round(time.time() - t0, 1),
                "errand": task["description"], "task": task_id, "attempt": attempt,
                "result": res, "place": place}
        if not ATTEMPT_LOG:
            return
        try:
            path = os.path.expanduser(ATTEMPT_LOG)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "a") as f:
                f.write(json.dumps(line) + "\n")
        except OSError as e:
            self.node.get_logger().warn(f"attempt log failed: {e}")

    def ask_person(self, question, seconds):
        """Say ``question`` and wait for whoever answers (the next transcript, no
        wake word): the text, '' for no answer, None if another errand is
        already listening. Not for a tool thread that must stay quick."""
        with self._lock:
            if self._reply_wait is not None:
                return None
        self._announce(question)
        end = time.monotonic() + 15.0
        time.sleep(0.5)
        while self._speech_busy is not None and self._speech_busy() and time.monotonic() < end:
            time.sleep(0.1)
        return self._listen({"cancel": threading.Event()}, seconds)

    def holding(self):
        with self._lock:
            return self._hold is not None

    def start_hold(self):
        """Hold the arms and back where they are (an item in hand) on the mux's
        ``hold`` source, then stand the policy client down: its servo disable
        no longer reaches the arms. Lasts until release_hold or the e-stop."""
        with self._lock:
            low = self._low_state[1] if self._fresh(self._low_state) else None
        if low is None:
            return "the arms aren't reporting their position"
        joints = [float(low.servo_state[i].current_location) for i in range(12)]
        # Grippers a little more closed than measured, to keep squeezing.
        grip = [joints[5] + GRIP_SQUEEZE if joints[5] > 0.1 else joints[5],
                joints[11] + GRIP_SQUEEZE if joints[11] > 0.1 else joints[11]]
        hold = {"stop": threading.Event(), "joints": joints, "grip": grip,
                "back": float(low.back_state.current_position)}
        with self._lock:
            if self._hold is not None:
                self._hold["stop"].set()
            self._hold = hold
        threading.Thread(target=self._hold_loop, args=(hold,), daemon=True).start()
        time.sleep(0.3)                         # the hold wins at the mux first
        self.activate_pub.publish(Bool(data=False))
        self.node.get_logger().warn(f'holding: grippers {grip[0]:.2f} / {grip[1]:.2f}')
        return "ok"

    def _hold_yield(self, hold):
        """While someone above the hold drives an arm or the back (the mux
        says who), hold it where it is now: once they let go it stays where
        they left it instead of going back to where the hold began. The
        gripper squeezes as in start_hold. Nothing changes while the mux says
        nothing (never heard, or not lately)."""
        with self._lock:
            mux = self._mux[1] if self._mux is not None and \
                time.monotonic() - self._mux[0] < MUX_STALE_S else None
            low = self._low_state[1] if self._fresh(self._low_state) else None
        if mux is None or low is None:
            return

        def theirs(part):
            owner = mux.get(part)
            return owner is not None and owner != "hold" and owner not in BELOW_HOLD

        joints, grip = list(hold["joints"]), list(hold["grip"])
        for side, (part, first) in enumerate((("left_arm", 0), ("right_arm", 6))):
            if theirs(part):
                at = [float(low.servo_state[first + i].current_location) for i in range(6)]
                joints[first:first + 6] = at
                grip[side] = at[5] + GRIP_SQUEEZE if at[5] > 0.1 else at[5]
                hold["joints"], hold["grip"] = joints, grip
        if theirs("back"):
            hold["back"] = float(low.back_state.current_position)

    def _hold_loop(self, hold):
        while not hold["stop"].wait(0.02):
            if self._estopped():
                # The arms are limp and the item has fallen: end the hold, or a
                # reset would swing the arms back up to it.
                with self._lock:
                    if self._hold is hold:
                        self._hold = None
                self.node.get_logger().warn('e-stop: the hold is over')
                if not hold.get("empty"):
                    self._event("dropped what you were holding, because the e-stop engaged")
                return
            self._hold_yield(hold)
            j, g = hold["joints"], hold["grip"]
            arms = []
            for side, grip in ((j[0:5], g[0]), (j[6:11], g[1])):
                a = ArmCmd()
                a.joint_cmd = [self._servo_cfg(t, ARM_CFG) for t in side] + \
                    [self._servo_cfg(grip, GRIP_CFG)]
                arms.append(a)
            back = BackCmd()
            back.position, back.velocity, back.acceleration = hold["back"], BACK_VEL, BACK_ACCEL
            for pub, msg in zip(self.hold_pubs, arms + [back]):
                pub.publish(msg)

    def release_hold(self, why=None):
        """Open the grippers, then stop holding. 'ok' or why not."""
        with self._lock:
            hold = self._hold
        if hold is None:
            return "I'm not holding anything"
        hold["grip"] = [0.0, 0.0]
        time.sleep(1.5)
        hold["stop"].set()
        with self._lock:
            if self._hold is hold:
                self._hold = None
        self.node.get_logger().warn('released the hold')
        self._event("let go of what you were holding" + (f", because {why}" if why else ""))
        return "ok"

    # --- being handed something (errand step ``take``) ------------------------------------

    def reach_out(self, cancelled):
        """Right hand out in the carry pose, gripper open, on the mux's ``hold``
        source. 'ok', None if cancelled, or why not. put_away() ends it."""
        with self._lock:
            low = self._low_state[1] if self._fresh(self._low_state) else None
        if low is None:
            return "the arms aren't reporting their position"
        if not low.back_state.is_calibrated:
            return "my back isn't calibrated"
        try:
            pose = task_registry.load(task_registry.default_path()).pose("carry")
        except (OSError, ValueError, KeyError) as e:
            return f"I don't know the pose for it ({e})"
        joints = [float(s.current_location) for s in low.servo_state[:12]]
        if joints[2] > 1.0 or joints[8] > 1.0:        # hanging: fold first, as _pose_reset
            res = self.play_gesture("rest:folded", origin="hold out a hand")
            if "error" in res:
                return f"I couldn't fold my arms first: {res['error']}"
            end = time.monotonic() + float(res.get("seconds") or 0.0) + 0.3
            while time.monotonic() < end:
                if cancelled():
                    return None
                time.sleep(0.05)
            with self._lock:
                low = self._low_state[1]
            joints = [float(s.current_location) for s in low.servo_state[:12]]
        want = [float(v) for v in pose["right_arm"][:5]]
        hold = {"stop": threading.Event(), "joints": joints[:6] + want + [0.0],
                "grip": [joints[5], 0.0], "back": float(pose["back"]), "empty": True}
        with self._lock:
            if self._hold is not None:
                return "I'm already holding something"
            self._hold = hold
        threading.Thread(target=self._hold_loop, args=(hold,), daemon=True).start()
        end = time.monotonic() + REACH_TIMEOUT_S
        while time.monotonic() < end:
            if cancelled():
                # Stopped on the way out: the arm and the back stay where they
                # are this moment (put_away then opens the hand and lets go).
                with self._lock:
                    low = self._low_state[1]
                hold["joints"] = hold["joints"][:6] + [
                    float(low.servo_state[6 + i].current_location) for i in range(5)] + [0.0]
                hold["back"] = float(low.back_state.current_position)
                return None
            with self._lock:
                low, mine = self._low_state[1], self._hold is hold
            if not mine:
                return "my arm was stopped"
            if all(abs(float(low.servo_state[6 + i].current_location) - want[i]) < 0.1
                   for i in range(5)) and low.servo_state[11].current_location < 0.15:
                return "ok"
            time.sleep(0.05)
        return "my arm didn't get there"

    def close_hand(self, cancelled):
        """Close the right gripper in small steps until something stops it, then
        hold that. 'ok', 'empty' (closed on nothing), None if cancelled, or why."""
        with self._lock:
            hold = self._hold
        target, lagging, at = 0.0, 0, 0.0
        while hold is not None and target < GRIP_SHUT and lagging < 3:
            if cancelled():
                return None
            target = min(GRIP_SHUT, target + GRIP_STEP)
            hold["grip"] = [hold["grip"][0], target]
            time.sleep(GRIP_STEP_S)
            at = self._right_grip()
            lagging = lagging + 1 if target - at > GRIP_STALL else 0
        time.sleep(0.3)
        with self._lock:
            if hold is None or self._hold is not hold:
                return "my arm was stopped"
        at = self._right_grip()
        if at > GRIP_EMPTY:
            return "empty"
        hold["grip"] = [hold["grip"][0], at + GRIP_SQUEEZE]
        hold["empty"] = False
        self.node.get_logger().warn(f"took something: gripper {at:.2f}")
        return "ok"

    # --- the startup sequence again: fold the arms, calibrate the back -----------

    def _home_refusal(self):
        """Why the startup sequence can't be run now, or None."""
        if self.holding():
            return ("I'm holding something, and calibrating folds my arms: take it "
                    "from me or say 'let go' first")
        with self._lock:
            mux = self._mux[1] if self._mux is not None and \
                time.monotonic() - self._mux[0] < MUX_STALE_S else {}
        for part in ("left_arm", "right_arm", "back"):
            if mux.get(part) in OPERATORS:
                return ("someone is driving my " + part.replace("_", " ")
                        + " right now; calibrating would take it from them")
        return None

    @staticmethod
    def _init_unit():
        """(ActiveState, SubState) of the init service, or (None, None)."""
        try:
            out = _systemctl("show", INIT_UNIT, "-p", "ActiveState", "-p", "SubState")
        except (OSError, subprocess.SubprocessError):
            return None, None
        got = dict(line.split("=", 1) for line in out.stdout.splitlines() if "=" in line)
        return got.get("ActiveState"), got.get("SubState")

    @staticmethod
    def _init_failure():
        """What robot_init said went wrong, from its log, or ''."""
        try:
            out = subprocess.run(
                ["journalctl", "--user", "-u", INIT_UNIT, "-n", "60", "-o", "cat",
                 "--no-pager"], capture_output=True, text=True, timeout=10)
        except (OSError, subprocess.SubprocessError):
            return ""
        for line in reversed(out.stdout.splitlines()):
            if "Robot init FAILED:" in line:
                return line.split("Robot init FAILED:", 1)[1].strip().rstrip(".")
        return ""

    def home_back(self, cancelled):
        """Run the startup sequence again (robot_init, by restarting its
        service): head to zero, each arm folded into its tuck, the back down
        onto its limit switch and up to its working height. 'ok'; None when
        cancelled (the sequence is stopped where it is); else why it failed.
        A joint that sticks or a back fault latches the e-stop: that is the
        sequence's own doing, and said in the reason."""
        if (why := self._home_refusal()):
            return why
        log = self.node.get_logger()
        t0 = time.monotonic()
        try:
            run = _systemctl("restart", INIT_UNIT)
        except (OSError, subprocess.SubprocessError) as e:
            return f"I couldn't start the calibration ({e})"
        if run.returncode != 0:
            return ("I couldn't start the calibration ("
                    + ((run.stderr or "").strip().splitlines() or ["no reason given"])[-1]
                    + ")")
        log.warn(f"back calibration: {INIT_UNIT} restarted (arms fold, then the back homes)")

        def failed():
            said = self._init_failure()
            stopped = self._estopped()
            return ((said or "the sequence failed")
                    + ("; the e-stop is on now, so someone has to look at me and clear it"
                       if stopped else ""))
        while True:
            if cancelled():
                with contextlib.suppress(OSError, subprocess.SubprocessError):
                    _systemctl("stop", INIT_UNIT)
                log.warn("back calibration: stopped")
                return None
            with self._lock:
                state = self._bringup[1] if self._bringup is not None and \
                    self._bringup[0] >= t0 else None
            if state == "failed":
                return failed()
            if state in ("waiting_groot", "ready"):
                break       # the motion is over; the rest is its startup sound
            waited = time.monotonic() - t0
            if waited > 3.0:
                # The unit itself, should the latched state not reach us.
                active, sub = self._init_unit()
                if active == "failed":
                    return failed()
                if active == "active" and sub == "exited":
                    break
            if waited > HOME_TIMEOUT_S:
                return f"it was not done after {HOME_TIMEOUT_S:.0f} seconds"
            time.sleep(0.5)
        with self._lock:
            low = self._low_state[1] if self._fresh(self._low_state) else None
        if low is not None and not low.back_state.is_calibrated:
            return "the sequence finished but my back still says it is not calibrated"
        log.warn(f"back calibration: done in {time.monotonic() - t0:.0f}s")
        return "ok"

    def _right_grip(self):
        with self._lock:
            return float(self._low_state[1].servo_state[11].current_location)

    def put_away(self):
        """End reach_out with nothing in hand: open the gripper and let go of the
        arm (the gesture node takes it to its rest posture)."""
        with self._lock:
            hold = self._hold
        if hold is None:
            return
        hold["grip"] = [hold["grip"][0], 0.0]
        time.sleep(1.0)
        hold["stop"].set()
        with self._lock:
            if self._hold is hold:
                self._hold = None

    def _add_watch(self, ctx):
        who, place = ctx["who"], ctx.get("place") or ""
        with self._lock:
            self._watches = [w for w in self._watches
                             if not (w["who"] == who and w["place"] == place)]
            self._watches.append({"who": who, "place": place,
                                  "until": time.monotonic() + WATCH_S})
        where = f" in the {place}" if place else ""
        return {"ok": True, "watching": who + where,
                "say": f"OK, I'll tell you when I see {who}{where}."}

    def _on_sighting(self, name, kind):
        """A known face or dog in view (Eyes, executor thread)."""
        now = time.monotonic()
        with self._lock:
            self._watches = [w for w in self._watches if w["until"] > now]
            hits = [w for w in self._watches if errand.normalize(w["who"]) ==
                    errand.normalize(name)]
        if not hits:
            return
        here = None
        if self.nav is not None and self.nav.localized():
            pose = self.nav.pose()
            if pose is not None:
                here = self.nav.places.nearest(pose[0], pose[1])[0]
        for w in hits:
            if w["place"] and w["place"] != here:
                continue
            with self._lock:
                if w in self._watches:
                    self._watches.remove(w)
            said = f"{w['who']} is in the {here}." if here else f"{w['who']} is here."
            self._event(f'saw {w["who"]}, as you were watching for, and said "{said}"')
            self._announce(said)

    def room_here(self):
        """The room drawn on the map that he is in, or None."""
        return self.nav.room_here() if self.nav is not None else None

    def remember_place(self, name, src="taught"):
        """Remember the robot's current map spot as ``name`` (rooms learned or
        recognized while navigation runs). The stored name, or None."""
        if self.nav is None or not self.nav.localized():
            return None
        pose = self.nav.pose()
        if pose is None:
            return None
        try:
            return self.nav.places.add(name, *pose, src=src)
        except (OSError, ValueError) as e:
            self.node.get_logger().warn(f'could not remember place {name!r}: {e}')
            return None

    def groot_active(self):
        """The policy client is running, whoever started it."""
        with self._lock:
            groot = self._groot[1] if self._fresh(self._groot) else None
        return bool(groot) and (bool(groot.get("active"))
                                or groot.get("state") in ("ACTIVE", "CONNECTING"))

    def groot_maybe_active(self):
        """The policy client is running, or may be: its last status said so
        and none has come since, for up to GROOT_UNSURE_S. For the stop path,
        where a status that stopped coming must not read as "nothing to stop"."""
        with self._lock:
            entry = self._groot
        if entry is None or time.monotonic() - entry[0] >= GROOT_UNSURE_S:
            return False
        return bool(entry[1].get("active")) or entry[1].get("state") in ("ACTIVE", "CONNECTING")

    def stop_all(self, why="stopped by voice"):
        """Stop the task, any GR00T run (whoever started it) and any head
        motion: the hard-wired stop path (no LLM) and the ``task`` tool's
        stop. Ends the plan he is working through, also between two steps.
        Holding, watches and timers are left alone: they don't move.

        The policy client is always told to stop (it ignores that while
        idle); "policy" is in the answer when it was, or may have been,
        running."""
        stopped = ["plan"] if self.end_plan(why) else []
        policy = self.groot_maybe_active()
        if self.task_running():
            self.task_stop(why)
            stopped.append("task")
        else:
            self.activate_pub.publish(Bool(data=False))
            if policy:
                stopped.append("policy")
        if self.stop_head():
            stopped.append("head")
        self.stop_gestures()
        return stopped

    # --- timers -----------------------------------------------------------------

    def timer_set(self, seconds, label, skill=None, args=None, every_s=None, remind=None):
        """A countdown that announces (``remind``: what to remind of), or with
        ``skill`` runs that skill (args) when it fires; ``every_s`` repeats it."""
        remind = " ".join(str(remind or "").split()).rstrip(".")
        label = " ".join((label or "").split()) or remind or (
            str(skill).replace("_", " ") if skill else "timer")
        seconds = float(seconds)
        if seconds <= 0 or seconds > TIMER_MAX_S:
            return {"error": "timers can run from 1 second to 60 days"}
        if every_s is not None and float(every_s) < 60:
            return {"error": "repeats can be every minute at most"}
        with self._lock:
            if label in self._timers:              # "tea", "tea 2", "tea 3": the first free
                n = 2
                while f"{label} {n}" in self._timers:
                    n += 1
                label = f"{label} {n}"
            self._timers[label] = time.monotonic() + seconds
            self._timer_jobs.pop(label, None)      # (left by an earlier one of this name)
            self._timer_says.pop(label, None)
            if skill or every_s:
                self._timer_jobs[label] = {"skill": skill, "args": dict(args or {}),
                                           "every_s": float(every_s) if every_s else None,
                                           "retries": 0}
            if remind:
                self._timer_says[label] = remind
        self._save_timers()
        out = {"ok": True, "label": label, "seconds": round(seconds)}
        if seconds > 3600:
            out["at"] = _clock(time.time() + seconds)
        if skill:
            out["runs"] = skill
        if every_s:
            out["every_min"] = round(float(every_s) / 60)
        return out

    def timer_list(self):
        now = time.monotonic()
        with self._lock:
            items = sorted(self._timers.items(), key=lambda kv: kv[1])
        return {"timers": [{"label": k, "remaining_s": round(v - now),
                            "at": _clock(time.time() + v - now)} for k, v in items]}

    def timer_cancel(self, label=None):
        with self._lock:
            if not self._timers:
                return {"error": "no timers are running"}
            if label:
                # The one called exactly that, else the only one with it in its name.
                want = " ".join(label.lower().split())
                match = [k for k in self._timers if k.lower() == want] or \
                    [k for k in self._timers if want in k.lower()]
                if len(match) != 1:
                    return {"error": f"{len(match)} timers match '{label}'"}
                key = match[0]
            elif len(self._timers) == 1:
                key = next(iter(self._timers))
            else:
                return {"error": "more than one timer; say which"}
            del self._timers[key]
            self._timer_jobs.pop(key, None)
            self._timer_says.pop(key, None)
        self._save_timers()
        return {"ok": True, "cancelled": key}

    def _timer_tick(self):
        now = time.monotonic()
        if self._timers_wait and time.time() >= self._timers_wait:
            self._timers_wait = 0.0
            self._load_timers()
            self._save_timers()
        if now >= self._missed_at:
            self._missed_at = math.inf
            for text in self._missed:
                self._announce(text)
            self._missed = []
        with self._lock:
            due = [k for k, v in self._timers.items() if v <= now]
            jobs, says = {}, {}
            for k in due:
                job = self._timer_jobs.get(k)
                says[k] = self._timer_says.get(k)
                # A repeating one keeps its schedule: the next time is counted
                # from when this run was due, not from now or from a busy retry.
                base = job.pop("due", None) if job is not None else None
                if base is None:
                    base = self._timers[k]
                if job is not None and job["skill"]:
                    jobs[k] = dict(job, due=base)
                    if job["every_s"]:                 # stays armed whatever the run does
                        self._timers[k] = _next_due(base, job["every_s"], now)
                        job["retries"] = 0
                    else:
                        del self._timers[k], self._timer_jobs[k]
                elif job is not None:                  # a reminder that repeats
                    self._timers[k] = _next_due(base, job["every_s"], now)
                else:
                    del self._timers[k]
                    self._timer_says.pop(k, None)
        for label in due:
            if label in jobs:
                threading.Thread(target=self._run_job, args=(label, jobs[label]),
                                 daemon=True).start()
                continue
            self._event(_went_off(label))
            self._announce(_timer_line(label, says[label]))
        if due:
            self._save_timers()

    # Deadlines are monotonic while he runs (the clock may be set at any time) and
    # wall-clock in the file, which is what survives a restart.

    def _save_timers(self):
        if self._timers_path is None or self._timers_wait:   # the old ones aren't in yet
            return
        offset = time.time() - time.monotonic()

        def row(label, at):
            job = self._timer_jobs.get(label) or {}
            out = {"label": label, "at": at + offset, "remind": self._timer_says.get(label),
                   **{f: job.get(f) for f in ("skill", "args", "every_s")}}
            if job.get("due") is not None:     # a busy retry: its place in the schedule
                out["base"] = job["due"] + offset
            return out
        with self._lock:
            data = {"saved": time.time(),
                    "timers": [row(k, v) for k, v in self._timers.items()]}
            try:
                os.makedirs(os.path.dirname(self._timers_path) or ".", exist_ok=True)
                tmp = f"{self._timers_path}.tmp"
                with open(tmp, "w") as f:
                    json.dump(data, f, indent=1)
                os.replace(tmp, self._timers_path)
            except OSError as e:
                self.node.get_logger().warn(f"timers not saved: {e}")

    def _load_timers(self):
        """Take up the timers of the last run. One that came due meanwhile is
        said to have been missed; a skill is not run late (he would drive off
        at some odd hour), and a repeating one goes on from its next time."""
        if self._timers_path is None or not os.path.exists(self._timers_path):
            return
        try:
            with open(self._timers_path) as f:
                data = json.load(f)
            saved, items = float(data["saved"]), list(data["timers"])
            wall, mono = time.time(), time.monotonic()
            if wall < saved - 60.0:            # booted before the clock was set
                self._timers_wait = saved
                return
            for it in items:
                label, at, every = str(it["label"]), float(it["at"]), it.get("every_s")
                base = it.get("base")          # a busy retry was waiting: see _save_timers
                if wall - at > LATE_S:
                    self._missed.append(_missed_line(label, at, it))
                    if not every:
                        continue
                    due = float(base) if base is not None else at
                    at, base = due + math.ceil((wall - due) / float(every)) * float(every), None
                job = {"skill": it.get("skill"), "args": dict(it.get("args") or {}),
                       "every_s": float(every) if every else None, "retries": 0}
                if base is not None and every:
                    job.update(retries=1, due=mono + float(base) - wall)
                with self._lock:
                    self._timers.setdefault(label, mono + at - wall)
                    if it.get("skill") or every:
                        self._timer_jobs.setdefault(label, job)
                    if it.get("remind"):
                        self._timer_says.setdefault(label, str(it["remind"]))
        except (OSError, ValueError, KeyError, TypeError) as e:
            self.node.get_logger().warn(f"timers not restored: {e!r}")
            return
        if self._missed:
            self._missed_at = time.monotonic() + MISSED_AFTER_S
        self._save_timers()

    def _run_job(self, label, job):
        """A timer that runs a skill: retried every minute (up to 10 times)
        while something else is running (a refusal marked ``busy``). One that
        repeats was armed again when it fired (_timer_tick), so nothing that
        happens here can lose it, and a retry keeps ``due``, its place in the
        schedule."""
        runner = self.skill_runner
        origin = _went_off(label)
        try:
            res = runner(job["skill"], job["args"], origin) if runner \
                else {"error": "skills not loaded"}
        except Exception as e:   # noqa: BLE001 - this thread would die telling nobody
            self.node.get_logger().error(f'timer {label}: {job["skill"]} crashed: {e!r}')
            res = {"error": "something went wrong when I started it"}
        if not isinstance(res, dict):
            res = {}
        busy = bool(res.get("busy")) or "already doing a task" in str(res.get("error", ""))
        with self._lock:
            # (a repeating one cancelled while this ran stays cancelled)
            retry = busy and job["retries"] < 10 and \
                (not job["every_s"] or label in self._timer_jobs)
            if retry:
                self._timers[label] = time.monotonic() + 60.0
                self._timer_jobs[label] = dict(job, retries=job["retries"] + 1)
        if retry:
            self._save_timers()
            return
        if "error" in res:
            self._event(f"the {label} timer couldn't start {job['skill']}: {res['error']}")
            self._announce(f"I couldn't do the {label}: {res['error']}")
        elif res.get("say"):
            self._announce(res["say"])


def _went_off(label):
    """'the tea timer went off', 'the dinner timer went off'."""
    return f"the {label} went off" if "timer" in label else f"the {label} timer went off"


def _timer_line(label, remind=None):
    if remind:
        return f"Reminder: {remind}."
    return f"Your {label} is done." if "timer" in label else f"Your {label} timer is done."


def _clock(wall):
    """'6:30 PM', or 'Friday 6:30 PM' when it isn't today."""
    t = time.localtime(wall)
    text = time.strftime("%I:%M %p", t).lstrip("0")
    days = (wall - time.time()) / 86400.0
    if t[:3] == time.localtime()[:3]:
        return text
    return time.strftime("%A " if abs(days) < 6 else "%A %B %d, ", t) + text


def _missed_line(label, at, item):
    if item.get("skill"):
        return (f"I was off at {_clock(at)}, so I didn't do the {label}.")
    what = f"to remind you: {item['remind']}" if item.get("remind") else \
        f"when your {label if 'timer' in label else label + ' timer'} finished"
    return f"I was off at {_clock(at)} {what}."


def _systemctl(*args, timeout=30.0):
    """``systemctl --user`` (the agent runs as a user service, so the user's
    manager is reachable). The tests replace this."""
    env = dict(os.environ)
    env.setdefault("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
    return subprocess.run(["systemctl", "--user", *args], capture_output=True,
                          text=True, timeout=timeout, env=env)


class _ErrandAct:
    """errand.ErrandRunner's hands and voice for one running errand: the head
    on the agent's mux source and speech through announce, both only while the
    errand is still the running task."""

    def __init__(self, body, task):
        self.body, self.task = body, task
        self._plan = None

    def cancelled(self):
        with self.body._lock:
            return self.task["cancel"].is_set() or self.body._task is not self.task

    def stage(self, text):
        self.body._stage(self.task, text)

    def log(self, text):
        self.body.node.get_logger().info(f'{self.task["description"]}: {text}')

    def head(self):
        return self.body.head_pose()

    def look(self, yaw, pitch, timeout_s):
        """Turn the head and hold it there: True settled, False not within
        timeout_s, None cancelled."""
        if self.cancelled():
            return None
        if not self.body.head_enabled or self.body.head_pose() is None:
            time.sleep(min(timeout_s, 1.0))   # can't turn; watch where it points
            return False
        cur = self.body.head_pose()
        frames, end = hm.look_plan(cur, (yaw, pitch, 0.0), hold_s=600.0)
        plan = self.body._start_plan(frames, end, "errand", quiet=True)
        self._plan = plan
        got = self.body._wait_head(plan, frames[0][1], frames[0][2], timeout_s)
        if got is None or self.cancelled():
            return None
        return got

    def release_head(self):
        if self._plan is not None and self.body._plan_is(self._plan):
            self.body.stop_head()

    def listen(self, seconds):
        return self.body._listen(self.task, seconds)

    def detect(self, prompt):
        if self.body._detect is None:
            return {"error": "no detector"}
        return self.body._detect(prompt, 0.1)

    def run_task(self, task_id):
        return self.body._errand_task(self.task, task_id)

    def hold(self):
        return self.body.start_hold()

    def release(self):
        return self.body.release_hold()

    def home_back(self):
        return self.body.home_back(self.cancelled)

    def reach(self):
        return self.body.reach_out(self.cancelled)

    def grab(self):
        return self.body.close_hand(self.cancelled)

    def put_away(self):
        self.body.put_away()

    def notify(self, text):
        if self.body.notifier is not None:
            self.body.notifier(text)

    def picture(self):
        """The view now as JPEG bytes, or None."""
        take = self.body.picture
        if take is None:
            return None
        try:
            return take() or None
        except Exception as e:   # noqa: BLE001 - no picture is an answer the step handles
            self.log(f'no picture: {e!r}')
            return None

    def vision(self, question, jpegs):
        """What the model that sees says about the pictures, or None."""
        ask = self.body.vision
        if ask is None or not jpegs:
            return None
        try:
            return ask(question, list(jpegs), self.cancelled)
        except Exception as e:   # noqa: BLE001
            self.log(f'the model that sees failed: {e!r}')
            return None

    def watch(self, who, kind, place):
        self.body._add_watch({"who": who, "place": place})
        return "ok"

    def say(self, text):
        """Speak and wait until it has been said; False if cancelled."""
        if self.cancelled():
            return False
        self.body._announce(text)
        busy = self.body._speech_busy
        if busy is None:
            end = time.monotonic() + 2.0 + len(text.split()) / 2.5
            while time.monotonic() < end:
                if self.cancelled():
                    return False
                time.sleep(0.1)
            return True
        started = time.monotonic()
        while not busy() and time.monotonic() - started < 5.0:   # queued
            time.sleep(0.05)
        end = time.monotonic() + 30.0
        while busy() and time.monotonic() < end:
            if self.cancelled():
                return False
            time.sleep(0.1)
        time.sleep(0.5)
        return not self.cancelled()
