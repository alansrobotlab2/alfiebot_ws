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
    stop path) deactivates it.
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
  * **Timers** — ``timer`` tool countdowns; ``announce(text)`` speaks when one
    fires.
"""
import ast
import math
import threading
import time

from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from std_msgs.msg import Bool, String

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
# A client that was just activated may be busy connecting; don't call it gone
# before this (its status is 1 Hz and activation can block it).
ACTIVATE_GRACE_S = 10.0
# (speed rad/s, accel rad/s^2, torque raw), as ab_trial.py
ARM_CFG, GRIP_CFG, HEAD_CFG = (0.8, 3.0, 1000.0), (2.0, 8.0, 200.0), (1.0, 3.0, 500.0)


class Body:
    def __init__(self, node, *, announce, estopped, head_enabled=True,
                 pose_timeout_s=10.0, speech_busy=None):
        """``announce(text)`` speaks outside a turn; ``estopped()`` -> bool|None;
        ``speech_busy()`` -> True while something is queued or being spoken."""
        self.node = node
        self._announce = announce
        self._estopped = estopped
        self._speech_busy = speech_busy
        self.nav = self.eyes = None          # attach_navigation
        self._last_origin = None             # where the last errand started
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

        # --- timers ---
        self._timers = {}             # label -> monotonic deadline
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
                           else "not calibrated")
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
        out["task"] = self.task_status().get("state", "unknown")
        return out

    # --- GR00T task -------------------------------------------------------------

    def _on_groot(self, msg):
        try:
            data = ast.literal_eval(msg.data)   # groot_client publishes str(dict)
        except (ValueError, SyntaxError, MemoryError, RecursionError):
            return
        if isinstance(data, dict):
            with self._lock:
                self._groot = (time.monotonic(), data)

    def task_running(self):
        with self._lock:
            return self._task is not None

    def _start_refusal(self):
        """Why a task can't start now, as an error dict, or None."""
        if self._estopped():
            return {"error": "the e-stop is engaged; it has to be cleared first"}
        with self._lock:
            groot = self._groot[1] if self._fresh(self._groot) else None
            running = self._task
        if groot is None:
            return {"error": "the GR00T policy client isn't running "
                             "(launch with launch_groot:=true)"}
        if running is not None:
            return {"error": f"already doing a task: {running['description']}"}
        if groot.get("state") not in ("IDLE",):
            return {"error": f"the policy client is {groot.get('state')}, not idle"}
        return None

    def task_stop(self, why="stopped"):
        with self._lock:
            task, self._task = self._task, None
            if task is not None:
                task["cancel"].set()   # under the lock: the worker publishes nothing after
                self._last = (time.monotonic(), task["description"], why)
        self.activate_pub.publish(Bool(data=False))
        if task is None:
            return {"ok": True, "result": "no task was running"}
        self.node.get_logger().warn(f'task {why}: "{task["description"]}"')
        return {"ok": True, "result": f"stopped: {task['description']}"}

    def _on_takeover(self, msg):
        with self._lock:
            task, self._task = self._task, None
            if task is not None:
                task["cancel"].set()
                self._last = (time.monotonic(), task["description"],
                              "handed to the VR operator")
        if task is not None:
            self.node.get_logger().warn(
                f'task handed to the VR operator: "{task["description"]}"')

    def task_status(self):
        with self._lock:
            groot = self._groot[1] if self._fresh(self._groot) else None
            task, last = self._task, self._last
        if groot is None:
            out = {"state": "policy client not running"}
        else:
            out = {"state": groot.get("state", "unknown").lower(),
                   "active": bool(groot.get("active"))}
        if task is not None:
            out["task"] = task["description"]
            out["elapsed_s"] = round(time.monotonic() - task["t0"])
            out["limit_s"] = round(task["limit_s"])
            out["stage"] = task["stage"]
            out["rounds_done"] = task["done"]
            out["rounds"] = task["rounds"]
        if last is not None:
            out["last"] = {"task": last[1], "result": last[2],
                           "ago_s": round(time.monotonic() - last[0])}
        return out

    def _task_tick(self):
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

    def run_skill(self, plan):
        """Start a plan from ``skills.resolve`` on a worker thread.

        ``plan``: {"name", "title", "rounds", "say": {progress, done, failed},
        "steps": [task-registry entries, each with "pose" (its start pose) and
        optionally its own "failed" sentence]}.
        """
        rounds, steps = int(plan["rounds"]), plan["steps"]
        if (refusal := self._start_refusal()):
            return refusal
        limit_s = rounds * sum(s["max_s"] * s["attempts"] + self.pose_timeout_s
                               for s in steps) + 30.0
        task = {"description": plan["title"], "t0": time.monotonic(),
                "limit_s": limit_s, "cancel": threading.Event(),
                "stage": "start pose", "rounds": rounds, "done": 0, "plan": plan}
        with self._lock:
            if self._task is not None:
                return {"error": f"already doing a task: {self._task['description']}"}
            self._task = task
        self.stop_head()
        threading.Thread(target=self._mission, args=(task,), name=plan["name"],
                         daemon=True).start()
        self.node.get_logger().warn(f'skill {plan["name"]} started: {rounds} round(s) of '
                                    f'{[s["id"] for s in steps]}')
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
        """Publish a start pose at 50 Hz; False if cancelled."""
        msgs = self._pose_msgs(pose)
        target = list(pose["left_arm"]) + list(pose["right_arm"]) + list(pose["head"])
        tol = [0.1 if i in (5, 11) else POSE_TOL for i in range(15)]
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
        return not task["cancel"].is_set()

    def _pose_reset(self, task, pose):
        """Deactivate the client and move back, arms and head to a start pose
        (the back too: a stopped client used to drop it to 0)."""
        self._stage(task, "start pose")
        if not self._live(task, self.activate_pub, Bool(data=False)):
            return False
        task["cancel"].wait(0.3)
        return self._hold_pose(task, pose, self.pose_timeout_s, until_settled=True)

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
        except Exception as e:   # noqa: BLE001 - never leave the client running
            self.node.get_logger().error(f'{task["description"]} crashed: {e!r}')
            msg = "Something went wrong, so I stopped."
        if msg is None:          # cancelled: task_stop already deactivated
            return
        with self._lock:
            if self._task is not task or task["cancel"].is_set():
                return
            task["cancel"].set()
            self._task = None
            self._last = (time.monotonic(), task["description"], msg)
            self.activate_pub.publish(Bool(data=False))
        self.node.get_logger().warn(f'{task["description"]} ended: {msg}')
        self._announce(msg)

    def _run_plan(self, task):
        """The sequence; returns what to announce, or None if cancelled."""
        log = self.node.get_logger()
        plan = task["plan"]
        rounds, steps, say = task["rounds"], plan["steps"], plan.get("say") or {}

        def spoken(template, step=None, rnd=0):
            return template.format(count=task["done"], round=rnd, rounds=rounds,
                                   step=(step or {}).get("id", "").replace("_", " "))

        if not self._pose_reset(task, steps[0]["pose"]):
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
                                if not self._pose_reset(task, nxt["pose"]):
                                    return None
                            active = False
                        break
                    if attempt == step["attempts"]:
                        return spoken(step.get("failed") or say.get("failed")
                                      or "I couldn't finish {step}, so I stopped.",
                                      step, rnd)
                    log.warn(f"{step['id']} timed out; resetting and retrying")
                    if not self._pose_reset(task, step["pose"]):
                        return None
                    active = False
            with self._lock:
                task["done"] += 1
            if rnd < rounds and say.get("progress"):
                self._announce(spoken(say["progress"], rnd=rnd))
        return spoken(say.get("done") or "Done.", rnd=rounds)

    # --- errands: go / find / say / return on the house map ---------------------------

    def attach_navigation(self, nav, eyes):
        self.nav, self.eyes = nav, eyes

    def run_errand(self, plan):
        """Start an errand plan (skills.resolve, kind errand) on a worker thread."""
        if self.nav is None or self.eyes is None:
            return {"error": "I can't run errands: navigation isn't set up"}
        if self._estopped():
            return {"error": "the e-stop is engaged; it has to be cleared first"}
        if self.groot_active():
            return {"error": "the GR00T policy is running; stop it first"}
        with self._lock:
            running = self._task
        if running is not None:
            return {"error": f"already doing a task: {running['description']}"}
        try:
            ctx = errand.prepare(plan, self.nav, self.eyes)
        except errand.ErrandError as e:
            return {"error": str(e)}
        ctx["previous_origin"] = self._last_origin
        title = errand.fill(plan["title"], ctx)
        task = {"description": title, "t0": time.monotonic(),
                "limit_s": float(plan.get("limit_s") or 900.0),
                "cancel": threading.Event(), "stage": "starting", "rounds": 1,
                "done": 0, "plan": plan, "kind": "errand"}
        with self._lock:
            if self._task is not None:
                return {"error": f"already doing a task: {self._task['description']}"}
            self._task = task
        self.stop_head()
        threading.Thread(target=self._errand, args=(task, ctx), name=plan["name"],
                         daemon=True).start()
        self.node.get_logger().warn(f'errand {plan["name"]} started: {title}')
        out = {"ok": True, "started": title}
        if ctx.get("place"):
            out["place"] = ctx["place"]
        if "last_seen_ago_min" in ctx:
            out["last_seen"] = f"{ctx['place']}, {ctx['last_seen_ago_min']} min ago"
        return out

    def _errand(self, task, ctx):
        act = _ErrandAct(self, task)
        try:
            runner = errand.ErrandRunner(self.nav, self.eyes, act)
            msg = runner.run(task["plan"], ctx)
            origin = runner.origin
        except Exception as e:   # noqa: BLE001 - the robot must not be left driving
            self.node.get_logger().error(f'{task["description"]} crashed: {e!r}')
            msg, origin = "Something went wrong, so I stopped.", None
        finally:
            act.release_head()
        if origin is not None and task["plan"]["name"] != "go_back":
            self._last_origin = origin
        if msg is None:          # cancelled: task_stop already said why
            return
        with self._lock:
            if self._task is not task or task["cancel"].is_set():
                return
            task["cancel"].set()
            self._task = None
            self._last = (time.monotonic(), task["description"], msg)
        self.node.get_logger().warn(f'{task["description"]} ended: {msg}')
        self._announce(msg)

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

    def stop_all(self):
        """The hard-wired stop path: stop the task, any GR00T run and any head
        motion. No LLM."""
        stopped = []
        if self.task_running():
            self.task_stop("stopped by voice")
            stopped.append("task")
        elif self.groot_active():
            self.activate_pub.publish(Bool(data=False))
            stopped.append("policy")
        if self.stop_head():
            stopped.append("head")
        return stopped

    # --- timers -----------------------------------------------------------------

    def timer_set(self, seconds, label):
        label = " ".join((label or "").split()) or "timer"
        seconds = float(seconds)
        if seconds <= 0 or seconds > 24 * 3600:
            return {"error": "timers can run from 1 second to 24 hours"}
        with self._lock:
            if label in self._timers:
                label = f"{label} {len(self._timers) + 1}"
            self._timers[label] = time.monotonic() + seconds
        return {"ok": True, "label": label, "seconds": round(seconds)}

    def timer_list(self):
        now = time.monotonic()
        with self._lock:
            items = sorted(self._timers.items(), key=lambda kv: kv[1])
        return {"timers": [{"label": k, "remaining_s": round(v - now)} for k, v in items]}

    def timer_cancel(self, label=None):
        with self._lock:
            if not self._timers:
                return {"error": "no timers are running"}
            if label:
                match = [k for k in self._timers if label.lower() in k.lower()]
                if len(match) != 1:
                    return {"error": f"{len(match)} timers match '{label}'"}
                key = match[0]
            elif len(self._timers) == 1:
                key = next(iter(self._timers))
            else:
                return {"error": "more than one timer; say which"}
            del self._timers[key]
        return {"ok": True, "cancelled": key}

    def _timer_tick(self):
        now = time.monotonic()
        with self._lock:
            due = [k for k, v in self._timers.items() if v <= now]
            for k in due:
                del self._timers[k]
        for label in due:
            self._announce(f"Your {label} is done." if "timer" in label
                           else f"Your {label} timer is done.")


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
