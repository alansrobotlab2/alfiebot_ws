"""
command_mux — per-subsystem priority arbitration for Alfie's command path.

Replaces the single monolithic RobotLowCmd interface with per-subsystem command
inputs. Multiple sources publish to `cmd/<subsystem>/<source>`; the mux forwards
the highest-priority FRESH source to each firmware topic, at forward_rate_hz.

Subsystems and their firmware outputs (gen2 tier-2 topics, unchanged):
    left_arm   ArmCmd  -> low/left_arm/armcmd
    right_arm  ArmCmd  -> low/right_arm/armcmd
    head       HeadCmd -> low/headcmd   (servos)
    back       BackCmd -> low/backcmd
    base       Twist   -> low/mecanumdrive
    eyes       EyeCmd  -> merged into low/headcmd (eye_pwm)

E-stop is a LATCHED GATE, not a priority source (a timeout-based source would
fail *resumed* when its node dies; e-stop must fail *stopped*):
    - set   via topic  `estop`        (std_msgs/Empty, RELIABLE + TRANSIENT_LOCAL)
    - clear via service `estop_reset`  (std_srvs/Trigger) — the only way to clear
    - state on topic   `estop_state`   (std_msgs/Bool, latched)
A latched publisher replays its last `estop` to every new subscriber, so a mux
restarted long after a stop was reset would come up stopped by it. For its
first estop_replay_window_sec the mux ignores a stop sent more than
estop_replay_grace_sec before it started (a stop sent while it was down still
counts). The source time comes from the message info, which rclpy's events
executor can't deliver: `estop` is subscribed on a small side node that no
executor spins, and taken from it on each forward tick (<= one tick of delay).
While latched, all cmd/* inputs are ignored and the mux actively drives a stop
every tick: the arms, grippers and head go limp (estop_hold: true holds them at
the current pose instead), the base stops. The back is held either way: BackCmd
has no torque switch, and its gearbox back-drives, so an unpowered back would
drop the whole upper body. After reset, the resume fence ignores any source whose
last message predates the reset, so commanders must publish fresh setpoints. The
arms have fallen meanwhile: a source must start again from the measured pose, not
from the target it had before the stop (prevents snap-to-stale-target).

Base velocity limiting: the winning base Twist is clamped to base_max_*_vel and
slewed at base_max_*_accel before it reaches low/mecanumdrive, whichever source
won. Both the raw winner and the limited output are republished on
low/command_cmd_vel and low/current_cmd_vel (master_low_status folds them into
RobotLowState for GR00T data capture).

Who drives what: `mux/state` (std_msgs/String, latched) is JSON
{"stamp", "estop", "owners": {subsystem: source name or null}}, sent when an
owner changes (at most every OWNERS_MIN_S) and every OWNERS_HEARTBEAT_S. While
e-stopped every owner is null. health_monitor and the Foxglove Status panel
show it.

Config: alfie_bringup/config/command_mux.yaml (overrides the built-in defaults).
"""

import json
import time
from dataclasses import dataclass
from typing import Dict, List, Optional

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                       HistoryPolicy)
from alfie_bringup.spin import spin

from alfie_msgs.msg import ArmCmd, HeadCmd, BackCmd, EyeCmd, ServoCmd, RobotLowState
from geometry_msgs.msg import Twist
from std_msgs.msg import Empty, Bool, String
from std_srvs.srv import Trigger


# ============================================================================
# Fixed subsystem layout (message types + firmware output topics)
# ============================================================================

NUM_ARM_SERVOS = 6
NUM_HEAD_SERVOS = 3
ARM_GRIPPER_INDEX = 5   # ArmCmd.joint_cmd order: ..., wrist_roll, gripper

# ServoCmd.target_torque is the raw STS torque-limit register (0..1000); the
# firmware turns 0 into full torque.
SERVO_TORQUE_FULL = 1000.0

# Servo slices in RobotLowState.servo_state (for the estop_hold e-stop)
LEFT_ARM_SLICE = slice(0, NUM_ARM_SERVOS)                                  # 0-5
RIGHT_ARM_SLICE = slice(NUM_ARM_SERVOS, 2 * NUM_ARM_SERVOS)                # 6-11
HEAD_SLICE = slice(2 * NUM_ARM_SERVOS, 2 * NUM_ARM_SERVOS + NUM_HEAD_SERVOS)  # 12-14

# subsystem -> message type
SUB_TYPES = {
    'left_arm': ArmCmd,
    'right_arm': ArmCmd,
    'head': HeadCmd,
    'back': BackCmd,
    'base': Twist,
    'eyes': EyeCmd,
}

# subsystem -> firmware output topic (eyes has no own topic: merged into head)
SUB_OUTPUTS = {
    'left_arm': 'low/left_arm/armcmd',
    'right_arm': 'low/right_arm/armcmd',
    'head': 'low/headcmd',
    'back': 'low/backcmd',
    'base': 'low/mecanumdrive',
}

# mux/state: an owner change goes out at most this often, and the state is
# repeated this often anyway (a source that flaps at the timeout edge can't
# flood the topic).
OWNERS_MIN_S = 0.2
OWNERS_HEARTBEAT_S = 1.0

# Built-in default source map (priority, timeout_sec). Overridden by YAML params.
# "groot" is the GR00T policy (full-body: arms+head+back+base; no eyes).
# "tool" is servotool, the bench bring-up UI. It outranks everything including
# vr: it has an explicit per-subsystem take/release plus an operator deadman, so
# the person standing at the robot with it open wins. It publishes only while a
# subsystem is held. It never drives the base.
# "init" is robot_init, the startup sequence: it outranks everything (tool too)
# while it runs, then stops publishing.
# "editor" is the gesture editor (bench tool, deadman, below tool); "gesture"
# is alfie_gestures' gesture_node (clips and idle arm postures, below tasks).
DEFAULT_SOURCES: Dict[str, Dict[str, dict]] = {
    'left_arm': {'init': {'priority': 120, 'timeout': 0.5},
                 'tool': {'priority': 110, 'timeout': 0.5},
                 'vr': {'priority': 100, 'timeout': 0.2},
                 'groot': {'priority': 50, 'timeout': 0.2},
                 'hold': {'priority': 60, 'timeout': 0.5},
                 'editor': {'priority': 105, 'timeout': 0.5},
                 'gesture': {'priority': 35, 'timeout': 0.5}},
    'right_arm': {'init': {'priority': 120, 'timeout': 0.5},
                  'tool': {'priority': 110, 'timeout': 0.5},
                  'vr': {'priority': 100, 'timeout': 0.2},
                  'groot': {'priority': 50, 'timeout': 0.2},
                  'hold': {'priority': 60, 'timeout': 0.5},
                 'editor': {'priority': 105, 'timeout': 0.5},
                 'gesture': {'priority': 35, 'timeout': 0.5}},
    'head': {'init': {'priority': 120, 'timeout': 0.5},
             'tool': {'priority': 110, 'timeout': 0.5},
             'vr': {'priority': 100, 'timeout': 0.2},
             'groot': {'priority': 50, 'timeout': 0.2},
             'nav': {'priority': 40, 'timeout': 0.5},
             'editor': {'priority': 105, 'timeout': 0.5},
             'gesture': {'priority': 35, 'timeout': 0.5},
             'agent': {'priority': 30, 'timeout': 0.5},
             'idle': {'priority': 10, 'timeout': 0.5}},
    'back': {'init': {'priority': 120, 'timeout': 0.5},
             'tool': {'priority': 110, 'timeout': 0.5},
             'vr': {'priority': 100, 'timeout': 0.2},
             'groot': {'priority': 50, 'timeout': 0.2},
             'hold': {'priority': 60, 'timeout': 0.5},
             'editor': {'priority': 105, 'timeout': 0.5},
             'gesture': {'priority': 35, 'timeout': 0.5},
             'idle': {'priority': 10, 'timeout': 0.5}},
    'base': {'vr': {'priority': 100, 'timeout': 0.2},
             'joy': {'priority': 90, 'timeout': 0.2},
             'groot': {'priority': 50, 'timeout': 0.2},
             'pause': {'priority': 45, 'timeout': 0.5},
             'nav': {'priority': 40, 'timeout': 0.5},
             'idle': {'priority': 10, 'timeout': 0.5}},
    'eyes': {'tool': {'priority': 110, 'timeout': 0.5},
             'editor': {'priority': 105, 'timeout': 0.5},
             'joy': {'priority': 90, 'timeout': 0.2},
             'gesture': {'priority': 35, 'timeout': 0.5},
             'agent': {'priority': 30, 'timeout': 0.5},
             'idle': {'priority': 10, 'timeout': 0.5}},
}


@dataclass
class Source:
    """One prioritized input topic feeding a subsystem."""
    name: str
    priority: int
    timeout: float
    msg: object = None
    stamp_ns: int = 0  # receipt time of the latest message


class CommandMuxNode(Node):

    def __init__(self):
        # auto-declare the nested source params (head.vr.priority, ...) from YAML
        super().__init__('command_mux_node',
                         automatically_declare_parameters_from_overrides=True)

        # ---- Global config --------------------------------------------------
        self.forward_rate = float(self._p('forward_rate_hz', 50.0))
        self.max_servo_speed = float(self._p('max_servo_speed', 6.0))
        self.max_servo_accel = float(self._p('max_servo_accel', 0.0))
        self.clamp_zero_speed = bool(self._p('clamp_zero_speed', False))
        self.arm_max_torque = float(self._p('arm_max_torque', SERVO_TORQUE_FULL))
        self.gripper_max_torque = float(self._p('gripper_max_torque', 200.0))
        self.head_max_torque = float(self._p('head_max_torque', 500.0))
        self.estop_hold = bool(self._p('estop_hold', False))
        self.estop_eye_pwm = int(self._p('estop_eye_pwm', 1))
        self.estop_eye_flash_hz = float(self._p('estop_eye_flash_hz', 1.0))
        self.estop_hold_speed = float(self._p('estop_hold_speed', 1.0))
        self.estop_back_accel = float(self._p('estop_back_accel', 0.05))
        self.resume_fence = bool(self._p('resume_fence', True))
        self.estop_replay_grace_ns = int(float(self._p('estop_replay_grace_sec', 5.0)) * 1e9)
        self.estop_replay_window_ns = int(float(self._p('estop_replay_window_sec', 30.0)) * 1e9)
        self.start_wall_ns = time.time_ns()  # wall clock: what source timestamps use

        # Base velocity / acceleration limits (<= 0 disables that limit)
        self.base_max_linear_vel = float(self._p('base_max_linear_vel', 0.6))
        self.base_max_angular_vel = float(self._p('base_max_angular_vel', 3.0))
        self.base_max_linear_accel = float(self._p('base_max_linear_accel', 2.0))
        self.base_max_angular_accel = float(self._p('base_max_angular_accel', 6.0))
        self.base_current = Twist()   # rate-limited velocity actually being sent
        self.base_last_ns = 0         # 0 = slew state reset (base was starved)

        # ---- E-stop state ---------------------------------------------------
        self.estopped = False
        self.reset_ns = 0            # resume-fence cutoff
        self.state: Optional[RobotLowState] = None  # latest pose (for the e-stop holds)

        # ---- QoS profiles ---------------------------------------------------
        self.qos_cmd = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        qos_latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST)

        # ---- Sources + subscriptions ---------------------------------------
        self.sources: Dict[str, Dict[str, Source]] = {}
        for sub in SUB_TYPES:
            self.sources[sub] = self._build_sources(sub)

        for sub, srcs in self.sources.items():
            msg_type = SUB_TYPES[sub]
            for src in srcs.values():
                topic = f'cmd/{sub}/{src.name}'
                self.create_subscription(
                    msg_type, topic, self._make_cb(src), self.qos_cmd)

        # ---- Firmware output publishers ------------------------------------
        self.pub: Dict[str, object] = {}
        for sub, topic in SUB_OUTPUTS.items():
            self.pub[sub] = self.create_publisher(SUB_TYPES[sub], topic, self.qos_cmd)
        self.command_cmd_vel_pub = self.create_publisher(Twist, 'low/command_cmd_vel', self.qos_cmd)
        self.current_cmd_vel_pub = self.create_publisher(Twist, 'low/current_cmd_vel', self.qos_cmd)

        # ---- E-stop wiring --------------------------------------------------
        # On a side node no executor spins, taken in _drain_estop: the replay
        # check needs the message info (source time), which the events executor
        # can't pass. No global arguments: the launch's __node remap would give
        # it this node's name. Depth 10: several publishers' replays and a live
        # stop can land between two ticks.
        self._estop_node = rclpy.create_node(
            'command_mux_estop', namespace=self.get_namespace(), context=self.context,
            use_global_arguments=False, start_parameter_services=False)
        self._estop_sub = self._estop_node.create_subscription(
            Empty, 'estop', lambda _m: None,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST))
        self.estop_state_pub = self.create_publisher(Bool, 'estop_state', qos_latched)
        self.create_service(Trigger, 'estop_reset', self._on_reset)
        self.create_subscription(
            RobotLowState, 'robotlowstate', self._on_state, self.qos_cmd)
        self._publish_estop_state()  # latched initial "false"
        self.owners_pub = self.create_publisher(String, 'mux/state', qos_latched)
        self._owners_sent: Optional[dict] = None
        self._owners_sent_ns = 0

        # ---- Forward loop ---------------------------------------------------
        self.create_timer(1.0 / self.forward_rate, self._forward)

        total_sources = sum(len(s) for s in self.sources.values())
        self.get_logger().info(
            f'command_mux started: {len(self.sources)} subsystems, '
            f'{total_sources} sources, forwarding at {self.forward_rate:.0f} Hz '
            f'(estop_hold={self.estop_hold}, resume_fence={self.resume_fence})')

    # ========================================================================
    # Parameter helpers
    # ========================================================================

    def _p(self, name: str, default):
        """Read a declared param (present iff in the YAML overrides), else default."""
        if self.has_parameter(name):
            val = self.get_parameter(name).value
            if val is not None:
                return val
        return default

    def _build_sources(self, subsystem: str) -> Dict[str, Source]:
        """Merge built-in defaults for a subsystem with any YAML overrides.

        YAML nests as `subsystem: {source: {priority: N, timeout: T}}`, flattened
        by ROS to params `subsystem.source.priority` / `.timeout`.
        """
        merged: Dict[str, dict] = {
            name: dict(cfg) for name, cfg in DEFAULT_SOURCES.get(subsystem, {}).items()
        }
        for key, param in self.get_parameters_by_prefix(subsystem).items():
            parts = key.split('.')  # e.g. "vr.priority"
            if len(parts) != 2:
                continue
            src_name, field = parts
            if field not in ('priority', 'timeout'):
                continue
            merged.setdefault(src_name, {})[field] = param.value

        out: Dict[str, Source] = {}
        for name, cfg in merged.items():
            if 'priority' not in cfg or 'timeout' not in cfg:
                self.get_logger().warn(
                    f'{subsystem}/{name}: missing priority/timeout, skipping')
                continue
            out[name] = Source(name=name, priority=int(cfg['priority']),
                               timeout=float(cfg['timeout']))
        return out

    # ========================================================================
    # Time / callbacks
    # ========================================================================

    def _now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def _make_cb(self, src: Source):
        def cb(msg):
            src.msg = msg
            src.stamp_ns = self._now_ns()
        return cb

    def _on_state(self, msg: RobotLowState) -> None:
        self.state = msg

    # ========================================================================
    # Arbitration
    # ========================================================================

    def _winner(self, subsystem: str) -> Optional[Source]:
        """Highest-priority source that is fresh and passes the resume fence."""
        now = self._now_ns()
        best: Optional[Source] = None
        for src in self.sources[subsystem].values():
            if src.msg is None:
                continue
            if (now - src.stamp_ns) / 1e9 > src.timeout:
                continue
            if self.resume_fence and src.stamp_ns < self.reset_ns:
                continue
            if best is None or src.priority > best.priority:
                best = src
        return best

    # ========================================================================
    # Servo clamping (global sanity bound)
    # ========================================================================

    def _clamp_servos(self, servos: List[ServoCmd]) -> List[ServoCmd]:
        ms, ma = self.max_servo_speed, self.max_servo_accel
        for s in servos:
            if ms > 0.0:
                if s.target_speed > ms:
                    s.target_speed = ms
                elif self.clamp_zero_speed and s.target_speed <= 0.0:
                    s.target_speed = ms  # 0 == "unlimited" in servo API; bound it
            if ma > 0.0 and s.target_acceleration > ma:
                s.target_acceleration = ma
        return servos

    @staticmethod
    def _cap_torque(s: ServoCmd, cap: float) -> None:
        """Bound one torque limit; 0 (firmware: full) becomes the cap. <= 0 = no cap."""
        if cap > 0.0 and (s.target_torque <= 0.0 or s.target_torque > cap):
            s.target_torque = cap

    def _cap_arm_torque(self, servos: List[ServoCmd]) -> List[ServoCmd]:
        """Bound each arm joint's torque limit.

        The gripper cap keeps a squeeze below the servo's own overload threshold
        (EEPROM overloadtorque, 80%), so it holds an object instead of tripping
        overload -> auto e-stop.
        """
        for i, s in enumerate(servos):
            self._cap_torque(s, self.gripper_max_torque if i == ARM_GRIPPER_INDEX
                             else self.arm_max_torque)
        return servos

    def _cap_head_torque(self, servos: List[ServoCmd]) -> List[ServoCmd]:
        for s in servos:
            self._cap_torque(s, self.head_max_torque)
        return servos

    def _disabled_servo(self) -> ServoCmd:
        s = ServoCmd()
        s.enabled = False
        s.target_location = 0.0
        s.target_speed = 0.0
        s.target_acceleration = 0.0
        s.target_torque = 0.0
        return s

    def _hold_servos(self, servo_states) -> List[ServoCmd]:
        """Build hold-at-current-position ServoCmds from ServoState feedback."""
        out = []
        for ss in servo_states:
            s = ServoCmd()
            s.enabled = True
            s.target_location = ss.current_location
            s.target_speed = self.estop_hold_speed
            s.target_acceleration = 0.0
            s.target_torque = 0.0
            out.append(s)
        return out

    # ========================================================================
    # Forward loop
    # ========================================================================

    def _forward(self) -> None:
        self._drain_estop()
        if self.estopped:
            self._publish_estop_commands()
            self._publish_owners({})
            return

        win = {sub: self._winner(sub) for sub in SUB_TYPES}

        # Arms: clamp servos, forward the winner (or starve -> firmware watchdog).
        for name in ('left_arm', 'right_arm'):
            w = win[name]
            if w is not None:
                self._cap_arm_torque(self._clamp_servos(w.msg.joint_cmd))
                self.pub[name].publish(w.msg)

        # Back: forward the winner as-is.
        w = win['back']
        if w is not None:
            self.pub['back'].publish(w.msg)

        # Base: clamp + slew the winner.
        self._forward_base(win['base'])

        # Head + eyes: merge into a single low/headcmd (head owns servos + eyes).
        self._publish_head(win['head'], win['eyes'])

        self._publish_owners({sub: w.name for sub, w in win.items() if w is not None})

    def _publish_owners(self, owners: Dict[str, str]) -> None:
        """mux/state: which source each subsystem forwards (null: none)."""
        full = {sub: owners.get(sub) for sub in SUB_TYPES}
        now = self._now_ns()
        since = (now - self._owners_sent_ns) / 1e9
        changed = full != self._owners_sent
        if not ((changed and since >= OWNERS_MIN_S) or since >= OWNERS_HEARTBEAT_S):
            return
        self._owners_sent, self._owners_sent_ns = full, now
        self.owners_pub.publish(String(data=json.dumps(
            {'stamp': time.time(), 'estop': self.estopped, 'owners': full})))

    def _forward_base(self, win: Optional[Source]) -> None:
        if win is None:
            # Starved: firmware watchdog stops the base, so restart the slew from 0.
            # Report the stop once so RobotLowState doesn't latch the last velocity.
            if self.base_last_ns:
                self.command_cmd_vel_pub.publish(Twist())
                self.current_cmd_vel_pub.publish(Twist())
            self._reset_base_slew()
            return

        now = self._now_ns()
        dt = (now - self.base_last_ns) / 1e9 if self.base_last_ns else 1.0 / self.forward_rate
        dt = max(0.001, min(dt, 0.1))
        self.base_last_ns = now

        cmd: Twist = win.msg
        cur = self.base_current
        lv, av = self.base_max_linear_vel, self.base_max_angular_vel
        la, aa = self.base_max_linear_accel, self.base_max_angular_accel
        cur.linear.x = self._slew(cur.linear.x, self._clamp(cmd.linear.x, lv), la, dt)
        cur.linear.y = self._slew(cur.linear.y, self._clamp(cmd.linear.y, lv), la, dt)
        cur.angular.z = self._slew(cur.angular.z, self._clamp(cmd.angular.z, av), aa, dt)

        self.pub['base'].publish(cur)
        self.command_cmd_vel_pub.publish(cmd)
        self.current_cmd_vel_pub.publish(cur)

    def _reset_base_slew(self) -> None:
        self.base_current = Twist()
        self.base_last_ns = 0

    @staticmethod
    def _clamp(v: float, limit: float) -> float:
        return max(-limit, min(limit, v)) if limit > 0.0 else v

    @staticmethod
    def _slew(current: float, target: float, max_accel: float, dt: float) -> float:
        if max_accel <= 0.0:
            return target
        delta = target - current
        max_delta = max_accel * dt
        if abs(delta) <= max_delta:
            return target
        return current + math.copysign(max_delta, delta)

    def _publish_head(self, head_win: Optional[Source], eyes_win: Optional[Source]) -> None:
        if head_win is None and eyes_win is None:
            return  # nothing fresh for the head module -> starve
        out = HeadCmd()
        if head_win is not None:
            out.servos = self._cap_head_torque(self._clamp_servos(list(head_win.msg.servos)))
        else:
            # eyes-only: keep head servos torque-off while eyes animate
            out.servos = [self._disabled_servo() for _ in range(NUM_HEAD_SERVOS)]
        # int() per element: incoming eye_pwm is a numpy uint16 array; the HeadCmd
        # setter requires Python ints.
        out.eye_pwm = [int(v) for v in eyes_win.msg.eye_pwm] if eyes_win is not None else [0, 0]
        self.pub['head'].publish(out)

    # ========================================================================
    # E-stop
    # ========================================================================

    def _drain_estop(self) -> None:
        """Handle every `estop` waiting on the side node (as rclpy's executors and
        wait_for_message take them)."""
        sub = self._estop_sub
        for _ in range(20):
            with sub.handle:
                taken = sub.handle.take_message(sub.msg_type, sub.raw)
            if taken is None:
                return
            self._on_estop_msg(*taken)

    def _on_estop_msg(self, msg: Empty, info) -> None:
        now = time.time_ns()
        age = self.start_wall_ns - info['source_timestamp']
        if (age > self.estop_replay_grace_ns
                and now - self.start_wall_ns < self.estop_replay_window_ns):
            self.get_logger().info(
                f'ignoring an e-stop sent {age / 1e9:.0f} s before this mux started '
                '(a latched sample, replayed)')
            return
        self._on_estop(msg)

    def destroy_node(self):
        self._estop_node.destroy_node()
        return super().destroy_node()

    def _on_estop(self, _msg: Empty) -> None:
        if not self.estopped:
            self.get_logger().warn('E-STOP engaged — motion latched off')
        self.estopped = True
        self._publish_estop_commands()  # active stop now, don't wait for the tick
        self._publish_estop_state()

    def _on_reset(self, request, response):
        self.reset_ns = self._now_ns()
        was = self.estopped
        self.estopped = False
        self._publish_estop_state()
        response.success = True
        response.message = 'e-stop reset' if was else 'not stopped; fence advanced'
        self.get_logger().warn('E-STOP reset — resume fence advanced')
        return response

    def _publish_estop_state(self) -> None:
        m = Bool()
        m.data = self.estopped
        self.estop_state_pub.publish(m)

    def _estop_eye_pwm(self) -> List[int]:
        """Left/right alternating flash for the eyes while latched.

        A dim alternating blink reads as "stopped but powered" from across the
        room; the previous full-brightness stare was both harsh up close and
        easy to mistake for normal operation at a glance. Phase comes from the
        clock rather than a counter so the pattern is continuous regardless of
        which path (forward tick or the engage callback) publishes it.

        estop_eye_flash_hz <= 0 restores the old steady-both-eyes behavior.
        """
        if self.estop_eye_flash_hz <= 0.0:
            return [self.estop_eye_pwm, self.estop_eye_pwm]
        t = self.get_clock().now().nanoseconds / 1e9
        left_on = (t * self.estop_eye_flash_hz) % 1.0 < 0.5
        return [self.estop_eye_pwm, 0] if left_on else [0, self.estop_eye_pwm]

    def _publish_estop_commands(self) -> None:
        """Actively drive every subsystem to a stop while latched."""
        # Base: always stop immediately (better than the 500 ms watchdog).
        self._reset_base_slew()
        self.pub['base'].publish(Twist())

        st = self.state
        if st is not None:
            # Back: stop where it is now. Without this it would run on to its last
            # setpoint until its firmware watchdog brakes it (500 ms).
            bc = BackCmd()
            bc.position = st.back_state.current_position
            bc.velocity = 0.0
            bc.acceleration = self.estop_back_accel
            self.pub['back'].publish(bc)

        if self.estop_hold and st is not None:
            la = ArmCmd(); la.joint_cmd = self._cap_arm_torque(
                self._hold_servos(st.servo_state[LEFT_ARM_SLICE]))
            ra = ArmCmd(); ra.joint_cmd = self._cap_arm_torque(
                self._hold_servos(st.servo_state[RIGHT_ARM_SLICE]))
            self.pub['left_arm'].publish(la)
            self.pub['right_arm'].publish(ra)

            head = HeadCmd()
            head.servos = self._cap_head_torque(self._hold_servos(st.servo_state[HEAD_SLICE]))
            head.eye_pwm = self._estop_eye_pwm()
            self.pub['head'].publish(head)
        else:
            # Limp: torque off the arms, grippers and head.
            la = ArmCmd(); la.joint_cmd = [self._disabled_servo() for _ in range(NUM_ARM_SERVOS)]
            ra = ArmCmd(); ra.joint_cmd = [self._disabled_servo() for _ in range(NUM_ARM_SERVOS)]
            self.pub['left_arm'].publish(la)
            self.pub['right_arm'].publish(ra)

            head = HeadCmd()
            head.servos = [self._disabled_servo() for _ in range(NUM_HEAD_SERVOS)]
            head.eye_pwm = self._estop_eye_pwm()
            self.pub['head'].publish(head)


def main(args=None):
    rclpy.init(args=args)
    node = CommandMuxNode()
    try:
        spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
