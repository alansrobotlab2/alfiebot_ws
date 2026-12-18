"""
performer — plays plans on the robot through one command_mux source.

Shared by the gesture node (source ``gesture``) and the editor (source
``editor``), so a clip played from the editor moves exactly as it will at
runtime.

Each track (left_arm, right_arm, head, back, eyes) is a *lane* holding the
plan it follows. A new gesture takes the lanes it uses; a lane it leaves
behind from the old gesture is sent home (arms to their rest posture, head
and back to where they started) instead of being dropped mid-air.

Ending. The performer only ever lets go of an arm at a rest posture: plans
end there, the arm is held ``rest_hold_s`` more, then the lane goes quiet and
the arm board's 500 ms watchdog turns the torque off (the postures are
limp-stable). Head, back and eyes simply go quiet and their idle sources
take over.

Preemption. A lane whose track a higher mux source starts driving (VR, a
task, servotool, ...) is dropped at once (that source has it now), and the
other lanes of the same gesture are sent home. The command_mux switches
whole messages without blending, so the performer never resumes a lane it
lost: anything after that starts from the measured pose.

E-stop: every lane is dropped (the mux holds the pose). Nothing is resumed
after the reset.
"""
import time

import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy

from alfie_msgs.msg import ArmCmd, BackCmd, EyeCmd, HeadCmd, ServoCmd

from alfie_gestures import model as M
from alfie_gestures import trajectory as T

CMD_TYPES = {'left_arm': ArmCmd, 'right_arm': ArmCmd, 'head': HeadCmd,
             'back': BackCmd, 'eyes': EyeCmd}
STATE_STALE_S = 1.0


class Lane:
    __slots__ = ('track', 'plan', 't0', 'play_id', 'name', 'hold', 'home')

    def __init__(self, track, plan, t0, play_id, name, hold=False, home=False):
        self.track, self.plan, self.t0 = track, plan, t0
        self.play_id, self.name, self.hold, self.home = play_id, name, hold, home


class SourceWatch:
    """When each higher-priority mux source last published, per track."""

    def __init__(self, node, sources, qos):
        self.seen = {}
        self.subs = []
        for track, names in sources.items():
            for src in names:
                self.subs.append(node.create_subscription(
                    CMD_TYPES[track], f'cmd/{track}/{src}',
                    lambda _m, k=(track, src): self._mark(k), qos))

    def destroy(self, node):
        for sub in self.subs:
            node.destroy_subscription(sub)
        self.subs = []

    def _mark(self, key):
        self.seen[key] = time.monotonic()

    def fresh(self, track, within, now=None):
        """The higher sources that published on ``track`` in the last ``within`` s."""
        now = now if now is not None else time.monotonic()
        return [src for (tr, src), t in self.seen.items() if tr == track and now - t < within]

    def last(self, track, src):
        return self.seen.get((track, src))


class Performer:

    def __init__(self, node, source, robot, postures, collider, *,
                 arm_speed=5.0, head_speed=4.0, arm_torque=600.0, gripper_torque=200.0,
                 head_torque=500.0, back_velocity=0.048, back_accel=0.35,
                 rest_hold_s=0.4, check_stride=2, log=None):
        self.node, self.source = node, source
        self.robot, self.postures, self.collider = robot, postures, collider
        self.arm_speed, self.head_speed = arm_speed, head_speed
        self.arm_torque, self.gripper_torque, self.head_torque = arm_torque, gripper_torque, head_torque
        self.back_velocity, self.back_accel = back_velocity, back_accel
        self.rest_hold_s, self.check_stride = rest_hold_s, check_stride
        self.log = log or node.get_logger().info
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pubs = {t: node.create_publisher(CMD_TYPES[t], f'cmd/{t}/{source}', qos)
                     for t in M.TRACKS}
        self.lanes = {}            # track -> Lane
        self.sent = {}             # track -> last values published
        self.low = None
        self.low_t = 0.0
        self.next_id = 1
        self.events = []           # (play_id, name, what) since the owner last looked

    # --- state ---------------------------------------------------------------

    def on_low(self, msg):
        self.low, self.low_t = msg, time.monotonic()

    def measured(self):
        """track -> measured values, or None when the state is stale."""
        low = self.low
        if low is None or time.monotonic() - self.low_t > STATE_STALE_S:
            return None
        s = low.servo_state
        return {
            'left_arm': np.array([s[i].current_location for i in range(0, 6)]),
            'right_arm': np.array([s[i].current_location for i in range(6, 12)]),
            'head': np.array([s[i].current_location for i in range(12, 15)]),
            'back': np.array([low.back_state.current_position]),
            'eyes': np.array([float(v) for v in low.eye_state]),
        }

    def torqued(self, track):
        """True if every servo of an arm (or the head) reports torque on."""
        low = self.low
        if low is None:
            return False
        rng = {'left_arm': range(0, 6), 'right_arm': range(6, 12), 'head': range(12, 15)}[track]
        return all(low.servo_state[i].enabled for i in rng)

    def current(self):
        """Measured pose, with the commanded value for every track a lane drives
        (where the robot is headed, so a new plan starts without a jump)."""
        m = self.measured()
        if m is None:
            return None
        for track in self.lanes:
            if track in self.sent:
                m[track] = np.asarray(self.sent[track], float)
        return m

    def busy(self):
        return bool(self.lanes)

    def playing(self):
        """{play_id: name} of the gestures with a lane."""
        return {ln.play_id: ln.name for ln in self.lanes.values()}

    # --- planning --------------------------------------------------------------

    def plan_clip(self, clip, start, speed=1.0, amplitude=1.0, end=None, check=True, base=None,
                  hand_line=None, profile=None):
        kw = dict(speed=speed, amplitude=amplitude, end=end, base=base,
                  hand_line=hand_line, profile=profile)
        if check:
            return T.plan(clip, start, self.robot, self.postures, self.collider,
                          stride=self.check_stride, **kw)
        return T.build(clip, start, self.robot, self.postures, **kw)

    # --- starting and stopping ----------------------------------------------------

    def start(self, plan, name=None, hold=False):
        """Run ``plan`` now on its tracks. Lanes of other gestures left without
        their partner tracks are sent home. Returns the play id."""
        now = time.monotonic()
        pid = self.next_id
        self.next_id += 1
        name = name or plan.name
        displaced = {ln.play_id for t, ln in self.lanes.items() if t in plan.tracks}
        for track in plan.tracks:
            self.lanes[track] = Lane(track, plan, now, pid, name, hold=hold)
        for other in displaced:
            self._send_home(other, now)
        self.events.append((pid, name, 'started'))
        return pid

    def _home_targets(self, lanes, cur):
        targets = {}
        back_now = float(cur['back'][0])
        for ln in lanes:
            if ln.track in M.ARMS:
                p = ln.plan
                name = p.end_postures.get(ln.track) or self.postures.nearest(
                    ln.track, cur[ln.track], back_now)
                if not self.postures.allowed(name, back_now):
                    name = self.postures.nearest(ln.track, cur[ln.track], back_now)
                targets[ln.track] = self.postures.poses[name][ln.track].copy()
            elif ln.track in ('head', 'back') and ln.track in ln.plan.start:
                targets[ln.track] = np.asarray(ln.plan.start[ln.track], float)
        return targets

    def _send_home(self, play_id, now, skip=()):
        lanes = [ln for t, ln in self.lanes.items() if ln.play_id == play_id and t not in skip]
        if not lanes:
            return
        cur = self.current()
        if cur is None:
            for ln in lanes:
                self.lanes.pop(ln.track, None)
            return
        targets = self._home_targets(lanes, cur)
        home = T.move_to(cur, targets, self.robot, name=f'{lanes[0].name} (home)')
        for ln in lanes:
            if ln.track in targets:
                self.lanes[ln.track] = Lane(ln.track, home, now, play_id, ln.name, home=True)
            else:
                self.lanes.pop(ln.track, None)   # eyes: just stop

    def stop(self, play_id=None, why='stopped'):
        """Send a gesture (or all) home from wherever it has got to."""
        now = time.monotonic()
        ids = {ln.play_id for ln in self.lanes.values()
               if play_id is None or ln.play_id == play_id}
        for pid in ids:
            if all(ln.home for ln in self.lanes.values() if ln.play_id == pid):
                continue
            self._send_home(pid, now)
            self.events.append((pid, self.playing().get(pid, ''), why))
        return bool(ids)

    def drop(self, why='dropped'):
        """Stop publishing everything at once (e-stop: the mux has the servos limp)."""
        for pid, name in self.playing().items():
            self.events.append((pid, name, why))
        self.lanes.clear()

    def release(self, track):
        """Stop publishing one track now (an arm goes limp)."""
        ln = self.lanes.pop(track, None)
        if ln is not None:
            self.events.append((ln.play_id, ln.name, f'released {track}'))

    def preempted(self, track, by):
        """A higher source took ``track``: drop it, send its partners home."""
        ln = self.lanes.pop(track, None)
        if ln is None:
            return
        self.events.append((ln.play_id, ln.name, f'{track} taken by {by}'))
        self._send_home(ln.play_id, time.monotonic())

    # --- the 50 Hz tick ---------------------------------------------------------

    def tick(self):
        now = time.monotonic()
        finished = []
        for track, ln in list(self.lanes.items()):
            t = now - ln.t0
            p = ln.plan
            if t <= p.duration or ln.hold:
                v = p.sample(min(t, p.duration))[track]
            elif track in M.ARMS and t <= p.duration + self.rest_hold_s:
                v = p.tracks[track][-1]
            else:
                finished.append(track)
                continue
            self._publish(track, v)
        for track in finished:
            ln = self.lanes.pop(track)
            if not any(o.play_id == ln.play_id for o in self.lanes.values()):
                self.events.append((ln.play_id, ln.name, 'done'))

    def _servo(self, target, speed, torque):
        s = ServoCmd()
        s.enabled = True
        s.target_location = float(target)
        s.target_speed = float(speed)
        s.target_acceleration = 0.0
        s.target_torque = float(torque)
        return s

    def _publish(self, track, v):
        v = np.asarray(v, float)
        self.sent[track] = v
        if track in M.ARMS:
            msg = ArmCmd()
            msg.joint_cmd = [self._servo(v[i], self.arm_speed,
                                         self.gripper_torque if i == M.GRIPPER else self.arm_torque)
                             for i in range(6)]
        elif track == 'head':
            msg = HeadCmd()
            msg.servos = [self._servo(v[i], self.head_speed, self.head_torque) for i in range(3)]
            msg.eye_pwm = [0, 0]
        elif track == 'back':
            msg = BackCmd()
            msg.position = float(v[0])
            msg.velocity = float(self.back_velocity)
            msg.acceleration = float(self.back_accel)
        else:
            msg = EyeCmd()
            msg.eye_pwm = [int(max(0, min(4095, round(x)))) for x in v[:2]]
        self.pubs[track].publish(msg)
