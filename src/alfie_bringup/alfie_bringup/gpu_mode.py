#!/usr/bin/env python3
"""
gpu_mode: says what Alfie is doing, so the GPU's background work can step back.

gpu_priority.py shares the GPU between processes that are busy at once. That
is a share, not a queue: depth at the lowest tier still took about a sixth of
the GPU from a busy LLM, and a tier cannot change after a process has started.
So the work that can wait also asks for less while something more important
runs. This node publishes which of these it is on ``gpu/mode``, and each GPU
user follows it (ModeFollower); the first that applies wins:

    mode        when                                         stereo depth
    groot       a GR00T run                                  paused (by itself)
    driving     he moves, is about to, or needs to see       full rate
                where things are
    replying    the agent is generating or speaking          0.5 Hz
    attending   someone is in view                           4 Hz
    idle        nothing of the above                         2 Hz

"Driving" starts when he means to move, not when the wheels turn, and lasts
DRIVE_HOLD_S after the last of:
  * a Nav2 goal (go to, back up, drive, spin), from the moment it is accepted.
    A goal counts only while nav's base commands keep coming: a Nav2 that died
    mid-goal never sends the status that ends it;
  * the localizer finding out where he is (its pictures come out of the depth
    pipeline);
  * an errand that looks for someone or something (``gpu/looking``, from the
    agent): it places them with depth;
  * VR or the joystick (or a tool on nav's input) moving the base. His own
    turn to face a talker (``cmd/base/idle``) does not count: it happens in
    conversations, on the spot;
  * the nav guard holding Nav2 back for want of depth, in case the rest missed
    something.
If it starts late Nav2 waits: the guard lets no translation through without a
depth frame from the last 0.8 s.

``gpu/mode`` is a latched String, JSON, sent on every change and once a second:
    {"mode": "driving", "why": "nav goal", "driving": true, "replying": false,
     "looking": false}
driving / replying / looking are told apart from the mode so that "driving
while talking" can be acted on. Without it for STALE_S a follower does what it
did before there was a gpu_mode, so a dead gpu_mode costs speed, not function.
Each GPU user still watches GR00T itself.

Runs in the ``depth`` group.
"""
from collections import namedtuple
import json
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from alfie_msgs.msg import Bodies, Speaking
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from alfie_bringup.groot_busy import GrootBusy

GROOT, DRIVING, REPLYING, ATTENDING, IDLE = (
    'groot', 'driving', 'replying', 'attending', 'idle')
MODES = (GROOT, DRIVING, REPLYING, ATTENDING, IDLE)

MODE_TOPIC = '/alfie/gpu/mode'
LOOKING_TOPIC = '/alfie/gpu/looking'

DRIVE_HOLD_S = 5.0        # follow-me sends goal after goal; he pauses between them
REPLY_HOLD_S = 2.0        # from the last token to the first sound, and between clauses
ATTEND_HOLD_S = 5.0       # a person missed in a frame or two is still there
NAV_STALE_S = 30.0        # a goal with no base command from nav for this long is dead
LOOKING_STALE_S = 3.0     # gpu/looking is repeated every second
LOCALIZE_MAX_S = 120.0    # a localizer that died looking does not hold depth up for good
# `generating` and `speaking` are best-effort: the message that ends a reply
# can be lost, and then this ends it.
REPLY_MAX_S = 120.0
MOVING = 0.01             # m/s or rad/s: a base command that moves him

HEARTBEAT_S = 1.0
STALE_S = 3.5

NAV_ACTIONS = ('navigate_to_pose', 'navigate_through_poses',
               'backup', 'drive_on_heading', 'spin')
NAV_ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
              GoalStatus.STATUS_CANCELING)
DRIVERS = ('vr', 'joy', 'nav')                    # cmd/base/<source>
LOCALIZING = ('moved', 'checking', 'looking')     # nav/localization states

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)

State = namedtuple('State', 'mode driving replying looking')


class Rules:
    """The decision, without ROS. Times are monotonic seconds."""

    def __init__(self):
        self.groot = GrootBusy()
        self._flags = {'generating': (False, 0.0), 'speaking': (False, 0.0)}
        self._replied = None           # when a reply was last under way
        self._goals = {}               # Nav2 action -> since when a goal is active
        self._nav_cmd = None           # the last base command from nav, zeros too
        self._drove = None             # (when, why) something last called for driving
        self._localizing = None
        self._looking = None
        self._person = None

    # --- what comes in ------------------------------------------------------------

    def on_generating(self, value, now):
        self._flag('generating', value, now)

    def on_speaking(self, value, now):
        self._flag('speaking', value, now)

    def _flag(self, name, value, now):
        # Counted from the latest message, so a reply whose end was lost does
        # not leave the next one looking too old to be true.
        was, since = self._flags[name]
        if was and not value and now - since < REPLY_MAX_S:
            self._replied = now
        self._flags[name] = (bool(value), now)

    def on_goal(self, action, active, now):
        if not active:
            if self._goals.pop(action, None) is not None:
                self._drove = (now, 'nav goal')
        else:
            self._goals.setdefault(action, now)

    def on_base(self, source, vx, vy, wz, now):
        if source == 'nav':
            self._nav_cmd = now
        if max(abs(vx), abs(vy), abs(wz)) >= MOVING:
            self._drove = (now, f'base driven by {source}')

    def on_localization(self, text, now):
        try:
            state = json.loads(text).get('state')
        except (ValueError, AttributeError):
            return
        if state in LOCALIZING:
            self._localizing = now if self._localizing is None else self._localizing
        elif self._localizing is not None:
            self._localizing = None
            self._drove = (now, 'localizing')

    def on_looking(self, value, now):
        if not value and self._looking is not None:
            self._drove = (now, 'looking')
        self._looking = now if value else None

    def on_path_check(self, text, now):
        if text.startswith('no depth'):
            self._drove = (now, 'the guard waits for depth')

    def on_people(self, count, now):
        if count:
            self._person = now

    # --- what comes out -----------------------------------------------------------

    def _driving(self, now):
        """Why he counts as driving right now, or None."""
        for since in self._goals.values():
            if now - max(since, self._nav_cmd or since) < NAV_STALE_S:
                return 'nav goal'
        if self._localizing is not None and now - self._localizing < LOCALIZE_MAX_S:
            return 'localizing'
        if self._is_looking(now):
            return 'looking'
        return None

    def _is_looking(self, now):
        return self._looking is not None and now - self._looking < LOOKING_STALE_S

    def _is_replying(self, now):
        for value, since in self._flags.values():
            if value and now - since < REPLY_MAX_S:
                self._replied = now
        return self._replied is not None and now - self._replied < REPLY_HOLD_S

    def decide(self, now):
        """(State, why) at ``now``."""
        why = self._driving(now)
        if why is not None:
            self._drove = (now, why)
        driving = self._drove is not None and now - self._drove[0] < DRIVE_HOLD_S
        replying = self._is_replying(now)
        looking = self._is_looking(now)
        if self.groot.busy(now):
            mode, why = GROOT, 'GR00T run'
        elif driving:
            mode, why = DRIVING, self._drove[1]
        elif replying:
            mode, why = REPLYING, 'reply'
        elif self._person is not None and now - self._person < ATTEND_HOLD_S:
            mode, why = ATTENDING, 'someone in view'
        else:
            mode, why = IDLE, ''
        return State(mode, driving, replying, looking), why


def encode(state, why=''):
    return json.dumps({'mode': state.mode, 'why': why, 'driving': state.driving,
                       'replying': state.replying, 'looking': state.looking})


class ModeFollower:
    """The latest ``gpu/mode`` for a node that follows it."""

    def __init__(self, node=None, topic=MODE_TOPIC):
        self._last = None              # (when, State)
        if node is not None:
            node.create_subscription(
                String, topic, lambda m: self.on_text(m.data, time.monotonic()), LATCHED)

    def on_text(self, text, now):
        try:
            d = json.loads(text)
            mode = d['mode']
            state = State(mode, bool(d.get('driving')), bool(d.get('replying')),
                          bool(d.get('looking')))
        except (ValueError, KeyError, TypeError, AttributeError):
            return
        if mode in MODES:
            self._last = (now, state)

    def state(self, now=None):
        """The State, or None when gpu_mode has not been heard for STALE_S."""
        last = self._last
        now = time.monotonic() if now is None else now
        return last[1] if last is not None and now - last[0] < STALE_S else None

    def background_waits(self, now=None):
        """Background vision (dogs, object memory) leaves the GPU to a reply,
        unless an errand is looking for something right now."""
        s = self.state(now)
        return s is not None and s.replying and not s.looking


class GpuModeNode(Node):
    def __init__(self):
        super().__init__('gpu_mode')
        self.rules = Rules()
        self.sent = None
        self.sent_t = 0.0
        self.pub = self.create_publisher(String, MODE_TOPIC, LATCHED)

        fast = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        rel = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        r = self.rules
        self._on(Bool, 'groot_client/activate', rel,
                 lambda m, t: r.groot.on_activate(m.data, t))
        self._on(String, 'groot_client/status', rel,
                 lambda m, t: r.groot.on_status(m.data, t))
        self._on(Bool, 'generating', fast, lambda m, t: r.on_generating(m.data, t))
        self._on(Speaking, 'speaking', fast, lambda m, t: r.on_speaking(m.is_speaking, t))
        self._on(Bodies, 'bodies', fast, lambda m, t: r.on_people(len(m.bodies), t))
        self._on(Bool, 'gpu/looking', rel, lambda m, t: r.on_looking(m.data, t))
        self._on(String, 'nav/localization', LATCHED,
                 lambda m, t: r.on_localization(m.data, t))
        self._on(String, 'nav/path_check', rel, lambda m, t: r.on_path_check(m.data, t))
        for action in NAV_ACTIONS:
            # Latched, as the action servers send it: a goal already under way
            # when this node starts counts too.
            self._on(GoalStatusArray, f'nav/{action}/_action/status', LATCHED,
                     lambda m, t, a=action: r.on_goal(
                         a, any(s.status in NAV_ACTIVE for s in m.status_list), t))
        for source in DRIVERS:
            self._on(Twist, f'cmd/base/{source}', fast,
                     lambda m, t, s=source: r.on_base(
                         s, m.linear.x, m.linear.y, m.angular.z, t))
        self.create_timer(0.2, self._update)
        self._update()

    def _on(self, kind, topic, qos, handle):
        def got(msg):
            handle(msg, time.monotonic())
            self._update()
        self.create_subscription(kind, f'/alfie/{topic}', got, qos)

    def _update(self):
        now = time.monotonic()
        state, why = self.rules.decide(now)
        changed = state != self.sent
        if not changed and now - self.sent_t < HEARTBEAT_S:
            return
        if self.sent is None or state.mode != self.sent.mode:
            self.get_logger().info(f'GPU mode: {state.mode}' + (f' ({why})' if why else ''))
        self.sent, self.sent_t = state, now
        self.pub.publish(String(data=encode(state, why)))


def main(args=None):
    from alfie_bringup.spin import spin
    rclpy.init(args=args)
    node = GpuModeNode()
    try:
        spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
