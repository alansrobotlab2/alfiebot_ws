"""idle_behavior body turn: the base turns to face whoever the head found.

The head unwinds by the IMU's yaw so the gaze stays on them throughout.

Closed loop on a simulated robot: the head servo goes where it is told, the base
turns at the commanded rate (after a short lag, or not at all on the stand),
and the IMU reports the base's yaw.
"""
import math
import types

import pytest
import rclpy
from std_msgs.msg import String

from alfie_bringup.idle_behavior import IdleBehaviorNode

DT = 0.02  # 50 Hz, the node's tick


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init(args=['--ros-args', '-p', 'face_enabled:=false'])
    yield
    rclpy.shutdown()


class Sim:
    def __init__(self, person_deg, body_moves=True, lag_ticks=5):
        self.node = node = IdleBehaviorNode()
        self.t = 1000.0
        node._now = lambda: self.t
        self.person = math.radians(person_deg)  # world bearing, CCW+
        self.body = 0.0
        self.body_moves = body_moves
        self.az_queue = [0.0] * lag_ticks       # base response lag
        self.az = 0.0                           # last base command
        self.base_msgs = 0
        # The head already looks at them (a DOA turn or a face that settled).
        self.servo = node.yaw_sign * self.person
        node.base_pub = types.SimpleNamespace(publish=self._on_base)
        node.head_pub = types.SimpleNamespace(publish=self._on_head)
        self._feed()
        node.target = [self.servo, 0.0]
        node.target_changed = self.t - 5.0
        node.last_attention = self.t

    def _on_base(self, msg):
        self.az = msg.angular.z
        self.base_msgs += 1

    def _on_head(self, msg):
        self.servo = msg.servos[0].target_location

    def _feed(self):
        servo = lambda v: types.SimpleNamespace(current_location=v)  # noqa: E731
        self.node._on_head_state(types.SimpleNamespace(
            servos=[servo(self.servo), servo(0.0), servo(0.0)]))
        q = types.SimpleNamespace(w=math.cos(self.body / 2), x=0.0, y=0.0,
                                  z=math.sin(self.body / 2))
        self.node._on_imu(types.SimpleNamespace(orientation=q))

    def gaze_error(self):
        return abs(self.body + self.node.yaw_sign * self.servo - self.person)

    def step(self, attend=True):
        self.t += DT
        if attend:
            self.node.last_attention = self.t   # they're still in view
        self.az_queue.append(self.az if self.body_moves else 0.0)
        self.body += self.az_queue.pop(0) * DT
        self._feed()
        self.node._tick_attend()

    def run(self, seconds, **kw):
        worst = 0.0
        for _ in range(int(seconds / DT)):
            self.step(**kw)
            worst = max(worst, self.gaze_error())
        return worst


@pytest.mark.parametrize('person_deg', [60.0, -45.0, 150.0, -170.0])
def test_turns_to_face_them_keeping_the_gaze(person_deg):
    sim = Sim(person_deg)
    worst = sim.run(15.0)
    node = sim.node
    assert node.turn is None, 'the turn finished'
    assert sim.az == 0.0
    assert abs(sim.body - sim.person) < 0.07, 'the body faces them'
    assert abs(sim.servo) < 0.08, 'the head is back over the body'
    assert worst < 0.06, f'gaze wandered {math.degrees(worst):.1f} deg'


def test_small_offsets_leave_the_body_alone():
    sim = Sim(12.0)
    sim.run(5.0)
    assert sim.base_msgs == 0
    assert sim.body == 0.0


def test_waits_for_the_head_to_settle():
    sim = Sim(60.0)
    sim.node.target_changed = sim.t   # the head only just got there
    sim.run(0.8)
    assert sim.base_msgs == 0
    sim.run(1.0)
    assert sim.node.turn == 'turning'


def test_no_one_in_view_no_turn():
    sim = Sim(60.0)
    sim.node.last_attention = sim.t - 30.0
    sim.run(3.0, attend=False)
    assert sim.base_msgs == 0


def test_stall_on_the_stand_stops_and_rests():
    sim = Sim(90.0, body_moves=False)
    sim.run(3.0)
    node = sim.node
    assert node.turn is None, 'gave up'
    assert sim.az == 0.0
    assert node.turn_cooldown_until - sim.t > 25.0, 'long rest before the next try'
    assert sim.gaze_error() < 0.02, 'the head never moved off them'
    sim.run(5.0)
    assert node.turn is None


def test_stop_word_halts_at_once():
    sim = Sim(120.0)
    sim.run(2.0)
    assert sim.node.turn == 'turning' and sim.az != 0.0
    sim.node._on_detection_body(String(data='stop'))
    sim.step()
    assert sim.az == 0.0
    sim.run(3.0)
    assert sim.node.turn is None
    assert sim.node.turn_cooldown_until > sim.t


def test_another_base_source_takes_over():
    sim = Sim(120.0)
    sim.run(2.0)
    sim.node._on_base_busy(None)
    sim.step()
    assert sim.node.turn == 'stopping' and sim.az == 0.0


def test_another_head_source_takes_over():
    sim = Sim(120.0)
    sim.run(2.0)
    sim.node._on_higher_source(None)
    sim.step()
    assert sim.az == 0.0
    sim.run(1.0)
    assert sim.node.turn is None


def test_estop_lets_the_head_fall_and_resumes_from_there():
    sim = Sim(0.0)
    node = sim.node
    sim.run(0.5)
    sent = []
    node.head_pub = types.SimpleNamespace(publish=sent.append)
    node._on_estop_state(types.SimpleNamespace(data=True))
    servo = lambda v: types.SimpleNamespace(current_location=v)  # noqa: E731
    fallen = types.SimpleNamespace(servos=[servo(0.2), servo(0.6), servo(0.0)])
    for _ in range(50):
        sim.t += DT
        node._on_head_state(fallen)
        node._tick_attend()
    assert sent == [], 'nothing sent while stopped'
    assert node.sp[:2] == pytest.approx([0.2, 0.6])
    node._on_estop_state(types.SimpleNamespace(data=False))
    sim.t += DT
    node._tick_attend()
    first = [s.target_location for s in sent[0].servos[:2]]
    assert first == pytest.approx([0.2, 0.6], abs=0.05), 'no snap back to the old pose'
