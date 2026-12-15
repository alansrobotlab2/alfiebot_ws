"""command_mux e-stop: the servos go limp, the back holds, the base stops.

The real node; what it sends to the boards is caught at its publishers.
"""
import os

from alfie_bringup.command_mux import CommandMuxNode, NUM_ARM_SERVOS, NUM_HEAD_SERVOS
from alfie_msgs.msg import RobotLowState
import pytest
import rclpy
from std_msgs.msg import Empty
from std_srvs.srv import Trigger
import yaml

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'command_mux.yaml')


class Catch:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


@pytest.fixture(scope='module', autouse=True)
def ros():
    os.environ['ROS_DOMAIN_ID'] = os.environ.get('MUX_TEST_DOMAIN', '79')
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def mux():
    node = CommandMuxNode()
    for name in node.pub:
        node.pub[name] = Catch()
    yield node
    node.destroy_node()


def _state(back=0.21, joint=0.7):
    st = RobotLowState()
    for s in st.servo_state:
        s.enabled = True
        s.current_location = joint
    st.back_state.current_position = back
    return st


def _last(mux, name):
    return mux.pub[name].msgs[-1]


def test_the_shipped_config_relaxes():
    params = yaml.safe_load(open(CONFIG))['/**']['ros__parameters']
    assert params['estop_hold'] is False


def test_estop_relaxes_every_servo_and_holds_the_back(mux):
    mux.state = _state()
    mux._on_estop(Empty())
    for arm in ('left_arm', 'right_arm'):
        assert [s.enabled for s in _last(mux, arm).joint_cmd] == [False] * NUM_ARM_SERVOS
    assert [s.enabled for s in _last(mux, 'head').servos] == [False] * NUM_HEAD_SERVOS
    assert _last(mux, 'back').position == pytest.approx(0.21)
    assert _last(mux, 'back').velocity == 0.0
    base = _last(mux, 'base')
    assert (base.linear.x, base.linear.y, base.angular.z) == (0.0, 0.0, 0.0)


def test_it_stays_relaxed_until_the_reset(mux):
    mux.state = _state()
    mux._on_estop(Empty())
    for _ in range(5):
        mux._forward()
    assert len(mux.pub['left_arm'].msgs) == 6
    assert not any(s.enabled for m in mux.pub['left_arm'].msgs for s in m.joint_cmd)
    mux._on_reset(Trigger.Request(), Trigger.Response())
    mux._forward()
    assert len(mux.pub['left_arm'].msgs) == 6, 'nothing sent until a source is fresh'


def test_relaxes_without_any_state_yet(mux):
    assert mux.state is None
    mux._on_estop(Empty())
    assert not any(s.enabled for s in _last(mux, 'right_arm').joint_cmd)
    assert mux.pub['back'].msgs == [], "the back's own watchdog brakes it"


def test_estop_hold_still_holds_the_pose(mux):
    mux.estop_hold = True
    mux.state = _state()
    mux._on_estop(Empty())
    arm = _last(mux, 'left_arm').joint_cmd
    assert all(s.enabled for s in arm)
    assert [s.target_location for s in arm] == pytest.approx([0.7] * NUM_ARM_SERVOS)
    assert _last(mux, 'back').position == pytest.approx(0.21)
