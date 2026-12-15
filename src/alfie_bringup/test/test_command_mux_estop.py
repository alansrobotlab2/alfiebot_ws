"""command_mux e-stop: a latched stop from before the mux started is not replayed.

The real node, on the events executor as on the robot, against latched `estop`
publishers on a private ROS domain.
"""
import os
import time

import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty
from std_srvs.srv import Trigger

from alfie_bringup.command_mux import CommandMuxNode
from alfie_bringup.spin import events_executor

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)


@pytest.fixture(scope='module', autouse=True)
def ros():
    os.environ['ROS_DOMAIN_ID'] = os.environ.get('MUX_TEST_DOMAIN', '79')
    rclpy.init(args=['--ros-args', '-p', 'estop_replay_grace_sec:=0.5'])
    yield
    rclpy.shutdown()


class Rig:
    def __init__(self):
        self.helper = rclpy.create_node('estop_test_helper')
        self.pubs = []
        self.mux = None
        self.ex = None

    def stop_publisher(self):
        """A latched `estop` publisher, as master_low_status, servotool, etc."""
        p = self.helper.create_publisher(Empty, 'estop', LATCHED)
        self.pubs.append(p)
        return p

    def start_mux(self):
        self.mux = CommandMuxNode()
        self.ex = events_executor()
        self.ex.add_node(self.mux)
        self.ex.add_node(self.helper)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.ex.spin_once(timeout_sec=0.02)

    def close(self):
        if self.ex is not None:
            self.ex.remove_node(self.mux)
            self.ex.remove_node(self.helper)
            self.mux.destroy_node()
        self.helper.destroy_node()


@pytest.fixture
def rig():
    r = Rig()
    yield r
    r.close()


def test_old_latched_stop_is_not_replayed(rig):
    rig.stop_publisher().publish(Empty())
    time.sleep(1.5)                     # older than the grace when the mux starts
    rig.start_mux()
    rig.spin(3.0)
    assert rig.mux.estopped is False


def test_a_live_stop_still_stops(rig):
    rig.stop_publisher().publish(Empty())
    time.sleep(1.5)
    rig.start_mux()
    rig.spin(2.0)
    assert rig.mux.estopped is False
    rig.stop_publisher().publish(Empty())   # another node, now
    rig.spin(1.0)
    assert rig.mux.estopped is True


def test_a_stop_sent_while_the_mux_was_down_counts(rig):
    rig.stop_publisher().publish(Empty())   # within the grace of the start
    rig.start_mux()
    rig.spin(3.0)
    assert rig.mux.estopped is True


def test_reset_then_stop_again_from_the_same_publisher(rig):
    rig.start_mux()
    p = rig.stop_publisher()
    rig.spin(1.0)
    p.publish(Empty())
    rig.spin(1.0)
    assert rig.mux.estopped is True
    resp = rig.mux._on_reset(Trigger.Request(), Trigger.Response())
    assert resp.success and rig.mux.estopped is False
    rig.spin(1.0)
    assert rig.mux.estopped is False, 'the reset holds'
    p.publish(Empty())
    rig.spin(1.0)
    assert rig.mux.estopped is True
