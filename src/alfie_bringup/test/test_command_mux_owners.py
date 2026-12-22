"""command_mux's mux/state: which source drives each subsystem.

The real node; what it says is caught at its publisher.
"""
import json
import os

from alfie_bringup.command_mux import CommandMuxNode
from alfie_msgs.msg import ArmCmd, HeadCmd
from geometry_msgs.msg import Twist
import pytest
import rclpy
from std_msgs.msg import Empty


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
    node.owners_pub = Catch()
    yield node
    node.destroy_node()


def feed(mux, sub, src, msg):
    s = mux.sources[sub][src]
    s.msg, s.stamp_ns = msg, mux._now_ns()


def said(mux):
    return json.loads(mux.owners_pub.msgs[-1].data)


def test_pause_holds_nav_still_and_lets_it_go_on(mux):
    go = Twist()
    go.linear.x = 0.2
    feed(mux, 'base', 'nav', go)
    feed(mux, 'base', 'pause', Twist())
    for _ in range(3):
        mux._forward()
    assert mux.pub['base'].msgs[-1].linear.x == 0.0
    mux.sources['base']['pause'].stamp_ns -= int(1e9)      # the agent let go
    mux._forward()
    assert mux.pub['base'].msgs[-1].linear.x > 0.0


def test_owners_follow_the_winners(mux):
    feed(mux, 'head', 'idle', HeadCmd())
    feed(mux, 'head', 'vr', HeadCmd())
    feed(mux, 'left_arm', 'groot', ArmCmd())
    feed(mux, 'base', 'nav', Twist())
    mux._forward()
    st = said(mux)
    assert st['estop'] is False
    assert st['owners'] == {'left_arm': 'groot', 'right_arm': None, 'head': 'vr',
                            'back': None, 'base': 'nav', 'eyes': None}


def test_a_change_waits_out_the_min_interval_and_repeats(mux):
    feed(mux, 'head', 'idle', HeadCmd())
    mux._forward()
    n = len(mux.owners_pub.msgs)
    feed(mux, 'head', 'vr', HeadCmd())
    mux._forward()                         # changed, but just sent
    assert len(mux.owners_pub.msgs) == n
    mux._owners_sent_ns -= int(0.25e9)
    mux._forward()
    assert said(mux)['owners']['head'] == 'vr'
    n = len(mux.owners_pub.msgs)
    mux._forward()                         # nothing changed: quiet
    assert len(mux.owners_pub.msgs) == n
    mux._owners_sent_ns -= int(1.1e9)
    feed(mux, 'head', 'vr', HeadCmd())
    mux._forward()                         # heartbeat
    assert len(mux.owners_pub.msgs) == n + 1


def test_estop_clears_every_owner(mux):
    feed(mux, 'head', 'vr', HeadCmd())
    mux._forward()
    mux._on_estop(Empty())
    mux._owners_sent_ns -= int(0.25e9)
    mux._forward()
    st = said(mux)
    assert st['estop'] is True and not any(st['owners'].values())
