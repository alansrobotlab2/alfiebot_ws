"""servotool lets go of everything when the e-stop engages, whoever engaged it."""
import os

from alfie_tools.servotool.ros.servo_bridge import ServoBridge
import pytest
import rclpy
from std_msgs.msg import Bool


@pytest.fixture
def bridge():
    os.environ['ROS_DOMAIN_ID'] = '79'
    rclpy.init()
    node = rclpy.create_node('servotool_estop_test')
    yield ServoBridge(node)
    node.destroy_node()
    rclpy.shutdown()


def test_estop_releases_what_is_held(bridge):
    for c in bridge.control.values():
        c.owned = True
    bridge._on_estop_state(Bool(data=False))
    assert all(c.owned for c in bridge.control.values())
    bridge._on_estop_state(Bool(data=True))
    assert not any(c.owned for c in bridge.control.values())
