"""stereo_decode: how often it lets a stereo pair through in each GPU mode.

The real node, fed 30 fps camera frames by hand; time is the frames' stamps."""
import os

import cv2
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage

from alfie_bringup import gpu_mode as gm
from alfie_depth.stereo_decode_node import StereoDecodeNode

JPEG = cv2.imencode('.jpg', np.zeros((58, 80, 3), np.uint8))[1].tobytes()


@pytest.fixture
def node():
    old = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = '77'
    rclpy.init(args=['--ros-args', '-p', 'allow_uncalibrated:=true', '-p', 'rate_hz:=8.0'])
    n = StereoDecodeNode()
    n.sent = []
    for image_pub, _ in n._pubs.values():
        image_pub.publish = n.sent.append
    n.frame = 0
    yield n
    n.destroy_node()
    rclpy.shutdown()
    if old is None:
        os.environ.pop('ROS_DOMAIN_ID')
    else:
        os.environ['ROS_DOMAIN_ID'] = old


def say(node, mode, replying=False):
    import time
    node._gpu.on_text(gm.encode(gm.State(mode, mode == gm.DRIVING, replying, False)),
                      time.monotonic())


def feed(node, seconds):
    """Pairs let through in ``seconds`` of camera."""
    before = len(node.sent)
    for _ in range(int(seconds * 30)):
        node.frame += 1
        t = 1_000_000_000_000 + node.frame * 33_333_333
        m = CompressedImage(data=JPEG)
        m.header.stamp.sec, m.header.stamp.nanosec = t // 10**9, t % 10**9
        node._on_left(m)
        node._on_right(m)
    return (len(node.sent) - before) / 2


def test_rates(node):
    assert feed(node, 10) == pytest.approx(75, abs=2)         # no gpu_mode: rate_hz
    for mode, hz in ((gm.IDLE, 2.0), (gm.ATTENDING, 4.0), (gm.REPLYING, 0.5),
                     (gm.DRIVING, 7.5)):
        say(node, mode)
        assert feed(node, 20) / 20 == pytest.approx(hz, rel=0.15), mode


def test_driving_gets_depth_with_the_next_frame(node):
    say(node, gm.REPLYING)
    feed(node, 2.2)
    say(node, gm.DRIVING, replying=True)        # driving while talking: full rate
    assert feed(node, 0.2) >= 1
    assert feed(node, 10) / 10 == pytest.approx(7.5, rel=0.1)


def test_replying_never_looks_like_a_restart_or_a_stall(node):
    """Under the agent's 15 s RTAB-Map gap and the supervisor's 45 s."""
    say(node, gm.REPLYING)
    assert feed(node, 10) >= 4


def test_a_groot_run_still_pauses_it(node):
    say(node, gm.DRIVING)
    feed(node, 1)
    node._groot.on_activate(True, node._now_s())
    assert feed(node, 10) == 0


def test_switched_off_while_running(node):
    say(node, gm.REPLYING)
    node.set_parameters([Parameter('follow_gpu_mode', value=False)])
    assert feed(node, 10) == pytest.approx(75, abs=2)
