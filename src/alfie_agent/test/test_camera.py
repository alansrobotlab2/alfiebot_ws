"""camera.Frames: the latest frame while a conversation is open, one on demand otherwise."""
import threading
import time
from types import SimpleNamespace

from alfie_agent import camera


class Node:
    """Subscriptions as a ROS node hands them out; ``publish`` delivers a frame."""

    def __init__(self):
        self.subs = {}          # topic -> callback
        self.made, self.destroyed = [], []

    def create_subscription(self, kind, topic, callback, qos):
        self.subs[topic] = callback
        self.made.append((topic, qos.reliability.name))
        return topic

    def destroy_subscription(self, topic):
        self.destroyed.append(topic)
        self.subs.pop(topic, None)

    def publish(self, topic, data):
        if topic in self.subs:
            self.subs[topic](SimpleNamespace(data=data))


def test_while_a_conversation_is_open_the_latest_frame_is_at_hand():
    node = Node()
    frames = camera.Frames(node)
    frames.start()
    frames.start()                                  # once is enough
    assert node.made == [(camera.TOPIC, 'BEST_EFFORT')]
    assert frames.latest() is None
    node.publish(camera.TOPIC, b'one')
    node.publish(camera.TOPIC, b'two')
    assert frames.latest() == b'two' and frames.grab() == b'two'
    assert node.made == [(camera.TOPIC, 'BEST_EFFORT')]     # grab made no new one
    frames.stop()
    assert node.destroyed == [camera.TOPIC] and frames.latest() is None
    frames.stop()                                   # harmless


def test_a_stale_frame_is_not_now():
    node = Node()
    frames = camera.Frames(node)
    frames.start()
    node.publish(camera.TOPIC, b'old')
    time.sleep(0.05)
    assert frames.latest(max_age_s=0.01) is None


def test_grab_outside_a_conversation_subscribes_for_one_frame():
    node = Node()
    frames = camera.Frames(node)
    threading.Timer(0.05, lambda: node.publish(camera.TOPIC, b'now')).start()
    assert frames.grab(timeout_s=1.0) == b'now'
    assert node.destroyed == [camera.TOPIC] and not frames.running()
    # ... and with no camera it gives up.
    assert frames.grab(timeout_s=0.05) is None


def test_grab_waits_for_a_frame_newer_than_a_stale_one():
    node = Node()
    frames = camera.Frames(node)
    frames.start()
    node.publish(camera.TOPIC, b'old')
    time.sleep(camera.FRESH_S + 0.05)
    threading.Timer(0.05, lambda: node.publish(camera.TOPIC, b'new')).start()
    assert frames.grab(timeout_s=1.0) == b'new'
    assert frames.running()                         # it was running: it stays


def test_native_is_one_frame_on_demand_over_a_reliable_reader():
    node = Node()
    frames = camera.Frames(node)
    threading.Timer(0.05, lambda: node.publish(camera.NATIVE_TOPIC, b'big')).start()
    assert frames.native(timeout_s=1.0) == b'big'
    assert node.made == [(camera.NATIVE_TOPIC, 'RELIABLE')]
    assert node.destroyed == [camera.NATIVE_TOPIC]
    assert frames.native(timeout_s=0.05) is None    # an older camera node: no such stream
