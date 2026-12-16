"""Eyes tells gpu_mode (alfie_bringup) when an errand needs depth."""
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("alfie_msgs.msg")

from alfie_agent.navigation import Eyes  # noqa: E402


class FakeNode:
    def __init__(self):
        self.said, self.timers, self.open = [], [], 0

    def create_subscription(self, *a, **k):
        self.open += 1
        return object()

    def destroy_subscription(self, sub):
        self.open -= 1

    def create_publisher(self, typ, topic, qos):
        assert topic == 'gpu/looking'
        pub = type('P', (), {})()
        pub.publish = lambda m: self.said.append(m.data)
        return pub

    def create_timer(self, period, cb):
        assert period <= 1.0            # gpu_mode forgets it after 3 s
        self.timers.append(cb)


def test_said_at_once_repeated_and_taken_back():
    node = FakeNode()
    eyes = Eyes(node, None, dict, dict, lambda: 0.0)
    node.timers[0]()
    assert node.said == []              # nobody is looking for anything
    eyes.start()
    assert node.said == [True]
    node.timers[0]()
    assert node.said == [True, True]
    eyes.stop()
    assert node.said[-1] is False
    node.timers[0]()
    assert node.said[-1] is False
