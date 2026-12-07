"""
Camera feeds on their own node and executor, for face_node and pet_node.

Both nodes do slow work (detection, embedding, a blocking enroll service) on a
MultiThreadedExecutor, and also receive 30 Hz camera streams of which they only
keep the latest frames. On the MultiThreadedExecutor each frame rebuilt the
wait set over everything the node has. The streams go on a second node instead,
spun by rclpy's events executor (see alfie_bringup/spin.py): face_node went
from 70 % to 46 % of a core with a face in view, 39 % to 28 % without.
"""
import threading
import traceback

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node


class Feeds(Node):
    """``<node>_feeds``: subscriptions whose callbacks only store a message.

    use_global_arguments=False keeps the launch's node-name remap off it, so
    the owning node resolves each topic (namespace and remaps) for it.
    """

    def __init__(self, owner):
        super().__init__(f'{owner.get_name()}_feeds', namespace=owner.get_namespace(),
                         use_global_arguments=False, start_parameter_services=False)
        self._owner = owner

    def subscribe(self, msg_type, topic, callback, qos):
        return self.create_subscription(
            msg_type, self._owner.resolve_topic_name(topic), callback, qos)


def spin(node, feeds, threads=3):
    """Spin ``node`` on a MultiThreadedExecutor in a thread and ``feeds`` on the
    events executor here, until shutdown. If the node's executor dies, the
    whole process ends, so launch respawns it."""
    work = MultiThreadedExecutor(num_threads=threads)
    work.add_node(node)
    try:
        from rclpy.experimental import EventsExecutor
        fast = EventsExecutor()
    except ImportError:
        from rclpy.executors import SingleThreadedExecutor
        fast = SingleThreadedExecutor()
    fast.add_node(feeds)

    def run():
        try:
            work.spin()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        except Exception:           # noqa: BLE001 - reported, then the process ends
            node.get_logger().error(f'{node.get_name()} stopped:\n' + traceback.format_exc())
        finally:
            rclpy.try_shutdown()
    threading.Thread(target=run, daemon=True).start()
    try:
        fast.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        work.shutdown(timeout_sec=2.0)
        feeds.destroy_node()
