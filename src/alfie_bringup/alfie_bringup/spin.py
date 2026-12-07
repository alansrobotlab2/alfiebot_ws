"""
spin(node): run a node on rclpy's events executor.

rclpy's default executor rebuilds its wait set over every subscription, timer
and client of the node on each wakeup, so a node with a few dozen of them that
wakes 100+ times a second burns 40-50 % of a core doing nothing else. The
events executor (rclpy.experimental, shipped with this Jazzy build) is driven
by callbacks from the middleware instead. Measured on the robot:
idle_behavior 44 % -> 26 % of a core; a synthetic node shaped like agent_node
25 % -> 7 %.

It is single-threaded, like rclpy.spin: callbacks run one at a time, in the
order their events arrive. Not for nodes that rely on a MultiThreadedExecutor
to run callbacks side by side.
"""


def events_executor():
    try:
        from rclpy.experimental import EventsExecutor
        return EventsExecutor()
    except ImportError:          # an rclpy without it: the default executor
        from rclpy.executors import SingleThreadedExecutor
        return SingleThreadedExecutor()


def spin(node):
    executor = events_executor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.remove_node(node)
