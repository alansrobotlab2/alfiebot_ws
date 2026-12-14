#!/usr/bin/env python3
"""
nav_helpers: guard, nav_head and view_frame in one process.

They're small Python nodes, but each ran its own TF listener (~10 % of a core
apiece just deserializing /alfie/tf) and its own DDS participant. Here they
share one TF buffer (guard's, with its 10 s cache) and one single-threaded
executor. Node names, topics and parameters are unchanged; nav.launch.py
starts this instead of the three (no ``name=``, which would rename all three).
"""
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

from alfie_nav.guard_node import Guard
from alfie_nav.nav_head_node import NavHead
from alfie_nav.view_frame_node import ViewFrame


def main(args=None):
    rclpy.init(args=args)
    guard = Guard()
    nodes = [guard, NavHead(buffer=guard.buffer), ViewFrame(buffer=guard.buffer)]
    ex = SingleThreadedExecutor()
    for n in nodes:
        ex.add_node(n)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for n in nodes:
            n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
