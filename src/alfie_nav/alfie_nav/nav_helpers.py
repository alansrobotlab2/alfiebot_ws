#!/usr/bin/env python3
"""
nav_helpers: guard, nav_head, view_frame, map_filter and localizer in one process.

They're small Python nodes, but each ran its own TF listener (~10 % of a core
apiece just deserializing /alfie/tf) and its own DDS participant. Here they
share one TF buffer (guard's, with its 10 s cache) and one single-threaded
executor. It has to be the events executor: ~330 callbacks a second over five
nodes kept rclpy's default one at 65 % of a core (21 % on this one), and when
the Orin was busy it fell behind. /alfie/tf then queued up to 1.6 s, every
depth frame was newer than the TF at hand and was dropped, and the guard held
Nav2 back with 'no depth' for 40 s (2026-12-16).

Node names, topics and parameters are unchanged; nav.launch.py starts
this instead of the separate nodes (no ``name=``, which would rename them all).
map_filter (the planning map, map_filter_node.py) shares the buffer for the
Map Editor panel's robot marker, and asks the localizer (localizer_node.py)
whether Alfie knows where he is before it sends him to a room.
"""
import rclpy
from rclpy.executors import ExternalShutdownException

from alfie_bringup.spin import events_executor
from alfie_nav.guard_node import Guard
from alfie_nav.localizer_node import Localizer
from alfie_nav.map_filter_node import MapFilter
from alfie_nav.nav_head_node import NavHead
from alfie_nav.view_frame_node import ViewFrame


def main(args=None):
    rclpy.init(args=args)
    guard = Guard()
    map_filter, localizer = MapFilter(buffer=guard.buffer), Localizer(guard)
    map_filter.why_not_go, map_filter.localize = localizer.why_not_go, localizer.check_now
    nodes = [guard, NavHead(buffer=guard.buffer), ViewFrame(buffer=guard.buffer),
             map_filter, localizer]
    ex = events_executor()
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
