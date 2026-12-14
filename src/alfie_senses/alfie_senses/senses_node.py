#!/usr/bin/env python3
"""
senses_node: body_node, sound_node and objects_node in one process.

Each would load its own torch + CUDA context (~0.8 GB of the Orin's shared
memory apiece); together they share one. One single-threaded executor runs
all three: ViTPose (~25 ms at 3 Hz) and AST (~50 ms at 1 Hz) take turns, and
objects_node only waits on nanoowl's service and reads body_node's TF and
depth buffers (one copy of each). objects_node spins on a second thread: its
``objects/scan`` service blocks until a scan is back.

Parameters are per node as usual (``--ros-args -r`` / ``-p`` with the node
name prefix in a params file: body_node, sound_node, objects_node).
``enable_body`` / ``enable_sound`` / ``enable_objects`` (on senses_node
itself) turn pieces off.
"""
import threading

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node


def main(args=None):
    rclpy.init(args=args)
    cfg = Node('senses_node')
    want = {k: bool(cfg.declare_parameter(f'enable_{k}', True).value)
            for k in ('body', 'sound', 'objects')}
    import torch
    # The models run on the GPU; torch's CPU pool (one thread a core, spinning
    # between ops) only serves the feature extraction and small glue ops.
    torch.set_num_threads(2)
    nodes = []
    body = None
    if want['body']:
        from alfie_senses.body_node import BodyNode
        body = BodyNode()
        nodes.append(body)
    if want['sound']:
        from alfie_senses.sound_node import SoundNode
        nodes.append(SoundNode())
    try:        # the events executor (alfie_bringup/spin.py): cheaper per wakeup
        from rclpy.experimental import EventsExecutor
        ex = EventsExecutor()
    except ImportError:
        ex = SingleThreadedExecutor()
    for n in nodes:
        ex.add_node(n)
    side = None
    if want['objects']:
        # Its scan service waits on a detector reply the main executor would
        # have to deliver, so it spins apart (as its own MultiThreadedExecutor).
        from rclpy.executors import MultiThreadedExecutor

        from alfie_senses.objects_node import ObjectsNode
        objects = ObjectsNode(depth=body.depth if body is not None else None)
        nodes.append(objects)
        side = MultiThreadedExecutor(num_threads=2)
        side.add_node(objects)
        threading.Thread(target=side.spin, daemon=True).start()
    cfg.get_logger().info('senses: ' + ', '.join(k for k, v in want.items() if v))
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if side is not None:
            side.shutdown()
        for n in nodes:
            n.destroy_node()
        cfg.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
