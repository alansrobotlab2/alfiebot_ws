#!/usr/bin/env python3
"""
map_filter: RTAB-Map's 2D grid, cleaned for the planner.

Subscribes to ``map`` (RTAB-Map's grid, /alfie/nav/map in the nav namespace)
and publishes ``map_planning`` (latched): specks removed and the hand edits of
``~/alfie_maps/<map>.mapedits.json`` applied (mapedit.py). Nav2's global
costmap static layer reads that instead of the raw grid. The database is never
touched; whenever RTAB-Map republishes its grid, the edits go on again.

The Foxglove Map Editor panel talks to it over the bridge, std_msgs/String JSON:

  map_editor/state    latched, on change: the edits, speck size, soft value,
                      the grid's geometry, warnings
  map_editor/request  {"id", "action": "save", "edits": [...],
                       "speck_max_cells": n, "base_rev": rev}
  map_editor/reply    {"id", "ok", "error"?, "rev"?}
  map_editor/pose     geometry_msgs/PoseStamped, map -> base_footprint at
                      ``pose_rate_hz``, only while someone subscribes

Idle it does nothing but look at the edits file's timestamp once a second (an
edit by hand is picked up) and count the pose topic's subscribers.

It runs inside nav_helpers (sharing guard's TF buffer); ``ros2 run alfie_nav
map_filter`` runs it on its own.
"""
import array
import json
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from alfie_nav import mapedit as me


class MapFilter(Node):
    def __init__(self, buffer=None):
        super().__init__('map_filter')
        p = self.declare_parameter
        self.map_name = p('map', 'home').value
        map_dir = p('map_dir', '~/alfie_maps').value
        default_speck = int(p('speck_max_cells', 0).value)
        self.soft_value = int(p('soft_value', me.SOFT_VALUE).value)
        self.occupied = int(p('occupied_threshold', me.OCCUPIED).value)
        self.base = p('base_frame', 'base_footprint').value
        pose_rate = float(p('pose_rate_hz', 2.0).value)

        self.store = me.EditStore(me.edits_path(self.map_name, map_dir), default_speck)
        self.raw = None             # (data int8 HxW, origin, res, msg)
        self.last_out = None        # (bytes, info tuple) last published
        self.applied = True
        self.warnings = []
        self.stats = {}

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.out_pub = self.create_publisher(OccupancyGrid, 'map_planning', latched)
        self.state_pub = self.create_publisher(String, 'map_editor/state', latched)
        self.reply_pub = self.create_publisher(String, 'map_editor/reply', 10)
        self.pose_pub = self.create_publisher(PoseStamped, 'map_editor/pose', 1)
        self.create_subscription(OccupancyGrid, 'map', self._on_map, latched)
        self.create_subscription(String, 'map_editor/request', self._on_request, 10)
        self.create_timer(1.0, self._check_file)

        # nav_helpers shares guard's buffer. On its own the node only listens to
        # TF while a panel wants the pose: a Python listener costs ~10 % of a core.
        self.buffer, self.listener, self._own_buffer = buffer, None, buffer is None
        if pose_rate > 0:
            self.create_timer(1.0 / pose_rate, self._publish_pose)

        if self.store.error:
            self.get_logger().error(f'map_filter: {self.store.error}')
        self.get_logger().info(
            f'map_filter: map {self.map_name!r}, {len(self.store.doc["edits"])} edit(s), '
            f'speck filter {self.store.doc["speck_max_cells"]} cell(s) '
            f'({self.store.path}{"" if self.store.exists else ", not there yet"})')
        self._publish_state()

    # --- the grid -------------------------------------------------------------------

    def _on_map(self, msg):
        info = msg.info
        q = info.origin.orientation
        if abs(q.z) > 1e-6 or abs(q.x) > 1e-6 or abs(q.y) > 1e-6:
            self.get_logger().warn('map_filter: the grid origin is rotated; edits assume it is not',
                                   throttle_duration_sec=60.0)
        data = np.frombuffer(msg.data, np.int8)
        if data.size != info.width * info.height:
            self.get_logger().error(f'map_filter: grid has {data.size} cells, not '
                                    f'{info.width}x{info.height}; ignored')
            return
        self.raw = (data.reshape(info.height, info.width),
                    (info.origin.position.x, info.origin.position.y), info.resolution, msg)
        self._update()

    def _update(self):
        """Filter the grid we have with the edits we have; publish what changed.
        Never raises: this node shares nav_helpers' executor with the guard,
        and an exception here would take the guard down with it."""
        try:
            self._update_unsafe()
        except Exception as e:   # noqa: BLE001
            self.get_logger().error(f'map_filter: update failed ({type(e).__name__}: {e}); '
                                    'keeping the last planning map', throttle_duration_sec=10.0)

    def _update_unsafe(self):
        if self.raw is None:
            self._publish_state()
            return
        raw, origin, res, msg = self.raw
        doc = self.store.doc
        t0 = time.monotonic()
        self.applied, self.warnings = me.check_basis(doc['basis'], raw, origin, res,
                                                     self.occupied)
        edits = doc['edits'] if self.applied else []
        out, self.stats = me.apply(raw, origin, res, edits, doc['speck_max_cells'],
                                   self.soft_value, self.occupied)
        ms = (time.monotonic() - t0) * 1000
        for w in self.warnings:
            self.get_logger().warn(f'map_filter: {w}')
        info = msg.info
        key = (out.tobytes(), (info.width, info.height, info.resolution,
                               info.origin.position.x, info.origin.position.y))
        if key != self.last_out:
            grid = OccupancyGrid()
            grid.header = msg.header
            grid.info = msg.info
            grid.data = array.array('b', key[0])
            self.out_pub.publish(grid)
            self.last_out = key
            self.get_logger().info(
                f'map_filter: published {info.width}x{info.height}: '
                f'{self.stats["speck_cells"]} speck cell(s) in {self.stats["specks"]} speck(s) '
                f'removed, {self.stats["edited_cells"]} cell(s) edited'
                f'{"" if self.applied else " (edits NOT applied)"} ({ms:.0f} ms)')
        self._publish_state()

    def _check_file(self):
        try:
            changed = self.store.reload()
        except Exception as e:   # noqa: BLE001 - see _update
            self.get_logger().error(f'map_filter: reading the edits failed ({e})',
                                    throttle_duration_sec=60.0)
            return
        if changed:
            if self.store.error:
                self.get_logger().error(f'map_filter: {self.store.error}; keeping the last edits')
            else:
                self.get_logger().info(f'map_filter: {self.store.path} changed (rev '
                                       f'{self.store.doc["rev"]})')
            self._update()

    # --- the panel ------------------------------------------------------------------

    def _publish_state(self):
        doc = self.store.doc
        state = {
            'map': self.map_name, 'file': self.store.path, 'exists': self.store.exists,
            'rev': doc['rev'], 'saved': doc['saved'],
            'speck_max_cells': doc['speck_max_cells'], 'soft_value': self.soft_value,
            'occupied': self.occupied, 'edits': doc['edits'],
            'applied': self.applied, 'warnings': list(self.warnings),
            'error': self.store.error, 'stats': self.stats, 'stamp': time.time(),
            'grid': None,
        }
        if self.raw is not None:
            raw, origin, res, _ = self.raw
            state['grid'] = {'resolution': res, 'origin': list(origin),
                             'width': raw.shape[1], 'height': raw.shape[0]}
        self.state_pub.publish(String(data=json.dumps(state, separators=(',', ':'))))

    def _reply(self, rid, ok, **extra):
        self.reply_pub.publish(String(data=json.dumps({'id': rid, 'ok': ok, **extra})))

    def _on_request(self, msg):
        try:
            self._handle_request(msg)
        except Exception as e:   # noqa: BLE001 - see _update
            self.get_logger().error(f'map_filter: request failed ({type(e).__name__}: {e})')

    def _handle_request(self, msg):
        try:
            req = json.loads(msg.data)
            if not isinstance(req, dict):
                raise ValueError('a request is a JSON object')
        except ValueError as e:
            self._reply(None, False, error=f'bad request: {e}')
            return
        rid = req.get('id')
        action = req.get('action')
        if action != 'save':
            self._reply(rid, False, error=f'unknown action {action!r}')
            return
        try:
            grid_basis = None
            if self.raw is not None:
                raw, origin, res, _ = self.raw
                grid_basis = me.basis(raw, origin, res, self.occupied)
            rev = self.store.save(req.get('edits') or [],
                                  req.get('speck_max_cells', self.store.doc['speck_max_cells']),
                                  grid_basis, req.get('base_rev'))
        except (ValueError, TypeError, OSError) as e:
            self._reply(rid, False, error=str(e))
            return
        self.get_logger().info(f'map_filter: saved {len(self.store.doc["edits"])} edit(s), '
                               f'speck filter {self.store.doc["speck_max_cells"]} (rev {rev})')
        self._update()
        self._reply(rid, True, rev=rev)

    def _publish_pose(self):
        wanted = self.pose_pub.get_subscription_count() > 0
        if self._own_buffer:
            if wanted and self.listener is None:
                self.buffer = Buffer(cache_time=Duration(seconds=2.0))
                self.listener = TransformListener(self.buffer, self)
            elif not wanted and self.listener is not None:
                self.listener.unregister()
                self.listener = self.buffer = None
        if not wanted or self.buffer is None:
            return
        try:
            tf = self.buffer.lookup_transform('map', self.base, Time())
        except Exception:   # noqa: BLE001 - not localized yet, or no TF: just no marker
            return
        msg = PoseStamped()
        msg.header = tf.header
        t = tf.transform.translation
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = t.x, t.y, t.z
        msg.pose.orientation = tf.transform.rotation
        self.pose_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MapFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
