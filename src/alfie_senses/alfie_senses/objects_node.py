#!/usr/bin/env python3
"""
objects_node: remembers where everyday things are on the map.

Every ``scan_period_s`` (8 s) while the head is still, it asks
``nanoowl/detect`` for the household vocabulary below on the full left eye,
places each find with depth on the map and records it in the map's object
store (alfie_nav.objects, ``~/alfie_maps/<map>.objects.json``), with the
nearest named place. The agent answers "where are my keys?" from it and its
``find_object`` errand drives there.

It also forgets: a stored spot that is in clear view (inside the image, its
depth matching, nothing in front) but not detected in MISSES_TO_FORGET scans
in a row is dropped, so a moved object doesn't stay where it was.

Pauses while a GR00T policy runs or the agent is generating or speaking
(alfie_bringup gpu_mode). ``objects/scan`` (std_srvs/Trigger) scans now.
Positions are only recorded in the map frame: nothing is stored before
RTAB-Map has a map->odom transform.
"""
import json
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from alfie_bringup.gpu_mode import ModeFollower
from alfie_msgs.msg import HeadState
from alfie_msgs.srv import Detect
from alfie_nav.objects import ObjectStore, map_path
from alfie_nav.places import map_path as places_path
from alfie_nav.rooms import MappedPlaces, RoomStore, map_path as rooms_path
from alfie_senses.common import DepthLocator, stamp_s

# What OWL-ViT is asked for -> the name stored (alfie_nav.objects.SYNONYMS
# maps spoken names onto these).
VOCAB = {
    'a set of keys': 'keys', 'a cell phone': 'phone', 'a wallet': 'wallet',
    'a pair of glasses': 'glasses', 'a tv remote control': 'remote',
    'a soda can': 'soda can', 'a coffee mug': 'cup', 'a water bottle': 'bottle',
    'a backpack': 'backpack', 'a handbag': 'bag', 'a laptop': 'laptop',
    'a book': 'book', 'a pair of shoes': 'shoes', 'a jacket': 'jacket',
    'headphones': 'headphones', 'a toy': 'toy', 'an umbrella': 'umbrella',
    'a dog leash': 'leash', 'a tablet computer': 'tablet',
}
MAX_RANGE_M = 4.0
MAX_BOX_FRAC = 0.25          # bigger boxes are furniture-sized mistakes
Z_RANGE = (-0.1, 2.2)        # m above the floor
MISSES_TO_FORGET = 3
# Depth runs at 2 Hz while he stands idle (alfie_bringup gpu_mode) and lands
# ~0.2 s late; a scan waits for the head to be still, so a frame this old still
# shows the same view.
DEPTH_WITHIN_S = 0.7
VIEW_MARGIN = 0.08           # a spot this close to the image edge isn't "in view"


class ObjectsNode(Node):
    def __init__(self, depth=None):
        """``depth``: a DepthLocator to share (senses_node: body_node's), so
        TF and depth are decoded once."""
        super().__init__('objects_node')
        p = self.declare_parameter
        m = p('map', 'home').value
        self.image_topic = p('image_topic', 'stereo_camera/left_full/image_raw/compressed').value
        self.period = float(p('scan_period_s', 8.0).value)
        self.threshold = float(p('threshold', 0.18).value)
        self.verbose = bool(p('verbose', False).value)
        self.store = ObjectStore(map_path(m))
        self.places = MappedPlaces(places_path(m), RoomStore(rooms_path(m)))
        self.prompt = ', '.join(VOCAB)
        self.depth = depth or DepthLocator(self)
        self._head = []              # (t, [3 positions])
        self._groot = self._generating = False
        self._pending = None
        self._last = 0.0
        self._misses = {}            # (label, x, y) -> scans in view without a find
        self._lock = threading.Lock()
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        work = MutuallyExclusiveCallbackGroup()
        self.create_subscription(HeadState, '/alfie/low/headstate', self._on_head, qos)
        self.create_subscription(String, 'groot_client/status', self._on_groot, qos)
        self.create_subscription(Bool, 'generating',
                                 lambda msg: setattr(self, '_generating', bool(msg.data)), qos)
        self.cli = self.create_client(Detect, p('detect_service', 'nanoowl/detect').value,
                                      callback_group=work)
        self._now_event = threading.Event()
        self.gpu = ModeFollower(self)
        self.create_service(Trigger, 'objects/scan', self._on_scan,
                            callback_group=ReentrantCallbackGroup())
        self.create_timer(0.5, self._tick, callback_group=work)
        self.get_logger().info(f'object memory: {len(VOCAB)} kinds, every {self.period:.0f} s '
                               f'when still; {len(self.store.labels())} known on map {m!r}')

    def _on_head(self, msg):
        now = time.monotonic()
        self._head.append((now, [s.current_location for s in msg.servos]))
        self._head = [h for h in self._head if now - h[0] < 1.0]

    def _on_groot(self, msg):
        try:
            st = json.loads(msg.data or '{}')
        except ValueError:
            return
        self._groot = bool(st.get('active')) or st.get('state') in ('ACTIVE', 'CONNECTING')

    def _head_still(self):
        if len(self._head) < 3:
            return False
        pos = np.array([h[1] for h in self._head])
        return float(np.max(pos.max(axis=0) - pos.min(axis=0))) < 0.03

    def _tick(self, forced=False):
        now = time.monotonic()
        if self._pending is not None and now - self._pending < 5.0:
            return
        if not forced and (now - self._last < self.period or self._groot
                           or self._generating or self.gpu.background_waits(now)
                           or not self._head_still()):
            return
        if not self.cli.service_is_ready():
            return
        req = Detect.Request()
        req.prompt, req.threshold = self.prompt, self.threshold
        self._last = self._pending = now
        self.cli.call_async(req).add_done_callback(self._on_detect)

    def _on_scan(self, req, resp):
        self._done = threading.Event()
        self._tick(forced=True)
        ok = self._done.wait(6.0)
        resp.success = ok
        resp.message = getattr(self, '_summary', '') if ok else 'no scan (detector busy?)'
        return resp

    def _on_detect(self, fut):
        self._pending = None
        try:
            res = fut.result()
            if res is not None and res.ok:
                self._summary = self._record(res.detections)
        except Exception as e:     # noqa: BLE001
            self.get_logger().warn(f'object scan failed: {e!r}', throttle_duration_sec=30.0)
        finally:
            done = getattr(self, '_done', None)
            if done is not None:
                done.set()

    def _record(self, d):
        depth = self.depth.frame_at(stamp_s(d.header), DEPTH_WITHIN_S)
        if depth is None:
            return 'no depth'
        found = []
        for x in d.detections:
            label = VOCAB.get(x.label)
            if label is None or x.score < self.threshold:
                continue
            if (x.x1 - x.x0) * (x.y1 - x.y0) > MAX_BOX_FRAC:
                continue
            u, v = (x.x0 + x.x1) / 2, (x.y0 + x.y1) / 2
            cam = self.depth.point(depth, u, v, half=(max(0.01, (x.x1 - x.x0) / 4),
                                                      max(0.01, (x.y1 - x.y0) / 4)))
            if cam is None or cam[2] > MAX_RANGE_M:
                continue
            pts = self.depth.transform('map', depth, [cam])
            if pts is None:
                return 'not on a map yet'
            px, py, pz = (float(c) for c in pts[0])
            if not Z_RANGE[0] <= pz <= Z_RANGE[1]:
                continue
            place = self.places.nearest(px, py)[0]
            self.store.add(label, px, py, pz, x.score, place=place)
            found.append((label, px, py))
        gone = self._forget_missing(depth, found)
        if self.verbose or found or gone:
            self.get_logger().info(
                f'objects: saw {", ".join(f"{lab} ({x:.1f}, {y:.1f})" for lab, x, y in found) or "nothing"}'
                + (f'; gone: {", ".join(gone)}' if gone else ''))
        return f'saw {len(found)}' + (f', {len(gone)} gone' if gone else '')

    def _forget_missing(self, depth, found):
        """Count stored spots that are in clear view and not found; drop them
        after MISSES_TO_FORGET scans."""
        img = depth[0]
        h, w = img.shape
        fx, fy, cx, cy = self.depth._k
        gone = []
        for label in self.store.labels():
            spots = self.store.where(label)
            if not spots:
                continue
            pts = np.array([[s['x'], s['y'], s['z']] for s in spots])
            cam = self._map_to_camera(depth, pts)
            if cam is None:
                return gone
            for s, c in zip(spots, cam):
                key = (label, round(s['x'], 2), round(s['y'], 2))
                if any(lab == label and math.hypot(x - s['x'], y - s['y']) < 0.6
                       for lab, x, y in found):
                    self._misses.pop(key, None)
                    continue
                if c[2] < 0.4 or c[2] > MAX_RANGE_M - 0.5:
                    continue
                u, v = (c[0] / c[2] * fx + cx) / w, (c[1] / c[2] * fy + cy) / h
                if not (VIEW_MARGIN < u < 1 - VIEW_MARGIN and VIEW_MARGIN < v < 1 - VIEW_MARGIN):
                    continue
                seen = self.depth.point(depth, u, v, half=(0.01, 0.01))
                if seen is None or seen[2] < c[2] - 0.3:     # unknown, or something in front
                    continue
                self._misses[key] = self._misses.get(key, 0) + 1
                if self._misses[key] >= MISSES_TO_FORGET:
                    self.store.forget(label, near=(s['x'], s['y']))
                    self._misses.pop(key, None)
                    gone.append(f'{label} at ({s["x"]:.1f}, {s["y"]:.1f})')
        return gone

    def _map_to_camera(self, depth, pts):
        """Map points (N, 3) into the depth camera frame at its stamp."""
        _, frame, t = depth
        from rclpy.duration import Duration
        from rclpy.time import Time
        from tf2_ros import TransformException

        from alfie_senses.common import quat_matrix
        sec = int(t)
        try:
            tf = self.depth.buffer.lookup_transform(
                frame, 'map', Time(seconds=sec, nanoseconds=int((t - sec) * 1e9)),
                timeout=Duration(seconds=0.05))
        except TransformException:
            return None
        q, tr = tf.transform.rotation, tf.transform.translation
        return pts @ quat_matrix((q.x, q.y, q.z, q.w)).T + np.array([tr.x, tr.y, tr.z])


def main(args=None):
    rclpy.init(args=args)
    node = ObjectsNode()
    ex = MultiThreadedExecutor(num_threads=2)   # objects/scan waits for a scan
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
