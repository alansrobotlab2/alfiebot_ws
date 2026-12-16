#!/usr/bin/env python3
"""
body_node: people tracked by their whole body, from the front or behind.

About 3 times a second (``rate_hz``) it asks alfie_nanoowl's ``nanoowl/detect``
for "a person" on the full-resolution left eye, then for each person:
  * ViTPose (base, fp16 on the GPU, ~10 ms a person beside the LLM; crop and
    heatmap decoding in pose.py): 17 body keypoints;
  * DINOv2 (alfie_room's encoder): an appearance embedding of the crop, so a
    track keeps its id, and its name, when the face turns away or the person
    steps out of view and back (bodytrack.py);
  * depth: where they stand on the map (odom when not localized), how far,
    whether the hips are near the floor;
  * gestures (gestures.py): pointing (and where the arm's line meets the
    floor), a raised / waving hand, lying down.
Names come from alfie_face's recognized faces inside the box.

Publishes ``bodies`` (alfie_msgs/Bodies) every processed frame with people,
and one empty message when the last leaves. Pauses while a GR00T policy runs,
and slows to ``replying_rate_hz`` while Alfie replies and stands still
(alfie_bringup gpu_mode).
Needs ``ros2 run alfie_senses fetch_models`` once (without ViTPose it still
tracks, with no gestures).
"""
import threading
import time

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from alfie_bringup.gpu_mode import ModeFollower
from alfie_msgs.msg import Bodies, Body, Faces
from alfie_msgs.srv import Detect
from alfie_senses import gestures as g
from alfie_senses import models, pose
from alfie_senses.bodytrack import BodyDet, BodyTracker
from alfie_senses.common import DepthLocator, FrameBuffer, stamp_s


# Depth comes at 4 Hz with someone in view (alfie_bringup gpu_mode), ~0.2 s
# after its picture, so the frame at hand is often older than
# common.DEPTH_MATCH_S. For someone who holds still (pointing, waving, lying)
# one this old is as good.
DEPTH_STILL_S = 0.45


def square_crop(img, box, pad=0.1):
    h, w = img.shape[:2]
    x0, y0, x1, y1 = box[0] * w, box[1] * h, box[2] * w, box[3] * h
    side = max(x1 - x0, y1 - y0) * (1 + pad)
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    a, b = int(max(0, cx - side / 2)), int(max(0, cy - side / 2))
    return img[b:int(min(h, cy + side / 2)), a:int(min(w, cx + side / 2))]


class BodyNode(Node):
    def __init__(self):
        super().__init__('body_node')
        p = self.declare_parameter
        self.image_topic = p('image_topic', 'stereo_camera/left_full/image_raw/compressed').value
        self.period = 1.0 / max(0.2, float(p('rate_hz', 3.0).value))
        # At least 1 Hz: a track not seen for 2.5 s is lost (bodytrack.LOST_S).
        self.reply_period = 1.0 / max(1.0, float(p('replying_rate_hz', 1.5).value))
        self.prompt = p('prompt', 'a person').value
        self.threshold = float(p('threshold', 0.15).value)
        self.min_box_px = float(p('min_box_px', 40.0).value)       # box height, full pixels
        self.max_people = int(p('max_people', 4).value)
        # A box counts as a person once it has been matched this many frames
        # (~1 s): one-off boxes on clutter never become a body anyone sees.
        self.confirm = int(p('confirm_frames', 3).value)
        # Gestures only on a box at least this tall (full pixels; a standing
        # person within ~4.5 m): the pose of a small figure is guesswork.
        self.gesture_min_px = float(p('gesture_min_box_px', 110.0).value)
        dino = p('reid_model', '~/alfiebot_ws/models/dinov2_vits14.onnx').value
        self.verbose = bool(p('verbose', False).value)

        import cv2
        self._cv2 = cv2
        log = self.get_logger()
        self.pose = None
        gone = models.missing('vitpose')
        if gone:
            log.error('ViTPose missing (run `ros2 run alfie_senses fetch_models` once while '
                      'online): tracking people without gestures.')
        else:
            self._load_pose()
        self.reid = None
        try:
            from pathlib import Path

            from alfie_room.encoder import Encoder
            self.reid = Encoder(str(Path(dino).expanduser()), 224, 224)
        except Exception as e:    # noqa: BLE001 - tracking without appearance still works
            log.error(f'DINOv2 unavailable ({e}): tracks by overlap only')

        self.tracker = BodyTracker()
        self._lock = threading.Lock()
        self._faces = (0.0, [])
        self._groot = False
        self._pending = None
        self._last = 0.0
        self._had = False
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        work = MutuallyExclusiveCallbackGroup()
        self.frames = FrameBuffer(self, self.image_topic)
        self.depth = DepthLocator(self)
        self.create_subscription(Faces, 'faces', self._on_faces, qos)
        self.create_subscription(String, 'groot_client/status', self._on_groot, qos)
        self.gpu = ModeFollower(self)
        self.cli = self.create_client(Detect, p('detect_service', 'nanoowl/detect').value,
                                      callback_group=work)
        self.pub = self.create_publisher(Bodies, 'bodies', qos)
        self.create_timer(0.1, self._tick, callback_group=work)
        log.info(f'body tracking: "{self.prompt}" on {self.image_topic} at '
                 f'{1 / self.period:.1f} Hz; pose {"on" if self.pose else "off"}, '
                 f're-id {"on" if self.reid else "off"}')

    def _load_pose(self):
        import torch
        from transformers import VitPoseForPoseEstimation
        d = models.model_dir('vitpose')
        self._torch = torch
        self.pose = VitPoseForPoseEstimation.from_pretrained(
            d, local_files_only=True, dtype=torch.float16).to('cuda').eval()

    # --- inputs ---------------------------------------------------------------------

    def _on_faces(self, msg):
        self._faces = (time.monotonic(), [(f.name, (f.x0, f.y0, f.x1, f.y1))
                                          for f in msg.faces if f.name])

    def _on_groot(self, msg):
        import json
        try:
            st = json.loads(msg.data or '{}')
        except ValueError:
            return
        self._groot = bool(st.get('active')) or st.get('state') in ('ACTIVE', 'CONNECTING')

    # --- loop -----------------------------------------------------------------------

    def _tick(self):
        now = time.monotonic()
        if self._pending is not None and now - self._pending < 3.0:
            return
        s = self.gpu.state(now)
        slow = s is not None and s.replying and not s.driving
        period = max(self.period, self.reply_period) if slow else self.period
        if now - self._last < period or self._groot:
            return
        if not self.frames.frames or not self.cli.service_is_ready():
            return
        req = Detect.Request()
        req.prompt, req.threshold = self.prompt, self.threshold
        self._last = self._pending = now
        self.cli.call_async(req).add_done_callback(self._on_detect)

    def _on_detect(self, fut):
        self._pending = None
        try:
            res = fut.result()
            if res is None or not res.ok:
                return
            self._process(res.detections)
        except Exception as e:    # noqa: BLE001 - a bad frame never kills the node
            self.get_logger().warn(f'body tracking failed: {e!r}', throttle_duration_sec=30.0)

    def _process(self, d):
        boxes = [((x.x0, x.y0, x.x1, x.y1), float(x.score)) for x in d.detections]
        boxes = _suppress(boxes)
        msg = self.frames.find(d.header)
        img = None
        if boxes and msg is not None:
            img = self._cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8),
                                     self._cv2.IMREAD_COLOR)
        dets = []
        if img is not None:
            h, w = img.shape[:2]
            boxes = [b for b in boxes if (b[0][3] - b[0][1]) * h >= self.min_box_px]
            # Two spare candidates: some boxes turn out not to be people.
            boxes = sorted(boxes, key=lambda b: -b[1])[:self.max_people + 2]
            kps = self._keypoints(img, [b for b, _ in boxes])
            people = []
            for (box, score), kp in zip(boxes, kps):
                if kp is not None:
                    # The pose tells a person from clutter, and one person in
                    # two boxes from two people.
                    if not g.plausible(kp) or any(
                            k is not None and g.same_person(kp, k, (b[3] - b[1]) * h)
                            for b, _, k in people):
                        continue
                people.append((box, score, kp))
            for box, score, kp in people[:self.max_people]:
                emb = None
                if self.reid is not None:
                    crop = square_crop(img, box)
                    if crop.size:
                        emb = self.reid.embed_bgr(crop)
                dets.append(BodyDet(box, score, emb, kp))
        now = time.monotonic()
        t_img = stamp_s(d.header)
        depth = self.depth.frame_at(t_img)
        older = depth or self.depth.frame_at(t_img, DEPTH_STILL_S)
        with self._lock:
            seen = self.tracker.update(dets, now)
            ft, faces = self._faces
            if now - ft < 1.0:
                self.tracker.name_from(faces)
            seen = [t for t in seen if t.hits >= self.confirm]
            for t in seen:
                self._measure(t, older if t.still else depth, img.shape[1::-1] if img is not None else None)
        if seen or self._had:
            self._publish(d, seen, img)
        self._had = bool(seen)

    def _keypoints(self, img, boxes):
        if self.pose is None or not boxes:
            return [None] * len(boxes)
        torch = self._torch
        h, w = img.shape[:2]
        rgb = self._cv2.cvtColor(img, self._cv2.COLOR_BGR2RGB)
        px = [(b[0] * w, b[1] * h, b[2] * w, b[3] * h) for b in boxes]
        x, regs = pose.crops(rgb, px)
        with torch.inference_mode():
            out = self.pose(pixel_values=torch.from_numpy(x).to('cuda', torch.float16))
        return pose.decode(out.heatmaps.float().cpu().numpy(), regs)

    def _measure(self, t, depth, size):
        """Position, pointing target and gestures of a track this frame."""
        t.position, t.point = None, None
        kp = t.keypoints
        hip_h = None
        if depth is not None:
            cx = (t.box[0] + t.box[2]) / 2
            cy = t.box[1] + 0.45 * (t.box[3] - t.box[1])
            torso = self.depth.point(depth, cx, cy, half=(0.25 * (t.box[2] - t.box[0]) / 2, 0.08))
            if torso is not None:
                frame, pts = self.depth.world(depth, [torso])
                if frame is not None:
                    t.position = (frame, float(pts[0][0]), float(pts[0][1]), float(torso[2]))
            if kp is not None and size is not None:
                hip_h = self._hip_height(kp, depth, size)
        raised = point = lie = False
        if (kp is not None and size is not None
                and (t.box[3] - t.box[1]) * size[1] >= self.gesture_min_px):
            arm = g.pointing_arm(kp)
            point = arm is not None
            if point and depth is not None:
                t.point = self._pointed(arm, depth, size)
            raised = g.hand_raised(kp)
            bw = (t.box[2] - t.box[0]) * size[0]
            bh = (t.box[3] - t.box[1]) * size[1]
            lie = g.lying(kp, (bw, bh), hip_h)
        t.pointing, t.waving, t.lying = t.gestures.update(point, raised, lie)
        if t.lying:
            t.lying_since = t.lying_since or time.monotonic()
        else:
            t.lying_since = None

    def _pt(self, depth, xy, size, fallback_z=None):
        u, v = xy[0] / size[0], xy[1] / size[1]
        p = self.depth.point(depth, u, v)
        if p is None and fallback_z is not None:
            fx, fy, cx, cy = self.depth._k
            dh, dw = depth[0].shape
            p = np.array([(u * dw - cx) / fx * fallback_z, (v * dh - cy) / fy * fallback_z,
                          fallback_z])
        return p

    def _pointed(self, arm, depth, size):
        shoulder = self._pt(depth, arm[0], size)
        if shoulder is None:
            return None
        # A wrist out in front of the body reads no depth of its own often:
        # then it is taken at the shoulder's distance (pointing sideways).
        wrist = self._pt(depth, arm[1], size, fallback_z=shoulder[2])
        frame, pts = self.depth.world(depth, [shoulder, wrist])
        if frame is None:
            return None
        hit = g.ray_to_floor(pts[0], pts[1])
        return None if hit is None else (frame, hit[0], hit[1])

    def _hip_height(self, kp, depth, size):
        hips = [kp[i] for i in (g.L_HIP, g.R_HIP) if kp[i, 2] >= g.MIN_CONF]
        if not hips:
            return None
        xy = np.mean([h[:2] for h in hips], axis=0)
        p = self._pt(depth, xy, size)
        if p is None:
            return None
        out = self.depth.transform('base_footprint', depth, [p])
        return None if out is None else float(out[0][2])

    def _publish(self, d, seen, img):
        msg = Bodies()
        msg.header = d.header
        msg.source_topic = self.image_topic
        if img is not None:
            msg.image_height, msg.image_width = img.shape[:2]
        w, h = msg.image_width or 1, msg.image_height or 1
        for t in seen:
            b = Body()
            b.track_id, b.name, b.score = t.id, t.name, float(t.score)
            b.x0, b.y0, b.x1, b.y1 = (float(v) for v in t.box)
            if t.keypoints is not None:
                b.kx = [float(v) / w for v in t.keypoints[:, 0]]
                b.ky = [float(v) / h for v in t.keypoints[:, 1]]
                b.kconf = [float(v) for v in t.keypoints[:, 2]]
            if t.position is not None:
                b.has_position = True
                b.frame_id, b.x, b.y, b.distance = t.position[0], *map(float, t.position[1:])
            if t.point is not None:
                b.point_valid = True
                b.point_x, b.point_y = float(t.point[1]), float(t.point[2])
                b.frame_id = b.frame_id or t.point[0]
            b.pointing, b.waving, b.lying = t.pointing, t.waving, t.lying
            msg.bodies.append(b)
        self.pub.publish(msg)
        if self.verbose:
            self.get_logger().info(' | '.join(
                f'#{t.id} {t.name or "?"} {"P" if t.pointing else ""}{"W" if t.waving else ""}'
                f'{"L" if t.lying else ""} {t.position[3] if t.position else 0:.1f}m'
                for t in seen))


def _suppress(boxes, overlap=0.5):
    from alfie_senses.bodytrack import iou
    kept = []
    for b in sorted(boxes, key=lambda b: -b[1]):
        if all(iou(b[0], k[0]) < overlap for k in kept):
            kept.append(b)
    return kept


def main(args=None):
    rclpy.init(args=args)
    node = BodyNode()
    # Single-threaded: rclpy's multi-threaded executor alone costs ~8% of a
    # core here (measured with this node's TF listener and timer).
    ex = SingleThreadedExecutor()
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
