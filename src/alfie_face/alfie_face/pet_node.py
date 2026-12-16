"""
pet_node — recognize the household's dogs (NanoOWL finds them, DINOv2 tells them apart).

About once a second (``detect_hz``) it asks alfie_nanoowl's on-demand
``nanoowl/detect`` service for ``prompt`` ("a dog") over the left wide eye. Each
box big enough to recognize (``min_box_px``) is cut out of the very frame the
detector saw (matched by header stamp), padded to a square and embedded by the
DINOv2 ViT-S/14 encoder alfie_room already ships (~9 ms on the GPU; loaded on
the first dog, so no VRAM is held until one turns up). Tracks, naming by vote
and the gallery are face_node's (tracker.py, face_store.py) with their own
thresholds and file: ``~/.alfie_face/petprints.json``.

Detection pauses while the agent is generating (`generating`) or speaking
(`gpu/mode`, alfie_bringup gpu_mode; not while an errand is looking for
someone) and while a GR00T policy runs (`groot_client/status`): they want the
GPU more than this.

Topics (namespace /alfie):
  pets          alfie_msgs/Pets   every detection round that saw an animal (and
                                  one empty message when the last one leaves)
  pets/arrived  std_msgs/String   a known pet seen for the first time in
                                  ``greet_after_sec`` (the agent says hello)
Services:
  pet/enroll    alfie_msgs/EnrollFace   learn / forget a pet ("this is Biscuit")
  pet/rename    alfie_msgs/RenamePerson
  pet/list      std_srvs/Trigger        JSON {name: samples}
"""
import collections
import json
import threading
import time
from pathlib import Path

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from alfie_bringup.gpu_mode import ModeFollower
from alfie_msgs.msg import Pet, Pets
from alfie_msgs.srv import Detect, EnrollFace, RenamePerson

from alfie_face.face_store import FaceStore, clean_name, consistent
from alfie_face.tracker import Det, Tracker
from alfie_face import feeds
from alfie_face.feeds import Feeds


def _stamp(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def species_of(label):
    """'a dog' -> 'dog'."""
    words = (label or '').split()
    if words and words[0].lower() in ('a', 'an', 'the'):
        words = words[1:]
    return ' '.join(words) or 'animal'


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def suppress(dets, overlap=0.5):
    """Keep the best of each group of overlapping boxes ([(box, score, label)])."""
    kept = []
    for d in sorted(dets, key=lambda d: -d[1]):
        if all(iou(d[0], k[0]) < overlap for k in kept):
            kept.append(d)
    return kept


def square_crop(img, box, pad=0.15):
    """The box (normalized) grown by ``pad`` and to a square, clipped to the image."""
    h, w = img.shape[:2]
    x0, y0, x1, y1 = box[0] * w, box[1] * h, box[2] * w, box[3] * h
    side = max(x1 - x0, y1 - y0) * (1.0 + 2.0 * pad)
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    a, b = int(max(0, cx - side / 2)), int(max(0, cy - side / 2))
    c, d = int(min(w, cx + side / 2)), int(min(h, cy + side / 2))
    return img[b:d, a:c]


class PetNode(Node):

    def __init__(self):
        super().__init__('pet_node')
        p = self.declare_parameter
        # Must be nanoowl's image_topic: boxes are cut from the frame it saw,
        # matched by stamp (each camera stream stamps its own frames).
        self.image_topic = p('image_topic', 'stereo_camera/left_full/image_raw/compressed').value
        self.prompt = p('prompt', 'a dog').value
        self.threshold = float(p('threshold', 0.15).value)
        self.detect_period = 1.0 / max(0.1, float(p('detect_hz', 1.0).value))
        self.enroll_period = 1.0 / max(0.1, float(p('enroll_detect_hz', 3.0).value))
        self.min_box_px = float(p('min_box_px', 28.0).value)
        self.crop_size = int(p('crop_size', 224).value)
        self.enroll_wait = float(p('enroll_wait_sec', 8.0).value)
        self.enroll_min = int(p('enroll_min_views', 3).value)
        self.greet_after = float(p('greet_after_sec', 1800.0).value)
        self.verbose = bool(p('verbose', False).value)
        model_path = Path(p('model_path', '~/alfiebot_ws/models/dinov2_vits14.onnx')
                          .value).expanduser()
        store_dir = Path(p('store_dir', '~/.alfie_face').value).expanduser()
        detect_service = p('detect_service', 'nanoowl/detect').value

        import cv2
        import numpy as np
        self._cv2, self._np = cv2, np
        self._model_path = model_path
        self._encoder = None
        self._encoder_failed = False
        # DINOv2 CLS similarity: the same dog across poses and light sits around
        # 0.6-0.8, different-looking dogs well below. Untested on Alfie's real
        # dogs yet: see README "Tuning" (verbose logs every score).
        self.store = FaceStore(
            store_dir / 'petprints.json',
            threshold=float(p('match_threshold', 0.6).value),
            margin=float(p('match_margin', 0.05).value),
            max_samples=int(p('max_samples', 60).value),
            redundant=float(p('redundant', 0.95).value))
        # Detections come ~1 s apart and dogs move: looser association, and a
        # track survives a missed round or two.
        self.tracker = Tracker(self.store, lost_s=3.5, match_dist=1.2,
                               emb_window_s=20.0, visible_s=3.0)
        self._species = {}      # track id -> species
        self._lock = threading.Lock()
        self._presence_path = store_dir / 'pet_presence.json'
        self._presence = self._load_presence()
        self._presence_dirty_t = None

        self._frames = collections.deque(maxlen=90)   # ~3 s of the 30 fps eye (~5 MB at full)
        self._pending = None      # monotonic time a detect call went out
        self._last_call = 0.0
        self._had_pets = False
        self._enrolling = 0       # enroll requests waiting (detect faster)
        self._generating = False
        self._groot = False

        img_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._work = MutuallyExclusiveCallbackGroup()
        # The 30 Hz eye is only buffered: on its own node and executor (feeds.py).
        self.feeds = Feeds(self)
        self.feeds.subscribe(CompressedImage, self.image_topic,
                             lambda m: self._frames.append(m), img_qos)
        self.create_subscription(Bool, 'generating',
                                 lambda m: setattr(self, '_generating', bool(m.data)), qos)
        self.create_subscription(String, 'groot_client/status', self._on_groot, qos)
        self.gpu = ModeFollower(self)
        self.detect_cli = self.create_client(Detect, detect_service,
                                             callback_group=self._work)
        self.pets_pub = self.create_publisher(Pets, 'pets', qos)
        self.arrived_pub = self.create_publisher(String, 'pets/arrived', rel)
        self.create_service(EnrollFace, 'pet/enroll', self._on_enroll,
                            callback_group=ReentrantCallbackGroup())
        self.create_service(RenamePerson, 'pet/rename', self._on_rename)
        self.create_service(Trigger, 'pet/list', self._on_list)
        self.create_timer(0.1, self._tick, callback_group=self._work)
        counts = self.store.counts()
        self.get_logger().info(
            f'pet recognition: "{self.prompt}" on {self.image_topic} every '
            f'{self.detect_period:.1f} s; {len(counts)} pet(s) known '
            f'({", ".join(f"{k}: {v}" for k, v in counts.items()) or "none"})')

    # --- inputs ---------------------------------------------------------------

    def _on_groot(self, msg):
        try:
            st = json.loads(msg.data or '{}')
        except ValueError:
            return
        self._groot = bool(st.get('active')) or st.get('state') in ('ACTIVE', 'CONNECTING')

    def _frame(self, header):
        want = _stamp(header)
        for m in reversed(list(self._frames)):   # appended to from another thread
            if _stamp(m.header) == want:
                return m
        return None

    # --- detection loop ---------------------------------------------------------

    def _tick(self):
        now = time.monotonic()
        if self._pending is not None:
            if now - self._pending < 5.0:
                return
            self._pending = None          # lost reply; try again
        period = self.enroll_period if self._enrolling else self.detect_period
        if now - self._last_call < period:
            return
        if (self._generating or self._groot or self.gpu.background_waits(now)) \
                and not self._enrolling:
            return
        if not self._frames or not self.detect_cli.service_is_ready():
            return
        req = Detect.Request()
        req.prompt, req.threshold = self.prompt, self.threshold
        self._last_call = self._pending = now
        self.detect_cli.call_async(req).add_done_callback(self._on_detect)

    def _on_detect(self, future):
        self._pending = None
        try:
            res = future.result()
        except Exception as e:
            self.get_logger().warn(f'detect failed: {e}', throttle_duration_sec=60.0)
            return
        if res is None or not res.ok:
            self.get_logger().warn(f'detect: {res.message if res else "no reply"}',
                                   throttle_duration_sec=60.0)
            return
        try:
            self._process(res.detections)
        except Exception as e:   # a bad frame never kills the node
            self.get_logger().warn(f'pet recognition failed: {e}', throttle_duration_sec=30.0)

    def _encoder_ready(self):
        if self._encoder is None and not self._encoder_failed:
            try:
                from alfie_room.encoder import Encoder
                self._encoder = Encoder(str(self._model_path), self.crop_size, self.crop_size)
                self.get_logger().info(
                    f'DINOv2 loaded ({self._encoder.providers[0]}) from {self._model_path}')
            except Exception as e:
                self._encoder_failed = True
                self.get_logger().error(
                    f'pet encoder unavailable ({e}); pets are detected but not recognized. '
                    'alfie_room README: export the DINOv2 ONNX model.')
        return self._encoder

    def _process(self, d):
        raw = [((x.x0, x.y0, x.x1, x.y1), float(x.score), x.label) for x in d.detections]
        found = suppress(raw)
        img = None
        if found:
            frame = self._frame(d.header)
            if frame is not None:
                img = self._cv2.imdecode(
                    self._np.frombuffer(bytes(frame.data), self._np.uint8),
                    self._cv2.IMREAD_COLOR)
        dets, species = [], []
        for box, score, label in found:
            emb = None
            if img is not None:
                h, w = img.shape[:2]
                big = max((box[2] - box[0]) * w, (box[3] - box[1]) * h) >= self.min_box_px
                enc = self._encoder_ready() if big else None
                if enc is not None:
                    crop = square_crop(img, box)
                    if crop.size:
                        emb = enc.embed_bgr(crop)
            dets.append(Det(box, score, emb))
            species.append(species_of(label))
        now = time.monotonic()
        with self._lock:
            seen, renamed = self.tracker.update(dets, now)
            for t, sp in zip(seen, species):
                self._species[t.id] = sp
            live = {t.id for t in self.tracker.tracks}
            for tid in [k for k in self._species if k not in live]:
                del self._species[tid]
            visible = self.tracker.visible(now)
        for t, old in renamed:
            self.get_logger().info(f'pet track {t.id}: {t.name or "no longer " + old}'
                                   + (f' ({t.match_score:.2f})' if t.name else ''))
        if self.verbose:
            for t in seen:
                if t.last_emb_t == now and t.votes:
                    n, s = t.votes[-1]
                    self.get_logger().info(
                        f'pet track {t.id} w={t.width:.2f}: best {s:.2f} {n or "(unknown)"}')
        self._update_presence({t.name for t in seen if t.name})
        if visible or self._had_pets:
            self._publish(d, visible)
        self._had_pets = bool(visible)

    def _publish(self, d, tracks):
        msg = Pets()
        msg.header = d.header
        msg.source_topic = d.source_topic or self.image_topic
        for t in tracks:
            p = Pet()
            p.track_id = t.id
            p.name = t.name
            p.species = self._species.get(t.id, 'animal')
            p.match_score = float(t.match_score)
            p.score = float(t.score)
            p.x0, p.y0, p.x1, p.y1 = (float(v) for v in t.box)
            msg.pets.append(p)
        self.pets_pub.publish(msg)

    # --- presence / arrivals ----------------------------------------------------

    def _load_presence(self):
        try:
            return {k: float(v) for k, v in json.loads(self._presence_path.read_text()).items()}
        except (OSError, ValueError, AttributeError):
            return {}

    def _update_presence(self, names):
        wall = time.time()
        for name in names:
            last = self._presence.get(name)
            if last is None or wall - last > self.greet_after:
                self.get_logger().info(f'{name} arrived')
                self.arrived_pub.publish(String(data=name))
            self._presence[name] = wall
            if self._presence_dirty_t is None:
                self._presence_dirty_t = wall
        if self._presence_dirty_t is not None and wall - self._presence_dirty_t > 30.0:
            self._save_presence()

    def _save_presence(self):
        try:
            self._presence_path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self._presence_path.with_suffix('.tmp')
            tmp.write_text(json.dumps({k: round(v, 1) for k, v in self._presence.items()}))
            tmp.replace(self._presence_path)
            self._presence_dirty_t = None
        except OSError as e:
            self.get_logger().warn(f'presence save failed: {e}', throttle_duration_sec=300.0)

    # --- services ------------------------------------------------------------------

    def _on_enroll(self, req, resp):
        name = clean_name(req.name)
        if not name:
            resp.ok, resp.message = False, 'a name is required'
            return resp
        if req.forget:
            resp.ok, resp.message = self.store.forget(name)
            with self._lock:
                for t in self.tracker.tracks:
                    if t.name.lower() == name.lower():
                        t.name = ''
                        t.votes.clear()
            self._presence.pop(name, None)
            self.get_logger().info(f'enroll_pet({name!r}, forget): {resp.message}')
            return resp
        if self._encoder_ready() is None:
            resp.ok, resp.message = False, "my pet recognizer isn't working right now"
            return resp
        self._enrolling += 1
        try:
            deadline = time.monotonic() + self.enroll_wait
            while True:
                now = time.monotonic()
                with self._lock:
                    t = self.tracker.enroll_candidate(now, self.enroll_min)
                    if t is not None:
                        resp.ok, resp.message = self._learn(t, name, now)
                        break
                if now >= deadline:
                    resp.ok, resp.message = False, (
                        "I can't see the dog well enough. Bring them within a couple "
                        "of metres, in front of me, and ask again.")
                    break
                time.sleep(0.2)
        finally:
            self._enrolling -= 1
        self.get_logger().info(f'enroll_pet({name!r}): {resp.message}')
        return resp

    def _learn(self, t, name, now):
        """Fold ``t``'s recent views into ``name`` (caller holds the lock)."""
        name = self.store.canonical(name) or name
        if t.name and t.name.lower() != name.lower():
            return False, (f'that looks like {t.name} to me. If that is wrong, ask me '
                           f'to forget {t.name} first.')
        embs = consistent(t.recent_embs(now, self.tracker.emb_window_s), min_sim=0.4)
        before = self.store.counts().get(name, 0)
        added = self.store.add(name, embs, src='manual')
        self.tracker.set_name(t, name)
        t.embs = []
        self._presence[name] = time.time()
        sp = self._species.get(t.id, 'animal')
        msg = f'learned {name} the {sp} from {len(embs)} view(s)'
        if before:
            msg = f'added {added} new view(s) of {name} ({before + added} in all)'
        others = len(self.tracker.visible(now)) - 1
        if others:
            msg += (f'; I can see {others} other animal(s), so I used the one nearest '
                    'the middle of my view')
        return True, msg

    def _on_rename(self, req, resp):
        new = clean_name(req.new_name)
        with self._lock:
            old = self.store.canonical(req.old_name)
            if old is None:
                resp.ok, resp.message = False, f"I don't know a pet called {req.old_name}"
            elif not new or new == old:
                resp.ok, resp.message = False, 'a different new name is required'
            else:
                dst = self.store.canonical(new) or new
                merged = dst in self.store.names()
                self.store.rename(old, dst)
                for t in self.tracker.tracks:
                    if t.name == old:
                        self.tracker.set_name(t, dst)
                last = self._presence.pop(old, None)
                if last is not None:
                    self._presence[dst] = max(last, self._presence.get(dst, 0.0))
                resp.ok = True
                resp.message = (f'merged the pet called {old} into {dst}' if merged
                                else f'renamed the pet called {old} to {dst}')
        self.get_logger().info(f'rename_pet({req.old_name!r} -> {req.new_name!r}): '
                               f'{resp.message}')
        return resp

    def _on_list(self, _req, resp):
        resp.success = True
        resp.message = json.dumps(self.store.counts())
        return resp

    def destroy_node(self):
        if self._presence_dirty_t is not None:
            self._save_presence()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PetNode()
    try:
        feeds.spin(node, node.feeds)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
