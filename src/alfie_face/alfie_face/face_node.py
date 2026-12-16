"""
face_node — recognize people by face (YuNet + SFace on the CPU).

Every ``1 / process_hz`` s the latest left-eye frame is run through OpenCV's
YuNet face detector:

  * **full** (the whole eye at native resolution, ~104 deg, 800x582; the
    camera's ``left_full``): YuNet runs on it scaled to ``detect_width`` (640),
    and every face at least ``min_face_px`` wide (in full pixels) and
    ``recog_score`` confident is aligned on its 5 landmarks and embedded by
    SFace from the full-resolution frame (128-d, ~18 ms), anywhere in view.
  * Without full frames (the camera's ``publish_full:=false``) it falls back to
    **wide** (the same view at 352x256) to find faces plus **center** (a 1:1
    crop of the eye's middle, ~59 deg, the same pixels as full) to recognize them.

Published boxes are normalized over the whole eye: the same frame for full and
wide, and the one idle_behavior's face tracking uses. Recognition and naming
are in tracker.py and face_store.py.

Topics (namespace /alfie):
  faces          alfie_msgs/Faces  every processed frame with faces (and one
                                   empty message when the last face leaves)
  faces/arrived  std_msgs/String   a known person seen for the first time in
                                   ``greet_after_s`` (the agent greets them)
Service:
  face/enroll    alfie_msgs/EnrollFace  learn / forget a face
Subscribes:
  asrresult        voice ID (alfie_asr) -> AutoLinker
  speaker_bearing  where voices come from (idle_behavior) -> AutoLinker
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
from std_msgs.msg import Float32, String

from alfie_msgs.msg import ASRResult, Face, Faces
from alfie_msgs.srv import EnrollFace, RenamePerson
from std_srvs.srv import Trigger

from alfie_face import models
from alfie_face.face_store import FaceStore, clean_name, consistent
from alfie_face.tracker import (AutoLinker, Det, Tracker, circular_mean,
                                facing_from_landmarks)
from alfie_face import feeds
from alfie_face.feeds import Feeds


def scale_face(f, k):
    """A YuNet row (x, y, w, h, 5 landmarks, score) found on an image scaled by
    1/k, in the original image's pixels."""
    f = f.copy()
    f[:14] *= k
    return f


def _stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class FaceNode(Node):

    def __init__(self):
        super().__init__('face_node')
        p = self.declare_parameter
        full_topic = p('full_topic', 'stereo_camera/left_full/image_raw/compressed').value
        wide_topic = p('wide_topic', 'stereo_camera/left_wide/image_raw/compressed').value
        center_topic = p('center_topic', 'stereo_camera/left_center/image_raw/compressed').value
        self.wide_topic, self.full_topic = wide_topic, full_topic
        # YuNet on the full eye costs ~51 ms at 800 px and ~28 ms at 640 (CPU,
        # 2 threads); 640 still finds faces about 12 px wide in full pixels.
        self.detect_width = int(p('detect_width', 640).value)
        self.period = 1.0 / max(0.5, float(p('process_hz', 4.0).value))
        self.det_score = float(p('det_score', 0.6).value)
        # Recognize only faces this big (px, in the frame they're embedded from)
        # and this confident (YuNet scores side-on faces 0.6-0.8).
        self.min_face_px = float(p('min_face_px', 36.0).value)
        self.recog_score = float(p('recog_score', 0.8).value)
        self.max_embed = int(p('max_embed_per_frame', 3).value)
        self.pair_tol = float(p('pair_tolerance_sec', 0.07).value)
        # Eye geometry (gstreamer_camera_node): both streams are cut from one
        # eye_width x eye_height eye; center is a 1:1 crop of its middle.
        self.eye_w = float(p('eye_width', 800).value)
        self.eye_h = float(p('eye_height', 600).value)
        self.enroll_wait = float(p('enroll_wait_sec', 4.0).value)
        self.enroll_min = int(p('enroll_min_views', 3).value)
        # A taught face must resemble the face already taught under that name
        # (best similarity), else it is refused (FaceStore.check_learn).
        self.learn_plausible = float(p('learn_plausible', 0.3).value)
        hfov = float(p('camera_hfov_deg', 104.0).value)
        match_deg = float(p('bearing_match_deg', 20.0).value)
        self.greet_after = float(p('greet_after_sec', 1800.0).value)
        self.verbose = bool(p('verbose', False).value)
        store_dir = Path(p('store_dir', '~/.alfie_face').value).expanduser()
        model_dir = p('model_dir', models.MODEL_DIR).value
        autolink = bool(p('autolink_enabled', True).value)

        import cv2
        import numpy as np
        self._cv2, self._np = cv2, np
        cv2.setNumThreads(2)
        log = self.get_logger()
        self.ready = False
        # Models are local only (Alfie runs offline); never downloaded here.
        gone = models.missing(model_dir)
        if gone:
            log.error(f'face models missing from {model_dir}: {", ".join(gone)}. '
                      'Run `ros2 run alfie_face fetch_face_models` once while online. '
                      'Face recognition is off.')
            return
        mdir = Path(model_dir).expanduser()
        sface = mdir / models.SFACE
        self._dets = {}   # (w, h) -> YuNet sized for it
        self._yunet_path = str(mdir / models.YUNET)
        self.rec = cv2.FaceRecognizerSF.create(str(sface), '')

        self.store = FaceStore(
            store_dir / 'faceprints.json',
            threshold=float(p('match_threshold', 0.42).value),
            margin=float(p('match_margin', 0.05).value),
            max_samples=int(p('max_samples', 40).value))
        self.tracker = Tracker(self.store)
        self.linker = (AutoLinker(self.store, self.tracker, hfov_deg=hfov,
                                  match_deg=match_deg) if autolink else None)
        self._bearings = collections.deque(maxlen=200)   # (wall time, rad)
        self._lock = threading.Lock()
        self._presence_path = store_dir / 'presence.json'
        self._presence = self._load_presence()
        self._presence_dirty_t = None

        self._wide = self._center = self._last_wide = None
        self._full, self._full_t, self._source = None, -1e9, None
        self._had_faces = False
        img_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        work = MutuallyExclusiveCallbackGroup()
        # The three 30 Hz camera streams only keep their latest frame: they sit
        # on their own node and executor (feeds.py).
        self.feeds = Feeds(self)
        if full_topic:
            self.feeds.subscribe(CompressedImage, full_topic, self._on_full, img_qos)
        self.feeds.subscribe(CompressedImage, wide_topic,
                             lambda m: setattr(self, '_wide', m), img_qos)
        self.feeds.subscribe(CompressedImage, center_topic,
                             lambda m: setattr(self, '_center', m), img_qos)
        self.create_subscription(ASRResult, 'asrresult', self._on_asr, qos,
                                 callback_group=work)
        self.create_subscription(
            Float32, 'speaker_bearing',
            lambda m: self._bearings.append((time.time(), float(m.data))), qos)
        self.faces_pub = self.create_publisher(Faces, 'faces', qos)
        self.arrived_pub = self.create_publisher(String, 'faces/arrived', rel)
        self.create_service(RenamePerson, 'face/rename', self._on_rename)
        self.create_service(Trigger, 'face/list', self._on_list)
        self.create_service(EnrollFace, 'face/enroll', self._on_enroll,
                            callback_group=ReentrantCallbackGroup())
        self.create_timer(self.period, self._process, callback_group=work)
        counts = self.store.counts()
        self.ready = True
        log.info(f'face recognition on {full_topic or "(no full eye)"}, else {wide_topic} '
                 f'+ {center_topic}: '
                 f'{len(counts)} face(s) known '
                 f'({", ".join(f"{k}: {v}" for k, v in counts.items()) or "none"})')

    def _on_full(self, msg):
        self._full, self._full_t = msg, time.monotonic()

    # --- detection --------------------------------------------------------------

    def _decode(self, msg):
        np = self._np
        return self._cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8),
                                  self._cv2.IMREAD_COLOR)

    def _detect(self, img):
        h, w = img.shape[:2]
        det = self._dets.get((w, h))
        if det is None:
            det = self._cv2.FaceDetectorYN.create(self._yunet_path, '', (w, h),
                                                  self.det_score, 0.3, 20)
            self._dets[(w, h)] = det
        _, faces = det.detect(img)
        return [] if faces is None else list(faces)

    def _embed(self, img, face):
        crop = self.rec.alignCrop(img, face)
        return self.rec.feature(crop).reshape(-1)

    def _center_to_wide(self, img_c, img_w):
        """Map center-image pixels to normalized wide-image coordinates."""
        hc, wc = img_c.shape[:2]
        hw, ww = img_w.shape[:2]
        cx0, cy0 = (self.eye_w - wc) // 2, (self.eye_h - hc) // 2
        if self.eye_h * ww / hw > self.eye_w:      # wide trims top/bottom
            crop_w, crop_h = self.eye_w, round(self.eye_w * hw / ww)
        else:                                       # wide trims the sides
            crop_w, crop_h = round(self.eye_h * ww / hw), self.eye_h
        wx0, wy0 = (self.eye_w - crop_w) // 2, (self.eye_h - crop_h) // 2
        return lambda u, v: ((cx0 + u - wx0) / crop_w, (cy0 + v - wy0) / crop_h)

    def _full_dets(self, full):
        """Detect on the full eye scaled to detect_width, embed from full pixels."""
        cv2 = self._cv2
        img = self._decode(full)
        if img is None:
            return []
        h, w = img.shape[:2]
        scale = min(1.0, self.detect_width / float(w))
        small = img if scale >= 1.0 else cv2.resize(
            img, (round(w * scale), round(h * scale)), interpolation=cv2.INTER_AREA)
        faces = [scale_face(f, 1.0 / scale) for f in self._detect(small)]
        dets = [Det((f[0] / w, f[1] / h, (f[0] + f[2]) / w, (f[1] + f[3]) / h),
                    float(f[14]), facing=facing_from_landmarks(f)) for f in faces]
        budget = self.max_embed
        for i in sorted(range(len(faces)), key=lambda i: -faces[i][2]):
            if budget <= 0:
                break
            f = faces[i]
            if f[2] >= self.min_face_px and f[14] >= self.recog_score:
                dets[i].emb = self._embed(img, f)
                budget -= 1
        self._img_size = (w, h)
        return dets

    def _frame_dets(self, wide, center):
        img_w = self._decode(wide)
        if img_w is None:
            return []
        hw, ww = img_w.shape[:2]
        wfaces = self._detect(img_w)
        dets = [Det((f[0] / ww, f[1] / hw, (f[0] + f[2]) / ww, (f[1] + f[3]) / hw),
                    float(f[14]), facing=facing_from_landmarks(f)) for f in wfaces]
        budget = self.max_embed

        def recognizable(f):
            return f[2] >= self.min_face_px and f[14] >= self.recog_score

        img_c = None
        if center is not None and abs(_stamp(center) - _stamp(wide)) <= self.pair_tol:
            img_c = self._decode(center)
        if img_c is not None:
            to_wide = self._center_to_wide(img_c, img_w)
            cands = sorted((f for f in self._detect(img_c) if recognizable(f)),
                           key=lambda f: -f[2])
            for f in cands[:budget]:
                x0, y0 = to_wide(f[0], f[1])
                x1, y1 = to_wide(f[0] + f[2], f[1] + f[3])
                box = (x0, y0, x1, y1)
                cx, cy, bw = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0
                near = [d for d in dets if d.emb is None and abs(
                    (d.box[0] + d.box[2]) / 2 - cx) < bw and abs(
                    (d.box[1] + d.box[3]) / 2 - cy) < bw]
                emb = self._embed(img_c, f)
                # The center view has ~2.3x the pixels: its landmarks are steadier.
                facing = facing_from_landmarks(f)
                if near:
                    near[0].emb, near[0].facing = emb, facing
                else:   # too small for YuNet in the wide view
                    dets.append(Det(box, float(f[14]), emb, facing))
                budget -= 1
        # Faces too far to the side for the center view, but big enough as they are.
        for i in sorted(range(len(wfaces)), key=lambda i: -wfaces[i][2]):
            if budget <= 0:
                break
            if dets[i].emb is None and recognizable(wfaces[i]):
                dets[i].emb = self._embed(img_w, wfaces[i])
                budget -= 1
        self._img_size = (ww, hw)
        return dets

    # --- main loop --------------------------------------------------------------

    def _process(self):
        full = self._full
        use_full = full is not None and time.monotonic() - self._full_t < 1.0
        frame = full if use_full else self._wide
        if frame is None or frame is self._last_wide:
            return
        self._last_wide = frame
        source = self.full_topic if use_full else self.wide_topic
        if source != self._source:
            self.get_logger().info(f'faces from {source}')
            self._source = source
        try:
            dets = self._full_dets(frame) if use_full else self._frame_dets(frame, self._center)
        except Exception as e:  # a bad frame never kills the node
            self.get_logger().warn(f'face detection failed: {e}', throttle_duration_sec=30.0)
            return
        now = time.monotonic()
        with self._lock:
            seen, renamed = self.tracker.update(dets, now)
        for t, old in renamed:
            if t.name:
                self.get_logger().info(f'track {t.id}: {t.name} ({t.match_score:.2f})')
            else:
                self.get_logger().info(f'track {t.id}: no longer {old}')
        if self.verbose:
            for t in seen:
                if t.last_emb_t == now and t.votes:
                    n, s = t.votes[-1]
                    self.get_logger().info(
                        f'track {t.id} w={t.width:.2f}: best {s:.2f} {n or "(unknown)"}')
        self._update_presence({t.name for t in seen if t.name})
        if seen or self._had_faces:
            self._publish(frame, seen)
        self._had_faces = bool(seen)

    def _publish(self, wide, seen):
        msg = Faces()
        msg.header = wide.header
        msg.source_topic = self._source or self.wide_topic
        msg.image_width, msg.image_height = getattr(self, '_img_size', (0, 0))
        for t in seen:
            f = Face()
            f.track_id = t.id
            f.name = t.name
            f.match_score = float(t.match_score)
            f.score = float(t.score)
            f.facing = float(t.facing)
            f.x0, f.y0, f.x1, f.y1 = (float(v) for v in t.box)
            msg.faces.append(f)
        self.faces_pub.publish(msg)

    # --- presence / arrivals ----------------------------------------------------

    def _load_presence(self):
        try:
            return {k: float(v) for k, v in json.loads(self._presence_path.read_text()).items()}
        except (OSError, ValueError, AttributeError):
            return {}

    def _update_presence(self, names, announce=True):
        wall = time.time()
        for name in names:
            last = self._presence.get(name)
            if announce and (last is None or wall - last > self.greet_after):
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

    # --- voice link / enrollment --------------------------------------------------

    def _utterance_bearing(self, msg, pad=0.3):
        """Mean direction the utterance came from, or None if none was heard."""
        end = msg.speech_end or time.time()
        t0, t1 = end - float(msg.duration or 0.0) - pad, end + pad
        found = [b for t, b in list(self._bearings) if t0 <= t <= t1]
        return circular_mean(found) if found else None

    def _on_asr(self, msg):
        if self.linker is None or not msg.speaker:
            return
        bearing = self._utterance_bearing(msg)
        with self._lock:
            note = self.linker.on_speaker(msg.speaker, time.monotonic(), bearing)
        if note:
            self.get_logger().info(note)
            if self.store.has(msg.speaker):
                self._update_presence({msg.speaker}, announce=False)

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
            self.get_logger().info(f'enroll_face({name!r}, forget): {resp.message}')
            return resp
        track_id = int(req.track_id)
        deadline = time.monotonic() + self.enroll_wait
        while True:
            now = time.monotonic()
            with self._lock:
                t = self.tracker.enroll_candidate(now, self.enroll_min, track_id)
                if t is not None:
                    resp.ok, resp.message = self._learn(t, name, now, track_id >= 0)
                    break
                lost = track_id >= 0 and not any(
                    v.id == track_id for v in self.tracker.visible(now))
            if now >= deadline or lost:
                resp.ok, resp.message = False, (
                    "I can't see a face clearly enough. Face me from about an "
                    "arm's length to a metre away, then ask again.")
                if lost:
                    resp.message = ("I lost sight of the face your voice came from. "
                                    "Stand in front of me, facing me, and ask again.")
                break
            time.sleep(0.1)
        which = f', track {track_id}' if track_id >= 0 else ''
        self.get_logger().info(f'enroll_face({name!r}{which}): {resp.message}')
        return resp

    def _rename_locked(self, old, new):
        """Rename ``old`` (stored spelling) to ``new`` everywhere (lock held)."""
        self.store.rename(old, new)
        for t in self.tracker.tracks:
            if t.name == old:
                self.tracker.set_name(t, new)
        last = self._presence.pop(old, None)
        if last is not None:
            self._presence[new] = max(last, self._presence.get(new, 0.0))

    def _on_rename(self, req, resp):
        new = clean_name(req.new_name)
        with self._lock:
            old = self.store.canonical(req.old_name)
            if old is None:
                resp.ok, resp.message = False, f"I don't know a face called {req.old_name}"
            elif not new or new == old:
                resp.ok, resp.message = False, 'a different new name is required'
            else:
                dst = self.store.canonical(new) or new
                merged = dst in self.store.names()
                self._rename_locked(old, dst)
                resp.ok = True
                resp.message = (f'merged the face called {old} into {dst}' if merged
                                else f'renamed the face called {old} to {dst}')
        self.get_logger().info(f'rename({req.old_name!r} -> {req.new_name!r}): {resp.message}')
        return resp

    def _on_list(self, _req, resp):
        resp.success = True
        resp.message = json.dumps(self.store.counts())
        return resp

    def _learn(self, t, name, now, picked=False):
        """Fold ``t``'s recent views into ``name`` (caller holds the lock);
        ``picked``: the caller named the track (the speaker's), so it wasn't
        chosen for being nearest the middle."""
        name = self.store.canonical(name) or name
        takeover = bool(t.name) and t.name.lower() != name.lower()
        if takeover and not self.store.only_auto(t.name):
            return False, (f'that face looks like {t.name} to me. If that is wrong, '
                           f'ask me to forget {t.name}\'s face first.')
        embs = consistent(t.recent_embs(now, self.tracker.emb_window_s))
        verdict, best = self.store.check_learn(name, embs, self.learn_plausible)
        if verdict == 'differs':
            return False, (f"that face doesn't look like the {name} I know "
                           f"({best:.2f}). If I learned {name}'s face wrong, ask me "
                           f"to forget {name}'s face first, then teach it again.")
        guessed = ''
        if verdict == 'replace':
            # name's face was only guessed from their voice, and wrongly.
            self.store.forget(name)
            for o in self.tracker.tracks:
                if o is not t and o.name == name:
                    o.name = ''
                    o.votes.clear()
            guessed = (f"; the face I had guessed for {name} from their voice "
                       "wasn't this one, so I replaced it")
        renamed = ''
        if takeover:
            # Only ever learned from a voice label (which can be wrong): being
            # told outright who this is wins. Move those samples over.
            renamed = t.name
            self._rename_locked(renamed, name)
        before = self.store.counts().get(name, 0)
        added = self.store.add(name, embs, src='manual')
        self.tracker.set_name(t, name)
        t.embs = []
        self._presence[name] = time.time()
        others = len(self.tracker.visible(now)) - 1
        msg = f"learned {name}'s face from {len(embs)} view(s)"
        if before:
            msg = f"added {added} new view(s) of {name}'s face ({before + added} in all)"
        msg += guessed
        if renamed:
            msg += (f'; I had linked this face to the voice called "{renamed}", '
                    f'so it is {name} now')
        if others and not picked:
            msg += (f'; I can see {others} other face(s), so I used the one nearest '
                    'the middle of my view')
        return True, msg

    def destroy_node(self):
        if self.ready and self._presence_dirty_t is not None:
            self._save_presence()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FaceNode()
    try:
        feeds.spin(node, node.feeds)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
