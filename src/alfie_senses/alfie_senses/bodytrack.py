"""
Tracking people by their whole body (no ROS here).

Detections come ~3 times a second with a normalized box and a DINOv2
embedding of the person's crop (clothes, build, hair: works from behind).
A detection joins the live track it overlaps most, if their appearance agrees;
else a track lost in the last REVIVE_S whose appearance it matches comes back
(same id, same name: someone who walked out of view and back); else it is a
new track. Names come from recognized faces inside the box (``name_from``)
and stay with the track when the face turns away.
"""
import itertools
from dataclasses import dataclass, field

import numpy as np

from alfie_senses.gestures import GestureState

LOST_S = 2.5          # a live track not matched this long is lost
REVIVE_S = 90.0       # a lost track can come back this long after
# Between two detections the box centre moved less than this part of the box's
# size: the person holds still in the picture (and so does the camera).
STILL_SHIFT = 0.12
MIN_IOU = 0.1
SAME_APPEARANCE = 0.55   # cosine, live-track association (with overlap)
REVIVE_APPEARANCE = 0.75  # cosine, reviving a lost track (no overlap to help)
EMB_KEEP = 8


@dataclass
class BodyDet:
    box: tuple                    # normalized x0, y0, x1, y1
    score: float
    emb: object = None            # unit vector or None
    keypoints: object = None      # (17, 3) pixels + conf, or None


@dataclass
class BodyTrack:
    id: int
    box: tuple
    score: float
    last_t: float
    first_t: float
    hits: int = 0                 # frames matched; body_node publishes from 3 on
    still: bool = False           # held still in the picture since the last detection
    name: str = ''
    embs: list = field(default_factory=list)
    keypoints: object = None
    gestures: GestureState = field(default_factory=GestureState)
    pointing: bool = False
    waving: bool = False
    lying: bool = False
    lying_since: float = None
    position: object = None       # (frame, x, y, distance) or None
    point: object = None          # (x, y) the pointing arm hits, or None

    def appearance(self):
        if not self.embs:
            return None
        m = np.mean(self.embs, axis=0)
        return m / (np.linalg.norm(m) + 1e-9)


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def _shift(a, b):
    """How far box b's centre is from a's, as a part of a's size (the larger
    of the two directions)."""
    w, h = max(1e-6, a[2] - a[0]), max(1e-6, a[3] - a[1])
    return max(abs((b[0] + b[2]) - (a[0] + a[2])) / 2 / w,
               abs((b[1] + b[3]) - (a[1] + a[3])) / 2 / h)


def _cos(a, b):
    if a is None or b is None:
        return None
    return float(np.dot(a, b))


class BodyTracker:
    def __init__(self):
        self.tracks = []          # live
        self.lost = []            # recently lost, for revival
        self._ids = itertools.count(1)

    def update(self, dets, now):
        """Match ``dets`` (BodyDet) to tracks; returns the tracks seen now."""
        pairs = []
        for i, d in enumerate(dets):
            for t in self.tracks:
                ov = iou(d.box, t.box)
                if ov < MIN_IOU:
                    continue
                sim = _cos(d.emb, t.appearance())
                if sim is not None and sim < SAME_APPEARANCE:
                    continue
                pairs.append((ov + (sim if sim is not None else 0.5), i, t))
        pairs.sort(key=lambda p: -p[0])
        used, taken, seen = set(), set(), []
        for _, i, t in pairs:
            if i in used or t.id in taken:
                continue
            used.add(i)
            taken.add(t.id)
            self._absorb(t, dets[i], now)
            seen.append(t)
        self.lost = [t for t in self.lost if now - t.last_t < REVIVE_S]
        for i, d in enumerate(dets):
            if i in used:
                continue
            t = self._revive(d)
            if t is None:
                t = BodyTrack(next(self._ids), d.box, d.score, now, now)
            self._absorb(t, d, now)
            self.tracks.append(t)
            seen.append(t)
        still = []
        for t in self.tracks:
            if now - t.last_t < LOST_S:
                still.append(t)
            else:
                t.pointing = t.waving = t.lying = False
                self.lost.append(t)
        self.tracks = still
        return seen

    def _revive(self, d):
        if d.emb is None:
            return None
        best = None
        for t in self.lost:
            sim = _cos(d.emb, t.appearance())
            if sim is not None and sim >= REVIVE_APPEARANCE and (best is None or sim > best[0]):
                best = (sim, t)
        if best is None:
            return None
        self.lost.remove(best[1])
        best[1].gestures = GestureState()
        return best[1]

    @staticmethod
    def _absorb(t, d, now):
        t.still = t.hits > 0 and _shift(t.box, d.box) < STILL_SHIFT
        t.box, t.score, t.last_t, t.keypoints = d.box, d.score, now, d.keypoints
        t.hits += 1
        if d.emb is not None:
            t.embs.append(np.asarray(d.emb, float))
            del t.embs[:-EMB_KEEP]

    def name_from(self, faces):
        """Give tracks the names of recognized faces (normalized boxes, same
        image) whose centre is in the top third of the body box."""
        for name, fb in faces:
            if not name:
                continue
            cx, cy = (fb[0] + fb[2]) / 2.0, (fb[1] + fb[3]) / 2.0
            best = None
            for t in self.tracks:
                x0, y0, x1, y1 = t.box
                if x0 <= cx <= x1 and y0 <= cy <= y0 + (y1 - y0) / 3.0:
                    area = (x1 - x0) * (y1 - y0)
                    if best is None or area < best[0]:
                        best = (area, t)
            if best is not None:
                for t in self.tracks:            # one name, one track
                    if t is not best[1] and t.name == name:
                        t.name = ''
                best[1].name = name
