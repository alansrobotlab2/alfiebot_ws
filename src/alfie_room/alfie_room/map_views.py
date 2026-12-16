"""
map_views — where on the map was this picture taken? (no ROS / no model here)

RTAB-Map's database (``~/alfie_maps/<map>.db``) keeps every view the map was
built from, with its pose. Embedded with the room encoder (DINOv2), those views
answer "which of them looks like what I see now?", and their poses say roughly
where that is. RTAB-Map does the same with feature matches, precisely but only
when enough of them line up; this is rough and hard to put off.

Measured by finding the 1326 views of one map (2026-12-07, evening) in another
of the same house (2026-12-11, afternoon), each error including how far the two
maps disagree:

    views combined   within 1 m and 25 deg   within 2 m
    1                42 %                    83 %
    5                65-78 %                 93-98 %
    8 (a look-round) 76-80 %                 98 %

So it is a first guess for RTAB-Map to settle, never a position to drive on:

  * ``check(vec, pose)``  does one view fit the pose we believe? The views near
    it must look (almost) as much like it as the best one anywhere. Of right
    poses 70 % pass, of poses elsewhere in the house 2 %, turned on the spot
    6 %: a yes is worth something, a no is not.
  * ``locate(views)``     the base pose several views agree on, each taken from
    a known place relative to the base (a head sweep), and the lead over the
    best pose elsewhere. With 8 views and a lead of 0.1, 97 % were within 2 m
    and 40 deg, which is near enough for RTAB-Map to look in the right place
    (worst miss 2.3 m); with a lead of 0.2 all were (1.3 m).

Views are the left rectified eye at 480x288 (alfie_depth's ``image_resize``),
the picture RTAB-Map is given, not the room camera: same lens, same crop.
"""
import json
import math
import os
import sqlite3
import struct
import threading
import zlib

import numpy as np

NEAR_M, NEAR_RAD = 1.2, 0.6     # views this close to a pose are "there"
AGREE_GAP = 0.04                # ... and may look this much less alike than the best
TOP_K = 15                      # map views each view proposes a pose from
SIGMA_M, SIGMA_RAD = 0.6, 0.35  # how far proposals may be apart and support each other
APART_M, APART_RAD = 1.5, 0.8   # a pose this far off is another answer


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def _mat(blob):
    """An RTAB-Map compressed matrix: zlib data, then rows, cols and OpenCV type."""
    rows, cols, typ = struct.unpack('<3i', blob[-12:])
    kind = {0: np.uint8, 1: np.int8, 4: np.int32, 5: np.float32, 6: np.float64}[typ & 7]
    return np.frombuffer(zlib.decompress(blob[:-12]), kind).reshape(rows, -1)


def _planar(m):
    """(x, y, yaw) of a 3x4 transform."""
    return float(m[0, 3]), float(m[1, 3]), math.atan2(m[1, 0], m[0, 0])


def read_map(db):
    """{node id: (stamp, (x, y, yaw))} of a map's views, read-only (RTAB-Map may
    have it open). The optimized poses where the map has them."""
    con = sqlite3.connect(f'file:{os.path.expanduser(db)}?mode=ro', uri=True, timeout=5.0)
    try:
        poses = {}
        row = con.execute('SELECT opt_ids, opt_poses FROM Admin').fetchone()
        if row and row[0] and row[1]:
            ids = _mat(row[0]).ravel()
            mats = _mat(row[1]).astype(np.float32).reshape(-1, 3, 4)
            poses = {int(i): _planar(m) for i, m in zip(ids, mats)}
        out = {}
        for i, stamp, pose in con.execute(
                'SELECT Node.id, Node.stamp, Node.pose FROM Node JOIN Data ON Data.id = Node.id '
                'WHERE Data.image IS NOT NULL ORDER BY Node.id'):
            if poses:
                if i in poses:
                    out[i] = (stamp, poses[i])
            elif pose is not None:      # never closed cleanly: odometry's
                out[i] = (stamp, _planar(np.frombuffer(pose, np.float32).reshape(3, 4)))
        return out
    finally:
        con.close()


def read_images(db, ids):
    """Yield (node id, JPEG bytes)."""
    con = sqlite3.connect(f'file:{os.path.expanduser(db)}?mode=ro', uri=True, timeout=5.0)
    try:
        for i in ids:
            row = con.execute('SELECT image FROM Data WHERE id = ?', (i,)).fetchone()
            if row and row[0]:
                yield i, row[0]
    finally:
        con.close()


class MapViews:
    """The embedded views of one map. The embeddings are kept next to it in
    ``<map>.views.npz``, so a map is embedded once (1086 views: 47 s on the
    Orin), and one that was extended only where it is new. Poses are read from
    the map every time."""

    def __init__(self, db, meta=None):
        self.db = os.path.expanduser(db)
        self.cache = os.path.splitext(self.db)[0] + '.views.npz'
        self.meta = dict(meta or {})        # the encoder: other embeddings don't compare
        self._lock = threading.Lock()
        self.ids = np.zeros(0, int)
        self.vecs = np.zeros((0, 1), np.float32)
        self.poses = np.zeros((0, 3))

    def __len__(self):
        return len(self.ids)

    def _cached(self):
        """{(node id, stamp): vector} from the file, {} if it can't be used."""
        try:
            with np.load(self.cache, allow_pickle=False) as f:
                if json.loads(str(f['meta'])) != self.meta:
                    return {}
                return {(int(i), float(t)): v
                        for i, t, v in zip(f['ids'], f['stamps'], f['vecs'])}
        except (OSError, ValueError, KeyError):
            return {}

    def load(self, embed_jpeg, stop=lambda: False, progress=None):
        """Read the map and embed the views not in the cache with
        ``embed_jpeg(bytes) -> vector | None``. Returns how many were new."""
        nodes, have = read_map(self.db), self._cached()
        vecs = {i: have[(i, float(t))] for i, (t, _) in nodes.items() if (i, float(t)) in have}
        missing = [i for i in nodes if i not in vecs]
        for k, (i, jpeg) in enumerate(read_images(self.db, missing)):
            if stop():
                return k
            v = embed_jpeg(jpeg)
            if v is not None:
                vecs[i] = v
            if progress is not None:
                progress(k + 1, len(missing))
        ids = sorted(vecs)
        if missing and ids:
            tmp = f'{self.cache}.tmp{os.getpid()}.npz'
            np.savez(tmp, ids=np.array(ids), stamps=np.array([nodes[i][0] for i in ids]),
                     vecs=np.array([vecs[i] for i in ids], np.float32),
                     meta=np.array(json.dumps(self.meta)))
            os.replace(tmp, self.cache)
        with self._lock:
            self.ids = np.array(ids, int)
            self.vecs = np.array([vecs[i] for i in ids], np.float32).reshape(len(ids), -1)
            self.poses = np.array([nodes[i][1] for i in ids], float).reshape(-1, 3)
        return len(missing)

    def _snapshot(self):
        with self._lock:
            return self.vecs, self.poses

    def check(self, vec, pose, gap=AGREE_GAP):
        """Does a view fit being taken at map pose (x, y, yaw of the camera)?
        ``known`` False: the map has no view from there looking that way, so
        there is nothing to compare with."""
        vecs, poses = self._snapshot()
        sim = vecs @ np.asarray(vec, np.float32)
        best = int(sim.argmax())
        near = (np.hypot(poses[:, 0] - pose[0], poses[:, 1] - pose[1]) < NEAR_M) & \
            (np.abs(wrap(poses[:, 2] - pose[2])) < NEAR_RAD)
        here = float(sim[near].max()) if near.any() else None
        return {'agrees': here is not None and float(sim[best]) - here <= gap,
                'known': here is not None, 'similarity': round(float(sim[best]), 4),
                'here': None if here is None else round(here, 4),
                'best': [round(float(v), 3) for v in poses[best]]}

    def locate(self, views):
        """The base pose ``views`` agree on: [(vec, (x, y, yaw) of the camera
        seen from the base)]. {'pose', 'score', 'lead', 'views'}, or None
        without views."""
        vecs, poses = self._snapshot()
        if not views or not len(vecs):
            return None
        props, weights, whose = [], [], []
        for i, (vec, rel) in enumerate(views):
            sim = vecs @ np.asarray(vec, np.float32)
            top = np.argsort(-sim)[:TOP_K]
            yaw = wrap(poses[top, 2] - rel[2])
            c, s = np.cos(yaw), np.sin(yaw)
            # camera on the map = base on the map, then the camera from the base
            props.append(np.c_[poses[top, 0] - (c * rel[0] - s * rel[1]),
                               poses[top, 1] - (s * rel[0] + c * rel[1]), yaw])
            weights.append(sim[top])
            whose.append(np.full(len(top), i))
        props, weights, whose = np.vstack(props), np.concatenate(weights), np.concatenate(whose)
        d = np.hypot(props[:, None, 0] - props[None, :, 0], props[:, None, 1] - props[None, :, 1])
        a = np.abs(wrap(props[:, None, 2] - props[None, :, 2]))
        support = np.exp(-d**2 / (2 * SIGMA_M**2) - a**2 / (2 * SIGMA_RAD**2)) * weights[None, :]
        # Each view counts once, with its best proposal near the pose.
        score = sum(np.where(whose == i, support, 0.0).max(axis=1)
                    for i in range(len(views))) / len(views)
        b = int(score.argmax())
        w = support[b]
        pose = [float((w * props[:, 0]).sum() / w.sum()), float((w * props[:, 1]).sum() / w.sum()),
                math.atan2(float((w * np.sin(props[:, 2])).sum()),
                           float((w * np.cos(props[:, 2])).sum()))]
        other = (d[b] > APART_M) | (a[b] > APART_RAD)
        rival = float(score[other].max()) if other.any() else 0.0
        return {'pose': [round(v, 3) for v in pose], 'score': round(float(score[b]), 4),
                'lead': round(float(score[b]) - rival, 4), 'views': len(views)}
