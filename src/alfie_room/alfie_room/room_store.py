"""
room_store — the learned-room database (pure, no ROS / no model).

Holds one or more *exemplar embeddings* per named room and answers two questions:
``teach(name, vecs)`` (remember these views as room ``name``) and
``classify(vecs)`` (which known room do these views look most like?). Embeddings
are L2-normalized unit vectors, so cosine similarity is just a dot product.

Persistence is a single JSON file — ``{"meta": {...}, "rooms": {name: [{"vec":
[...], "ts": iso}, ...]}}`` — chosen over a binary format so the store stays
greppable and diff-friendly, matching the rest of Alfie's plain-file memory.
Vectors are a few hundred floats each and there are a handful of rooms, so JSON
is cheap here. ``meta`` records which encoder (and input size) made the vectors:
embeddings from a different encoder are not comparable, so the node warns when
they don't match.

Classification scores every room by, for each query view, its best cosine
similarity to that room's exemplars, averaged over the query views. One view is
the plain nearest-exemplar match; a head sweep averages over the whole room. A
result is called *unknown* when the best score is below ``sim_threshold`` OR its
lead over the runner-up is smaller than ``margin`` — the first guards against
"nothing looks familiar", the second against "two rooms look equally like this,
don't guess".

All public methods take an internal lock: the node calls them from several
HTTP worker threads at once.

This module is deliberately dependency-light (numpy only) so it unit-tests
without a camera, a model, or ROS.
"""
import json
import os
import tempfile
import threading
from datetime import datetime, timezone

import numpy as np

# Defaults; the node overrides these from ROS params.
DEFAULT_SIM_THRESHOLD = 0.6
DEFAULT_MARGIN = 0.08


def _now_iso():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def l2_normalize(vec):
    """Scale ``vec`` to unit length (float32).

    A zero vector is returned unchanged rather than divided by zero.
    """
    arr = np.asarray(vec, dtype=np.float32).reshape(-1)
    norm = float(np.linalg.norm(arr))
    if norm < 1e-12:
        return arr
    return arr / norm


def _as_views(vecs):
    """One vector or a list of vectors -> list of unit vectors."""
    arr = np.asarray(vecs, dtype=np.float32)
    if arr.ndim == 1:
        arr = arr.reshape(1, -1)
    return [l2_normalize(v) for v in arr]


class RoomStore:
    """A persistent set of rooms, each with a list of exemplar embeddings."""

    def __init__(self, path, sim_threshold=DEFAULT_SIM_THRESHOLD,
                 margin=DEFAULT_MARGIN, max_exemplars_per_room=0, meta=None):
        """``path`` is the JSON file backing the store (created on first write).

        ``max_exemplars_per_room`` caps how many exemplars a room keeps (0 =
        unbounded); when exceeded the oldest are dropped, so re-teaching a room
        slowly refreshes it rather than growing without bound. ``meta``
        describes the encoder making the vectors; it is written with the store
        and compared with what a loaded file recorded (``meta_mismatch``).
        """
        self.path = os.path.expanduser(path) if path else None
        self.sim_threshold = float(sim_threshold)
        self.margin = float(margin)
        self.max_exemplars_per_room = int(max_exemplars_per_room)
        self.meta = dict(meta or {})
        self.loaded_meta = {}
        self._lock = threading.RLock()
        # name -> np.ndarray of shape (n_exemplars, dim), each row L2-normalized.
        self._rooms = {}
        # name -> list of iso timestamps, parallel to the rows above.
        self._ts = {}
        self.load()

    # --- persistence ----------------------------------------------------------

    def load(self):
        """Load the store from disk; a missing/corrupt file yields an empty store."""
        with self._lock:
            self._rooms = {}
            self._ts = {}
            self.loaded_meta = {}
            if not self.path or not os.path.exists(self.path):
                return
            try:
                with open(self.path, "r") as f:
                    data = json.load(f)
            except (OSError, ValueError):
                return
            self.loaded_meta = dict(data.get("meta") or {})
            for name, exemplars in (data.get("rooms") or {}).items():
                vecs, stamps = [], []
                for ex in exemplars:
                    vec = ex.get("vec") if isinstance(ex, dict) else ex
                    if vec is None:
                        continue
                    vecs.append(l2_normalize(vec))
                    stamps.append(ex.get("ts", "") if isinstance(ex, dict) else "")
                if vecs:
                    self._rooms[name] = np.vstack(vecs)
                    self._ts[name] = stamps

    def meta_mismatch(self):
        """The keys whose loaded value differs from ``meta`` (rooms on disk
        made by another encoder), as {key: (loaded, current)}; {} if none or
        nothing was loaded."""
        with self._lock:
            if not self._rooms or not self.loaded_meta:
                return {}
            return {k: (self.loaded_meta.get(k), v) for k, v in self.meta.items()
                    if self.loaded_meta.get(k) != v}

    def save(self):
        """Atomically write the store to ``self.path`` (temp file + rename)."""
        if not self.path:
            return
        with self._lock:
            payload = {"meta": self.meta, "rooms": {
                name: [{"vec": self._rooms[name][i].tolist(), "ts": self._ts[name][i]}
                       for i in range(len(self._ts[name]))]
                for name in self._rooms
            }}
            os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
            fd, tmp = tempfile.mkstemp(dir=os.path.dirname(self.path) or ".",
                                       suffix=".tmp")
            try:
                with os.fdopen(fd, "w") as f:
                    json.dump(payload, f)
                os.chmod(tmp, 0o644)   # mkstemp makes it 0600
                os.replace(tmp, self.path)
            finally:
                if os.path.exists(tmp):
                    os.remove(tmp)
            self.loaded_meta = dict(self.meta)

    # --- mutation -------------------------------------------------------------

    def teach(self, name, vecs, *, replace=False, save=True):
        """Add ``vecs`` (one vector or a list) as exemplars of room ``name``.

        Creates the room if new; ``replace`` drops its old exemplars first.
        Returns the room's exemplar count after the addition.
        """
        name = (name or "").strip()
        if not name:
            raise ValueError("room name is required")
        views = _as_views(vecs)
        if not views:
            raise ValueError("no views to teach")
        rows = np.vstack(views)
        stamp = _now_iso()
        with self._lock:
            if name in self._rooms and not replace:
                self._rooms[name] = np.vstack([self._rooms[name], rows])
                self._ts[name] = self._ts[name] + [stamp] * len(views)
            else:
                self._rooms[name] = rows
                self._ts[name] = [stamp] * len(views)
            # Trim oldest exemplars if a cap is set.
            cap = self.max_exemplars_per_room
            if cap and len(self._ts[name]) > cap:
                drop = len(self._ts[name]) - cap
                self._rooms[name] = self._rooms[name][drop:]
                self._ts[name] = self._ts[name][drop:]
            if save:
                self.save()
            return len(self._ts[name])

    def forget(self, name, *, save=True):
        """Remove a room entirely. Returns True if it existed."""
        with self._lock:
            existed = name in self._rooms
            self._rooms.pop(name, None)
            self._ts.pop(name, None)
            if existed and save:
                self.save()
            return existed

    # --- query ----------------------------------------------------------------

    def rooms(self):
        """Return ``{name: exemplar_count}`` for every known room."""
        with self._lock:
            return {name: int(self._rooms[name].shape[0]) for name in self._rooms}

    def find(self, name):
        """The stored room name matching ``name`` case-insensitively, or None."""
        key = " ".join((name or "").lower().split())
        with self._lock:
            for stored in self._rooms:
                if " ".join(stored.lower().split()) == key:
                    return stored
        return None

    def classify(self, vecs):
        """Match one view or a list of views against known rooms.

        Returns a dict: ``{room, score, unknown, best_guess, runner_up,
        runner_up_score, scores, views, known_rooms}``. ``room`` is None (and
        ``unknown`` True) when the store is empty or the match fails the
        threshold/margin test.
        """
        views = _as_views(vecs)
        with self._lock:
            rooms = {k: v for k, v in self._rooms.items()}
        known = sorted(rooms)
        if not rooms or not views:
            return {"room": None, "score": 0.0, "unknown": True,
                    "best_guess": None, "runner_up": None, "runner_up_score": 0.0,
                    "scores": {}, "views": len(views), "known_rooms": known}

        q = np.vstack(views)                         # (n_views, dim)
        # Per room: each view's best exemplar similarity, averaged over views.
        scores = {name: float(np.mean(np.max(q @ ex.T, axis=1)))
                  for name, ex in rooms.items()}
        ranked = sorted(scores.items(), key=lambda kv: kv[1], reverse=True)

        best_name, best_score = ranked[0]
        runner_name, runner_score = (ranked[1] if len(ranked) > 1 else (None, 0.0))

        unknown = (best_score < self.sim_threshold or
                   (runner_name is not None and
                    (best_score - runner_score) < self.margin))

        return {
            "room": None if unknown else best_name,
            "score": round(best_score, 4),
            "unknown": unknown,
            "best_guess": best_name,          # the top match even when unknown
            "runner_up": runner_name,
            "runner_up_score": round(runner_score, 4),
            "scores": {k: round(v, 4) for k, v in scores.items()},
            "views": len(views),
            "known_rooms": known,
        }
