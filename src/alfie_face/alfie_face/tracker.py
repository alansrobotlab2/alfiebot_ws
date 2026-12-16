"""
tracker — follow faces across frames, recognize them by vote, link voices.

Detections arrive as ``Det(box, score, emb)``: ``box`` is (x0, y0, x1, y1) in
normalized wide-image coordinates, ``emb`` an SFace embedding or None (too small
or side-on to recognize). Each detection joins the nearest track (by box centre,
within ``match_dist`` box widths) or starts a new one; a track unseen for
``lost_s`` ends.

A track's name comes from its last ``votes`` recognitions: a name needs
``min_votes`` of them and more than any other name. A single bad frame can't
rename anyone, and the name stays while the face is too small to re-check (no
new votes), so someone who walks away keeps their name for as long as the track
follows them.

``AutoLinker`` adds face samples to a person their *voice* identified (alfie_asr
speaker ID), when exactly one face is in view, near the middle (idle_behavior
turns the head to whoever is talking), and the voice came from its direction
when one was heard. A person with no face yet needs two such utterances whose
faces agree; a person already known only gets samples from a face that
resembles the face they were taught (``plausible``; voice-linked samples don't
count when taught ones exist), so one wrong pairing can't start a mixed-up
gallery.
"""
import collections
import itertools
import math
from dataclasses import dataclass, field

import numpy as np

from alfie_face.face_store import consistent, normalize


def facing_from_landmarks(face, profile_ratio=0.35):
    """How squarely a YuNet face row points at the camera: 1.0 frontal, 0.0 side-on.

    The nose tip sits midway between the eyes when the face points at the
    camera and slides toward one eye as the head turns; ``profile_ratio`` is
    the nose offset (in eye-distances) that counts as fully side-on. Row layout:
    x, y, w, h, right eye xy, left eye xy, nose xy, mouth corners xy, score.
    """
    eye_dx = float(face[6]) - float(face[4])
    eye_dy = float(face[7]) - float(face[5])
    eye_dist = float(np.hypot(eye_dx, eye_dy))
    if eye_dist < 1e-6:
        return 0.0
    mid_x = (float(face[4]) + float(face[6])) / 2.0
    mid_y = (float(face[5]) + float(face[7])) / 2.0
    # Offset of the nose along the eye line (in-plane head tilt doesn't count).
    off = ((float(face[8]) - mid_x) * eye_dx + (float(face[9]) - mid_y) * eye_dy) / eye_dist
    return float(np.clip(1.0 - abs(off / eye_dist) / profile_ratio, 0.0, 1.0))


def face_bearing(cx, hfov_deg=104.0):
    """Head-relative bearing (rad, CCW+) of a face centred at normalized x
    ``cx`` across the whole eye (the agent's attention.face_bearing)."""
    return math.atan(2.0 * (0.5 - cx) * math.tan(math.radians(hfov_deg) / 2.0))


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def circular_mean(angles):
    return math.atan2(sum(math.sin(a) for a in angles), sum(math.cos(a) for a in angles))


@dataclass
class Det:
    box: tuple
    score: float
    emb: object = None
    facing: float = None   # facing_from_landmarks; None = not measured


@dataclass
class Track:
    id: int
    box: tuple
    score: float
    first_seen: float
    last_seen: float
    embs: list = field(default_factory=list)          # [(t, emb)]
    votes: collections.deque = field(
        default_factory=lambda: collections.deque(maxlen=5))   # [(name, score)]
    name: str = ""
    match_score: float = 0.0
    last_emb_t: float = -1e9
    facing: float = 0.0     # smoothed facing (see facing_from_landmarks)

    @property
    def center(self):
        return ((self.box[0] + self.box[2]) / 2.0, (self.box[1] + self.box[3]) / 2.0)

    @property
    def width(self):
        return self.box[2] - self.box[0]

    def recent_embs(self, now, window):
        return [e for t, e in self.embs if now - t <= window]


class Tracker:
    def __init__(self, store, *, lost_s=1.0, match_dist=0.8, emb_window_s=10.0,
                 emb_keep=12, votes=5, min_votes=2, facing_alpha=0.5, visible_s=0.5):
        self.store = store
        self.visible_s = visible_s   # 'in view' = seen this recently
        # Landmarks on a 20 px face are noisy: facing is an EMA per track.
        self.facing_alpha = facing_alpha
        self.lost_s = lost_s
        self.match_dist = match_dist
        self.emb_window_s = emb_window_s
        self.emb_keep = emb_keep
        self.n_votes = votes
        self.min_votes = min_votes
        self.tracks = []
        self._ids = itertools.count(1)

    def update(self, dets, now):
        """Associate ``dets`` with tracks; returns the tracks seen in this frame.

        Also returns, as a second value, ``[(track, old_name)]`` for each track
        whose name changed.
        """
        self.tracks = [t for t in self.tracks if now - t.last_seen <= self.lost_s]
        pairs = []
        for di, d in enumerate(dets):
            dc = ((d.box[0] + d.box[2]) / 2.0, (d.box[1] + d.box[3]) / 2.0)
            for ti, t in enumerate(self.tracks):
                dist = float(np.hypot(dc[0] - t.center[0], dc[1] - t.center[1]))
                limit = self.match_dist * max(t.width, d.box[2] - d.box[0], 0.03)
                if dist <= limit:
                    pairs.append((dist, di, ti))
        pairs.sort()
        used_d, used_t, seen, renamed = set(), set(), [], []
        assigned = {}
        for _, di, ti in pairs:
            if di in used_d or ti in used_t:
                continue
            used_d.add(di)
            used_t.add(ti)
            assigned[di] = self.tracks[ti]
        for di, d in enumerate(dets):
            t = assigned.get(di)
            if t is None:
                t = Track(next(self._ids), d.box, d.score, now, now,
                          votes=collections.deque(maxlen=self.n_votes),
                          facing=d.facing or 0.0)
                self.tracks.append(t)
            elif d.facing is not None:
                a = self.facing_alpha
                t.facing = a * d.facing + (1.0 - a) * t.facing
            t.box, t.score, t.last_seen = d.box, d.score, now
            if d.emb is not None:
                old = t.name
                self._recognize(t, normalize(d.emb), now)
                if t.name != old:
                    renamed.append((t, old))
            seen.append(t)
        return seen, renamed

    def _recognize(self, t, emb, now):
        t.embs.append((now, emb))
        t.embs = [(ts, e) for ts, e in t.embs if now - ts <= self.emb_window_s]
        t.embs = t.embs[-self.emb_keep:]
        t.last_emb_t = now
        name, score = self.store.identify(emb)
        t.votes.append((name, score))
        self._decide(t, score)

    def _decide(self, t, last_score):
        counts = collections.Counter(n for n, _ in t.votes if n)
        ranked = counts.most_common(2)
        if ranked and ranked[0][1] >= self.min_votes and (
                len(ranked) == 1 or ranked[0][1] > ranked[1][1]):
            t.name = ranked[0][0]
            t.match_score = float(np.mean([s for n, s in t.votes if n == t.name]))
        elif t.name and counts.get(t.name, 0) < self.min_votes:
            t.name = ""   # the votes have drifted away from it
            t.match_score = last_score
        elif not t.name:
            t.match_score = last_score

    def set_name(self, t, name):
        """An enrollment or link just taught this track's face: name it now."""
        t.name = name
        t.votes.clear()
        for _ in range(self.min_votes):
            t.votes.append((name, 1.0))
        t.match_score = 1.0

    def visible(self, now, within=None):
        within = self.visible_s if within is None else within
        return [t for t in self.tracks if now - t.last_seen <= within]

    def enroll_candidate(self, now, min_embs=3, track_id=-1):
        """The face to learn: track ``track_id`` if it is given (>= 0), else
        the most central visible track; either needs ``min_embs`` samples."""
        ready = [t for t in self.visible(now)
                 if len(t.recent_embs(now, self.emb_window_s)) >= min_embs
                 and (track_id < 0 or t.id == track_id)]
        if not ready:
            return None
        return min(ready, key=lambda t: abs(t.center[0] - 0.5) + 0.5 * abs(t.center[1] - 0.5)
                   - 0.5 * t.width)


class AutoLinker:
    def __init__(self, store, tracker, *, center=0.2, min_embs=2, cooldown_s=60.0,
                 pending_s=600.0, bootstrap_sim=0.5, plausible=0.3,
                 hfov_deg=104.0, match_deg=20.0):
        self.store = store
        self.hfov_deg = hfov_deg
        self.match = math.radians(match_deg)
        self.tracker = tracker
        self.center = center
        self.min_embs = min_embs
        self.cooldown_s = cooldown_s
        self.pending_s = pending_s
        self.bootstrap_sim = bootstrap_sim
        self.plausible = plausible
        self._last = {}      # speaker -> time of the last link
        self._pending = {}   # speaker -> (time, embs) awaiting a second sighting

    def on_speaker(self, speaker, now, bearing=None):
        """A voice was recognized as ``speaker``; returns a log line or None.

        ``bearing`` is where the voice came from (rad, head-relative, CCW+;
        None if no direction was heard): a face more than ``match_deg`` away
        from it is not the speaker's.
        """
        if not speaker or now - self._last.get(speaker, -1e9) < self.cooldown_s:
            return None
        vis = self.tracker.visible(now)
        if len(vis) != 1:
            return None
        t = vis[0]
        if abs(t.center[0] - 0.5) > self.center:
            return None
        embs = consistent(t.recent_embs(now, self.tracker.emb_window_s))
        if len(embs) < self.min_embs:
            return None
        if bearing is not None:
            off = abs(_wrap(face_bearing(t.center[0], self.hfov_deg) - bearing))
            if off > self.match:
                return (f"auto-link: {speaker}'s voice came from {math.degrees(off):.0f} deg "
                        "away from the face in view; not linked")
        if t.name and t.name != speaker:
            return f"auto-link: {speaker}'s voice but {t.name}'s face; not linked"
        if self.store.has(speaker):
            # Even a face already named after the speaker must resemble the
            # face they were taught (resemblance), not only earlier voice links.
            best = self.store.resemblance(speaker, embs)
            if best < self.plausible:
                return (f"auto-link: face doesn't resemble {speaker} "
                        f"({best:.2f}); not linked")
            n = self.store.add(speaker, embs, src="auto")
            self._last[speaker] = now
            self.tracker.set_name(t, speaker)
            return f"auto-link: +{n} sample(s) for {speaker}" if n else None
        prev = self._pending.get(speaker)
        mean = normalize(np.mean(embs, axis=0))
        if prev and now - prev[0] <= self.pending_s:
            sim = float(normalize(np.mean(prev[1], axis=0)) @ mean)
            if sim >= self.bootstrap_sim:
                n = self.store.add(speaker, prev[1] + embs, src="auto")
                del self._pending[speaker]
                self._last[speaker] = now
                self.tracker.set_name(t, speaker)
                return f"auto-link: learned {speaker}'s face from their voice ({n} samples)"
        self._pending[speaker] = (now, embs)
        self._last[speaker] = now - self.cooldown_s + 5.0   # next utterance can confirm
        return f"auto-link: {speaker}'s face noted; confirming on the next utterance"
