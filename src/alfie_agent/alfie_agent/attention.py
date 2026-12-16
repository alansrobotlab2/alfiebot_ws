"""
attention — who in view said this, and were they talking to Alfie?

Two inputs, both head-relative (the mic ring and the cameras ride on the head):

  * faces from alfie_face (`faces`, ~4 Hz): each track's box in the wide image,
    its name ('' unknown) and `facing` (1.0 = looking straight at Alfie);
  * speaker bearings from idle_behavior (`speaker_bearing`, rad, CCW+), one per
    accepted DOA fix while someone talks.

For one utterance (`utterance(start, end)`, wall-clock seconds) it gathers the
faces and bearings seen while it was spoken and picks the speaker:

  * **doa**: the face whose bearing is within `match_deg` of the speech bearing
    and at least `margin_deg` nearer it than any other face;
  * **only**: no bearing was heard, and exactly one face was in view.

A bearing that matches no face means the talker is off camera: no speaker.

`engagement(utt, voice)` says whether the utterance was addressed to Alfie
without a wake word: the speaker faced Alfie through most of it, close enough
(`engage_min_width`), nobody else in view was facing Alfie too, and — in
`known` mode — face or voice names a person Alfie knows (and they agree). The
agent adds its own text checks (length, backchannels) on top.
"""
import collections
import math
from dataclasses import dataclass, field


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _circ_mean(angles):
    return math.atan2(sum(math.sin(a) for a in angles), sum(math.cos(a) for a in angles))


@dataclass
class FaceObs:
    track_id: int
    name: str
    cx: float        # box centre, normalized wide-image x
    width: float     # box width, normalized
    facing: float


@dataclass
class TrackSummary:
    track_id: int
    name: str = ''
    frames: int = 0          # face messages it appeared in
    present: float = 0.0     # fraction of the utterance's face messages
    facing: float = 0.0      # mean facing
    width: float = 0.0       # largest width
    bearing: float = 0.0     # mean bearing (rad, CCW+)
    _bearings: list = field(default_factory=list, repr=False)
    _facings: list = field(default_factory=list, repr=False)


@dataclass
class Utterance:
    tracks: list             # [TrackSummary], most present first
    bearing: float = None    # circular mean of speech bearings, or None
    speaker: TrackSummary = None
    how: str = ''            # 'doa', 'only', or '' (no speaker)
    body_bearing: float = None  # the same in the body frame, or None: the head
    #                             turns to whoever talks, so it has moved since
    off_camera: bool = False  # a bearing was heard but matched no face

    def face_to_learn(self):
        """``(track_id, why_not)`` for "remember my face" said in this utterance.

        The speaker's face track; -1 when it can't be told (alfie_face then
        takes the face nearest the middle); ``(None, reason)`` when the voice
        came from where no face is: the face in view is someone else's
        (2026-12-15: Lisa asked from off camera and Danny's face was taken).
        """
        if self.speaker is not None:
            return self.speaker.track_id, ''
        if self.off_camera and self.tracks:
            return None, ("your voice came from somewhere I can't see a face, so "
                          "the face in view is someone else's. Stand in front of "
                          "me, facing me, and ask again.")
        return -1, ''

    def describe(self):
        if self.speaker is None:
            return 'off camera' if self.off_camera else 'no speaker'
        who = self.speaker.name or f'unknown face #{self.speaker.track_id}'
        return (f'{who} by {self.how} (facing {self.speaker.facing:.2f}, '
                f'w {self.speaker.width:.3f}, present {self.speaker.present:.0%})')


class Attention:

    def __init__(self, *, hfov_deg=104.0, match_deg=20.0, margin_deg=10.0,
                 history_s=60.0, pad_s=0.3, engage_min_width=0.035,
                 facing_min=0.6, present_min=0.6):
        self.tan_half_h = math.tan(math.radians(hfov_deg) / 2.0)
        self.match = math.radians(match_deg)
        self.margin = math.radians(margin_deg)
        self.history_s = history_s
        self.pad_s = pad_s
        self.engage_min_width = engage_min_width
        self.facing_min = facing_min
        self.present_min = present_min
        self._faces = collections.deque()      # (t, [FaceObs])
        self._bearings = collections.deque()   # (t, rad)

    # --- inputs (wall-clock time) ---

    def add_faces(self, t, faces):
        self._faces.append((t, list(faces)))
        self._trim(self._faces, t)

    def add_bearing(self, t, rad, head=None):
        """``rad`` relative to the head; ``head`` its bearing then (rad, CCW+
        from straight ahead), when known."""
        body = None if head is None else _wrap(float(rad) + float(head))
        self._bearings.append((t, float(rad), body))
        self._trim(self._bearings, t)

    def _trim(self, dq, now):
        while dq and now - dq[0][0] > self.history_s:
            dq.popleft()

    def face_bearing(self, cx):
        """Head-relative bearing (rad, CCW+) of a wide-image x."""
        return math.atan(2.0 * (0.5 - cx) * self.tan_half_h)

    # --- one utterance ---

    def utterance(self, start, end):
        t0, t1 = start - self.pad_s, end + self.pad_s
        frames = [fs for t, fs in self._faces if t0 <= t <= t1]
        if not frames:
            # faces only publishes while someone is in view (plus one empty
            # message when the last leaves): the latest message before the
            # utterance still stands if no newer one says otherwise.
            before = [fs for t, fs in self._faces if t < t0]
            if before and before[-1] and t0 - self._faces[-1][0] < 1.0:
                frames = [before[-1]]
        heard = [(b, body) for t, b, body in self._bearings if t0 <= t <= t1]
        bearings = [b for b, _ in heard]
        in_body = [body for _, body in heard if body is not None]
        tracks = {}
        for fs in frames:
            for f in fs:
                s = tracks.setdefault(f.track_id, TrackSummary(f.track_id))
                s.frames += 1
                s.name = f.name or s.name     # a track named late keeps the name
                s.width = max(s.width, f.width)
                s._facings.append(f.facing)
                s._bearings.append(self.face_bearing(f.cx))
        for s in tracks.values():
            s.present = s.frames / len(frames)
            s.facing = sum(s._facings) / len(s._facings)
            s.bearing = _circ_mean(s._bearings)
        ranked = sorted(tracks.values(), key=lambda s: -s.present)
        utt = Utterance(ranked, _circ_mean(bearings) if bearings else None)
        utt.body_bearing = _circ_mean(in_body) if in_body else None
        if utt.bearing is not None:
            by_err = sorted(ranked, key=lambda s: abs(_wrap(s.bearing - utt.bearing)))
            if by_err:
                best = abs(_wrap(by_err[0].bearing - utt.bearing))
                second = (abs(_wrap(by_err[1].bearing - utt.bearing))
                          if len(by_err) > 1 else math.inf)
                if best <= self.match and second - best >= self.margin:
                    utt.speaker, utt.how = by_err[0], 'doa'
            utt.off_camera = utt.speaker is None and not any(
                abs(_wrap(s.bearing - utt.bearing)) <= self.match for s in ranked)
        elif len(ranked) == 1:
            utt.speaker, utt.how = ranked[0], 'only'
        return utt

    # --- addressed to Alfie? ---

    def engagement(self, utt, voice='', mode='known'):
        """(engaged, reason) for an utterance heard with no wake word.

        ``voice`` is the recognized voice ('' when unknown or too short to
        tell); ``mode`` is 'known' (face or voice must name someone Alfie
        knows) or 'any'.
        """
        s = utt.speaker
        if s is None:
            return False, utt.describe()
        if s.present < self.present_min:
            return False, f'speaker in view only {s.present:.0%} of it'
        if s.facing < self.facing_min:
            return False, f'speaker not facing me ({s.facing:.2f})'
        if s.width < self.engage_min_width:
            return False, f'speaker too far ({s.width:.3f})'
        others = [o for o in utt.tracks if o is not s
                  and o.facing >= self.facing_min and o.width >= self.engage_min_width]
        if others:
            return False, 'someone else is facing me too'
        if voice and s.name and voice != s.name:
            return False, f'voice is {voice}, face is {s.name}'
        if mode == 'known' and not (s.name or voice):
            return False, 'not someone I know'
        return True, utt.describe()
