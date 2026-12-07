"""
What Alfie says during a stereo calibration (no ROS here).

``calib_core.Coverage`` knows what is still missing. ``Guide`` puts that into
words the person holding the board can act on without a screen:

  - each request says where the next view goes from where the board is now,
    in board widths ("about 2 board widths up and to my left");
  - a view that was accepted but did not count towards the request is told why
    ("that was 10 degrees, I need 20 or more");
  - when no view is being accepted, the reason is spoken instead of the
    request repeated: the board is leaving the view, tilted too far, moving,
    or a view he already has, and what to change.

Directions are Alfie's: "my left" is the left of his view.
"""
import collections

import numpy as np

from alfie_depth import calib_core as cc

ROWS = ('at the very top', 'a bit above centre', 'a bit below centre', 'at the very bottom')
COLS = ('far to my left', 'a bit to my left', '', 'a bit to my right', 'far to my right')
FACE = {'left': 'Turn the board to face my left arm',
        'right': 'Turn the board to face my right arm',
        'up': 'Tip the board back to face the ceiling',
        'down': 'Tip the board forward to face the floor'}
FACING = {'left': 'my left arm', 'right': 'my right arm',
          'up': 'the ceiling', 'down': 'the floor'}
DONE = {'cell': 'Every part of my view is covered.', 'tilt': 'Tilts done.',
        'near': 'Close-ups done.', 'far': 'Far views done.'}
ASK_TILT_DEG = 30               # asked for; Coverage.TILT_DEG is what counts
STEEP_DEG = 45.0                # beyond this the corner finder starts to fail
TOO_FAR_M = 1.0
FRESH_S = 2.5                   # how long the last sighting says where the board is
RECENT = 6                      # frames that decide why nothing is accepted


def cm(metres):
    """A spoken distance to move: rounded up to 5 cm, with a little to spare.

    Coverage guesses the lens (there is no calibration yet) and measures to the
    board's first corner, so its distances read up to 20% long on the real
    eyes. A change in distance is still right to within that; an absolute
    figure next to the limit would not be ("that was 35, I need under 35").
    """
    return f'{int(np.ceil((metres + 0.03) * 20)) * 5} centimetres'


def plural(n, word):
    return f'{n} {word}' if n == 1 else f'{n} {word}s'


def board_px(pts):
    """Width of the whole printed pattern in pixels (the detected corners span
    COLS - 1 of its SQUARES_X squares)."""
    grid = pts.reshape(cc.ROWS, cc.COLS, 2)
    inner = np.linalg.norm(grid[:, -1] - grid[:, 0], axis=1).mean()
    return float(inner) * cc.SQUARES_X / (cc.COLS - 1)


def lean(normal, side):
    """Degrees the board faces towards ``side`` (negative: the other way)."""
    v = {'right': normal[0], 'left': -normal[0], 'down': normal[1], 'up': -normal[1]}[side]
    return float(np.degrees(np.arcsin(np.clip(v, -1, 1))))


class Guide:
    def __init__(self, cov):
        self.cov = cov
        self.goal = cov.goal()
        self._left = cov.remaining(self.goal) if self.goal else 0
        self.last = None            # (time, left pts, right pts) of the last sighting
        self.recent = collections.deque(maxlen=RECENT)   # (reason, info) per frame
        self.owed = False           # a request was cut to its number; say it next
        self.hinted = False         # the last prompt was a reason, not the request
        self.streak = (None, 0)     # reason of the last prompts and how many in a row

    # ---- what the node reports -------------------------------------------

    def seen(self, left, right, now):
        """The board was found in both eyes."""
        self.last = (now, left, right)

    def note(self, reason, **info):
        """A frame was not accepted: 'lost' (missing=[eyes]), 'moving'
        (ratio=moved/limit) or 'similar'."""
        self.recent.append((reason, info))

    def reset(self, cov):
        """Coverage was rebuilt (undo)."""
        self.cov, self.goal = cov, cov.goal()
        self._left = cov.remaining(self.goal) if self.goal else 0
        self.recent.clear()

    # ---- the request ------------------------------------------------------

    def where(self, x, y):
        return ROWS[y] + (f', {COLS[x]}' if COLS[x] else '')

    def move(self, left, right, x, y):
        """How to get the board onto cell (x, y) from where it is, or None if
        it is there. The target keeps the whole pattern inside both eyes."""
        w, h = self.cov.size
        x0, y0, x1, y1 = self.cov.cell_of(x, y)
        board = board_px(left)
        half = np.ptp(left, axis=0) / 2 + 1.5 * board / cc.SQUARES_X
        # the right eye sees the board further left by the disparity
        lo = half[0] + max(0.0, float(left[:, 0].mean() - right[:, 0].mean()))
        target = np.array([np.clip((x0 + x1) / 2, lo, max(lo, w - half[0])),
                           np.clip((y0 + y1) / 2, half[1], max(half[1], h - half[1]))])
        d = target - left.mean(axis=0)
        parts = []
        if abs(d[1]) > 0.3 * (y1 - y0):
            parts.append('up' if d[1] < 0 else 'down')
        if abs(d[0]) > 0.3 * (x1 - x0):
            parts.append('to my left' if d[0] < 0 else 'to my right')
        if not parts:
            return None
        n = float(np.linalg.norm(d)) / board
        amount = ('half a board width' if n < 0.75 else 'one board width' if n < 1.5
                  else f'{int(round(n))} board widths')
        return f"Move it about {amount} {' and '.join(parts)}."

    def weakest(self):
        """The cell with the fewest corners so far."""
        cells = self.cov.cells.min(axis=0)
        y, x = np.unravel_index(int(cells.argmin()), cells.shape)
        return int(x), int(y)

    def request(self, board=None):
        """What is wanted next. ``board`` = (left, right) points of the board
        as it is held now, for directions from there."""
        if self.goal is None:
            return 'Done.'
        kind, key = self.goal
        left = self.cov.remaining(self.goal)
        if kind == 'cell':
            text = f'Board {self.where(*key)}.'
            step = self.move(*board, *key) if board else None
            return f'{text} {step}' if step else text
        count = ('One more, in a new place.' if left == 1
                 else f'{left} views like that, each in a different place.')
        if kind == 'tilt':
            return f'{FACE[key]}, about {ASK_TILT_DEG} degrees. {count}'
        if kind == 'near':
            return f'Close up: about 25 centimetres from my eyes. {count}'
        if kind == 'far':
            return f'Farther back: 60 centimetres or more. {count}'
        return (f'{plural(left, "more view")}, anything new. '
                f'I have the least {self.where(*self.weakest())}.')

    def short(self, left, right):
        """What this board lacks for the current tilt or distance request, or
        None if it would count."""
        kind, key = self.goal
        _, dist, normal = self.cov.pose(left)
        if kind == 'tilt':
            deg = lean(normal, key)
            if deg < -5:
                return f'That faces the other way. I need it facing {FACING[key]}.'
            if deg < self.cov.TILT_DEG:
                return (f'That was about {max(0, int(deg // 5) * 5)} degrees. '
                        f'I need 20 or more, facing {FACING[key]}.')
        elif kind == 'near' and dist >= self.cov.NEAR_M:
            return f'Not close enough. Come about {cm(dist - self.cov.NEAR_M)} closer.'
        elif kind == 'far' and dist <= self.cov.FAR_M:
            return f'Not far enough. Go back about {cm(self.cov.FAR_M - dist)}.'
        return None

    # ---- after a view ------------------------------------------------------

    def accepted(self, left, right, brief=False):
        """Call after Coverage.add: the count, how the view did against the
        request, and what is next. ``brief`` (he is still talking) gives the
        count alone; the rest comes with the next prompt."""
        n = len(self.cov.views)
        was, before = self.goal, self._left
        self.goal = self.cov.goal()
        self._left = self.cov.remaining(self.goal) if self.goal else 0
        self.recent.clear()
        self.hinted, self.streak = False, (None, 0)
        if self.goal is None:
            return None
        if brief:
            self.owed = True
            return f'{n}.'
        self.owed = False
        board = (left, right)
        if was is None or was != self.goal:
            done = DONE.get(was[0], '') if was and was[0] != self.goal[0] else ''
            return ' '.join(filter(None, (f'{n}.', done, self.request(board))))
        kind, key = self.goal
        if kind == 'any':
            return f'{n}. {self.request()}'
        if kind == 'cell':
            step = self.move(left, right, *key) or 'Stay there and tilt it a little.'
            lead = 'Nearly on the spot.' if self._left < before else 'That missed the spot.'
            return f'{n}. {lead} {step}'
        if self._left < before:
            what = {'tilt': f'facing {FACING.get(key)}', 'near': 'close up',
                    'far': 'far back'}[kind]
            return f'{n}. Good. {self._left} more {what}, somewhere else in my view.'
        return f'{n}. {self.short(left, right) or self.request()}'

    # ---- when nothing is accepted -----------------------------------------

    def prompt(self, now):
        """Something to say after a silence with no accepted view: why not,
        taking turns with the request from where the board is now. None if
        there is nothing to say yet (no frames)."""
        board = self.last[1:] if self.last and now - self.last[0] < FRESH_S else None
        if self.owed:
            self.owed = False
            return self.request(board)
        reasons = [r for r, _ in reversed(self.recent)]     # a tie goes to the latest
        reason = max(dict.fromkeys(reasons), key=reasons.count) if reasons else None
        if reason is None and self.last is None:
            return None
        if reason is None or (self.hinted and reason == self.streak[0]):
            self.hinted = False     # the same trouble again: the request in between
            return self.request(board)
        info = next(i for r, i in reversed(self.recent) if r == reason)
        self.hinted = True
        count = self.streak[1] + 1 if self.streak[0] == reason else 1
        self.streak = (reason, count)
        return getattr(self, f'_{reason}')(info, board, count)

    def _lost(self, info, board, count):
        missing = info.get('missing', ['left', 'right'])
        eye = 'I' if len(missing) == 2 else f'My {missing[0]} eye'
        if self.last is None:
            return 'Show me the board: facing me, about half a metre away.'
        _, left, right = self.last
        w, h = self.cov.size
        for pts in ([left] if missing == ['left'] else [right] if missing == ['right']
                    else [left, right]):
            edge = 1.5 * board_px(pts) / cc.SQUARES_X
            lo, hi = pts.min(axis=0), pts.max(axis=0)
            side = ('on my left' if lo[0] < edge else 'on my right' if hi[0] > w - edge
                    else 'at the top' if lo[1] < edge else 'at the bottom' if hi[1] > h - edge
                    else None)
            if side:
                return (f'The board is leaving my view {side}. Bring it back a little: '
                        'I need the whole pattern and its white edge.')
        _, dist, normal = self.cov.pose(left)
        if max(abs(lean(normal, 'right')), abs(lean(normal, 'down'))) > STEEP_DEG:
            return 'That is tilted too far for me to make out the squares. Flatten it a little.'
        if dist > TOO_FAR_M:
            return 'The board is too far away. Come closer.'
        if count < 2:
            return f"{eye} can't see the whole board. Check for glare, or a hand over the squares."
        return f"{eye} still can't see it. Hold it flatter towards me, out of direct light."

    def _moving(self, info, board, count):
        if count >= 3:
            return ('It is still moving. Brace your elbows against your body, '
                    'or rest the board on something.')
        if info.get('ratio', 9.0) < 3.0:
            return 'Nearly. Hold it a little steadier.'
        return 'Hold the board still.'

    def _similar(self, info, board, count):
        lead = 'I already have that view.'
        if self.goal is None or board is None:
            return lead
        kind, key = self.goal
        if kind == 'cell':
            return f"{lead} {self.move(*board, *key) or 'Tilt it, or change the distance.'}"
        if kind == 'any':
            return f'{lead} Move it a board width, tilt it, or change the distance.'
        return f"{lead} {self.short(*board) or 'Keep it like that, but somewhere else in my view.'}"
