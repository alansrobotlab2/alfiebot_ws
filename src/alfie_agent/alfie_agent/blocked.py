"""
What stands in front of Alfie, from alfie_nav's guard (no ROS here).

The guard says on ``nav/path_check`` why it holds a drive back: "obstacle
0.02 m ahead, on the left". Within STOP_M it lets him neither forward nor along
an arc, and Nav2's recoveries can't help when backing up is blocked as well: on
2026-12-21 he stood against a desk chair for 2.5 minutes, retrying in silence,
while whoever sat in it wondered why. So after BLOCKED_S he says what he needs.
"""
import math
import re

STOP_M = 0.10          # alfie_nav lookahead.STOP_M: from here on he can't move that way
CLOSE_M = 0.35         # from here on the guard slows him (0.25 m/s)
FRESH_S = 2.0          # the guard repeats itself once a second while he is held
BLOCKED_S = 10.0       # held this long: say so
# The guard is silent while Nav2 asks for no motion (a recovery's wait, a path
# it finds blocked itself: up to 16 s in the recorded drive). Longer: a new block.
GAP_S = 20.0
AGAIN_S = 60.0         # and not again before this

_OBSTACLE = re.compile(r'obstacle ([\d.]+) m (ahead|behind)(?:, on the (left|right))?')


def parse(text):
    """(free metres, 'ahead' | 'behind', 'left' | 'right' | ''), or None when
    the guard is not talking about an obstacle."""
    m = _OBSTACLE.match(text or '')
    return (float(m[1]), m[2], m[3] or '') if m else None


def request(side):
    """What he says."""
    where = f'on my {side}' if side else 'in front of me'
    return f"I'm too close to something {where}. Could you give me a little room?"


class Blocked:
    """Fed every path_check text; says when to speak, and how close it is."""

    def __init__(self):
        self.free, self.t = math.inf, -math.inf       # the latest obstacle ahead
        self.since, self.last = None, -math.inf       # held at one since / until
        self.said = -math.inf

    def update(self, text, now):
        """What to say now, or None."""
        got = parse(text)
        self.free, self.t = (got[0] if got and got[1] == 'ahead' else math.inf), now
        if got is None:
            if text == 'clear':
                self.since = None
            return None                # 'not looking' and such: still finding out
        free, where, side = got
        if where != 'ahead':
            return None                # backing up is only a try at getting out
        if free > STOP_M:
            self.since = None
            return None
        if self.since is None or now - self.last > GAP_S:
            self.since = now
        self.last = now
        if now - self.since < BLOCKED_S or now - self.said < AGAIN_S:
            return None
        self.said = now
        return request(side)

    def close(self, now):
        """Is something close ahead of him right now?"""
        return now - self.t <= FRESH_S and self.free <= CLOSE_M
