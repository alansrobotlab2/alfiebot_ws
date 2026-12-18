"""
handpath — how an arm travels from one pose to another: with its wrist on a
straight line, instead of each joint easing on its own. No ROS here.

Joint by joint, a hanging arm raised to the head unfolds its forearm through
horizontal while the shoulder is half way up, so the hand sweeps 0.2-0.4 m
out in front before it comes back in. On a wrist line the hand rises along
the body: the elbow goes back first, then swings forward under the shoulder.
That is about twice the joint travel, and a move is timed by its joint travel
(trajectory.build), so it takes about twice as long at the same top speed.

``strength`` blends between the two: 0 is joint by joint, 1 puts the wrist on
the line, 0.5 halves the swing for about half the extra time.

Only shoulder pitch and elbow are solved: they move the wrist in the arm's
own plane, which the shoulder yaw swings as a whole. Yaw, the wrist joints
and the gripper go evenly along the move.

A move is straightened only if it swings: if, joint by joint, the wrist goes
more than ``SWING_ALLOWED`` farther out from the shoulder than where it starts
or ends. From hanging that is every clip that raises a hand to the chest or
higher (0.05-0.28 m); a point or a handshake has to reach out anyway and is
left as it is, and so is every clip from the folded posture (0.02 m at most),
where a line to a pose at the head would pass through the head.
"""
import numpy as np

from alfie_gestures import model as M

SAMPLES = 81           # points along a move
SWING_ALLOWED = 0.04   # m: a joint-by-joint path that swings out no more is kept
SHOULDER_PITCH, ELBOW = 1, 2


def _wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


class ArmPlane:
    """Shoulder pitch + elbow of one arm as a two-link chain in the arm's own
    plane (u: forward of the shoulder yaw axis at yaw 0, z: up), measured
    from the URDF through ``robot.fk`` rather than typed in.

    Raises ValueError when the URDF's arm isn't that chain (the planner then
    moves joint by joint)."""

    def __init__(self, robot, arm):
        self.arm = arm
        side = M.SIDES[arm]
        self._links = [f'{side}_shoulder_link', f'{side}_arm_upper_link',
                       f'{side}_arm_lower_link', f'{side}_wrist_link']
        lo, hi = robot.limits[arm]
        self.lo = np.array([lo[SHOULDER_PITCH], lo[ELBOW]])
        self.hi = np.array([hi[SHOULDER_PITCH], hi[ELBOW]])
        O, S, E, W = self._points(robot, np.zeros(6))
        self.S = S - O                           # shoulder pitch axis
        e0, w0 = E - S, W - E
        self.L1, self.a1 = float(np.hypot(*e0)), float(np.arctan2(e0[1], e0[0]))
        self.L2, self.a2 = float(np.hypot(*w0)), float(np.arctan2(w0[1], w0[0]))
        if min(self.L1, self.L2) < 0.02:
            raise ValueError(f'{arm}: no upper arm or forearm in the URDF')
        # Which way each joint turns its link in the plane
        d = 0.3
        q = np.zeros(6)
        q[SHOULDER_PITCH] = d
        _, S1, E1, _ = self._points(robot, q)
        self.s1 = float(np.sign(_wrap(np.arctan2(*(E1 - S1)[::-1]) - self.a1)))
        q = np.zeros(6)
        q[ELBOW] = d
        _, _, E2, W2 = self._points(robot, q)
        self.s2 = float(np.sign(_wrap(np.arctan2(*(W2 - E2)[::-1]) - self.a2)))
        # The elbow's own side: the wrist reaches a point with the elbow bent
        # one way or the other, and only one is in the elbow's range, except
        # within a millimetre of full reach, where the joint goes a little
        # past straight (the hanging posture is there). Found at a right angle.
        self.side = None
        mid = self.wrist(np.zeros(1), np.zeros(1))
        for sign in (1.0, -1.0):
            _, e, ok = self._branch(mid, sign)
            if ok[0] and abs(e[0]) < 1e-6:
                self.side = sign
        if self.side is None:
            raise ValueError(f'{arm}: the elbow at 0 is not on either side of straight')
        # The model against the URDF over the joints' range
        rng = np.random.default_rng(0)
        for sp, e in rng.uniform(self.lo, self.hi, (8, 2)):
            q = np.zeros(6)
            q[SHOULDER_PITCH], q[ELBOW] = sp, e
            true = self._points(robot, q)[3] - O
            if np.abs(self.wrist(np.array([sp]), np.array([e]))[0] - true).max() > 1e-3:
                raise ValueError(f'{arm}: shoulder pitch and elbow are not a planar '
                                 'two-link chain in the URDF')

    def _points(self, robot, q):
        """(u, z) of the yaw origin, shoulder pitch axis, elbow and wrist at
        joints ``q`` with yaw 0 (the root frame's x is forward, z up)."""
        q = np.array(q, float)
        q[0] = 0.0
        T = robot.fk({self.arm: q[None], 'back': np.zeros((1, 1))}, links=self._links)
        return [T[ln][0, [0, 2], 3] for ln in self._links]

    def wrist(self, sp, e):
        """(n, 2) wrist centre (u, z) for shoulder pitch and elbow angles (n,)."""
        a = self.a1 + self.s1 * np.asarray(sp, float)
        b = self.a2 + self.s1 * np.asarray(sp, float) + self.s2 * np.asarray(e, float)
        return np.stack([self.S[0] + self.L1 * np.cos(a) + self.L2 * np.cos(b),
                         self.S[1] + self.L1 * np.sin(a) + self.L2 * np.sin(b)], axis=1)

    def _branch(self, uz, sign):
        """Shoulder pitch, elbow (clamped to their limits) and whether the
        elbow is in its range, for the wrist at ``uz`` with the elbow bent
        to ``sign``'s side. Out of reach: the arm straight (or folded) at it."""
        v = np.asarray(uz, float) - self.S
        L1, L2 = self.L1, self.L2
        d = np.clip(np.hypot(v[:, 0], v[:, 1]), abs(L1 - L2) + 1e-9, L1 + L2)
        g = np.arctan2(v[:, 1], v[:, 0])
        bend = np.arccos(np.clip((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d), -1.0, 1.0))
        a = g + sign * bend                                        # upper arm
        b = np.arctan2(d * np.sin(g) - L1 * np.sin(a), d * np.cos(g) - L1 * np.cos(a))
        sp = self.s1 * _wrap(a - self.a1)
        e = self.s2 * _wrap(b - a - (self.a2 - self.a1))
        ok = (e >= self.lo[1] - 1e-9) & (e <= self.hi[1] + 1e-9)
        return np.clip(sp, self.lo[0], self.hi[0]), np.clip(e, self.lo[1], self.hi[1]), ok

    def solve(self, uz):
        """Shoulder pitch and elbow, each (n,), putting the wrist at the plane
        points ``uz`` (n, 2), with the elbow on its own side wherever that
        reaches (so a line of points gives a path without jumps); where a
        point is out of reach, the nearest the joints do."""
        uz = np.asarray(uz, float)
        sp, e, ok = self._branch(uz, self.side)
        if ok.all():
            return sp, e
        sp2, e2, ok2 = self._branch(uz, -self.side)
        err = np.linalg.norm(self.wrist(sp, e) - uz, axis=1)
        err2 = np.linalg.norm(self.wrist(sp2, e2) - uz, axis=1)
        other = ~ok & (ok2 | (err2 < err - 1e-9))
        return np.where(other, sp2, sp), np.where(other, e2, e)


def plane_for(robot, arm):
    """The arm's ArmPlane, made once per robot; None if the URDF has no such arm."""
    cache = robot.__dict__.setdefault('_arm_planes', {})
    if arm not in cache:
        try:
            cache[arm] = ArmPlane(robot, arm)
        except (ValueError, KeyError):
            cache[arm] = None
    return cache[arm]


def arm_path(plane, q0, q1, strength=1.0, n=SAMPLES):
    """One arm's joints from ``q0`` to ``q1``: (n, 6) evenly along the move, and
    whether the wrist was put on a line (False: joint by joint, as asked with
    strength 0, or because that path doesn't swing out)."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    s = np.linspace(0.0, 1.0, n)[:, None]
    path = q0 + s * (q1 - q0)
    strength = float(min(1.0, max(0.0, strength)))
    if plane is None or strength <= 0.0:
        return path, False
    if swing(plane, path) <= SWING_ALLOWED:
        return path, False
    w = plane.wrist(path[[0, -1], SHOULDER_PITCH], path[[0, -1], ELBOW])
    sp, e = plane.solve(w[0] + s * (w[1] - w[0]))
    # The line must start and end where the arm does (a pose past a joint
    # limit doesn't). The joints there may differ: an elbow a little past
    # straight, as in the hanging posture, is the same wrist from the other
    # side, and the path's first step takes the arm through straight.
    ends = plane.wrist(sp[[0, -1]], e[[0, -1]]) - w
    if np.hypot(ends[:, 0], ends[:, 1]).max() > 0.002:
        return path, False
    path[:, SHOULDER_PITCH] += strength * (sp - path[:, SHOULDER_PITCH])
    path[:, ELBOW] += strength * (e - path[:, ELBOW])
    path[0], path[-1] = q0, q1
    return path, True


def travel(path):
    """(n,) how far the busiest joint has turned by each point of a path: a
    move is timed by this, so no joint passes its top speed anywhere on it."""
    step = np.abs(np.diff(path, axis=0)).max(axis=1) if len(path) > 1 else np.zeros(0)
    return np.concatenate([[0.0], np.cumsum(step)])


def along(path, cum, frac):
    """Joints (len(frac), k) at fractions ``frac`` (0..1) of the path's travel."""
    frac = np.clip(np.asarray(frac, float), 0.0, 1.0)
    total = cum[-1]
    if total <= 0.0:
        return np.repeat(path[:1], len(frac), axis=0)
    xp = cum + np.arange(len(cum)) * 1e-12      # strictly increasing for interp
    x = frac * xp[-1]
    return np.stack([np.interp(x, xp, path[:, j]) for j in range(path.shape[1])], axis=1)


def swing(plane, path):
    """How far (m) the wrist goes out from the shoulder's yaw axis beyond both
    ends of a path: 0 when it is never farther out than where it starts or
    ends."""
    u = plane.wrist(path[:, SHOULDER_PITCH], path[:, ELBOW])[:, 0]
    return float(u.max() - max(u[0], u[-1]))
