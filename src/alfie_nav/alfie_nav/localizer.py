"""
When to doubt where Alfie is, and when to believe it again (no ROS here).

The localizer node (localizer_node.py) uses this; its doc has the whole story.
"""
from collections import deque
import math

from alfie_nav.guard_node import on_map, pose_diff, relative

# Carried: the body turns or tilts while the wheels stand still. Torso gyro
# over a second, rms: 0.007 rad/s standing (2026-12-15), at most 0.026 in 16
# teleop recordings with the arms working and the wheels still (2026-11-10).
MOVED_GYRO = 0.1
QUIET_GYRO = 0.03
WINDOW_S = 1.0
WHEELS_STILL_S = 1.5        # longer than the window: a turn he made himself is out of it
WHEELS_MOVING = 0.01        # m/s or rad/s
SETTLE_S = 2.0              # quiet this long: set down

# A pose from the camera (alfie_room map_views.py) is right to about 1 m, 25 deg.
SAME_M, SAME_RAD = 1.2, 0.6      # the pose he has and the camera's are the same place
PUT_OK_M, PUT_OK_RAD = 1.0, 0.5  # RTAB-Map took the camera's pose (must be under SAME_*)
CONFIRM_M, CONFIRM_RAD = 1.5, 0.7    # an RTAB-Map match this near the camera's pose confirms it
MIN_VIEWS = 5
SURE_LEAD = 0.2             # enough to stop looking around
ENOUGH_LEAD = 0.1           # enough after looking all the way round


class MovedDetector:
    """Feed it the gyro and the wheels; ``update(t)`` says 'moved' once when
    someone starts moving him, and 'settled' once when he has been put down."""

    def __init__(self, moved=MOVED_GYRO, quiet=QUIET_GYRO, settle_s=SETTLE_S):
        self.moved, self.quiet, self.settle_s = moved, quiet, settle_s
        self.gyro = deque()             # (t, |w|^2)
        self.wheels_t = None            # when the wheels last turned
        self.moving = False
        self.quiet_since = None

    def imu(self, t, x, y, z):
        self.gyro.append((t, x * x + y * y + z * z))
        while self.gyro and t - self.gyro[0][0] > WINDOW_S:
            self.gyro.popleft()

    def wheels(self, t, vx, vy, wz):
        if self.wheels_t is None or math.hypot(vx, vy) > WHEELS_MOVING or abs(wz) > WHEELS_MOVING:
            self.wheels_t = t

    def rms(self):
        return math.sqrt(sum(w for _, w in self.gyro) / len(self.gyro)) if self.gyro else 0.0

    def update(self, t):
        # No wheels reported, or too little gyro (a dropped USB link): no opinion.
        if self.wheels_t is None or len(self.gyro) < 10 or t - self.gyro[-1][0] > 0.5:
            self.quiet_since = None
            return None
        rms = self.rms()
        if not self.moving:
            if rms > self.moved and t - self.wheels_t > WHEELS_STILL_S:
                self.moving, self.quiet_since = True, None
                return 'moved'
            return None
        if rms > self.quiet:
            self.quiet_since = None
        elif self.quiet_since is None:
            self.quiet_since = t
        elif t - self.quiet_since >= self.settle_s:
            self.moving = False
            return 'settled'
        return None


def same_place(a, b, m=SAME_M, rad=SAME_RAD):
    dist, turn = pose_diff(a, b)
    return dist < m and turn < rad


def correction(map_pose, odom_pose):
    """The map -> odom correction that puts a robot at ``odom_pose`` at
    ``map_pose``. It stays right while he turns on the spot or drives."""
    x, y, a = relative(odom_pose, (0.0, 0.0, 0.0))      # the odom origin seen from him
    return on_map(map_pose, (x, y, a))


def believe(fix, views, last):
    """Is the camera's answer (map_views ``locate``) good enough? ``last``:
    there are no more views to come."""
    if not fix or views < MIN_VIEWS:
        return False
    return fix['lead'] >= (ENOUGH_LEAD if last else SURE_LEAD)


def sweep_stops(step_deg=45.0, max_yaw=3.1):
    """Servo yaws all the way round, as far as the neck goes: out to one side,
    through the middle, out to the other, back to straight ahead."""
    n = int(round(180.0 / step_deg))
    side = [min(max_yaw, math.radians(step_deg * i)) for i in range(1, n + 1)]
    return [0.0] + [-y for y in side] + side + [0.0]
