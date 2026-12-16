"""
Is a drive still getting anywhere? (no ROS here)

A drive is given up on when it stops getting closer, not after a fixed time: a
long way round takes minutes, and being stuck shows in one. Fed with what
Nav2's navigate_to_pose says is left of the way (``distance_remaining``, along
the path he is on).

Getting closer is a new shortest distance. A longer way round counts as a new
start, but only DETOURS times: a plan that flips between a short blocked way
and a long one would otherwise look like progress for ever.
"""
CLOSER_M = 0.25      # this much nearer is progress
STALL_S = 60.0       # none for this long: stuck. The controller takes 15 s to say so
                     # (nav2.yaml movement_time_allowance), and each of the three
                     # recoveries gets a try after that: about 53 s in all
NO_PATH_S = 150.0    # no path yet: Nav2 goes through its recoveries and fails by itself
SETTLE_S = 5.0       # until the first plan it may still be measuring the last one
DETOUR_M = 1.0       # this much further than the nearest he was: another way round
DETOURS = 3


class Progress:
    def __init__(self, now, stall_s=STALL_S):
        self.start = self.since = now
        self.stall_s = stall_s
        self.best = None
        self.detours = 0

    def update(self, remaining, now):
        """``remaining`` metres of path left; 0 is what Nav2 says without one."""
        if remaining <= 0.0:
            return
        if self.best is None or remaining <= self.best - CLOSER_M:
            self.best, self.since = remaining, now
        elif now - self.start < SETTLE_S:
            self.best = max(self.best, remaining)
        elif remaining > self.best + DETOUR_M and self.detours < DETOURS:
            self.best, self.since = remaining, now
            self.detours += 1

    def stuck(self, now):
        return now - self.since > (NO_PATH_S if self.best is None else self.stall_s)
