"""Look before you drive: lookahead.py, no ROS needed."""
import inspect
import math

import numpy as np

from alfie_nav import lookahead as la

NOW = 100.0


def _frame(age=0.1, yaw=0.0, steady=True, down=True, cells=()):
    return la.Frame(NOW - age, yaw, steady, down, np.array(cells, float).reshape(-1, 2))


def _looked(cells=(), yaw=0.0):
    """Frames of a head that looked down along ``yaw`` and is still there."""
    return [_frame(0.4, yaw, cells=cells), _frame(0.25, yaw, cells=cells),
            _frame(0.1, yaw, cells=cells)]


def _box(x0, x1, y0, y1, z0, z1, step=0.01):
    xs, ys, zs = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step),
                             np.arange(z0, z1, step))
    return np.stack([xs.ravel(), ys.ravel(), zs.ravel()], axis=1)


def test_camera_gaze_heading_and_pitch():
    yaw, pitch = la.camera_gaze((1.0, 0.0, 0.0))
    assert abs(yaw) < 1e-9 and abs(pitch) < 1e-9
    yaw, pitch = la.camera_gaze((0.0, math.cos(0.4), -math.sin(0.4)))   # left, 0.4 down
    assert abs(yaw - math.pi / 2) < 1e-9 and abs(pitch - 0.4) < 1e-9
    yaw, pitch = la.camera_gaze((0.1, 0.0, -0.995))                     # straight down
    assert yaw is None and pitch > 1.4


def test_obstacle_cells_sees_what_stands_on_the_floor_not_the_floor():
    rng = np.random.default_rng(2)
    floor = _box(0.3, 1.4, -0.5, 0.5, 0.0, 0.01)
    floor[:, 2] = rng.normal(0.0, 0.02, len(floor))         # stereo floor noise
    assert len(la.obstacle_cells(floor)) == 0
    box = _box(0.8, 0.9, -0.05, 0.05, 0.0, 0.3)             # a 30 cm box 0.8 m ahead
    cells = la.obstacle_cells(np.vstack([floor, box]))
    assert len(cells) and cells[:, 0].min() > 0.78 and cells[:, 0].max() < 0.92
    assert np.abs(cells[:, 1]).max() < 0.08


def test_obstacle_cells_ignores_strays_his_own_body_and_what_is_far_or_overhead():
    strays = np.array([[0.6, 0.0, 0.5], [0.9, 0.2, 0.3], [1.1, -0.3, 0.8]])
    assert len(la.obstacle_cells(strays)) == 0
    assert len(la.obstacle_cells(_box(0.05, 0.12, -0.05, 0.05, 0.3, 0.5))) == 0    # himself
    assert len(la.obstacle_cells(_box(2.0, 2.1, -0.05, 0.05, 0.3, 0.5))) == 0      # the costmaps' job
    assert len(la.obstacle_cells(_box(0.6, 0.7, -0.05, 0.05, 1.4, 1.6))) == 0      # a shelf overhead
    assert len(la.obstacle_cells(np.zeros((0, 3)))) == 0


def test_covers_is_the_camera_heading_within_the_gaze():
    assert la.covers(0.0, 0.0) and la.covers(0.3, -0.3)
    assert not la.covers(0.0, 0.8)                      # looking 46 deg off
    assert not la.covers(math.pi, 0.0)                  # backing up, eyes forward
    assert la.covers(math.pi, -math.pi + 0.1)           # across the wrap
    assert not la.covers(0.0, None)                     # looking at the ceiling


def test_clearance_is_measured_along_the_strip_the_base_sweeps():
    ahead = [(0.65, 0.0)]
    assert abs(la.clearance(ahead, (0.0, 0.0), 0.0) - 0.5) < 1e-9          # from the front edge
    assert la.clearance([(0.65, 0.30)], (0.0, 0.0), 0.0) == math.inf       # beside the strip
    assert la.clearance([(-0.65, 0.0)], (0.0, 0.0), 0.0) == math.inf       # behind
    assert abs(la.clearance([(-0.65, 0.0)], (0.0, 0.0), math.pi) - 0.5) < 1e-9   # ... backing up
    # the base has moved on in odom: 1 m along +y from (2, 3)
    assert abs(la.clearance([(2.0, 4.0)], (2.0, 3.0), math.pi / 2) - 0.85) < 1e-9
    assert la.clearance([(0.1, 0.0)], (0.0, 0.0), 0.0) == 0.0              # never negative
    assert la.clearance([], (0.0, 0.0), 0.0) == math.inf


def test_a_way_he_looked_down_along_and_found_empty_is_clear():
    assert la.check(_looked(), NOW, (0.0, 0.0), 0.0) == (math.inf, None)


def test_no_translation_without_fresh_depth():
    assert la.check([], NOW, (0.0, 0.0), 0.0) == (0.0, 'no depth')
    stale = [_frame(3.0), _frame(2.0), _frame(1.2)]
    assert la.check(stale, NOW, (0.0, 0.0), 0.0) == (0.0, 'no depth')


def test_no_translation_where_the_camera_is_not_pointed():
    # eyes forward: sideways and backward are refused, forward passes
    frames = _looked()
    assert la.check(frames, NOW, (0.0, 0.0), math.pi / 2) == (0.0, 'not looking')
    assert la.check(frames, NOW, (0.0, 0.0), math.pi) == (0.0, 'not looking')
    assert la.check(frames, NOW, (0.0, 0.0), 0.2)[1] is None
    # the head turned back for the backup recovery
    assert la.check(_looked(yaw=3.0), NOW, (0.0, 0.0), math.pi)[1] is None
    # looked that way a while ago but looks elsewhere now
    frames = [_frame(1.6, 0.0), _frame(1.4, 0.0), _frame(0.3, 1.5), _frame(0.1, 1.5)]
    assert la.check(frames, NOW, (0.0, 0.0), 0.0) == (0.0, 'not looking')


def test_frames_taken_while_the_camera_swings_do_not_count():
    frames = [_frame(0.4, steady=False), _frame(0.25, steady=False), _frame(0.1, steady=False)]
    assert la.check(frames, NOW, (0.0, 0.0), 0.0) == (0.0, 'not looking')


def test_he_must_have_looked_at_the_floor_ahead():
    level = [_frame(0.4, down=False), _frame(0.25, down=False), _frame(0.1, down=False)]
    assert la.check(level, NOW, (0.0, 0.0), 0.0) == (0.0, 'not looked down')
    one = level[:2] + [_frame(0.1)]
    assert la.check(one, NOW, (0.0, 0.0), 0.0) == (0.0, 'not looked down')
    # two down frames, then a level glance while driving: still good
    glance = [_frame(1.3), _frame(1.2), _frame(0.5, down=False), _frame(0.1, down=False)]
    assert la.check(glance, NOW, (0.0, 0.0), 0.0) == (math.inf, None)
    # ... but not for ever
    long_glance = [_frame(3.0), _frame(2.8), _frame(0.5, down=False), _frame(0.1, down=False)]
    assert la.check(long_glance, NOW, (0.0, 0.0), 0.0) == (0.0, 'not looked down')


def test_an_obstacle_in_the_way_gives_its_distance():
    free, why = la.check(_looked(cells=[(0.75, 0.05)]), NOW, (0.0, 0.0), 0.0)
    assert why is None and abs(free - 0.6) < 1e-9
    # seen a second ago in a frame that looked elsewhere: it is still there
    frames = [_frame(1.0, yaw=0.6, cells=[(0.5, 0.0)])] + _looked()
    assert abs(la.check(frames, NOW, (0.0, 0.0), 0.0)[0] - 0.35) < 1e-9
    # beside the way it does not matter
    assert la.check(_looked(cells=[(0.75, 0.4)]), NOW, (0.0, 0.0), 0.0) == (math.inf, None)


def test_a_lent_head_is_not_asked_where_it_looked():
    # follow-me keeps the eyes on the person; what is seen still stops him
    level_aside = [_frame(0.3, yaw=1.0, down=False), _frame(0.1, yaw=1.0, down=False)]
    assert la.check(level_aside, NOW, (0.0, 0.0), 0.0)[1] == 'not looking'
    assert la.check(level_aside, NOW, (0.0, 0.0), 0.0, need_gaze=False) == (math.inf, None)
    seen = [_frame(0.1, yaw=1.0, down=False, cells=[(0.4, 0.0)])]
    free, why = la.check(seen, NOW, (0.0, 0.0), 0.0, need_gaze=False)
    assert why is None and abs(free - 0.25) < 1e-9
    assert la.check([], NOW, (0.0, 0.0), 0.0, need_gaze=False) == (math.inf, None)


def test_speed_is_cut_close_to_an_obstacle_and_zero_at_it():
    assert la.allowed(0.25, math.inf) == 0.25
    assert la.allowed(0.25, 1.0) == 0.25
    assert abs(la.allowed(0.25, 0.25) - 0.15) < 1e-9        # slowing
    assert la.allowed(0.25, la.STOP_M) == 0.0
    assert la.allowed(0.25, 0.0) == 0.0                     # not looked: check() gave 0
    assert la.allowed(0.05, 0.2) == 0.05                    # already slow enough


def test_the_guard_never_logs_one_line_at_two_severities():
    # rclpy raises "Logger severity cannot be changed between calls" for a
    # call site that logs at a second severity; that took nav_helpers (guard,
    # nav_head, view_frame) down when a drop-off cleared (2026-12-12).
    from alfie_nav import guard_node, nav_head_node
    for module in (guard_node, nav_head_node):
        source = inspect.getsource(module)
        assert 'warn if' not in source and 'info if' not in source, module.__name__


def test_scale_twist_keeps_the_arc():
    # Clear way: unchanged.
    assert la.scale_twist(0.2, 0.0, 0.5, math.inf) == (0.2, 0.0, 0.5)
    # Held (free 0): the turn stops with the translation, no spin on the spot.
    assert la.scale_twist(0.2, 0.0, 0.5, 0.0) == (0.0, 0.0, 0.0)
    # Slowed to half: same curvature.
    vx, vy, wz = la.scale_twist(0.2, 0.0, 0.5, la.STOP_M + 0.1 * la.TIME_S)
    assert math.isclose(vx, 0.1) and vy == 0.0 and math.isclose(wz, 0.25)
    assert math.isclose(wz / vx, 0.5 / 0.2)
    # Turning in place is never cut.
    assert la.scale_twist(0.0, 0.0, 0.6, 0.0) == (0.0, 0.0, 0.6)
    assert la.scale_twist(0.005, 0.0, -0.6, 0.0) == (0.005, 0.0, -0.6)


def test_side_says_where_the_nearest_obstacle_is():
    chair = [(0.225, 0.075), (0.225, 0.125), (0.275, 0.175)]      # as seen 2026-12-21
    right = [(x, -y) for x, y in chair]
    here = (0.0, 0.0)
    assert la.side(_looked(cells=chair), NOW, here, 0.0, 0.07) == 'left'
    assert la.side(_looked(cells=right), NOW, here, 0.0, 0.07) == 'right'
    assert la.side(_looked(cells=chair + right), NOW, here, 0.0, 0.07) == ''
    # Something further on does not count, nor does what is beside the strip.
    assert la.side(_looked(cells=chair + [(0.9, -0.1)] * 9), NOW, here, 0.0, 0.07) == 'left'
    assert la.side(_looked(cells=[(0.3, 0.5)]), NOW, here, 0.0, 0.15) == ''
    assert la.side([], NOW, here, 0.0, 0.0) == ''
