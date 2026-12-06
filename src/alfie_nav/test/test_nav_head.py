import math

from alfie_nav.nav_head_node import path_bearing


def test_straight_ahead():
    pts = [(x * 0.1, 0.0) for x in range(30)]
    assert abs(path_bearing(pts, 0.0, 0.0, 0.0, 1.0)) < 1e-9


def test_path_turning_left_looks_left():
    pts = [(0.1 * i, 0.0) for i in range(5)] + [(0.4, 0.1 * i) for i in range(1, 20)]
    b = path_bearing(pts, 0.0, 0.0, 0.0, 1.0)
    assert 0.5 < b < math.pi / 2


def test_robot_heading_is_subtracted():
    pts = [(1.0, 1.0)]
    assert abs(path_bearing(pts, 0.0, 0.0, math.pi / 4, 1.0)) < 1e-9


def test_points_behind_the_nearest_are_skipped():
    # Robot is at the path's 2 m mark facing +x; the start of the path is behind it.
    pts = [(0.1 * i, 0.0) for i in range(60)]
    assert abs(path_bearing(pts, 2.0, 0.0, 0.0, 1.0)) < 1e-9


def test_short_path_uses_last_point_and_empty_is_none():
    assert abs(path_bearing([(0.2, 0.2)], 0.0, 0.0, 0.0, 1.0) - math.pi / 4) < 1e-9
    assert path_bearing([], 0.0, 0.0, 0.0, 1.0) is None
