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


# --- where the head looks -------------------------------------------------------------

from alfie_nav.nav_head_node import gaze_bearing, gaze_pitch   # noqa: E402

DRIVE, TURN = 0.45, 3.0


def test_standing_or_turning_he_looks_along_the_path_as_far_as_the_neck_goes():
    assert gaze_bearing(1.2, None, 0.0, DRIVE, TURN) == 1.2
    assert gaze_bearing(-2.5, None, 0.0, DRIVE, TURN) == -2.5
    assert gaze_bearing(None, None, 0.0, DRIVE, TURN) == 0.0        # no plan yet


def test_driving_he_looks_where_the_base_moves_and_only_a_little_into_the_bend():
    assert gaze_bearing(0.2, 0.0, 0.0, DRIVE, TURN) == 0.2
    assert gaze_bearing(1.2, 0.0, 0.0, DRIVE, TURN) == DRIVE        # the strip ahead stays in view
    assert gaze_bearing(-1.2, 0.0, 0.0, DRIVE, TURN) == -DRIVE
    assert gaze_bearing(None, 0.0, 0.3, DRIVE, TURN) == 0.0


def test_backing_up_he_looks_behind():
    # Nav2's backup recovery: travel = pi. The neck stops short of pi, on the
    # side the head is already on, or the nearer one.
    assert abs(gaze_bearing(None, math.pi, 0.0, DRIVE, TURN)) == TURN
    assert gaze_bearing(None, math.pi, 2.0, DRIVE, TURN) == TURN
    assert gaze_bearing(None, math.pi, -2.0, DRIVE, TURN) == -TURN
    assert gaze_bearing(-2.8, math.pi, 0.0, DRIVE, TURN) == -2.8    # the path leads back-right


def test_a_target_right_behind_does_not_swing_the_head_round():
    # The path bearing crosses +-pi while he turns: stay on the side he is on.
    assert gaze_bearing(3.1, None, 0.0, DRIVE, TURN) == TURN
    assert gaze_bearing(-3.1, None, TURN, DRIVE, TURN) == TURN
    assert gaze_bearing(-3.1, None, -TURN, DRIVE, TURN) == -TURN
    assert gaze_bearing(-2.0, None, TURN, DRIVE, TURN) == -2.0      # clearly the other side: go


def test_level_until_he_drives_then_down_with_a_glance_up():
    assert gaze_pitch(None, 0.4, 4.0, 0.8) == 0.0           # standing or turning in place
    assert gaze_pitch(0.0, 0.4, 4.0, 0.8) == 0.4            # setting off: the floor first
    assert gaze_pitch(3.0, 0.4, 4.0, 0.8) == 0.4
    assert gaze_pitch(3.5, 0.4, 4.0, 0.8) == 0.0            # glance
    assert gaze_pitch(4.1, 0.4, 4.0, 0.8) == 0.4
    assert gaze_pitch(7.5, 0.4, 4.0, 0.8) == 0.0
    assert gaze_pitch(3.5, 0.4, 4.0, 0.0) == 0.4            # glances off


def test_a_pause_to_turn_keeps_the_head_down():
    # Before he has driven this goal: level, looking far along the path.
    assert gaze_pitch(None, 0.4, 4.0, 0.8, None, 8.0) == 0.0
    # Stopped 2 s ago to turn onto the path: still down, so the guard has its
    # down frames the moment he drives on.
    assert gaze_pitch(None, 0.4, 4.0, 0.8, 2.0, 8.0) == 0.4
    # Standing a while (blocked, recovering): level again.
    assert gaze_pitch(None, 0.4, 4.0, 0.8, 9.0, 8.0) == 0.0


def test_nav_head_and_the_guard_agree_when_he_translates():
    """The guard checks the way for any ask from lookahead.TRANSLATING on;
    nav_head must look along the travel from the same speed."""
    from alfie_nav import lookahead as la
    from alfie_nav import nav_head_node as nh
    assert nh.MOVING == la.TRANSLATING
    assert la.scale_twist(la.TRANSLATING, 0.0, 0.0, 0.0) == (0.0, 0.0, 0.0)   # checked
