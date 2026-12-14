import math

from alfie_nav.view_frame_node import view_yaw


def _q(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


# Optical frame looking along base +x: rpy (-pi/2, 0, -pi/2) (z fwd, x right, y down).
LEVEL = (-math.pi / 2, 0.0, -math.pi / 2)


def test_level_camera_forward_is_zero_yaw():
    assert abs(view_yaw(_q(*LEVEL), 9.0)) < 1e-9


def test_head_turn_shows_up_as_yaw():
    for head in (-2.5, -0.8, 0.3, 1.5):
        r, p, y = LEVEL
        q = _q(r, p, y + head)
        assert abs(math.remainder(view_yaw(q, 0.0) - head, 2 * math.pi)) < 1e-9


def test_pitch_down_keeps_heading():
    # Looking 40 deg down while turned 0.5 rad left: heading still 0.5.
    r, p, y = LEVEL
    tilt = math.radians(40)
    q = _q(r - tilt, p, y + 0.5)
    assert abs(view_yaw(q, 0.0) - 0.5) < 1e-6


def test_straight_down_holds_last_heading():
    r, p, y = LEVEL
    q = _q(r - math.pi / 2, p, y)   # optical axis straight down
    assert view_yaw(q, 1.23) == 1.23
