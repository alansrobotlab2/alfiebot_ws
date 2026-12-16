"""When to give up on a drive: not getting closer, however long it takes."""
from alfie_nav import progress as pr


def drive(left, every=1.0, p=None, t=0.0):
    """Feed ``left`` (metres of path) one a second; when it was first stuck."""
    p = p or pr.Progress(t)
    for d in left:
        p.update(d, t)
        if p.stuck(t):
            return t
        t += every
    return None


def test_a_long_slow_drive_is_not_given_up_on():
    assert drive([30 - 0.05 * t for t in range(590)]) is None      # ten minutes at 5 cm/s


def test_standing_still_is():
    at = drive([10 - 0.2 * t for t in range(20)] + [6.2] * 200)
    assert 19 + pr.STALL_S - 2 < at < 19 + pr.STALL_S + 3


def test_backing_up_and_creeping_forward_again_is_not_progress():
    assert drive([5 - 0.2 * t for t in range(15)] + [2.2, 2.3, 2.35, 2.2] * 50) is not None


def test_one_long_way_round_is_fine():
    left = [5 - 0.2 * t for t in range(15)] + [2.2] * 30 + [12 - 0.2 * t for t in range(58)]
    assert drive(left) is None


def test_two_routes_by_turns_are_not_progress_for_ever():
    flips = ([3.0] * 10 + [9.0 - 0.2 * t for t in range(10)]) * 60
    assert drive(flips) < 400


def test_the_last_goals_path_does_not_count():
    """Until the first plan Nav2 may still say what was left of the last one."""
    assert drive([0.2, 0.2] + [15 - 0.1 * t for t in range(140)]) is None


def test_without_a_path_nav2_gets_the_time_for_its_recoveries():
    p = pr.Progress(0.0)
    p.update(0.0, 1.0)
    assert not p.stuck(pr.STALL_S + 10) and p.stuck(pr.NO_PATH_S + 1)
