import math

import numpy as np

from alfie_nav.frontiers import Grid, find_frontiers, look_around_plan, path_distances

RES = 0.05


def room(unknown_beyond_door=True):
    """4 x 3 m room seen from inside, walls all round, a 1 m doorway in the
    east wall opening onto unknown space; the grid is 6 x 3 m."""
    g = np.full((80, 140), -1, np.int8)     # 0.5 m of unknown margin all round
    v = g[10:70, 10:130]                    # view: world (0, 0) at v[0, 0]
    v[0:60, 0:80] = 0                      # the room, seen
    v[0, 0:80] = v[59, 0:80] = 100         # north/south walls
    v[:, 0] = 100                          # west wall
    v[:, 79] = 100                         # east wall ...
    v[20:40, 79] = 0                       # ... with a 1 m doorway
    grid = Grid(g, RES, (-0.5, -0.5))
    grid.v = v
    return grid


def test_doorway_is_the_frontier():
    f = find_frontiers(room(), robot_xy=(1.0, 1.5))
    assert len(f) == 1
    x, y = f[0].goal
    assert abs(x - 3.975) < 0.06 and 1.0 < y < 2.0
    assert abs(f[0].yaw) < 0.3            # facing east, into the unknown
    assert 0.6 < f[0].size_m < 1.1
    assert 2.5 < f[0].distance_m < 3.5


def test_closed_room_has_no_frontier():
    grid = room()
    grid.v[20:40, 79] = 100
    assert find_frontiers(grid, robot_xy=(1.0, 1.5)) == []


def test_doorway_too_narrow_for_the_robot_is_skipped():
    grid = room()
    grid.v[:, 79] = 100
    grid.v[29:32, 79] = 0              # 15 cm gap
    assert find_frontiers(grid, robot_xy=(1.0, 1.5)) == []


def test_frontier_behind_a_wall_is_unreachable():
    grid = room()
    grid.v[:, 40] = 100                 # wall splitting the room; robot on the west
    assert find_frontiers(grid, robot_xy=(1.0, 1.5)) == []


def test_avoid_list_skips_failed_goals():
    f = find_frontiers(room(), robot_xy=(1.0, 1.5))
    assert find_frontiers(room(), robot_xy=(1.0, 1.5), avoid=[f[0].goal]) == []


def test_unknown_floor_around_robot_still_connects():
    grid = room()
    grid.v[25:35, 15:25] = -1           # the unseen patch under and around the robot
    assert len(find_frontiers(grid, robot_xy=(1.0, 1.5), min_goal_m=0.8)) == 1


def test_bigger_nearer_frontier_wins():
    grid = room()
    grid.v[0, 10:40] = 0                # a 1.5 m opening in the north wall, near the robot
    f = find_frontiers(grid, robot_xy=(1.0, 1.0))
    assert len(f) == 2
    assert f[0].goal[1] < 0.1              # the north opening (y ~ 0)
    assert f[0].score > f[1].score


def test_path_distance_goes_around_walls():
    free = np.ones((20, 20), bool)
    free[0:15, 10] = False
    d = path_distances(free, (0, 0))
    assert d[0, 19] > 25                   # straight line is 19, around the wall is longer
    assert np.isfinite(d).all() == False   # the wall cells themselves


def test_look_around_plan_covers_both_sides_and_ends_level_ahead():
    plan = look_around_plan()
    yaws_level = {round(math.degrees(y)) for y, p in plan if p == 0.0}
    yaws_down = {round(math.degrees(y)) for y, p in plan if p > 0}
    for want in (-135, -90, -45, 0, 45, 90, 135):
        assert want in yaws_level and want in yaws_down
    assert min(yaws_level) <= -178 and max(yaws_level) >= 178
    assert plan[0] == (0.0, 0.0) and plan[-1] == (0.0, 0.0)
    for (y0, _), (y1, _) in zip(plan, plan[1:]):
        assert abs(y1 - y0) <= math.radians(45) + 1e-9   # no long swings mid-plan
