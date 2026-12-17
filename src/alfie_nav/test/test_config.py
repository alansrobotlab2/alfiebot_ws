"""Static checks on the nav configs: no ROS needed."""
import importlib.util
import math
import os
import sqlite3

import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _yaml(name):
    with open(os.path.join(PKG, 'config', name)) as f:
        return yaml.safe_load(f)


def _launch():
    spec = importlib.util.spec_from_file_location(
        'nav_launch', os.path.join(PKG, 'launch', 'nav.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _servers():
    """(name, remaps) of every Nav2 server: the composed ones and the controller."""
    mod = _launch()
    _, _, name, remaps = mod.CONTROLLER
    return [(name, remaps)] + [(n, r) for _, n, r in mod.NAV2_NODES]


def test_every_nav2_node_has_parameters():
    nav2 = _yaml('nav2.yaml')
    for name, _ in _servers():
        assert f'/alfie/nav/{name}' in nav2, name


def test_costmaps_share_footprint_and_obstacle_source():
    nav2 = _yaml('nav2.yaml')
    local = nav2['/alfie/nav/local_costmap/local_costmap']['ros__parameters']
    glob = nav2['/alfie/nav/global_costmap/global_costmap']['ros__parameters']
    assert local['footprint'] == glob['footprint']
    # the same nvblox layer, but for the frame each is told to draw it in
    own = 'nav2_costmap_global_frame'
    assert ({k: v for k, v in local['nvblox_layer'].items() if k != own}
            == {k: v for k, v in glob['nvblox_layer'].items() if k != own})
    # the planning map: RTAB-Map's grid through map_filter (specks, Map Editor edits)
    assert glob['static_layer']['map_topic'] == '/alfie/nav/map_planning'
    assert glob['trinary_costmap'] is False   # keeps the editor's soft value


def test_nvblox_layer_is_told_its_costmap_frame():
    # The nvblox layer does not read the costmap's global_frame: it has its own
    # copy (default odom) and puts the slice there. A mismatch draws the
    # obstacles in the wrong place whenever map and odom differ.
    nav2 = _yaml('nav2.yaml')
    for name in ('local_costmap', 'global_costmap'):
        params = nav2[f'/alfie/nav/{name}/{name}']['ros__parameters']
        assert params['nvblox_layer']['nav2_costmap_global_frame'] == params['global_frame']


def test_frames_agree():
    nav2 = _yaml('nav2.yaml')
    rtab = _yaml('rtabmap.yaml')['/alfie/nav/rtabmap']['ros__parameters']
    for key, params in nav2.items():
        base = params['ros__parameters'].get('robot_base_frame')
        if base is not None:
            assert base == 'base_footprint', key
    assert rtab['frame_id'] == 'view_footprint'
    assert rtab['odom_frame_id'] == 'odom' and rtab['map_frame_id'] == 'map'


def test_velocity_limits_match_controller():
    nav2 = _yaml('nav2.yaml')
    follow = nav2['/alfie/nav/controller_server']['ros__parameters']['FollowPath']
    smoother = nav2['/alfie/nav/velocity_smoother']['ros__parameters']
    assert smoother['max_velocity'][0] == follow['desired_linear_vel']
    # Pure pursuit turns at speed x curvature, at most 2 sin(a) / lookahead for
    # a point just under the angle it turns in place for. The smoother must not
    # cut that: he would drive a wider bend than the one checked.
    bend = 2 * math.sin(follow['rotate_to_heading_min_angle']) / follow['lookahead_dist']
    speed = max(follow['desired_linear_vel'] / (bend * follow['regulated_linear_scaling_min_radius']),
                follow['regulated_linear_scaling_min_speed'])
    assert speed * bend <= smoother['max_velocity'][2]
    # Only the backup recovery reverses, slowly; nothing moves sideways.
    assert -0.10 <= smoother['min_velocity'][0] < 0.0
    assert smoother['min_velocity'][1] == smoother['max_velocity'][1] == 0.0


def test_controller_turns_first_and_only_drives_forward():
    # One forward camera: the base turns in place to face the path, then drives
    # forward along it. Reversing goes where the camera is not pointed.
    from alfie_nav import lookahead
    server = _yaml('nav2.yaml')['/alfie/nav/controller_server']['ros__parameters']
    follow = server['FollowPath']
    assert follow['plugin'] == ('nav2_regulated_pure_pursuit_controller::'
                                'RegulatedPurePursuitController')
    assert follow['allow_reversing'] is False
    assert follow['use_rotate_to_heading'] is True
    # what he starts to drive toward is inside what the guard calls looked at
    assert 0.0 < follow['rotate_to_heading_min_angle'] < lookahead.GAZE_HALF
    # nvblox is given no frame taken while the camera turns faster than 1 rad/s
    assert follow['rotate_to_heading_angular_vel'] < 1.0


def test_something_on_the_path_is_waited_out():
    # Pure pursuit does not steer round what is not in the plan. It must stand
    # long enough for the behavior tree to plan again (checked every second).
    server = _yaml('nav2.yaml')['/alfie/nav/controller_server']['ros__parameters']
    assert server['FollowPath']['use_collision_detection'] is True
    assert (2.0 <= server['failure_tolerance']
            < server['progress_checker']['movement_time_allowance'])


def test_turning_counts_as_progress():
    # He turns in place to face the path; a checker that only counts distance
    # gave up on him in the middle of it.
    server = _yaml('nav2.yaml')['/alfie/nav/controller_server']['ros__parameters']
    for name in server['progress_checker_plugins']:
        checker = server[name]
        assert checker['plugin'] == 'nav2_controller::PoseProgressChecker'
        # well within what he turns in the time allowed, even at 0.1 rad/s
        assert 0.0 < checker['required_movement_angle'] <= 0.05 * checker['movement_time_allowance']


def test_head_keeps_the_strip_ahead_in_view():
    # nav_head turns the head at most drive_yaw into a bend while driving; the
    # guard only passes a translation the camera looked along (GAZE_HALF).
    import inspect
    import re
    from alfie_nav import lookahead, nav_head_node
    drive_yaw = float(re.search(r"'drive_yaw_rad', ([0-9.]+)",
                                inspect.getsource(nav_head_node)).group(1))
    assert drive_yaw < lookahead.GAZE_HALF - 0.1
    look_down = float(re.search(r"'look_down_rad', ([0-9.]+)",
                                inspect.getsource(nav_head_node)).group(1))
    assert look_down > lookahead.DOWN_MIN + 0.1


def test_rtabmap_params_are_strings():
    rtab = _yaml('rtabmap.yaml')['/alfie/nav/rtabmap']['ros__parameters']
    for key, value in rtab.items():
        if '/' in key:   # RTAB-Map's own parameters must be strings
            assert isinstance(value, str), key


def test_map_cells_are_not_occupied_by_a_third_of_their_views():
    # Each view votes on a 2D map cell. At RTAB-Map's defaults (0.7 / 0.4) one
    # "obstacle" outweighs two "free", and wrong stereo depth filled the open
    # floor of the house map (rtabmap.yaml). Free must count for more than half
    # an obstacle, and not for more than a whole one (that thins real walls).
    rtab = _yaml('rtabmap.yaml')['/alfie/nav/rtabmap']['ros__parameters']

    def weight(p):
        return abs(math.log(p / (1.0 - p)))
    hit = weight(float(rtab['GridGlobal/ProbHit']))
    miss = weight(float(rtab['GridGlobal/ProbMiss']))
    assert float(rtab['GridGlobal/ProbHit']) > 0.5 > float(rtab['GridGlobal/ProbMiss'])
    assert hit / 2 < miss <= hit


def _map_db(path, grid=b'grid', view_grids=True):
    """The parts of an RTAB-Map database that forget_grid looks at."""
    con = sqlite3.connect(path)
    con.execute('CREATE TABLE Admin (version TEXT, opt_ids BLOB, opt_map BLOB, opt_map_x_min REAL)')
    con.execute('CREATE TABLE Data (id INTEGER, image BLOB, ground_cells BLOB, obstacle_cells BLOB)')
    con.execute('INSERT INTO Admin VALUES (?, ?, ?, ?)', ('0.23.14', b'ids', grid, -2.5))
    for k in (1, 2):
        con.execute('INSERT INTO Data VALUES (?, ?, ?, ?)',
                    (k, b'jpeg', b'floor' if view_grids and k == 2 else None, None))
    con.commit()
    con.close()


def _map_rows(path):
    con = sqlite3.connect(path)
    rows = con.execute('SELECT * FROM Admin').fetchall(), con.execute('SELECT * FROM Data').fetchall()
    con.close()
    return rows


def test_a_saved_grid_is_dropped_so_the_map_follows_the_config(tmp_path):
    # RTAB-Map takes a saved 2D grid back as it is, whatever the voting
    # settings say by then; without one it builds the grid from the views.
    db = str(tmp_path / 'home.db')
    _map_db(db)
    _, views = _map_rows(db)
    assert 'dropped' in _launch().forget_grid(db)
    assert _map_rows(db) == ([('0.23.14', b'ids', None, -2.5)], views)   # nothing else touched
    assert _launch().forget_grid(db) is None                           # nothing left to drop


def test_a_saved_grid_stays_when_the_views_have_none_to_build_from(tmp_path):
    db = str(tmp_path / 'home.db')
    _map_db(db, view_grids=False)
    before = _map_rows(db)
    assert 'kept' in _launch().forget_grid(db)
    assert _map_rows(db) == before


def test_dropping_the_grid_never_stops_the_launch_or_makes_a_file(tmp_path):
    forget_grid = _launch().forget_grid
    missing = tmp_path / 'new.db'
    assert forget_grid(str(missing)) is None and not missing.exists()
    other = tmp_path / 'notes.db'
    other.write_bytes(b'not a database, ' * 100)
    assert 'kept' in forget_grid(str(other))
    assert other.read_bytes() == b'not a database, ' * 100
    empty = tmp_path / 'empty.db'
    sqlite3.connect(str(empty)).close()
    assert 'kept' in forget_grid(str(empty))        # a database without RTAB-Map's tables


def test_a_new_map_is_started_without_looking_for_a_grid(tmp_path, monkeypatch):
    # fresh:=true deletes the database when RTAB-Map starts; every other start
    # drops the saved grid first.
    from launch import LaunchContext
    mod = _launch()
    asked = []
    monkeypatch.setattr(mod, 'MAP_DIR', str(tmp_path))
    monkeypatch.setattr(mod, 'forget_grid', lambda db: asked.append(db))
    monkeypatch.setattr(mod, 'nav2_nodes', lambda context: [])
    (tmp_path / 'home.db').write_bytes(b'')

    def start(**args):
        context = LaunchContext()
        context.launch_configurations.update(
            {'map': 'home', 'mode': 'mapping', 'fresh': 'false', 'use_nav2': 'true', **args})
        return mod.build(context)
    start(fresh='true')
    assert asked == []
    start()
    start(mode='localization')
    assert asked == [str(tmp_path / 'home.db')] * 2


def test_velocity_goes_to_the_mux():
    remaps = {name: dict(r) for name, r in _servers()}
    # The smoothed velocity goes through the guard (drop-offs), which publishes
    # to the mux; the guard is not one of the lifecycle-managed servers.
    assert 'cmd_vel_smoothed' not in remaps['velocity_smoother']
    import inspect
    from alfie_nav import guard_node
    assert "'/alfie/cmd/base/nav'" in inspect.getsource(guard_node)
    assert "'cmd_vel_smoothed'" in inspect.getsource(guard_node)
    assert remaps['controller_server']['cmd_vel'] == 'cmd_vel_nav'
    assert remaps['behavior_server']['cmd_vel'] == 'cmd_vel_nav'


def test_nav2_processes_restart_together():
    # controller_server and the container are only of use fresh together
    # (nav.launch.py nav2_servers): when one exits by itself, the other is
    # killed, once, and that kill is not answered.
    pair = _launch().Together()
    a, b = 'controller_server', 'nav2_container'
    pair.started(a)
    pair.started(b)
    assert pair.exited(b, a) is True            # the container crashed: kill the controller
    assert pair.exited(a, b) is False           # ... whose exit is our own doing
    pair.started(a)
    pair.started(b)
    assert pair.exited(a, b) is True            # and the other way round
    assert pair.exited(b, a) is False
    pair.started(b)
    # the controller crashes again before it was even up: the container goes too
    pair.started(a)
    assert pair.exited(a, b) is True
    assert pair.exited(b, a) is False


def test_nav2_start_numbers_tell_one_run_of_a_process_from_the_next():
    # What stops a loader that belongs to a container which has gone.
    pair = _launch().Together()
    first = pair.started('nav2_container')
    assert pair.is_run('nav2_container', first)
    pair.exited('nav2_container', 'controller_server')
    assert not pair.is_run('nav2_container', first)
    second = pair.started('nav2_container')
    assert pair.is_run('nav2_container', second) and not pair.is_run('nav2_container', first)


class _Container:
    """A component container as load_components sees it. ``lost`` requests
    in a row get no answer; ``arrive`` says whether a lost load request was
    lost on the way there (never loaded) or on the way back (loaded)."""

    def __init__(self, lost_lists=0, lost_loads=0, arrive=False, refuse=()):
        self.loaded, self.sent = [], []
        self.lost_lists, self.lost_loads, self.arrive, self.refuse = (
            lost_lists, lost_loads, arrive, refuse)

    def list_nodes(self):
        if self.lost_lists:
            self.lost_lists -= 1
            return None
        return list(self.loaded)

    def load_node(self, request):
        from types import SimpleNamespace
        name = f'{request.node_namespace}/{request.node_name}'
        self.sent.append(name)
        if request.node_name in self.refuse:
            return SimpleNamespace(success=False, error_message='no such plugin', full_node_name='')
        if self.lost_loads:
            self.lost_loads -= 1
            if self.arrive:
                self.loaded.append(name)
            return None
        self.loaded.append(name)
        return SimpleNamespace(success=True, error_message='', full_node_name=name)


class _Log:
    def __init__(self):
        self.errors = []

    def info(self, text):
        pass

    def error(self, text):
        self.errors.append(text)


def _requests(*names):
    from types import SimpleNamespace
    return [SimpleNamespace(node_namespace='/alfie/nav', node_name=n) for n in names]


NAMES = ('smoother_server', 'planner_server', 'lifecycle_manager_navigation')
FULL = [f'/alfie/nav/{n}' for n in NAMES]


def _load(box, names=NAMES, running=lambda: True):
    log = _Log()
    _launch().load_components(box.list_nodes, box.load_node, _requests(*names), running, log)
    return log


def test_components_load_once_each_in_order():
    box = _Container()
    assert _load(box).errors == []
    assert box.loaded == FULL and box.sent == FULL


def test_components_wait_for_a_container_that_answers():
    # The restarted container is not there yet (launch only knows the dead
    # one): nothing is sent to load until a list request is answered.
    box = _Container(lost_lists=5)
    _load(box)
    assert box.loaded == FULL and box.sent == FULL


def test_a_load_request_lost_on_the_way_is_sent_again():
    box = _Container(lost_loads=2, arrive=False)
    _load(box)
    assert box.loaded == FULL
    assert box.sent == [FULL[0]] * 3 + FULL[1:]


def test_a_load_whose_answer_was_lost_is_not_repeated():
    # Sent again, the request would load a second planner_server.
    box = _Container(lost_loads=1, arrive=True)
    _load(box)
    assert box.loaded == FULL and box.sent == FULL


def test_a_component_that_fails_to_load_is_reported_and_the_rest_still_load():
    box = _Container(refuse=('planner_server',))
    log = _load(box)
    assert box.loaded == [FULL[0], FULL[2]]
    assert len(log.errors) == 1 and 'planner_server' in log.errors[0]
    assert box.sent == FULL                         # not tried again


def test_loading_stops_when_the_container_is_gone():
    box = _Container(lost_lists=10 ** 6)            # never answers: it died
    polls = []

    def running():
        polls.append(1)
        return len(polls) < 20

    _load(box, running=running)
    assert box.sent == []


def test_nav2_restart_leaves_a_stopped_partner_and_a_shutdown_alone():
    pair = _launch().Together()
    a, b = 'controller_server', 'nav2_container'
    pair.started(a)
    assert pair.exited(a, b) is False           # the container is not running: nothing to kill
    pair.started(a)
    pair.started(b)
    assert pair.exited(a, b, shutting_down=True) is False
    assert pair.exited(b, a, shutting_down=True) is False
    # nothing is left marked: the next crash is handled as the first
    pair.started(a)
    pair.started(b)
    assert pair.exited(b, a) is True


def test_nav2_container_loads_its_servers_on_every_start():
    # Components given to the container itself are loaded on its first start
    # only; a respawned container would be empty. They are loaded from the
    # container's start event instead, so the container must have none.
    from launch.actions import RegisterEventHandler
    from launch.event_handlers import OnProcessExit, OnProcessStart
    from launch_ros.actions import ComposableNodeContainer
    mod = _launch()
    actions = mod.nav2_servers(os.path.join(PKG, 'config', 'nav2.yaml'))
    handlers = [a for a in actions if isinstance(a, RegisterEventHandler)]
    processes = [a for a in actions if not isinstance(a, RegisterEventHandler)]
    assert actions[:len(handlers)] == handlers          # registered before the processes start
    assert len(processes) == 2
    container = [a for a in processes if isinstance(a, ComposableNodeContainer)]
    assert len(container) == 1
    assert not container[0]._ComposableNodeContainer__composable_node_descriptions
    kinds = [type(h.event_handler) for h in handlers]
    assert kinds.count(OnProcessStart) == 2 and kinds.count(OnProcessExit) == 2


def test_recoveries_do_not_spin():
    """Alfie's behavior trees: the stock recoveries without Spin, and the
    launch file hands both to bt_navigator."""
    import xml.etree.ElementTree as ET
    here = os.path.join(os.path.dirname(__file__), '..')
    launch = open(os.path.join(here, 'launch', 'nav.launch.py')).read()
    for name in ('alfie_navigate_to_pose_w_replanning_and_recovery.xml',
                 'alfie_navigate_through_poses_w_replanning_and_recovery.xml'):
        root = ET.parse(os.path.join(here, 'behavior_trees', name)).getroot()
        tags = [e.tag for e in root.iter()]
        assert 'Spin' not in tags, name
        assert 'Wait' in tags and 'BackUp' in tags and 'ClearEntireCostmap' in tags
        # Nose-in to something he can only get out backwards: that comes first.
        assert [e.tag for e in next(root.iter('RoundRobin'))] == ['BackUp', 'Sequence', 'Wait']
        backup = next(root.iter('BackUp'))
        assert float(backup.get('backup_speed')) <= 0.10   # velocity smoother's reverse cap
        assert name in launch


def test_a_goal_keeps_its_path_until_it_is_blocked():
    """navigate_to_pose replans only when the path is invalid or the goal
    changed, not every second (route flipping, 2026-12-14)."""
    import xml.etree.ElementTree as ET
    here = os.path.join(os.path.dirname(__file__), '..')
    root = ET.parse(os.path.join(here, 'behavior_trees',
                                 'alfie_navigate_to_pose_w_replanning_and_recovery.xml')).getroot()
    fb = next(e for e in root.iter('Fallback') if e.get('name') == 'ReplanIfNeeded')
    keep, plan = list(fb)
    assert keep.tag == 'ReactiveSequence' and plan.tag == 'ComputePathToPose'
    valid = next(keep.iter('IsPathValid'))
    assert int(valid.get('server_timeout')) >= 100        # 20 ms default times out
    assert [e.tag for e in keep.iter('Inverter')][0] == 'Inverter'
    assert next(keep.iter('GlobalUpdatedGoal')) is not None
    # Arriving, the path is kept while the controller copes with it: a replan
    # that ends a cell elsewhere sent him back out of the final turn.
    near, checked = list(next(e for e in keep.iter('Fallback')))
    assert [e.tag for e in near] == ['GoalReached', 'Inverter'] and checked.tag == 'IsPathValid'
    assert near[1][0].tag == 'WouldAControllerRecoveryHelp'
    nav2 = _yaml('nav2.yaml')
    checker = nav2['/alfie/nav/controller_server']['ros__parameters']['general_goal_checker']
    tol = nav2['/alfie/nav/bt_navigator']['ros__parameters']['goal_reached_tol']
    assert checker['xy_goal_tolerance'] + 0.05 < tol <= 0.35
