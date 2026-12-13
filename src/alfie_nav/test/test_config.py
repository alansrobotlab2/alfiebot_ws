"""Static checks on the nav configs: no ROS needed."""
import importlib.util
import os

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
    frame = 'nav2_costmap_global_frame'
    assert ({k: v for k, v in local['nvblox_layer'].items() if k != frame}
            == {k: v for k, v in glob['nvblox_layer'].items() if k != frame})
    assert glob['static_layer']['map_topic'] == '/alfie/nav/map'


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
    mppi = nav2['/alfie/nav/controller_server']['ros__parameters']['FollowPath']
    smoother = nav2['/alfie/nav/velocity_smoother']['ros__parameters']
    assert smoother['max_velocity'] == [mppi['vx_max'], mppi['vy_max'], mppi['wz_max']]
    assert smoother['min_velocity'][0] == mppi['vx_min']


def test_rtabmap_params_are_strings():
    rtab = _yaml('rtabmap.yaml')['/alfie/nav/rtabmap']['ros__parameters']
    for key, value in rtab.items():
        if '/' in key:   # RTAB-Map's own parameters must be strings
            assert isinstance(value, str), key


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
