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
