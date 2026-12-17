#!/usr/bin/env python3
"""
Mapping, localization and navigation for Alfie.

    alfie_depth (ESS depth, nvblox) ---------------------------+
      left/image_resize, depth, left/camera_info_resize        |
        -> rtabmap  (/alfie/nav)  map->odom TF, map, cloud_map  |
           tracks view_footprint (view_frame): turning the head adds views
                                                                v
    Nav2 (/alfie/nav): planner on map + nvblox slice, pure pursuit along the
      plan, checked on the nvblox slice -> velocity_smoother -> guard (drop-offs) -> /alfie/cmd/base/nav
      -> command mux; guard also publishes the no-go zones (keepout filter)

Needs the bringup (cameras, odom->base_footprint, robot TF, command mux) and
the depth pipeline (`ros2 run alfie_depth depth`) already running.

    ros2 launch alfie_nav nav.launch.py                          # map "home": extend it
    ros2 launch alfie_nav nav.launch.py map:=garage fresh:=true  # start a new map
    ros2 launch alfie_nav nav.launch.py mode:=localization       # fixed map, localize only
    ros2 launch alfie_nav nav.launch.py use_nav2:=false          # map by driving (VR/joy)

Maps are RTAB-Map databases in ~/alfie_maps/<map>.db (graph, images, grids).
Mapping mode keeps adding to the database and localizes in what is there;
localization mode adds nothing to it. The 2D grid is built from the views at
every start (forget_grid), so it always follows config/rtabmap.yaml.
"""

import contextlib
import os
import signal
import sqlite3
import threading
import time

from ament_index_python.packages import get_package_share_directory
from composition_interfaces.srv import ListNodes, LoadNode
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.events import matches_action
from launch.events.process import SignalProcess
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
from launch_ros.descriptions import ComposableNode
from launch_ros.ros_adapters import get_ros_node

NS = 'alfie/nav'
DEPTH = '/alfie/depth'
MAP_DIR = os.path.expanduser('~/alfie_maps')
TF_REMAPS = [('/tf', '/alfie/tf'), ('/tf_static', '/alfie/tf_static')]
# systemd-timesyncd creates this at its first sync after boot (/run is a tmpfs).
CLOCK_SYNCED = '/run/systemd/timesync/synchronized'
CLOCK_WAIT_S = 90    # offline there is no sync: start anyway after this

# The controller runs as its own process: loaded into the shared container, the
# MPPI controller used until 2026-12-16 segfaulted while creating its critics.
# Pure pursuit has not been tried in there. The rest share one container.
CONTROLLER = ('nav2_controller', 'controller_server', 'controller_server',
              [('cmd_vel', 'cmd_vel_nav')])
NAV2_NODES = [
    # (component plugin, name, extra remaps)
    ('nav2_smoother::SmootherServer', 'smoother_server', []),
    ('nav2_planner::PlannerServer', 'planner_server', []),
    ('behavior_server::BehaviorServer', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_bt_navigator::BtNavigator', 'bt_navigator', []),
    ('nav2_waypoint_follower::WaypointFollower', 'waypoint_follower', []),
    # Smoothed velocity goes through the guard (drop-offs) to the mux's "nav" source.
    ('nav2_velocity_smoother::VelocitySmoother', 'velocity_smoother',
     [('cmd_vel', 'cmd_vel_nav')]),
]


# Alfie's behavior trees: Nav2's stock ones with Spin taken out of the
# recoveries (behavior_trees/, see the comment in each). Paths are absolute,
# so they are set here rather than in nav2.yaml.
_BT = os.path.join(get_package_share_directory('alfie_nav'), 'behavior_trees')
BT_XML = {'bt_navigator': [{
    'default_nav_to_pose_bt_xml':
        os.path.join(_BT, 'alfie_navigate_to_pose_w_replanning_and_recovery.xml'),
    'default_nav_through_poses_bt_xml':
        os.path.join(_BT, 'alfie_navigate_through_poses_w_replanning_and_recovery.xml'),
}]}


def forget_grid(db):
    """Drop the 2D grid saved in a map, so RTAB-Map builds it again from the
    views. RTAB-Map saves its grid when it exits and takes it back as it is at
    the next start, whatever GridGlobal/* (how the views vote on a cell,
    config/rtabmap.yaml) says by then: with ProbMiss changed, the house map
    came back cell for cell (2026-12-12). Building it costs no time worth
    saving: 1086 views, map served 15 s after the start with the saved grid
    and 15 to 17 s without.

    A map whose views hold no grids of their own keeps the saved one: there is
    nothing to build another from. Returns what was done, for the log; None
    when there was no saved grid.
    """
    if not os.path.isfile(db):     # connect() would create it
        return None
    try:
        with contextlib.closing(sqlite3.connect(db, timeout=5.0)) as con:
            if not con.execute(
                    'SELECT count(*) FROM Admin WHERE opt_map IS NOT NULL').fetchone()[0]:
                return None
            if con.execute('SELECT 1 FROM Data WHERE obstacle_cells IS NOT NULL'
                           ' OR ground_cells IS NOT NULL LIMIT 1').fetchone() is None:
                return 'saved 2D grid kept: the views hold no grids to build one from'
            con.execute('UPDATE Admin SET opt_map = NULL')
            con.commit()
    except sqlite3.Error as e:
        return f'saved 2D grid kept, could not drop it: {e}'
    return 'saved 2D grid dropped, RTAB-Map builds it from the views'


def build(context):
    name = LaunchConfiguration('map').perform(context)
    mode = LaunchConfiguration('mode').perform(context)
    fresh = LaunchConfiguration('fresh').perform(context).lower() == 'true'
    if mode not in ('mapping', 'localization'):
        raise RuntimeError(f"mode must be 'mapping' or 'localization', not {mode!r}")
    os.makedirs(MAP_DIR, exist_ok=True)
    db = os.path.join(MAP_DIR, f'{name}.db')
    if mode == 'localization' and not os.path.isfile(db):
        # Not an exception: bringup includes this launch, and a missing map must
        # not take the rest of the robot down with it.
        return [LogInfo(msg=f'alfie_nav: NOT STARTED, no map to localize in: {db} '
                            f'(build it: ros2 launch alfie_nav nav.launch.py map:={name} '
                            'use_nav2:=false)')]

    localizing = mode == 'localization'
    params = [
        os.path.join(get_package_share_directory('alfie_nav'), 'config', 'rtabmap.yaml'),
        {'database_path': db,
         'Mem/IncrementalMemory': 'false' if localizing else 'true',
         'Mem/InitWMWithAllNodes': 'true' if localizing else 'false'},
    ]
    if localizing:
        # Relocalizing after being carried or restarted somewhere else. On the
        # house map the right place's hypothesis tops out at ~0.08 (the "new
        # place" one keeps ~0.94), so at the default 0.11 a candidate was never
        # even checked and a 90 deg error stayed all session. At 0.05 the top
        # candidate is verified every update, with 20 inliers instead of 12
        # to keep wrong ones out: a 90 deg error was fixed in 52 s (2026-12-11).
        params.append({'Rtabmap/LoopThr': '0.05', 'Vis/MinInliers': '20'})
    args = ['--delete_db_on_start'] if fresh and not localizing else []
    what = 'new map' if args else ('localizing in' if localizing else 'mapping into')
    grid = None if args else forget_grid(db)
    # The frame RTAB-Map tracks (view_frame: follows the head, so sweeps add
    # views) runs inside nav_helpers with Nav2, on its own without.
    view = [] if nav2_on(context) else [
        Node(package='alfie_nav', executable='view_frame', name='view_frame', namespace=NS,
             output='screen', emulate_tty=True, respawn=True, respawn_delay=2.0,
             remappings=TF_REMAPS)]
    return after_clock_sync(nav2_nodes(context)) + view + [
        LogInfo(msg=f'rtabmap: {what} {db}' + (f' ({grid})' if grid else '')),
        # ROS log at WARN: at INFO it logs a statistics line every update
        # (1 Hz), ~90 % of the nav service's log. Its own (ULogger) warnings,
        # such as rejected loop closures, still print.
        Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap', namespace=NS,
             output='screen', emulate_tty=True, respawn=True, respawn_delay=3.0,
             parameters=params, arguments=args, ros_arguments=['--log-level', 'warn'],
             remappings=TF_REMAPS + [
                 ('rgb/image', f'{DEPTH}/left/image_resize'),
                 ('depth/image', f'{DEPTH}/depth'),
                 ('rgb/camera_info', f'{DEPTH}/left/camera_info_resize'),
             ]),
    ]


def nav2_on(context):
    return LaunchConfiguration('use_nav2').perform(context).lower() == 'true'


class Together:
    """Two processes that are only of use started fresh together: when one
    exits, should the other be killed so that it starts again too?

    ``started(name)`` and ``exited(name, other)`` are called from the launch
    events. ``exited`` is True when ``other`` must be killed: it is running
    and ``name`` went by itself (crashed or was killed by hand). The exit of
    the process killed for that is not answered by killing its partner back.
    ``started`` returns the number of that start, for ``is_run``.
    """

    def __init__(self):
        self.running = set()
        self.killed = set()
        self.starts = {}

    def started(self, name):
        self.running.add(name)
        self.starts[name] = self.starts.get(name, 0) + 1
        return self.starts[name]

    def is_run(self, name, number):
        """Is ``name`` still running from its start number ``number``?"""
        return name in self.running and self.starts.get(name) == number

    def exited(self, name, other, shutting_down=False):
        self.running.discard(name)
        if name in self.killed:
            self.killed.discard(name)
            return False
        if shutting_down or other not in self.running:
            return False
        self.killed.add(other)
        return True


def load_components(list_nodes, load_node, requests, running, log):
    """Load ``requests`` (LoadNode requests) into a container, each once,
    when a request may get lost.

    launch_ros's own LoadComposableNodes sends each request once and waits
    for the answer for ever. That fails for a container that took the place
    of one that crashed: launch still knows the dead container's services
    (DDS forgets a killed process after 20 s), so they look ready, and a
    request sent before the new container has been discovered goes to
    nobody. Measured 2026-12-12: 0.35 s after the restart, one of two
    requests was lost, and Nav2 stayed down with an empty container.

    So ask first what is loaded: asking twice does no harm, and an answer
    can only come from the container that is alive. Load what is missing,
    and when no answer comes, ask again what is loaded instead of sending
    the request again blindly (it may have arrived).

    ``list_nodes()`` gives the names loaded, ``load_node(request)`` the
    container's answer; both give None when no answer came in time.
    ``running()`` turns False when this container is gone or launch stops.
    """
    for request in requests:
        name = f"{request.node_namespace.rstrip('/')}/{request.node_name}"
        while running():
            loaded = list_nodes()
            if loaded is None:
                continue
            if name in loaded:
                break
            answer = load_node(request)
            if answer is None:
                continue
            if answer.success:
                log.info(f"loaded '{answer.full_node_name}'")
            else:
                log.error(f"failed to load '{name}': {answer.error_message}")
            break


def container_services(node, container):
    """``list_nodes`` and ``load_node`` of ``container`` (its full node name)
    for load_components, called through launch's own ROS ``node``. Both take
    ``running`` and give up when it turns False."""
    lister = node.create_client(ListNodes, f'{container}/_container/list_nodes')
    loader = node.create_client(LoadNode, f'{container}/_container/load_node')

    def ask(client, request, timeout, running):
        answered = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: answered.set())
        end = time.monotonic() + timeout
        while running() and time.monotonic() < end:
            if answered.wait(0.1):
                return future.result()
        client.remove_pending_request(future)
        return None

    def list_nodes(running):
        # Answered in milliseconds once the container is there; nothing else
        # keeps it busy while it loads for us.
        answer = ask(lister, ListNodes.Request(), 0.3, running)
        return None if answer is None else answer.full_node_names

    def load_node(request, running):
        # A server loads in 0.2 to 1.5 s here.
        return ask(loader, request, 20.0, running)

    return list_nodes, load_node


def nav2_servers(nav2_params):
    """The Nav2 servers: controller_server in its own process (CONTROLLER),
    the others and their lifecycle manager in one container, and the event
    handlers that restart the two together.

    Three processes with nav_helpers instead of eleven: measured idle on the
    Orin, the separate servers were 520 MB and ~55 % of a core, the three
    Python helpers 285 MB and ~50 % (a TF listener each).

    Why together. After either process exits, Nav2 does not come back by
    respawning that one (found 2026-12-12, restarting Nav2 by hand):
     - launch_ros loads a container's components once, when the launch
       starts. A respawned container is empty: no servers, no lifecycle
       manager.
     - A lifecycle manager brings its servers up from unconfigured. The one
       in a new container meets a controller_server that is still active, and
       the old one, after losing a respawned controller_server, takes every
       server down to configure them all again. Neither works: NVIDIA's
       nvblox costmap layer cannot be configured twice in one process
       ("parameter 'nvblox_layer.enabled' has already been declared"), so the
       costmap of the process that stayed up never configures again and its
       server fails to activate.
    So the components are loaded each time the container starts
    (load_components), and when one of the two processes exits the other is
    killed (SIGKILL: at shutdown the container outlives SIGINT by more than
    5 s, and neither holds anything worth saving). Both respawn, and a fresh
    manager configures fresh servers.
    About 10 s without Nav2; the mux drops the "nav" velocity 0.5 s after the
    last command, so a base under way stops.
    """
    servers = [
        ComposableNode(package=plugin.split('::')[0].replace('behavior_server', 'nav2_behaviors'),
                       plugin=plugin, name=name, namespace=NS,
                       parameters=[nav2_params] + BT_XML.get(name, []),
                       remappings=TF_REMAPS + remaps)
        for plugin, name, remaps in NAV2_NODES
    ]
    manager = ComposableNode(
        package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
        name='lifecycle_manager_navigation', namespace=NS,
        parameters=[{'autostart': True,
                     'node_names': [CONTROLLER[2]] + [name for _, name, _ in NAV2_NODES],
                     'bond_timeout': 4.0,
                     'attempt_respawn_reconnection': True}])
    pkg, exe, name, remaps = CONTROLLER
    controller = Node(
        package=pkg, executable=exe, name=name, namespace=NS, output='screen',
        emulate_tty=True, respawn=True, respawn_delay=2.0,
        parameters=[nav2_params], remappings=TF_REMAPS + remaps)
    # Isolated: each server keeps its own executor thread, as Nav2's own
    # bringup composes them. No composable_node_descriptions here: those
    # would be loaded on the first start only (see above).
    container = ComposableNodeContainer(
        name='nav2_container', namespace=NS, package='rclcpp_components',
        executable='component_container_isolated', output='screen', emulate_tty=True,
        respawn=True, respawn_delay=2.0, remappings=TF_REMAPS,
        # The params file on the container process itself: the planner's
        # global costmap is a node the planner creates inside, and it reads
        # its parameters from the process arguments, not from the planner
        # component's. Without this it ran on Nav2's defaults (an empty
        # 5 m square: no map, no nvblox, no no-go zones; found 2026-12-07).
        parameters=[nav2_params])

    pair = Together()
    processes = {'controller_server': controller, 'nav2_container': container}
    log = get_logger('alfie_nav')
    loading = {}

    def load(context, run):
        """Load the servers into the container that just started (its start
        number ``run``), in a thread as launch_ros does."""
        if not loading:
            # Once: the requests take 0.3 s to build (the params file, 7 times).
            list_nodes, load_node = container_services(get_ros_node(context),
                                                       container.node_name)
            loading.update(
                list_nodes=list_nodes, load_node=load_node,
                requests=[get_composable_node_load_request(description, context)
                          for description in servers + [manager]])

        def running():
            return pair.is_run('nav2_container', run) and not context.is_shutdown

        def work():
            try:
                load_components(lambda: loading['list_nodes'](running),
                                lambda request: loading['load_node'](request, running),
                                loading['requests'], running, log)
            except Exception as error:      # launch's ROS node goes away at shutdown
                if running():
                    log.error(f'loading the Nav2 servers failed: {error!r}')

        context.add_completion_future(context.asyncio_loop.run_in_executor(None, work))

    def on_start(proc):
        def handler(event, context):
            run = pair.started(proc)
            if proc == 'nav2_container':
                load(context, run)
        return handler

    def on_exit(proc, other):
        def handler(event, context):
            if not pair.exited(proc, other, context.is_shutdown):
                return None
            return [LogInfo(msg=f'alfie_nav: {proc} exited; restarting {other} with it'),
                    EmitEvent(event=SignalProcess(
                        signal_number=signal.SIGKILL,
                        process_matcher=matches_action(processes[other])))]
        return handler

    handlers = []
    for proc, other in (('controller_server', 'nav2_container'),
                        ('nav2_container', 'controller_server')):
        handlers += [
            RegisterEventHandler(OnProcessStart(target_action=processes[proc],
                                                on_start=on_start(proc))),
            RegisterEventHandler(OnProcessExit(target_action=processes[proc],
                                               on_exit=on_exit(proc, other)))]
    # The handlers first: they must be there when the processes start.
    return handlers + [controller, container]


def after_clock_sync(actions):
    """``actions`` once the system clock has synced, or at once if it has.

    The Orin keeps no time while off: at boot the clock resumes from the last
    time saved and jumps forward by however long he was off when NTP first
    answers (13 min, 60 s into the boot of 2026-12-14). A wait timed by the
    clock ends at that jump. The global costmap was waiting for RTAB-Map's
    map frame (RTAB-Map takes ~45 s to load the map), gave up at once,
    and the lifecycle manager abandoned the bringup: Nav2 stayed down, with
    nothing in the log after "Aborting bringup". RTAB-Map loads meanwhile;
    only Nav2 and its helpers wait.
    """
    if not actions or os.path.exists(CLOCK_SYNCED):
        return actions
    waiter = ExecuteProcess(
        name='wait_clock_sync', output='screen',
        cmd=['bash', '-c', f'for i in $(seq {CLOCK_WAIT_S}); do '
                           f'[ -e {CLOCK_SYNCED} ] && break; sleep 1; done'])

    def start(event, context):
        if context.is_shutdown:
            return None
        why = ('the clock has synced' if os.path.exists(CLOCK_SYNCED) else
               f'no clock sync in {CLOCK_WAIT_S} s (offline?), starting anyway')
        return [LogInfo(msg=f'alfie_nav: {why}; starting Nav2')] + actions

    return [LogInfo(msg='alfie_nav: Nav2 waits for the clock to sync (NTP)'),
            RegisterEventHandler(OnProcessExit(target_action=waiter, on_exit=start)),
            waiter]


def nav2_nodes(context):
    """Nav2 (nav2_servers) and nav_helpers (guard, nav_head, view_frame,
    map_filter, localizer) beside it, unless use_nav2:=false."""
    if not nav2_on(context):
        return []
    nav2_params = os.path.join(get_package_share_directory('alfie_nav'), 'config', 'nav2.yaml')
    return nav2_servers(nav2_params) + [
        # No-go zones, drop-offs and the velocity gate to the mux (guard); the
        # head along the path while a goal runs (nav_head, mux source "nav");
        # the frame RTAB-Map tracks (view_frame). One shared TF buffer.
        Node(package='alfie_nav', executable='nav_helpers', namespace=NS,
             output='screen', emulate_tty=True, respawn=True, respawn_delay=1.0,
             parameters=[{'map': LaunchConfiguration('map').perform(context),
                          # start where he stood (guard); mapping has no fixed map to set it in
                          'restore_pose': LaunchConfiguration('mode').perform(context)
                          == 'localization',
                          # check it against what the camera sees (localizer)
                          'localize': LaunchConfiguration('mode').perform(context)
                          == 'localization'}],
             remappings=TF_REMAPS),
    ]


def generate_launch_description():
    args = [
        DeclareLaunchArgument('map', default_value='home',
                              description='Map name: ~/alfie_maps/<map>.db'),
        DeclareLaunchArgument('mode', default_value='mapping',
                              description='mapping (extend the map) or localization (fixed map)'),
        DeclareLaunchArgument('fresh', default_value='false',
                              description='mapping only: delete the map and start over'),
        DeclareLaunchArgument('use_nav2', default_value='true',
                              description='false: SLAM only (drive by VR/joystick)'),
    ]

    return LaunchDescription(args + [OpaqueFunction(function=build)])
