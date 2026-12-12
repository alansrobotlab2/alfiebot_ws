#!/usr/bin/env python3
"""
Mapping, localization and navigation for Alfie.

    alfie_depth (ESS depth, nvblox) ---------------------------+
      left/image_resize, depth, left/camera_info_resize        |
        -> rtabmap  (/alfie/nav)  map->odom TF, map, cloud_map  |
           tracks view_footprint (view_frame): turning the head adds views
                                                                v
    Nav2 (/alfie/nav): planner on map + nvblox slice, MPPI controller on the
      nvblox slice -> velocity_smoother -> guard (drop-offs) -> /alfie/cmd/base/nav
      -> command mux; guard also publishes the no-go zones (keepout filter)

Needs the bringup (cameras, odom->base_footprint, robot TF, command mux) and
the depth pipeline (`ros2 run alfie_depth depth`) already running.

    ros2 launch alfie_nav nav.launch.py                          # map "home": extend it
    ros2 launch alfie_nav nav.launch.py map:=garage fresh:=true  # start a new map
    ros2 launch alfie_nav nav.launch.py mode:=localization       # fixed map, localize only
    ros2 launch alfie_nav nav.launch.py use_nav2:=false          # map by driving (VR/joy)

Maps are RTAB-Map databases in ~/alfie_maps/<map>.db (graph, images, grids).
Mapping mode keeps adding to the database and localizes in what is there;
localization mode never changes it.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

NS = 'alfie/nav'
DEPTH = '/alfie/depth'
MAP_DIR = os.path.expanduser('~/alfie_maps')
TF_REMAPS = [('/tf', '/alfie/tf'), ('/tf_static', '/alfie/tf_static')]

# The controller runs as its own process: loaded into the shared container,
# MPPI segfaults while creating its critics (2026-12-06, Jazzy on the Orin;
# fine on its own). The rest share one container.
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
    # The frame RTAB-Map tracks (view_frame: follows the head, so sweeps add
    # views) runs inside nav_helpers with Nav2, on its own without.
    view = [] if nav2_on(context) else [
        Node(package='alfie_nav', executable='view_frame', name='view_frame', namespace=NS,
             output='screen', emulate_tty=True, respawn=True, respawn_delay=2.0,
             remappings=TF_REMAPS)]
    return nav2_nodes(context) + view + [
        LogInfo(msg=f'rtabmap: {what} {db}'),
        Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap', namespace=NS,
             output='screen', emulate_tty=True, respawn=True, respawn_delay=3.0,
             parameters=params, arguments=args,
             remappings=TF_REMAPS + [
                 ('rgb/image', f'{DEPTH}/left/image_resize'),
                 ('depth/image', f'{DEPTH}/depth'),
                 ('rgb/camera_info', f'{DEPTH}/left/camera_info_resize'),
             ]),
    ]


def nav2_on(context):
    return LaunchConfiguration('use_nav2').perform(context).lower() == 'true'


def nav2_nodes(context):
    """The Nav2 servers and their lifecycle manager in one container, and
    nav_helpers (guard, nav_head, view_frame) beside it (unless use_nav2:=false).

    Three processes instead of eleven: measured idle on the Orin, the separate
    servers were 520 MB and ~55 % of a core, the three Python helpers 285 MB and
    ~50 % (a TF listener each). The controller stays separate (CONTROLLER)."""
    if not nav2_on(context):
        return []
    nav2_params = os.path.join(get_package_share_directory('alfie_nav'), 'config', 'nav2.yaml')
    servers = [
        ComposableNode(package=plugin.split('::')[0].replace('behavior_server', 'nav2_behaviors'),
                       plugin=plugin, name=name, namespace=NS,
                       parameters=[nav2_params], remappings=TF_REMAPS + remaps)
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
    return [
        Node(package=pkg, executable=exe, name=name, namespace=NS, output='screen',
             emulate_tty=True, respawn=True, respawn_delay=2.0,
             parameters=[nav2_params], remappings=TF_REMAPS + remaps),
        # Isolated: each server keeps its own executor thread, as Nav2's own
        # bringup composes them. A crash respawns the whole container and the
        # lifecycle manager inside brings the servers back up.
        ComposableNodeContainer(
            name='nav2_container', namespace=NS, package='rclcpp_components',
            executable='component_container_isolated', output='screen', emulate_tty=True,
            respawn=True, respawn_delay=2.0, remappings=TF_REMAPS,
            # The params file on the container process itself: the planner's
            # global costmap is a node the planner creates inside, and it reads
            # its parameters from the process arguments, not from the planner
            # component's. Without this it ran on Nav2's defaults (an empty
            # 5 m square: no map, no nvblox, no no-go zones; found 2026-12-07).
            parameters=[nav2_params],
            composable_node_descriptions=servers + [manager]),
        # No-go zones, drop-offs and the velocity gate to the mux (guard); the
        # head along the path while a goal runs (nav_head, mux source "nav");
        # the frame RTAB-Map tracks (view_frame). One shared TF buffer.
        Node(package='alfie_nav', executable='nav_helpers', namespace=NS,
             output='screen', emulate_tty=True, respawn=True, respawn_delay=1.0,
             parameters=[{'map': LaunchConfiguration('map').perform(context)}],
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
