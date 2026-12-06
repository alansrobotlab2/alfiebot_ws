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
from launch_ros.actions import Node

NS = 'alfie/nav'
DEPTH = '/alfie/depth'
MAP_DIR = os.path.expanduser('~/alfie_maps')
TF_REMAPS = [('/tf', '/alfie/tf'), ('/tf_static', '/alfie/tf_static')]

NAV2_NODES = [
    # (package, executable, name, extra remaps)
    ('nav2_controller', 'controller_server', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_smoother', 'smoother_server', 'smoother_server', []),
    ('nav2_planner', 'planner_server', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', []),
    ('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower', []),
    # Smoothed velocity goes through the guard (drop-offs) to the mux's "nav" source.
    ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother',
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
    args = ['--delete_db_on_start'] if fresh and not localizing else []
    what = 'new map' if args else ('localizing in' if localizing else 'mapping into')
    return nav2_nodes(context) + [
        LogInfo(msg=f'rtabmap: {what} {db}'),
        # The frame RTAB-Map tracks: follows the head, so sweeps add views.
        Node(package='alfie_nav', executable='view_frame', name='view_frame', namespace=NS,
             output='screen', emulate_tty=True, respawn=True, respawn_delay=2.0,
             remappings=TF_REMAPS),
        Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap', namespace=NS,
             output='screen', emulate_tty=True, respawn=True, respawn_delay=3.0,
             parameters=params, arguments=args,
             remappings=TF_REMAPS + [
                 ('rgb/image', f'{DEPTH}/left/image_resize'),
                 ('depth/image', f'{DEPTH}/depth'),
                 ('rgb/camera_info', f'{DEPTH}/left/camera_info_resize'),
             ]),
    ]


def nav2_nodes(context):
    """The Nav2 servers, nav_head and their lifecycle manager (unless use_nav2:=false)."""
    if LaunchConfiguration('use_nav2').perform(context).lower() != 'true':
        return []
    nav2_params = os.path.join(get_package_share_directory('alfie_nav'), 'config', 'nav2.yaml')
    # Separate processes, respawned; the lifecycle manager re-activates a
    # respawned server (attempt_respawn_reconnection).
    return [
        Node(package=pkg, executable=exe, name=name, namespace=NS, output='screen',
             emulate_tty=True, respawn=True, respawn_delay=2.0,
             parameters=[nav2_params], remappings=TF_REMAPS + remaps)
        for pkg, exe, name, remaps in NAV2_NODES
    ] + [
        # No-go zones (keepout mask), drop-offs, and the velocity gate to the mux.
        Node(package='alfie_nav', executable='guard', name='guard', namespace=NS,
             output='screen', emulate_tty=True, respawn=True, respawn_delay=1.0,
             parameters=[{'map': LaunchConfiguration('map').perform(context)}],
             remappings=TF_REMAPS),
        # Head down and along the path while a goal runs (mux source "nav").
        Node(package='alfie_nav', executable='nav_head', name='nav_head', namespace=NS,
             output='screen', emulate_tty=True, respawn=True, respawn_delay=2.0,
             remappings=TF_REMAPS),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', namespace=NS, output='screen',
             emulate_tty=True,
             parameters=[{'autostart': True,
                          'node_names': [name for _, _, name, _ in NAV2_NODES],
                          'bond_timeout': 4.0,
                          'attempt_respawn_reconnection': True}]),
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
