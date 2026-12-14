"""Bringup group "nav": RTAB-Map localization + Nav2 (alfie_nav).

LOCALIZATION mode on ~/alfie_maps/<nav_map>.db: never changes the map, and
starts nothing (one log line) while the map does not exist, so it comes up by
itself once the first map is built. Needs depth (group depth). Build or
extend a map with this group stopped, by hand:
    ros2 launch alfie_nav nav.launch.py map:=home use_nav2:=false

Runs as the alfie@nav user service (systemd/README.md); alfie_bringup.py
includes it unless launch_nav:=false. Started by name: alfie_nav is not a
package dependency.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'nav_map', default_value='home',
            description='Map: ~/alfie_maps/<nav_map>.db'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('alfie_nav'), 'launch', 'nav.launch.py'])),
            launch_arguments={'map': LaunchConfiguration('nav_map'),
                              'mode': 'localization'}.items(),
        ),
    ])
