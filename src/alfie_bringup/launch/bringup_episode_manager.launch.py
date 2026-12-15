"""Bringup group "episode_manager": the GR00T episode manager, the backend of
the Foxglove Episode Manager panel (API on :7880, also https://<robot>:8082/episodes
through the nginx proxy, systemd/foxglove-proxy.conf). Converts, plays,
relabels and deletes recorded episodes; idle unless a panel uses it.

Runs as the alfie@episode_manager user service (systemd/README.md);
alfie_bringup.py includes it for a one-shot manual launch
(launch_episode_manager).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # Opens the session the recorder writes into (empty = the newest);
        # others, and the datasets from before sessions, can be picked in the panel.
        DeclareLaunchArgument(
            'dataset', default_value='',
            description='Session folder to open (~/alfie_data/raw/<session>); '
                        'empty = the newest'),
        Node(
            package='alfie_gr00t',
            namespace='alfie',
            executable='episode_manager',
            name='episode_manager',
            parameters=[{'dataset': LaunchConfiguration('dataset')}],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True,
            respawn_delay=5.0,
        ),
    ])
