"""Bringup group "groot": the GR00T client, episode recorder, episode
manager and VR teleop (the ways a policy run or a demonstration starts).

Runs as the alfie@groot user service (systemd/README.md); alfie_bringup.py
includes it for a one-shot manual launch, where launch_groot,
launch_recorder and launch_episode_manager can each switch a part off.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        # GR00T client: idles until /alfie/groot_client/activate, then drives
        # the robot from the server's action chunks. Once robot_init has
        # calibrated the back it moves the back to back_init_height on startup.
        # Settings come from alfie_gr00t/config/groot_client.yaml.
        DeclareLaunchArgument(
            'launch_groot', default_value='true',
            description='Start the GR00T inference client (alfie_gr00t groot_client)'),
        # Episode recorder idles until the VR right thumbstick toggles
        # /alfie/recording/start|stop, then runs ros2 bag record.
        DeclareLaunchArgument(
            'launch_recorder', default_value='true',
            description='Start the GR00T episode recorder (alfie_gr00t data_recorder)'),
        # Bags go to ~/alfie_data/raw/<session>/demonstrations, one session
        # folder (YYYY-MM-DD_sNN_hwN) per recording session. Empty = today's
        # open session, started on the first recording; the Foxglove Episode
        # Manager panel starts, switches and closes sessions.
        DeclareLaunchArgument(
            'dataset', default_value='',
            description='Session folder the episode recorder writes into '
                        '(~/alfie_data/raw/<session>); empty = today\'s session'),
        # Episode manager serves the GR00T episode review/relabel API on :7880,
        # for its own web UI and the Foxglove Episode Manager panel (through the
        # nginx proxy at https://<robot>:8082/episodes, systemd/foxglove-proxy.conf).
        DeclareLaunchArgument(
            'launch_episode_manager', default_value='true',
            description='Start the GR00T episode manager (alfie_gr00t episode_manager)'),

        # VR teleop: serves the WebXR UI (HTTPS 8443, WebSocket 8442) and feeds
        # cmd/<subsystem>/vr into the mux. Passive until a headset/controller
        # connects; it claims a subsystem only while that subsystem is driven.
        Node(
            package='alfie_vr',
            namespace='alfie',
            executable='alfie_teleop_vr',
            name='alfie_teleop_vr_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True
        ),

        # GR00T inference client.
        IncludeLaunchDescription(
            # FindPackageShare resolves only if the include runs, so this still
            # works when alfie_gr00t isn't built and launch_groot is false.
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('alfie_gr00t'), 'launch', 'groot_inference.launch.py'])),
            condition=IfCondition(LaunchConfiguration('launch_groot')),
        ),

        # GR00T episode recorder.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('alfie_gr00t'), 'launch', 'data_collection.launch.py'])),
            launch_arguments={'dataset': LaunchConfiguration('dataset')}.items(),
            condition=IfCondition(LaunchConfiguration('launch_recorder')),
        ),

        # GR00T episode manager. Opens the session the recorder writes into
        # (empty = the newest); others, and the datasets from before sessions,
        # can be picked in the UI.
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
            condition=IfCondition(LaunchConfiguration('launch_episode_manager')),
        ),
    ])
