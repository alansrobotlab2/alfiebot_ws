"""Full Alfie bringup in one launch: every bringup group at once.

Normally the groups run as user services, one per group, all under
alfie.target and started at boot (systemd/README.md; `alfie status`). This
file is the manual fallback, for a run in a terminal with the services
stopped (`alfie stop`):

    ros2 launch alfie_bringup alfie_bringup.py [launch_agent:=false ...]

Each group is launch/bringup_<group>.launch.py, the same file its service
runs. The arguments below switch groups (or parts of them) off and are passed
down to the groups that read them.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

# Group order is the start order: the body first, then everything that uses it.
GROUPS = [
    ('hw', None),
    ('init', 'launch_init'),
    ('camera', None),
    ('odom', None),
    ('audio', None),
    ('foxglove', None),
    ('groot_server', 'launch_groot_server'),
    ('groot', None),
    ('agent', 'launch_agent'),
    ('perception', None),
    ('depth', 'launch_depth'),
    ('nav', 'launch_nav'),
    # Tool backends for the Foxglove panels: idle until a panel uses them.
    ('episode_manager', 'launch_episode_manager'),
    ('servotool', 'launch_servotool'),
    ('gesture_editor', 'launch_gesture_editor'),
]


def group(name, switch):
    kwargs = {}
    if switch:
        kwargs['condition'] = IfCondition(LaunchConfiguration(switch))
    if name == 'init':
        # Startup sound only once the GR00T client reports the server ready,
        # when the client is part of this bringup.
        kwargs['launch_arguments'] = {
            'wait_for_groot': LaunchConfiguration('launch_groot')}.items()
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('alfie_bringup'), 'launch', f'bringup_{name}.launch.py'])),
        **kwargs)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'tts_voice', default_value='sam',
            description='Libra voice: nina sofia aliya maya omar jon bob sam'),
        # The talking agent: MLC LLM server (~25 GB of GPU memory), agent_node,
        # and the ASR and wakeword nodes that only feed it. Off leaves ~27 GB
        # free for depth/nav/GR00T work: alfie_bringup_noagent.py, or
        # launch_agent:=false. TTS stays (robot_init's startup sounds use it).
        DeclareLaunchArgument(
            'launch_agent', default_value='true',
            description='Start the LLM, agent, ASR and wakeword nodes'),
        DeclareLaunchArgument(
            'launch_init', default_value='true',
            description='Run robot_init at startup (head zero, arm tuck, back calibration)'),
        DeclareLaunchArgument(
            'launch_groot_server', default_value='true',
            description='Start the GR00T inference server (alfie_gr00t groot_server)'),
        DeclareLaunchArgument(
            'launch_groot', default_value='true',
            description='Start the GR00T inference client (alfie_gr00t groot_client)'),
        DeclareLaunchArgument(
            'launch_recorder', default_value='true',
            description='Start the GR00T episode recorder (alfie_gr00t data_recorder)'),
        DeclareLaunchArgument(
            'dataset', default_value='',
            description='Session folder the episode recorder writes into '
                        '(~/alfie_data/raw/<session>); empty = today\'s session'),
        DeclareLaunchArgument(
            'launch_episode_manager', default_value='true',
            description='Start the GR00T episode manager (alfie_gr00t episode_manager)'),
        DeclareLaunchArgument(
            'launch_servotool', default_value='true',
            description='Start the servotool backend of the Foxglove Servo Tool panel'),
        DeclareLaunchArgument(
            'launch_gesture_editor', default_value='true',
            description='Start the gesture editor backend of the Foxglove Gesture Editor panel'),
        DeclareLaunchArgument(
            'launch_depth', default_value='true',
            description='Start stereo depth + nvblox (alfie_depth, supervised)'),
        DeclareLaunchArgument(
            'use_ekf', default_value='true',
            description='Odometry: true (default) = robot_localization EKF; false = '
                        'the drive board\'s own pose as is (bringup_odom.launch.py)'),
        DeclareLaunchArgument(
            'launch_senses', default_value='true',
            description='Body pose, sound events and object memory (alfie_senses '
                        'senses_node; needs `ros2 run alfie_senses fetch_models` once)'),
        DeclareLaunchArgument(
            'launch_nav', default_value='true',
            description='Start RTAB-Map localization + Nav2 (alfie_nav)'),
        DeclareLaunchArgument(
            'nav_map', default_value='home',
            description='Map for launch_nav: ~/alfie_maps/<nav_map>.db'),
    ] + [group(name, switch) for name, switch in GROUPS])
