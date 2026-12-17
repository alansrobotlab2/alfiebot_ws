"""Bringup group "hw": the body and its safety plumbing. The micro-ROS agents
for the five Picos, robot_state_publisher, board status, the USB link
monitor, the command mux (with its latched e-stop), the idle behaviour, the
gesture node (gestures and idle arm postures), Jetson stats and the health
monitor (the Foxglove Status panel's backend). Everything else leans on it.

Runs as the alfie@hw user service (systemd/README.md); alfie_bringup.py
includes it for a one-shot manual launch.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node

# Seconds between micro-ROS agent starts.
AGENT_STAGGER_S = 1.5


def generate_launch_description():
    urdf_file = os.path.join(
        get_package_share_directory('alfie_urdf'), 'urdf', 'alfiebot.urdf')
    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    def microros_agent(name, dev_suffix, delay):
        return TimerAction(period=delay, actions=[Node(
            package='micro_ros_agent', namespace='alfie',
            executable='micro_ros_agent', name=f'microros_agent_{name}',
            arguments=['serial', '--dev', f'/dev/ttyAlfie{dev_suffix}',
                       '--baudrate', '1000000', '-v1'],
            output='screen', emulate_tty=True,
            sigterm_timeout='5', sigkill_timeout='10', respawn=True)])

    return LaunchDescription([
        # Robot State Publisher - publishes URDF to /robot_description and TF transforms
        Node(
            package='robot_state_publisher',
            namespace='alfie',
            remappings=[
                ('joint_states', '/alfie/joint_states'),
                ('/tf', '/alfie/tf'),
                ('/tf_static', '/alfie/tf_static'),
            ],
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
            emulate_tty=True,
            respawn=True
        ),

        # micro-ROS agents, one per pico, started AGENT_STAGGER_S apart so the
        # boards (re)connect one at a time rather than all hitting the shared
        # USB hubs at once.
        microros_agent('drive', 'D', 0 * AGENT_STAGGER_S),
        microros_agent('back', 'B', 1 * AGENT_STAGGER_S),
        microros_agent('head', 'H', 2 * AGENT_STAGGER_S),
        microros_agent('left_arm', 'L', 3 * AGENT_STAGGER_S),
        microros_agent('right_arm', 'R', 4 * AGENT_STAGGER_S),

        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='master_low_status',
            name='master_low_status_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        # USB-resets a Pico that stops publishing while its device is still
        # present (the back board's link wedged for 13 h on 2026-12-07 with the
        # firmware still running). Log only: -p enabled:=false.
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='pico_link_monitor',
            name='pico_link_monitor',
            output='screen',
            emulate_tty=True,
            respawn=True
        ),

        # Command arbitration mux: per-subsystem priority mux + latched e-stop gate.
        # Fans cmd/<subsystem>/<source> inputs out to the low/*cmd firmware topics.
        # Command sources publish cmd/<subsystem>/<source> directly (VR, joydrive,
        # idle, agent, nav). There is no monolithic robotlowcmd path.
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='command_mux',
            name='command_mux_node',
            parameters=[os.path.join(
                get_package_share_directory('alfie_bringup'),
                'config', 'command_mux.yaml')],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True
        ),

        # Idle "life" behavior: lowest-priority (prio 10) dim eye glow and the
        # head "attend" behavior (turn toward voices via reSpeaker DOA, center
        # the nearest face via NanoOWL, listening tilt) into the mux. Any real
        # commander (VR, GR00T, agent, servotool) outranks it, and it pauses its
        # NanoOWL polling while outranked. Set head_enabled:=false to keep the
        # head still, e.g. for data collection without VR driving the head.
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='idle_behavior',
            name='idle_behavior_node',
            parameters=[{'head_enabled': True}],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True
        ),

        # Gestures and idle arm postures (alfie_gestures): plays gesture clips
        # for the agent and its reflexes, keeps the arms folded or hanging when
        # nothing else uses them, and settles an arm a task or VR lets go of
        # instead of letting it drop. Here in hw (not with the agent) so an
        # agent or LLM restart can't leave an arm raised. Mux source "gesture"
        # (35): below every task source and Nav2, above the agent's looks.
        Node(
            package='alfie_gestures',
            namespace='alfie',
            executable='gesture_node',
            name='gesture_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True
        ),
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='jetson_stats',
            name='jetson_stats_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        # Rolls the stack's state up into one latched status/ JSON once a
        # second, with an event log, for the Foxglove Status panel. Here so the
        # log is kept while no panel is open.
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='health_monitor',
            name='health_monitor',
            output='screen',
            emulate_tty=True,
            respawn=True
        ),
    ])
