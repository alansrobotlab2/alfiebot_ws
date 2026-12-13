"""Bringup group "audio": TTS, the microphone (audio publisher, reSpeaker
control) and the LED ring. Stays up without the agent: robot_init's startup
sounds use TTS.

Runs as the alfie@audio user service (systemd/README.md); alfie_bringup.py
includes it for a one-shot manual launch.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from alfie_bringup.gpu_priority import gpu_priority_env


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'tts_voice', default_value='sam',
            description='Libra voice: nina sofia aliya maya omar jon bob sam'),

        # TTS: Libra TTS on the GPU (alfie_tts); the node runs itself on the
        # ~/libra-tts venv's interpreter, where PyTorch and libra_tts live.
        Node(
            package='alfie_tts',
            namespace='alfie',
            executable='alfietts',
            name='tts_node',
            # Sam a little quicker and younger for a small robot (sox tempo + pitch)
            parameters=[{'libra_voice': LaunchConfiguration('tts_voice'),
                         'libra_tempo': 1.10, 'libra_pitch': 0.5}],
            # GPU share while other models are busy (alfie_bringup/gpu_priority.py).
            additional_env=gpu_priority_env('tts'),
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        Node(
            package='alfie_mic',
            namespace='alfie',
            executable='audio_publisher',
            name='audio_publisher_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        Node(
            package='alfie_mic',
            namespace='alfie',
            executable='respeaker_control',
            name='respeaker_control_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        Node(
            package='alfie_mic',
            namespace='alfie',
            executable='led_behavior',
            name='led_behavior_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),
    ])
