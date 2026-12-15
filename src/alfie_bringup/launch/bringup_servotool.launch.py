"""Bringup group "servotool": the servo tool's backend for the Foxglove Servo
Tool panel (API on :7870, also https://<robot>:8082/servotool through the
nginx proxy). Asleep until a panel connects: no subscriptions, no command
timer and no servo register polling until then, and again 30 s after the last
panel leaves (idle_after_s). It moves the robot only after "Take control" in
the panel (mux source tool, priority 110).

Runs as the alfie@servotool user service (systemd/README.md);
alfie_bringup.py includes it for a one-shot manual launch (launch_servotool).
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='alfie_tools',
            namespace='alfie',
            executable='servotool',
            name='servotool',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True,
            respawn_delay=5.0,
        ),
    ])
