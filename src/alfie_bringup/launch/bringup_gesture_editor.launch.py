"""Bringup group "gesture_editor": the gesture editor's backend for the
Foxglove Gesture Editor panel (API on :7890, also https://<robot>:8082/gestures
through the nginx proxy). Asleep until a panel connects: no robot-state
subscriptions and no 50 Hz tick until then, and again 30 s after the last
panel leaves (idle_after_s). It moves the robot only after "Take control" in
the panel (mux source editor, priority 105).

Runs as the alfie@gesture_editor user service (systemd/README.md);
alfie_bringup.py includes it for a one-shot manual launch
(launch_gesture_editor).
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='alfie_gestures',
            namespace='alfie',
            executable='gesture_editor',
            name='gesture_editor',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True,
            respawn_delay=5.0,
        ),
    ])
