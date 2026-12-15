"""Bringup group "foxglove": foxglove_bridge, Foxglove's websocket into the
ROS graph (port 8765, also behind the nginx proxy at https://<robot>:8082).
Its own group so remote access can be restarted without touching the robot.
Also the service manager, which reports and controls the alfie@<group>
services for the Foxglove "Alfie Services" panel: it lives exactly as long as
the bridge the panel reaches it through.

Runs as the alfie@foxglove user service (systemd/README.md);
alfie_bringup.py includes it for a one-shot manual launch.
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='foxglove_bridge',
            namespace='alfie',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            parameters=[{
                'send_buffer_limit': 200000000,  # 200MB (default is 10MB)
                'max_qos_depth': 2,  # Limit queue depth
                'capabilities': ['clientPublish', 'connectionGraph', 'assets'],
            }],
            # INFO logs every client (un)subscribe and every connection-graph
            # publish (each node/topic change, e.g. per recording); keep warnings.
            ros_arguments=['--log-level', 'warn'],
            remappings=[
                ('/initialpose', '/alfie/initialpose'),
                ('/move_base_simple/goal', '/alfie/move_base_simple/goal'),
                ('/clicked_point', '/alfie/clicked_point'),
            ],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='service_manager',
            name='service_manager',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True
        ),
    ])
