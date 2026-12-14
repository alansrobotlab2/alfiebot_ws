"""Bringup group "init": robot_init, the one-shot startup sequence.

As mux source "init" (outranks everything): head servos -> 0, tuck each arm
in stages at reduced torque, THEN calibrate the back down onto its limit
switch and raise it. A stuck joint aborts before the back moves and latches
the e-stop. The startup sound waits for the GR00T client to report the
server ready (wait_for_groot). Exits when done, so no respawn.

Runs as the alfie@init user service (systemd/README.md), which stays
"active (exited)" after a clean run, so starting alfie.target again does not
move the arms; restarting alfie@init (or the target) runs it again.
alfie_bringup.py includes it unless launch_init:=false.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _exit_with(event, context):
    # ros2 launch itself always exits 0. robot_init is the only process here
    # and has already exited, so leaving at once skips no cleanup.
    if event.returncode:
        os._exit(event.returncode)


def generate_launch_description():
    robot_init = Node(
        package='alfie_bringup',
        namespace='alfie',
        executable='robot_init',
        name='robot_init_node',
        parameters=[os.path.join(
            get_package_share_directory('alfie_bringup'),
            'config', 'robot_init.yaml'),
            {'wait_for_groot': LaunchConfiguration('wait_for_groot')}],
        output='screen',
        emulate_tty=True,
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'wait_for_groot', default_value='true',
            description='Hold the startup sound until the GR00T client reports '
                        'the server ready (false when GR00T is not running)'),
        DeclareLaunchArgument(
            'fail_on_error', default_value='false',
            description='Exit with robot_init\'s exit code, so the alfie@init '
                        'service shows a failed init. Off when included in a '
                        'bigger launch: it would end that launch too.'),
        robot_init,
        RegisterEventHandler(
            OnProcessExit(target_action=robot_init, on_exit=_exit_with),
            condition=IfCondition(LaunchConfiguration('fail_on_error'))),
    ])
