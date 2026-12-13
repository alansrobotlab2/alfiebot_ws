"""Bringup group "groot_server": the GR00T inference server (alfie_gr00t
groot_server.launch.py).

Runs groot_inference_server.py from the Isaac-GR00T venv with the settings in
alfie_gr00t/config/groot_server.yaml (checkpoint, TRT engines, denoising
steps, RTC). Takes 1-4 min to load, which is why it is its own group:
restarting the client (group groot) does not reload it. Skips itself if a
server is already on port 5555.

Runs as the alfie@groot_server user service (systemd/README.md);
alfie_bringup.py includes it unless launch_groot_server:=false.
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('alfie_gr00t'), 'launch', 'groot_server.launch.py'])),
        ),
    ])
