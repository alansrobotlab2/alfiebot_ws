"""Bringup group "depth": stereo depth + nvblox (alfie_depth), run through
its supervisor, and gpu_mode, which tells it (and the perception nodes) when
something more important needs the GPU.

Fast-FoundationStereo gated by ESS on the full-resolution eyes (paused while GR00T drives,
slower while Alfie talks or stands idle: alfie_bringup gpu_mode.py), ~3 GB,
first in line for the OOM killer. The supervisor restarts the whole pipeline after a container crash
(launch respawn would bring the container back without its components).

Runs as the alfie@depth user service (systemd/README.md); alfie_bringup.py
includes it unless launch_depth:=false. Not a package dependency: alfie_depth
depends on alfie_bringup, so it is started by name.
"""
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

from alfie_bringup.gpu_priority import gpu_priority_env


def generate_launch_description():
    return LaunchDescription([
        # What Alfie is doing (groot / driving / replying / attending / idle),
        # for whoever can leave the GPU to it. No GPU use of its own.
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='gpu_mode',
            name='gpu_mode',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True,
        ),

        ExecuteProcess(
            cmd=['ros2', 'run', 'alfie_depth', 'depth'],
            name='depth',
            # GPU share while other models are busy (alfie_bringup/gpu_priority.py).
            # The supervisor, its launch and the container all inherit this.
            additional_env=gpu_priority_env('fss'),
            output='screen',
            sigterm_timeout='15',   # the supervisor stops the pipeline cleanly
            sigkill_timeout='20',
        ),
    ])
