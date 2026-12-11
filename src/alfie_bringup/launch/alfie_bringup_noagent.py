"""Full Alfie bringup without the talking agent: no MLC LLM server, agent_node,
ASR or wakeword (~27 GB of memory back, most of it GPU). For depth, nav and
GR00T work. Everything else, launch arguments included, is alfie_bringup.py:

    ros2 launch alfie_bringup alfie_bringup_noagent.py [launch_groot_server:=false ...]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    bringup = os.path.join(get_package_share_directory('alfie_bringup'),
                           'launch', 'alfie_bringup.py')
    return LaunchDescription([
        SetLaunchConfiguration('launch_agent', 'false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(bringup)),
    ])
