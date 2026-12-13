"""Bringup group "odom": the clean IMU and odometry (odom -> base_footprint
TF and /alfie/odom, which Nav2 reads).

Runs as the alfie@odom user service (systemd/README.md); alfie_bringup.py
includes it for a one-shot manual launch.

base_footprint (the URDF root), stereo_camera_link, the optical frames and
imu_link all come from the URDF via robot_state_publisher (group hw). Don't
publish them here: a second publisher gives a frame two parents.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # /tf remaps so TF-broadcasting nodes join the namespaced tree.
    tf_remaps = [('/tf', '/alfie/tf'), ('/tf_static', '/alfie/tf_static')]

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_ekf', default_value='true',
            description='Odometry: true (default) = robot_localization EKF (wheel vx/vy + '
                        'BNO085 gyro yaw rate, config/ekf.yaml); false = the drive board\'s '
                        'own pose as is (reads 6 % long). Either way it is odom -> '
                        'base_footprint TF and /alfie/odom'),

        # BNO085 telemetry (low/backstate) -> clean sensor_msgs/Imu on /alfie/imu.
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='imu_bridge',
            name='imu_bridge',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True
        ),

        # Odometry: odom -> base_footprint TF and /alfie/odom (Nav2 reads it).
        # Plain (use_ekf:=false): the drive board's pose (low/odom) as it is.
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='odom_tf_broadcaster',
            name='odom_tf_broadcaster',
            parameters=[{'base_frame': 'base_footprint', 'republish_topic': 'odom'}],
            remappings=tf_remaps,
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True,
            condition=UnlessCondition(LaunchConfiguration('use_ekf')),
        ),
        # Fused (use_ekf:=true, the default): wheel vx/vy + the BNO085 gyro's yaw rate
        # (config/ekf.yaml has the measurements behind it). The relay stamps
        # covariances onto low/odom (it has none) as low/odom_cov.
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='odom_covariance_relay',
            name='odom_covariance_relay',
            output='screen',
            emulate_tty=True,
            respawn=True,
            condition=IfCondition(LaunchConfiguration('use_ekf')),
        ),
        Node(
            package='robot_localization',
            namespace='alfie',
            executable='ekf_node',
            name='ekf_filter_node',
            parameters=[os.path.join(get_package_share_directory('alfie_bringup'),
                                     'config', 'ekf.yaml')],
            remappings=tf_remaps + [('odometry/filtered', 'odom')],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True,
            condition=IfCondition(LaunchConfiguration('use_ekf')),
        ),
    ])
