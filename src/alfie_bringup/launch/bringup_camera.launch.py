"""Bringup group "camera": the stereo USB camera and the calibrated
CameraInfo for the metric stereo pipeline.

Runs as the alfie@camera user service (systemd/README.md); alfie_bringup.py
includes it for a one-shot manual launch.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Stereo calibration YAMLs for the metric nav pipeline (Phase 0 / F1).
    calib_dir = os.path.join(
        get_package_share_directory('alfie_bringup'), 'config', 'stereo_calibration')
    left_yaml = os.path.join(calib_dir, 'left.yaml')
    right_yaml = os.path.join(calib_dir, 'right.yaml')

    return LaunchDescription([
        # Stereo USB camera - GStreamer pipeline for dual-resolution output
        # Produces 4 streams: left_wide, right_wide, left_center, right_center (all output_width x output_height)
        # Wide = whole eye center-cropped to the output aspect then scaled; center = 1:1 crop
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='gstreamer_camera_node',
            name='stereo_camera',
            parameters=[{
                # By id, not /dev/video0: after a USB re-enumeration the camera
                # can come back as video1 (2026-12-08, hub reset).
                'device': '/dev/v4l/by-id/usb-3D_USB_Camera_3D_USB_Camera_01.00.00-video-index0',
                # Dual-resolution mode: capture at max resolution, output 4 streams
                # Top mode, 1600x1200 per eye (2026-12-11): the camera's own
                # 1600x600 mode is blurrier, and Fast-FS depth from a 2x GPU
                # downscale of this one has ~35% less noise at 2-5 m and a
                # steady floor plane. Costs 134 Mbit/s of USB 2.0 (37 before)
                # and ~5% more of a core in this node. The full streams stay
                # 800x582 (full_width/height), so every consumer and the depth
                # pipeline see the old size; left_full.yaml/right_full.yaml are
                # the calibration for this mode (*.1600x600.yaml for the old).
                'source_width': 3200,
                'source_height': 1200,
                'full_width': 800,
                'full_height': 582,
                # Nearest (nvvidconv default): no worse for depth than the
                # smoothing filters, and the sharpest GR00T streams.
                'interpolation_method': 0,
                # 704x512 centre crop scaled to 352x256: the 1600x600 mode's
                # centre field of view.
                'center_crop_scale': 2.0,
                'output_width': 352,   # Output resolution width (GR00T model input)
                'output_height': 256,  # Output resolution height
                # 30 fps everywhere, including GR00T recording; rosbag_to_groot
                # and the live client take the latest frame at training_fps (15)
                'framerate': 30,
                'jpeg_quality': 70,
                'use_hardware_accel': True,

                'flip_vertical': True,
                'camera_frame_id': 'stereo_camera_link',

                # Auto gain on top of the camera's AE (exposure caps at the
                # frame period: 33ms @ 30fps, 67ms @ 15fps). Gain floor 120 =
                # training-set setting.
                'auto_gain': True,
                'auto_gain_target': 90,
                'auto_gain_min': 120,
                'auto_gain_max': 255,
                'brightness': 0,
            }],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True,
            respawn_delay=3.0
        ),

        # Publish calibrated CameraInfo for the metric pipeline (warns until F1
        # calibration YAMLs exist).
        # NOTE: the wide->raw republish nodes (left/right_wide_republish) were
        # removed — nothing subscribed to stereo_camera/{left,right}/image_raw.
        # Re-add them (image_transport republish) when a stereo depth consumer
        # (stereo_image_proc / ESS / cuVSLAM) is wired in. See
        # config/stereo_calibration/README.md.
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='stereo_camera_info_pub',
            name='stereo_camera_info_pub',
            parameters=[{'left_yaml': left_yaml, 'right_yaml': right_yaml}],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True
        ),
    ])
