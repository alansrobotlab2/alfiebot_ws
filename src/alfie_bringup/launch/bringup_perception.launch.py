"""Bringup group "perception": room recognition, faces, pets, NanoOWL and
alfie_senses (body pose, sounds, object memory). All read the camera
(group camera).

Runs as the alfie@perception user service (systemd/README.md);
alfie_bringup.py includes it for a one-shot manual launch.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Pet recognition cuts its dog crops out of the very frame nanoowl detected on
# (matched by stamp), so both read this one topic: the full-resolution left eye.
PET_IMAGE_TOPIC = 'stereo_camera/left_full/image_raw/compressed'


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'launch_senses', default_value='true',
            description='Body pose, sound events and object memory (alfie_senses '
                        'senses_node; needs `ros2 run alfie_senses fetch_models` once)'),
        DeclareLaunchArgument(
            'nav_map', default_value='home',
            description='Map whose object memory senses uses and whose views '
                        'room_node localizes by: ~/alfie_maps/<nav_map>'),

        # On-demand visual room recognition service (teachable place recognition).
        # Subscribes to the left wide eye, serves capture/classify/teach/forget over
        # local HTTP (127.0.0.1:8182) for the agent's room tools, which turn the
        # head through a full sweep (alfie_room/README.md).
        Node(
            package='alfie_room',
            namespace='alfie',
            executable='room_node',
            name='room_node',
            parameters=[{
                'http_port': 8182,
                'model_path': '/home/alfie/alfiebot_ws/models/dinov2_vits14.onnx',
                'store_path': '/home/alfie/alfiebot_ws/data/rooms/rooms.json',
                # From the first 6 rooms (2026-11-28): right room 0.72-0.89,
                # wrong room <= 0.58, an unlearned room <= 0.47.
                'sim_threshold': 0.6,
                'margin': 0.08,
                'vault_root': '~/obsidian',
                # Whose views alfie_nav's localizer is matched against.
                'map': LaunchConfiguration('nav_map'),
            }],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True
        ),

        # Face recognition (alfie_face/README.md): YuNet + SFace on the CPU over
        # the full-resolution left eye (wide + center if it's off), ~4 Hz. Publishes faces (who is in
        # view) and faces/arrived (the agent greets), serves face/enroll for the
        # agent's learn_person tool, and links faces and voices both ways.
        Node(
            package='alfie_face',
            namespace='alfie',
            executable='face_node',
            name='face_node',
            parameters=[{
                'process_hz': 4.0,
                'match_threshold': 0.42,
                'greet_after_sec': 1800.0,
                'autolink_enabled': True,
            }],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True
        ),

        # Pet recognition (alfie_face/README.md "Pets"): asks nanoowl/detect for
        # "a dog" about once a second (paused while the agent generates or a
        # GR00T policy runs), tells the dogs apart with alfie_room's DINOv2.
        # Publishes pets and pets/arrived, serves pet/enroll for learn_pet.
        Node(
            package='alfie_face',
            namespace='alfie',
            executable='pet_node',
            name='pet_node',
            parameters=[{
                'image_topic': PET_IMAGE_TOPIC,
                'prompt': 'a dog',
                'detect_hz': 1.0,
                'match_threshold': 0.6,
                'greet_after_sec': 1800.0,
            }],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True
        ),

        # On-demand open-vocabulary object detection (NanoOWL / OWL-ViT). Keeps
        # the model warm and holds the latest full left-eye frame, but runs inference
        # only when its nanoowl/detect service is called (by the agent's `look`
        # tool) — so it never competes with the LLM/GR00T for the GPU while idle.
        # Uses the pre-built TensorRT engine (~130 ms/call); rebuild it with
        # `python3 -m nanoowl.build_image_encoder_engine <path>` (see alfie_nanoowl
        # README for the Jetson TensorRT setup it needs).
        Node(
            package='alfie_nanoowl',
            namespace='alfie',
            executable='nanoowl_node',
            name='nanoowl_node',
            parameters=[{
                'image_topic': PET_IMAGE_TOPIC,
                'image_encoder_engine':
                    '/home/alfie/nanoowl_data/owl_image_encoder_patch32.engine',
            }],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True
        ),

        # alfie_senses (README): whole bodies with pose (pointing, waving,
        # lying down) on the same eye as nanoowl, household sounds with a
        # direction, and where everyday things were last seen on the map. One
        # process so the models share one CUDA context; all pause while GR00T
        # runs.
        Node(
            package='alfie_senses',
            namespace='alfie',
            executable='senses_node',      # no name=: it would rename all three nodes
            parameters=[{'image_topic': PET_IMAGE_TOPIC,
                         'map': LaunchConfiguration('nav_map')}],
            remappings=[('/tf', '/alfie/tf'), ('/tf_static', '/alfie/tf_static')],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True,
            respawn_delay=10.0,
            condition=IfCondition(LaunchConfiguration('launch_senses')),
        ),
    ])
