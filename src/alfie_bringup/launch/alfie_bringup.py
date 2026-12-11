from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command
import os
from ament_index_python.packages import get_package_share_directory
import importlib.resources


# Seconds between micro-ROS agent starts.
AGENT_STAGGER_S = 1.5

# Pet recognition cuts its dog crops out of the very frame nanoowl detected on
# (matched by stamp), so both read this one topic: the full-resolution left eye.
PET_IMAGE_TOPIC = 'stereo_camera/left_full/image_raw/compressed'


def generate_launch_description():
    # Get URDF file path
    urdf_file = os.path.join(
        get_package_share_directory('alfie_urdf'),
        'urdf',
        'alfiebot.urdf'
    )
    
    # Get SSL certificate paths for Foxglove Bridge
    # Use the same certs as alfie_vr so browser trusts both connections
    import alfie_vr
    vr_pkg_dir = os.path.dirname(alfie_vr.__file__)
    cert_file = os.path.join(vr_pkg_dir, 'cert.pem')
    key_file = os.path.join(vr_pkg_dir, 'key.pem')
    
    # Read URDF file content
    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    # Stereo calibration YAMLs for the metric nav pipeline (Phase 0 / F1).
    calib_dir = os.path.join(
        get_package_share_directory('alfie_bringup'), 'config', 'stereo_calibration')
    left_yaml = os.path.join(calib_dir, 'left.yaml')
    right_yaml = os.path.join(calib_dir, 'right.yaml')

    # /tf remaps so TF-broadcasting nodes join the namespaced tree.
    tf_remaps = [('/tf', '/alfie/tf'), ('/tf_static', '/alfie/tf_static')]

    def microros_agent(name, dev_suffix, delay):
        return TimerAction(period=delay, actions=[Node(
            package='micro_ros_agent', namespace='alfie',
            executable='micro_ros_agent', name=f'microros_agent_{name}',
            arguments=['serial', '--dev', f'/dev/ttyAlfie{dev_suffix}',
                       '--baudrate', '1000000', '-v1'],
            output='screen', emulate_tty=True,
            sigterm_timeout='5', sigkill_timeout='10', respawn=True)])

    return LaunchDescription([

        DeclareLaunchArgument(
            'tts_voice', default_value='sam',
            description='Libra voice: nina sofia aliya maya omar jon bob sam'),
        # The talking agent: MLC LLM server (~25 GB of GPU memory), agent_node,
        # and the ASR and wakeword nodes that only feed it. Off leaves ~27 GB
        # free for depth/nav/GR00T work: alfie_bringup_noagent.py, or
        # launch_agent:=false. TTS stays (robot_init's startup sounds use it).
        DeclareLaunchArgument(
            'launch_agent', default_value='true',
            description='Start the LLM, agent, ASR and wakeword nodes'),
        DeclareLaunchArgument(
            'launch_init', default_value='true',
            description='Run robot_init at startup (head zero, arm tuck, back calibration)'),

        # GR00T inference server (alfie_gr00t groot_server.launch.py): runs
        # groot_inference_server.py from the Isaac-GR00T venv with the settings
        # in alfie_gr00t/config/groot_server.yaml (checkpoint, TRT engines,
        # denoising steps, RTC). Takes 1-4 min to load; skips itself if a server
        # is already on port 5555. Disable with launch_groot_server:=false.
        DeclareLaunchArgument(
            'launch_groot_server', default_value='true',
            description='Start the GR00T inference server (alfie_gr00t groot_server)'),

        # GR00T client: idles until /alfie/groot_client/activate, then drives
        # the robot from the server's action chunks. Once robot_init has
        # calibrated the back it moves the back to back_init_height on startup.
        # Settings come from alfie_gr00t/config/groot_client.yaml.
        DeclareLaunchArgument(
            'launch_groot', default_value='true',
            description='Start the GR00T inference client (alfie_gr00t groot_client)'),

        # Episode recorder idles until the VR right thumbstick toggles
        # /alfie/recording/start|stop, then runs ros2 bag record.
        DeclareLaunchArgument(
            'launch_recorder', default_value='true',
            description='Start the GR00T episode recorder (alfie_gr00t data_recorder)'),
        # Bags go to ~/alfie_data/raw/<session>/demonstrations, one session
        # folder (YYYY-MM-DD_sNN_hwN) per recording session. Empty = today's
        # open session, started on the first recording; the Foxglove Episode
        # Manager panel starts, switches and closes sessions.
        DeclareLaunchArgument(
            'dataset', default_value='',
            description='Session folder the episode recorder writes into '
                        '(~/alfie_data/raw/<session>); empty = today\'s session'),

        # Episode manager serves the GR00T episode review/relabel API on :7880,
        # for its own web UI and the Foxglove Episode Manager panel (through the
        # nginx proxy at https://<robot>:8082/episodes, systemd/foxglove-proxy.conf).
        DeclareLaunchArgument(
            'launch_episode_manager', default_value='true',
            description='Start the GR00T episode manager (alfie_gr00t episode_manager)'),

        # Stereo depth + nvblox (alfie_depth): Fast-FoundationStereo on the
        # full-resolution eyes (one frame every 10 s while GR00T drives, as the
        # two share the GPU), ~3 GB, first in line for the OOM killer. Run through its supervisor,
        # which restarts the whole pipeline after a container crash (launch
        # respawn would bring the container back without its components).
        DeclareLaunchArgument(
            'launch_depth', default_value='true',
            description='Start stereo depth + nvblox (alfie_depth, supervised)'),
        DeclareLaunchArgument(
            'use_ekf', default_value='true',
            description='Odometry: true (default) = robot_localization EKF (wheel vx/vy + '
                        'BNO085 gyro yaw rate, config/ekf.yaml); false = the drive board\'s '
                        'own pose as is (reads 6 % long). Either way it is odom -> '
                        'base_footprint TF and /alfie/odom'),
        DeclareLaunchArgument(
            'launch_senses', default_value='true',
            description='Body pose, sound events and object memory (alfie_senses '
                        'senses_node; needs `ros2 run alfie_senses fetch_models` once)'),
        # Mapping/localization + Nav2 (alfie_nav), in LOCALIZATION mode on
        # ~/alfie_maps/<nav_map>.db: never changes the map, and starts nothing
        # (one log line) while the map does not exist, so it comes up by itself
        # once the first map is built. Needs launch_depth. Build or extend a
        # map with this off (launch_nav:=false), by hand:
        #   ros2 launch alfie_nav nav.launch.py map:=home use_nav2:=false
        DeclareLaunchArgument(
            'launch_nav', default_value='true',
            description='Start RTAB-Map localization + Nav2 (alfie_nav)'),
        DeclareLaunchArgument(
            'nav_map', default_value='home',
            description='Map for launch_nav: ~/alfie_maps/<nav_map>.db'),

        # Robot State Publisher - publishes URDF to /robot_description and TF transforms
        Node(
            package='robot_state_publisher',
            namespace='alfie',
            remappings=[
                ('joint_states', '/alfie/joint_states'),
                ('/tf', '/alfie/tf'),
                ('/tf_static', '/alfie/tf_static'),
            ],
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
            emulate_tty=True,
            respawn=True
        ),

        # micro-ROS agents, one per pico, started AGENT_STAGGER_S apart so the
        # boards (re)connect one at a time rather than all hitting the shared
        # USB hubs at once.
        microros_agent('drive', 'D', 0 * AGENT_STAGGER_S),
        microros_agent('back', 'B', 1 * AGENT_STAGGER_S),
        microros_agent('head', 'H', 2 * AGENT_STAGGER_S),
        microros_agent('left_arm', 'L', 3 * AGENT_STAGGER_S),
        microros_agent('right_arm', 'R', 4 * AGENT_STAGGER_S),

        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='master_low_status',
            name='master_low_status_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        # USB-resets a Pico that stops publishing while its device is still
        # present (the back board's link wedged for 13 h on 2026-12-07 with the
        # firmware still running). Log only: -p enabled:=false.
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='pico_link_monitor',
            name='pico_link_monitor',
            output='screen',
            emulate_tty=True,
            respawn=True
        ),

        # Command arbitration mux: per-subsystem priority mux + latched e-stop gate.
        # Fans cmd/<subsystem>/<source> inputs out to the low/*cmd firmware topics.
        # Command sources publish cmd/<subsystem>/<source> directly (VR, joydrive,
        # idle, agent, nav). There is no monolithic robotlowcmd path.
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='command_mux',
            name='command_mux_node',
            parameters=[os.path.join(
                get_package_share_directory('alfie_bringup'),
                'config', 'command_mux.yaml')],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True
        ),

        # One-shot startup sequence, as mux source "init" (outranks everything):
        # head servos -> 0, tuck each arm in stages at reduced torque, THEN
        # calibrate the back down onto its limit switch and raise it. A stuck
        # joint aborts before the back moves and latches the e-stop. The startup
        # sound waits for the GR00T server + client (launch_groot) to be ready.
        # Exits when done, so no respawn. Skip with launch_init:=false.
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='robot_init',
            name='robot_init_node',
            parameters=[os.path.join(
                get_package_share_directory('alfie_bringup'),
                'config', 'robot_init.yaml'),
                # Startup sound only once the GR00T client reports the server
                # ready, when the client is part of this bringup.
                {'wait_for_groot': LaunchConfiguration('launch_groot')}],
            condition=IfCondition(LaunchConfiguration('launch_init')),
            output='screen',
            emulate_tty=True,
        ),

        # Idle "life" behavior: lowest-priority (prio 10) dim eye glow and the
        # head "attend" behavior (turn toward voices via reSpeaker DOA, center
        # the nearest face via NanoOWL, listening tilt) into the mux. Any real
        # commander (VR, GR00T, agent, servotool) outranks it, and it pauses its
        # NanoOWL polling while outranked. Set head_enabled:=false to keep the
        # head still, e.g. for data collection without VR driving the head.
        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='idle_behavior',
            name='idle_behavior_node',
            parameters=[{'head_enabled': True}],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True
        ),

        # VR teleop: serves the WebXR UI (HTTPS 8443, WebSocket 8442) and feeds
        # cmd/<subsystem>/vr into the mux. Passive until a headset/controller
        # connects; it claims a subsystem only while that subsystem is driven.
        Node(
            package='alfie_vr',
            namespace='alfie',
            executable='alfie_teleop_vr',
            name='alfie_teleop_vr_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True
        ),

        # GR00T inference server (see launch_groot_server above).
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('alfie_gr00t'), 'launch', 'groot_server.launch.py'])),
            condition=IfCondition(LaunchConfiguration('launch_groot_server')),
        ),

        # GR00T inference client (see launch_groot above).
        IncludeLaunchDescription(
            # FindPackageShare resolves only if the include runs, so bringup
            # still works when alfie_gr00t isn't built and both GR00T args are false.
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('alfie_gr00t'), 'launch', 'groot_inference.launch.py'])),
            condition=IfCondition(LaunchConfiguration('launch_groot')),
        ),

        # GR00T episode recorder (on by default, see launch_recorder above).
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('alfie_gr00t'), 'launch', 'data_collection.launch.py'])),
            launch_arguments={'dataset': LaunchConfiguration('dataset')}.items(),
            condition=IfCondition(LaunchConfiguration('launch_recorder')),
        ),

        # GR00T episode manager (on by default, see launch_episode_manager above).
        # Opens the session the recorder writes into (empty = the newest); others,
        # and the datasets from before sessions, can be picked in the UI.
        Node(
            package='alfie_gr00t',
            namespace='alfie',
            executable='episode_manager',
            name='episode_manager',
            parameters=[{'dataset': LaunchConfiguration('dataset')}],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',
            sigkill_timeout='10',
            respawn=True,
            condition=IfCondition(LaunchConfiguration('launch_episode_manager')),
        ),

        Node(
            package='alfie_bringup',
            namespace='alfie',
            executable='jetson_stats',
            name='jetson_stats_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        # TTS: Libra TTS on the GPU (alfie_tts); the node runs itself on the
        # ~/libra-tts venv's interpreter, where PyTorch and libra_tts live.
        Node(
            package='alfie_tts',
            namespace='alfie',
            executable='alfietts',
            name='tts_node',
            # Sam a little quicker and younger for a small robot (sox tempo + pitch)
            parameters=[{'libra_voice': LaunchConfiguration('tts_voice'),
                         'libra_tempo': 1.10, 'libra_pitch': 0.5}],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        Node(
            package='alfie_mic',
            namespace='alfie',
            executable='audio_publisher',
            name='audio_publisher_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        Node(
            package='alfie_mic',
            namespace='alfie',
            executable='respeaker_control',
            name='respeaker_control_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        Node(
            package='alfie_mic',
            namespace='alfie',
            executable='led_behavior',
            name='led_behavior_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        Node(
            package='alfie_asr',
            namespace='alfie',
            executable='parakeet_asr_node',
            condition=IfCondition(LaunchConfiguration('launch_agent')),
            name='asr_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        Node(
            package='alfie_wakeword',
            namespace='alfie',
            executable='wakeword_node',
            condition=IfCondition(LaunchConfiguration('launch_agent')),
            name='wakeword_node',
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),

        Node(
            package='alfie_llm',
            namespace='alfie',
            executable='mlc_llm_serve_node',
            condition=IfCondition(LaunchConfiguration('launch_agent')),
            name='mlc_llm_node',
            # Prefix-cache settings: a turn continues the previous turn's cached
            # sequence (by fork, so a barge-in does not destroy it). Pairs with
            # the agent's faithful_history / warm_episode; set all four together.
            parameters=[{'prefix_cache_recycling_seqs': 1,
                         'fork_recycled': True}],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True,
            # The node now exits when the server dies or hangs (see its _fail()),
            # so respawn is live for the LLM. Delay it: a broken model/lib config
            # fails only AFTER an ~18 GB load, and back-to-back reloads thrash the
            # GPU instead of leaving the log readable.
            respawn_delay=10.0
        ),

        Node(
            package='alfie_agent',
            namespace='alfie',
            executable='agent_node',
            condition=IfCondition(LaunchConfiguration('launch_agent')),
            name='agent_node',
            # Whose facts a first-person question ("what's my...") loads.
            parameters=[{'primary_user': 'Alan',
                         'faithful_history': True,
                         'warm_episode': True}],
            output='screen',
            emulate_tty=True,
            sigterm_timeout='5',  # Wait 5 seconds for graceful shutdown
            sigkill_timeout='10',  # Force kill after 10 seconds
            respawn=True
        ),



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

        # Stereo depth (see launch_depth above). Not a package dependency:
        # alfie_depth depends on alfie_bringup, so it is started by name.
        ExecuteProcess(
            cmd=['ros2', 'run', 'alfie_depth', 'depth'],
            name='depth',
            output='screen',
            sigterm_timeout='15',   # the supervisor stops the pipeline cleanly
            sigkill_timeout='20',
            condition=IfCondition(LaunchConfiguration('launch_depth')),
        ),

        # Localization + Nav2 (see launch_nav above); also started by name.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('alfie_nav'), 'launch', 'nav.launch.py'])),
            launch_arguments={'map': LaunchConfiguration('nav_map'),
                              'mode': 'localization'}.items(),
            condition=IfCondition(LaunchConfiguration('launch_nav')),
        ),

        # ------------------------------------------------------------------
        # Navigation foundations (Phase 0) — TF tree, clean IMU, calibrated
        # stereo. Feeds cuVSLAM/ESS/nvblox/Nav2 later. The camera node above is
        # unchanged; the metric stereo path is built from its wide streams here.
        # ------------------------------------------------------------------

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

        # base_footprint (the URDF root), stereo_camera_link, the optical frames
        # and imu_link all come from the URDF via robot_state_publisher. Don't
        # publish them here: a second publisher gives a frame two parents.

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

    ])