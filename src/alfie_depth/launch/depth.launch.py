#!/usr/bin/env python3
"""
Stereo depth + occupancy mapping (Isaac ROS 4.6 ESS + nvblox).

    stereo_camera/{left,right}_full (JPEG, 800x582 @ 30 fps)      stream:=full (default)
    stereo_camera/{left,right}_wide (JPEG, 352x256 @ 30 fps)      stream:=wide
      -> stereo_decode   (pair, throttle to rate_hz, decode, calibrated CameraInfo)
      -> RectifyNode x2  (GPU)
      -> ESS             (format -> resize -> normalize -> TensorRT -> decoder)
                         full: ESS at 960x576; wide: light ESS at 480x288
                         model:=fast_foundationstereo: C-Fast-FoundationStereo at
                         960x576 instead, full stream only, no confidence output
      -> DisparityToDepth (depth_raw)
      -> depth_filter    (edge filter -> depth; + motion gate -> depth_mapped)
      -> nvblox          (depth_mapped; TSDF in odom -> floor-plan grid on /alfie/depth/occupancy_grid)

Everything lives under /alfie/depth. Layers on top of the running bringup, which
provides the camera streams, odom -> base_footprint and the robot TF (/alfie/tf).

    ros2 run alfie_depth depth                 # supervised: restarts after a crash or a stall
    ros2 launch alfie_depth depth.launch.py    # one run; ends if the container dies
    ros2 launch alfie_depth depth.launch.py stream:=wide      # the 352x256 GR00T stream
    ros2 launch alfie_depth depth.launch.py allow_uncalibrated:=true   # smoke test
    ros2 launch alfie_depth depth.launch.py model:=fast_foundationstereo   # see MODELS

A container crash dumps core (apport: every core in /var/lib/apport/coredump,
a report in /var/crash only while no earlier one of the same program is
there) and ends the launch; the `depth` supervisor starts it again (~20 s to depth, the nvblox map restarts). It also
restarts a launch that is up without producing depth while camera frames
arrive (supervise.py).

Why full: depth error grows as z^2 / (f * baseline) per pixel of disparity error.
On the 352-wide stream (f ~ 130 px, 6 cm baseline) 2 m is only ~4 px of disparity,
and the floor measured 0.2 m high there (2026-12-05); the full eyes have 2.3x the
focal length in pixels. Each stream has its own calibration YAMLs (left_full.yaml /
left.yaml in alfie_bringup/config/stereo_calibration).

The resize to the model size does not keep the image aspect; ResizeNode scales fx and
fy separately so the depth stays metric, the network just sees a slightly stretched
image. The GR00T server shares the GPU: keep rate_hz modest and check its RTT.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode, ParameterValue

NS = '/alfie/depth'
ESS_DIR = os.path.expanduser(
    '~/isaac_ros/isaac_ros_assets/models/dnn_stereo_disparity/'
    'dnn_stereo_disparity_v4.1.0_onnx_trt10.16')
FFS_DIR = os.path.expanduser('~/isaac_ros/isaac_ros_assets/models/fast_foundationstereo')
TF_REMAPS = [('/tf', '/alfie/tf'), ('/tf_static', '/alfie/tf_static')]

# stream: camera image size, ESS model, model input size, calibration YAML suffix
STREAMS = {
    'full': {'image': (800, 582), 'model': 'ess', 'model_size': (960, 576), 'yaml': '_full'},
    'wide': {'image': (352, 256), 'model': 'light_ess', 'model_size': (480, 288), 'yaml': ''},
}

# The stereo network. ESS: its file depends on the stream (STREAMS 'model'),
# emits disparity + confidence and needs NVIDIA's plugin library.
# C-Fast-FoundationStereo (setup/install_fast_foundationstereo.sh; NVIDIA Open
# Model Agreement): one 960x576 engine built from the dynamic-size ONNX, ImageNet
# normalisation done by ImageNormalizeNode (not in the graph), disparity only, so
# there is no confidence threshold. Heavier than ESS; its rate_hz default is what
# it keeps up with on the Orin.
MODELS = {
    'ess': {
        'dir': ESS_DIR, 'plugin': 'plugins/aarch64/ess_plugins.so',
        'mean': [127.5, 127.5, 127.5], 'stddev': [127.5, 127.5, 127.5],
        'inputs': ['input_left', 'input_right'],
        'outputs': ['output_left', 'output_conf'],
        'rate_hz': 10.0,
    },
    'fast_foundationstereo': {
        'dir': FFS_DIR, 'plugin': None, 'file': 'fast_foundationstereo_576x960',
        # The engine is prebuilt at 960x576 from the dynamic-size ONNX; the
        # TensorRT node only reads the ONNX if the engine is missing.
        'onnx': 'c_fast_foundationstereo_bp2_dynhw.onnx',
        'mean': [123.675, 116.28, 103.53], 'stddev': [58.395, 57.12, 57.375],
        'inputs': ['left_image', 'right_image'],
        'outputs': ['disparity'],
        'rate_hz': 2.0,
        'streams': ('full',),
    },
}

# Isaac ROS 4.x nodes each preallocate an output pool, by default 40 blocks of
# 9.2 MB (a 1920x1200 RGBA frame): 369 MB per node, ~3 GB for this pipeline
# (measured 2026-12-05). Size each block to what the node really emits.
# HELD: outputs that nvblox, the point cloud and rtabmap keep while they
# integrate (the resized colour image, the depth). 10 blocks for everything ran
# out on the live cameras within 27 s ("CUDAMemoryPool exhausted", the container
# aborts), so those keep NVIDIA's 40. PASSED: tensors the next node consumes
# right away; at 960x576 a 40-block tensor pool is 330 MB, so they get fewer.
HELD_BLOCKS = 40
PASSED_BLOCKS = 12


def pool(nbytes, blocks):
    """Pool parameters for a node whose largest output is ``nbytes``."""
    return {'memory_pool_block_size': int(nbytes * 1.25),
            'memory_pool_num_blocks': blocks}


def frame_bytes(model_size):
    w, h = model_size
    return {'rgb': w * h * 3,              # resized rgb8 image
            'tensor': w * h * 3 * 4,       # float32 CHW tensor
            'depth': w * h * 4}            # float32 depth / disparity


def ess_side(side, image, model_size, net):
    """Format -> resize -> normalize -> tensor -> planar -> reshape for one eye."""
    (img_w, img_h), (mw, mh) = image, model_size
    b = frame_bytes(model_size)

    def node(name, package, plugin, parameters, remappings):
        return ComposableNode(name=f'{side}_{name}', namespace=NS, package=package,
                              plugin=plugin, parameters=[parameters], remappings=remappings)

    return [
        node('format', 'isaac_ros_image_proc',
             'nvidia::isaac_ros::image_proc::ImageFormatConverterNode',
             {'image_width': img_w, 'image_height': img_h, 'encoding_desired': 'rgb8'},
             [('image_raw', f'{side}/image_rect'), ('image', f'{side}/image_rgb')]),
        node('resize', 'isaac_ros_image_proc', 'nvidia::isaac_ros::image_proc::ResizeNode',
             {'output_width': mw, 'output_height': mh, 'keep_aspect_ratio': False,
              **pool(b['rgb'], HELD_BLOCKS)},
             [('image', f'{side}/image_rgb'), ('camera_info', f'{side}/camera_info_rect'),
              ('resize/image', f'{side}/image_resize'),
              ('resize/camera_info', f'{side}/camera_info_resize')]),
        node('normalize', 'isaac_ros_image_proc',
             'nvidia::isaac_ros::image_proc::ImageNormalizeNode',
             {'mean': net['mean'], 'stddev': net['stddev'],
              **pool(b['tensor'], PASSED_BLOCKS)},
             [('image', f'{side}/image_resize'), ('normalized_image', f'{side}/image_normalize')]),
        node('tensor', 'isaac_ros_tensor_proc',
             'nvidia::isaac_ros::dnn_inference::ImageToTensorNode',
             {'scale': False, 'tensor_name': f'{side}_image', **pool(b['tensor'], PASSED_BLOCKS)},
             [('image', f'{side}/image_normalize'), ('tensor', f'{side}/tensor')]),
        node('planar', 'isaac_ros_tensor_proc',
             'nvidia::isaac_ros::dnn_inference::InterleavedToPlanarNode',
             {'input_tensor_shape': [mh, mw, 3], 'output_tensor_name': f'{side}_image',
              **pool(b['tensor'], PASSED_BLOCKS)},
             [('interleaved_tensor', f'{side}/tensor'), ('planar_tensor', f'{side}/tensor_planar')]),
        node('reshape', 'isaac_ros_tensor_proc', 'nvidia::isaac_ros::dnn_inference::ReshapeNode',
             {'output_tensor_name': f'{side}_image',
              'input_tensor_shape': [3, mh, mw],
              'output_tensor_shape': [1, 3, mh, mw], **pool(b['tensor'], PASSED_BLOCKS)},
             [('tensor', f'{side}/tensor_planar'), ('reshaped_tensor', f'{side}/tensor_reshape')]),
    ]


def build(context):
    stream = LaunchConfiguration('stream').perform(context)
    if stream not in STREAMS:
        raise RuntimeError(f"stream must be one of {sorted(STREAMS)}, not {stream!r}")
    cfg = STREAMS[stream]
    model = LaunchConfiguration('model').perform(context)
    if model not in MODELS:
        raise RuntimeError(f"model must be one of {sorted(MODELS)}, not {model!r}")
    net = MODELS[model]
    if stream not in net.get('streams', STREAMS):
        raise RuntimeError(f'{model} runs on the {"/".join(net["streams"])} stream only')
    model_file = os.path.join(net['dir'], net.get('file', cfg['model']))
    image, model_size = cfg['image'], cfg['model_size']
    b = frame_bytes(model_size)

    calib_dir = os.path.join(
        get_package_share_directory('alfie_bringup'), 'config', 'stereo_calibration')
    nvblox_config = os.path.join(
        get_package_share_directory('alfie_depth'), 'config', 'nvblox.yaml')

    rate_hz = LaunchConfiguration('rate_hz').perform(context) or str(net['rate_hz'])
    allow_uncalibrated = LaunchConfiguration('allow_uncalibrated')
    threshold = LaunchConfiguration('threshold')
    use_nvblox = LaunchConfiguration('use_nvblox')
    use_points = LaunchConfiguration('use_points')
    points_leaf = ParameterValue(LaunchConfiguration('points_leaf_m'), value_type=float)

    stereo_decode = Node(
        package='alfie_depth', executable='stereo_decode', name='stereo_decode',
        namespace=NS, output='screen', emulate_tty=True,
        parameters=[{
            'left_topic': f'/alfie/stereo_camera/left_{stream}/image_raw/compressed',
            'right_topic': f'/alfie/stereo_camera/right_{stream}/image_raw/compressed',
            'left_yaml': os.path.join(calib_dir, f"left{cfg['yaml']}.yaml"),
            'right_yaml': os.path.join(calib_dir, f"right{cfg['yaml']}.yaml"),
            'rate_hz': float(rate_hz),
            'allow_uncalibrated': allow_uncalibrated,
            'stamp_offset_s': ParameterValue(LaunchConfiguration('stamp_offset_s'),
                                             value_type=float),
        }],
    )

    depth_filter = Node(
        package='alfie_depth', executable='depth_filter', name='depth_filter',
        namespace=NS, output='screen', emulate_tty=True, remappings=TF_REMAPS,
        parameters=[{
            'edge_filter': ParameterValue(LaunchConfiguration('edge_filter'), value_type=bool),
            'edge_rel': ParameterValue(LaunchConfiguration('edge_rel'), value_type=float),
            'motion_gate': ParameterValue(LaunchConfiguration('motion_gate'), value_type=bool),
            'max_map_rate': ParameterValue(LaunchConfiguration('max_map_rate'),
                                           value_type=float),
        }],
    )

    rectify = [
        ComposableNode(
            name=f'rectify_{side}', namespace=NS, package='isaac_ros_image_proc',
            plugin='nvidia::isaac_ros::image_proc::RectifyNode',
            parameters=[{'output_width': image[0], 'output_height': image[1]}],
            remappings=[('image_raw', f'{side}/image_raw'),
                        ('camera_info', f'{side}/camera_info'),
                        ('image_rect', f'{side}/image_rect'),
                        ('camera_info_rect', f'{side}/camera_info_rect')])
        for side in ('left', 'right')
    ]

    if model == 'ess':
        decoder = {'disparity_tensor_name': 'output_left',
                   'confidence_tensor_name': 'output_conf',
                   'confidence_threshold': threshold}
    else:
        decoder = {'disparity_tensor_name': 'disparity'}
    trt_plugin = ({'custom_plugin_lib': os.path.join(net['dir'], net['plugin'])}
                  if net['plugin'] else {})

    ess = ess_side('left', image, model_size, net) + ess_side('right', image, model_size, net) + [
        ComposableNode(
            name='tensor_pair_sync', namespace=NS, package='isaac_ros_tensor_proc',
            plugin='nvidia::isaac_ros::dnn_inference::TensorPairSyncNode',
            parameters=[{'input_tensor1_name': 'left_image',
                         'input_tensor2_name': 'right_image',
                         'output_tensor1_name': net['inputs'][0],
                         'output_tensor2_name': net['inputs'][1],
                         **pool(2 * b['tensor'], PASSED_BLOCKS)}],
            remappings=[('tensor1', 'left/tensor_reshape'),
                        ('tensor2', 'right/tensor_reshape')]),
        ComposableNode(
            name='tensor_rt', namespace=NS, package='isaac_ros_tensor_rt',
            plugin='nvidia::isaac_ros::dnn_inference::TensorRTNode',
            parameters=[{
                'model_file_path': (os.path.join(net['dir'], net['onnx']) if 'onnx' in net
                                    else f'{model_file}.onnx'),
                'engine_file_path': f'{model_file}.engine',
                **trt_plugin,
                'input_tensor_names': net['inputs'],
                'input_binding_names': net['inputs'],
                'output_tensor_names': net['outputs'],
                'output_binding_names': net['outputs'],
                'force_engine_update': False,
                # Output: disparity (+ confidence for ESS), one float32 plane each.
                **pool(2 * b['depth'], PASSED_BLOCKS),
                'verbose': False,
            }]),
        ComposableNode(
            name='dnn_stereo_decoder', namespace=NS, package='isaac_ros_dnn_stereo_decoder',
            plugin='nvidia::isaac_ros::dnn_stereo_depth::DNNStereoDecoderNode',
            parameters=[{**decoder,
                         'min_disparity': 0.0,
                         'max_disparity': 10000.0,
                         'cache_camera_info': True}],
            remappings=[('right/camera_info', 'right/camera_info_resize')]),
        ComposableNode(
            name='disparity_to_depth', namespace=NS, package='isaac_ros_stereo_image_proc',
            plugin='nvidia::isaac_ros::stereo_image_proc::DisparityToDepthNode',
            parameters=[pool(b['depth'], HELD_BLOCKS)],
            remappings=[('depth', 'depth_raw')]),
    ]

    # Live colored cloud of the current stereo frame (Foxglove/RViz).
    # PointCloudNode emits an organized cloud (NaN for every low-confidence
    # pixel). The VoxelGrid drops the NaNs and anything past the trusted range
    # and keeps one point per points_leaf_m cube, publishing `points`. Without the
    # downsampling the 480x288 cloud was 1.8 MB x 10 Hz = 18 MB/s, which backed up
    # the Foxglove websocket until every panel, the camera feeds included, ran
    # seconds behind (2026-12-05). The full-resolution depth fills ~4x the 3 cm
    # cubes (4.5 MB/s over WiFi, stutter again), hence 5 cm by default.
    # View `points`, not `points_organized`.
    points = LoadComposableNodes(
        target_container=f'{NS}/depth_container',
        condition=IfCondition(use_points),
        composable_node_descriptions=[
            ComposableNode(
                name='point_cloud', namespace=NS, package='isaac_ros_stereo_image_proc',
                plugin='nvidia::isaac_ros::stereo_image_proc::PointCloudNode',
                parameters=[{'use_color': True, 'unit_scaling': 1.0,
                             'memory_pool_block_size': b['depth'] * 4}],
                remappings=[('left/image_rect_color', 'left/image_resize'),
                            ('left/camera_info', 'left/camera_info_resize'),
                            ('right/camera_info', 'right/camera_info_resize'),
                            ('points2', 'points_organized')]),
            ComposableNode(
                name='points_filter', namespace=NS, package='pcl_ros',
                plugin='pcl_ros::VoxelGrid',
                parameters=[{'filter_field_name': 'z',  # optical frame: z = range
                             'filter_limit_min': 0.1,
                             'filter_limit_max': 3.0,
                             'leaf_size': points_leaf}],
                remappings=[('input', 'points_organized'), ('output', 'points')]),
        ],
    )

    # TF remaps on the container process, not the component: nvblox's
    # TransformListener spins its own internal node, which ignores per-component
    # remappings and would listen on the bare /tf.
    container = ComposableNodeContainer(
        name='depth_container', namespace=NS, package='rclcpp_components',
        executable='component_container_mt', output='screen',
        remappings=TF_REMAPS,
        # First in line for the OOM killer. On 2026-12-05 the container (9.5 GB
        # RSS) pushed the full stack past 64 GB and the kernel killed the LLM
        # server instead (the largest process), whose respawn then OOM'd again
        # every minute until a reboot. Losing the depth map is the cheap failure.
        # prlimit: keep a core dump (apport, /var/crash) if it crashes. On
        # 2026-12-05 it died once of heap corruption after 22 min live
        # ("malloc_consolidate(): unaligned fastbin chunk detected"); a 30 min
        # replay of recorded frames did not reproduce it.
        prefix='prlimit --core=unlimited choom -n 1000 --',
        composable_node_descriptions=rectify + ess,
    )

    nvblox = LoadComposableNodes(
        target_container=f'{NS}/depth_container',
        condition=IfCondition(use_nvblox),
        composable_node_descriptions=[ComposableNode(
            name='nvblox_node', namespace=NS, package='nvblox_ros',
            plugin='nvblox::NvbloxNode',
            parameters=[nvblox_config],
            remappings=[
                # Edge-filtered and without the frames taken mid-turn (depth_filter)
                ('camera_0/depth/image', 'depth_mapped'),
                ('camera_0/depth/camera_info', 'left/camera_info_resize'),
                ('camera_0/color/image', 'left/image_resize'),
                ('camera_0/color/camera_info', 'left/camera_info_resize'),
                # The floor-plan grid for navigation (nav_msgs/OccupancyGrid, odom)
                ('~/static_occupancy_grid', f'{NS}/occupancy_grid'),
            ])],
    )

    # If the container dies, end the whole launch, so a supervisor (the
    # `depth` executable) starts it again from scratch. launch_ros respawn
    # brings the container back empty: the components are not reloaded.
    on_container_exit = RegisterEventHandler(OnProcessExit(
        target_action=container,
        on_exit=[LogInfo(msg='depth container exited; shutting the depth launch down'),
                 EmitEvent(event=Shutdown(reason='depth container exited'))]))

    return [LogInfo(msg=f"depth: {stream} stream {image[0]}x{image[1]} -> "
                        f"{os.path.basename(model_file)} {model_size[0]}x{model_size[1]} "
                        f"at {rate_hz} Hz"),
            stereo_decode, depth_filter, container, points, nvblox, on_container_exit]


def generate_launch_description():
    args = [
        DeclareLaunchArgument('stream', default_value='full',
                              description='full: 800x582 eyes + ESS 960x576 (default); '
                                          'wide: 352x256 GR00T stream + light ESS 480x288'),
        DeclareLaunchArgument('model', default_value='ess',
                              description='Stereo network: ess (default) or '
                                          'fast_foundationstereo (full stream only).'),
        DeclareLaunchArgument('rate_hz', default_value='',
                              description='Stereo pairs per second into the network/nvblox '
                                          '(default: the model\'s, ESS 10, Fast-FoundationStereo 2).'),
        DeclareLaunchArgument('allow_uncalibrated', default_value='false',
                              description='Fabricate CameraInfo when the calibration '
                                          'YAMLs are missing (NOT metric).'),
        DeclareLaunchArgument('threshold', default_value='0.4',
                              description='ESS confidence threshold; below -> invalid.'),
        DeclareLaunchArgument('stamp_offset_s', default_value='0.02',
                              description='Stamp depth this much earlier than the camera '
                                          'stamps it (camera latency vs joint states).'),
        DeclareLaunchArgument('edge_filter', default_value='true',
                              description='Drop depth pixels on depth jumps.'),
        DeclareLaunchArgument('edge_rel', default_value='0.05',
                              description='Edge filter: max depth change to a neighbour '
                                          'pixel, as a fraction of the depth.'),
        DeclareLaunchArgument('motion_gate', default_value='true',
                              description='Keep frames taken while turning out of nvblox.'),
        DeclareLaunchArgument('max_map_rate', default_value='0.6',
                              description='Motion gate: camera rotation rate (rad/s) above '
                                          'which a frame is not mapped.'),
        DeclareLaunchArgument('use_nvblox', default_value='true'),
        DeclareLaunchArgument('use_points', default_value='true',
                              description='Publish the live colored point cloud.'),
        DeclareLaunchArgument('points_leaf_m', default_value='0.05',
                              description='Point cloud voxel size (m); smaller = '
                                          'denser and more bandwidth.'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=build)])
