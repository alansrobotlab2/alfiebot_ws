#!/usr/bin/env python3
"""
Stereo depth + occupancy mapping (C-Fast-FoundationStereo or Isaac ROS 4.6 ESS + nvblox).

    stereo_camera/{left,right}_full (JPEG, 800x582 @ 30 fps)      stream:=full (default)
    stereo_camera/{left,right}_wide (JPEG, 352x256 @ 30 fps)      stream:=wide
      -> stereo_decode   (pair, throttle to rate_hz, or groot_rate_hz during a GR00T
                          run; decode; calibrated CameraInfo)
      -> RectifyNode x2  (GPU)
      -> stereo network  (format -> resize -> normalize -> TensorRT -> decoder)
                         model:=fast_foundationstereo_gated (default): C-Fast-FoundationStereo
                         at 480x288 plus light ESS on the same resized pair (depth_raw_ess),
                         full stream only; depth_filter keeps Fast-FS where ESS agrees;
                         model:=fast_foundationstereo: Fast-FS alone, no confidence output;
                         model:=ess: ESS at 960x576 (full) or light ESS at 480x288 (wide)
      -> DisparityToDepth (depth_raw)
      -> depth_filter    (ESS gate or dark, edge, self filters -> depth, points; + motion gate
                          -> depth_mapped)
      -> nvblox          (depth_mapped; TSDF in odom -> floor-plan grid on /alfie/depth/occupancy_grid)

Everything lives under /alfie/depth. Layers on top of the running bringup, which
provides the camera streams, odom -> base_footprint and the robot TF (/alfie/tf).

    ros2 run alfie_depth depth                 # supervised: restarts after a crash or a stall
    ros2 launch alfie_depth depth.launch.py    # one run; ends if the container dies
    ros2 launch alfie_depth depth.launch.py stream:=wide      # the 352x256 GR00T stream
    ros2 launch alfie_depth depth.launch.py allow_uncalibrated:=true   # smoke test
    ros2 launch alfie_depth depth.launch.py model:=ess    # the old network; see MODELS

A container crash dumps core (apport: every core in /var/lib/apport/coredump,
a report in /var/crash only while no earlier one of the same program is
there) and ends the launch; the `depth` supervisor starts it again (~10-20 s to depth, the nvblox map restarts). It also
restarts a launch that is up without producing depth while camera frames
arrive (supervise.py).

Why full: depth error grows as z^2 / (f * baseline) per pixel of disparity error.
On the 352-wide stream (f ~ 130 px, 6 cm baseline) 2 m is only ~4 px of disparity,
and the floor measured 0.2 m high there (2026-12-05); the full eyes have 2.3x the
focal length in pixels. Each stream has its own calibration YAMLs (left_full.yaml /
left.yaml in alfie_bringup/config/stereo_calibration).

The resize to the model size does not keep the image aspect; ResizeNode scales fx and
fy separately so the depth stays metric, the network just sees a slightly stretched
image. The GR00T server shares the GPU: keep rate_hz modest and check its RTT
(alfie_bringup groot_busy.py has the measurements).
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
# Model Agreement): engines built from the dynamic-size ONNX at a fixed size
# ('model_size' overrides the stream's), ImageNet normalisation done by
# ImageNormalizeNode (not in the graph), disparity only, so there is no
# confidence threshold. Its rate_hz default is what it keeps up with on the Orin.
# Measured on the same 30 recorded pairs (2026-12-11; per-pixel std over 30
# frames at 1-1.5 / 1.5-2 / 2-3 m): ESS 960x576 2.9 / 6.6 / 11.3 cm, floor RMS
# 1.5 cm; Fast-FS 480x288 1.4 / 2.1 / 6.4 cm, floor RMS 0.3 cm, 61 ms a pair
# with the GPU to itself; Fast-FS 960x576 0.7 / 1.3 / 6.7 cm but 225 ms a pair,
# and it failed on a far hallway at this source resolution. Again on 6 head poses
# at dusk (2026-12-16, current camera mode and calibration): ESS 2.4 / 4.8 / 6.3 cm,
# 11 ms; Fast-FS 480x288 0.9 / 1.9 / 2.3 cm, 70 ms; Fast-FS 960x576 collapsed the
# far hallway again. But in the darkest view Fast-FS turned the whole image into a
# surface ~75 cm above the floor, and 21 % of the open floor reached nvblox's
# obstacle slice past the dark filter; ESS left it empty. Hence the gated default.
MODELS = {
    'ess': {
        'dir': ESS_DIR, 'plugin': 'plugins/aarch64/ess_plugins.so',
        'mean': [127.5, 127.5, 127.5], 'stddev': [127.5, 127.5, 127.5],
        'inputs': ['input_left', 'input_right'],
        'outputs': ['output_left', 'output_conf'],
        'rate_hz': 10.0,
        # Unchanged during GR00T runs; it adds ~40 ms to a GR00T round trip
        # (131 -> 170 ms median). groot_rate_hz:=0.1 would take that back.
        'groot_rate_hz': 0.0,
    },
    'fast_foundationstereo': {
        'dir': FFS_DIR, 'plugin': None, 'file': 'fast_foundationstereo_288x480',
        'model_size': (480, 288),
        # The engine is prebuilt from the dynamic-size ONNX at this size; the
        # TensorRT node only reads the ONNX if the engine is missing.
        'onnx': 'c_fast_foundationstereo_bp2_dynhw.onnx',
        'mean': [123.675, 116.28, 103.53], 'stddev': [58.395, 57.12, 57.375],
        'inputs': ['left_image', 'right_image'],
        'outputs': ['disparity'],
        'rate_hz': 8.0,
        # A frame every 10 s while GR00T drives: at even 1 Hz one GR00T request
        # in five overlapped a frame and came back ~100 ms late (groot_busy.py).
        'groot_rate_hz': 0.1,
        'streams': ('full',),
    },
}
MODELS['fast_foundationstereo_960'] = {
    **MODELS['fast_foundationstereo'],
    'file': 'fast_foundationstereo_576x960', 'model_size': (960, 576), 'rate_hz': 2.0}
# Fast-FS gated by ESS (depth_filter ess_gate): both networks on the same
# rectified pair; a Fast-FS pixel is kept only where ESS is confident and agrees
# within ess_gate_rel. Fast-FS invents surfaces in the dark and ESS leaves them
# empty: offline 2026-12-16, in the darkest of 6 views Fast-FS put 21 % of the
# open floor into nvblox's obstacle slice after the dark filter, gated 0 %.
# Live 2026-12-16, a strip of floor known to be clear: Fast-FS alone put
# obstacle-height points there in 41-97 % of frames in a dark corner, gated in
# 1 of 271. The cost: in that corner the gate also emptied real shelf edges and
# a bin lid ESS could not confirm (unknown, not occupied). README, "Models".
# No dark filter: it only dropped pixels ESS had confirmed (depth_filter_node.py).
# 5 Hz: at 8, with the full ESS, the two networks backed up the container after a
# few minutes (latency 0.4-0.8 s, a third of the frames without their ESS depth).
MODELS['fast_foundationstereo_gated'] = {
    **MODELS['fast_foundationstereo'], 'gated': True, 'dark_filter': False, 'rate_hz': 5.0}

# The ESS that gates Fast-FS (gate_model): engine file, input size. Light ESS
# takes Fast-FS's own resized pair, so it needs no resize of its own. Offline on
# the same 6 views without the dark filter, light against full ESS: 66 against
# 61 % of pixels kept, 61 against 51 % of the real obstacles, 0.18 against 0.11 %
# of the open floor in the obstacle slice (Fast-FS alone 3.8 %); 3.5 against
# 9.7 ms, and its 480x288 pools are a quarter of the size.
GATES = {'light_ess': (480, 288), 'ess': (960, 576)}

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


def eye_chain(side, image, model_size, net, tag='', resize=True):
    """Format -> resize -> normalize -> tensor -> planar -> reshape for one eye.
    ``tag``: a second network on the same eye (the ESS gate) gets its own node
    and topic names (``left/ess/tensor``) and shares the format node. Without
    ``resize`` it takes the first network's resized image too; with it, its own
    (``left/ess/image_resize``), which nvblox does not hold."""
    (img_w, img_h), (mw, mh) = image, model_size
    b = frame_bytes(model_size)
    t = f'{tag}/' if tag else ''
    r = t if resize else ''

    def node(name, package, plugin, parameters, remappings):
        return ComposableNode(name=f'{side}_{tag}{"_" if tag else ""}{name}', namespace=NS,
                              package=package, plugin=plugin, parameters=[parameters],
                              remappings=remappings)

    head = [] if tag else [
        node('format', 'isaac_ros_image_proc',
             'nvidia::isaac_ros::image_proc::ImageFormatConverterNode',
             {'image_width': img_w, 'image_height': img_h, 'encoding_desired': 'rgb8'},
             [('image_raw', f'{side}/image_rect'), ('image', f'{side}/image_rgb')])]
    if resize:
        head.append(node(
            'resize', 'isaac_ros_image_proc', 'nvidia::isaac_ros::image_proc::ResizeNode',
            {'output_width': mw, 'output_height': mh, 'keep_aspect_ratio': False,
             **pool(b['rgb'], PASSED_BLOCKS if tag else HELD_BLOCKS)},
            [('image', f'{side}/image_rgb'), ('camera_info', f'{side}/camera_info_rect'),
             ('resize/image', f'{side}/{r}image_resize'),
             ('resize/camera_info', f'{side}/{r}camera_info_resize')]))
    return head + [
        node('normalize', 'isaac_ros_image_proc',
             'nvidia::isaac_ros::image_proc::ImageNormalizeNode',
             {'mean': net['mean'], 'stddev': net['stddev'],
              **pool(b['tensor'], PASSED_BLOCKS)},
             [('image', f'{side}/{r}image_resize'),
              ('normalized_image', f'{side}/{t}image_normalize')]),
        node('tensor', 'isaac_ros_tensor_proc',
             'nvidia::isaac_ros::dnn_inference::ImageToTensorNode',
             {'scale': False, 'tensor_name': f'{side}_image', **pool(b['tensor'], PASSED_BLOCKS)},
             [('image', f'{side}/{t}image_normalize'), ('tensor', f'{side}/{t}tensor')]),
        node('planar', 'isaac_ros_tensor_proc',
             'nvidia::isaac_ros::dnn_inference::InterleavedToPlanarNode',
             {'input_tensor_shape': [mh, mw, 3], 'output_tensor_name': f'{side}_image',
              **pool(b['tensor'], PASSED_BLOCKS)},
             [('interleaved_tensor', f'{side}/{t}tensor'),
              ('planar_tensor', f'{side}/{t}tensor_planar')]),
        node('reshape', 'isaac_ros_tensor_proc', 'nvidia::isaac_ros::dnn_inference::ReshapeNode',
             {'output_tensor_name': f'{side}_image',
              'input_tensor_shape': [3, mh, mw],
              'output_tensor_shape': [1, 3, mh, mw], **pool(b['tensor'], PASSED_BLOCKS)},
             [('tensor', f'{side}/{t}tensor_planar'),
              ('reshaped_tensor', f'{side}/{t}tensor_reshape')]),
    ]


def shared_images(model_size, gate_size=None):
    """The images that two nodes of the container read: the resized left one
    (normalize, nvblox), and what the gate's network takes from the first.

    Each needs a reader outside the container (depth_filter ``shared_images``),
    or the container can crash. The first reader of a GPU image creates its read
    state (NitrosBuffer::get_read_handle, Isaac ROS 4.6) without a lock, and two
    at once free it under each other: on 2026-12-16 both networks' normalize
    nodes did, on a right image, in the middle of a drive. For a subscriber in
    another process the publisher reads the image itself, before it hands it to
    the nodes in here (rclcpp Publisher::publish), and the state is there. The
    left image always had such readers; the right one had none.

    A chain of its own for the gate, from image_raw on, shares nothing but costs
    more: at 5 Hz with the GPU under 60 % it got 94 % of the pairs through at
    0.23-0.39 s (2 samples of 40-45 s), sharing 97-100 % at 0.15-0.18 s (9).
    Either way a GPU kept near 90 % by something else loses about a tenth of the
    pairs, at ~0.5 s (2026-12-16)."""
    shared = ['left/image_resize']
    if gate_size is not None:
        stage = 'image_resize' if gate_size == model_size else 'image_rgb'
        shared += [f'{side}/{stage}' for side in ('left', 'right')]
    return sorted(set(shared))


def stereo_net(net, model_file, image, model_size, threshold, tag='', resize=True):
    """Both eyes' preprocessing, the TensorRT network, the decoder and
    DisparityToDepth, publishing ``depth_raw`` (``depth_raw_<tag>`` for a
    tagged second network, whose chain topics all live under ``<tag>/``).
    ``resize``: see ``eye_chain``."""
    b = frame_bytes(model_size)
    t = f'{tag}/' if tag else ''
    r = t if resize else ''
    sfx = f'_{tag}' if tag else ''
    # The chain's own topics (the nodes' defaults): sync -> tensor_pub -> TensorRT
    # -> tensor_sub -> decoder -> disparity -> DisparityToDepth -> depth.
    chain = {k: f'{t}{k}' for k in ('tensor_pub', 'tensor_sub', 'disparity')}
    if 'output_conf' in net['outputs']:
        decoder = {'disparity_tensor_name': 'output_left',
                   'confidence_tensor_name': 'output_conf',
                   'confidence_threshold': threshold}
    else:
        decoder = {'disparity_tensor_name': 'disparity'}
    trt_plugin = ({'custom_plugin_lib': os.path.join(net['dir'], net['plugin'])}
                  if net['plugin'] else {})
    return (eye_chain('left', image, model_size, net, tag, resize)
            + eye_chain('right', image, model_size, net, tag, resize) + [
        ComposableNode(
            name=f'tensor_pair_sync{sfx}', namespace=NS, package='isaac_ros_tensor_proc',
            plugin='nvidia::isaac_ros::dnn_inference::TensorPairSyncNode',
            parameters=[{'input_tensor1_name': 'left_image',
                         'input_tensor2_name': 'right_image',
                         'output_tensor1_name': net['inputs'][0],
                         'output_tensor2_name': net['inputs'][1],
                         **pool(2 * b['tensor'], PASSED_BLOCKS)}],
            remappings=[('tensor1', f'left/{t}tensor_reshape'),
                        ('tensor2', f'right/{t}tensor_reshape'),
                        ('tensor_pub', chain['tensor_pub'])]),
        ComposableNode(
            name=f'tensor_rt{sfx}', namespace=NS, package='isaac_ros_tensor_rt',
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
            }],
            remappings=[('tensor_pub', chain['tensor_pub']),
                        ('tensor_sub', chain['tensor_sub'])]),
        ComposableNode(
            name=f'dnn_stereo_decoder{sfx}', namespace=NS,
            package='isaac_ros_dnn_stereo_decoder',
            plugin='nvidia::isaac_ros::dnn_stereo_depth::DNNStereoDecoderNode',
            parameters=[{**decoder,
                         'min_disparity': 0.0,
                         'max_disparity': 10000.0,
                         'cache_camera_info': True}],
            remappings=[('right/camera_info', f'right/{r}camera_info_resize'),
                        ('tensor_sub', chain['tensor_sub']),
                        ('disparity', chain['disparity'])]),
        # The gate's depth only goes to depth_filter (another process, copied
        # out at once), so it needs no held pool.
        ComposableNode(
            name=f'disparity_to_depth{sfx}', namespace=NS,
            package='isaac_ros_stereo_image_proc',
            plugin='nvidia::isaac_ros::stereo_image_proc::DisparityToDepthNode',
            parameters=[pool(b['depth'], PASSED_BLOCKS if tag else HELD_BLOCKS)],
            remappings=[('disparity', chain['disparity']), ('depth', f'depth_raw{sfx}')]),
    ])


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
    image, model_size = cfg['image'], net.get('model_size', cfg['model_size'])
    gated = net.get('gated', False)
    gate = LaunchConfiguration('gate_model').perform(context)
    if gate not in GATES:
        raise RuntimeError(f"gate_model must be one of {sorted(GATES)}, not {gate!r}")

    calib_dir = os.path.join(
        get_package_share_directory('alfie_bringup'), 'config', 'stereo_calibration')
    nvblox_config = os.path.join(
        get_package_share_directory('alfie_depth'), 'config', 'nvblox.yaml')

    rate_hz = LaunchConfiguration('rate_hz').perform(context) or str(net['rate_hz'])
    groot_rate_hz = (LaunchConfiguration('groot_rate_hz').perform(context)
                     or str(net['groot_rate_hz']))
    allow_uncalibrated = LaunchConfiguration('allow_uncalibrated')
    threshold = LaunchConfiguration('threshold')
    use_nvblox = LaunchConfiguration('use_nvblox')
    # The dark filter's default is the model's: off when ESS gates it.
    dark = LaunchConfiguration('dark_filter').perform(context).lower()
    dark = net.get('dark_filter', True) if dark == '' else dark in ('true', '1')
    param = lambda name, kind: ParameterValue(LaunchConfiguration(name),  # noqa: E731
                                              value_type=kind)

    stereo_decode = Node(
        package='alfie_depth', executable='stereo_decode', name='stereo_decode',
        namespace=NS, output='screen', emulate_tty=True,
        parameters=[{
            'left_topic': f'/alfie/stereo_camera/left_{stream}/image_raw/compressed',
            'right_topic': f'/alfie/stereo_camera/right_{stream}/image_raw/compressed',
            'left_yaml': os.path.join(calib_dir, f"left{cfg['yaml']}.yaml"),
            'right_yaml': os.path.join(calib_dir, f"right{cfg['yaml']}.yaml"),
            'rate_hz': float(rate_hz),
            'groot_rate_hz': float(groot_rate_hz),
            'allow_uncalibrated': allow_uncalibrated,
            'follow_gpu_mode': param('follow_gpu_mode', bool),
            'stamp_offset_s': ParameterValue(LaunchConfiguration('stamp_offset_s'),
                                             value_type=float),
        }],
    )

    depth_filter = Node(
        package='alfie_depth', executable='depth_filter', name='depth_filter',
        namespace=NS, output='screen', emulate_tty=True, remappings=TF_REMAPS,
        parameters=[{
            'ess_gate': gated,
            'shared_images': shared_images(model_size, GATES[gate] if gated else None),
            'ess_gate_rel': param('ess_gate_rel', float),
            'dark_filter': dark,
            'dark_below': param('dark_below', float),
            'dark_min_match': param('dark_min_match', float),
            'edge_filter': param('edge_filter', bool),
            'edge_rel': param('edge_rel', float),
            'motion_gate': param('motion_gate', bool),
            'max_map_rate': param('max_map_rate', float),
            # Live colored cloud of the current stereo frame (Foxglove/RViz),
            # from the filtered depth: one point per points_leaf_m cube, nothing
            # past the trusted range. The full 480x288 cloud was 1.8 MB x 10 Hz =
            # 18 MB/s, which backed up the Foxglove websocket until every panel,
            # the camera feeds included, ran seconds behind (2026-12-05); 3 cm
            # cubes on the full-resolution depth were still 4.5 MB/s over WiFi
            # (stutter again), hence 5 cm by default.
            'points': param('use_points', bool),
            'points_leaf_m': param('points_leaf_m', float),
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

    networks = stereo_net(net, model_file, image, model_size, threshold)
    if gated:
        networks += stereo_net(MODELS['ess'], os.path.join(ESS_DIR, gate), image, GATES[gate],
                               threshold, tag='ess', resize=GATES[gate] != model_size)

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
        # nvblox_ros ships its CUDA kernels for sm_75 only, so the driver
        # compiles them for the Orin's sm_87 at load and caches the result.
        # The shared cache (~/.nv/ComputeCache) was full (1.1 GB: torch,
        # TensorRT, MLC), the kernels kept being evicted, and every start spent
        # 59-86 s compiling with the whole container blocked behind it
        # (2026-12-11; 0.3 s when cached). Its own cache keeps them.
        additional_env={'CUDA_CACHE_PATH': os.path.expanduser('~/.nv/ComputeCache_depth'),
                        'CUDA_CACHE_MAXSIZE': str(2 * 1024 ** 3)},
        composable_node_descriptions=rectify + networks,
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
                        f"at {rate_hz} Hz"
                        + (f", gated by {gate} {GATES[gate][0]}x{GATES[gate][1]}" if gated else "")
                        + (f", {groot_rate_hz} Hz during GR00T runs"
                           if float(groot_rate_hz) > 0 else "")),
            stereo_decode, depth_filter, container, nvblox, on_container_exit]


def generate_launch_description():
    args = [
        DeclareLaunchArgument('stream', default_value='full',
                              description='full: 800x582 eyes + ESS 960x576 (default); '
                                          'wide: 352x256 GR00T stream + light ESS 480x288'),
        # Fast-FS (2026-12-11): 2-3x less depth noise than ESS, and with ESS the
        # floor came out rolled 5-6 deg and 2-5 cm high in TF; with Fast-FS
        # within ~1.3 deg and 2 cm. Gated by ESS by default (2026-12-16): Fast-FS
        # alone invents surfaces in the dark (MODELS).
        DeclareLaunchArgument('model', default_value='fast_foundationstereo_gated',
                              description='Stereo network: fast_foundationstereo_gated '
                                          '(Fast-FS 480x288 kept where ESS agrees, default), '
                                          'fast_foundationstereo (alone), '
                                          'fast_foundationstereo_960, or ess '
                                          '(Fast-FS: full stream only).'),
        DeclareLaunchArgument('rate_hz', default_value='',
                              description='Stereo pairs per second into the network/nvblox '
                                          '(default: the model\'s: gated 5, ESS 10, Fast-FS 8, '
                                          'Fast-FS 960 2).'),
        DeclareLaunchArgument('groot_rate_hz', default_value='',
                              description='Stereo pairs per second while a GR00T run is '
                                          'in progress; 0 = rate_hz (default: the '
                                          'model\'s: ESS 0, Fast-FS 0.1).'),
        DeclareLaunchArgument('follow_gpu_mode', default_value='true',
                              description='Run slower than rate_hz unless he drives '
                                          '(alfie_bringup gpu_mode; stereo_decode '
                                          'idle/attending/replying_rate_hz).'),
        DeclareLaunchArgument('allow_uncalibrated', default_value='false',
                              description='Fabricate CameraInfo when the calibration '
                                          'YAMLs are missing (NOT metric).'),
        DeclareLaunchArgument('threshold', default_value='0.4',
                              description='ESS confidence threshold; below -> invalid.'),
        DeclareLaunchArgument('gate_model', default_value='light_ess',
                              description='fast_foundationstereo_gated: the ESS that checks '
                                          'Fast-FS, light_ess (480x288) or ess (960x576).'),
        DeclareLaunchArgument('ess_gate_rel', default_value='0.10',
                              description='fast_foundationstereo_gated: keep a Fast-FS pixel '
                                          'where ESS agrees within this fraction.'),
        # Head-pan bags, scripts/camera_lag.py, 2026-12-11: 3200x1200 mode
        # +28 / +30 ms, 1600x600 mode +10 ms (the bigger USB frames).
        DeclareLaunchArgument('stamp_offset_s', default_value='0.03',
                              description='Stamp depth this much earlier than the camera '
                                          'stamps it (camera latency vs joint states).'),
        # Fast-FS has no confidence output, and in the dark it invents surfaces
        # (depth_filter_node.py, 2026-12-12).
        DeclareLaunchArgument('dark_filter', default_value='',
                              description='Drop depth in dark parts of the image '
                                          'unless the two eyes confirm it (default: the '
                                          'model\'s: off when ESS gates it, else on).'),
        DeclareLaunchArgument('dark_below', default_value='40.0',
                              description='Dark filter: image brightness (window mean, '
                                          'of 255) below which depth must be confirmed.'),
        DeclareLaunchArgument('dark_min_match', default_value='0.6',
                              description='Dark filter: left/right window correlation '
                                          '(ZNCC) that confirms a depth.'),
        DeclareLaunchArgument('edge_filter', default_value='true',
                              description='Drop depth pixels on depth jumps.'),
        DeclareLaunchArgument('edge_rel', default_value='0.05',
                              description='Edge filter: max depth change to a neighbour '
                                          'pixel, as a fraction of the depth.'),
        DeclareLaunchArgument('motion_gate', default_value='true',
                              description='Keep frames taken while turning out of nvblox.'),
        # 1.0: frames taken at up to 1 rad/s land as close to the still map as
        # slower ones (head pans, 2026-12-11), so only faster turns are dropped.
        DeclareLaunchArgument('max_map_rate', default_value='1.0',
                              description='Motion gate: camera rotation rate (rad/s) above '
                                          'which a frame is not mapped.'),
        DeclareLaunchArgument('use_nvblox', default_value='true'),
        DeclareLaunchArgument('use_points', default_value='true',
                              description='Publish the live colored point cloud '
                                          '(of the filtered depth).'),
        DeclareLaunchArgument('points_leaf_m', default_value='0.05',
                              description='Point cloud voxel size (m); smaller = '
                                          'denser and more bandwidth.'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=build)])
