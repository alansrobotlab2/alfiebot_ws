"""The depth container's wiring, read from the launch file. No ROS graph needed."""
from collections import defaultdict
import importlib.util
import os

import pytest

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# The inputs (before remapping) that carry a GPU buffer.
BUFFERS = ('image', 'image_raw', 'normalized_image', 'tensor', 'interleaved_tensor',
           'tensor1', 'tensor2', 'disparity', 'camera_0/color/image', 'camera_0/depth/image')
# Each plugin's outputs under those names: the rest are what it reads.
OUTPUTS = {
    'ImageFormatConverterNode': {'image'}, 'ImageNormalizeNode': {'normalized_image'},
    'ImageToTensorNode': {'tensor'}, 'DNNStereoDecoderNode': {'disparity'}}


def _launch():
    spec = importlib.util.spec_from_file_location(
        'depth_launch', os.path.join(PKG, 'launch', 'depth.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _text(subs):
    return ''.join(s.text for s in subs)


def _readers(nodes):
    """topic -> the names of the nodes that read a GPU buffer from it."""
    readers = defaultdict(set)
    for n in nodes:
        plugin = _text(n.node_plugin).split('::')[-1]
        for src, dst in n.remappings or []:
            src, dst = _text(src), _text(dst)
            if src in BUFFERS and src not in OUTPUTS.get(plugin, ()):
                readers[dst].add(_text(n.node_name))
            if src in ('tensor_pub', 'tensor_sub') and (
                    (src == 'tensor_pub') == (plugin == 'TensorRTNode')) and (
                    plugin != 'TensorPairSyncNode'):
                readers[dst].add(_text(n.node_name))
    return readers


@pytest.mark.parametrize('gate', ['light_ess', 'ess'])
def test_shared_images_have_a_reader_outside_the_container(gate):
    # NVIDIA's NitrosBuffer::get_read_handle is not safe for two first readers
    # at once; it segfaulted the container on 2026-12-16 (shared_images).
    mod = _launch()
    image, net = mod.STREAMS['full']['image'], mod.MODELS['fast_foundationstereo_gated']
    size, gate_size = net['model_size'], mod.GATES[gate]
    readers = _readers(
        mod.stereo_net(net, 'ffs', image, size, 0.5)
        + mod.stereo_net(mod.MODELS['ess'], gate, image, gate_size, 0.5, tag='ess',
                         resize=gate_size != size))
    readers['left/image_resize'].add('nvblox_node')   # loaded apart (build)
    shared = sorted(t for t, r in readers.items() if len(r) > 1)
    assert shared == mod.shared_images(size, gate_size)
    # every link was seen: the rectified pair, 6 more images or tensors an eye
    # for Fast-FS, 4 (5 with a resize) for ESS, then the pair to TensorRT, its
    # output and the disparity for each
    assert len(readers) == 2 * (7 + 4 + (gate_size != size)) + 2 * 3


def test_one_network_shares_only_what_nvblox_takes():
    assert _launch().shared_images((480, 288)) == ['left/image_resize']
