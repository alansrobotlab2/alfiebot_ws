"""
Camera geometry from Alfie's URDF (no ROS here).

The URDF (alfie_urdf/urdf/alfiebot.urdf, exported from the CAD in alfiebot-sim)
places both optical frames, so it gives the stereo baseline independently of the
chessboard calibration. The calibration's baseline is what depth is computed
from; this one is a cross-check (calib_core.problems) and the smoke-test value
for an uncalibrated pipeline (stereo_decode).
"""
import os
import xml.etree.ElementTree as ET

import numpy as np

LEFT_OPTICAL = 'left_camera_optical_frame'
RIGHT_OPTICAL = 'right_camera_optical_frame'


def default_urdf_path():
    """The installed alfiebot.urdf, or '' when alfie_urdf is not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('alfie_urdf'), 'urdf', 'alfiebot.urdf')
    except Exception:  # noqa: BLE001 - not sourced / not installed
        return ''
    return path if os.path.isfile(path) else ''


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _floats(text, n=3):
    vals = [float(v) for v in (text or '').split()]
    return vals if len(vals) == n else [0.0] * n


def fixed_joints(urdf_path):
    """{child link: (parent link, 4x4 parent->child)} for every fixed joint."""
    out = {}
    for j in ET.parse(urdf_path).getroot().iter('joint'):
        if j.get('type') != 'fixed':
            continue
        o = j.find('origin')
        t = np.eye(4)
        if o is not None:
            t[:3, :3] = _rpy(*_floats(o.get('rpy')))
            t[:3, 3] = _floats(o.get('xyz'))
        out[j.find('child').get('link')] = (j.find('parent').get('link'), t)
    return out


def _to_rigid_root(joints, link):
    """(root, 4x4 root->link), following fixed joints up as far as they go."""
    t = np.eye(4)
    while link in joints:
        link, step = joints[link]
        t = step @ t
    return link, t


def stereo_baseline_m(urdf_path=None):
    """Distance between the two optical frames in metres, or None if the URDF
    is missing or does not hold both frames on one rigid body."""
    urdf_path = urdf_path or default_urdf_path()
    if not urdf_path:
        return None
    joints = fixed_joints(urdf_path)
    if LEFT_OPTICAL not in joints or RIGHT_OPTICAL not in joints:
        return None
    root_l, left = _to_rigid_root(joints, LEFT_OPTICAL)
    root_r, right = _to_rigid_root(joints, RIGHT_OPTICAL)
    if root_l != root_r:
        return None
    return float(np.linalg.norm(left[:3, 3] - right[:3, 3]))
