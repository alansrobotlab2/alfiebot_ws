"""
model — Alfie's gesture joints, their limits, and URDF forward kinematics.
No ROS here.

A pose is a dict keyed by *track* (the command_mux subsystem it is sent to):

    left_arm   6  shoulder_yaw, shoulder_pitch, elbow_pitch, wrist_pitch,
                  wrist_roll, gripper                       (ArmCmd order, rad)
    right_arm  6  same order
    head       3  yaw, pitch, roll                          (HeadCmd order, rad)
    back       1  height                                    (BackCmd, m)
    eyes       2  left, right PWM duty                      (EyeCmd, 0..4095)

Servo angles are URDF joint angles: master_low_status publishes each
``current_location`` straight into joint_states under the URDF joint name, and
the module firmware applies the per-servo polarity. Head conventions follow
idle_behavior / head_motion: + yaw turns right, + pitch looks down.

Limits are the tighter of the URDF and the firmware / behavior limits (the
head pitch stop, the back's measured stroke and top speed).
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

ARM_JOINTS = ('shoulder_yaw', 'shoulder_pitch', 'elbow_pitch', 'wrist_pitch',
              'wrist_roll', 'gripper')
HEAD_JOINTS = ('yaw', 'pitch', 'roll')

TRACKS = ('left_arm', 'right_arm', 'head', 'back', 'eyes')
ARMS = ('left_arm', 'right_arm')
SIDES = {'left_arm': 'left', 'right_arm': 'right'}

TRACK_JOINTS = {
    'left_arm': ARM_JOINTS,
    'right_arm': ARM_JOINTS,
    'head': HEAD_JOINTS,
    'back': ('height',),
    'eyes': ('left', 'right'),
}
TRACK_SIZE = {t: len(j) for t, j in TRACK_JOINTS.items()}
GRIPPER = 5

# URDF joint name per track index
URDF_NAMES = {
    'left_arm': ['left_shoulder_yaw_joint', 'left_shoulder_pitch_joint',
                 'left_elbow_pitch_joint', 'left_wrist_pitch_joint',
                 'left_wrist_roll_joint', 'left_gripper_active_joint'],
    'right_arm': ['right_shoulder_yaw_joint', 'right_shoulder_pitch_joint',
                  'right_elbow_pitch_joint', 'right_wrist_pitch_joint',
                  'right_wrist_roll_joint', 'right_gripper_active_joint'],
    'head': ['head_yaw_joint', 'head_pitch_joint', 'head_roll_joint'],
    'back': ['back_joint'],
}

# Behavior limits tighter than the URDF (head_motion / idle_behavior; the
# back's measured stroke, picobackdriver ACTUATOR_MAX_POSITION).
EXTRA_LIMITS = {
    ('head', 0): (-3.14, 3.14),
    ('head', 1): (-0.7, 0.4),
    ('head', 2): (-0.35, 0.35),
    ('back', 0): (0.0, 0.35),
    ('eyes', 0): (0.0, 4095.0),
    ('eyes', 1): (0.0, 4095.0),
}

# Top speeds a clip may ask for (units/s). Arms and head match the VR teleop
# rate limit the demonstrations were recorded at; the back is the firmware's
# MAX_ACTUATOR_VELOCITY (higher is clamped there). Eyes: no limit.
MAX_SPEED = {
    'left_arm': 4.0,
    'right_arm': 4.0,
    'head': 3.0,
    'back': 0.048,
    'eyes': float('inf'),
}

# Mirror a pose left <-> right: shoulder_yaw, wrist_roll swap sign (the arms
# are mirror images about the sagittal plane); pitches and the gripper keep
# theirs (both arms fold with elbow -1.5). Head: yaw and roll flip.
ARM_MIRROR_SIGN = np.array([-1.0, 1.0, 1.0, 1.0, -1.0, 1.0])
HEAD_MIRROR_SIGN = np.array([-1.0, 1.0, -1.0])


def default_urdf_path():
    """alfie_urdf's installed URDF, else the source tree beside this package."""
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory('alfie_urdf'), 'urdf', 'alfiebot.urdf')
        if os.path.isfile(p):
            return p
    except Exception:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    for up in (os.path.join(here, '..', '..'), os.path.join(here, '..', '..', '..', '..', 'src')):
        p = os.path.normpath(os.path.join(up, 'alfie_urdf', 'urdf', 'alfiebot.urdf'))
        if os.path.isfile(p):
            return p
    raise FileNotFoundError('alfie_urdf/urdf/alfiebot.urdf not found')


def mesh_dir(urdf_path):
    return os.path.normpath(os.path.join(os.path.dirname(urdf_path), '..', 'meshes'))


def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(axis, angles):
    """(N, 3, 3) rotations about a unit ``axis`` by each of ``angles``."""
    x, y, z = axis
    c, s = np.cos(angles), np.sin(angles)
    C = 1.0 - c
    R = np.empty((len(angles), 3, 3))
    R[:, 0, 0] = c + x * x * C
    R[:, 0, 1] = x * y * C - z * s
    R[:, 0, 2] = x * z * C + y * s
    R[:, 1, 0] = y * x * C + z * s
    R[:, 1, 1] = c + y * y * C
    R[:, 1, 2] = y * z * C - x * s
    R[:, 2, 0] = z * x * C - y * s
    R[:, 2, 1] = z * y * C + x * s
    R[:, 2, 2] = c + z * z * C
    return R


class Robot:
    """The URDF's kinematic tree, with vectorized forward kinematics."""

    def __init__(self, urdf_path=None):
        self.urdf_path = urdf_path or default_urdf_path()
        root = ET.parse(self.urdf_path).getroot()
        self.materials = {}
        for m in root.findall('material'):
            c = m.find('color')
            if c is not None:
                self.materials[m.get('name')] = [float(v) for v in c.get('rgba').split()]
        self.links = {}
        for link in root.findall('link'):
            visuals = []
            for v in link.findall('visual'):
                mesh = v.find('geometry/mesh')
                if mesh is None:
                    continue
                o = v.find('origin')
                mat = v.find('material')
                visuals.append({
                    'mesh': os.path.basename(mesh.get('filename')),
                    'scale': [float(s) for s in (mesh.get('scale') or '1 1 1').split()],
                    'xyz': [float(s) for s in (o.get('xyz') if o is not None else '0 0 0').split()],
                    'rpy': [float(s) for s in ((o.get('rpy') if o is not None else None) or '0 0 0').split()],
                    'material': mat.get('name') if mat is not None else None,
                })
            self.links[link.get('name')] = visuals
        self.joints = {}
        for j in root.findall('joint'):
            o = j.find('origin')
            ax = j.find('axis')
            lim = j.find('limit')
            self.joints[j.get('name')] = {
                'name': j.get('name'),
                'type': j.get('type'),
                'parent': j.find('parent').get('link'),
                'child': j.find('child').get('link'),
                'xyz': [float(s) for s in (o.get('xyz') if o is not None else '0 0 0').split()],
                'rpy': [float(s) for s in ((o.get('rpy') if o is not None else None) or '0 0 0').split()],
                'axis': [float(s) for s in (ax.get('xyz') if ax is not None else '1 0 0').split()],
                'lower': float(lim.get('lower')) if lim is not None and lim.get('lower') else None,
                'upper': float(lim.get('upper')) if lim is not None and lim.get('upper') else None,
            }
        self.child_joint = {j['child']: j for j in self.joints.values()}
        children = {}
        for j in self.joints.values():
            children.setdefault(j['parent'], []).append(j['child'])
        roots = [n for n in self.links if n not in self.child_joint]
        self.root = 'base_footprint' if 'base_footprint' in roots else roots[0]
        # Topological order (parents before children)
        self.order = []
        stack = [self.root]
        while stack:
            n = stack.pop()
            self.order.append(n)
            stack.extend(children.get(n, []))
        self._fixed = {}
        for j in self.joints.values():
            A = np.eye(4)
            A[:3, :3] = rpy_matrix(j['rpy'])
            A[:3, 3] = j['xyz']
            self._fixed[j['name']] = A
        self.limits = self._build_limits()

    def _build_limits(self):
        lim = {}
        for track, n in TRACK_SIZE.items():
            lo, hi = np.full(n, -np.inf), np.full(n, np.inf)
            for i in range(n):
                names = URDF_NAMES.get(track)
                if names:
                    j = self.joints.get(names[i])
                    if j is not None and j['lower'] is not None:
                        lo[i], hi[i] = j['lower'], j['upper']
                if (track, i) in EXTRA_LIMITS:
                    a, b = EXTRA_LIMITS[(track, i)]
                    lo[i], hi[i] = max(lo[i], a), min(hi[i], b)
            lim[track] = (lo, hi)
        return lim

    def clamp(self, track, q):
        lo, hi = self.limits[track]
        return np.clip(q, lo, hi)

    def joint_values(self, pose, n=None):
        """URDF joint name -> (N,) values from a pose dict of (N, k) or (k,) arrays."""
        out = {}
        for track, names in URDF_NAMES.items():
            if track not in pose:
                continue
            q = np.atleast_2d(np.asarray(pose[track], dtype=float))
            for i, name in enumerate(names):
                out[name] = q[:, i]
        if 'left_gripper_active_joint' in out:
            out['left_gripper_passive_joint'] = -out['left_gripper_active_joint']
        if 'right_gripper_active_joint' in out:
            out['right_gripper_passive_joint'] = -out['right_gripper_active_joint']
        return out

    def fk(self, pose, links=None):
        """Link name -> (N, 4, 4) transforms in the root frame for N poses.

        ``pose``: track -> (N, k) (or (k,)); missing joints are 0. ``links``
        limits the result (their ancestors are always computed)."""
        q = self.joint_values(pose)
        N = max([len(v) for v in q.values()] or [1])
        need = None
        if links is not None:
            need = set()
            for ln in links:
                while ln is not None and ln not in need:
                    need.add(ln)
                    j = self.child_joint.get(ln)
                    ln = j['parent'] if j else None
        T = {self.root: np.broadcast_to(np.eye(4), (N, 4, 4)).copy()}
        for ln in self.order:
            if ln == self.root or (need is not None and ln not in need):
                continue
            j = self.child_joint[ln]
            P = T[j['parent']] @ self._fixed[j['name']]
            v = q.get(j['name'])
            if v is None or j['type'] == 'fixed':
                T[ln] = P
                continue
            v = np.broadcast_to(np.asarray(v, float), (N,))
            M = np.broadcast_to(np.eye(4), (N, 4, 4)).copy()
            if j['type'] in ('revolute', 'continuous'):
                M[:, :3, :3] = _axis_angle(j['axis'], v)
            elif j['type'] == 'prismatic':
                M[:, :3, 3] = np.outer(v, j['axis'])
            T[ln] = P @ M
        if links is not None:
            return {ln: T[ln] for ln in links}
        return T

    def tree_json(self):
        """The kinematic tree for the editor's 3D view (three.js builds it)."""
        return {
            'root': self.root,
            'links': {n: [dict(v, color=self.materials.get(v['material'], [0.5, 0.5, 0.5, 1]))
                          for v in vis] for n, vis in self.links.items()},
            'joints': list(self.joints.values()),
            'urdf_names': URDF_NAMES,
            'limits': {t: [lo.tolist(), hi.tolist()] for t, (lo, hi) in self.limits.items()},
        }


def mirror_track(track, q):
    """The other arm's (or the head's mirrored) values for ``q``."""
    q = np.asarray(q, float)
    if track in ARMS:
        return q * ARM_MIRROR_SIGN
    if track == 'head':
        return q * HEAD_MIRROR_SIGN
    if track == 'eyes':
        return q[::-1].copy()
    return q.copy()


def other_arm(track):
    return 'right_arm' if track == 'left_arm' else 'left_arm'
