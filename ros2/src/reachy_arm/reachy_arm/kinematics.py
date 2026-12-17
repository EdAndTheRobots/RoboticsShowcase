"""Forward kinematics and the Jacobian of one chain of a URDF, in plain numpy.

Robot-agnostic, like the Unity importer: give it the URDF text and two link names.
No ROS imports, so the maths can be tested (and reused for the G1) anywhere.
"""
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np


def rpy_matrix(roll, pitch, yaw):
    """URDF roll-pitch-yaw (fixed axes X, then Y, then Z) as a rotation matrix."""
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis, angle):
    """Rotation of `angle` radians about the unit vector `axis` (Rodrigues)."""
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def transform(rotation=np.eye(3), translation=(0, 0, 0)):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = rotation, translation
    return t


def _floats(text, default):
    return np.array([float(v) for v in text.split()]) if text else np.array(default, dtype=float)


@dataclass
class Joint:
    name: str
    kind: str               # revolute, continuous, prismatic or fixed
    origin: np.ndarray      # 4x4, parent link -> joint frame at zero
    axis: np.ndarray        # unit vector in the joint frame
    lower: float
    upper: float


class Chain:
    """The joints from `base` to `tip`, in order. Only the moving ones count as variables."""

    def __init__(self, urdf_text, base, tip):
        root = ET.fromstring(urdf_text)
        by_child = {}
        for j in root.findall('joint'):
            o = j.find('origin')
            a = j.find('axis')
            lim = j.find('limit')
            kind = j.get('type')
            lower, upper = (-np.inf, np.inf)
            if lim is not None and kind != 'continuous':
                lower, upper = float(lim.get('lower', '-inf')), float(lim.get('upper', 'inf'))
            origin = transform(rpy_matrix(*_floats(o.get('rpy') if o is not None else None, (0, 0, 0))),
                               _floats(o.get('xyz') if o is not None else None, (0, 0, 0)))
            axis = _floats(a.get('xyz') if a is not None else None, (1, 0, 0))
            if kind == 'fixed' or not axis.any():
                axis = np.array([1.0, 0, 0])        # fixed joints don't move, whatever they say
            by_child[j.find('child').get('link')] = (j.find('parent').get('link'),
                                                    Joint(j.get('name'), kind, origin, axis / np.linalg.norm(axis), lower, upper))
        path, link = [], tip
        while link != base:
            if link not in by_child:
                raise ValueError(f'{tip} does not hang below {base}')
            link, joint = by_child[link]
            path.append(joint)
        self.joints = path[::-1]
        self.moving = [j for j in self.joints if j.kind != 'fixed']
        self.names = [j.name for j in self.moving]
        self.lower = np.array([j.lower for j in self.moving])
        self.upper = np.array([j.upper for j in self.moving])

    def frames(self, q):
        """Pose of every moving joint's frame (after its own motion), and of the tip, as 4x4s."""
        t, out, i = np.eye(4), [], 0
        for j in self.joints:
            t = t @ j.origin
            if j.kind == 'fixed':
                continue
            if j.kind == 'prismatic':
                t = t @ transform(translation=j.axis * q[i])
            else:
                t = t @ transform(axis_angle(j.axis, q[i]))
            out.append(t)
            i += 1
        return out, t

    def fk(self, q):
        """Tip pose in the base frame, 4x4."""
        return self.frames(q)[1]

    def jacobian(self, q):
        """6 x n: how the tip's (linear, angular) velocity, in the base frame, follows each joint."""
        frames, tip = self.frames(q)
        jac = np.zeros((6, len(self.moving)))
        for i, (j, f) in enumerate(zip(self.moving, frames)):
            axis = f[:3, :3] @ j.axis
            if j.kind == 'prismatic':
                jac[:3, i] = axis
            else:
                jac[:3, i] = np.cross(axis, tip[:3, 3] - f[:3, 3])
                jac[3:, i] = axis
        return jac
