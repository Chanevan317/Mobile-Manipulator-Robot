"""Read an arm's joint chain from any URDF (robot-agnostic part of the leader kit).

chain(urdf, root, joints, scale) -> list of dicts, one per REVOLUTE joint in `joints` (in order), all in the ROOT link's
frame at the zero pose, in mm after `scale`:
    name, point (a point on the axis line: the URDF joint origin), axis (unit), lower, upper (rad), T (4x4 joint frame)
frame(urdf, root, link, scale, q=None) -> 4x4 pose of any link in the root frame (mm), optionally at joint values q.
Fixed joints between the listed ones are composed in; a prismatic joint inside the chain is an error (a hand-held
leader cannot copy a slide: use a pedal / button for it)."""
import math
import xml.etree.ElementTree as ET
import numpy as np


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axang(a, t):
    a = np.asarray(a, float); a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


class URDF:
    def __init__(self, path):
        self.path_ = path
        self.root = ET.parse(path).getroot()
        self.joints = {j.get('name'): j for j in self.root.findall('joint')}
        self.by_child = {j.find('child').get('link'): j for j in self.root.findall('joint')}

    def origin(self, j):
        o = j.find('origin'); M = np.eye(4)
        if o is not None:
            M[:3, :3] = rpy(*[float(v) for v in (o.get('rpy') or '0 0 0').split()])
            M[:3, 3] = [float(v) for v in (o.get('xyz') or '0 0 0').split()]
        return M

    def axis(self, j):
        a = j.find('axis')
        return np.array([float(v) for v in (a.get('xyz') if a is not None else '1 0 0').split()])

    def path(self, root, link):
        """joints from root down to link"""
        out = []
        while link != root:
            if link not in self.by_child: raise ValueError(f'{link} is not below {root}')
            j = self.by_child[link]; out.append(j); link = j.find('parent').get('link')
        return out[::-1]

    def frame(self, root, link, q=None, scale=1.0):
        T = np.eye(4); q = q or {}
        for j in self.path(root, link):
            M = self.origin(j)
            if j.get('type') in ('revolute', 'continuous'):
                A = np.eye(4); A[:3, :3] = axang(self.axis(j), q.get(j.get('name'), 0.0)); M = M @ A
            elif j.get('type') == 'prismatic':
                M = M @ np.r_[np.c_[np.eye(3), self.axis(j) * q.get(j.get('name'), 0.0)], [[0, 0, 0, 1]]]
            T = T @ M
        T = T.copy(); T[:3, 3] *= 1000.0 * scale
        return T


def chain(urdf, root, joints, scale=1.0):
    U = urdf if isinstance(urdf, URDF) else URDF(urdf)
    out = []
    for n in joints:
        j = U.joints[n]
        if j.get('type') == 'prismatic': raise ValueError(f'{n} is prismatic: not copied by the leader')
        child = j.find('child').get('link')
        T = U.frame(root, child, scale=scale)                    # joint frame (rotation about its axis at q = 0 is I)
        a = T[:3, :3] @ U.axis(j); a /= np.linalg.norm(a)
        lim = j.find('limit')
        lo, hi = (float(lim.get('lower')), float(lim.get('upper'))) if lim is not None else (-math.pi, math.pi)
        out.append(dict(name=n, point=T[:3, 3].copy(), axis=a, lower=lo, upper=hi, T=T, child=child))
    return out
