"""Forward / inverse kinematics of the mini robot straight from mini.urdf (numpy + scipy, no simulator).
fk(q) -> {link: 4x4 world}; ik(side, pos, approach, jaw_axis, q0) -> joint dict (rad / m) for one arm (+ lift if free).
TCP frame (URDF <side>_tcp): the fingers point along its -z (approach), the jaws open along its y."""
import os, math, numpy as np, xml.etree.ElementTree as ET
from scipy.optimize import least_squares

HERE = os.path.dirname(os.path.abspath(__file__))
ARM = ('shoulder_pitch', 'shoulder_roll', 'elbow_pitch', 'forearm_roll', 'wrist_pitch', 'wrist_pan')


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axrot(ax, a):
    ax = np.asarray(ax, float); ax /= np.linalg.norm(ax)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


class Mini:
    def __init__(self, urdf=os.path.join(HERE, 'mini.urdf')):
        r = ET.parse(urdf).getroot()
        self.J = {}
        for j in r.findall('joint'):
            o = j.find('origin'); T = np.eye(4)
            if o is not None:
                T[:3, 3] = [float(v) for v in o.get('xyz', '0 0 0').split()]
                T[:3, :3] = _rpy(*[float(v) for v in o.get('rpy', '0 0 0').split()])
            ax = j.find('axis'); lim = j.find('limit')
            self.J[j.find('child').get('link')] = dict(name=j.get('name'), type=j.get('type'), parent=j.find('parent').get('link'), T=T,
                                                       axis=[float(v) for v in (ax.get('xyz') if ax is not None else '1 0 0').split()],
                                                       lim=(float(lim.get('lower', 0)), float(lim.get('upper', 0))) if lim is not None else None)
        self.limits = {d['name']: d['lim'] for d in self.J.values() if d['type'] in ('revolute', 'prismatic')}

    def link(self, name, q):
        """world pose of one link"""
        chain = []
        while name in self.J:
            chain.append(self.J[name]); name = self.J[name]['parent']
        W = np.eye(4)
        for d in reversed(chain):
            W = W @ d['T']; a = q.get(d['name'], 0.0)
            if d['type'] in ('revolute', 'continuous'):
                R = np.eye(4); R[:3, :3] = _axrot(d['axis'], a); W = W @ R
            elif d['type'] == 'prismatic':
                W = W.copy(); W[:3, 3] += W[:3, :3] @ (np.asarray(d['axis']) * a)
        return W

    def ik(self, side, pos, approach=(0, 0, -1), jaw=None, q0=None, lift=None, w_jaw=0.3, xaxis=None, w_x=0.3):
        """Joints that put <side>_tcp at pos with its -z along `approach` (and its y along +-`jaw` if given).
        lift None = also solve the lift; else keep it. Returns (q dict, position error m, angle error deg)."""
        q0 = dict(q0 or {})
        names = [f'{side}_{n}' for n in ARM] + (['lift'] if lift is None else [])
        if lift is not None: q0['lift'] = lift
        lo = np.array([self.limits[n][0] for n in names]); hi = np.array([self.limits[n][1] for n in names])
        x0 = np.clip(np.array([q0.get(n, 0.0) for n in names]), lo + 1e-4, hi - 1e-4)
        a = np.asarray(approach, float); a /= np.linalg.norm(a)
        jw = None if jaw is None else np.asarray(jaw, float) / np.linalg.norm(jaw)
        xa = None if xaxis is None else np.asarray(xaxis, float) / np.linalg.norm(xaxis)

        def res(x):
            q = dict(q0); q.update(zip(names, x))
            W = self.link(f'{side}_tcp', q)
            r = list((W[:3, 3] - pos) * 10.0) + list(-W[:3, 2] - a)
            if jw is not None: r.append(w_jaw * (1.0 - abs(float(W[:3, 1] @ jw))))
            if xa is not None: r += list(w_x * (W[:3, 0] - xa))
            r += list(0.002 * (x - x0))                                     # stay near the start (picks the closest branch)
            return r
        best = None
        for k in range(6):
            xs = x0 if k == 0 else np.clip(x0 + np.random.default_rng(k).normal(0, 0.6, len(x0)), lo + 1e-4, hi - 1e-4)
            s = least_squares(res, xs, bounds=(lo, hi))
            if best is None or s.cost < best.cost: best = s
            if best.cost < 1e-6: break
        q = dict(q0); q.update(zip(names, best.x))
        W = self.link(f'{side}_tcp', q)
        ang = math.degrees(math.acos(max(-1.0, min(1.0, float(-W[:3, 2] @ a)))))
        return q, float(np.linalg.norm(W[:3, 3] - pos)), ang
