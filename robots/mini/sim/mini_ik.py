"""Forward / inverse kinematics of the mini robot straight from mini.urdf (numpy + scipy, no simulator).
fk(q) -> {link: 4x4 world}; ik(side, pos, approach, jaw_axis, q0) -> joint dict (rad / m) for one arm (+ lift if free).
TCP frame (URDF <side>_tcp): the fingers point along its -z (approach), the jaws open along its y."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, math, numpy as np, xml.etree.ElementTree as ET
from scipy.optimize import least_squares

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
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

    def _chain(self, name):
        """joints from the root to <name>, each as (fixed 4x4, joint name, kind, axis K, K @ K), built once"""
        c = self._chains.get(name) if hasattr(self, '_chains') else None
        if c is None:
            if not hasattr(self, '_chains'): self._chains = {}
            js, n_ = [], name
            while n_ in self.J:
                js.append(self.J[n_]); n_ = self.J[n_]['parent']
            c = []
            for d in reversed(js):
                ax = np.asarray(d['axis'], float); ax = ax / np.linalg.norm(ax)
                K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
                kind = 'r' if d['type'] in ('revolute', 'continuous') else ('p' if d['type'] == 'prismatic' else 'f')
                c.append((d['T'], d['name'], kind, ax, K, K @ K))
            self._chains[name] = c
        return c

    def link(self, name, q):
        """world pose of one link"""
        W = np.eye(4)
        for T, jn, kind, ax, K, KK in self._chain(name):
            W = W @ T
            if kind == 'r':
                a = q.get(jn, 0.0)
                if a: W[:3, :3] = W[:3, :3] @ (np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * KK)
            elif kind == 'p':
                W[:3, 3] += W[:3, :3] @ (ax * q.get(jn, 0.0))
        return W

    def ik(self, side, pos, approach=(0, 0, -1), jaw=None, q0=None, lift=None, w_jaw=0.3, xaxis=None, w_x=0.3, restarts=6):
        """Joints that put <side>_tcp at pos with its -z along `approach` (and its y along +-`jaw` if given).
        lift None = also solve the lift; else keep it. restarts: tries from random starts near q0 (stops once on target). Returns (q dict, position error m, angle error deg)."""
        q0 = dict(q0 or {})
        names = [f'{side}_{n}' for n in ARM] + (['lift'] if lift is None else [])
        if lift is not None: q0['lift'] = lift
        lo = np.array([self.limits[n][0] for n in names]); hi = np.array([self.limits[n][1] for n in names])
        x0 = np.clip(np.array([q0.get(n, 0.0) for n in names]), lo + 1e-4, hi - 1e-4)
        a = np.asarray(approach, float); a /= np.linalg.norm(a)
        jw = None if jaw is None else np.asarray(jaw, float) / np.linalg.norm(jaw)
        xa = None if xaxis is None else np.asarray(xaxis, float) / np.linalg.norm(xaxis)

        chain = self._chain(f'{side}_tcp')
        col = {n_: i for i, n_ in enumerate(names)}
        memo = {}

        def fwd(x):
            """TCP pose and, for each solved joint, its world axis and origin (one pass, kept for res + jac)"""
            key = x.tobytes()
            if key in memo: return memo[key]
            q = dict(q0); q.update(zip(names, x))
            W = np.eye(4); axes = {}
            for T, jn, kind, ax, K, KK in chain:
                W = W @ T
                if kind == 'f': continue
                if jn in col: axes[jn] = (kind, W[:3, :3] @ ax, W[:3, 3].copy())
                if kind == 'r':
                    a_ = q.get(jn, 0.0)
                    if a_: W[:3, :3] = W[:3, :3] @ (np.eye(3) + math.sin(a_) * K + (1 - math.cos(a_)) * KK)
                else:
                    W[:3, 3] += W[:3, :3] @ (ax * q.get(jn, 0.0))
            memo.clear(); memo[key] = (W, axes)
            return W, axes

        def res(x):
            W, _ = fwd(x)
            r = list((W[:3, 3] - pos) * 10.0) + list(-W[:3, 2] - a)
            if jw is not None: r.append(w_jaw * (1.0 - abs(float(W[:3, 1] @ jw))))
            if xa is not None: r += list(w_x * (W[:3, 0] - xa))
            r += list(0.002 * (x - x0))                                     # stay near the start (picks the closest branch)
            return np.array(r)

        def jac(x):
            """exact derivatives: a revolute joint moves the TCP by w x (p - o) and turns each axis by w x axis"""
            W, axes = fwd(x)
            p_, xw, yw, zw = W[:3, 3], W[:3, 0], W[:3, 1], W[:3, 2]
            rows = 6 + (jw is not None) + (3 if xa is not None else 0) + len(names)
            Jm = np.zeros((rows, len(names)))
            sy = 0.0 if jw is None else (1.0 if float(yw @ jw) >= 0 else -1.0)
            for n_, i in col.items():
                kind, w_, o_ = axes[n_]
                if kind == 'r':
                    dp, dx, dy, dz = np.cross(w_, p_ - o_), np.cross(w_, xw), np.cross(w_, yw), np.cross(w_, zw)
                else:
                    dp, dx, dy, dz = w_, np.zeros(3), np.zeros(3), np.zeros(3)
                Jm[0:3, i] = 10.0 * dp; Jm[3:6, i] = -dz; r_ = 6
                if jw is not None: Jm[r_, i] = -w_jaw * sy * float(dy @ jw); r_ += 1
                if xa is not None: Jm[r_:r_ + 3, i] = w_x * dx; r_ += 3
                Jm[r_ + i, i] = 0.002
            return Jm
        best = None
        for k in range(restarts):
            xs = x0 if k == 0 else np.clip(x0 + np.random.default_rng(k).normal(0, 0.6, len(x0)), lo + 1e-4, hi - 1e-4)
            s = least_squares(res, xs, jac=jac, bounds=(lo, hi))
            if best is None or s.cost < best.cost: best = s
            task = res(best.x)[:-len(names)]                    # without the stay-near-the-start term
            if float(task @ task) < 1e-6: break                             # on target (~0.1 mm, ~0.05 deg): no more restarts
        q = dict(q0); q.update(zip(names, best.x))
        W = self.link(f'{side}_tcp', q)
        ang = math.degrees(math.acos(max(-1.0, min(1.0, float(-W[:3, 2] @ a)))))
        return q, float(np.linalg.norm(W[:3, 3] - pos)), ang
