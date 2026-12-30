"""Demo planner for the shape-only test (numpy + mini_ik, no simulator).

The 'demonstrator' knows the true object (that's fine: only the POLICY must not). It picks a grasp the right arm can
reach, then times a smooth joint path:
    READY (where every episode starts; the policy's start too)
 -> PRE    8 cm back along the approach (above-front of the object)
 -> GRASP  straight in along the approach (3 IK points), jaws across the narrow side
 -> close  (squeeze ~8 mm), short wait
 -> LIFT   +7 cm straight up (the lift)
 -> OUT    up to 3 cm back toward the robot (-x, or toward the middle), if the arm reaches it
 -> hold
VERTICAL MOVES USE THE LIFT (2026-12-29: the arm's hand-down reach is only ~4 cm tall at a given lift, so 8 cm above the
object or 4 cm higher is out of reach): every waypoint keeps the TCP at the grasp height relative to the carriage and the
lift moves the difference. The arm does only the horizontal part. So the policy commands the lift too (8 actions).
Approach = from above (tilt 90) or tilted 80 / 70 / 60 deg from horizontal toward the shelf; with a tilt, the hand
comes from the direction across the jaws (so the jaws still close on the narrow side). The reach study (2026-12-29)
showed the right arm reaches best like this over x 0.40-0.52, y -0.14..-0.34 with the TCP 0.15-0.20 m above the lift.
"""
import math

import numpy as np

import mini_ik

ARM = [f'right_{n}' for n in mini_ik.ARM]
SEEDS = [dict(zip(ARM, s)) for s in [(-1.2, -0.5, -1.0, 0.0, -0.5, 0.0), (-0.8, -0.3, -1.4, 0.8, -0.8, 0.5),
                                     (-1.6, -0.7, -0.6, -0.8, -0.3, -0.5), (-1.0, -0.9, -1.2, 1.2, -1.0, 1.0),
                                     (-1.4, -0.2, -0.8, -1.2, 0.0, -0.8)]]
VLIM = {n: (2.35 if n.split('_', 1)[1] in ('shoulder_pitch', 'shoulder_roll', 'elbow_pitch') else 4.7) for n in ARM}
VLIM['lift'] = 0.09                                                     # m/s (handover_demo: 0.09)
JN = ARM + ['lift']


def unit(v):
    v = np.asarray(v, float); return v / np.linalg.norm(v)


class Planner:
    def __init__(self, K=None):
        self.K = K or mini_ik.Mini()

    def ik(self, pos, approach, jaw_ax, q0, lift, restarts=3):
        """(q, ok); tries q0 first, then the seeds"""
        best = None
        for s in [q0] + ([] if q0 is None else []) + SEEDS:
            if s is None:
                continue
            q, e, a = self.K.ik('right', np.asarray(pos, float), approach, jaw_ax, q0=s, lift=lift, restarts=restarts, w_jaw=3.0)
            okj = True
            if jaw_ax is not None:
                W = self.K.link('right_tcp', q)
                okj = abs(float(W[:3, 1] @ unit(jaw_ax))) > 0.985          # within ~10 deg
            if e < 0.0025 and a < 2.5 and okj:
                return {n: q[n] for n in ARM}, True
            if best is None or e < best[1]:
                best = ({n: q[n] for n in ARM}, e)
            if s is q0 and q0 is not None:
                continue
        return best[0], False

    @staticmethod
    def jump(qa, qb):
        return max(abs(qa[n] - qb[n]) for n in ARM)

    def grasp_point(self, spec, bottom):
        """TCP target for this object: on its axis, a bit under the top of its widest part"""
        if spec['kind'] == 'random' and spec['shape'] == 'bottle':
            top = spec['parts'][0]['h']                                        # top of the body (fingers straddle the neck)
        else:
            top = spec['size'][2]
        d = float(np.clip(0.40 * top, 0.016, 0.032))
        return np.asarray(bottom, float) + np.array([0, 0, top - d])

    def jaw_axes(self, spec, yaw):
        """candidate jaw axes (horizontal unit vectors): across the narrow side; any for round objects"""
        if spec['shape'] in ('cylinder', 'bottle', 'round'):
            return [np.array([math.cos(a), math.sin(a), 0.0]) for a in np.radians(np.arange(0, 180, 30))]
        sx, sy = spec['size'][0], spec['size'][1]
        a = yaw if sx <= sy else yaw + math.pi / 2
        return [np.array([math.cos(a), math.sin(a), 0.0])]

    def plan(self, spec, bottom, yaw, lift, ready_q, rng, tilts=(90, 80, 70, 60)):
        """-> dict(grasp=..., waypoints=[(name, q)], approach, jaw) or None if nothing reachable"""
        p = self.grasp_point(spec, bottom) + np.array([rng.uniform(-0.003, 0.003), rng.uniform(-0.003, 0.003), 0.0])
        opts = []
        for t in tilts:
            for j in self.jaw_axes(spec, yaw):
                if t == 90:
                    opts.append((t, np.array([0.0, 0.0, -1.0]), j))
                    continue
                for sgn in (1, -1):
                    hd = sgn * np.array([-j[1], j[0], 0.0])                     # horizontal approach direction, across the jaws
                    ang = math.degrees(math.atan2(hd[1], hd[0]))
                    if not -80 <= ang <= 60:                                    # from the front / the right only
                        continue
                    tr = math.radians(t)
                    opts.append((t, unit(np.array([math.cos(tr) * hd[0], math.cos(tr) * hd[1], -math.sin(tr)])), j))
        order = rng.permutation(len(opts)) if rng.random() < 0.3 else range(len(opts))   # mostly the steepest first
        for i in order:
            t, a, j = opts[i]
            pre = p - 0.08 * a + (np.array([0, 0, 0.02]) if t < 90 else 0)
            wps, q, ok = [], dict(ready_q), True
            for name, pos in [('pre', pre), ('in1', p - 0.05 * a), ('in2', p - 0.025 * a), ('grasp', p), ('lift', p + [0, 0, 0.07])]:
                dz = float(pos[2] - p[2])                                   # the lift does the height
                qn, good = self.ik(np.array([pos[0], pos[1], p[2]]), a, j, q, lift)
                if not good or (name != 'pre' and self.jump(q, qn) > 0.6):
                    ok = False; break
                qn = dict(qn); qn['lift'] = lift + dz
                wps.append((name, qn)); q = qn
            if ok:                                                          # pull back toward the robot if the arm can
                for d in ([-0.03, 0, 0], [-0.02, 0.02, 0], [0, 0.03, 0], [-0.015, 0, 0]):
                    qn, good = self.ik(p + np.array(d), a, j, q, lift)
                    if good and self.jump(q, qn) < 0.5:
                        qn = dict(qn); qn['lift'] = lift + 0.07
                        wps.append(('out', qn)); break
            if ok:
                return dict(grasp=p, approach=a, jaw=j, tilt=t, waypoints=wps)
        return None

    def ready(self, gz, lift, rng):
        """READY pose: hand over the target patch at the grasp height (relative to the carriage), pointing down
        (tilt 75-90), the lift 9-13 cm higher than for the grasp -> hand ~9-13 cm above the grasp height"""
        for _ in range(12):
            pos = np.array([rng.uniform(0.41, 0.47), rng.uniform(-0.27, -0.19), gz])
            t = math.radians(rng.uniform(75, 90))
            a = unit([math.cos(t), 0, -math.sin(t)])
            q, ok = self.ik(pos, a, None, None, lift, restarts=4)
            if ok:
                up = rng.uniform(0.09, 0.13)
                q = dict(q); q['lift'] = lift + up
                return q, pos + [0, 0, up]
        return None, None

    @staticmethod
    def timeline(start_q, wps, grip_open, grip_close, rng, fps=30, slow=1.0):
        """per-frame commands [(q dict, gripper)], cosine-timed segments at a random fraction of the servo speeds.
        slow > 1: the last 2.5 cm before the grasp (in2 -> grasp) takes that many times longer (more frames where precision matters).
        Returns (frames, events) with events = frame index of each waypoint / jaw action."""
        frac = rng.uniform(0.30, 0.55)
        frames, ev = [], {}
        q, g = dict(start_q), grip_open

        def seg(qb, tmin, k_slow=1.0):
            nonlocal q
            d = max(abs(qb[n] - q[n]) / (VLIM[n] * (frac if n != 'lift' else 0.9)) for n in JN)
            n = max(1, int(round(max(tmin, d * math.pi / 2) * k_slow * fps)))
            qa = dict(q)
            for k in range(1, n + 1):
                s = 0.5 - 0.5 * math.cos(math.pi * k / n)
                frames.append(({m: qa[m] + (qb[m] - qa[m]) * s for m in JN}, g))
            q = dict(qb)

        def hold(t, gv=None):
            nonlocal g
            n = int(round(t * fps)); g0 = g
            for k in range(1, n + 1):
                gg = g0 if gv is None else g0 + (gv - g0) * min(1.0, k / max(1, int(0.4 * fps)))
                frames.append((dict(q), gg))
            if gv is not None:
                g = gv

        hold(rng.uniform(0.2, 0.5))                                   # a short look before moving
        for name, qb in wps:
            if name == 'lift':
                ev['close'] = len(frames); hold(0.7, grip_close); hold(rng.uniform(0.1, 0.3))
            seg(qb, {'pre': 0.8, 'in1': 0.35, 'in2': 0.3, 'grasp': 0.35, 'lift': 0.8, 'out': 0.6}[name], slow if name == 'grasp' else 1.0)
            ev[name] = len(frames)
        hold(1.0)
        return frames, ev
