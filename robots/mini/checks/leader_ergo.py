"""Ergonomics check of the mini leader with a seated adult (no simulator): run python checks/leader_ergo.py [--sweep].

The person holds the squeeze handle (rings before 2026-12-21: results of both below). For each test grasp (grasps(): pinch point the leader
can reach in front of / below its shoulder, jaws down = top grasp or forward = side grasp), every arm solution is found
(ik_all: also the gripper turned 180 deg, the jaws are symmetric), and the person picks the most comfortable arm: hand
angle about the thumb-index line (free, or a LOCKED ring setting +- 15 deg of finger give; a ring bore is a line, so
the fingers can enter from either end), elbow swing about the shoulder-wrist line; nothing may run into the leader arms
(the other one mirrored), the station (yoke, post, box) or the desk. Scored with RULA-style limits:
  wrist bend (forearm vs hand) < 15 good, > 45 bad;  upper arm raised < 20 good, 20..45 OK, > 45 tiring, > 90 bad;
  forearm twist from handshake: pronation (palm down) up to 60 and supination up to 45 comfortable, 85 the end.
Body (adult, 50th percentile-ish): shoulder joints 0.36 m apart, upper arm 0.30, forearm 0.26, wrist -> pinch point 0.10;
capsules r 45 / 32 / 22 mm (upper arm / forearm / palm) + the pinky side of the palm.
Results 2026-12-21 (person shoulder dx behind / dz above the leader's shoulder joint):
  as first drawn (seated, leader above the shoulder, hooks tight on the fingers): wrist median 41-69 deg.
  48 grasps, rings 60 mm lower: dx 0.12 dz 0.16: top (TOP lock) wrist 28 / arm 19, side (SIDE) 49 / 37; dx 0.16: 25 / 20,
  side 45 / 48 (dx 0.12 puts the chest against the post: 0.16 chosen).
  FINAL geometry, 60 grasps, dx 0.16 dz 0.16: top grasps, TOP lock: wrist median 24 (12 % > 45), upper arm 22 (25 % > 45),
  twist +61 (pronation, at the comfort limit), 18 % need a lean forward; side grasps, SIDE lock: wrist 47 (53 % > 45),
  arm 48 (67 % > 45), 29 % need a lean. Free swivel rings: top wrist 21, but they cannot pass a twist about the pinch
  line to the leader (rejected). Side grasps stay tiring: prefer top grasps where the task allows.
SQUEEZE HANDLE (2026-12-21, user's idea; replaced the rings): handle_score(), bars from the CAD (leader_cad BAR_*),
  grip behind (x -55) or in front (x +68) of the claw, whichever is better per grasp, +-30 deg diagonal grip, the held
  bars not obstacles: top grasps wrist 33 (26 % > 45), arm 27 (18 % > 45), twist +22, 0 % lean; side grasps wrist 20
  (10 % > 45), arm 26 (0 %), twist +3, 5 % lean. (Ideal bars at z -130 for the rear grip: top wrist ~29.)
  Then the user: no grip below the leader's wrist (up_min=-0.26: the held end may point down at most 15 deg). Under
  that rule: front end only (x +68, KEPT): top wrist 40 (18 % no comfortable arm), side 31 (10 %); rear end only: side
  62 % none; both ends: top 36 (3 %), side 29 (5 %).
Run the grasp test: see grasps() / ik_all() / grasp_score() below (slow: ~15 min for 60 grasps)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, math, argparse
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import leader_cad as L
from lib import xf, mesh_arrays, T, Rx, Ry, Rz

UA, FA, WP = 0.30, 0.26, 0.10                  # upper arm, forearm, wrist -> pinch point (m)
R_UA, R_FA, R_PALM = 0.045, 0.032, 0.022
SH_Y = 0.18
MIR = np.diag([1.0, -1.0, 1.0, 1.0])
LIM = {j: (math.radians(lo), math.radians(hi)) for j, par, ch, o, ax, lo, hi, s in L.CHAIN}


def surface_points(s, step=6.0):
    """points spread over a solid's surface, about one per step x step mm (m)"""
    V, F = mesh_arrays(s); tri = V[F]
    a = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1) / 2
    n = np.maximum(1, np.round(a / step ** 2).astype(int)); idx = np.repeat(np.arange(len(F)), n)
    rng = np.random.default_rng(0); u = rng.random((len(idx), 2)); m = u.sum(1) > 1; u[m] = 1 - u[m]
    t = tri[idx]; p = t[:, 0] + u[:, :1] * (t[:, 1] - t[:, 0]) + u[:, 1:] * (t[:, 2] - t[:, 0])
    return np.concatenate([p, V]) / 1000.0


class Leader:
    def __init__(self):
        P, self.ex = L.build()
        self.pts = {}                                           # part -> (link, points in the link frame, m)
        for k, (ln, s) in P.items():
            self.pts[k] = (ln, surface_points(s))
        z0 = L.TABLE_Z + 8.0                                    # the 2020 post
        from lib import box
        self.pts['post'] = ('torso', surface_points(box(L.POST_X - 10, L.POST_X + 10, -10, 10, z0, z0 + L.POST_L), 10.0))
        self.desk_z = L.TABLE_Z / 1000.0
        W0 = L.grip_frames(0.0); self.rc = {}
        for k in 'ab':                                          # bar centre line point (x 0) in its finger frame (m)
            bc = self.ex['_bar_' + k]
            self.rc[k] = (np.linalg.inv(W0['finger_' + k]) @ np.array([0.0, bc[0], bc[1], 1.0]))[:3] / 1000.0

    def frames(self, q):
        """link frames (m) of the LEFT arm for joint angles q (rad)"""
        W = {'torso': np.eye(4)}
        for j, par, ch, o, ax, lo, hi, s in L.CHAIN:
            O = T(*[v / 1000.0 for v in o]); W[ch] = W[par] @ O @ {'x': Rx, 'y': Ry, 'z': Rz}[ax](math.degrees(q[j]))
        for k, v in L.grip_frames(0.0).items():
            v = v.copy(); v[:3, 3] /= 1000.0; W[k] = W['hand'] @ v
        return W

    def cloud(self, q):
        """all leader points (m, torso frame): left arm at q, right arm mirrored, station"""
        W = self.frames(q); out = []
        for k, (ln, p) in self.pts.items():
            M_ = W[ln] if ln != 'torso' else np.eye(4)
            pw = p @ M_[:3, :3].T + M_[:3, 3]; out.append(pw)
            if ln != 'torso': out.append(pw * [1, -1, 1])
            elif k == 'yoke': pass                               # the yoke already holds both cups
        return np.concatenate(out), W

    def grip(self, W):
        """point between the 2 bars (x 0) and the squeeze line (unit, a -> b), torso frame (old ring study: ring centres)"""
        c = [W['finger_' + k][:3, :3] @ self.rc[k] + W['finger_' + k][:3, 3] for k in 'ab']
        g = (c[0] + c[1]) / 2; a = c[1] - c[0]
        return g, a / np.linalg.norm(a), W['hand'][:3, :3]


def seg_dist(P, a, b):
    """distance from points P (n, 3) to the segment a-b"""
    d = b - a; t = np.clip(((P - a) @ d) / max(d @ d, 1e-12), 0, 1)
    return np.linalg.norm(P - (a + t[:, None] * d), axis=1)


def solve(cloud, g, a, H, SH, rest=None, phis=None, hand=None):
    """the most comfortable collision-free arm for this grip, or None. Returns dict of angles."""
    e1 = H[:, 0]; e2 = np.cross(a, e1); e2 /= np.linalg.norm(e2)
    # hand=None: pinch rings (fingertips at g, palm normal f x a, palm width along -a);
    # hand=dict(wp, excl, width, palm_sign): squeeze HANDLE (palm normal along palm_sign * a, palm width along 'width')
    excl = hand['excl'] if hand else 0.03; wp = hand['wp'] if hand else WP
    near = cloud[np.linalg.norm(cloud - g, axis=1) > excl]        # what is in the hand (rings / bars): ignore that bit
    near = near[np.linalg.norm(near - (SH + g) / 2, axis=1) < 0.45]
    best = None
    for ph in (np.radians(np.arange(0, 360, 15)) if phis is None else phis):
        f = math.cos(ph) * e1 + math.sin(ph) * e2                  # finger direction (wrist -> pinch)
        wr = g - wp * f; d = wr - SH; D = np.linalg.norm(d)
        if D > UA + FA - 0.01 or D < 0.12: continue
        u = d / D; aa = (UA ** 2 + D ** 2 - FA ** 2) / (2 * D); h = math.sqrt(max(UA ** 2 - aa * aa, 0))
        p0 = np.cross(u, [0, 0, 1.0]); p0 /= np.linalg.norm(p0) + 1e-12; p1 = np.cross(u, p0)
        palm = np.cross(f, a) if not hand else hand['palm_sign'] * a   # palm normal
        wdir = -a if not hand else hand['width']
        kn = g - (0.05 if not hand else 0.02) * f
        for sw in np.radians(np.arange(-120, 121, 15)):                  # 0 = elbow straight down (p1 = down)
            el = SH + u * aa + (math.cos(sw) * p1 + math.sin(sw) * p0) * h
            ua = (el - SH) / UA; fa = (wr - el) / FA
            lift = math.degrees(math.acos(np.clip(-ua[2], -1, 1)))
            if lift > 110: continue
            wb = math.degrees(math.acos(np.clip(fa @ f, -1, 1)))
            nel = np.cross(ua, fa); ne = np.linalg.norm(nel)
            if ne < 0.2: continue                                    # elbow nearly straight: twist undefined, skip
            nel /= ne; pp = palm - fa * (palm @ fa); pp /= np.linalg.norm(pp) + 1e-12
            tw = math.degrees(math.atan2(np.cross(nel, pp) @ fa, nel @ pp))   # + = pronation (palm down)
            if tw > 85 or tw < -85: continue
            cost = 1.0 * max(wb - 15, 0) + 0.7 * max(lift - 20, 0) + 1.0 * max(tw - 60, 0) + 1.0 * max(-tw - 45, 0)
            if best is not None and cost >= best['cost']: continue
            # collisions: desk, then the leader / station points
            if min(el[2], wr[2]) < cloud_desk + R_FA: continue
            if (seg_dist(near, SH, el) < R_UA).any() or (seg_dist(near, el, wr) < R_FA).any() or \
               (seg_dist(near, wr, kn) < R_PALM).any() or (seg_dist(near, wr + 0.035 * wdir, kn + 0.04 * wdir) < 0.018).any() or \
               (hand is not None and (seg_dist(near, wr - 0.03 * wdir, kn - 0.035 * wdir) < 0.018).any()):
                continue
            best = dict(cost=cost, wrist=wb, lift=lift, twist=tw, elbow=el.copy(), wristp=wr.copy())
    return best


def task_poses(Ld, n, seed=5):
    rng = np.random.default_rng(seed); out = []
    while len(out) < n:
        q = {j: rng.uniform(*LIM[j]) for j in LIM}
        W = Ld.frames(q); g, a, H = Ld.grip(W); jaw = -H[:, 2]
        if g[0] > 0.12 and g[2] < 0.10 and (jaw[2] < -0.8 or jaw[0] > 0.8): out.append(q)
    return out


def score(Ld, poses, SH, rest=None, phis=None):
    R = []
    for q in poses:
        cl, W = Ld.cloud(q); g, a, H = Ld.grip(W); R.append(solve(cl, g, a, H, SH, phis=phis))
    ok = [r for r in R if r]; n = len(R)
    A = np.array([[r['wrist'], r['lift'], r['twist']] for r in ok]) if ok else np.zeros((0, 3))
    E = np.array([r['elbow'] for r in ok]) if ok else np.zeros((0, 3))
    return dict(miss=100 * (n - len(ok)) / n, wrist45=100 * np.mean(A[:, 0] > 45), lift45=100 * np.mean(A[:, 1] > 45),
                lift90=100 * np.mean(A[:, 1] > 90), twist_bad=100 * np.mean((A[:, 2] > 60) | (A[:, 2] < -45)),
                med=np.median(A, 0), elbow=E, A=A)


cloud_desk = L.TABLE_Z / 1000.0


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--sweep', action='store_true'); ap.add_argument('--n', type=int, default=300)
    ap.add_argument('--dx', type=float, default=None); ap.add_argument('--dz', type=float, default=None)
    ap.add_argument('--phi', type=str, default='', help='locked ring angles to try, deg (comma list); empty = free')
    args = ap.parse_args()
    Ld = Leader(); poses = task_poses(Ld, args.n)
    sj = np.array([L.CHAIN[0][3][0], L.CHAIN[0][3][1], L.CHAIN[0][3][2]]) / 1000.0     # leader shoulder joint (left)
    print(f'{len(poses)} task poses; person: shoulder joints {2 * SH_Y:.2f} m apart, arm {UA} + {FA} + {WP} m')
    print('person shoulder vs the leader shoulder joint (behind, above) -> out of reach / blocked, wrist > 45, '
          'upper arm > 45 / > 90, twist outside comfort; medians wrist / upper arm / twist')
    grid = [(dx, dz) for dx in (0.10, 0.15, 0.20, 0.25) for dz in (0.10, 0.0, -0.10, -0.20)] if args.sweep else \
           [(args.dx if args.dx is not None else 0.16, args.dz if args.dz is not None else 0.16)]
    res = []
    for dx, dz in grid:
      for phs in ([None] if not args.phi else [[math.radians(float(v)) + o for o in (-0.1309, 0.0, 0.1309)] for v in args.phi.split(',')]):
        SH = np.array([sj[0] - dx, SH_Y, sj[2] + dz]); r = score(Ld, poses, SH, phis=phs); res.append((dx, dz, r))
        m = r['med']; lab = 'free' if phs is None else f'ring {math.degrees(phs[1]):4.0f}'
        print(f'  {lab} {dx:.2f} behind {dz:+.2f} above: blocked {r["miss"]:5.1f} %  wrist>45 {r["wrist45"]:4.0f} %  '
              f'arm>45 {r["lift45"]:4.0f} %  >90 {r["lift90"]:3.0f} %  twist {r["twist_bad"]:3.0f} %   '
              f'median {m[0]:3.0f} / {m[1]:3.0f} / {m[2]:+4.0f}', flush=True)
    if not args.sweep:
        E = res[0][2]['elbow']
        print('elbow (torso frame, m) 10 / 50 / 90 %:', *[np.round(np.percentile(E[:, i], [10, 50, 90]), 3) for i in range(3)])


if __name__ == '__main__':
    main()


# ------------------------------------------------------------------ grasp-based test (the operator picks the arm pose)
def hand_fk(q):
    M_ = np.eye(4)
    for j, par, ch, o, ax, lo, hi, s in L.CHAIN:
        M_ = M_ @ T(*[v / 1000.0 for v in o]) @ {'x': Rx, 'y': Ry, 'z': Rz}[ax](math.degrees(q[j]))
    return M_


def grasps(Ld, n, seed=7):
    """task grasps the LEFT arm can reach (from random poses): pinch point in front of / below the shoulder, jaws down
    (top grasp, within 25 deg) or forward (side grasp, within 25 deg). Returns (kind, point, jaw dir, jaw-axis dir)"""
    rng = np.random.default_rng(seed); out = []; c = math.cos(math.radians(25))
    while len(out) < n:
        q = {j: rng.uniform(*LIM[j]) for j in LIM}
        W = Ld.frames(q); g, a, H = Ld.grip(W); d = -H[:, 2]
        if g[0] < 0.12 or g[2] > 0.10: continue
        kind = 'top' if d[2] < -c else 'side' if d[0] > c else None
        if kind and sum(k == kind for k, *_ in out) < (2 * n) // 3 + (kind == 'side') * 0 and \
                (kind == 'top' or sum(k == 'side' for k, *_ in out) < n // 3 + 1):
            out.append((kind, g, d, H[:, 1]))
    return out


def ik_all(Ld, p, d, y, starts=24, seed=0):
    """joint solutions (within the limits) putting the pinch point at p, the jaws along d and the jaw axis along +-y"""
    from scipy.optimize import least_squares
    gc = (Ld.rc['a'] + Ld.rc['b']) / 2                          # pinch point in the hand frame (closed): finger frames
    W0 = L.grip_frames(0.0); off = [(W0['finger_' + k][:3, :3] @ Ld.rc[k] * 1000 + W0['finger_' + k][:3, 3]) / 1000 for k in 'ab']
    gh = (off[0] + off[1]) / 2
    names = [c[0] for c in L.CHAIN]; lo = np.array([LIM[j][0] for j in names]); hi = np.array([LIM[j][1] for j in names])
    rng = np.random.default_rng(seed); sols = []
    for sgn in (1, -1):                                          # the jaws are symmetric: both yaws
        yy = sgn * y
        def res(x):
            H = hand_fk(dict(zip(names, x))); g = H[:3, :3] @ gh + H[:3, 3]
            return np.concatenate([(g - p) * 20.0, (-H[:3, 2] - d), (H[:3, 1] - yy)])
        for k in range(starts // 2):
            x0 = rng.uniform(lo, hi); r = least_squares(res, x0, bounds=(lo, hi), xtol=1e-10, ftol=1e-10)
            if np.abs(r.fun).max() < 0.02 and not any(np.abs(r.x - s_).max() < 0.05 for s_ in sols): sols.append(r.x)
    return [dict(zip(names, s_)) for s_ in sols]


def grasp_score(Ld, G, SH, phis=None):
    """per grasp: the best (most comfortable, collision-free) of all its arm solutions"""
    out = []
    for kind, p, d, y in G:
        best = None
        for q in ik_all(Ld, p, d, y):
            cl, W = Ld.cloud(q); g, a, H = Ld.grip(W); r = solve(cl, g, a, H, SH, phis=phis)
            if r and (best is None or r['cost'] < best['cost']): best = r
        out.append((kind, best))
    return out


def report(out, label):
    for kind in ('top', 'side'):
        R = [r for k, r in out if k == kind]; ok = [r for r in R if r]
        if not R: continue
        A = np.array([[r['wrist'], r['lift'], r['twist']] for r in ok]) if ok else np.full((1, 3), np.nan)
        print(f'  {label:22s} {kind:4s}: no comfortable-and-free arm {100 * (len(R) - len(ok)) / len(R):4.0f} %  '
              f'wrist>45 {100 * np.mean(A[:, 0] > 45):3.0f} %  arm>45 {100 * np.mean(A[:, 1] > 45):3.0f} %  '
              f'twist {100 * np.mean((A[:, 2] > 60) | (A[:, 2] < -45)):3.0f} %   median wrist {np.median(A[:, 0]):3.0f} '
              f'arm {np.median(A[:, 1]):3.0f} twist {np.median(A[:, 2]):+4.0f}', flush=True)


# ------------------------------------------------------------------ squeeze-handle study (2026-12-21, user's idea)
def handle_score(Ld, G, SH, off=(-0.055, 0.0, -0.09), tilt=30.0, wp=0.075, up_min=None, palm_bar=None):
    """two bars along the hand x on the two fingers, grip centre at 'off' (hand frame, m); 4 fingers round one bar,
    thumb + palm on the other (either way round); forearm along the leader's hand axis (wrist toward +z_h), the hand may
    tilt +-tilt deg about the squeeze line (diagonal grip). Returns per grasp the best arm, as grasp_score()."""
    out = []
    for kind, p, d, y in G:
        best = None
        for q in ik_all(Ld, p, d, y):
            cl, W = Ld.cloud(q); H = W['hand'][:3, :3]; g = W['hand'][:3, :3] @ np.array(off) + W['hand'][:3, 3]
            if up_min is not None and math.copysign(1.0, off[0]) * H[2, 0] < up_min: continue   # grip end below the wrist
            a = H[:, 1]
            for sgn in ((1, -1) if palm_bar is None else (-1,) if palm_bar == 'a' else (1,)):   # palm on bar a: normal -y_h
                # f = cos(ph) x_h + sin(ph) (a x x_h); -z_h (wrist toward +z_h) is ph = 90 deg for a = +y_h
                e2 = np.cross(a, H[:, 0]); ph0 = math.atan2(-H[:, 2] @ e2, -H[:, 2] @ H[:, 0])
                phis = [ph0 + math.radians(t) for t in np.arange(-tilt, tilt + 0.1, 10.0)]
                r = solve(cl, g, a, H, SH, phis=phis, hand=dict(wp=wp, excl=0.045, width=H[:, 0], palm_sign=sgn))
                if r and (best is None or r['cost'] < best['cost']): best = r
        out.append((kind, best))
    return out
