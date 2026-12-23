"""Voxel FEA of the printable mini arm parts (arm_cad.py), with the repo's voxel_fea.py. Left arm (the right is its mirror).
Each part in its link frame (mm), PETG (E 1800, nu 0.35); stand-ins x50 stiffer: the servo that loads it, the 6808s, the rail.
Fixed: where the part hangs on its parent (horn screws: prong discs r <= 10; hubs: the bearing seats). Loads from mini.urdf
(masses of everything beyond, payload at the TCP), as the shoulder-block study: 1.3 g + 3 m/s2 braking, a 50 N crash on the
stretched hand, and the elbow stall (3.8 N m against an obstacle, through the gears). Strength: PETG 30 MPa along the layers,
15 MPa across: SF given for the best of the 3 print orientations (layers normal to x, y or z) and for the one in the README.
    python checks/fea_arm.py [h_mm=1.5] [part ...]"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import sys, os, math, time
import numpy as np
import xml.etree.ElementTree as ET
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import arm_cad as A
import voxel_fea as VF
from lib import xf, cyl, ring, union, T

PETG, PETG_Z, STIFF, G, DYN_G, DYN_A, PAY = 30.0, 15.0, 50.0, 9.81, 1.3, 3.0, 0.3
args = [a for a in sys.argv[1:]]
h = float(args.pop(0)) if args and args[0].replace('.', '').isdigit() else 1.5
ONLY = set(args)
# print orientation (layer normal, link frame) as listed in the README
PRINT_N = {'shoulder_frame': 'x', 'upper_arm': 'x', 'forearm': 'y', 'wrist_fork': 'x', 'hand': 'x', 'wrist_block': 'y'}
# a crash cannot put more than the joint's back-drive torque (~2 x stall) about the axis of the servo that loads the part
CAP = {'shoulder_bracket': (0, 7600.0), 'forearm': (2, 3800.0), 'wrist_block': (1, 3800.0), 'wrist_fork': (0, 3800.0), 'upper_arm': (1, 7600.0)}

# ---------------------------------------------------------------- URDF statics
R_ = ET.parse(os.path.join(HERE, 'mini.urdf')).getroot()
Jm = {j.find('child').get('link'): j for j in R_.findall('joint')}
LK = {l.get('name'): l for l in R_.findall('link')}
f3 = lambda s: [float(v) for v in s.split()]


def Tm(xyz, rpy):
    a, b_, c = rpy; ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b_), math.sin(b_), math.cos(c), math.sin(c)
    M = np.eye(4); M[:3, :3] = np.array([[cc, -sc, 0], [sc, cc, 0], [0, 0, 1]]) @ np.array([[cb, 0, sb], [0, 1, 0], [-sb, 0, cb]]) @ np.array([[1, 0, 0], [0, ca, -sa], [0, sa, ca]]); M[:3, 3] = xyz; return M


def rot(a, q):
    a = np.array(a) / np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]]); M = np.eye(4); M[:3, :3] += math.sin(q) * K + (1 - math.cos(q)) * K @ K; return M


def fk(link, q):
    ch = []
    while link in Jm: ch.append(Jm[link]); link = Jm[link].find('parent').get('link')
    M = np.eye(4)
    for j in ch[::-1]:
        o = j.find('origin'); M = M @ Tm(f3(o.get('xyz')), f3(o.get('rpy')))
        if j.get('type') == 'revolute': M = M @ rot(f3(j.find('axis').get('xyz')), q.get(j.get('name'), 0))
    return M


def sub(l): return [l] + sum((sub(c) for c, j in Jm.items() if j.find('parent').get('link') == l), [])


def wrench(child, frame_link, O_mm, q, g=1.0, acc=(0, 0), crash=0.0):
    """force (N) + moment (N mm, about O_mm) that the subtree from `child` (+ payload) puts on its parent, in frame_link"""
    Tf = np.linalg.inv(fk(frame_link, q)); Rw = Tf[:3, :3]
    F = np.zeros(3); Mo = np.zeros(3); O = np.asarray(O_mm) / 1000.0
    pts = []
    for ln in sub(child):
        i = LK[ln].find('inertial')
        if i is None: continue
        Mw = Tf @ fk(ln, q); pts.append((float(i.find('mass').get('value')), Mw[:3, :3] @ np.array(f3(i.find('origin').get('xyz'))) + Mw[:3, 3]))
    tcp = (Tf @ fk('left_tcp', q))[:3, 3]; pts.append((PAY, tcp))
    for mm, p in pts:
        f = Rw @ (mm * np.array([acc[0], acc[1], -G * g])); F += f; Mo += np.cross(p - O, f)
    if crash: f = Rw @ np.array([0, 0, -crash]); F += f; Mo += np.cross(tcp - O, f)
    return F, Mo * 1000.0


D = math.radians
CASES = [('forward, braking fwd', {'left_shoulder_pitch': -D(90)}, dict(g=DYN_G, acc=(DYN_A, 0))),
         ('forward, braking sideways', {'left_shoulder_pitch': -D(90)}, dict(g=DYN_G, acc=(0, DYN_A))),
         ('out to the side, braking sideways', {'left_shoulder_roll': D(90)}, dict(g=DYN_G, acc=(0, DYN_A))),
         ('forward, wrist down, braking fwd', {'left_shoulder_pitch': -D(90), 'left_wrist_pitch': D(90)}, dict(g=DYN_G, acc=(DYN_A, 0))),
         ('CRASH 50 N down on the stretched hand', {'left_shoulder_pitch': -D(90)}, dict(crash=50.0))]


# ---------------------------------------------------------------- parts: (link in arm_cad, part names, URDF link, child link, O, fixed fn, load stand-in, extra)
def setups(P, F):
    def sv(k):                                   # servo stand-in + the clamp's pocket filled (the 0.2 mm play would leave it loose)
        Fs = F[k][1]
        return union([A.sv(Fs), xf(A.box(-35.5, -17.9, -12.9, 12.9, -16.3, 16.3), Fs)])
    S2u = A.T(*[-v for v in A.ROLL]) @ F['S2'][1]
    brg = lambda y0, y1, x, z: xf(ring(20.0, 26.0, 0, y1 - y0), A.onY(x, z) @ A.T(0, 0, y0))
    hub_fix = lambda zones: (lambda X: np.any([(X[:, 1] >= a - 0.01) & (X[:, 1] <= b + 0.01) for a, b in zones], 0) &
                             (np.abs(np.hypot(X[:, 0], X[:, 2]) - A.HUB_R) <= 1.6 * h))   # the hub's outer skin only
    yo = A.SHY
    brgx = lambda x0: xf(ring(20.0, 26.0, 0, A.BRG_W), A.onX(A.ROLL[1], A.ROLL[2]) @ A.T(0, 0, x0))
    return {
        # v17: hub + roll frame (screwed: modelled as one); the upper arm's loads enter through the 2 roll bearings + the roll servo
        'shoulder_bracket': dict(link='shoulder', parts=['shoulder_hub', 'shoulder_frame'], urdf='left_shoulder', child='left_upper_arm', O=A.ROLL,
                                 fixed=hub_fix([(A.RIBS[0][0] - yo, A.RIBS[0][1] - yo), (A.RIBS[1][0] - yo, A.RIBS[1][1] - yo)]),
                                 load=[brgx(A.RPL[0][0] + 1.0), brgx(A.RPL[1][0]), sv('S2')]),
        'upper_arm': dict(link='upper_arm', parts=['upper_arm', 'roll_sector'], urdf='left_upper_arm', child='left_forearm', O=(0, 0, -A.EZ),
                          # + the screwed PETG roll sector (modelled as one; PETG values throughout). Held at the core's end faces (on the
                          # bearing inner races) and at the sector teeth that mesh at roll 0
                          fixed=lambda X: ((np.hypot(X[:, 1], X[:, 2]) <= A.COLLAR_R + 0.5) & ((X[:, 0] <= A.RPL[0][1] + 1.6 * h) | (X[:, 0] >= A.RPL[1][0] - 1.6 * h))) |
                                          ((np.hypot(X[:, 1], X[:, 2]) >= 28.0) & (X[:, 2] > 0) & (np.abs(X[:, 1]) <= 6.0)),
                          load=[brg(A.EPL[0][1] - A.BRG_W, A.EPL[0][1], 0, -A.EZ), brg(A.EPL[1][0], A.EPL[1][0] + A.BRG_W, 0, -A.EZ)],
                          gear=dict(servo=sv('S3'), mesh=(0, (A.EG[0] + A.EG[1]) / 2, -A.EZ + 30.0), sign=+1)),
        'forearm': dict(link='forearm', parts=['forearm', 'forearm_cheek'], urdf='left_forearm', child='left_forearm_lower', O=(0, 0, -A.FR),
                        fixed=hub_fix([(A.EPL[0][1] - A.BRG_W, A.EPL[0][1]), (A.EPL[1][0], A.EPL[1][0] + A.BRG_W)]), load=[sv('S4')]),
        'wrist_block': dict(link='forearm_lower', parts=['wrist_block'], urdf='left_forearm_lower', child='left_wrist', O=(0, 0, A.WRZ),
                            fixed=lambda X: (np.hypot(X[:, 0], X[:, 1]) <= 11.0) & (X[:, 2] >= -0.01), load=[sv('S5')]),
        'wrist_fork': dict(link='wrist', parts=['wrist_fork'], urdf='left_wrist', child='left_hand', O=(0, 0, -A.PP),
                           fixed=lambda X: (np.hypot(X[:, 0], X[:, 2]) <= 10.0) & (((X[:, 1] >= A.PR_B[0]) & (X[:, 1] <= A.PR_B[1])) | ((X[:, 1] >= A.PR_T[0]) & (X[:, 1] <= A.PR_T[1]))),
                           load=[sv('S6')]),
        # gripper (twin claw): the TCP load enters the palm at its 3 pivot pins and the gripper servo (crank_b on its horn)
        'hand': dict(link='hand', parts=['hand'], urdf='left_hand', child='left_finger_a', O=(0, 0, A.TCP_Z),
                     fixed=lambda X: (np.hypot(X[:, 1], X[:, 2]) <= 10.0) & (((X[:, 0] >= A.PR_B[0]) & (X[:, 0] <= A.PR_B[1])) | ((X[:, 0] >= A.PR_T[0]) & (X[:, 0] <= A.PR_T[1]))),
                     load=[union([A.xcyl(2.6, A.XR[0] - 0.5, A.XC[1], y=y_, z=A.ZP) for y_ in (A.GP, A.GP + A.GS, -A.GP - A.GS)]), sv('S7')],
                     tcp_only=True),
    }


def run(name, S, P):
    t0 = time.time()
    body = union([P[(S['link'], n)]['solid'] for n in S['parts']])
    bb = body.bounding_box(); o = (bb[0] - 40 * h, bb[1] - 40 * h, bb[2] - 40 * h)
    vb = VF.voxelize(body, h, o)
    key = lambda v: (v[:, 0].astype(np.int64) + 5000) * 10 ** 8 + (v[:, 1] + 5000) * 10 ** 4 + (v[:, 2] + 5000)
    stands = list(S['load']) + ([S['gear']['servo']] if 'gear' in S else [])
    vs, taken = [], key(vb)
    for s in stands:
        v = VF.voxelize(s, h, o); v = v[~np.isin(key(v), taken)]; vs.append(v); taken = np.r_[taken, key(v)]
    vox = np.vstack([vb] + vs); nb = len(vb)
    m = VF.Model(vox, h, o, scale=np.r_[np.ones(nb), np.full(len(vox) - nb, STIFF)])
    X = m.xyz; bn = np.unique(m.conn[:nb])
    fixed = bn[S['fixed'](X[bn])]
    m.factor(fixed, method='direct')
    groups, i0 = [], nb
    for v in vs:
        groups.append(np.setdiff1d(np.unique(m.conn[i0:i0 + len(v)]), bn)); i0 += len(v)
    nl = len(S['load'])
    load_nodes = np.unique(np.concatenate(groups[:nl]))
    print(f'\n=== {name}: {nb} voxels ({nb * h ** 3 / 1000:.0f} cm3, CAD {body.volume() / 1000:.0f}), fixed nodes {len(fixed)}, '
          f'{3 * len(X)} DOF ({time.time() - t0:.0f} s)', flush=True)
    C = m.cen[:nb]
    cases = list(CASES)
    if 'gear' in S: cases.append(('STALL 3.8 N m at the elbow (forearm blocked)', {'left_shoulder_pitch': -D(90)}, dict(stall=3800.0)))
    worst = []
    for lab, q, kw in cases:
        kw = dict(kw); stall = kw.pop('stall', None)
        if S.get('tcp_only'):
            Tf = np.linalg.inv(fk(S['urdf'], q)); Rw = Tf[:3, :3]
            g_, acc = kw.get('g', 1.0), kw.get('acc', (0, 0))
            Fv = Rw @ (PAY * np.array([acc[0], acc[1], -G * g_])) + (Rw @ np.array([0, 0, -kw['crash']]) if kw.get('crash') else 0)
            Fw, Mw = Fv, np.zeros(3)
        else:
            Fw, Mw = wrench(S['child'], S['urdf'], S['O'], q, **kw)
        if name in CAP:
            ax_, cap = CAP[name]; Mw = Mw.copy(); Mw[ax_] = float(np.clip(Mw[ax_], -cap, cap))
        Fn = np.zeros((len(X), 3))
        if 'gear' in S:
            # the elbow torque (about y) goes 40 T -> 20 T -> elbow servo -> its clamp; the bearings carry the rest
            O_ = np.array(S['O'], float); P_ = np.array(S['gear']['mesh'], float)
            My = Mw[1] if stall is None else stall
            Fx = My / (P_[2] - O_[2]); Fg = np.array([Fx, 0.0, abs(Fx) * math.tan(D(20))])   # on the pinion (radial: away)
            if stall is None: Fb, Mb = Fw - Fg, Mw - np.cross(P_ - O_, Fg)
            else: Fb, Mb = -Fg, np.zeros(3)                                                     # stall: a couple, obstacle ignored
            Fn[load_nodes] += VF.rbe3(X, load_nodes, Fb, Mb, O_)
            Fn[groups[-1]] += VF.rbe3(X, groups[-1], Fg, np.zeros(3), P_)
        else:
            Fn[load_nodes] += VF.rbe3(X, load_nodes, Fw, Mw, np.array(S['O'], float))
        u = m.solve(Fn); Sg = m.stress(u)[:nb]; vm = VF.von_mises(Sg)
        il = {ax: np.sqrt(np.maximum(Sg[:, i], 0) ** 2 + 3 * (Sg[:, j] ** 2 + Sg[:, k] ** 2)) for ax, i, j, k in (('x', 0, 4, 5), ('y', 1, 3, 5), ('z', 2, 3, 4))}
        p99 = lambda a: np.percentile(a, 99.5)
        sf = {ax: min(PETG / p99(vm), PETG_Z / max(p99(il[ax]), 1e-9)) for ax in il}
        best = max(sf, key=sf.get); pn = PRINT_N.get(name, best)
        iv = int(np.argmax(vm))
        dmax = np.abs(u[np.unique(m.conn[:nb])]).max()
        print(f'  {lab:46s} F {np.round(Fw, 1)} N  M {np.round(Mw / 1000, 2)} N m | vM 99.5% {p99(vm):5.2f} max {vm.max():5.2f} MPa at '
              f'{np.round(C[iv]).astype(int)} | SF (99.5 %) print {pn}: {sf[pn]:4.1f}  best {best}: {sf[best]:4.1f} | max move {dmax:.2f} mm', flush=True)
        worst.append((lab, sf[pn], vm.max()))
    return worst


if __name__ == '__main__':
    P = A.build(); F = A.frames()
    SU = setups(P, F); out = {}
    for name, S in SU.items():
        if ONLY and name not in ONLY: continue
        out[name] = run(name, S, P)
    print('\nsummary (lowest SF over the cases, print orientation of the README):')
    for n, w in out.items():
        lab, sf, mx = min(w, key=lambda t: t[1])
        print(f'  {n:18s} SF {sf:4.1f}  ({lab})')
