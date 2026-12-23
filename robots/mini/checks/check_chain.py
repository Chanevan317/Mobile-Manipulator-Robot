"""Checks for mini v0's arms / torso (no simulator): masses, print sizes, static torques, self-collision sweeps, cable runs.
Run: python checks/check_mini.py   (imports build_mini.py, which rebuilds the URDF + meshes)"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import math, itertools, numpy as np, io, contextlib
with contextlib.redirect_stdout(io.StringIO()):
    import build_mini as B
R = B.R; D = math.radians; G = 9.81
J = {j.find('child').get('link'): j for j in B.robot.findall('joint')}
def T(xyz, rpy):
    a, b, c = rpy
    Rx = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]]); Ry = np.array([[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]])
    Rz = np.array([[math.cos(c), -math.sin(c), 0], [math.sin(c), math.cos(c), 0], [0, 0, 1]]); M = np.eye(4); M[:3, :3] = Rz @ Ry @ Rx; M[:3, 3] = xyz; return M
def rot(a, q):
    a = np.array(a) / np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]]); M = np.eye(4); M[:3, :3] = np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K; return M
def fk(link, q, upto=False):
    ch = []
    while link in J: ch.append(J[link]); link = J[link].find('parent').get('link')
    M = np.eye(4)
    for j in ch[::-1]:
        o = j.find('origin'); M = M @ T([float(v) for v in o.get('xyz').split()], [float(v) for v in o.get('rpy').split()])
        if j.get('type') != 'fixed':
            ax = [float(v) for v in j.find('axis').get('xyz').split()]; v = q.get(j.get('name'), 0.0)
            if j.get('type') == 'prismatic': Dm = np.eye(4); Dm[:3, 3] = np.array(ax) * v; M = M @ Dm
            else: M = M @ rot(ax, v)
    return M
def jframe(jname, q):
    """world frame of a joint (after its origin, before its motion) + its axis in world"""
    j = [x for x in B.robot.findall('joint') if x.get('name') == jname][0]
    P = fk(j.find('parent').get('link'), q); o = j.find('origin')
    M = P @ T([float(v) for v in o.get('xyz').split()], [float(v) for v in o.get('rpy').split()])
    ax = M[:3, :3] @ np.array([float(v) for v in j.find('axis').get('xyz').split()]); return M[:3, 3], ax
def subtree(link):
    out = [link]
    for c, j in J.items():
        if j.find('parent').get('link') == link: out += subtree(c)
    return out
def inert(ln):
    i = B.LINKS[ln].find('inertial'); return float(i.find('mass').get('value')), np.array([float(v) for v in i.find('origin').get('xyz').split()])

D = math.radians
def wman(ln, q):
    M = fk(ln, q); return R.batch_boolean([m.transform(M[:3, :]) for m, _ in B.GEOM[ln]], __import__('manifold3d').OpType.Add)
print('=== drag chain + cables vs robot, lifts 0 / 0.35 / 0.6 / 0.871')
import manifold3d as m3
CX, Z0 = B.CX, B.Z0
fixed = {'post_4040': B.box(CX - 0.060, CX - 0.020, -0.020, 0.020, B.EM_TOP + 0.008, Z0 + 0.10),
         'foot_plate': B.box(CX - 0.095, CX + 0.015, -0.070, 0.070, B.EM_TOP, B.EM_TOP + 0.008),
         'tote': B.box(*B.TOTE['x'], *B.TOTE['y'], B.TOTE['z0'], B.TOTE['z0'] + B.TOTE['depth']),
         'beam': B.box(CX - 0.020, CX + 0.020, -0.040, 0.040, Z0, Z0 + 1.0),
         'end_mounts': B.box(CX - 0.020, CX + 0.030, -0.040, 0.040, Z0 + 0.990, Z0 + 1.012) + B.box(CX - 0.020, CX + 0.030, -0.040, 0.040, Z0 - 0.058, Z0 + 0.010),
         'motor': B.box(CX - 0.0157, CX + 0.0407, -0.0282, 0.0282, Z0 - 0.108, Z0 - 0.031),
         'top_plate': B.box(-0.275, 0.275, -0.19, 0.19, 0.165, 0.168)}
eb = B.EB
cab_base = B.cable([(B.XF, 0.060, B.CH_FIX), (B.XF, 0.060, B.CH_FIX + 0.012), (0.090, 0.032, B.CH_FIX + 0.012), (0.090, 0.032, 0.195), (0.090, 0.078, 0.195), (0.090, 0.078, eb[5] - 0.004)])
fb = B.box(B.XF - B.CH_H / 2, B.XF + B.CH_H / 2, 0.020, B.CH_Y[0], B.CH_FIX - 0.010, B.CH_FIX + 0.005) + B.box(B.XF - B.CH_H / 2, CX - 0.020, 0.020, 0.040, B.CH_FIX - 0.010, B.CH_FIX + 0.005)
tn = [v.get('name') for v in B.LINKS['torso'].findall('visual')]
for lift in (0.0, 0.35, 0.6, 0.871):
    ch, zl = B.drag_chain(lift)
    q0 = {'lift': lift}; Mt = fk('torso', q0)
    car = B.box(CX - 0.0005, CX + 0.0276, -0.0625, 0.0625, -0.0625, 0.0625).translate((0, 0, B.ZC0 + lift))
    tor_parts = {n: m.transform(Mt[:3, :]) for (l, n), m in B.NAMED.items() if l == 'torso' and n not in ('chain_bracket', 'cable_in') and not n.startswith('cables_')}
    tor = R.batch_boolean(list(tor_parts.values()), m3.OpType.Add)
    brk = B.NAMED[('torso', 'chain_bracket')].transform(Mt[:3, :])
    xm_t = B.XM - B.XT
    cin = B.cable(B.CABLE_IN).transform(Mt[:3, :])
    movers = {'chain': ch, 'cable_base': cab_base, 'fixed_bracket': fb, 'torso_bracket': brk, 'cable_in': cin}
    others = dict(fixed, carriage=car, torso=tor)
    hits = []
    for a, A in movers.items():
        for b, Bm in others.items():
            if (a, b) in (('fixed_bracket', 'beam'), ('torso_bracket', 'torso'), ('cable_in', 'torso'), ('cable_base', 'top_plate')): continue
            v = (A ^ Bm).volume() * 1e9
            if v > 1: hits.append((a, b, round(v)))
    # chain vs the other movers (cable / brackets may only touch at their ends)
    for pose_name, pq in (('arm hanging', {}), ('arm swung back +30', {'left_shoulder_pitch': D(30)}), ('back +30, elbow -90', {'left_shoulder_pitch': D(30), 'left_elbow_pitch': D(-90)}),
                          ('arm forward', {'left_shoulder_pitch': D(-90)})):
        q = dict(q0, **pq)
        for ln in ('left_shoulder', 'left_upper_arm', 'left_forearm', 'left_forearm_lower', 'left_wrist', 'left_hand', 'left_finger_a', 'left_finger_b'):
            W = wman(ln, q)
            for a, A in movers.items():
                v = (W ^ A).volume() * 1e9
                if v > 1: hits.append((pose_name, ln[5:], a, round(v)))
    print(f'  lift {lift:5.3f}: loop centre z {zl:.3f} (bottom {zl - B.CH_R - B.CH_H / 2:.3f})', hits or 'clear')
