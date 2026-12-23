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

print('=== 1. masses (printed PLA at %.0f kg/m3 + servos %.0f g + bought parts) and print sizes (A1 bed 256 mm)' % (B.RHO, B.S_M * 1000))
arm_links = ['left_shoulder', 'left_upper_arm', 'left_forearm', 'left_forearm_lower', 'left_wrist', 'left_hand', 'left_finger_a', 'left_finger_b']
tot = 0
for ln in ['torso', 'neck', 'head'] + arm_links:
    m, c = inert(ln); tot += m if ln.startswith('left') else 0
    pr = [man for man, k in B.GEOM.get(ln, []) if k == 'print']
    sz = max((max(np.array(x.bounding_box()[3:]) - np.array(x.bounding_box()[:3])) for x in pr), default=0)
    ns = sum(1 for _, k in B.GEOM.get(ln, []) if k == 'servo')
    print(f'  {ln:16s} {m*1000:6.0f} g  servos {ns}  largest printed part {sz*1000:4.0f} mm {"OK" if sz < 0.250 else "TOO BIG"}')
print(f'  one arm total {tot*1000:.0f} g')

print('\n=== 2. static torque (gravity), worst over sampled poses, payload at the TCP; limits STS3215 C001 stall 1.9 N m (shoulder pitch 2:1 = 3.8)')
names = ['left_shoulder_pitch', 'left_shoulder_roll', 'left_elbow_pitch', 'left_wrist_pitch', 'left_wrist_pan']
lim = {n: (float([x for x in B.robot.findall('joint') if x.get('name') == n][0].find('limit').get('lower')),
           float([x for x in B.robot.findall('joint') if x.get('name') == n][0].find('limit').get('upper'))) for n in names}
stall = {'left_wrist_pan': 1.9, 'left_shoulder_pitch': 3.8, 'left_shoulder_roll': 1.9, 'left_elbow_pitch': 1.9, 'left_wrist_pitch': 1.9}
child = {'left_shoulder_pitch': 'left_shoulder', 'left_shoulder_roll': 'left_upper_arm', 'left_elbow_pitch': 'left_forearm', 'left_wrist_pitch': 'left_wrist', 'left_wrist_pan': 'left_hand'}
grid = {n: np.linspace(*lim[n], 7) for n in names}
for pay in (0.0, 0.10, 0.20):
    worst = {n: 0.0 for n in names}
    for vals in itertools.product(*grid.values()):
        q = dict(zip(names, vals)); q['lift'] = 0.3
        for n in names:
            p0, ax = jframe(n, q); tau = 0.0
            for ln in subtree(child[n]):
                if ln not in B.LINKS or B.LINKS[ln].find('inertial') is None: continue
                m, c = inert(ln); Mw = fk(ln, q); pc = Mw[:3, :3] @ c + Mw[:3, 3]
                tau += np.cross(pc - p0, [0, 0, -m * G]) @ ax
            pt = fk('left_tcp', q)[:3, 3]; tau += np.cross(pt - p0, [0, 0, -pay * G]) @ ax
            worst[n] = max(worst[n], abs(tau))
    print(f'  payload {pay*1000:3.0f} g: ' + '  '.join(f'{n[5:]} {worst[n]:.2f} N m ({100*worst[n]/stall[n]:.0f} %)' for n in names))

print('\n=== 3. clearance: each moving arm / head part vs its parent + grandparent over its range (mesh overlap > 1 mm3)')
PAR = {c: J[c].find('parent').get('link') for c in J}
def wman(ln, q):
    M = fk(ln, q); return R.batch_boolean([m.transform(M[:3, :]) for m, _ in B.GEOM[ln]], __import__('manifold3d').OpType.Add)
def check(jn, ln, lo, hi, base, step):
    hits = []
    others = [o for o in (PAR.get(ln), PAR.get(PAR.get(ln, ''), '')) if o in B.GEOM]
    for d in np.arange(lo, hi + 0.01, step):
        q = dict(base); q[jn] = D(d) if 'finger' not in jn else d; A = wman(ln, q)
        for o in others:
            v = (A ^ wman(o, q)).volume() * 1e9
            if v > 1: hits.append((round(float(d)), o, round(v)))
    return hits
b0 = {'lift': 0.4}
for jn, ln, lo, hi, base in (('left_shoulder_roll', 'left_upper_arm', -10, 100, b0), ('left_elbow_pitch', 'left_forearm', -140, 0, b0),
        ('left_forearm_roll', 'left_forearm_lower', -120, 120, b0), ('left_wrist_pitch', 'left_wrist', -100, 100, b0),
        ('left_wrist_pan', 'left_hand', -90, 90, b0), ('head_tilt', 'head', -30, 30, b0), ('head_pan', 'neck', -90, 90, b0),
        ('left_shoulder_pitch', 'left_shoulder', -150, 30, b0)):
    h = check(jn, ln, lo, hi, base, 10)
    print(f'  {jn:20s} {lo:5d}..{hi:4d}: ' + ('clear' if not h else 'HITS ' + str(h[:6])))
f = check('left_finger_a', 'left_finger_a', 0.0, 0.028, b0, 0.007); print('  finger_a 0..28 mm:', 'clear' if not f else f)
print('\n=== 4. servo cable runs (stock 200 mm daisy-chain cables), connector = servo back end; length = longest straight')
print('       distance over the joint range between the two connectors x 1.25 (routing) + 15 mm per crossed joint (loop)')
def conn(ln, name, q):
    for man, k in B.GEOM[ln]:
        pass
    return None
SERVOS = [('torso', 0), ('left_shoulder', 0), ('left_upper_arm', 0), ('left_forearm', 0), ('left_forearm_lower', 0), ('left_wrist', 0), ('left_hand', 0)]
def back_point(ln):
    s = [m for m, k in B.GEOM[ln] if k == 'servo']
    s = s[0] if ln != 'torso' else s[0]          # torso: the left shoulder servo is the first one
    bb = np.array(s.bounding_box()); c = (bb[:3] + bb[3:]) / 2
    return c
board = np.array([B.W + 0.008, 0.0, -0.035])
chain = [('board', 'torso', board)] + [(ln, ln, back_point(ln)) for ln, _ in SERVOS]
cross = {('board', 'torso'): 0, ('torso', 'left_shoulder'): 1, ('left_shoulder', 'left_upper_arm'): 1, ('left_upper_arm', 'left_forearm'): 1,
         ('left_forearm', 'left_forearm_lower'): 1, ('left_forearm_lower', 'left_wrist'): 1, ('left_wrist', 'left_hand'): 1}
samples = [dict(zip(names, v)) for v in itertools.product(*[np.linspace(*lim[n], 3) for n in names])]
for (a, la, pa), (b, lb, pb) in zip(chain, chain[1:]):
    dmax = 0
    for q in samples:
        q['lift'] = 0.3
        A = fk(la, q) @ np.append(pa, 1); Bp = fk(lb, q) @ np.append(pb, 1); dmax = max(dmax, np.linalg.norm(A[:3] - Bp[:3]))
    L = dmax * 1.25 + 0.015 * cross.get((la if a != 'board' else 'board', lb), 1)
    print(f'  {a:15s} -> {b:15s} {L*1000:4.0f} mm  {"OK (200)" if L <= 0.19 else "LONG: 200 tight" if L <= 0.21 else "needs a longer cable"}')
