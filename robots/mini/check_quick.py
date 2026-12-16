"""Checks for mini v0's arms / torso (no simulator): masses, print sizes, static torques, self-collision sweeps, cable runs.
Run: python check_mini.py   (imports build_mini.py, which rebuilds the URDF + meshes)"""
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

names=['left_shoulder_pitch']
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
for jn, ln, lo, hi, base in (('left_shoulder_roll', 'left_upper_arm', 0, 100, b0), ('left_elbow_pitch', 'left_forearm', -115, 0, b0),
        ('left_forearm_roll', 'left_forearm_lower', -120, 120, b0), ('left_wrist_pitch', 'left_wrist', -100, 100, b0),
        ('left_wrist_pan', 'left_hand', -90, 55, b0), ('head_tilt', 'head', -20, 60, b0), ('head_pan', 'neck', -90, 90, b0),
        ('left_shoulder_pitch', 'left_shoulder', -150, 30, b0)):
    h = check(jn, ln, lo, hi, base, 10)
    print(f'  {jn:20s} {lo:5d}..{hi:4d}: ' + ('clear' if not h else 'HITS ' + str(h[:6])))
f = check('left_finger_a', 'left_finger_a', 0.0, 0.028, b0, 0.007); print('  finger_a 0..28 mm:', 'clear' if not f else f)

tor = wman('torso', {'lift': 0.4})
for t in (-20, 0, 30, 60):
    for pn in (-90, 0, 90):
        q = {'lift': 0.4, 'head_tilt': D(t), 'head_pan': D(pn)}
        v = sum((wman(l, q) ^ tor).volume() * 1e9 for l in ('head',))
        if v > 1: print('  head vs torso at tilt', t, 'pan', pn, round(v), 'mm3')
print('  head vs torso: done')
print('=== torso inside: overlapping parts > 1 mm3 (glued / screwed joints between printed parts expected)')
names_t = [v.get('name') for v in B.LINKS['torso'].findall('visual')]
it = B.GEOM['torso']; bad = []
for (i, (a, ka)), (j, (b, kb)) in itertools.combinations(enumerate(it), 2):
    v = (a ^ b).volume() * 1e9
    if v > 1: bad.append((names_t[i], names_t[j], round(v)))
print('  ', bad or 'none')
print('=== shoulder link (hub, gear40) vs torso parts over shoulder pitch -150..30')
sh = [v.get('name') for v in B.LINKS['left_shoulder'].findall('visual')]
hits = set()
for d in range(-150, 31, 15):
    q = {'lift': 0.4, 'left_shoulder_pitch': D(d)}; Ms = fk('left_shoulder', q); Mt = fk('torso', q)
    for i, (a, _) in enumerate(B.GEOM['left_shoulder']):
        A = a.transform(Ms[:3, :])
        for j, (b, _) in enumerate(B.GEOM['torso']):
            v = (A ^ b.transform(Mt[:3, :])).volume() * 1e9
            if v > 1: hits.add((sh[i], names_t[j], round(v)))
print('  ', sorted(hits) or 'none')
print('=== arm vs torso: shoulder pitch -150..30 step 10, roll 0 / 45 / 100, elbow 0 / -90 / -115')
for roll in (0, 45, 100):
    for el in (0, -90, -115):
        hits = []
        for d in range(-150, 31, 10):
            q = {'lift': 0.4, 'left_shoulder_pitch': D(d), 'left_shoulder_roll': D(roll), 'left_elbow_pitch': D(el)}
            T_ = wman('torso', q)
            for ln in ('left_upper_arm', 'left_forearm', 'left_forearm_lower', 'left_wrist', 'left_hand', 'left_finger_a', 'left_finger_b'):
                v = (wman(ln, q) ^ T_).volume() * 1e9
                if v > 1: hits.append((d, ln[5:], round(v)))
        print(f'  roll {roll:3d} elbow {el:4d}:', hits or 'clear')
