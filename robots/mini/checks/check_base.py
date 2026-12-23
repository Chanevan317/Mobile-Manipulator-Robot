"""Tipping / leaning / strength check of the mini on its EasyMech base (mini.urdf as designed), 2026-12-23.
Run (from robots/mini): python checks/check_base.py      (~1 min; no simulator)

 1. masses + centre of mass (URDF masses + the base_link parts the URDF leaves at ~0 kg: post, foot plate, tote).
 2. tipping, rigid base on its 4 wheel contacts: worst COM over random poses; push at the top of the robot that tips it;
    braking / accelerating limit; floor slope that tips it; wheel loads.
 3. strength of the column mount (column -> C-Beam bolts -> 4040 post -> post-to-plate joint -> 8 mm foot plate ->
    T-nut bolts into the EasyMech rails) under: A a 20 N push at the top + both arms forward, B a 1 m/s2 stop with the lift
    at the top, C a 50 N shove. Hand formulas (beam bending, bolt pairs); material values conservative.
 4. how far the top of the robot moves (post + C-Beam bending; suspension springs NOT included: unknown rate).
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, math
import numpy as np
import xml.etree.ElementTree as ET
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
from guide_render import Scene

G = 9.81
rng = np.random.default_rng(5)
S = Scene('mini.urdf')
root = ET.parse(os.path.join(HERE, 'mini.urdf')).getroot()
LIM = {j.get('name'): (float(j.find('limit').get('lower')), float(j.find('limit').get('upper')))
       for j in root.findall('joint') if j.get('type') in ('revolute', 'prismatic')}
LIFT_MAX = LIM['lift'][1]
# geometry (m, base frame) from build_mini.py
CX, Z0, EM_TOP = 0.16, 0.30, 0.168
WHEEL = (0.215, 0.2675)                      # contact points +-x, +-y
POST = dict(x=(0.100, 0.140), z=(EM_TOP + 0.008, Z0 + 0.10))          # 4040 on the beam's closed face
FOOT = dict(x=(0.065, 0.175), y=(-0.070, 0.070), t=0.008)
# parts the URDF draws on base_link with ~0 kg (ESTIMATES)
EXTRA = [('4040 post 224 mm (1.6 kg/m)', 0.36, (0.120, 0, 0.288)), ('foot plate 8 mm Al', 0.33, (0.120, 0, 0.172)),
         ('tote (printed / ply) + 0.5 kg of products', 1.5, (-0.12, 0, 0.30))]


def rand_q(lift):
    q = {'lift': lift}
    for n, (lo, hi) in LIM.items():
        if n != 'lift': q[n] = rng.uniform(lo, hi)
    return q


def all_frames(q):
    W = dict(S.frames(q))
    def get(l):
        if l in W: return W[l]
        if l not in S.joints: W[l] = np.eye(4); return W[l]
        par, O, typ, ax, nm = S.joints[l]; W[l] = get(par) @ O; return W[l]      # only fixed / wheel joints are missing
    for l in root.findall('link'): get(l.get('name'))
    return W


def masses(q, upper_only=False):
    """(kg, xyz) of every link; upper_only = what the column carries (column, carriage, torso, arms, head)"""
    W = all_frames(q); out = []
    for l in root.findall('link'):
        n = l.get('name'); i = l.find('inertial')
        if i is None or n not in W: continue
        up = n.startswith(('column', 'carriage', 'torso', 'neck', 'head', 'left_', 'right_'))
        if upper_only and not up: continue
        m = float(i.find('mass').get('value')); o = i.find('origin')
        c = np.array([float(v) for v in (o.get('xyz') if o is not None else '0 0 0').split()])
        out.append((m, W[n][:3, :3] @ c + W[n][:3, 3]))
    if not upper_only: out += [(m, np.array(p)) for _, m, p in EXTRA]
    return out


def com(ms):
    mt = sum(m for m, _ in ms); return mt, sum(m * p for m, p in ms) / mt


def top_z(lift):
    W = S.frames({'lift': lift}); z = 0
    for k in S.match(['head*:*', 'torso:*']):
        V, F = S.mesh(k); Mx = W[k[0]] @ S.vis[k][0]; z = max(z, (V @ Mx[:3, :3].T + Mx[:3, 3])[:, 2].max())
    return z


def margins(c):
    return dict(forward=WHEEL[0] - c[0], back=WHEEL[0] + c[0], left=WHEEL[1] - c[1], right=WHEEL[1] + c[1])


def wheel_loads(mt, c):
    a, b = WHEEL
    return {nm: mt * G * (0.25 + sx * c[0] / (4 * a) + sy * c[1] / (4 * b)) / G
            for nm, sx, sy in (('FL', 1, 1), ('FR', 1, -1), ('RL', -1, 1), ('RR', -1, -1))}


print('1. MASSES')
mt, c0 = com(masses({'lift': 0.0}))
mu, cu = com(masses({'lift': 0.0}, True))
print(f'  total {mt:.1f} kg (URDF {mt - sum(m for _, m, _ in EXTRA):.1f} + estimated post / foot plate / tote {sum(m for _, m, _ in EXTRA):.1f}); '
      f'carried by the column {mu:.1f} kg')
for nm, m, p in EXTRA: print(f'    + {nm}: {m:.2f} kg (estimate)')

print('\n2. TIPPING (rigid base on its 4 wheel contacts, x +-0.215, y +-0.2675)')
worst = {}; wl_max = (0, None)
for i in range(3000):
    lift = LIFT_MAX if i % 3 == 0 else rng.uniform(0, LIFT_MAX)
    q = rand_q(lift); m_, c = com(masses(q))
    for d, v in margins(c).items():
        if d not in worst or v < worst[d][0]: worst[d] = (v, c, lift)
    wl = max(wheel_loads(m_, c).values())
    if wl > wl_max[0]: wl_max = (wl, q['lift'])
ht = top_z(LIFT_MAX)
for d in ('forward', 'back', 'left', 'right'):
    v, c, lift = worst[d]
    print(f'  {d:8s}: worst COM {v * 1000:4.0f} mm inside the wheels (lift {lift:.2f}, COM height {c[2] * 1000:.0f} mm)')
ms = masses({'lift': LIFT_MAX}); mt, c = com(ms); mg = margins(c)
print(f'  arms down, lift at the top: COM ({c[0] * 1000:.0f}, {c[1] * 1000:.0f}, {c[2] * 1000:.0f}) mm, top of the robot z {ht * 1000:.0f} mm')
for d in ('forward', 'back', 'left'):
    print(f'    push at the top that tips it {d:8s}: {mt * G * mg[d] / ht:5.0f} N | braking / accel that tips it: '
          f'{G * mg[d] / c[2]:4.1f} m/s2 | floor slope that tips it: {math.degrees(math.atan(mg[d] / c[2])):4.1f} deg')
for d in ('forward', 'back', 'left'):
    v, cw, lift = worst[d]
    print(f'  worst pose ({d}, lift {lift:.2f}): braking that tips it {G * v / cw[2]:.1f} m/s2, slope {math.degrees(math.atan(v / cw[2])):.1f} deg')
wl = wheel_loads(*com(masses({'lift': 0.0})))
print(f'  wheel loads, arms down: ' + ', '.join(f'{k} {v:.1f}' for k, v in wl.items()) + f' kg; heaviest in any pose {wl_max[0]:.1f} kg '
      f'(EasyMech ~15 kg per wheel)')

print('\n3. COLUMN MOUNT STRENGTH (lift at the top)')
# column-carried masses, both arms forward (worst lever)
qf = {'lift': LIFT_MAX, 'left_shoulder_pitch': -math.pi / 2, 'right_shoulder_pitch': -math.pi / 2}
mu, cu = com(masses(qf, True))
zp = POST['z'][0]                                         # post-to-plate joint
cases = {'A 20 N push at the top + arms forward': 20.0 * (ht - zp) + mu * G * (cu[0] - CX),
         'B 1 m/s2 stop, lift at the top, arms forward': mu * 1.0 * (cu[2] - zp) + mu * G * (cu[0] - CX),
         'C 50 N shove at the top + arms forward': 50.0 * (ht - zp) + mu * G * (cu[0] - CX)}
# materials (conservative)
E_AL, I_4040, W_4040, SY_6063 = 69e9, 8.0e-8, 4.0e-6, 110e6          # 4040: I ~8 cm4, W ~4 cm3, 6063-T5 yield
I_CB = 1.2e-7                                                       # C-Beam weak-ish axis (conservative)
SY_PLATE = 150e6                                                    # 6061 / 5083 plate, conservative
BOLT_OK = 1500.0                                                    # M5 + T-nut / thread, safe working (slip / pull)
z_b = (0.31, 0.39)                                                  # C-Beam to post: 2 bolt rows in the 100 mm overlap
for nm, M in cases.items():
    s_post = M / W_4040
    F_rows = M / (z_b[1] - z_b[0]) / 2                              # the 2 rows push / pull against each other, 2 bolts per row
    # post-to-plate joint: back L bracket pulls, front post edge is the pivot. Lever: bracket screw 20 mm behind the post + 40 post
    F_back = M / 0.060
    # the other way (robot pushed BACK): only the centre M8 end screw (20 mm to the back edge) + the side brackets resist
    F_front = M / 0.020
    # foot plate: the post edge loads the plate, held by T-nut bolts ~45 mm away -> plate strip 140 wide, cantilever 45 mm
    s_plate = (F_back * 0.045) / (0.140 * FOOT['t'] ** 2 / 6)
    print(f'  {nm}: moment at the post foot {M:.1f} N m')
    print(f'      4040 post bending {s_post / 1e6:5.1f} MPa (yield ~110): SF {SY_6063 / s_post:5.1f}')
    print(f'      C-Beam -> post bolts: {F_rows:4.0f} N per M5 (OK < {BOLT_OK:.0f}): SF {BOLT_OK / F_rows:4.1f}')
    print(f'      post -> plate, pushed FORWARD (rear L bracket pulls): {F_back:4.0f} N | pushed BACK (centre end screw only): {F_front:4.0f} N')
    print(f'      foot plate 8 mm bending {s_plate / 1e6:5.1f} MPa (Al ~150): SF {SY_PLATE / s_plate:4.1f}; T-nut bolts into the rails ~{F_back / 2:.0f} N each (2 pulling)')

print('\n4. HOW FAR THE TOP MOVES (20 N push at the top, arms forward; base + suspension taken as rigid)')
M = cases['A 20 N push at the top + arms forward']
Lp = POST['z'][1] - zp
th = M * Lp / (E_AL * I_4040); d_post = M * Lp ** 2 / (2 * E_AL * I_4040) + th * (ht - POST['z'][1])
Lc = ht - POST['z'][1]; d_cb = 20.0 * Lc ** 3 / (3 * E_AL * I_CB)
print(f'  post bending {d_post * 1000:.1f} mm + C-Beam bending {d_cb * 1000:.1f} mm = {(d_post + d_cb) * 1000:.1f} mm at the top '
      f'(z {ht * 1000:.0f}); the joints (brackets, plate on the thin top plate) and the 4 springs add to this: not modelled')
