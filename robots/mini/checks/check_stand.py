"""Tests of the lift bench stand v2 (lift_stand.py): fit, robot clearance, tipping, forces, cradle FEA, pillar.
Run (from robots/mini): python checks/check_stand.py [n_poses, default 2000]   (~3-6 min)

 1. fit: stand parts vs the C-Beam (beam, end mount, coupler, motor) as placed; motor in the cradle pocket; carriage
    (+ torso, head) vs the stand over the whole lift travel.
 2. robot vs stand: random arm / head poses at random lifts (more weight on low lifts), every robot mesh vertex tested
    against the stand parts (boxes; cradle = its outer box minus the pocket). A hit on the SHEET = the hand reaching the
    floor (a reach limit like any floor); a hit on the pillar / brackets / cradle = the stand is in the way.
 3. tipping: URDF masses (column, carriage, torso, arms, head) + the stand's estimated masses; COM over random poses;
    the push at the top of the robot (lift at the top) that would tip it, in 4 directions.
 4. forces: a person pushing 20 N at the top of the robot (lift at the top) + the arms' forward weight; the column as a
    rigid beam on 2 supports (cradle walls at the motor's contact centre, pillar bolts at their centre) -> cradle force,
    bolt force, pillar base moment -> wood screws.
 5. cradle FEA (PLA+, printed upright: layers normal to z): bottom face held (sheet + screws), the motor pushing on the
    front / side wall with the cradle force, + the weight on the floor rim.
 6. pillar: 18 mm plywood plank between the bracket tops and the bolts; how far the top of the robot moves.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, math, time
import numpy as np
import xml.etree.ElementTree as ET
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'mobile_manipulator_description', 'generator'))
import lift_stand as LS
import voxel_fea as VF
from lib import box

G = 9.81
ON_BASE = '--base' in sys.argv                     # the stand on its plywood deck on the EasyMech (lift_stand.configure)
_a = [a for a in sys.argv[1:] if not a.startswith('--')]
N_POSES = int(_a[0]) if _a else 2000
rng = np.random.default_rng(3)
LS.configure(ON_BASE)
S, names = LS.scene()
root = ET.parse(os.path.join(HERE, 'mini.urdf')).getroot()
LIM = {j.get('name'): (float(j.find('limit').get('lower')), float(j.find('limit').get('upper')))
       for j in root.findall('joint') if j.get('type') in ('revolute', 'prismatic')}
LIFT_MAX = LIM['lift'][1]


# ---------------------------------------------------------------- stand as boxes (mm)
def stand_boxes():
    out = [('sheet', LS.SHEET[:4] + (LS.TB - LS.SHEET[4], LS.TB)), ('pillar', LS.PILLAR)]
    c = LS.cradle().bounding_box()
    out.append(('cradle', (c[0], c[3], c[1], c[4], c[2], c[5])))
    for k, m in enumerate(LS.brackets()[0]):
        b = m.bounding_box(); out.append((f'L_bracket_{k}', (b[0], b[3], b[1], b[4], b[2], b[5])))
    return out


BOXES = stand_boxes()
POCKET = (LS.MOTOR['x'][0] - LS.PLAY, LS.MOTOR['x'][1] + LS.PLAY, -LS.MOTOR['y'] - LS.PLAY, LS.MOTOR['y'] + LS.PLAY,
          LS.TB + LS.FLOOR, LS.CR_TOP + 1)


def inside(P, b, m=0.0):
    return (P[:, 0] > b[0] - m) & (P[:, 0] < b[1] + m) & (P[:, 1] > b[2] - m) & (P[:, 1] < b[3] + m) & (P[:, 2] > b[4] - m) & (P[:, 2] < b[5] + m)


def hits(P, margin=0.0, skip=()):
    out = {}
    for nm, b in BOXES:
        if nm in skip: continue
        k = inside(P, b, margin)
        if nm == 'cradle': k &= ~inside(P, POCKET, -0.01)
        if k.any(): out[nm] = int(k.sum())
    return out


BENCH_SKIP = ('_none_',) if ON_BASE else ('chain_bracket', 'cable_in')   # bench: no drag chain -> its torso bracket left off


def world_pts(specs, q):
    W = S.frames(q); pts = {}
    for k in S.match(specs):
        if k[1].startswith(BENCH_SKIP): continue
        V, F = S.mesh(k); Mx = W[k[0]] @ S.vis[k][0]
        pts[k] = (V @ Mx[:3, :3].T + Mx[:3, 3]) * 1000.0
    return pts


def section(t): print('\n' + t, flush=True)


# ---------------------------------------------------------------- 1. fit
def test_fit():
    section('1. FIT (torso drag-chain bracket + its cable left out: no drag chain on the bench)')
    ok = True
    col = world_pts(['column:*'], {'lift': 0.0})
    for k, P in col.items():
        h = hits(P, 0.0, skip=('sheet',) if 'motor' in k[1] else ())
        if k[1].startswith('cbeam_motor'): h = {n: v for n, v in h.items() if n != 'cradle'}   # the motor sits IN the cradle pocket
        if h: ok = False; print(f'  {k[1]}: touches {h}')
    Pm = np.vstack([P for k, P in col.items() if k[1].startswith('cbeam_motor')])
    lo, hi = Pm.min(0), Pm.max(0)
    print(f'  motor (CAD) x {lo[0]:.1f}..{hi[0]:.1f}, y {lo[1]:.1f}..{hi[1]:.1f}, z {lo[2]:.1f}..{hi[2]:.1f}; '
          f'pocket x {POCKET[0]:.1f}..{POCKET[1]:.1f}, y +-{POCKET[3]:.1f}, floor z {POCKET[4]:.1f}, walls to z {LS.CR_TOP:.0f}')
    body = Pm[Pm[:, 2] < LS.CR_TOP]                                            # the body up to the wall tops must be in the pocket
    out = ~inside(body, POCKET, 0.05)
    print(f'  motor body inside the pocket: {"yes" if not out.any() else f"NO ({out.sum()} points out)"}; '
          f'play x {lo[0] - POCKET[0]:.1f} / {POCKET[1] - hi[0]:.1f}, y {POCKET[3] - hi[1]:.1f}; '
          f'motor bottom on the floor rim: {abs(lo[2] - POCKET[4]) < 0.6} (gap {lo[2] - POCKET[4]:.2f} mm)')
    ok &= not out.any()
    bad = 0
    for lift in np.linspace(0.0, LIFT_MAX, 45):
        P = world_pts(['carriage:*', 'torso:*', 'neck:*', 'head*:*'], {'lift': lift})
        for k, p in P.items():
            h = hits(p, 1.0)
            if h: bad += 1; print(f'  lift {lift:.3f}: {k[0]}:{k[1]} within 1 mm of {h}') if bad < 8 else None
    print(f'  carriage / torso / head vs stand over the lift travel (45 heights, 1 mm margin): {bad} contacts')
    if ON_BASE:
        nb = 0
        for k, p in world_pts(['base_link:*'], {}).items():
            if k[1].startswith(('desk_', 'stand_', 'm5_steel')): continue
            h = hits(p, 1.0)
            if h: nb += 1; print(f'  base part {k[1]} within 1 mm of {h}')
        print(f'  stand vs the base parts (tote + posts, drag chain + bracket + cable, electronics box): {nb} contacts')
        bad += nb
    print(f'  beam bottom {LS.ZB:.0f} mm (EasyMech {LS.SIM_ZB:.0f}): bench lift = sim lift - {(LS.SIM_ZB - LS.ZB) / 1000:.2f} m')
    return ok and bad == 0


# ---------------------------------------------------------------- 2. robot vs stand
def rand_q(lift):
    q = {'lift': lift}
    for n, (lo, hi) in LIM.items():
        if n == 'lift': continue
        q[n] = rng.uniform(lo, hi)
    for s in ('left', 'right'):                                    # gripper: all 6 joints share one q
        g = rng.uniform(*LIM[f'{s}_crank_a'])
        for j in ('crank_a', 'finger_a', 'rocker_a', 'crank_b', 'finger_b', 'rocker_b'): q[f'{s}_{j}'] = g
    return q


def test_robot():
    section(f'2. ROBOT vs STAND ({N_POSES} random poses, lift weighted low: 60 % in 0..0.25 m)')
    t0 = time.time(); cnt = {}; poses_hit = {'floor': 0, 'stand': 0}; worst = []
    specs = ['left_*:*', 'right_*:*', 'torso:*', 'neck:*', 'head*:*']
    for i in range(N_POSES):
        lift = rng.uniform(0, 0.25) if rng.random() < 0.6 else rng.uniform(0, LIFT_MAX)
        q = rand_q(lift); P = world_pts(specs, q)
        hit_floor = hit_stand = False
        for k, p in P.items():
            h = hits(p, 0.0)
            for nm in h:
                key = ('sheet' if nm == 'sheet' else nm.split('_')[0] if nm.startswith('L_') else nm, k[0].split('_')[0] if k[0].startswith(('left', 'right')) else k[0])
                cnt[key] = cnt.get(key, 0) + 1
                if nm == 'sheet': hit_floor = True
                else:
                    hit_stand = True
                    if len(worst) < 6: worst.append((nm, k[0], k[1], {n: round(math.degrees(v)) if n != 'lift' else round(v, 3) for n, v in q.items()
                                                                   if n.split('_', 1)[-1] in ('shoulder_pitch', 'shoulder_roll', 'elbow_pitch') or n == 'lift'}))
        poses_hit['floor'] += hit_floor; poses_hit['stand'] += hit_stand
    print(f'  poses where a hand / arm reaches the SHEET (the floor): {poses_hit["floor"]}; poses touching the pillar, '
          f'brackets or cradle: {poses_hit["stand"]}  ({time.time() - t0:.0f} s)')
    for (nm, who), n in sorted(cnt.items(), key=lambda a: -a[1]): print(f'    {nm:8s} x {who:8s}: {n} part-hits')
    for w in worst: print('    e.g.', w)
    return poses_hit


# ---------------------------------------------------------------- 3. tipping + mass model
_sx, _sy = LS.SHEET[1] - LS.SHEET[0], LS.SHEET[3] - LS.SHEET[2]
STAND_MASS = [  # (kg, x, y, z) mm: sheet / deck (ply 650 kg/m3), pillar, cradle, 4 steel brackets (0.2 kg each)
    (_sx * _sy * 18e-9 * 650, (LS.SHEET[0] + LS.SHEET[1]) / 2, 0.0, LS.TB - 9.0),
    (0.2 * 0.26 * 0.018 * 650, LS.PILLAR[0] + 9, 0.0, LS.PILLAR[4] + 130),
    (0.15, 185.0, 0.0, LS.TB + 32.0), (0.8, LS.CLOSED, 0.0, LS.TB + 22.0)]
if ON_BASE: STAND_MASS.append((1.5, -120.0, 0.0, 300.0))     # raised tote + 0.5 kg of products (ESTIMATE, as check_base.py)
WHEEL = (215.0, 267.5)                                        # EasyMech wheel contacts +-x, +-y (mm)


def all_frames(q):
    W = dict(S.frames(q))
    def get(l):
        if l in W: return W[l]
        if l not in S.joints: W[l] = np.eye(4); return W[l]
        par, O, typ, ax, nm = S.joints[l]; W[l] = get(par) @ O; return W[l]
    for l in root.findall('link'): get(l.get('name'))
    return W


def mass_model(q, base=False):
    W = all_frames(q); ms = []
    for l in root.findall('link'):
        n = l.get('name')
        up = n.startswith(('column', 'carriage', 'torso', 'neck', 'head', 'left_', 'right_'))
        if not up and not (base and n.startswith(('base_body', 'wheel', 'lidar'))): continue
        i = l.find('inertial')
        if i is None or n not in W: continue
        m = float(i.find('mass').get('value')); o = i.find('origin'); c = np.array([float(v) for v in (o.get('xyz') if o is not None else '0 0 0').split()])
        ms.append((m, (W[n][:3, :3] @ c + W[n][:3, 3]) * 1000.0))
    return ms


def test_tipping():
    if ON_BASE: return test_tipping_base()
    section('3. TIPPING')
    worst = None; robot_m = None
    for i in range(600):
        q = rand_q(rng.uniform(0, LIFT_MAX)) if i else {'lift': LIFT_MAX}
        ms = mass_model(q) + [(m, np.array([x, y, z])) for m, x, y, z in STAND_MASS]
        mt = sum(m for m, _ in ms); c = sum(m * p for m, p in ms) / mt
        robot_m = sum(m for m, _ in mass_model(q))
        margin = min(c[0] - LS.SHEET[0], LS.SHEET[1] - c[0], c[1] - LS.SHEET[2], LS.SHEET[3] - c[1])
        if worst is None or margin < worst[0]: worst = (margin, c, mt, q)
    margin, c, mt, q = worst
    top = max(p[:, 2].max() for p in world_pts(['head*:*', 'torso:*'], {'lift': LIFT_MAX}).values())
    print(f'  masses: robot on the lift (URDF: column, carriage, torso, arms, head) {robot_m:.1f} kg, stand {sum(m for m, *_ in STAND_MASS):.1f} kg, total {mt:.1f} kg')
    print(f'  worst COM over 600 random poses: x {c[0]:.0f}, y {c[1]:.0f}, z {c[2]:.0f} mm -> {margin:.0f} mm inside the sheet edge '
          f'(sheet x {LS.SHEET[0]:.0f}..{LS.SHEET[1]:.0f}, y +-{LS.SHEET[3]:.0f})')
    ms = mass_model({'lift': LIFT_MAX}) + [(m, np.array([x, y, z])) for m, x, y, z in STAND_MASS]
    c0 = sum(m * p for m, p in ms) / mt
    for lab, d in (('forward', LS.SHEET[1] - c0[0]), ('back', c0[0] - LS.SHEET[0]), ('sideways', LS.SHEET[3] - abs(c0[1]))):
        print(f'  push at the top of the robot (z {top:.0f} mm, lift at the top, arms down) that tips it {lab}: {mt * G * d / top:.0f} N')
    return mt, top


def test_tipping_base():
    section('3. TIPPING on the EasyMech (rigid, on its 4 wheel contacts x +-215, y +-267.5; suspension springs not modelled)')
    extra = [(m, np.array([x, y, z])) for m, x, y, z in STAND_MASS]
    mg = lambda c: dict(forward=WHEEL[0] - c[0], back=WHEEL[0] + c[0], left=WHEEL[1] - c[1], right=WHEEL[1] + c[1])
    worst = {}
    for i in range(1500):
        q = rand_q(LIFT_MAX if i % 3 == 0 else rng.uniform(0, LIFT_MAX)); ms = mass_model(q, True) + extra
        mt = sum(m for m, _ in ms); c = sum(m * p for m, p in ms) / mt
        for d, v in mg(c).items():
            if d not in worst or v / c[2] < worst[d][0] / worst[d][1][2]: worst[d] = (v, c, q['lift'])
    top = max(p[:, 2].max() for p in world_pts(['head*:*', 'torso:*'], {'lift': LIFT_MAX}).values())
    ms = mass_model({'lift': LIFT_MAX}, True) + extra; mt = sum(m for m, _ in ms); c = sum(m * p for m, p in ms) / mt; m0 = mg(c)
    print(f'  total {mt:.1f} kg (URDF base + robot {sum(m for m, _ in mass_model({}, True)):.1f}, stand on the deck '
          f'{sum(m for m, *_ in STAND_MASS[:4]):.1f}, tote + products 1.5 est.); post + foot plate gone (-0.7 kg)')
    print(f'  arms down, lift at the top: COM ({c[0]:.0f}, {c[1]:.0f}, {c[2]:.0f}) mm, top of the robot z {top:.0f}')
    for d in ('forward', 'back', 'left'):
        print(f'    tips {d:8s}: push at the top {mt * G * m0[d] / top:4.0f} N | braking / accel {G * m0[d] / c[2]:4.1f} m/s2 | '
              f'floor slope {math.degrees(math.atan(m0[d] / c[2])):4.1f} deg')
    for d in ('forward', 'back', 'left', 'right'):
        v, cw, lift = worst[d]
        print(f'  worst of 1500 random poses, {d:8s}: COM {v:.0f} mm inside the wheels at height {cw[2]:.0f} (lift {lift:.2f}) '
              f'-> braking that tips it {G * v / cw[2]:.1f} m/s2, slope {math.degrees(math.atan(v / cw[2])):.0f} deg')
    return mt, top


# ---------------------------------------------------------------- 4. forces
def forces(F_push, top):
    zc = LS.TB + LS.FLOOR + (LS.CR_TOP - LS.TB - LS.FLOOR) / 2           # cradle wall contact centre
    zb = np.mean([z for _, z in LS.BOLTS])                                # bolt centre
    m_arm = 0.0
    q = {'lift': LIFT_MAX, 'left_shoulder_pitch': -math.pi / 2, 'right_shoulder_pitch': -math.pi / 2}   # both arms straight forward
    for m, p in mass_model(q):
        m_arm += m * (p[0] - LS.CX) / 1000.0
    M = F_push * (top - zc) / 1000.0 + G * m_arm                         # N m about the cradle contact
    Rb = M / ((zb - zc) / 1000.0); Rc = Rb - F_push
    return dict(zc=zc, zb=zb, M=M, Rb=Rb, Rc=Rc, m_arm=m_arm)


def test_forces(top):
    section('4. FORCES (20 N push at the top of the robot, lift at the top, both arms straight forward)')
    f = forces(20.0, top)
    print(f'  moment about the cradle: {f["M"]:.1f} N m (push {20.0 * (top - f["zc"]) / 1000:.1f} + arms forward {G * f["m_arm"]:.1f})')
    print(f'  pillar bolts (centre z {f["zb"]:.0f}): {f["Rb"]:.0f} N total -> {f["Rb"] / 2:.0f} N per bolt pair row, '
          f'{f["Rb"] / 4:.0f} N per M5 (shear / pull into the T-nut; an M5 in a T-nut holds > 1500 N)')
    print(f'  cradle walls (contact centre z {f["zc"]:.0f}): {f["Rc"]:.0f} N')
    Mp = f['Rb'] * (f['zb'] - LS.TB) / 1000.0
    _, sheet_pts, _ = LS.brackets()
    for lab, pivot, pts in (('pushed FORWARD (back brackets pull)', LS.PILLAR[1], [p for p in sheet_pts if p[0] < LS.PILLAR[0]]),
                            ('pushed BACK (front brackets pull)', LS.PILLAR[0], [p for p in sheet_pts if p[0] > LS.PILLAR[1]])):
        l = np.array([abs(p[0] - pivot) for p in pts]) / 1000.0
        Fmax = Mp * l.max() / (l ** 2).sum()
        print(f'  pillar base moment {Mp:.1f} N m, {lab}: {len(pts)} wood screws, the worst pulls {Fmax:.0f} N '
              f'(4.5 x 16 in plywood: ~500 N, conservative) -> SF {500 / Fmax:.1f}; a 50 N shove: SF {500 / Fmax / 2.2:.1f}')
    if ON_BASE:
        lev = (LS.SHEET[1] - LS.SHEET[0] - 40.0) / 1000.0              # deck bolts 20 mm in from the front / back edges
        print(f'  deck -> EasyMech: the pillar moment {Mp:.1f} N m pulls the 2 deck bolts on one edge with {Mp / lev / 2:.0f} N each '
              f'(M5 into a T-nut in a 2020 rail: > 1500 N; deck bolts at {lev * 1000:.0f} mm apart, positions to match the real rails)')
    w = sum(m for m, _ in mass_model({'lift': 0.0}))
    print(f'  weight down through the motor into the cradle floor: {w * G:.0f} N (x 1.5 bumps: {1.5 * w * G:.0f} N)')
    return f, w


# ---------------------------------------------------------------- 5. cradle FEA
E_PLA, S_IN, S_ACROSS = 3200.0, 38.0, 19.0


def test_cradle(Fc, W, h=1.5):
    section(f'5. CRADLE FEA (PLA+, voxel {h} mm, printed upright)')
    s = LS.cradle(); o = tuple(np.array(s.bounding_box()[:3]) - 2 * h)
    v = VF.voxelize(s, h, o); m = VF.Model(v, h, o, E=E_PLA); X = m.xyz; nodes = np.unique(m.conn)
    near = lambda a, b: np.abs(a - b) < 0.6 * h
    fix = nodes[near(X[nodes, 2], LS.TB)]
    m.factor(fix, method='direct')
    x0, x1, y0, y1, zf, zt = POCKET
    front = nodes[near(X[nodes, 0], x1) & (np.abs(X[nodes, 1]) < y1) & (X[nodes, 2] > zf) & (X[nodes, 2] < LS.CR_TOP)]
    side = nodes[near(X[nodes, 1], LS.CABLE_SIDE * y1) & (X[nodes, 0] > x0) & (X[nodes, 0] < x1) & (X[nodes, 2] > zf)]   # the wall with the cable slot
    rim = nodes[near(X[nodes, 2], zf) & inside(X[nodes], (x0, x1, y0, y1, zf - 1, zf + 1)) & ~inside(X[nodes], (x0 + 8, x1 - 8, y0 + 8, y1 - 8, zf - 1, zf + 1))]
    print(f'  {len(v)} voxels ({len(v) * h ** 3 / 1000:.0f} cm3, CAD {s.volume() / 1000:.0f}), held {len(fix)}, front {len(front)}, side {len(side)}, rim {len(rim)}')
    worst = 1e9
    for lab, ids, F in (('motor pushes the FRONT wall', front, np.array([Fc, 0, 0])), ('motor pushes the SLOTTED wall', side, np.array([0, LS.CABLE_SIDE * Fc, 0]))):
        Fn = np.zeros((len(X), 3)); Fn[ids] += F / len(ids); Fn[rim, 2] -= 1.5 * W * G / len(rim)
        u = m.solve(Fn); St = m.stress(u); vm = VF.von_mises(St)
        il = np.sqrt(np.maximum(St[:, 2], 0) ** 2 + 3 * (St[:, 3] ** 2 + St[:, 4] ** 2))
        p = lambda a: np.percentile(a, 99)
        sfm = min(S_IN / vm.max(), S_ACROSS / il.max()); sf99 = min(S_IN / p(vm), S_ACROSS / p(il))
        d = np.abs(u[ids]).max()
        print(f'  {lab:30s} {abs(Fc):.0f} N + weight: vM max {vm.max():5.2f} MPa, across layers max {il.max():5.2f} | SF 99% {sf99:5.1f} worst {sfm:5.1f} | wall moves {d:.3f} mm')
        worst = min(worst, sfm)
    return worst, d


# ---------------------------------------------------------------- 6. pillar + top movement
def test_pillar(f, d_cradle, top):
    section('6. PILLAR (18 mm plywood) + how far the top moves')
    E_PLY, S_PLY = 6000.0, 25.0                                           # MPa, conservative (birch ~8000 / 40)
    b, t = LS.PILLAR[3] - LS.PILLAR[2], 18.0
    I = b * t ** 3 / 12.0; Z = b * t ** 2 / 6.0
    zbr = LS.TB + LS.L_SIZE[0]                                            # bracket tops
    a = f['zb'] - zbr                                                     # free plank from the bracket tops to the bolts
    Mx = f['Rb'] * a; s = Mx / Z
    d_plank = f['Rb'] * a ** 3 / (3 * E_PLY * I)
    print(f'  plank {b:.0f} x {t:.0f}: bending at the bracket tops {s:.1f} MPa (plywood ~{S_PLY:.0f}): SF {S_PLY / s:.1f}; '
          f'bolts move {d_plank:.2f} mm (+ the brackets / screws giving a little)')
    rot = (d_plank + d_cradle) / (f['zb'] - f['zc'])
    print(f'  column turns {math.degrees(rot):.2f} deg -> the top of the robot (z {top:.0f}) moves about {rot * (top - f["zc"]):.1f} mm '
          f'under the 20 N push + arms forward (springs back)')


if __name__ == '__main__':
    ok = test_fit()
    ph = test_robot()
    mt, top = test_tipping()
    f, w = test_forces(top)
    sf, d = test_cradle(f['Rc'], w)
    test_pillar(f, d, top)
