"""Voxel FEA of the mini's shoulder block (the left one; the right is its mirror), with the repo's voxel_fea.py.
Model (torso frame, mm): block = PLA+ (E 3200, nu 0.35) in h-mm voxels; the 2 x 6808 + hub = a stiff stand-in (x50) filling the
bearing seats out to the shoulder flange; the shoulder servo = a stiff block in its sleeve. Fixed: the block's back face within 10 mm of
its 2 M5 (B.BOLTS; the rest of the face may lift off). Loads: the arm's wrench (URDF masses, payload at the
TCP, dynamic factors as the mono holder study: 1.3 g + 3 m/s2 braking) on the hub at the flange; the pitch torque goes the real
way: gear mesh -> pinion -> servo -> sleeve (20 deg pressure angle, 40T pitch r 30 mm). Strength: PLA+ 38 MPa in the layers,
19 MPa across them; sustained loads <= 25 % (creep); reported for two print orientations (on its side = layers normal to y, on its back = normal to x).
    python checks/fea_shoulder_block.py [h_mm]   (default 2.0) -> table + fea_shoulder_block.png"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import sys, os, io, math, time, contextlib, xml.etree.ElementTree as ET
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), '..', '..', 'mobile_manipulator_description', 'generator'))
import voxel_fea as VF
with contextlib.redirect_stdout(io.StringIO()):
    import build_mini as B
# 2026-12-18 night: PLA+ (user: only gears are PETG): E 3200 MPa, strength 38 / 19 MPa in / across the layers (~85 % of
# typical PLA+ values); PLA creeps: sustained stress <= 25 % of the strength (CREEP). Names PETG / PETG_Z kept = the block's limits
PETG, PETG_Z, STIFF, G, DYN_G, DYN_A, PAY = 38.0, 19.0, 50.0, 9.81, 1.3, 3.0, 0.3
E_MAT, CREEP = 3200.0, 0.25
h = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
t0 = time.time()
# ---------------------------------------------------------------- geometry (mm, torso frame)
blk = B.NAMED[('torso', 'shoulder_block_0')].scale((1000, 1000, 1000))   # by name (was an index into GEOM: broke when the cable visuals came)
sy = 1
# v16: the servo's OUTPUT faces the gear (arm_cad frame S1); stand-in = servo + its sleeve's pocket filled (0.2 mm play)
_F1 = B.AC.frames()['S1'][1]
servo = B.AC.union([B.AC.xf(B.AC.SERVO, _F1), B.AC.xf(B.AC.box(-35.0, 10.0, -12.6, 12.6, -16.0, 15.9), _F1)])
AX, AZ = B.SHX * 1000, B.SHZ * 1000
y0, y1 = B.RIBS[0][0] * 1000, B.RIBS[1][1] * 1000
hub = B.cyl('y', (AX, 0, AZ), 26.0, y0, y1) + B.cyl('y', (AX, 0, AZ), 20.0, y1, B.SHY * 1000)
WTm = B.WT * 1000
o = (WTm - 200 * h, -200 * h, -200 * h)
vb = VF.voxelize(blk, h, o)
key = lambda v: (v[:, 0].astype(np.int64) + 5000) * 10 ** 8 + (v[:, 1] + 5000) * 10 ** 4 + (v[:, 2] + 5000)
vh = VF.voxelize(hub, h, o); vh = vh[~np.isin(key(vh), key(vb))]
vs = VF.voxelize(servo, h, o); vs = vs[~np.isin(key(vs), key(np.vstack([vb, vh])))]
vox = np.vstack([vb, vh, vs]); nb = len(vb)
scale = np.r_[np.ones(nb), np.full(len(vh) + len(vs), STIFF)]
m = VF.Model(vox, h, o, E=E_MAT, scale=scale)
X = m.xyz
print(f'h {h} mm: block {nb} voxels ({nb * h**3 / 1000:.0f} cm3, CAD {blk.volume() / 1000:.0f}), hub {len(vh)}, servo {len(vs)}, {3 * len(X)} DOF', flush=True)
bnodes = np.unique(m.conn[:nb])
# v21: clamped only round the 2 M5 (r 10 mm: head + washer behind the plate), not the whole face (a pulled face lifts off)
bf = bnodes[np.abs(X[bnodes, 0] - WTm) < 1e-6]
face = bf[np.min([np.hypot(X[bf, 1] - by * 1000, X[bf, 2] - (B.PZ + bz) * 1000) for by, bz in B.BOLTS], axis=0) <= 10.0]
m.factor(face, method='direct')
print(f'fixed {len(face)} back-face nodes; factored ({time.time() - t0:.0f} s)', flush=True)
hn = np.unique(m.conn[nb:nb + len(vh)]); sn = np.unique(m.conn[nb + len(vh):])
hn = np.setdiff1d(hn, bnodes); sn = np.setdiff1d(sn, bnodes)
# ---------------------------------------------------------------- the arm's wrench at the flange (URDF FK)
r = B.robot; Jm = {j.find('child').get('link'): j for j in r.findall('joint')}
def T(xyz, rpy):
    a, b_, c = rpy; ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b_), math.sin(b_), math.cos(c), math.sin(c)
    M = np.eye(4); M[:3, :3] = np.array([[cc, -sc, 0], [sc, cc, 0], [0, 0, 1]]) @ np.array([[cb, 0, sb], [0, 1, 0], [-sb, 0, cb]]) @ np.array([[1, 0, 0], [0, ca, -sa], [0, sa, ca]]); M[:3, 3] = xyz; return M
def rot(a, q):
    a = np.array(a) / np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]]); M = np.eye(4); M[:3, :3] += math.sin(q) * K + (1 - math.cos(q)) * K @ K; return M
f3 = lambda s: [float(v) for v in s.split()]
def fk(link, q):
    ch = []
    while link in Jm: ch.append(Jm[link]); link = Jm[link].find('parent').get('link')
    M = np.eye(4)
    for j in ch[::-1]:
        oo = j.find('origin'); M = M @ T(f3(oo.get('xyz')), f3(oo.get('rpy')))
        if j.get('type') == 'revolute': M = M @ rot(f3(j.find('axis').get('xyz')), q.get(j.get('name'), 0))
    return M
def sub(l): return [l] + sum((sub(c) for c, j in Jm.items() if j.find('parent').get('link') == l), [])
def wrench(q, g=1.0, acc=(0, 0), crash=0.0):
    Tt = np.linalg.inv(fk('torso', q)); O = np.array([AX, sy * B.SHY * 1000, AZ]) / 1000
    pts = []
    for ln in sub('left_shoulder'):
        i = B.LINKS[ln].find('inertial')
        if i is None: continue
        Mw = Tt @ fk(ln, q); pts.append((float(i.find('mass').get('value')), Mw[:3, :3] @ np.array(f3(i.find('origin').get('xyz'))) + Mw[:3, 3]))
    tcp = (Tt @ fk('left_tcp', q))[:3, 3]; pts.append((PAY, tcp))
    F = np.zeros(3); M = np.zeros(3)
    for mm, p in pts:
        f = mm * np.array([acc[0], acc[1], -G * g]); F += f; M += np.cross(p - O, f)
    if crash: f = np.array([0, 0, -crash]); F += f; M += np.cross(tcp - O, f)
    return F, M, O
D = math.radians
CASES = [('arm straight forward, braking (1.3 g + 3 m/s2 forward)', {'left_shoulder_pitch': -D(90)}, dict(g=DYN_G, acc=(DYN_A, 0))),
         ('arm straight forward, braking sideways', {'left_shoulder_pitch': -D(90)}, dict(g=DYN_G, acc=(0, DYN_A))),
         ('arm out to the side (roll 90), braking sideways', {'left_shoulder_roll': D(90)}, dict(g=DYN_G, acc=(0, DYN_A))),
         ('arm straight forward, static (gravity only)', {'left_shoulder_pitch': -D(90)}, dict()),
         ('CRASH: 50 N down on the stretched hand', {'left_shoulder_pitch': -D(90)}, dict(crash=50.0)),
         ('SERVO STALL against an obstacle (3.8 N m at the shoulder)', {'left_shoulder_pitch': -D(90)}, dict(stall=3.8))]
# ---------------------------------------------------------------- regions of the block
C = m.cen[:nb]; ay = np.abs(C[:, 1])
bbS = np.array(servo.bounding_box())
REG = np.full(nb, 'other', dtype=object)
inr = lambda r_: (ay >= r_[0] * 1000 - 0.1) & (ay <= r_[1] * 1000 + 0.1)
rib = inr(B.RIBS[0]) | inr(B.RIBS[1])
REG[rib & (C[:, 2] > AZ - 31)] = 'ribs + bearing rings'
REG[rib & (C[:, 2] <= AZ - 31)] = 'webs down to the bolts'
REG[(C[:, 0] >= bbS[0] - 4) & (C[:, 0] <= bbS[3] + 4) & (C[:, 2] >= bbS[2] - 4) & (C[:, 2] <= bbS[5] + 4) & ~rib] = 'servo sleeve'
REG[C[:, 0] < WTm + 6.1] = 'back plate'
RN = ['back plate', 'webs down to the bolts', 'ribs + bearing rings', 'servo sleeve', 'other']
Dinv = np.linalg.inv(m.D); res = []
for lab, q, kw in CASES:
    q = dict(q, lift=0.4)
    stall = kw.pop('stall', None)
    F, M, O = wrench(q, **kw)
    My = M[1] if stall is None else stall              # stall: the servo pushes its full 3.8 N m, an obstacle holds the arm
    Fx = My / 0.030; Fr = abs(Fx) * math.tan(D(20))
    P = np.array([AX, sy * (B.GY[0] + B.GY[1]) / 2 * 1000, AZ - 30.0])
    Mh = M * 1000.0
    Fn = np.zeros((len(X), 3))
    # hub: arm wrench + gear force on the 40T (its pitch moment cancels the arm's; with a stall the arm side is an obstacle: hub sees -My too)
    Fg = np.array([Fx, 0.0, Fr])
    if stall is None:
        Fn[hn] += VF.rbe3(X, hn, F + Fg, Mh + np.cross(P - O * 1000, Fg), O * 1000)
    else:
        Fn[hn] += VF.rbe3(X, hn, F + Fg, Mh - np.array([0, M[1] * 1000.0, 0]) + np.array([0, My * 1000.0, 0]) + np.cross(P - O * 1000, Fg), O * 1000)
    Fn[sn] += VF.rbe3(X, sn, -Fg, np.zeros(3), P)
    u = m.solve(Fn); S = m.stress(u)[:nb]
    vm = VF.von_mises(S)
    il_y = np.sqrt(np.maximum(S[:, 1], 0) ** 2 + 3 * (S[:, 5] ** 2 + S[:, 3] ** 2))   # layers normal to y (printed on its side)
    il_x = np.sqrt(np.maximum(S[:, 0], 0) ** 2 + 3 * (S[:, 5] ** 2 + S[:, 4] ** 2))   # layers normal to x (printed on its back plate)
    # hub rigid fit -> shoulder tilt -> stretched TCP drop
    Pn = X[hn]; c = Pn.mean(0); rr = Pn - c; A = np.zeros((3 * len(hn), 6)); A[:, :3] = np.tile(np.eye(3), (len(hn), 1))
    for i in range(3):
        e = np.zeros(3); e[i] = 1; A[:, 3 + i] = np.cross(e, rr).ravel()
    sol = np.linalg.lstsq(A, u[hn].ravel(), rcond=None)[0]; tt, w = sol[:3], sol[3:]
    tcp = (np.linalg.inv(fk('torso', q)) @ fk('left_tcp', q))[:3, 3] * 1000
    dt = tt + np.cross(w, tcp - c)
    Rc = m.reactions(u, Fn)[face]
    print(f'\n--- {lab}\n    arm load at the flange F {np.round(F, 1)} N, M {np.round(M, 2)} N m; gear force {abs(Fx):.0f} N (+{Fr:.0f} N apart); '
          f'stretched TCP moves {np.round(dt, 2)} mm; bolts: plate face pulled {Rc[Rc[:, 0] > 0, 0].sum():.0f} N / pressed {-Rc[Rc[:, 0] < 0, 0].sum():.0f} N')
    print(f'    {"region":24s} {"vM 99%":>7s} {"vM max":>7s} {"at":>16s} {"side: layer 99/max":>19s} {"back: layer 99/max":>19s} {"SF side 99/max":>15s} {"SF back 99/max":>15s}')
    for nm in RN:
        s_ = REG == nm
        if not s_.any(): continue
        iv = np.argmax(np.where(s_, vm, -1)); p99 = lambda a: np.percentile(a[s_], 99)
        sf = lambda il: (min(PETG / p99(vm), PETG_Z / max(p99(il), 1e-9)), min(PETG / vm[s_].max(), PETG_Z / max(il[s_].max(), 1e-9)))
        a_, b_ = sf(il_y), sf(il_x)
        print(f'    {nm:24s} {p99(vm):7.2f} {vm[s_].max():7.2f} {str(np.round(C[iv]).astype(int)):>16s} {p99(il_y):9.2f}/{il_y[s_].max():6.2f}   '
              f'{p99(il_x):9.2f}/{il_x[s_].max():6.2f}   {a_[0]:6.1f}/{a_[1]:5.1f}    {b_[0]:6.1f}/{b_[1]:5.1f}')
    res.append((lab, vm, il_y))
# ---------------------------------------------------------------- CAPACITY (linear: stresses add): payload and crash force limits
def tensor(q, pay, g=1.0, acc=(0, 0), crash=0.0):
    global PAY
    old = PAY; PAY = pay
    F, M, O = wrench(dict(q, lift=0.4), g=g, acc=acc, crash=crash); PAY = old
    Fx = M[1] / 0.030; Fr = abs(Fx) * math.tan(D(20)); Fg = np.array([Fx, 0.0, Fr])
    P_ = np.array([AX, sy * (B.GY[0] + B.GY[1]) / 2 * 1000, AZ - 30.0])
    Fn = np.zeros((len(X), 3))
    Fn[hn] += VF.rbe3(X, hn, F + Fg, M * 1000.0 + np.cross(P_ - O * 1000, Fg), O * 1000)
    Fn[sn] += VF.rbe3(X, sn, -Fg, np.zeros(3), P_)
    return m.stress(m.solve(Fn))[:nb]
def worst_sf(S):
    il = np.sqrt(np.maximum(S[:, 1], 0) ** 2 + 3 * (S[:, 5] ** 2 + S[:, 3] ** 2))    # printed on its side
    return min(PETG / VF.von_mises(S).max(), PETG_Z / max(il.max(), 1e-9)), min(PETG / np.percentile(VF.von_mises(S), 99), PETG_Z / max(np.percentile(il, 99), 1e-9))
def solve_for(f, target, lo=0.0, hi=50.0):
    if f(hi) > target: return float('inf')
    for _ in range(40):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if f(mid) > target else (lo, mid)
    return lo
qf = {'left_shoulder_pitch': -D(90)}
S0 = tensor(qf, 0.0); S1 = tensor(qf, 1.0) - S0                     # arm alone, + per kg at the TCP (static, arm straight out)
Sd0 = tensor(qf, 0.0, g=DYN_G, acc=(DYN_A, 0)); Sd1 = tensor(qf, 1.0, g=DYN_G, acc=(DYN_A, 0)) - Sd0
Sc0 = tensor(qf, PAY); Sc1 = tensor(qf, PAY, crash=1.0) - Sc0         # crash: per N down on the hand (with the 0.3 kg payload)
print('\n--- CAPACITY of the shoulder block (PLA+, printed on its side, arm straight out = the worst lever)')
print(f'    static payload where the sustained stress reaches the creep limit (25 %): {solve_for(lambda P: CREEP * worst_sf(S0 + P * S1)[0], 1.0):.2f} kg')
print(f'    payload at worst SF 2 while braking (1.3 g + 3 m/s2):                    {solve_for(lambda P: worst_sf(Sd0 + P * Sd1)[0], 2.0):.2f} kg')
print(f'    crash force on the hand at worst SF 1 (first yield at one spot):          {solve_for(lambda Fc: worst_sf(Sc0 + Fc * Sc1)[0], 1.0, hi=2000):.0f} N'
      f'  (99 % of the part: {solve_for(lambda Fc: worst_sf(Sc0 + Fc * Sc1)[1], 1.0, hi=4000):.0f} N)')
_PAY = PAY; PAY = 0.0; tau0 = abs(wrench(dict(qf, lift=0.4))[1][1]); PAY = 1.0; tau1 = abs(wrench(dict(qf, lift=0.4))[1][1]) - tau0; PAY = _PAY
print(f'    compare, the shoulder-pitch servo (C001 1.9 N m x 2:1 gears, arm alone {tau0:.2f} N m): payload at stall {(3.8 - tau0) / tau1:.2f} kg, '
      f'at the 65 % torque limit {(0.65 * 3.8 - tau0) / tau1:.2f} kg')
# ---------------------------------------------------------------- picture: worst dynamic case, cuts through the outer rib and the servo
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
worst = max(res[:3], key=lambda t: t[1].max())
fig, ax = plt.subplots(1, 3, figsize=(20, 7.5))
for A_, (title, mask, a, b_) in zip(ax, (('cut through the outer rib (y %.0f)' % ((B.RIBS[1][0] + B.RIBS[1][1]) / 2 * 1000), np.abs(C[:, 1] - (B.RIBS[1][0] + B.RIBS[1][1]) / 2 * 1000) < h * 0.6, 0, 2),
                                         ('cut through the inner rib (y %.0f)' % ((B.RIBS[0][0] + B.RIBS[0][1]) / 2 * 1000), np.abs(C[:, 1] - (B.RIBS[0][0] + B.RIBS[0][1]) / 2 * 1000) < h * 0.6, 0, 2),
                                         ('back plate (x < 9), seen from the front', C[:, 0] < WTm + 6.1, 1, 2))):
    sc = A_.scatter(C[mask, a], C[mask, b_], c=np.clip(worst[1][mask] / PETG, 0, 0.4), s=30, marker='s', cmap='inferno', vmin=0, vmax=0.4)
    A_.set_aspect('equal'); A_.set_title(title); A_.set_xlabel('x (mm)' if a == 0 else 'y (mm)'); A_.set_ylabel('z (mm)')
fig.colorbar(sc, ax=ax, shrink=0.7, label='von Mises / 38 MPa (0.33 = safety factor 3)')
fig.suptitle(f'mini v0 shoulder block FEA: {worst[0]} (payload {PAY*1000:.0f} g), voxels {h} mm')
out = os.path.join(HERE, 'reports', 'fea_shoulder_block.png'); plt.savefig(out, dpi=80); print('\npicture', out, f'({time.time() - t0:.0f} s)')
