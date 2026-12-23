"""Voxel FEA of the torso shell carrying the camera head (head v5: neck + tilt servo + fork + Gemini 2, masses from the URDF,
+ the pan servo, on the pan holder under the top wall). Held round the 4 M5 on its back wall (clamped against the carriage
plate). PLA+: E 3200, strength 38 / 19 MPa in / across the layers (layers normal to x: printed on its back); sustained
stress <= 25 % (creep). The shoulder blocks carry the arms straight to the bolts: not in here. Also: the camera-top force at
which the shell's worst spot reaches SF 1 (capacity).
Run: python checks/fea_shell.py [voxel mm, default 1.2]  (~8 min)"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, io, contextlib, time, numpy as np
sys.path.insert(0, '.')
sys.path.insert(0, os.path.join('..', '..', 'mobile_manipulator_description', 'generator'))
import voxel_fea as VF
with contextlib.redirect_stdout(io.StringIO()):
    import build_mini as B
h = float(sys.argv[1]) if len(sys.argv) > 1 else 1.2
t0 = time.time()
sh = B.NAMED[('torso', 'shell')].scale((1000, 1000, 1000))
o = (-200 * h, -200 * h, -200 * h)
v = VF.voxelize(sh, h, o)
import scipy.sparse as sp, scipy.sparse.csgraph as cg
m0 = VF.Model(v, h, o); nv = len(v); C8 = m0.conn
G = sp.coo_matrix((np.ones(C8.size), (np.repeat(np.arange(nv), C8.shape[1]), C8.ravel() + nv)), shape=(nv + len(m0.xyz),) * 2)
nc, lab = cg.connected_components(G, directed=False); big = np.bincount(lab[:nv]).argmax()
keep = lab[:nv] == big; print('islands dropped:', nc - 1 - 0, 'voxels', (~keep).sum(), 'at', [np.round(m0.cen[~keep & (lab[:nv] == k)].mean(0)).astype(int) for k in np.unique(lab[:nv][~keep])][:8])
v = v[keep]; m = VF.Model(v, h, o, E=3200.0); X = m.xyz
S_IN, S_X, CREEP = 38.0, 19.0, 0.25
print(f'h {h}: {len(v)} voxels ({len(v)*h**3/1000:.0f} cm3, CAD {sh.volume()/1000:.0f}), {3*len(X)} DOF', flush=True)
nodes = np.unique(m.conn)
back = nodes[np.abs(X[nodes, 0] - X[nodes, 0].min()) < 1e-6]
face = back[np.min([np.hypot(X[back, 1] - sy * by * 1000, X[back, 2] - (B.PZ + bz) * 1000) for by, bz in B.BOLTS for sy in (1, -1)], axis=0) <= 10.0]
m.factor(face, method='direct'); print(f'fixed {len(face)} nodes round the 4 M5 ({time.time()-t0:.0f} s)', flush=True)
# pan servo sits in the holder; the head stands on the pan servo: load into the holder + top-wall nodes round the pan axis
PX = B.PANX * 1000; TZ1 = B.TZ1 * 1000
hold = nodes[(np.abs(X[nodes, 0] - PX) < 28) & (np.abs(X[nodes, 1]) < 28) & (X[nodes, 2] > TZ1 - 45)]
import check_chain as CC
Mt = np.linalg.inv(CC.fk('torso', {})); mass = 0.055; mom = np.zeros(3)                 # pan servo (in the holder: its weight on the holder too)
mom += 0.055 * np.array([PX, 0, TZ1 - 25.0])
for lk in B.robot.findall('link'):
    if lk.get('name') not in ('neck', 'head', 'head_camera'): continue
    i_ = lk.find('inertial'); mk = float(i_.find('mass').get('value')); o_ = [float(x) for x in i_.find('origin').get('xyz').split()]
    mass += mk; mom += mk * (Mt @ CC.fk(lk.get('name'), {}) @ np.r_[o_, 1])[:3] * 1000
COM = mom / mass
import head_cad as HC
CAM = np.array([PX + HC.CAM['x'][1], 0.0, TZ1 + HC.TZ + HC.CAMZ + HC.CAM['z']])         # camera top front edge (pan 0, tilt 0)
print(f'head + pan servo {mass * 1000:.0f} g, COM {np.round(COM).astype(int)} mm (torso frame); bump point {np.round(CAM).astype(int)}')
def sfs(S):
    vm = VF.von_mises(S); il = np.sqrt(np.maximum(S[:, 0], 0) ** 2 + 3 * (S[:, 5] ** 2 + S[:, 4] ** 2))
    return min(S_IN / vm.max(), S_X / il.max()), min(S_IN / np.percentile(vm, 99), S_X / np.percentile(il, 99))
def case(lab, acc=(0, 0), g=1.3, push=None, sustained=False, ret=False):
    F = mass * np.array([acc[0], acc[1], -9.81 * g]); M = np.cross(COM - [PX, 0, TZ1], F)
    if push is not None: F = F + push; M = M + np.cross(CAM - [PX, 0, TZ1], push)
    Fn = np.zeros((len(X), 3)); Fn[hold] += VF.rbe3(X, hold, F, M * 1.0, np.array([PX, 0, TZ1]))
    u = m.solve(Fn); S = m.stress(u); vm = VF.von_mises(S)
    if ret: return S
    il = np.sqrt(np.maximum(S[:, 0], 0) ** 2 + 3 * (S[:, 5] ** 2 + S[:, 4] ** 2))      # layers normal to x (printed on its back)
    p = lambda a: np.percentile(a, 99)
    i = np.argmax(vm); cam = u[hold].mean(0)
    print(f'{lab:44s} vM 99% {p(vm):5.2f} max {vm.max():5.2f} MPa at {np.round(m.cen[i]).astype(int)}; across layers 99% {p(il):5.2f} max {il.max():5.2f}; '
          f'SF 99% {min(S_IN/p(vm), S_X/p(il)):5.1f} worst {min(S_IN/vm.max(), S_X/il.max()):4.1f}' + (f' (creep SF {CREEP * min(S_IN/vm.max(), S_X/il.max()):.1f})' if sustained else '')
          + f'; head mount moves {np.round(cam, 3)} mm', flush=True)
case('head, braking forward (1.3 g + 3 m/s2)', acc=(3, 0))
case('head, braking sideways', acc=(0, 3))
case('bump: 20 N sideways on the camera', g=1.0, push=np.array([0, 20.0, 0]))
case('bump: 20 N forward-back on the camera', g=1.0, push=np.array([-20.0, 0, 0]))
case('lean on it: 50 N down on the camera', g=1.0, push=np.array([0, 0, -50.0]))
case('head weight only (sustained)', g=1.0, sustained=True)
# capacity: camera-top force (each direction) at which the worst spot reaches SF 1, with the head's weight on
S0 = case('', g=1.0, ret=True)
for lab, d in (('back', (-1, 0, 0)), ('sideways', (0, 1, 0)), ('down', (0, 0, -1))):
    S1 = case('', g=1.0, push=np.array(d, float), ret=True) - S0
    lo, hi = 0.0, 2000.0
    for _ in range(40):
        mid = (lo + hi) / 2; lo, hi = (mid, hi) if sfs(S0 + mid * S1)[0] > 1 else (lo, mid)
    print(f'capacity: {lo:5.0f} N {lab} on the camera top front edge -> worst spot SF 1 (first yield)', flush=True)
