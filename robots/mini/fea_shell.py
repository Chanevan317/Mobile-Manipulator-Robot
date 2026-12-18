"""Voxel FEA of the torso shell carrying the camera head (neck + head ~0.23 kg + pan servo, on the pan holder under the top wall).
Held round the 4 M5 on its back wall (clamped against the carriage plate). Strength PETG values 30 / 15 MPa (the shell is PLA+,
stronger); layers normal to x (printed on its back). The shoulder blocks carry the arms straight to the bolts: not in here.
Run: python fea_shell.py [voxel mm, default 1.2]  (~8 min)"""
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
v = v[keep]; m = VF.Model(v, h, o); X = m.xyz
print(f'h {h}: {len(v)} voxels ({len(v)*h**3/1000:.0f} cm3, CAD {sh.volume()/1000:.0f}), {3*len(X)} DOF', flush=True)
nodes = np.unique(m.conn)
back = nodes[np.abs(X[nodes, 0] - X[nodes, 0].min()) < 1e-6]
face = back[np.min([np.hypot(X[back, 1] - sy * by * 1000, X[back, 2] - (B.PZ + bz) * 1000) for by, bz in B.BOLTS for sy in (1, -1)], axis=0) <= 10.0]
m.factor(face, method='direct'); print(f'fixed {len(face)} nodes round the 4 M5 ({time.time()-t0:.0f} s)', flush=True)
# pan servo sits in the holder; the head stands on the pan servo: load into the holder + top-wall nodes round the pan axis
PX = B.PANX * 1000; TZ1 = B.TZ1 * 1000
hold = nodes[(np.abs(X[nodes, 0] - PX) < 28) & (np.abs(X[nodes, 1]) < 28) & (X[nodes, 2] > TZ1 - 45)]
mass = 0.23 + 0.055; COM = np.array([34.0, 35.0, 215.0]); CAM = np.array([55.0, 0.0, 223.0])
def case(lab, acc=(0, 0), g=1.3, push=None):
    F = mass * np.array([acc[0], acc[1], -9.81 * g]); M = np.cross(COM - [PX, 0, TZ1], F)
    if push is not None: F = F + push; M = M + np.cross(CAM - [PX, 0, TZ1], push)
    Fn = np.zeros((len(X), 3)); Fn[hold] += VF.rbe3(X, hold, F, M * 1.0, np.array([PX, 0, TZ1]))
    u = m.solve(Fn); S = m.stress(u); vm = VF.von_mises(S)
    il = np.sqrt(np.maximum(S[:, 0], 0) ** 2 + 3 * (S[:, 5] ** 2 + S[:, 4] ** 2))      # layers normal to x (printed on its back)
    p = lambda a: np.percentile(a, 99)
    i = np.argmax(vm); cam = u[hold].mean(0)
    print(f'{lab:44s} vM 99% {p(vm):5.2f} max {vm.max():5.2f} MPa at {np.round(m.cen[i]).astype(int)}; across layers 99% {p(il):5.2f} max {il.max():5.2f}; '
          f'SF 99% {min(30/p(vm), 15/p(il)):5.1f} worst {min(30/vm.max(), 15/il.max()):4.1f}; head mount moves {np.round(cam, 3)} mm', flush=True)
case('head, braking forward (1.3 g + 3 m/s2)', acc=(3, 0))
case('head, braking sideways', acc=(0, 3))
case('bump: 20 N sideways on the camera', g=1.0, push=np.array([0, 20.0, 0]))
case('bump: 20 N forward-back on the camera', g=1.0, push=np.array([-20.0, 0, 0]))
case('lean on it: 50 N down on the camera', g=1.0, push=np.array([0, 0, -50.0]))
