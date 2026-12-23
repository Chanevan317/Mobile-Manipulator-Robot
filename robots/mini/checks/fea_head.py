"""Voxel FEA of the mini head v5 (head_cad.py), PLA+: the camera fork and the neck.
Material PLA+ (printed): E 3200 MPa, nu 0.35; strength 38 MPa in the layers, 19 MPa across them (conservative for PLA+,
~85 % of typical datasheet values). PLA creeps: for loads that stay on (the camera's weight), keep the stress under ~25 %
of the strength (9.5 / 4.75 MPa), reported as 'creep SF' (>= 1 is fine).
  fork: held where it sits on the two tilt-servo horns (prong faces, r <= 11 mm round the axis); the camera's load enters
        through the seat plate's top + the back plate's front face (where the camera sits / is screwed)
  neck: held on the pan horn (disc bottom, r <= 11 mm); the tilt servo is a stiff stand-in (x50) filling the clamp; the
        head's load (camera + fork + tilt servo) enters through the servo
Print orientation (export_head.py): both parts with +x up (layers normal to x).
Run: python checks/fea_head.py [voxel mm, default 1.0]"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, io, time, contextlib
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'mobile_manipulator_description', 'generator'))
import voxel_fea as VF
import head_cad as HC
from arm_cad import xf, sv, hull
E_PLA, S_IN, S_ACROSS, CREEP = 3200.0, 38.0, 19.0, 0.25
G, DYN_G, DYN_A = 9.81, 1.3, 3.0
h = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
P = HC.build()
M_CAM, M_FORK, M_TILT = 0.097, P[('head', 'camera_fork')]['solid'].volume() / 1000 * 1.24 * 0.8 / 1000, 0.055
CAM_C = np.array([0.0, 0.0, HC.CAMZ])                            # camera centre in H (mm)
TOP_FRONT = np.array([HC.CAM['x'][1], 0.0, HC.CAMZ + HC.CAM['z']])
END = np.array([0.0, HC.CAM['y'][1], HC.CAMZ])
TOP = np.array([0.0, 0.0, HC.CAMZ + HC.CAM['z']])


def cases(m_head):
    """(label, force N, point mm (H frame), sustained?) for the camera; gravity / braking scale the head mass"""
    g = lambda a, gg: (m_head * np.array([a[0], a[1], -G * gg]))
    return [('weight only (sustained)', g((0, 0), 1.0), CAM_C, True),
            ('braking forward (1.3 g + 3 m/s2)', g((DYN_A, 0), DYN_G), CAM_C, False),
            ('braking sideways', g((0, DYN_A), DYN_G), CAM_C, False),
            ('bump: 20 N back on the camera top front', np.array([-20.0, 0, 0]), TOP_FRONT, False),
            ('bump: 20 N sideways on the camera end', np.array([0, -20.0, 0]), END, False),
            ('lean: 50 N down on the camera top', np.array([0, 0, -50.0]), TOP, False)]


def report(lab, S, sustained, layer_axis, dmax):
    vm = VF.von_mises(S); a = layer_axis
    sh = {0: (4, 5), 1: (3, 5), 2: (3, 4)}[a]                    # shear components on the layer plane (voxel_fea order xx yy zz xy yz zx)
    il = np.sqrt(np.maximum(S[:, a], 0) ** 2 + 3 * (S[:, sh[0]] ** 2 + S[:, sh[1]] ** 2))
    p = lambda x: np.percentile(x, 99)
    sf99 = min(S_IN / p(vm), S_ACROSS / max(p(il), 1e-9)); sfm = min(S_IN / vm.max(), S_ACROSS / max(il.max(), 1e-9))
    line = f'  {lab:42s} vM 99% {p(vm):5.2f} max {vm.max():5.2f} | across layers 99% {p(il):5.2f} max {il.max():5.2f} MPa | SF 99% {sf99:6.1f} worst {sfm:5.1f}'
    if sustained: line += f' | creep SF {sfm * CREEP:4.1f}'
    print(line + f' | camera moves {dmax:.3f} mm', flush=True)
    return sfm


def keep_big(m0, v):
    import scipy.sparse as sp, scipy.sparse.csgraph as cg
    nv = len(v); C8 = m0.conn
    Gm = sp.coo_matrix((np.ones(C8.size), (np.repeat(np.arange(nv), C8.shape[1]), C8.ravel() + nv)), shape=(nv + len(m0.xyz),) * 2)
    _, lab = cg.connected_components(Gm, directed=False)
    return lab[:nv] == np.bincount(lab[:nv]).argmax()


def fork():
    t0 = time.time()
    s = P[('head', 'camera_fork')]['solid']; o = tuple(np.array(s.bounding_box()[:3]) - 3 * h)
    v = VF.voxelize(s, h, o); m0 = VF.Model(v, h, o, E=E_PLA); v = v[keep_big(m0, v)]
    m = VF.Model(v, h, o, E=E_PLA); X = m.xyz; nodes = np.unique(m.conn)
    r = np.hypot(X[nodes, 0], X[nodes, 2]); ay = np.abs(X[nodes, 1])
    # prong faces on the horns: output prong inner face |y| 18.7, idler prong inner face y 25.7 (boss on the idler)
    fix = nodes[(r <= 11.0) & ((np.abs(X[nodes, 1] + 18.7) < 0.6 * h) | (np.abs(X[nodes, 1] - 25.7) < 0.6 * h))]
    m.factor(fix, method='direct')
    seat = nodes[((np.abs(X[nodes, 2] - (HC.SEAT + HC.PLT)) < 0.6 * h) | (np.abs(X[nodes, 0] - HC.BACK[1]) < 0.6 * h)) & (X[nodes, 2] >= HC.SEAT + HC.PLT - 0.6 * h)]
    print(f'fork: h {h} mm, {len(v)} voxels ({len(v) * h ** 3 / 1000:.1f} cm3, CAD {s.volume() / 1000:.1f}), fixed {len(fix)} nodes, load on {len(seat)} ({time.time() - t0:.0f} s)')
    worst = 1e9
    for lab, F, pt, sus in cases(M_CAM):
        Fn = np.zeros((len(X), 3)); Fn[seat] += VF.rbe3(X, seat, F, np.cross(pt - CAM_C, F), CAM_C)
        u = m.solve(Fn); S = m.stress(u)
        worst = min(worst, report(lab, S, sus, 0, np.abs(u[seat]).max()))
    return worst


def neck():
    t0 = time.time()
    s = P[('neck', 'neck')]['solid']; st = hull(P[('neck', 'tilt_servo')]['solid'])
    lo = np.minimum(s.bounding_box()[:3], st.bounding_box()[:3]); o = tuple(np.array(lo) - 3 * h)
    vn = VF.voxelize(s, h, o)
    key = lambda a: (a[:, 0].astype(np.int64) + 5000) * 10 ** 8 + (a[:, 1] + 5000) * 10 ** 4 + (a[:, 2] + 5000)
    vs = VF.voxelize(st, h, o); vs = vs[~np.isin(key(vs), key(vn))]
    vox = np.vstack([vn, vs]); nb = len(vn)
    m0 = VF.Model(vox, h, o, E=E_PLA); k = keep_big(m0, vox); vox = vox[k]; nb = int(k[:nb].sum())
    m = VF.Model(vox, h, o, E=E_PLA, scale=np.r_[np.ones(nb), np.full(len(vox) - nb, 50.0)]); X = m.xyz
    nn = np.unique(m.conn[:nb]); sn = np.setdiff1d(np.unique(m.conn[nb:]), nn)
    zb = X[nn, 2].min()
    fix = nn[(np.abs(X[nn, 2] - zb) < 0.6 * h) & (np.hypot(X[nn, 0], X[nn, 1]) <= 11.0)]
    m.factor(fix, method='direct')
    print(f'neck: h {h} mm, {nb} neck voxels ({nb * h ** 3 / 1000:.1f} cm3, CAD {s.volume() / 1000:.1f}), servo {len(vox) - nb}, fixed {len(fix)} ({time.time() - t0:.0f} s)')
    ax = np.array([0.0, 0.0, HC.TZ])                                # tilt axis in N
    worst = 1e9; mh = M_CAM + M_FORK
    for lab, F, pt, sus in cases(mh):
        Ft = F + M_TILT * (F / mh if lab.startswith(('weight', 'braking')) else 0)     # the tilt servo's own weight on its clamp
        Mt = np.cross(pt + ax - ax, F)                              # moment about the tilt axis (pt is in H = N - (0,0,TZ))
        Fn = np.zeros((len(X), 3)); Fn[sn] += VF.rbe3(X, sn, Ft, Mt, ax)
        u = m.solve(Fn); S = m.stress(u)[:nb]
        worst = min(worst, report(lab, S, sus, 0, np.abs(u[sn]).max()))   # neck prints on its back (layers normal to x, export_head)
    return worst


if __name__ == '__main__':
    print(f'PLA+: E {E_PLA:.0f} MPa, strength {S_IN:.0f} / {S_ACROSS:.0f} MPa (in / across the layers); head: camera {M_CAM * 1000:.0f} g, fork {M_FORK * 1000:.0f} g, tilt servo {M_TILT * 1000:.0f} g')
    wf = fork(); wn = neck()
    print(f'worst SF: fork {wf:.1f}, neck {wn:.1f}')
