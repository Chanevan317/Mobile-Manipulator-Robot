"""How much of the arms' work area the head camera (Orbbec Gemini 2) sees: one fixed head pose vs tilt-only presets vs
pan + tilt, both hands in one picture, the tote, and the floor ahead for navigation. TCP points only, no occlusion by the
arms, 5 deg margin round the gripper. Offline (numpy + mini.urdf). Run: python checks/check_head_view.py (about 2 min)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import sys, math, numpy as np
sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.dirname(__import__('os').path.abspath(__file__))))
import mini_ik as M
m = M.Mini(); rng = np.random.default_rng(0)
ARM = ['shoulder_pitch', 'shoulder_roll', 'elbow_pitch', 'forearm_roll', 'wrist_pitch', 'wrist_pan']
D = math.radians
FOVS = {'RGB 16:9 (86x55)': (86, 55), 'RGB 4:3 (63x50)': (63, 50), 'depth (91x66)': (91, 66)}
MARGIN = 5.0                                  # deg kept free round the gripper (it has a size)
L = 0.4                                       # lift: everything below is relative to the torso, lift only shifts it

def cam(pan, tilt):
    return m.link('head_camera', {'lift': L, 'head_pan': D(pan), 'head_tilt': D(tilt)})

def sees(W, P, fov):
    """P (n,3) world points -> bool, inside the FOV (x forward, y left, z up in the camera link) with MARGIN"""
    p = (P - W[:3, 3]) @ W[:3, :3]
    h = np.degrees(np.arctan2(p[:, 1], p[:, 0])); v = np.degrees(np.arctan2(p[:, 2], p[:, 0]))
    return (p[:, 0] > 0.05) & (abs(h) <= fov[0] / 2 - MARGIN) & (abs(v) <= fov[1] / 2 - MARGIN)

# work points: random joints in the limits, TCP of each arm; keep the front work area, one point per 2 cm voxel
N = 40000; pts = {}
for side in ('left', 'right'):
    lo = np.array([m.limits[f'{side}_{n}'][0] for n in ARM]); hi = np.array([m.limits[f'{side}_{n}'][1] for n in ARM])
    X = lo + rng.random((N, 6)) * (hi - lo)
    P = np.array([m.link(f'{side}_tcp', {'lift': L, **{f'{side}_{n}': x for n, x in zip(ARM, row)}})[:3, 3] for row in X])
    pts[side] = (P, X)
sh = m.link('left_shoulder', {'lift': L})[:3, 3]
print('camera vs shoulder (m): ', (cam(0, 0)[:3, 3] - sh).round(3), ' shoulder at', sh.round(3))

def front(P): return P[:, 0] >= sh[0] + 0.10                     # at least 10 cm in front of the shoulder line
def vox(P):
    k = np.unique(np.floor(P / 0.02).astype(int), axis=0); return (k + 0.5) * 0.02
W_all = np.vstack([vox(pts[s][0][front(pts[s][0])]) for s in ('left', 'right')])
zr = W_all[:, 2] - sh[2]
bands = {'all front': np.ones(len(W_all), bool), 'low  (>25 cm under shoulder: table, hand down)': zr < -0.25,
         'mid  (-25..0 cm)': (zr >= -0.25) & (zr < 0), 'high (above shoulder: shelf)': zr >= 0}
print('front work points (2 cm voxels):', len(W_all), {k: int(v.sum()) for k, v in bands.items()})
print('reach: x', W_all[:, 0].min().round(2), '..', W_all[:, 0].max().round(2), ' y', W_all[:, 1].min().round(2), '..', W_all[:, 1].max().round(2),
      ' z rel shoulder', zr.min().round(2), '..', zr.max().round(2))

PANS = np.arange(-90, 91, 5); TILTS = np.arange(-20, 61, 2)
for fname, fov in FOVS.items():
    print(f'\n=== {fname}, margin {MARGIN} deg ===')
    S = {(p, t): sees(cam(p, t), W_all, fov) for p in PANS for t in TILTS}
    # 1. one static pose (pan 0 is symmetric; still search all)
    best = max(S, key=lambda k: S[k].sum())
    print(f'STATIC best pose pan {best[0]} tilt {best[1]}:', {k: f'{100 * S[best][v].mean():.0f}%' for k, v in bands.items()})
    # 2. tilt only (pan 0): best tilt per band, and the band union
    for k, v in bands.items():
        bt = max(TILTS, key=lambda t: S[(0, t)][v].sum())
        print(f'  TILT ONLY, best for {k:48s}: tilt {bt:3d} -> {100 * S[(0, bt)][v].mean():.0f}%')
    anyt = np.any([S[(0, t)] for t in TILTS], axis=0)
    print('  TILT ONLY, some tilt sees it:', {k: f'{100 * anyt[v].mean():.0f}%' for k, v in bands.items()})
    anyp = np.any(list(S.values()), axis=0)
    print('  PAN+TILT, some pose sees it:', {k: f'{100 * anyp[v].mean():.0f}%' for k, v in bands.items()})

    # 3. both hands at once (bimanual): random pairs of front points
    Pl = pts['left'][0][front(pts['left'][0])]; Pr = pts['right'][0][front(pts['right'][0])]
    n = 4000; A = Pl[rng.integers(len(Pl), size=n)]; B = Pr[rng.integers(len(Pr), size=n)]
    gap = np.linalg.norm(A - B, axis=1)
    both = lambda k: sees(cam(*k), A, fov) & sees(cam(*k), B, fov)
    bs = both(best).mean()
    tilt_any = np.any([both((0, t)) for t in TILTS], axis=0).mean()
    pt_any = np.any([both((p, t)) for p in PANS[::2] for t in TILTS[::2]], axis=0).mean()
    near = gap < 0.25
    print(f'  BOTH HANDS in one picture: static {100*bs:.0f}%, tilt-only {100*tilt_any:.0f}%, pan+tilt {100*pt_any:.0f}%'
          f'  | hands < 25 cm apart (working together): static {100*both(best)[near].mean():.0f}%')

# tote (behind) and navigation
P = np.array([[x, y, z] for x in np.linspace(-0.28, 0.04, 9) for y in np.linspace(-0.28, 0.28, 9) for z in (0.235 + 0.01,)])
vis = max(sees(cam(p, t), P, FOVS['RGB 16:9 (86x55)']).mean() for p in PANS for t in TILTS)
print(f'\nTOTE floor (behind the column): best any head pose sees {100*vis:.0f}% of it')
print('\nNAVIGATION: floor seen straight ahead (m from the camera foot) by tilt, depth FOV 66 deg tall')
for Lf in (0.0, 0.4, 0.871):
    h = m.link('head_camera', {'lift': Lf})[2, 3]
    row = []
    for t in (0, 10, 20, 30, 40, 60):
        lo_a, hi_a = t + 33 - MARGIN, t - 33 + MARGIN
        near_ = h / math.tan(D(lo_a)) if lo_a < 90 else 0
        far_ = h / math.tan(D(hi_a)) if hi_a > 0 else float('inf')
        row.append(f'tilt {t:2d}: {near_:.2f}..{"inf" if far_ == float("inf") else f"{far_:.1f}"}')
    print(f'  lift {Lf:.2f} (camera {h:.2f} m up):  ' + ' | '.join(row))

print('\n\n######## REALISTIC WORK BOX: 10..40 cm in front of the shoulder line, |y| <= 0.25, 40 cm under .. 5 cm over the shoulder')
box = (W_all[:, 0] <= sh[0] + 0.40) & (abs(W_all[:, 1]) <= 0.25) & (zr >= -0.40) & (zr <= 0.05)
WB = W_all[box]; zb = WB[:, 2] - sh[2]
bb = {'box all': np.ones(len(WB), bool), 'table level (-40..-20)': zb < -0.20, 'middle (-20..-5)': (zb >= -0.20) & (zb < -0.05), 'shoulder level (-5..+5)': zb >= -0.05}
print('points', {k: int(v.sum()) for k, v in bb.items()})
for fname in ('RGB 16:9 (86x55)', 'depth (91x66)'):
    fov = FOVS[fname]; print(f'--- {fname}')
    S = {(p, t): sees(cam(p, t), WB, fov) for p in PANS for t in TILTS}
    best = max(S, key=lambda k: S[k].sum())
    print(f'  STATIC best pan {best[0]} tilt {best[1]}:', {k: f'{100 * S[best][v].mean():.0f}%' for k, v in bb.items()})
    for k, v in bb.items():
        bt = max(TILTS, key=lambda t: S[(0, t)][v].sum()); print(f'  tilt-only best for {k:25s}: tilt {bt:3d} -> {100 * S[(0, bt)][v].mean():.0f}%')
    anyp = np.any(list(S.values()), axis=0); print('  pan+tilt some pose:', {k: f'{100 * anyp[v].mean():.0f}%' for k, v in bb.items()})
    # both hands inside the box
    inb = lambda P: (P[:, 0] >= sh[0] + 0.10) & (P[:, 0] <= sh[0] + 0.40) & (abs(P[:, 1]) <= 0.25) & (P[:, 2] - sh[2] >= -0.40) & (P[:, 2] - sh[2] <= 0.05)
    Pl = pts['left'][0][inb(pts['left'][0])]; Pr = pts['right'][0][inb(pts['right'][0])]
    n = 3000; A = Pl[rng.integers(len(Pl), size=n)]; B = Pr[rng.integers(len(Pr), size=n)]
    both = lambda k: sees(cam(*k), A, fov) & sees(cam(*k), B, fov)
    bst = max(((0, t) for t in TILTS), key=lambda k: both(k).sum())
    print(f'  both hands in box, in one picture: static best (tilt {bst[1]}) {100*both(bst).mean():.0f}%, tilt-only any {100*np.any([both((0,t)) for t in TILTS],axis=0).mean():.0f}%, pan+tilt any {100*np.any([both((p,t)) for p in PANS[::2] for t in TILTS[::2]],axis=0).mean():.0f}%')
    # how far is the work from the camera
d = np.linalg.norm(WB - cam(0, 0)[:3, 3], axis=1); print('distance camera -> work box: median', np.median(d).round(2), 'min', d.min().round(2), 'max', d.max().round(2))
