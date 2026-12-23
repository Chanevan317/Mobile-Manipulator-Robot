"""What the wrist camera sees (pinhole, 87 deg H, 640 x 360, as the sim's rough HD USB camera) with the gripper closed on a
40 mm box and fully open -> CAD/mini/arm/preview_wrist_view.png"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, math
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, HERE)
import arm_cad as A
from lib import xf, mesh_arrays, box
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection

W_, H_ = 640, 360; FX = (W_ / 2) / math.tan(math.radians(87.0 / 2))
LINKS = ('hand', 'crank_a', 'crank_b', 'rocker_a', 'rocker_b', 'finger_a', 'finger_b')
COL = {'finray': '#1f9bd1', 'crank': '#2a2a2e', 'rocker': '#6f7480', 'finger': '#d9a441', 'box': '#c0504d'}
P = A.build()
VIEWS = [(0.0, A.JAW_MAX * 0.55, True), (A.CAM_TILT, A.JAW_MAX * 0.55, True), (15.0, A.JAW_MAX * 0.55, True),
         (0.0, A.JAW_MAX, False), (A.CAM_TILT, A.JAW_MAX, False), (15.0, A.JAW_MAX, False)]
fig, axs = plt.subplots(2, 3, figsize=(15, 6.2)); axs = axs.ravel()
for ax, (tilt, q, obj) in zip(axs, VIEWS):
    Ci = np.linalg.inv(A.cam_frame(tilt))
    ttl = f'tilt {tilt:+.0f} deg' + (' (straight down)' if tilt == 0 else ' (default)' if tilt == A.CAM_TILT else ' (most toward the fingers)') + (', 40 mm box' if obj else ', fully open')
    Wg = A.grip_frames(q); tris, cols, dep = [], [], []
    items = [(ln, nm, d['solid'], d['kind']) for (ln, nm), d in P.items() if ln in LINKS and d['kind'] != 'servo']
    if obj:
        z0 = A.TCP_Z; items.append(('hand', 'box', box(-20, 20, -20, 20, z0 - 40, z0 + 20), 'print'))
    for ln, nm, sol, kind in items:
        if nm in ('camera_board', 'camera_cradle'): continue
        V, Fc = mesh_arrays(xf(sol, Ci @ Wg[ln])); T_ = V[Fc]
        ok = (T_[:, :, 0] > 5).all(1); T_ = T_[ok]
        uv = np.stack([W_ / 2 - FX * T_[:, :, 1] / T_[:, :, 0], H_ / 2 - FX * T_[:, :, 2] / T_[:, :, 0]], -1)
        n = np.cross(T_[:, 1] - T_[:, 0], T_[:, 2] - T_[:, 0]); n /= np.linalg.norm(n, axis=1)[:, None] + 1e-9
        sh = 0.5 + 0.5 * np.clip(-n[:, 0], 0, 1)
        c = COL.get(nm.split('_')[0], COL.get(ln.split('_')[0], '#e6e6e2'))
        tris.append(uv); cols.append(np.clip(np.array(matplotlib.colors.to_rgb(c))[None] * sh[:, None], 0, 1)); dep.append(T_[:, :, 0].mean(1))
    uv = np.concatenate(tris); cl = np.concatenate(cols); o = np.argsort(-np.concatenate(dep))
    ax.add_collection(PolyCollection(uv[o], facecolors=cl[o], edgecolors='none'))
    ax.set_xlim(0, W_); ax.set_ylim(H_, 0); ax.set_aspect('equal'); ax.set_facecolor('#f4efe6'); ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(ttl)
fig.suptitle('wrist camera view at the tilt range (640 x 360, ~87 deg wide; floor not drawn)')
out = os.path.join(HERE, '..', '..', 'CAD', 'mini', 'arm', 'preview_wrist_view.png'); plt.tight_layout(); plt.savefig(out, dpi=90); print('picture', out)
