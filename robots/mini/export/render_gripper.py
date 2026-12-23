"""Picture of the parallel twin-claw gripper (hand link, left arm) closed and fully open -> CAD/mini/arm/preview_gripper.png"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, HERE)
import arm_cad as A
from lib import xf, mesh_arrays
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

LINKS = ('hand', 'crank_a', 'crank_b', 'rocker_a', 'rocker_b', 'finger_a', 'finger_b')
COL = {'finray': '#1f9bd1', 'crank': '#2a2a2e', 'rocker': '#6f7480', 'finger': '#d9a441', 'servo': '#1c1c1f', 'print': '#e6e6e2'}
P = A.build()
fig = plt.figure(figsize=(13, 7))
views = [(0.0, 12, 10, 'closed, from the front (+x)'), (A.JAW_MAX, 12, 10, f'open {2 * A.JAW_STROKE + 2:.0f} mm, from the front'),
         (A.JAW_MAX * 0.5, 20, -40, 'half open, 3/4 view')]
for k, (q, el, az, ttl) in enumerate(views):
    W = A.grip_frames(q); ax = fig.add_subplot(1, 3, k + 1, projection='3d'); allv = []; tris = []; cols = []
    for (ln, nm), d in P.items():
        if ln not in LINKS or nm == 'S6': continue
        if nm == 'front_cover' and k < 2: continue          # front views: cover off, to show the linkage
        V, Fc = mesh_arrays(xf(d['solid'], W[ln])); allv.append(V)
        c = COL['servo'] if d['kind'] == 'servo' else COL.get(nm.split('_')[0], COL.get(ln.split('_')[0], COL['print']))
        n = np.cross(V[Fc][:, 1] - V[Fc][:, 0], V[Fc][:, 2] - V[Fc][:, 0]); n /= np.linalg.norm(n, axis=1)[:, None] + 1e-9
        sh = 0.55 + 0.45 * np.clip(n @ np.array([0.7, -0.3, 0.6]), 0, 1)
        tris.append(V[Fc]); cols.append(np.clip(np.array(matplotlib.colors.to_rgb(c))[None] * sh[:, None], 0, 1))
    pc = Poly3DCollection(np.concatenate(tris), edgecolor='none', facecolor=np.concatenate(cols)); ax.add_collection3d(pc)
    V = np.vstack(allv); lo, hi = V.min(0), V.max(0)
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2]); ax.set_box_aspect(tuple(hi - lo))
    ax.view_init(el, az); ax.set_axis_off(); ax.set_title(ttl)
fig.suptitle('mini arm gripper: parallel twin claw (black = geared cranks, grey = parallel links, yellow = fingers, blue = Fin Ray TPU fingertips)')
out = os.path.join(HERE, '..', '..', 'CAD', 'mini', 'arm', 'preview_gripper.png')
plt.subplots_adjust(0, 0, 1, 0.93, 0, 0); plt.savefig(out, dpi=90); print('picture', out)
