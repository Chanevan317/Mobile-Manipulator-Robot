"""Preview picture of the follower SCARA arm from the CAD (printed parts + servos, bearings, rail, camera).

    cd mobile_manipulator_description/generator && python3 arm_render.py ../../CAD/SCARA_arm/preview_scara_arm.png
"""
import sys
sys.path.insert(0, '.')
import numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import arm
from lib import xf
from build import frames, build_parts, bought

POSE = dict(q=(30, -60, 40), pitch=10, roll=0, opening=50)     # deg, deg, mm
BG = (0.91, 0.93, 0.95)


def world():
    F = frames(POSE['q'], POSE['pitch'], POSE['roll'], POSE['opening'])     # lib.Rz / Ry / Rx take degrees
    build_parts(F)
    out = [(xf(p['solid'], p['frame']), p['color']) for p in arm.PARTS.values()]
    out += [(b['solid'], b['color']) for b in bought(F)]
    return out


def draw(ax, W, el, az, zoom=1.0, center=None, title=''):
    tris, cols = [], []
    for s, c in W:
        m = s.to_mesh(); t = np.asarray(m.vert_properties)[:, :3][np.asarray(m.tri_verts)]
        if len(t):
            tris.append(t); cols.append(np.tile(np.r_[c[:3]], (len(t), 1)))
    T_ = np.vstack(tris); C = np.vstack(cols)
    N = np.cross(T_[:, 1] - T_[:, 0], T_[:, 2] - T_[:, 0]); N /= np.linalg.norm(N, axis=1, keepdims=True) + 1e-12
    L = np.array([np.cos(np.radians(el + 25)) * np.cos(np.radians(az + 30)),
                  np.cos(np.radians(el + 25)) * np.sin(np.radians(az + 30)), np.sin(np.radians(el + 25))])
    sh = 0.35 + 0.65 * np.abs(N @ L)
    ax.add_collection3d(Poly3DCollection(T_, facecolors=np.c_[np.clip(C * sh[:, None], 0, 1), np.ones(len(sh))],
                                         edgecolor='none'))
    lo, hi = T_.reshape(-1, 3).min(0), T_.reshape(-1, 3).max(0)
    c = (lo + hi) / 2 if center is None else np.array(center); r = (hi - lo).max() / 2 / zoom
    ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
    ax.view_init(el, az); ax.set_proj_type('ortho'); ax.set_axis_off(); ax.set_facecolor(BG)
    if title:
        ax.set_title(title, fontsize=15)


def main(out):
    W = world()
    fig = plt.figure(figsize=(24, 17), facecolor=BG)
    draw(fig.add_subplot(2, 2, 1, projection='3d'), W, 25, -60, zoom=1.45, title='from the front left')
    allv = np.vstack([np.asarray(s.to_mesh().vert_properties)[:, :3] for s, _ in W])
    tip = allv[allv[:, 0] > np.percentile(allv[:, 0], 70)].mean(0)
    draw(fig.add_subplot(2, 2, 2, projection='3d'), W, 18, -35, zoom=2.3, center=tip,
         title='wrist: pitch, roll, gripper, camera on its tilting cradle')
    draw(fig.add_subplot(2, 2, 3, projection='3d'), W, 30, 130, zoom=1.45, title='from behind')
    ax = fig.add_subplot(2, 2, 4); ax.set_axis_off(); ax.set_facecolor(BG)
    q = POSE['q']
    lines = ['SCARA follower arm (the mono prototype\'s arm), 2026-12-15', '',
             'links 130 / 130 mm, STS3215 (C001, 7.4 V) on every joint, SO-100 sockets',
             'cables up the joint axes into the next clamshell',
             'gripper: rack and pinion, two jaws on an MGN9 rail',
             'wrist camera on a tilting cradle above the gripper',
             f'pose shown: shoulder {q[0]}, elbow {q[1]}, wrist pan {q[2]}, pitch {POSE["pitch"]} deg, '
             f'jaws {POSE["opening"]} mm']
    ax.text(0.02, 0.75, lines[0], fontsize=22, weight='bold', transform=ax.transAxes)
    ax.text(0.02, 0.70, '\n'.join(lines[2:]), fontsize=15, va='top', linespacing=1.7, transform=ax.transAxes)
    plt.tight_layout(); plt.savefig(out, dpi=100, facecolor=BG); plt.close(fig)
    print('saved', out)


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else '../../CAD/SCARA_arm/preview_scara_arm.png')
