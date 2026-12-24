"""Cut-away picture of the shoulder-roll bearing stack (roll pins, 6808s, frame plates, upper-arm core) for the arm guide:
docs/mini_build/img/a4_roll_pin_section.png (+ _right). Cut through the roll axis, seen from above (the arm hanging down), from the
URDF meshes (mini.urdf, left arm). The M3 x 12 screws are not in the model: one is drawn in per pin.
Run from robots/mini: python export/roll_pin_section.py"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os
import numpy as np
import trimesh
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
import arm_cad as A

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(HERE, '..', '..', 'docs', 'mini_build', 'img', 'a4_roll_pin_section.png')
ROLL = np.array(A.ROLL)                                    # roll axis in the shoulder link (mm); upper-arm frame origin = on it
PARTS = [  # (mesh, offset to the upper-arm frame (mm), colour, label)
    ('left_shoulder__shoulder_frame', -ROLL, '#c9c6bd', 'roll frame (its 2 side plates)'),
    ('left_shoulder__bearing_6808_roll0', -ROLL, '#8c96a3', '6808 bearing'),
    ('left_shoulder__bearing_6808_roll1', -ROLL, '#8c96a3', None),
    ('left_upper_arm__upper_arm', np.zeros(3), '#e8e6df', 'upper arm core (2 x 3 inserts in its ends)'),
    ('left_upper_arm__roll_pin_a', np.zeros(3), '#e07b1f', 'roll pin'),
    ('left_upper_arm__roll_pin_b', np.zeros(3), '#e07b1f', None),
    ('left_upper_arm__roll_sector', np.zeros(3), '#3a4250', 'roll sector (PETG)'),
]


def section(name, off):
    m = trimesh.load(os.path.join(HERE, 'meshes', name + '.stl'))
    m.apply_scale(1000.0); m.apply_translation(off)
    s = m.section(plane_origin=(0, 0, 0), plane_normal=(0, 0, 1))      # horizontal cut through the roll axis
    if s is None: return []
    return [np.asarray(p)[:, :2] for p in s.discrete]


fig, ax = plt.subplots(figsize=(12, 6.0))
done = set()
for nm, off, col, lab in PARTS:
    for k, p in enumerate(section(nm, off)):
        ax.add_patch(Polygon(p, closed=True, fc=col, ec='#222222', lw=0.7, label=lab if (lab and lab not in done) else None))
        done.add(lab)
# screws (not modelled): one per pin, at the insert radius; head sunk in the pin's flange, thread into the core's insert
r = A.INS_R
for x_head, d in ((A.RPL[0][0] + 1.0, +1), (A.RPL[1][1] - 1.0, -1)):
    ax.add_patch(Rectangle((min(x_head, x_head - d * 3.0), r - 2.75), 3.0, 5.5, fc='#555555', ec='k', lw=0.6))   # head (sunk 3 mm)
    ax.add_patch(Rectangle((min(x_head, x_head + d * 12.0), r - 1.5), 12.0, 3.0, fc='#777777', ec='k', lw=0.6,
                           label='M3 x 12 (3 per pin, one drawn)' if d > 0 else None))
    xi = A.RPL[0][1] if d > 0 else A.RPL[1][0]                 # insert in the core end
    ax.add_patch(Rectangle((min(xi, xi + d * 5.7), r - 2.5), 5.7, 5.0, fc='none', ec='#b8860b', lw=1.2, ls='--',
                           label='heat-set insert' if d > 0 else None))
ax.axhline(0, color='k', lw=0.6, ls='-.')
ax.text(A.RPL[1][1] + 14, 0.6, 'roll axis', fontsize=9)
kw = dict(fontsize=10, ha='center', arrowprops=dict(arrowstyle='->', lw=0.9))
xa, xb = A.RPL[0][0], A.RPL[1][1]
ax.annotate('pin 11 (BACK)\nflange presses the bearing\'s\ninner ring from outside', xy=(xa - 1.0, 21.0), xytext=(xa - 22, 33), **kw)
ax.annotate('pin 12 (FRONT)', xy=(xb + 1.0, 21.0), xytext=(xb + 20, 33), **kw)
ax.annotate('M3 x 12: head sunk in the flange,\nthread in the core\'s insert', xy=(xa + 4.0, A.INS_R), xytext=(xa + 24, 2.0), **kw)
ax.annotate('core end presses the\ninner ring from inside', xy=(A.RPL[0][1] + 0.5, 21.5), xytext=(A.RPL[0][1] + 26, 33), **kw)
ax.annotate('lip: stops the outer\nring going outward', xy=(xa + 0.5, 25.0), xytext=(xa + 6, 42), **kw)
ax.annotate('6808', xy=(xb - 4.0, 23.0), xytext=(xb - 18, 42), **kw)
ax.set_xlim(xa - 42, xb + 42); ax.set_ylim(-1, 47); ax.set_aspect('equal')
ax.set_xlabel('mm along the roll axis (back  <-  ->  front); only the half above the axis is drawn'); ax.set_yticks([])
ax.set_title('Shoulder roll bearings, cut through the roll axis, seen from above (left arm, hanging down)')
ax.legend(loc='upper center', fontsize=8, framealpha=0.95, ncol=4, bbox_to_anchor=(0.5, -0.16))
fig.tight_layout(); fig.savefig(OUT, dpi=110)
print(OUT)
# the right arm is the mirror image across the robot's middle: along the roll axis it is the same, so the same picture
ax.set_title('Shoulder roll bearings, cut through the roll axis, seen from above (right arm, hanging down)')
fig.savefig(OUT.replace('.png', '_right.png'), dpi=110); print(OUT.replace('.png', '_right.png'))
