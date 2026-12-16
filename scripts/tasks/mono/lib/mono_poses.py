"""Poses for the one-arm robot (scene_v1 pick_place_mono / stations_mono, train_pipeline).

Layouts (use(layout); MM_LAYOUT picks one at import, default prototype_mono):
  prototype_mono        the mono holder robot on the bare EasyMech chassis: shoulder (0.205, 0), zero pose to the LEFT, the
                        raised full-width tote on 4 posts behind the arm (urdf_build SH_TOTE + RT_POSTS, since 2026-12-16;
                        was the 19 L box EM_TOTE)
  prototype_mono_shell  the same robot inside the product shell (same tote)
The old-base layouts (mono holder on the 0.45 base, the parked shoulder ring) and their ring-era table / shelf tasks
were deleted on 2026-12-16 (git history has them).
Pure Python (scara_ik only), so the offline checks and the Isaac tasks use exactly the same values.
"""
import math, os
import scara_ik as K

D = math.radians
P = math.pi / 2
YAWS = [k * math.pi / 4 for k in range(8)]
TOTE_UP = 0.12


def _q(a, b, c, p, lift=None):
    q = dict(shoulder_pan=D(a), elbow_pan=D(b), wrist_pan=D(c), wrist_pitch=D(p), wrist_roll=0.0)
    if lift is not None: q['lift'] = lift
    return q


# set by use()
LAYOUT = STOW = TOTE_FLAT = TOTE_BOX = TOTE_RECTS = TOTE_FLOOR = TOTE_RIM = None


def in_tote(x, y):
    """(x, y) (base frame) over the tote's inside."""
    for x0, x1, y0, y1 in (TOTE_RECTS or [TOTE_BOX]):
        if x0 < x < x1 and y0 < y < y1:
            return True
    return False


def use(layout):
    """Select the layout: the travel fold STOW, the tote drop spot TOTE_FLAT and the tote's inside / floor / depth."""
    global LAYOUT, STOW, TOTE_FLAT, TOTE_BOX, TOTE_RECTS, TOTE_FLOOR, TOTE_RIM
    LAYOUT = layout; K.use(layout)
    STOW = _q(10, 110, 60, 0, 0.20)                  # searched offline on the 0.45 base, checked clear with the box tote
    TOTE_FLAT = (0.005, 0.0)                         # drop spot: 0.20 behind the shoulder, on the flat floor
    if layout in ('prototype_mono', 'prototype_mono_shell'):
        # raised full-width tote (2026-12-16, urdf_build SH_TOTE): floor 0.235 + 7 mm wall, inner x -0.289..0.125,
        # y +-0.289, slanted board from x -0.07. STOW NOT re-searched for the higher rim (z 0.425): clear from lift 0.05
        # (it touches the rim at lift 0; travel is at 0.20)
        TOTE_BOX = (-0.289, 0.125, -0.289, 0.289)
        TOTE_FLOOR, TOTE_RIM = 0.242, 0.183
    else:
        raise ValueError(f'mono_poses: unknown one-arm layout {layout!r}')
    TOTE_RECTS = [TOTE_BOX]


use(os.environ.get('MM_LAYOUT', 'prototype_mono'))
