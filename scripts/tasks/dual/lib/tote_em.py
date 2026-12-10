"""Tote drop spots for the DUAL robot on the EasyMech chassis (DRAFT layout prototype_dual_easymech). No simulator.

The EasyMech tote (urdf_build EM_TOTE) is the mono draft's box: inside x -0.268..0.125 (front wall +10 mm 2026-12-10), y -0.133..0.183, floor z 0.185,
rim z 0.368, and only x >= -0.070 is flat (a slanted board behind). That flat part is 0.185 x 0.316 m, much smaller than
the 0.45 dual robot's whole-deck tote, so (planned offline 2026-12-09 with the URDF collision meshes, scratch dual_em/s14):
  - The two hands can't be over it together (the hands touch), so the arms drop ONE AT A TIME: the other arm waits beside
    the robot at ELBOW_OPEN, hand level, holding its product.
  - Each product lies across the tote (along y): hand down, heading -90 (left) / +90 (right), wrist roll 0. Each arm
    reaches only its own half in y, so a product can't be centred freely: y is the reach band's nearest point.
  - Two strips of the flat floor: the product with the SHALLOWER grasp (smaller depth: it lies lower) goes first, into
    the back strip, against the board's foot; the other goes second, into the front strip, as far back as its open jaws
    allow. The second hand stays higher than the first product's top, so it never sweeps over it.
  - The gripper rail lies across the product, so the hand is HAND_X wide each way along x: a hand that goes below the rim
    must stay HAND_X + 5 mm behind the front wall. If the front strip is too far forward for that, the second product is
    released higher (its hand bottom just over the rim).
Checked (mesh, 4 EasyMech pairs x grip heights 0.07 / 0.10 / 0.128 m over the shelf): the swing in with the other arm
waiting, over the spot, the lift down, the release with the jaws open, the way out; products inside the flat floor.

    import tote_em as TE
    order, spots = TE.plan({'left': dims_l, 'right': dims_r}, {'left': g_l, 'right': g_r})
    # spots[side] = dict(x, y, z, z_hi, yaw, elbow, jaw)   (TCP, base frame; z = release, z_hi = carry height over the tote)
"""
import math
import numpy as np
import scara_ik as K

P = math.pi / 2
FLOOR, RIM = 0.185, 0.368                   # tote floor / rim top, base frame (urdf_build EM_TOTE)
X0, X1, Y0, Y1 = -0.070, 0.125, -0.133, 0.183   # the flat floor's inside (x from the board's foot to the front wall)
INNER = (-0.268, 0.125, -0.133, 0.183)      # whole inside (x0, x1, y0, y1), for "in the tote" reports
DROP = 0.02                                 # the product's lowest point this far over the floor at release
HAND_X = 0.085                              # gripper half-width along its rail (the product's width direction)
HAND_DZ = 0.047                             # hand bottom over the TCP when pitched down
FINGER = 0.018                              # an open jaw's room beside the product (jaw opening + finger)
EDGE = 0.018                                # product end -> tote side wall (y), with the held-box model's ~1 cm slack
YAWS = {'left': (-P, 1), 'right': (P, -1)}  # hand heading, elbow
SLIDE = 0.010                               # the re-grasp may move this far back toward the planned spot when the
                                            # slid product's grip point is out of reach (pick_place_dual._regrasp_em)


def jaw_release(w):
    """jaw travel (each) for the release: 5 mm off the product, so the open fingers stay out of the next strip"""
    return min(0.04, w / 2 + 0.005)


def z_min(x):
    """lowest TCP for a hand-down hand at x: one too close to the front wall stays over the rim (its rail spans HAND_X)"""
    return RIM + 0.005 - HAND_DZ if x > X1 - HAND_X - 0.005 + 1e-4 else FLOOR + 0.017   # 0.1 mm: a plan spot ON the limit is low


def _band(side, x, zs):
    yaw, e = YAWS[side]
    ys = [y for y in np.arange(-0.13, 0.19, 0.0025) if all(K.ik(side, x, y, z, yaw, P, elbow=e) for z in zs)]
    return (float(ys[0]), float(ys[-1])) if ys else None


def _plan(dims, g, first):
    second = 'right' if first == 'left' else 'left'
    wb, wf = dims[first][0], dims[second][0]
    xb = X0 + wb / 2 + 0.004
    zb = FLOOR + dims[first][1] - 0.03 + DROP
    zf = FLOOR + dims[second][1] - 0.03 + DROP
    xmin = xb + (wb + wf) / 2 + FINGER
    low = zf + HAND_DZ < RIM + 0.005
    xmax = X1 - (HAND_X + 0.005 if low else wf / 2 + 0.005 + 0.012)
    if xmin > xmax and low:                 # release the second product higher: its hand just over the rim
        zf = RIM + 0.005 - HAND_DZ
        xmax = X1 - wf / 2 - 0.005 - 0.012
    if xmin > xmax:
        return None, 'the two products are too wide for the tote together'
    xf = min(xmax, xmin + 0.005)
    out = {}
    for s, x, z in ((first, xb, zb), (second, xf, zf)):
        yaw, e = YAWS[s]
        w, deep, h = dims[s]
        z_hi = max(z + 0.08, RIM + 0.03 + max(deep, h))
        b = _band(s, x, (z, z_hi))
        if not b:
            return None, f'{s}: no hand-down reach at x {x:.3f}'
        # the product spans the hand's 'up' direction (= its heading once pitched down) from -g to h - g: left heads -y
        lo_end, hi_end = (h - g[s], g[s]) if s == 'left' else (g[s], h - g[s])     # product extent toward -y / +y
        y = (Y0 + Y1) / 2 - (hi_end - lo_end) / 2                                  # product centred in the tote
        y = min(max(y, Y0 + EDGE + lo_end, b[0]), Y1 - EDGE - hi_end, b[1])
        if y - lo_end < Y0 + 0.005 or y + hi_end > Y1 - 0.005:
            return None, f'{s}: the product does not fit where the arm reaches'
        out[s] = dict(x=round(x, 4), y=round(y, 4), z=round(z, 4), z_hi=round(z_hi, 4), yaw=yaw, elbow=e, jaw=jaw_release(w))
    return out, None


def plan(dims, g):
    """dims[side] = (width, depth, height) of the held product (grasp_plan_mono.dims); g[side] = grip height over its
    bottom. Returns ((first, second), spots). Raises RuntimeError if no plan fits."""
    pref = 'left' if dims['left'][1] <= dims['right'][1] else 'right'   # shallower first (tie: left, its band reaches
    why = None                                                           # the tote's middle from the back strip)
    for first in (pref, 'right' if pref == 'left' else 'left'):
        spots, why = _plan(dims, g, first)
        if spots:
            return (first, 'right' if first == 'left' else 'left'), spots
    raise RuntimeError(f'no tote drop plan: {why}')
