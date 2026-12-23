"""Support-free printing helpers, layer by layer, like a slicer (mm; the solid is already in its print orientation:
z up, bottom on z 0).

check(solid)  -> where the printer would need support. Each layer must stand on the layer below grown by one layer
                 height (45 deg). What is left over is overhang. An overhang held on two sides (or round most of its
                 outline: a hole or slot roof) with no point more than BRIDGE / 2 from where it is held is a BRIDGE and
                 prints; a ledge sticking out up to LEDGE mm, or a sliver thinner than SLIVER, also prints. Everything
                 else needs support.
fill45(solid, protect) -> material to ADD under every overhang: a 45 deg slope that grows down from the overhang until
                 it meets the part or the bed (a "keel"). A keel that narrows to nothing in mid-air starts on air:
                 check() counts those starts as ISLANDS (they need a little support or a design change). Volumes in `protect` (bores, pockets, moving clearances) are
                 kept free: cut them from the result again, and shape them so their own roofs print (teardrops).
Both work on slices at the real layer height (DZ 0.2), so the 45 deg fill is a 0.2 mm staircase: what the printer
makes anyway."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import math
import numpy as np
import manifold3d as m3

M, CS = m3.Manifold, m3.CrossSection
DZ = 0.2
BRIDGE = 20.0          # bridges up to this span print (A1, PLA+: 20 mm is easy; 30+ starts to sag)
LEDGE = 0.8            # a flat ledge this far past the layer below prints (on top of the 45 deg allowance; covers the fill's 0.5 mm steps)
SLIVER = 0.6           # mm: thinner overhang strips are within one extrusion line (0.42 mm nozzle line)
MIN_AREA = 2.0         # mm2: overhang bits smaller than this per layer are ignored (rounding of curved faces)
RND = m3.JoinType.Round


def _off(cs, d):
    return cs.offset(d, RND, 2.0, 24) if d else cs


def _empty(cs):
    return cs.is_empty() or cs.area() < 1e-6


def _len(cs):
    return sum(float(np.sum(np.linalg.norm(np.roll(p, -1, 0) - p, axis=1))) for p in cs.to_polygons())


def slices(solid, dz=DZ):
    bb = solid.bounding_box(); n = int(math.ceil((bb[5] - bb[2]) / dz))
    zs = [bb[2] + dz * (k + 0.5) for k in range(n)]
    return zs, [solid.slice(z) for z in zs]


def check(solid, dz=DZ, detail=False):
    """{'support': mm2 that need support, 'bridge': mm2 bridged, 'spots': [(area, z, (x0, y0, x1, y1))]}"""
    zs, S = slices(solid, dz)
    out = dict(support=0.0, bridge=0.0, ledge=0.0, spots=[], islands=0, island_spots=[])
    for k in range(1, len(S)):
        if _empty(S[k]): continue
        below = S[k - 1]
        free = S[k] - _off(below, dz)                       # not standing on the layer below (45 deg)
        if _empty(free) or free.area() < MIN_AREA: continue
        for u in free.decompose():
            a = u.area()
            if _empty(u ^ _off(below, dz + LEDGE)) and not _empty(u):   # nothing under it at all: it starts on air
                out['islands'] += 1; b = u.bounds(); out['island_spots'].append((round(a, 1), zs[k], tuple(round(v, 1) for v in b)))
                continue
            if a < MIN_AREA: continue
            if _empty(u - _off(below, dz + LEDGE)) or _empty(_off(u, -SLIVER / 2)):   # short ledge / sliver
                out['ledge'] += a; continue
            if _bridge(u, below, dz):
                out['bridge'] += a; continue
            out['support'] += a
            b = u.bounds(); out['spots'].append((a, zs[k], tuple(round(v, 1) for v in b)))
    return out


def _bridge(u, below, dz):
    """u is a bridge: held by the layer below on two separate stretches of its outline (a beam between two walls),
    or along at least half of it (a slot or hole roof), and no point of u is more than BRIDGE / 2 from where it is held"""
    band = _off(u, 0.08) - _off(u, -0.08)
    held = band ^ _off(below, dz + 0.3)
    if _empty(held): return False
    f = held.area() / band.area()
    two = len([p for p in held.decompose() if p.area() > 0.02]) >= 2
    if not (two or f >= 0.5): return False
    return _empty(u - _off(held, BRIDGE / 2))


def fill45(solid, protect=None, dz=0.5):
    """solid to ADD (z up) so that every layer stands on the one below with 45 deg slopes; minus `protect`.
    Steps of dz (0.5 mm: each step is a 0.5 mm ledge, which prints like a 45 deg slope). Each added layer reaches one
    step up into what it holds, so no gap is left between a keel and the face above it."""
    zs, S = slices(solid, dz)
    adds = []
    A = S[-1]
    for k in range(len(S) - 2, -1, -1):
        need = _off(A, -dz).simplify(0.05)                  # what layer k must hold for layer k + 1 (45 deg)
        # a keel must not end in mid-air (its first layer would be printed on nothing): a piece that the 45 deg
        # step would shrink away goes on straight down as a thin fin (<= 2 dz wide) until it meets the part or the bed
        A = (S[k] + need).simplify(0.05)
        add = need - S[k]
        if not _empty(add) and add.area() > 0.05:
            adds.append(M.extrude(add, 2 * dz).translate((0, 0, zs[k] - dz / 2 - 0.01)))
    if not adds: return M()
    f = M.batch_boolean(adds, m3.OpType.Add)
    if protect is not None: f = f - protect
    return f
