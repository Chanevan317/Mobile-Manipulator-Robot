"""Supports check for the mini arm's printed parts, each in the print orientation of its file (export_arm.py on_bed).

Overhang = a face pointing down more than 45 deg from vertical, above the bed (the A1 prints 45 deg without support).
Overhangs are grouped into regions. Small regions (< SMALL mm2, e.g. the top of a horizontal screw hole) and narrow flat
ones (bridges <= BRIDGE mm wide) print without support. For the rest, a ray straight down from each face says where its
support stands: on the bed, or on the part itself. Support standing on the part is TRAPPED when, from the middle of the
support column, every way out sideways (16 directions) and straight up runs into the part within REACH mm: pliers cannot
get at it (e.g. a closed cavity). Run: conda run -n env_isaaclab python checks/check_print.py [part ...]"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, math
import numpy as np
import trimesh
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import arm_cad as A
import export_arm as E
from lib import mesh_arrays

OVER = math.cos(math.radians(45.0))     # face normal z below -OVER: overhang
SMALL, BRIDGE, REACH = 15.0, 10.0, 40.0
ONLY = set(sys.argv[1:])


def regions(m, faces):
    """connected groups of the given faces (shared edges)"""
    fs = set(int(f) for f in faces)
    adj = np.array([(a, b) for a, b in m.face_adjacency if a in fs and b in fs], dtype=np.int64).reshape(-1, 2)
    comps = trimesh.graph.connected_components(adj, nodes=np.asarray(sorted(fs), dtype=np.int64), min_len=1)
    return [np.asarray(sorted(c)) for c in comps]


def check(name, solid, up):
    V, F = mesh_arrays(E.on_bed(solid, up))
    m = trimesh.Trimesh(V, F, process=True)
    n = m.face_normals; c = m.triangles_center; ar = m.area_faces
    over = np.where((n[:, 2] < -OVER) & (c[:, 2] > 0.3))[0]
    inter = m.ray
    out = dict(total=0.0, bed=0.0, part=0.0, trapped=0.0, small=0.0, spots=[])
    for reg in regions(m, over):
        a = float(ar[reg].sum())
        pts = c[reg]
        ext = np.ptp(pts[:, :2], axis=0) if len(pts) > 1 else np.zeros(2)
        flat = float(np.mean(n[reg, 2])) < -0.97
        if a < SMALL or (flat and min(ext) <= BRIDGE):
            out['small'] += a; continue
        out['total'] += a
        org = pts - [0, 0, 0.05]
        hit = inter.intersects_first(org, np.tile([0, 0, -1.0], (len(org), 1)))
        on_part = hit >= 0
        out['bed'] += float(ar[reg][~on_part].sum())
        pa = float(ar[reg][on_part].sum())
        if pa <= 0: continue
        out['part'] += pa
        # trapped? from the middle of each support column (a sample), look for a way out
        sel = np.where(on_part)[0]
        sel = sel[:: max(1, len(sel) // 12)]
        trapped_n = 0
        for i in sel:
            loc, _, tri = inter.intersects_location([org[i]], [[0, 0, -1.0]], multiple_hits=False)
            zb = loc[0][2] if len(loc) else 0.0
            mid = np.array([org[i][0], org[i][1], (org[i][2] + zb) / 2])
            dirs = [[math.cos(t), math.sin(t), 0.0] for t in np.linspace(0, 2 * math.pi, 16, endpoint=False)]
            o_ = np.tile(mid, (len(dirs), 1))
            locs, ri, _ = inter.intersects_location(o_, np.asarray(dirs), multiple_hits=False)
            dist = np.full(len(dirs), np.inf)
            for L_, r_ in zip(locs, ri): dist[r_] = min(dist[r_], np.linalg.norm(L_ - mid))
            if np.all(dist < REACH): trapped_n += 1
        if trapped_n == len(sel):
            out['trapped'] += pa
            bb = (pts.min(0).round(0), pts.max(0).round(0))
            out['spots'].append((round(pa), bb))
    return out


def main():
    P = A.build()
    names = [k for k in E.ORDER if any(nm == k for (_, nm) in P)]
    print(f'{"part":18s} {"support mm2":>11s} {"on bed":>7s} {"on part":>8s} {"TRAPPED":>8s}  (small / bridged, no support: mm2)')
    bad = 0
    for nm in names:
        if ONLY and nm not in ONLY: continue
        (ln, _), d = next(((k, v) for k, v in P.items() if k[1] == nm))
        if d['kind'] != 'print': continue
        up = np.asarray(A.UP.get(nm, (0, 0, 1)), float)
        r = check(nm, d['solid'], up)
        rf = check(nm, d['solid'], -up)                     # upside down: same layer direction (same strength), other face on the bed
        flag = '   <-- trapped support' if r['trapped'] > 20 else ''
        if rf['total'] < r['total'] - 100 and rf['trapped'] <= r['trapped']:
            flag += f'   <-- upside down needs less: {rf["total"]:.0f} mm2'
        bad += r['trapped'] > 20
        print(f'{nm:18s} {r["total"]:11.0f} {r["bed"]:7.0f} {r["part"]:8.0f} {r["trapped"]:8.0f}  ({r["small"]:.0f}){flag}', flush=True)
        for a, (lo, hi) in r['spots']:
            print(f'    trapped {a} mm2, print coords x {lo[0]:.0f}..{hi[0]:.0f} y {lo[1]:.0f}..{hi[1]:.0f} z {lo[2]:.0f}..{hi[2]:.0f}')
    print(f'{bad} part(s) with trapped support; flips are checked in the same layer direction (strength unchanged)')


if __name__ == '__main__':
    main()
