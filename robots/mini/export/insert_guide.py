"""Heat-set insert pictures for docs/mini_build/00_inserts.md: every printed part of the mini (arm, torso, leader) that
gets inserts, seen looking into its holes, each insert drawn in orange half out of its hole and numbered.

How the holes are found: every insert hole is cut by hw.insert_cut. This script wraps it so each cutter is tagged
(manifold `as_original`); manifold keeps the tag on the triangles that cutter leaves in the finished part, with the
transform it went through, so each hole's mouth and direction come out exactly, in the part's own frame. The torso's
shoulder blocks cut their holes by hand (build_mini.py): those are listed from its constants and checked to be holes.

Run from robots/mini (about 3 min): conda run -n env_isaaclab python export/insert_guide.py
Writes docs/mini_build/img/ins_*.png and prints the table rows for the guide."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, math
import numpy as np
import cv2
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'mobile_manipulator_description', 'generator'))
import hw
from guide_render import raster
OUT = os.path.join(HERE, '..', '..', 'docs', 'mini_build', 'img')

_orig = hw.insert_cut
TAG = {}


def _tag(p, d, size, depth=None, length=None):
    c = _orig(p, d, size, depth, length).as_original()
    TAG[c.original_id()] = (np.array(p, float), np.array(d, float) / np.linalg.norm(d), size)
    return c


import arm_cad as A
A.insert_cut = _tag
import leader_cad as L
L.insert_cut = _tag
from lib import mesh_arrays, box, cyl, xf


def _frame(q, e):
    """4x4: local z along e, origin at q"""
    z = e / np.linalg.norm(e); x = np.cross(z, [0, 0, 1.0] if abs(z[2]) < 0.9 else [1.0, 0, 0]); x /= np.linalg.norm(x)
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, np.cross(z, x), z, q
    return T


def find(solid):
    """[(mouth point, direction into the part, size)] of every tagged insert hole in solid (duplicates merged)"""
    m = solid.to_mesh(); ids = np.asarray(m.run_original_id); tr = np.asarray(m.run_transform).reshape(-1, 4, 3)
    out = []
    for r, oid in enumerate(ids):
        if int(oid) not in TAG: continue
        p, d, size = TAG[int(oid)]
        R = tr[r][:3].T; t = tr[r][3]; q = R @ p + t; e = R @ d
        if all(np.linalg.norm(q - o[0]) > 0.5 for o in out): out.append((q, e / np.linalg.norm(e), size))
    # keep only real holes: 2 mm in from the mouth must be EMPTY (the hole), the wall beside it solid. Shapes built from
    # copies of the part (the support-free 45 deg keels) carry the cutter's face ids at shifted places: 393 fake holes on
    # the leader hand before this check (2026-12-23).
    real = []
    for q, e, size in out:
        c = q + 2.0 * e
        probe = box(c[0] - 0.3, c[0] + 0.3, c[1] - 0.3, c[1] + 0.3, c[2] - 0.3, c[2] + 0.3)
        if (solid ^ probe).volume() > 1e-3: continue
        r0 = hw.SPEC[size]['ins'] / 2                       # wall ring 0.1..1.0 mm round the hole, 1..3 mm in
        ring = xf(cyl(r0 + 1.0, 1.0, 3.0) - cyl(r0 + 0.1, 0.5, 3.5), _frame(q, e))
        if (solid ^ ring).volume() > 0.4 * ring.volume(): real.append((q, e, size))
    return real


INS = {'M3': (2.5, 6.0), 'M5': (3.5, 8.0)}    # insert outer radius, length drawn


def cylinder(p0, d, r, L, seg=24):
    d = d / np.linalg.norm(d); a = np.cross(d, [1, 0, 0] if abs(d[0]) < 0.9 else [0, 1, 0]); a /= np.linalg.norm(a); b = np.cross(d, a)
    ang = np.linspace(0, 2 * math.pi, seg, endpoint=False)
    ring = np.cos(ang)[:, None] * a + np.sin(ang)[:, None] * b
    V = np.vstack([p0 + r * ring, p0 + L * d + r * ring, [p0], [p0 + L * d]])
    F = []
    for i in range(seg):
        j = (i + 1) % seg
        F += [(i, j, seg + j), (i, seg + j, seg + i), (2 * seg, j, i), (2 * seg + 1, seg + i, seg + j)]
    return V, np.array(F)


def render(out, V, F, inserts, look, title, sub, size=(1000, 750)):
    """part mesh (V, F) + inserts (mouth, dir, size); camera looking along `look` (into the holes)"""
    c = -np.asarray(look, float); c /= np.linalg.norm(c)                  # toward the camera
    up0 = np.array([0, 0, 1.0]) if abs(c[2]) < 0.9 else np.array([0, 1.0, 0])
    right = np.cross(up0, c); right /= np.linalg.norm(right); up = np.cross(c, right)
    Rm = np.stack([right, up, c])
    inserts = sorted(inserts, key=lambda i: (round((i[0] @ right) / 4.0), -(i[0] @ up)))     # numbered left to right
    meshes = [(V, F, (0.86, 0.86, 0.83), 1)]
    for k, (p, d, sz) in enumerate(inserts):
        r, ln = INS[sz]
        meshes.append((*cylinder(p - d * (0.55 * ln), d, r, ln), (0.95, 0.52, 0.13), k + 2))
    light = Rm.T @ np.array([-0.35, 0.55, 0.76])
    Ps, Fs, Cs, Is, n0 = [], [], [], [], 0
    for Vm, Fm, col, pid in meshes:
        tri = Vm[Fm]; n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
        sh = 0.45 + 0.55 * np.abs(n @ light)
        Cs.append(np.clip(np.array(col)[None] * sh[:, None], 0, 1)); Ps.append(Vm @ Rm.T); Fs.append(Fm + n0); Is.append(np.full(len(Fm), pid, np.int32)); n0 += len(Vm)
    P = np.vstack(Ps); Fa = np.vstack(Fs).astype(np.int64); C = np.vstack(Cs); ID = np.concatenate(Is)
    ss = 2; Wd, Hd = size[0] * ss, size[1] * ss
    top = 150 * ss
    lo, hi = P[:, :2].min(0), P[:, :2].max(0); span = hi - lo; ctr = (lo + hi) / 2
    sc = min(Wd / (span[0] * 1.25), (Hd - top) / (span[1] * 1.25))
    S = np.empty_like(P); S[:, 0] = (P[:, 0] - ctr[0]) * sc + Wd / 2; S[:, 1] = top + (Hd - top) / 2 - (P[:, 1] - ctr[1]) * sc; S[:, 2] = P[:, 2]
    img = np.ones((Hd, Wd, 3)); zb = np.full((Hd, Wd), -1e9); ib = np.zeros((Hd, Wd), np.int32)
    raster(S, Fa, C, ID, Wd, Hd, img, zb, ib)
    e = np.zeros((Hd, Wd), bool); e[:, 1:] |= ib[:, 1:] != ib[:, :-1]; e[1:, :] |= ib[1:, :] != ib[:-1, :]
    zt = np.where(ib > 0, zb, zb[ib > 0].min())
    e[:, 1:] |= np.abs(zt[:, 1:] - zt[:, :-1]) * sc > 3.0 * ss; e[1:, :] |= np.abs(zt[1:, :] - zt[:-1, :]) * sc > 3.0 * ss
    e = cv2.dilate(e.astype(np.uint8), np.ones((2, 2), np.uint8)).astype(bool); img[e] *= 0.25
    img = (img * 255).astype(np.uint8)
    # numbers: beside each insert, pushed away from the part's centre so they don't sit on the part
    cen = np.array([Wd / 2, top + (Hd - top) / 2])
    for k, (p, d, sz) in enumerate(inserts):
        q = (p - d * 3.0) @ Rm.T; x, y = (q[0] - ctr[0]) * sc + Wd / 2, top + (Hd - top) / 2 - (q[1] - ctr[1]) * sc
        v = np.array([x, y]) - cen; v = v / (np.linalg.norm(v) + 1e-9) if np.linalg.norm(v) > 5 else np.array([0.7, -0.7])
        tx, ty = int(x + v[0] * 70 * ss / 2 + 30 * v[0]), int(y + v[1] * 70 * ss / 2 + 30 * v[1])
        cv2.line(img, (int(x), int(y)), (tx, ty), (60, 60, 60), 2 * ss // 2 + 1, cv2.LINE_AA)
        cv2.circle(img, (tx, ty), 19 * ss, (255, 255, 255), -1, cv2.LINE_AA); cv2.circle(img, (tx, ty), 19 * ss, (40, 40, 40), 2 * ss, cv2.LINE_AA)
        t = str(k + 1); (w, h), _ = cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, 0.8 * ss, 2 * ss)
        cv2.putText(img, t, (tx - w // 2, ty + h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.8 * ss, (20, 20, 20), 2 * ss, cv2.LINE_AA)
    img = cv2.resize(img, size, interpolation=cv2.INTER_AREA)
    cv2.putText(img, title, (24, 48), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (30, 30, 30), 2, cv2.LINE_AA)
    cv2.putText(img, sub, (24, 88), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (70, 70, 70), 1, cv2.LINE_AA)
    cv2.imwrite(out, cv2.cvtColor(img, cv2.COLOR_RGB2BGR))


def groups(ins):
    """inserts grouped by direction (one picture per face)"""
    gs = []
    for i in ins:
        for g in gs:
            if all(h[1] @ i[1] > -0.05 for h in g): g.append(i); break     # up to 90 deg apart: one view along their mean
        else: gs.append([i])
    return gs


def look_dir(d):
    """look along d (into the holes), tilted 25 deg so the part's depth shows"""
    d = d / np.linalg.norm(d); t = np.cross(d, [0, 0, 1.0]) if abs(d[2]) < 0.9 else np.array([1.0, 0, 0])
    t /= np.linalg.norm(t); v = d * math.cos(math.radians(25)) + (np.cross(d, t) * 0.6 + t * 0.8) * math.sin(math.radians(25))
    return v


def shoot(tag, code, name, solid, ins, rows, label):
    V, F = mesh_arrays(solid)
    gs = groups(ins); files = []
    for gi, g in enumerate(gs):
        fn = f'ins_{tag}_{code}_{name}' + (f'_{gi + 1}' if len(gs) > 1 else '') + '.png'
        n = len(g); sz = g[0][2]
        sub = f'{n} x {sz} insert{"s" if n > 1 else ""} on this face' + (f' (picture {gi + 1} of {len(gs)})' if len(gs) > 1 else '') + '; orange = insert, shown half out of its hole'
        render(os.path.join(OUT, fn), V, F, g, look_dir(np.mean([i[1] for i in g], 0)), f'{label} {code} {name}', sub)
        files.append(fn)
    cnt = {}
    for i in ins: cnt[i[2]] = cnt.get(i[2], 0) + 1
    rows.append((tag, code, name, ' + '.join(f'{v} x {k}' for k, v in cnt.items()), files))


def main():
    os.makedirs(OUT, exist_ok=True)
    rows = []
    import export_arm as EA
    P = A.build()
    for (ln, nm), d in P.items():
        if d['kind'] != 'print': continue
        ins = find(d['solid'])
        if ins: shoot('arm', EA.code(nm), nm, d['solid'], ins, rows, 'Arm part')
    # torso shoulder blocks: holes cut by hand in build_mini.py (metres): M5 x 2 each, M3 x 2 on the left (chain bracket)
    import build_mini as B, export_torso as ET
    for k, (fn, sy) in enumerate((('shoulder_block_left', 1), ('shoulder_block_right', -1))):
        s = ET.solid_mm(f'shoulder_block_{k}')
        ins = [(np.array([B.WT, sy * by, B.PZ + bz]) * 1000, np.array([1.0, 0, 0]), 'M5') for by, bz in B.BOLTS]
        if sy > 0: ins += [(np.array([B.WT, 0.0695, zc]) * 1000, np.array([1.0, 0, 0]), 'M3') for zc in (B.PZ - 0.009, B.PZ + 0.009)]
        for p, d, sz in ins:                                       # each must be a hole: 3 mm in, no plastic
            probe = hw.M.sphere(0.8, 12).translate(tuple(p + d * 3.0))
            assert (s ^ probe).volume() < 0.05, (fn, p)
        code = f'{[x[1] for x in ET.PARTS].index(fn) + 1:02d}'
        for sz in ('M5', 'M3'):
            g = [i for i in ins if i[2] == sz]
            if g: shoot('torso', code, fn + ('' if sz == 'M5' else '_chain'), s, g, rows, 'Torso part')
    # leader: the left arm's parts + the station
    import export_leader as EL
    Q, _ = L.build()
    for nm in EL.ARM + EL.STATION:
        if nm not in Q: continue
        ins = find(Q[nm][1])
        if not ins: continue
        code = f'{(EL.ARM.index(nm) if nm in EL.ARM else EL.STATION.index(nm)) + 1:02d}'
        shoot('leader', code, nm, Q[nm][1], ins, rows, 'Leader part' if nm in EL.ARM else 'Leader station')
    for r in rows: print('ROW', r)


if __name__ == '__main__':
    main()
