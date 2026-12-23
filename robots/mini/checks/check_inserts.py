"""Check every M3 heat-set insert hole in the mini arm (arm_cad.py): is there plastic all round it, over the insert's length?

For insert k, the arm is built again with that hole grown by WALL (default 1.2 mm) over the insert's length (from 0.5 mm, under
the mouth chamfer, to the insert's end; the screw-tip room past it may run out of a face). The plastic this removes, compared
with a full ring, is the wall left round the insert. A full wall reads ~97-99 % (faceted cylinders). Under 95 % means the wall
is thinner than WALL somewhere, breaks into a cavity, or the hole was cut before another body was joined over it (that
refills the hole: found once in the upper arm core, 2026-12-18).
Run: conda run -n env_isaaclab python checks/check_inserts.py [WALL_mm]"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, math, traceback
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import arm_cad as A, hw

WALL = float(sys.argv[1]) if len(sys.argv) > 1 else 1.2
orig = hw.insert_cut
calls, counter, target = [], [0], [-1]


def probe(p, d, size, depth=None, length=None):
    k = counter[0]; counter[0] += 1
    s = hw.SPEC[size]; ln = length or s['ins_d']
    fr = traceback.extract_stack(limit=3)[0]
    calls.append((fr.lineno, tuple(round(float(v), 1) for v in p), tuple(d), ln, s['ins'] / 2))
    c = orig(p, d, size, depth, length)
    if k == target[0]:
        c = c + hw.place(hw.cyl(s['ins'] / 2 + WALL, 0.5, ln), p, d)
    return c


A.insert_cut = probe


def volumes():
    counter[0] = 0; calls.clear()
    return {k: v['solid'].volume() for k, v in A.build().items() if v['kind'] == 'print'}


base = volumes()
half = len(calls) // 2                     # build() runs 2 passes (the first picks print orientations): check the 2nd
info = list(calls[half:])
bad = 0
for i, (line, p, d, ln, r) in enumerate(info):
    target[0] = i + half
    v = volumes()
    diff = {n: base[n] - v[n] for n in base if abs(base[n] - v[n]) > 1e-3}
    ring = math.pi * ((r + WALL) ** 2 - r ** 2) * (ln - 0.5)
    pct = sum(diff.values()) / ring * 100
    ok = pct >= 95.0
    bad += not ok
    print(f'insert {i:2d} {"/".join(n[1] for n in diff) or "-":16s} (arm_cad line {line}, at {p} along {d}): '
          f'{WALL} mm wall {pct:5.1f} %{"" if ok else "   <-- PROBLEM"}', flush=True)
print(f'{len(info)} inserts per arm, {bad} with a problem')
