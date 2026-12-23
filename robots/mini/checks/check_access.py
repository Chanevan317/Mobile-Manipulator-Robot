"""Tool access check for every screw of the mini arm (arm_cad.py), in the build order of CAD/mini/arm/README.md.

Where is each screw? Every screw hole is cut by hw.screw_cut (also through leader.horn_cut and joint.case_screw). For
screw k the arm is built again with two coaxial marker rings added to that cut only: a thin one just under the head and
a bigger one deeper along the screw. The plastic they remove gives the screw's axis (the ring's axis), its direction
(toward the bigger ring) and its seat; export_arm.chain() puts it into the assembled arm (zero pose).
When is it driven? BUILD below follows the build guide: parts are added to (sub-)assemblies, and a screw is driven when
its part (the one its head sits in) is added, or at an explicit ('screw', part, size) step. Only the parts of that
assembly at that moment can be in the way.
Can a tool get there? A straight shaft (radius KEY_R: a 2.5 mm hex key or a PH1 driver) from the head outward, SHORT mm
(an L key's short arm) and LONG mm (a driver). If the straight one is blocked, tilts up to 25 deg are tried (ball-end key).
Run: conda run -n env_isaaclab python checks/check_access.py"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, math
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import arm_cad as A
import export_arm as E
import hw, leader as LD, joint as JT
from lib import xf, cyl, union

KEY_R, SHORT, LONG = 1.6, 25.0, 60.0
HEAD_H = {'M3': 3.5, 'M2': 2.3}                # head height + 0.5 mm

# build guide order: ('add', assembly, [parts]) | ('screw', part, size) | ('join', assembly, into)
BUILD = [
    ('add', 'arm', ['bearing_6808_50', 'bearing_6808_72', 'S1']),                       # 1.1-1.2 shoulder block
    ('add', 'arm', ['pinion_shoulder']),
    ('add', 'arm', ['gear40_shoulder', 'gear_washer_shoulder', 'shoulder_hub']),          # 1.3
    ('add', 'arm', ['hub_ring_shoulder']),                                                # 1.4
    ('add', 'frame', ['shoulder_frame', 'bearing_6808_roll0', 'bearing_6808_roll1']),      # 2.1
    ('join', 'frame', 'arm'), ('screw', 'shoulder_frame', 'M3'),                           # 2.2 frame onto the hub flange
    ('add', 'roll', ['S2', 'pinion_roll']),                                               # 2.3 pinion on the loose servo,
    ('join', 'roll', 'arm'), ('screw', 'shoulder_frame', 'M2'),                            #     then the servo into the frame
    ('add', 'ep', ['S3', 'pinion_elbow']),                                                # 3.1 pinion on the loose servo,
    ('add', 'ua', ['upper_arm', 'bearing_6808_-16', 'bearing_6808_7']),
    ('join', 'ep', 'ua'), ('screw', 'upper_arm', 'M2'),                                   #     then the servo into its clamp
    ('add', 'ua', ['roll_sector']), ('screw', 'upper_arm', 'M3'),                         # 3.2
    ('join', 'ua', 'arm'), ('add', 'arm', ['roll_pin_a', 'roll_pin_b']),                  # 3.3-3.4
    ('add', 'arm', ['gear40_elbow', 'gear_washer_elbow', 'forearm', 'elbow_washer', 'forearm_cheek']),   # 4
    ('add', 'arm', ['S4']), ('screw', 'forearm', 'M2'),                                   # 5
    ('add', 'arm', ['wrist_block']), ('screw', 'wrist_block', 'M3'),                      # 6 block on the horn first
    ('add', 'arm', ['S5']), ('screw', 'wrist_block', 'M2'),
    ('add', 'fork', ['wrist_fork', 'S6']), ('screw', 'wrist_fork', 'M2'),                 # 7
    ('join', 'fork', 'arm'), ('screw', 'wrist_fork', 'M3'),
    ('add', 'hand', ['hand', 'S7']), ('screw', 'hand', 'M2'),                             # 8.1
    ('add', 'hand', ['crank_b']),                                                         # 8.2
    ('add', 'hand', ['crank_a', 'rocker_a', 'rocker_b', 'finger_a', 'finger_b']),         # 8.3
    ('add', 'hand', ['front_cover']), ('screw', 'finger_a', 'M3'), ('screw', 'finger_b', 'M3'),   # 8.4
    ('add', 'hand', ['finray_a', 'finray_b']),                                            # 8.5
    ('add', 'hand', ['camera_cradle', 'camera_board']),                                   # 8.6
    ('join', 'hand', 'arm'), ('screw', 'hand', 'M3'),                                     # 8.7
]

orig = hw.screw_cut
calls, counter, target = [], [0], [-1]


def probe(p, d, size, shank, cb=0.0, extra=0.5, clear=None, cb_dia=None):
    k = counter[0]; counter[0] += 1
    r = (clear or hw.SPEC[size]['clear']) / 2
    calls.append((size, shank, r, cb, (cb_dia or hw.SPEC[size]['cb']) / 2))
    c = orig(p, d, size, shank, cb, extra, clear, cb_dia)
    if k == target[0]:
        m1 = cyl(r + 0.6, 0.15, 0.55) - cyl(r - 0.01, 0.0, 0.7)          # thin ring right under the head
        m2 = cyl(r + 1.2, 1.0, 1.8) - cyl(r - 0.01, 0.9, 1.9)            # bigger ring deeper along the screw
        c = c + hw.place(union([m1, m2]), p, d)
    return c


for mod in (hw, A, LD, JT):
    mod.screw_cut = probe


def build():
    counter[0] = 0; calls.clear()
    return A.build()


def locate(diffs, r):
    """seat + direction (world) from the removed marker rings: diffs = removed plastic per part (world), may hold
    boolean noise far away; keep the pieces next to the biggest one"""
    comps = [c for d in diffs for c in d.decompose() if c.volume() > 0.05]
    if not comps: return None
    cen = lambda m: np.asarray(m.to_mesh().vert_properties)[:, :3].mean(0)
    big0 = max(comps, key=lambda m: m.volume()); c0 = cen(big0)
    keep = [m for m in comps if np.linalg.norm(cen(m) - c0) < 6.0]
    V = np.vstack([np.asarray(m.to_mesh().vert_properties)[:, :3] for m in keep])
    if len(V) < 12: return None
    # ring axis from the flat ring faces (their normals are +-axis; the round sides spread over the plane), robust
    # when a ring is clipped by the part's outline
    Tn = np.zeros((3, 3))
    for m in keep:
        mm = m.to_mesh(); P_ = np.asarray(mm.vert_properties)[:, :3]; F_ = np.asarray(mm.tri_verts)
        n = np.cross(P_[F_[:, 1]] - P_[F_[:, 0]], P_[F_[:, 2]] - P_[F_[:, 0]])          # length = 2 x area
        Tn += (n.T * (1.0 / np.maximum(np.linalg.norm(n, axis=1), 1e-12))) @ n
    a = np.linalg.eigh(Tn)[1][:, -1]
    c = V.mean(0)
    t = (V - c) @ a; rad = np.linalg.norm((V - c) - np.outer(t, a), axis=1)
    big = rad > r + 0.9                                                              # only the deeper ring reaches out here
    if not big.any() or big.all(): return None
    if t[big].mean() < t[~big].mean(): a = -a; t = -t
    return c + a * (t.min() - 0.15), a


P0 = build()
half = len(calls) // 2                      # build() runs 2 passes: the 2nd is kept
info = list(calls[half:])
W = E.chain()
base = {k: v['solid'] for k, v in P0.items() if v['kind'] == 'print'}
world = {k[1]: xf(v['solid'], W[k[0]]) for k, v in P0.items()}
wbox = {k: s.bounding_box() for k, s in world.items()}
print(f'{len(info)} screws per arm', flush=True)


def tube(a, b, r):
    d = b - a; L_ = float(np.linalg.norm(d))
    return hw.place(cyl(r, 0.0, L_), tuple(a), tuple(d / L_))


def blockers(a, b, present, relief=None):
    """parts (of `present`) the tool shaft a -> b runs into; relief = the screw's own counterbore (the tool's path)"""
    t = tube(a, b, KEY_R)
    if relief is not None: t = t - relief
    tb = t.bounding_box(); out = []
    for k in present:
        s = world.get(k); bb = wbox.get(k)
        if s is None: continue
        if bb[3] < tb[0] or bb[0] > tb[3] or bb[4] < tb[1] or bb[1] > tb[4] or bb[5] < tb[2] or bb[2] > tb[5]: continue
        if (t ^ s).volume() > 0.5: out.append(k)
    return out


# where each screw is
screws = []
for i, (size, shank, r, cb, rcb) in enumerate(info):
    target[0] = i + half
    Pv = build()
    hits = sorted(((base[k].volume() - Pv[k]['solid'].volume(), k) for k in base), reverse=True)
    dv, k = hits[0]
    loc = locate([xf(base[kk] - Pv[kk]['solid'], W[kk[0]]) for v_, kk in hits if v_ > 0.05], r) if dv > 1.0 else None
    if loc is None:
        screws.append(dict(i=i, size=size, shank=shank, part=k[1] if dv > 1.0 else '?', seat=None)); continue
    s, d = loc
    screws.append(dict(i=i, size=size, shank=shank, part=k[1], seat=s, d=d, cb=cb, rcb=rcb))
print('located', sum(s['seat'] is not None for s in screws), flush=True)

# when each screw is driven + what is there then
assm, owner, when = {}, {}, {}
explicit = {(e[1], e[2]) for e in BUILD if e[0] == 'screw'}
for e in BUILD:
    if e[0] == 'add':
        assm.setdefault(e[1], set()).update(e[2])
        for p in e[2]: owner[p] = e[1]
        for p in e[2]:
            for sz in ('M2', 'M3'):
                if (p, sz) not in explicit: when[(p, sz)] = set(assm[e[1]])
    elif e[0] == 'join':
        assm[e[2]].update(assm.pop(e[1]))
        for p in assm[e[2]]: owner[p] = e[2]
    else:
        when[(e[1], e[2])] = set(assm[owner[e[1]]])

rows = []
for s in screws:
    if s['seat'] is None:
        rows.append((s, 'NOT LOCATED')); continue
    present = when.get((s['part'], s['size']))
    if present is None:
        rows.append((s, 'part not in BUILD')); continue
    u = -s['d']; a = s['seat'] + u * HEAD_H.get(s['size'], 3.5)
    rel = tube(s['seat'] - u * 0.5, s['seat'] + u * (s['cb'] + 0.5), s['rcb'] + 0.4) if s['cb'] > 0 else None
    short = blockers(a, s['seat'] + u * SHORT, present, rel)
    if not short:
        long_ = blockers(a, s['seat'] + u * LONG, present, rel)
        note = 'OK' if not long_ else f'short key only (a {LONG:.0f} mm driver hits ' + ', '.join(sorted(set(long_))) + ')'
    else:
        e1 = np.cross(u, [1, 0, 0] if abs(u[0]) < 0.9 else [0, 1, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(u, e1)
        tilt_ok = None
        for tdeg in (15.0, 25.0):
            for az in np.linspace(0, 2 * math.pi, 8, endpoint=False):
                v = math.cos(math.radians(tdeg)) * u + math.sin(math.radians(tdeg)) * (math.cos(az) * e1 + math.sin(az) * e2)
                if not blockers(a, s['seat'] + v * SHORT, present, rel):
                    tilt_ok = tdeg; break
            if tilt_ok: break
        note = f'ball-end key, {tilt_ok:.0f} deg' if tilt_ok else 'BLOCKED by ' + ', '.join(sorted(set(short)))
    rows.append((s, note))

for s, note in rows:
    pos = '' if s['seat'] is None else str(np.round(s['seat'], 0))
    print(f'screw {s["i"]:3d} {s["size"]} x {s["shank"]:<5} {s["part"]:20s} {pos:22s} {note}')
n_ok = sum(n == 'OK' for _, n in rows); n_soft = sum(n.startswith(('short', 'ball')) for _, n in rows)
bad = [(s, n) for s, n in rows if not (n == 'OK' or n.startswith(('short', 'ball')))]
print(f'\n{len(rows)} screws: {n_ok} OK, {n_soft} need a short / ball-end key, {len(bad)} problems')
for s, n in bad:
    print(f'  PROBLEM screw {s["i"]} {s["size"]} x {s["shank"]} in {s["part"]}: {n}')
