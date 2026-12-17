"""Checks for the printable mini arm (arm_cad.py), no simulator:
  - zero pose: every pair of solids (arm parts, servos, bearings, torso shell / blocks) must not overlap
  - joint sweeps: each joint over its range (others at 0, plus a few combos), parts of different links must not overlap
  - gear mesh: pinions turn -2 x the joint, the gear pair is checked at every step
  - print fit: every printed part fits the Bambu A1 (256 x 256 x 256)
Run: python check_arm.py [--quick]"""
import os, sys, math, itertools
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import arm_cad as A
from lib import M, xf, T, Rx, Ry, Rz
from stlio import read_stl
import manifold3d as m3

D = math.degrees
CHAIN = [('shoulder', 'torso', lambda q: T(A.SHX, A.SHY, A.SHZ) @ Ry(q)),
         ('upper_arm', 'shoulder', lambda q: T(*A.ROLL) @ Rx(q)),
         ('forearm', 'upper_arm', lambda q: T(0, 0, -A.EZ) @ Ry(q)),
         ('forearm_lower', 'forearm', lambda q: T(0, 0, -A.FR) @ Rz(q)),
         ('wrist', 'forearm_lower', lambda q: T(0, 0, A.WRZ) @ Ry(q)),
         ('hand', 'wrist', lambda q: T(0, 0, -A.PP) @ Rx(q)),
         ('finger_a', 'hand', lambda d: T(0, d, 0)),
         ('finger_b', 'hand', lambda d: T(0, -d, 0))]
JN = {'shoulder': 'shoulder_pitch', 'upper_arm': 'shoulder_roll', 'forearm': 'elbow', 'forearm_lower': 'forearm_roll',
      'wrist': 'wrist_pitch', 'hand': 'wrist_pan', 'finger_a': 'jaw', 'finger_b': 'jaw'}
LIM = {'shoulder_pitch': (-145, 25), 'shoulder_roll': (0, 100), 'elbow': (-110, 0), 'forearm_roll': (-120, 120),
       'wrist_pitch': (-100, 100), 'wrist_pan': (-90, 55), 'jaw': (0, A.JAW_STROKE)}     # jaw in mm (each)
# pinions: (link, part, servo frame key) -> they turn with -2 x the next joint about their own axis
PINIONS = {('torso', 'pinion_shoulder'): ('S1', 'shoulder_pitch'), ('upper_arm', 'pinion_elbow'): ('S3', 'elbow'),
           ('shoulder', 'pinion_roll'): ('S2', 'shoulder_roll'),
           ('hand', 'pinion_gripper'): ('S7', 'jaw')}
TORSO_SKIP = ('shoulder_servo', 'gear20', 'bearing_6808', 'shoulder_block_1', 'm5_1', 'right')


def torso_meshes():
    out = {}
    md = os.path.join(HERE, 'meshes')
    for f in sorted(os.listdir(md)):
        if not f.startswith('torso__') or any(s in f for s in TORSO_SKIP): continue
        t = read_stl(os.path.join(md, f)) * 1000.0
        T_ = t.reshape(-1, 3); u, inv = np.unique(np.round(T_, 4), axis=0, return_inverse=True); F = inv.reshape(-1, 3)
        F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
        s = M(m3.Mesh(vert_properties=u.astype(np.float32), tri_verts=F.astype(np.uint32)))
        if s.volume() > 1: out[('torso', 'T_' + f[7:-4])] = dict(solid=s, kind='torso')
    return out


def link_frames(q):
    W = {'torso': np.eye(4)}
    for ln, par, fn in CHAIN:
        W[ln] = W[par] @ fn(q.get(JN[ln], 0.0))          # lib rotations take degrees
    return W


def world(P, q, F):
    W = link_frames(q); out = {}
    for (ln, nm), d in P.items():
        Mx = W[ln]
        if (ln, nm) in PINIONS:
            key, jn = PINIONS[(ln, nm)]
            Fs = F[key][1]
            if jn == 'jaw':                                              # jaws open +-d: pinion turns d / r about servo Z (-x)
                Mx = Mx @ Fs @ Rz(math.degrees(q.get('jaw', 0.0) / A.PIN_R)) @ np.linalg.inv(Fs)
            else:
                ax = Fs[:3, 2]; jx = np.eye(3)[0 if jn == 'shoulder_roll' else 1]   # gear joint turns +q about jx: pinion -2q about jx
                sgn = -1.0 if ax @ jx > 0 else 1.0
                Mx = Mx @ Fs @ Rz(sgn * 2.0 * q.get(jn, 0.0)) @ np.linalg.inv(Fs)
        out[(ln, nm)] = xf(d['solid'], Mx)
    return out


ALLOWED = {frozenset(p) for p in [
    # designed contacts (face to face, zero volume normally; listed so a tiny numerical overlap is not reported)
]}


def overlaps(Wd, pairs, tol=0.5):
    hits = []
    bbs = {k: v.bounding_box() for k, v in Wd.items()}
    for a, b in pairs:
        A_, B_ = bbs[a], bbs[b]
        if any(A_[i] > B_[i + 3] or B_[i] > A_[i + 3] for i in range(3)): continue
        v = (Wd[a] ^ Wd[b]).volume()
        if v > tol: hits.append((a, b, v))
    return hits


def main(quick=False):
    P = A.build(); F = A.frames()
    P.update(torso_meshes())
    keys = list(P)
    links = [l for l, _, _ in CHAIN]
    # pairs: different links, or same link but different solids (servo vs its own seat etc.)
    pairs_all = [(a, b) for a, b in itertools.combinations(keys, 2)]
    pairs_x = [(a, b) for a, b in pairs_all if a[0] != b[0]]
    skip = lambda a, b: False
    print('zero pose, all pairs:')
    Wd = world(P, {}, F)
    h0 = [h for h in overlaps(Wd, pairs_all) if not skip(h[0], h[1])]
    for a, b, v in h0: print(f'  {a[0]}/{a[1]}  x  {b[0]}/{b[1]}  {v:.1f} mm3')
    if not h0: print('  clear')
    print('joint sweeps (others at 0):')
    bad = {}
    for ln in links:
        jn = JN[ln]; lo, hi = LIM[jn]
        n = 8 if quick else 24
        if ln == 'finger_b': continue
        moving = {'finger_a', 'finger_b'} if ln == 'finger_a' else set(links[links.index(ln):])
        pr = [(a, b) for a, b in pairs_x if (a[0] in moving) != (b[0] in moving) or b in PINIONS or a in PINIONS
              or ({a[0], b[0]} == {'finger_a', 'finger_b'})]
        for k in range(n + 1):
            qv = lo + (hi - lo) * k / n
            Wd = world(P, {jn: qv}, F)
            for a, b, v in overlaps(Wd, pr):
                if skip(a, b): continue
                bad.setdefault((jn, a[1], b[1]), []).append((round(qv), round(v)))
    for (jn, a, b), L in sorted(bad.items()):
        print(f'  {jn:15s} {a:22s} x {b:24s} at {L[0][0]}..{L[-1][0]} deg ({len(L)} steps, max {max(v for _, v in L)} mm3)')
    if not bad: print('  clear')
    print('joint combinations (all pairs of different links):')
    G1 = [dict(shoulder_pitch=a, shoulder_roll=b, elbow=c) for a in (-145, -110, -70, -30, 0, 25) for b in (0, 30, 60, 100)
          for c in (0, -40, -80, -110)]
    G2 = [dict(elbow=e, forearm_roll=r, wrist_pitch=p, wrist_pan=w, jaw=j) for e in (0, -110) for r in (-120, -60, 0, 60, 120)
          for p in (-100, -50, 0, 50, 100) for w in (-90, -30, 30, 55) for j in (0, 28)]
    if quick: G1, G2 = G1[::5], G2[::9]
    combo = {}
    for name, G in (('shoulder/roll/elbow', G1), ('wrist', G2)):
        nbad = 0
        for q in G:
            Wd = world(P, q, F); h = [x for x in overlaps(Wd, pairs_x) if not skip(x[0], x[1])]
            nbad += bool(h)
            for a, b, v in h:
                combo.setdefault((name, a[1], b[1]), []).append((q, round(v)))
        print(f'  {name}: {nbad} / {len(G)} poses with a contact')
    for (nm, a, b), L in sorted(combo.items()):
        print(f'    {a:20s} x {b:22s} {len(L):3d} poses, e.g. {L[0][0]} ({L[0][1]} mm3)')
    print('print fit (A1 256 mm):')
    for (ln, nm), d in P.items():
        if d['kind'] == 'print':
            b = d['solid'].bounding_box(); s = [b[i + 3] - b[i] for i in range(3)]
            if max(s) > 250: print(f'  TOO BIG {nm} {s}')
    print('  done')


if __name__ == '__main__':
    main('--quick' in sys.argv)
