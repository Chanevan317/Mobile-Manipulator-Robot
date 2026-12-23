"""Clash check of the mini leader (from leader.urdf, as built): random poses of BOTH arms within the joint limits, every
link against every other link (adjacent ones too: the knuckles fit with play, so any overlap is a real clash), the
station (yoke, case, caps; the desk is left out) and the other arm. Gripper joints random too.
Run: python checks/check_leader.py [N] (default 1500). Exit 1 if any clash > THR mm3."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, math
import numpy as np
import xml.etree.ElementTree as ET
import trimesh
import manifold3d as m3
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
THR = 1.0                                                   # mm3


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def axang(a, t):
    a = np.asarray(a, float) / np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def origin(e):
    o = e.find('origin'); M = np.eye(4)
    if o is not None:
        M[:3, :3] = rpy(*[float(v) for v in (o.get('rpy') or '0 0 0').split()]); M[:3, 3] = [float(v) for v in (o.get('xyz') or '0 0 0').split()]
    return M


def main(N=1500, seed=1):
    R = ET.parse(os.path.join(HERE, 'leader.urdf')).getroot()
    joints = {j.find('child').get('link'): j for j in R.findall('joint')}
    links = {}
    for l in R.findall('link'):
        ms = []
        for v in l.findall('visual'):
            g = v.find('geometry/mesh')
            nm = v.get('name', '')
            if g is None or nm.startswith(('desk', 'cables', 'case_cables', 'usb_cable', 'usb_plug')): continue   # flexible / not modelled
            t = trimesh.load(os.path.join(HERE, g.get('filename')), force='mesh'); t.apply_transform(origin(v)); t.apply_scale(1000.0)
            m = m3.Manifold(m3.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))
            if m.status() == m3.Error.NoError and m.volume() > 0:
                if l.get('name') == 'leader_torso' and nm.startswith('post_2020'): links['leader_torso/' + nm.rsplit('_', 1)[0]] = m
                else: ms.append(m)
            elif nm.startswith('post_2020'): print('post mesh not closed: left out')
        if ms: links[l.get('name')] = m3.Manifold.batch_boolean(ms, m3.OpType.Add)
    rev = [j for j in R.findall('joint') if j.get('type') == 'revolute']
    lim = {j.get('name'): (float(j.find('limit').get('lower')), float(j.find('limit').get('upper'))) for j in rev}

    def frame(link, q):
        T = np.eye(4); chain = []
        while link in joints: chain.append(joints[link]); link = joints[link].find('parent').get('link')
        for j in reversed(chain):
            M = origin(j)
            if j.get('type') == 'revolute':
                A = np.eye(4); A[:3, :3] = axang([float(v) for v in j.find('axis').get('xyz').split()], q.get(j.get('name'), 0.0)); M = M @ A
            M = M.copy(); M[:3, 3] *= 1000.0; T = T @ M
        return T
    names = list(links); pairs = [(a, b) for i, a in enumerate(names) for b in names[i + 1:]]
    claw = lambda n: n.split('_', 2)[2].startswith(('crank', 'finger', 'rocker')) if n.count('_') >= 2 else False
    # parts of one claw linkage are pinned together (their pin bosses touch by design): not checked against each other
    pairs = [(a, b) for a, b in pairs if not (claw(a) and claw(b) and a.split('_')[1] == b.split('_')[1])]
    pairs = [(a, b) for a, b in pairs if a.split('/')[0] != b.split('/')[0]]          # parts of the station: one body
    rng = np.random.default_rng(seed); worst = {}; bad = 0
    for k in range(N + 1):
        q = {} if k == 0 else {n: rng.uniform(*lim[n]) for n in lim}
        for sd in ('left', 'right'):                         # the claw is one linkage: its 6 joints share one angle
            g = rng.uniform(*lim[f'{sd}_crank_a']) if k else 0.0
            for n in lim:
                if n.startswith(sd + '_') and n.split('_', 1)[1].startswith(('crank', 'finger', 'rocker')): q[n] = g
        W = {n: links[n].transform(frame(n.split('/')[0], q)[:3, :]) for n in names}
        B = {n: np.array(W[n].bounding_box()) for n in names}
        hit = False
        for a, b in pairs:
            if (B[a][:3] > B[b][3:]).any() or (B[b][:3] > B[a][3:]).any(): continue
            v = (W[a] ^ W[b]).volume()
            if v > THR:
                hit = True
                if v > worst.get((a, b), (0,))[0]: worst[(a, b)] = (v, {n: round(math.degrees(x)) for n, x in q.items()})
        bad += hit
        if k == 0: print('zero pose:', 'clash' if hit else 'clear', [(a, b) for (a, b) in worst])
    print(f'{bad} of {N} random poses clash')
    for (a, b), (v, q) in sorted(worst.items(), key=lambda x: -x[1][0])[:10]:
        side = 'left' if 'left' in a + b else 'right'
        print(f'  {a} x {b}: {v:.0f} mm3 at', {n: d for n, d in q.items() if n.startswith(side) and not n.split('_', 1)[1].startswith(('crank', 'finger', 'rocker'))})
    return bad


if __name__ == '__main__':
    sys.exit(1 if main(int(sys.argv[1]) if len(sys.argv) > 1 else 1500) else 0)
