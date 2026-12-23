"""Head clearance checks (no simulator), from mini.urdf:
  1. head (neck + head links, incl. the camera's 90 deg USB-C plug) against the C-Beam column, its end mounts, the carriage
     and the drag chain: pan over its URDF range (+10 deg past each end) in 5 deg steps x tilt -20 / 0 / 30 / 60 x lift
     0 / 0.4 / 0.871 m
  2. both arms against the head: random arm poses (every arm joint uniform in its limits) with random pan / tilt
     (arms touching the head is possible: the hands reach over it; the planner must treat the head as an obstacle)
Run: python checks/check_head.py [n_random, default 400]"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import sys, os, collections
import numpy as np, manifold3d as m3, trimesh
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import check_chain as CC
B = CC.B
_cache = {}


def meshes(l):
    if l in _cache: return _cache[l]
    out = []
    for lk in B.robot.findall('link'):
        if lk.get('name') != l: continue
        for v in lk.findall('visual'):
            me = v.find('geometry/mesh')
            if me is None or 'cable' in v.get('name', ''): continue
            f = me.get('filename'); f = f if os.path.isabs(f) else os.path.join(B.HERE, f)
            t = trimesh.load(f); sc = float(me.get('scale', '1 1 1').split()[0])
            out.append((v.get('name'), m3.Manifold(m3.Mesh(vert_properties=np.asarray(t.vertices * sc, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))))
    _cache[l] = out
    return out


def placed(l, q):
    return [(f'{l}/{a}', m.transform(CC.fk(l, q)[:3, :])) for a, m in meshes(l)]


def column(n_bad=0):
    J = {j.get('name'): j for j in B.robot.findall('joint')}
    lim = J['head_pan'].find('limit'); lo, hi = np.degrees(float(lim.get('lower'))), np.degrees(float(lim.get('upper')))
    print(f'1. head vs column / carriage / drag chain: pan {lo:.0f}..{hi:.0f} deg (checked {lo - 10:.0f}..{hi + 10:.0f})')
    for lift in (0.0, 0.4, 0.871):
        for pan in np.arange(lo - 10, hi + 10.1, 5):
            for tilt in (-20, 0, 30, 60):
                q = {'lift': lift, 'head_pan': np.radians(pan), 'head_tilt': np.radians(tilt)}
                fixed = [x for l in ('column', 'top_beam', 'carriage') for x in placed(l, q)]
                ch, _ = B.drag_chain(lift); fixed.append(('drag_chain', ch))
                hits = [(a, b, round((ma ^ mb).volume() * 1e9)) for a, ma in placed('neck', q) + placed('head', q) for b, mb in fixed if (ma ^ mb).volume() > 1e-10]
                if hits:
                    inside = lo <= pan <= hi; n_bad += inside
                    print(f'   {"IN RANGE " if inside else "(outside) "} lift {lift} pan {pan:+4.0f} tilt {tilt:+3d}: {hits}')
    print(f'   {n_bad} contact(s) inside the pan range')
    return n_bad


def arms(N):
    J = {j.get('name'): j for j in B.robot.findall('joint')}
    links = sorted({j.find('child').get('link') for n, j in J.items() if n.startswith(('left_', 'right_'))})
    aj = [n for n, j in J.items() if n.startswith(('left_', 'right_')) and j.get('type') == 'revolute']
    rng = np.random.default_rng(1); hits = collections.Counter(); bad = 0
    for _ in range(N):
        q = {'lift': 0.4, 'head_pan': np.radians(rng.uniform(-90, 90)), 'head_tilt': np.radians(rng.uniform(-20, 60))}
        for n in aj:
            lim = J[n].find('limit'); q[n] = rng.uniform(float(lim.get('lower')), float(lim.get('upper')))
        head = placed('neck', q) + placed('head', q)
        hb = head[0][1]
        for _, m in head[1:]: hb = hb + m
        bb = np.array(hb.bounding_box()); any_ = False
        for l in links:
            for a, m in placed(l, q):
                b2 = np.array(m.bounding_box())
                if np.any(b2[:3] > bb[3:]) or np.any(bb[:3] > b2[3:]): continue
                for hn, hm in head:
                    if (m ^ hm).volume() > 1e-9: hits[(l, hn)] += 1; any_ = True
        bad += any_
    print(f'2. {bad} / {N} random poses (both arms, random pan / tilt) with an arm touching the head')
    for k, v in hits.most_common(8): print('     ', k, v)


if __name__ == '__main__':
    column()
    arms(int(sys.argv[1]) if len(sys.argv) > 1 else 400)
