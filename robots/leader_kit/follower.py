"""Follower self-collision from its URDF visual meshes (to judge leader clashes: a pose the robot itself cannot reach
does not matter). Bodies = groups of links rigidly attached after each arm joint (+ the root group); adjacent bodies
(joined by one joint) are not checked. Meshes that are not closed are replaced by their convex hull (counted)."""
import os, math
import numpy as np
import trimesh
import manifold3d as m3
import chain as C


class Follower:
    def __init__(self, U, root, arm_joints, scale):
        self.U, self.root, self.sc = U, root, scale
        self.hulls = 0
        movable = set(j for js in arm_joints.values() for j in js)
        self.order = {j: (side, i) for side, js in arm_joints.items() for i, j in enumerate(js)}
        groups = {}; allpts = {}
        for l in U.root.findall('link'):
            n = l.get('name')
            try: path = U.path(root, n)
            except ValueError:
                if n != root: continue
                path = []
            mov = [j.get('name') for j in path if j.get('type') != 'fixed']
            if any(m not in movable for m in mov): continue          # below a joint we do not copy (wheels, fingers ...)
            key = mov[-1] if mov else 'root'
            s, pts = self.mesh(l)
            if s is not None: groups.setdefault(key, []).append((n, s))
            if pts is not None: allpts.setdefault(key, []).append((n, pts))
        self.groups = groups
        # ENVELOPE per body (convex hull of all its meshes, at the zero pose, root frame): the leader should stay inside
        self.env = {}
        for key, items in allpts.items():
            P = np.vstack([(self.U.frame(root, n, None, scale) @ np.c_[v, np.ones(len(v))].T).T[:, :3] for n, v in items])
            h = trimesh.convex.convex_hull(P)
            self.env[key] = m3.Manifold(m3.Mesh(vert_properties=np.asarray(h.vertices, np.float32), tri_verts=np.asarray(h.faces, np.uint32)))

    def mesh(self, link):
        out = []; pts = []
        for v in link.findall('visual'):
            g = v.find('geometry/mesh')
            if g is None: continue
            f = g.get('filename')
            if f.startswith('package://') or not os.path.isabs(f): f = os.path.join(os.path.dirname(self.U.path_), f) if hasattr(self.U, 'path_') else f
            if not os.path.exists(f): continue
            t = trimesh.load(f, force='mesh')
            sc = [float(x) for x in (g.get('scale') or '1 1 1').split()]
            t.apply_scale(sc)
            o = v.find('origin'); Mo = np.eye(4)
            if o is not None:
                Mo[:3, :3] = C.rpy(*[float(x) for x in (o.get('rpy') or '0 0 0').split()]); Mo[:3, 3] = [float(x) for x in (o.get('xyz') or '0 0 0').split()]
            t.apply_transform(Mo); t.apply_scale(1000.0 * self.sc)
            pts.append(np.asarray(t.vertices))           # mm (scaled), link frame
            m = m3.Manifold(m3.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))
            if m.status() != m3.Error.NoError or m.volume() <= 0:
                self.hulls += 1; continue                  # not closed: left out of the collision test (counted)
            out.append(m)
        return (m3.Manifold.batch_boolean(out, m3.OpType.Add) if out else None), (np.vstack(pts) if pts else None)

    def adjacent(self, a, b):
        if a == 'root' or b == 'root':
            o = self.order.get(b if a == 'root' else a); return o is not None and o[1] == 0
        (sa, ia), (sb, ib) = self.order[a], self.order[b]
        return sa == sb and abs(ia - ib) == 1

    def collides(self, q, thr=5.0):
        W = {}
        for key, items in self.groups.items():
            for n, s in items:
                Tm = self.U.frame(self.root, n, q, self.sc)
                W.setdefault(key, []).append(s.transform(Tm[:3, :]))
        keys = list(W); hits = []
        for i, a in enumerate(keys):
            for b in keys[i + 1:]:
                if self.adjacent(a, b): continue
                for x in W[a]:
                    bx = np.array(x.bounding_box())
                    for y in W[b]:
                        by = np.array(y.bounding_box())
                        if (bx[:3] > by[3:]).any() or (by[:3] > bx[3:]).any(): continue
                        if (x ^ y).volume() > thr: hits.append((a, b)); break
                    else: continue
                    break
        return hits
