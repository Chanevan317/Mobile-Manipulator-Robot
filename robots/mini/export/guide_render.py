"""Step pictures for the mini robot build guides (docs/mini_build/): renders parts of a URDF at a pose, parts fitted in
earlier steps in their material colours, the parts of THIS step in orange, with outlines (z-buffer, numba, no simulator).

    from guide_render import Scene
    S = Scene('mini.urdf')
    S.shot('out.png', done=['torso:shoulder_block_0'], new=['torso:bearing_6808_0_*'], view=(30, 20))

Part specs are 'link:visual' with shell wildcards (fnmatch), e.g. 'left_hand:*' or '*:cables*'.
view = (azimuth deg about z, elevation deg); azimuth 0 looks from +x (the robot's front) toward -x."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, math, fnmatch
import xml.etree.ElementTree as ET
import numpy as np
import numba as nb
import trimesh
import cv2

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NEW = (0.95, 0.52, 0.13)
COLOURS = [  # (pattern on the visual name, rgb)
    ('*servo*', (0.17, 0.18, 0.20)), ('*bearing*', (0.62, 0.66, 0.70)), ('m5*', (0.35, 0.35, 0.37)),
    ('gear*', (0.25, 0.30, 0.38)), ('pinion*', (0.25, 0.30, 0.38)), ('*crank*', (0.25, 0.30, 0.38)),
    ('roll_sector*', (0.25, 0.30, 0.38)), ('gear_washer*', (0.25, 0.30, 0.38)),
    ('finray*', (0.12, 0.55, 0.80)), ('*board*', (0.15, 0.45, 0.30)), ('usb*', (0.15, 0.15, 0.15)),
    ('as5600*', (0.15, 0.45, 0.30)), ('gemini2*', (0.20, 0.20, 0.22)), ('cbeam*', (0.72, 0.74, 0.77)),
    ('post_*', (0.72, 0.74, 0.77)), ('cables*', (0.10, 0.10, 0.10)), ('desk*', (0.86, 0.80, 0.70)),
    ('*', (0.89, 0.88, 0.85))]


def rpy_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def tf(xyz, rpy):
    M = np.eye(4); M[:3, :3] = rpy_mat(*rpy); M[:3, 3] = xyz; return M


def axis_rot(ax, q):
    ax = np.asarray(ax, float); ax = ax / np.linalg.norm(ax); K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    M = np.eye(4); M[:3, :3] = np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K; return M


def _f(e, k, n=3):
    return [float(v) for v in (e.get(k) or ' '.join(['0'] * n)).split()] if e is not None else [0.0] * n


@nb.njit(cache=True)
def raster(P, F, C, ID, W, H, img, zb, ib):
    """P (n, 3) screen x, y (pixels), depth (larger = nearer); F (m, 3); C (m, 3) colour; ID (m,) part id"""
    for t in range(F.shape[0]):
        a, b, c = F[t, 0], F[t, 1], F[t, 2]
        x0, y0, z0 = P[a, 0], P[a, 1], P[a, 2]; x1, y1, z1 = P[b, 0], P[b, 1], P[b, 2]; x2, y2, z2 = P[c, 0], P[c, 1], P[c, 2]
        den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if abs(den) < 1e-12: continue
        xmin = max(int(math.floor(min(x0, x1, x2))), 0); xmax = min(int(math.ceil(max(x0, x1, x2))), W - 1)
        ymin = max(int(math.floor(min(y0, y1, y2))), 0); ymax = min(int(math.ceil(max(y0, y1, y2))), H - 1)
        for y in range(ymin, ymax + 1):
            for x in range(xmin, xmax + 1):
                px, py = x + 0.5, y + 0.5
                l0 = ((y1 - y2) * (px - x2) + (x2 - x1) * (py - y2)) / den
                l1 = ((y2 - y0) * (px - x2) + (x0 - x2) * (py - y2)) / den
                l2 = 1.0 - l0 - l1
                if l0 < 0 or l1 < 0 or l2 < 0: continue
                z = l0 * z0 + l1 * z1 + l2 * z2
                if z > zb[y, x]:
                    zb[y, x] = z; ib[y, x] = ID[t]
                    img[y, x, 0] = C[t, 0]; img[y, x, 1] = C[t, 1]; img[y, x, 2] = C[t, 2]


class Scene:
    def __init__(self, urdf):
        self.path = urdf if os.path.isabs(urdf) else os.path.join(HERE, urdf)
        root = ET.parse(self.path).getroot(); base = os.path.dirname(self.path)
        self.vis = {}                      # (link, name) -> (origin 4x4, mesh file, scale)
        for l in root.findall('link'):
            for i, v in enumerate(l.findall('visual')):
                m = v.find('geometry/mesh')
                if m is None: continue
                o = v.find('origin'); O = tf(_f(o, 'xyz'), _f(o, 'rpy'))
                sc = np.array(_f(m, 'scale') if m.get('scale') else [1.0, 1.0, 1.0])
                key = (l.get('name'), v.get('name') or f'v{i}')
                while key in self.vis: key = (key[0], key[1] + '_')
                self.vis[key] = (O, os.path.join(base, m.get('filename').replace('package://', '')), sc)
        self.joints = {}                   # child -> (parent, origin, type, axis, name)
        for j in root.findall('joint'):
            o = j.find('origin'); ax = j.find('axis')
            self.joints[j.find('child').get('link')] = (j.find('parent').get('link'), tf(_f(o, 'xyz'), _f(o, 'rpy')),
                                                        j.get('type'), _f(ax, 'xyz') if ax is not None else [1, 0, 0], j.get('name'))
        self.cache = {}

    def frames(self, q):
        W = {}
        def get(l):
            if l in W: return W[l]
            if l not in self.joints: W[l] = np.eye(4); return W[l]
            par, O, typ, ax, nm = self.joints[l]; v = q.get(nm, 0.0); M = get(par) @ O
            if typ in ('revolute', 'continuous'): M = M @ axis_rot(ax, v)
            elif typ == 'prismatic': M = M.copy(); M[:3, 3] += M[:3, :3] @ (np.asarray(ax) / np.linalg.norm(ax) * v)
            W[l] = M; return M
        for l in {k[0] for k in self.vis}: get(l)
        return W

    def match(self, specs):
        out = []
        for s in specs:
            lp, vp = s.split(':') if ':' in s else (s, '*')
            out += [k for k in self.vis if fnmatch.fnmatch(k[0], lp) and fnmatch.fnmatch(k[1], vp) and k not in out]
        return out

    def mesh(self, k):
        if k not in self.cache:
            O, fn, sc = self.vis[k]; m = trimesh.load(fn, force='mesh')
            self.cache[k] = (np.asarray(m.vertices) * sc, np.asarray(m.faces))
        return self.cache[k]

    def shot(self, out, done=(), new=(), view=(35, 25), q=None, size=(1200, 900), fit='all', margin=0.12, label=None,
             ghost=(), explode=None, labels=None):
        """ghost: context parts drawn pale (e.g. the column when the torso goes on).
        explode: {spec: (dx, dy, dz)} world offsets in metres (exploded views: parts pulled apart along their axis).
        labels: {spec: text} written next to those parts (alternately above / below, with a leader line)."""
        q = q or {}; W = self.frames(q)
        off = {}
        for s_, d_ in (explode or {}).items():
            for k in self.match([s_]): off[k] = np.asarray(d_, float)
        groups = [(k, 'ghost') for k in self.match(ghost)] + [(k, 'done') for k in self.match(done)] + [(k, 'new') for k in self.match(new)]
        seen = {}
        for k, g in groups: seen[k] = g                      # later groups win (new over done over ghost)
        if not seen: raise ValueError('no parts matched')
        az, el = math.radians(view[0]), math.radians(view[1])
        d = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])   # toward the camera
        right = np.cross([0, 0, 1.0], d); right /= np.linalg.norm(right); up = np.cross(d, right)
        R = np.stack([right, up, d])
        Vs, Fs, Cs, Is, fitpts = [], [], [], [], []
        light = R.T @ np.array([-0.35, 0.55, 0.76]); light /= np.linalg.norm(light)
        n0 = 0
        for pid, (k, g) in enumerate(seen.items()):
            V, F = self.mesh(k); O = self.vis[k][0]; M = W[k[0]] @ O
            Vw = V @ M[:3, :3].T + M[:3, 3] + off.get(k, 0.0); Vc = Vw @ R.T
            if fit == 'all' and g != 'ghost' or fit == 'new' and g == 'new': fitpts.append(Vc)
            col = NEW if g == 'new' else next(c for p, c in COLOURS if fnmatch.fnmatch(k[1], p))
            if g == 'ghost': col = tuple(0.93 + 0.05 * c for c in col)
            tri = Vw[F]; n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
            lam = np.abs(n @ light); amb = 0.88 if g == 'ghost' else 0.42
            sh = amb + (1 - amb) * lam
            Cs.append(np.clip(np.array(col)[None] * sh[:, None], 0, 1)); Vs.append(Vc); Fs.append(F + n0); Is.append(np.full(len(F), pid + 1, np.int32))
            n0 += len(V)
        Vc = np.vstack(Vs); F = np.vstack(Fs).astype(np.int64); C = np.vstack(Cs); ID = np.concatenate(Is)
        fp = np.vstack(fitpts) if fitpts else Vc
        lo, hi = fp[:, :2].min(0), fp[:, :2].max(0); span = hi - lo; ctr = (lo + hi) / 2
        ss = 2; Wd, Hd = size[0] * ss, size[1] * ss
        scale = min(Wd / (span[0] * (1 + 2 * margin) + 1e-9), Hd / (span[1] * (1 + 2 * margin) + 1e-9))
        P = np.empty((len(Vc), 3)); P[:, 0] = (Vc[:, 0] - ctr[0]) * scale + Wd / 2; P[:, 1] = Hd / 2 - (Vc[:, 1] - ctr[1]) * scale
        P[:, 2] = Vc[:, 2]
        img = np.ones((Hd, Wd, 3)); zb = np.full((Hd, Wd), -1e9); ib = np.zeros((Hd, Wd), np.int32)
        raster(P, F, C, ID, Wd, Hd, img, zb, ib)
        # outlines: part boundaries, silhouettes, depth steps
        e = np.zeros((Hd, Wd), bool)
        e[:, 1:] |= ib[:, 1:] != ib[:, :-1]; e[1:, :] |= ib[1:, :] != ib[:-1, :]
        zt = np.where(ib > 0, zb, zb[ib > 0].min() if (ib > 0).any() else 0)
        step = 0.004 * scale / 1.0
        e[:, 1:] |= np.abs(zt[:, 1:] - zt[:, :-1]) * scale > 3.0 * ss
        e[1:, :] |= np.abs(zt[1:, :] - zt[:-1, :]) * scale > 3.0 * ss
        e = cv2.dilate(e.astype(np.uint8), np.ones((2, 2), np.uint8)).astype(bool)
        img[e] = img[e] * 0.25
        img = cv2.resize((img * 255).astype(np.uint8), size, interpolation=cv2.INTER_AREA)
        if labels:
            px = lambda v: (int(((v[0] - ctr[0]) * scale + Wd / 2) / ss), int((Hd / 2 - (v[1] - ctr[1]) * scale) / ss))
            items = []
            for s_, txt in labels.items():
                ks = [k for k in self.match([s_]) if k in seen]
                if not ks: continue
                pts = []
                for k in ks:
                    V, F = self.mesh(k); M = W[k[0]] @ self.vis[k][0]
                    pts.append((V @ M[:3, :3].T + M[:3, 3] + off.get(k, 0.0)) @ R.T)
                P_ = np.vstack(pts); items.append((P_[:, 0].mean(), P_, txt))
            items.sort(key=lambda t: t[0])
            for i, (_, P_, txt) in enumerate(items):
                c = P_.mean(0); top = i % 2 == 0
                ax_, ay_ = px(c)
                ey = int((Hd / 2 - ((P_[:, 1].max() if top else P_[:, 1].min()) - ctr[1]) * scale) / ss) + (-14 if top else 14)
                nl = txt.count('\n')
                ty = min(max(ey + (-30 if top else 42), 26 + 22 * nl if top else 26), size[1] - 12 - (0 if top else 22 * nl))
                cv2.line(img, (ax_, ay_), (ax_, ty + (8 if top else -28)), (60, 60, 60), 1, cv2.LINE_AA)
                for j, ln in enumerate(txt.split('\n')):
                    (tw, th), _ = cv2.getTextSize(ln, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 1)
                    yy = ty + j * 22 - (22 * (txt.count('\n')) if top else 0)
                    x0 = min(max(ax_ - tw // 2, 4), size[0] - tw - 4)
                    cv2.rectangle(img, (x0 - 3, yy - th - 4), (x0 + tw + 3, yy + 5), (255, 255, 255), -1)
                    cv2.putText(img, ln, (x0, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (30, 30, 30), 1, cv2.LINE_AA)
        if label:
            cv2.putText(img, label, (24, 52), cv2.FONT_HERSHEY_SIMPLEX, 1.25, (40, 40, 40), 2, cv2.LINE_AA)
        os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
        cv2.imwrite(out, cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        return out


if __name__ == '__main__':
    S = Scene('mini.urdf')
    S.shot('/tmp/claude-1003/s/483722125426/scratchpad/guide_test.png', done=['torso:shoulder_block_0'], new=['left_shoulder:*'], view=(35, 20), label='test')
