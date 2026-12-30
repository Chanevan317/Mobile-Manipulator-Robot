"""Gripper mask for the shape-only pictures: where the right gripper (hand + cranks + rockers + fingers) is in a camera
picture, drawn from the robot's JOINT READINGS and the gripper's CAD meshes (mini.urdf), the way the real robot would do
it (no segmentation network: forward kinematics + the camera pose). Parts hidden behind something nearer (measured
depth in front of the drawn surface) are left out.

    G = Gripper()                                    # once: loads the meshes, samples their surfaces
    gz = G.depth(state, cam_pose, K, (W, H))         # head camera: drawn gripper depth per pixel (m), inf where none
    gz = G.wrist_depth(state, K, (W, H))             # wrist camera: bolted to the hand, so only the jaws move: a table
                                                     # of dense drawings per gripper angle, made once (cached), looked up
    vis = visible(gz, depth_mm)                      # bool mask of the gripper pixels the camera really sees
The wrist camera sits where the CAD puts it (URDF <side>_wrist_camera_optical + the G305 lens 16.5 mm forward, as in
sim_shape), NOT where the sim's randomized mount puts it: the real robot only knows the CAD mount too.

state = the 8 policy values (6 arm joints in model angles, gripper crank angle, lift m): the same readings the policy
gets, so the sim's joint calibration error (+-1.5 deg) moves the drawing off the real gripper, as on the real robot.
cam_pose = camera optical frame (x right, y down, z forward) in the robot / world frame, 4x4.
"""
import os
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
MINI = os.path.join(REPO, 'robots', 'mini')
for p in (MINI, os.path.join(MINI, 'sim')):
    if p not in sys.path:
        sys.path.insert(0, p)
import mini_ik  # noqa: E402

SIDE = 'right'
LINKS = [f'{SIDE}_{n}' for n in ('hand', 'crank_a', 'crank_b', 'rocker_a', 'rocker_b', 'finger_a', 'finger_b')]
GRIP_J = [f'{SIDE}_{n}' for n in ('crank_a', 'crank_b', 'rocker_a', 'rocker_b', 'finger_a', 'finger_b')]
ARM = [f'{SIDE}_{n}' for n in mini_ik.ARM]
SPACING = 0.0012          # surface sample spacing (m): finer than a pixel at the wrist camera's closest jaw view
WRIST_SPACING = 0.0002    # wrist camera table: dense (the jaws are a few cm from the lens: ~0.2 mm per pixel)
LENS = 0.0165             # G305 lens in front of the wrist optical link (sim_shape._cameras)
GRID = np.arange(-0.02, 0.86, 0.004)   # gripper angles (rad) of the wrist table (closed 0 .. limit 0.834)
CACHE = os.path.expanduser('~/.cache/mm_shape')
VIS_TOL = 0.015           # drawn surface counts as seen if the measured depth is not more than this in front of it


def read_stl(path):
    """binary or ascii STL -> (n, 3, 3) triangles in the file's units"""
    with open(path, 'rb') as f:
        data = f.read()
    if data[:5] == b'solid' and b'facet' in data[:300]:
        v = [list(map(float, l.split()[1:4])) for l in data.decode(errors='ignore').splitlines() if l.strip().startswith('vertex')]
        return np.array(v, np.float64).reshape(-1, 3, 3)
    n = struct.unpack('<I', data[80:84])[0]
    rec = np.frombuffer(data, dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]), count=n, offset=84)
    return rec['v'].astype(np.float64)


def sample(tri, spacing, rng):
    """points on the triangles' surfaces, about one per spacing^2"""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    n = max(1, int(area.sum() / spacing ** 2))
    i = rng.choice(len(tri), n, p=area / area.sum())
    r1, r2 = rng.random(n), rng.random(n)
    s = np.sqrt(r1)
    return (1 - s)[:, None] * a[i] + (s * (1 - r2))[:, None] * b[i] + (s * r2)[:, None] * c[i]


class Gripper:
    def __init__(self, urdf=os.path.join(MINI, 'mini.urdf'), spacing=SPACING):
        self.K = mini_ik.Mini(urdf)
        self.urdf, self.table = urdf, {}
        self.pts = self._sample(spacing)
        self.n = sum(len(p) for p in self.pts.values())

    def _sample(self, spacing):
        rng = np.random.default_rng(0)
        urdf = self.urdf
        root = ET.parse(urdf).getroot()
        pts = {}
        for link in root.findall('link'):
            if link.get('name') not in LINKS:
                continue
            P = []
            for v in link.findall('visual'):
                m = v.find('geometry/mesh')
                if m is None:
                    continue
                tri = read_stl(os.path.join(os.path.dirname(urdf), m.get('filename')))
                if m.get('scale'):
                    tri = tri * np.array([float(s) for s in m.get('scale').split()])
                o = v.find('origin'); T = np.eye(4)
                if o is not None:
                    T[:3, 3] = [float(s) for s in o.get('xyz', '0 0 0').split()]
                    T[:3, :3] = mini_ik._rpy(*[float(s) for s in o.get('rpy', '0 0 0').split()])
                p = sample(tri, spacing, rng)
                P.append(p @ T[:3, :3].T + T[:3, 3])
            if P:
                pts[link.get('name')] = np.concatenate(P)
        return pts

    def q(self, state):
        s = np.asarray(state, float)
        q = {n: float(v) for n, v in zip(ARM, s[:6])}
        q.update({g: float(s[6]) for g in GRIP_J}); q['lift'] = float(s[7])
        return q

    def world_points(self, state):
        q = self.q(state)
        out = []
        for ln, p in self.pts.items():
            W = self.K.link(ln, q)
            out.append(p @ W[:3, :3].T + W[:3, 3])
        return np.concatenate(out)

    def depth(self, state, cam_pose, K, size):
        """drawn gripper depth image (H, W) in m, inf where the gripper is not"""
        P = self.world_points(state)
        inv = np.linalg.inv(np.asarray(cam_pose, float))
        return project(P @ inv[:3, :3].T + inv[:3, 3], K, size)

    def wrist_cam(self, state):
        """CAD wrist camera optical pose (world) for these readings (lens 16.5 mm in front of the optical link)"""
        C = self.K.link(f'{SIDE}_wrist_camera_optical', self.q(state)).copy()
        C[:3, 3] += C[:3, :3] @ np.array([0.0, 0.0, LENS])
        return C

    def tcp_z(self, cam, state, pose):
        """depth of the TCP (between the jaw tips) in the camera: head from the camera pose, wrist from the CAD mount"""
        q = self.q(state)
        p = self.K.link(f'{SIDE}_tcp', q)[:3, 3]
        C = self.wrist_cam(state) if cam == 'wrist' else np.asarray(pose, float)
        return float((np.linalg.inv(C) @ np.r_[p, 1.0])[2])

    def wrist_depth(self, state, K, size):
        key = (tuple(np.round(np.asarray(K, float).ravel(), 4)), tuple(size))
        if key not in self.table:
            self.table[key] = self._wrist_table(np.asarray(K, float), size)
        i = int(np.argmin(np.abs(GRID - float(state[6]))))
        return self.table[key][i].astype(np.float64)

    def _wrist_table(self, K, size):
        import hashlib
        h = hashlib.md5(open(self.urdf, 'rb').read() + K.tobytes() + str(size).encode() + GRID.tobytes() +
                        str((WRIST_SPACING, LENS)).encode()).hexdigest()[:12]
        path = os.path.join(CACHE, f'wrist_table_{h}.npy')
        if os.path.exists(path):
            return np.load(path)
        print('gripper_mask: building the wrist camera table (once) ...', flush=True)
        dense = self._sample(WRIST_SPACING)
        out = np.empty((len(GRID), size[1], size[0]), np.float16)
        for k, a in enumerate(GRID):
            q = {g: float(a) for g in GRIP_J}
            C = self.K.link(f'{SIDE}_wrist_camera_optical', q); C[:3, 3] += C[:3, :3] @ np.array([0.0, 0.0, LENS])
            inv = np.linalg.inv(C)
            P = []
            for ln, p in dense.items():
                M = inv @ self.K.link(ln, q)
                P.append(p @ M[:3, :3].T + M[:3, 3])
            g = project(np.concatenate(P), K, size)
            out[k] = np.where(np.isfinite(g), g, np.inf).astype(np.float16)
        os.makedirs(CACHE, exist_ok=True)
        np.save(path, out)
        return out


def project(c, K, size):
    """points in the camera optical frame -> nearest depth per pixel (H, W), inf where none"""
    W_, H_ = size

    z = c[:, 2]
    ok = z > 0.005
    c, z = c[ok], z[ok]
    u = np.floor(K[0, 0] * c[:, 0] / z + K[0, 2]).astype(np.int64)
    v = np.floor(K[1, 1] * c[:, 1] / z + K[1, 2]).astype(np.int64)
    ok = (u >= 0) & (u < W_) & (v >= 0) & (v < H_)
    idx, zz = v[ok] * W_ + u[ok], z[ok]
    if idx.size == 0:                                  # gripper wholly outside the picture (2026-12-30: crashed a test)
        return np.full((H_, W_), np.inf)
    o = np.lexsort((zz, idx))                          # nearest per pixel (faster than minimum.at for big clouds)
    idx, zz = idx[o], zz[o]
    first = np.r_[True, idx[1:] != idx[:-1]]
    g = np.full(H_ * W_, np.inf); g[idx[first]] = zz[first]
    g = g.reshape(H_, W_)
    # fill single-pixel gaps between samples (nearest 3 x 3 minimum where the 3 x 3 has >= 5 hits)
    pad = np.pad(g, 1, constant_values=np.inf)
    win = np.stack([pad[dy:dy + H_, dx:dx + W_] for dy in range(3) for dx in range(3)])
    hits = np.isfinite(win).sum(0)
    g = np.where(np.isinf(g) & (hits >= 5), win.min(0), g)
    return g


def visible(gz, depth_mm, tol=VIS_TOL):
    """gripper pixels the camera sees: drawn there, and nothing measured clearly in front (no depth = trust the drawing)"""
    d = depth_mm.astype(np.float64) / 1000.0
    return np.isfinite(gz) & ((d <= 0) | (d >= gz - tol))
