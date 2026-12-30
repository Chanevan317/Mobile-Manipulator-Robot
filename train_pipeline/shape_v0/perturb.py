"""Sensor imperfections + policy inputs for the shape-only test. Used the same way when converting and when testing.

    P = Perturb(rng)                            # once per episode: how bad the depth / segmentation is this time
    m, d = P.head(mask, depth_mm)               # every frame: noisy depth (uint16 mm) + corrupted mask (0 / 128 / 255)
    m, d = P.wrist(mask, depth_mm)
    img = encode_image(m, d, 'head')            # 3-channel uint8 picture for ACT / Diffusion (no colour anywhere)
    pc = cloud(...)                             # labelled point cloud for DP3 / PocketDP3

Depth noise: train_pipeline/depth_noise.py (Gemini 2 head, Gemini 305 wrist), pixel sizes halved for our 320-wide
pictures; the wrist's 'no texture -> no depth' patches are drawn at random (there is no colour picture here).
Mask errors (what a real detector + segmenter does), per episode then per frame:
    grow / shrink  -2..+2 px (both labels), shift +-2 px (+-1 px jitter per frame), ragged edges
    holes          30 % of frames lose a blob of 0-25 % of the target
    false blob     4 % of frames get a small extra 'target' blob somewhere else
    stale          3 % of frames repeat the previous mask (a slow segmenter)
    missed         1 % of frames label the target as 'other'
Image encoding (3 channels, uint8): 0 = mask; 1 = depth over the camera's working range; 2 = depth within +-12 cm of the
target's median depth (fine shape), 0 = no depth. Wrist picture: top 20 rows dropped (180 x 320 like the head).
"""
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import depth_noise as DN  # noqa: E402

RANGE = {'head': (0.15, 1.6), 'wrist': (0.04, 0.8)}
LOCAL = 0.12
WRIST_ROWS = 180
# point-cloud crop, world = robot base frame (covers every shelf height 0.70-0.95 + objects, not the floor)
CROP = dict(x=(0.22, 0.75), y=(-0.55, 0.12), z=(0.62, 1.30))


# levels with the gripper (gripper_v0 data): raw recordings keep target 255 / other 128; with_gripper() recodes them
LEVELS = dict(gripper=255, target=170, other=85)
_G = None


def _gripper():
    global _G
    if _G is None:
        import gripper_mask
        _G = gripper_mask.Gripper()
    return _G


def with_gripper(cam, mask, depth_mm, state, pose, K):
    """mask after Perturb (target 255 / other 128) -> gripper 255 / target 170 / other 85 / rest 0.
    The gripper is drawn from the joint readings (gripper_mask.py) and kept where the noisy depth does not hide it."""
    import gripper_mask
    _G = _gripper()
    H, W = mask.shape
    gz = _G.wrist_depth(state, K, (W, H)) if cam == 'wrist' else _G.depth(state, pose, K, (W, H))
    out = np.zeros_like(mask)
    out[mask == 128] = LEVELS['other']; out[mask == 255] = LEVELS['target']
    out[gripper_mask.visible(gz, depth_mm)] = LEVELS['gripper']
    return out


class Perturb:
    def __init__(self, rng, depth=True, mask=True):
        self.rng, self.on_depth, self.on_mask = rng, depth, mask
        ph = DN.episode_params(rng)
        ph['edge'] = max(1, (ph['edge'] + 1) // 2); ph['shadow'] = max(1, ph['shadow'] // 2)
        pw = DN.episode_params_g305(rng)
        pw['edge'] = max(1, (pw['edge'] + 1) // 2); pw['shadow'] = max(1, pw['shadow'] // 2)
        pw['patch'] = float(rng.uniform(0.0, 0.06))                 # stand-in for the bland-surface loss
        self.dp = {'head': ph, 'wrist': pw}
        self.mp = dict(grow=int(rng.integers(-2, 3)), shift=(int(rng.integers(-2, 3)), int(rng.integers(-2, 3))),
                       ragged=float(rng.uniform(0.0, 0.6)))
        self.prev = {}

    # ---------------------------------------------------------------- depth
    def _depth(self, d, cam):
        if not self.on_depth:
            return d
        if cam == 'head':
            return DN.apply(d, self.dp['head'], self.rng, None)
        p = self.dp['wrist']
        tex = self.rng.integers(60, 200, d.shape + (3,), dtype=np.uint8)   # textured everywhere: bland handled below
        out = DN.apply_g305(d, p, self.rng, tex)
        if p['patch'] > 0:
            H, W = d.shape
            blob = cv2.resize(self.rng.standard_normal((max(2, H // 20), max(2, W // 20))).astype(np.float32), (W, H),
                              interpolation=cv2.INTER_CUBIC)
            out[blob > np.quantile(blob, 1 - p['patch'])] = 0
        return out

    # ---------------------------------------------------------------- mask
    def _mask(self, m, cam):
        if not self.on_mask:
            return m
        rng, p = self.rng, self.mp
        if cam in self.prev and rng.random() < 0.03:
            return self.prev[cam]
        t = (m == 255).astype(np.uint8); o = (m == 128).astype(np.uint8)
        k = abs(p['grow'])
        if k:
            ker = np.ones((2 * k + 1,) * 2, np.uint8)
            t, o = ((cv2.dilate(t, ker), cv2.dilate(o, ker)) if p['grow'] > 0 else (cv2.erode(t, ker), cv2.erode(o, ker)))
        dx, dy = p['shift'][0] + int(rng.integers(-1, 2)), p['shift'][1] + int(rng.integers(-1, 2))
        M = np.float32([[1, 0, dx], [0, 1, dy]])
        H, W = m.shape
        t = cv2.warpAffine(t, M, (W, H), flags=cv2.INTER_NEAREST); o = cv2.warpAffine(o, M, (W, H), flags=cv2.INTER_NEAREST)
        if p['ragged'] > 0:
            n = cv2.resize(rng.standard_normal((max(2, H // 4), max(2, W // 4))).astype(np.float32), (W, H)) * p['ragged']
            t = ((cv2.GaussianBlur(t.astype(np.float32), (5, 5), 0) + 0.25 * n) > 0.5).astype(np.uint8)
            o = ((cv2.GaussianBlur(o.astype(np.float32), (5, 5), 0) + 0.25 * n) > 0.5).astype(np.uint8)
        if t.any() and rng.random() < 0.30:                                     # hole in the target
            ys, xs = np.nonzero(t)
            i = rng.integers(len(ys)); r = max(1, int(math.sqrt(len(ys) * rng.uniform(0, 0.25) / math.pi)))
            cv2.circle(t, (int(xs[i]), int(ys[i])), r, 0, -1)
        if rng.random() < 0.04:                                                 # false target blob
            cv2.circle(t, (int(rng.integers(W)), int(rng.integers(H))), int(rng.integers(2, 6)), 1, -1)
        if rng.random() < 0.01:                                                 # target missed (seen as 'other')
            o = np.maximum(o, t); t = np.zeros_like(t)
        out = np.zeros_like(m); out[o > 0] = 128; out[t > 0] = 255
        self.prev[cam] = out
        return out

    def head(self, mask, depth):
        return self._mask(mask, 'head'), self._depth(depth, 'head')

    def wrist(self, mask, depth):
        return self._mask(mask, 'wrist'), self._depth(depth, 'wrist')


def encode_image(mask, depth_mm, cam, target=255, tcp_z=None):
    """3-channel uint8 picture (H, W, 3): mask, depth over the working range, depth near the target.
    target = the target's mask level (255 in shape_v0 pictures, LEVELS['target'] with the gripper drawn in).
    tcp_z = depth of the gripper's TCP (between the jaw tips) in this camera: channel 1 then shows depth within
    +-12 cm of the jaws instead of over the whole working range, so channel 1 vs 2 says how far the target is from the jaws."""
    lo, hi = RANGE[cam]
    z = depth_mm.astype(np.float32) / 1000.0
    v = z > 0
    if tcp_z is None:
        g = np.where(v, 1 + 254 * np.clip((z - lo) / (hi - lo), 0, 1), 0)
    else:
        g = np.where(v, 1 + 254 * np.clip((z - tcp_z + LOCAL) / (2 * LOCAL), 0, 1), 0)
    t = (mask == target) & v
    ref = float(np.median(z[t])) if t.sum() >= 5 else (float(np.median(z[v])) if v.any() else 0.5)
    l = np.where(v, 1 + 254 * np.clip((z - ref + LOCAL) / (2 * LOCAL), 0, 1), 0)
    img = np.stack([mask, g, l], -1).astype(np.uint8)
    if cam == 'wrist' and img.shape[0] > WRIST_ROWS:                # same size as the head picture (Diffusion needs it):
        img = img[img.shape[0] - WRIST_ROWS:]                       # drop the top rows (far away; the jaws are at the bottom)
    return img


def encode(cam, mask, depth_mm, state, pose, K, gripper=False, tcp=False):
    """picture for one camera with the chosen extras (convert and policy server call this the same way).
    mask = after Perturb (target 255 / other 128). gripper: draw the gripper in (levels 255 / 170 / 85). tcp: channel 1
    around the jaws."""
    if gripper:
        mask = with_gripper(cam, mask, depth_mm, state, pose, K)
    tz = _gripper().tcp_z(cam, state, pose) if tcp else None
    return encode_image(mask, depth_mm, cam, target=LEVELS['target'] if gripper else 255, tcp_z=tz)


def backproject(mask, depth_mm, K, pose, tag):
    """depth pixels -> world points (n, 6): x y z, is_target, is_other, from_wrist"""
    z = depth_mm.astype(np.float32) / 1000.0
    v, u = np.nonzero(z > 0)
    if len(u) == 0:
        return np.zeros((0, 6), np.float32)
    zz = z[v, u]
    x = (u + 0.5 - K[0, 2]) / K[0, 0] * zz; y = (v + 0.5 - K[1, 2]) / K[1, 1] * zz
    P = (pose[:3, :3] @ np.stack([x, y, zz]) + pose[:3, 3:4]).T
    m = mask[v, u]
    lab = np.stack([(m == 255), (m == 128), np.full(len(m), tag)], 1).astype(np.float32)
    return np.concatenate([P.astype(np.float32), lab], 1)


def crop(c):
    k = ((c[:, 0] > CROP['x'][0]) & (c[:, 0] < CROP['x'][1]) & (c[:, 1] > CROP['y'][0]) & (c[:, 1] < CROP['y'][1])
         & (c[:, 2] > CROP['z'][0]) & (c[:, 2] < CROP['z'][1]))
    return c[k]


def fps(pts, n, rng):
    """farthest point sampling (numpy, from a random start); pads by repeating when there are fewer than n"""
    m = len(pts)
    if m == 0:
        return np.zeros((n, pts.shape[1] if pts.ndim == 2 else 6), np.float32)
    if m <= n:
        return pts[np.concatenate([np.arange(m), rng.integers(0, m, n - m)])]
    if m > 8 * n:                                                               # random pre-sample (speed)
        pts = pts[rng.choice(m, 8 * n, replace=False)]; m = len(pts)
    xyz = pts[:, :3]; idx = np.empty(n, np.int64); idx[0] = rng.integers(m)
    d = np.full(m, np.inf, np.float32)
    for i in range(1, n):
        d = np.minimum(d, ((xyz - xyz[idx[i - 1]]) ** 2).sum(1)); idx[i] = int(np.argmax(d))
    return pts[idx]


def cloud(head_mask, head_depth, head_K, head_pose, wrist_mask, wrist_depth, wrist_K, wrist_pose, rng, n=1024, n_target=256):
    """fused head + wrist cloud in the robot frame, cropped, (n, 6); up to n_target points kept for the target"""
    c = np.concatenate([backproject(head_mask, head_depth, head_K, head_pose, 0.0),
                        backproject(wrist_mask, wrist_depth, wrist_K, wrist_pose, 1.0)])
    c = crop(c)
    tgt, rest = c[c[:, 3] > 0.5], c[c[:, 3] <= 0.5]
    kt = min(len(tgt), n_target)
    a = fps(tgt, kt, rng) if kt else np.zeros((0, 6), np.float32)
    b = fps(rest, n - kt, rng)
    return np.concatenate([a, b]).astype(np.float32)
