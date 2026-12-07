"""Scene-camera depth -> point cloud in the robot's base frame, cropped + down-sampled (policy comparison 2026-12-04).
Shared by the zarr converter (training) and the PocketDP3 policy server (eval), so both see the same clouds.

    pts = cloud(depth_mm, rgb, K, T_world_cam, base0)        # (N, 6) x y z r g b, base frame, inside CROP
    pc = sample(pts, 1024)                                   # farthest-point sampling (numpy, or torch if given device)

base0 = (x, y, yaw) of the robot base in the world (the episode attribute 'base0'). Base frame: x forward, y left, z up
from the floor. CROP: the shelf board the milk stands on and the space the hand works in (board 1 top at z 0.667: the
board itself is cut away so the product and the hand stand out; the board above (z 1.07) too).
"""
import numpy as np

CROP = dict(x=(0.10, 0.72), y=(-0.12, 0.40), z=(0.675, 1.00))
# robot put up to +-5 cm / +-5 deg from its spot (run_base.sh): the milk moves ~10 cm more in the base frame. Bottom 23 mm
# above the board (not 8): with real-camera depth noise (depth_noise.py) the board's pixels scatter up to ~15 mm and
# filled the old crop with board points
CROP_WIDE = dict(x=(0.05, 0.80), y=(-0.20, 0.46), z=(0.69, 1.00))
PRE = 4096                                 # random pre-sample before farthest-point sampling
STRIDE = 2                                 # use every 2nd pixel (320 x 180 of the 640 x 360 depth): plenty before FPS


def cloud(depth_mm, rgb, K, T_world_cam, base0, crop=CROP, stride=STRIDE):
    d = np.asarray(depth_mm)[::stride, ::stride].astype(np.float32) / 1000.0
    H, W = d.shape
    v, u = np.mgrid[0:H, 0:W]
    u = u * stride; v = v * stride
    ok = d > 0
    z = d[ok]; x = (u[ok] - K[0][2]) * z / K[0][0]; y = (v[ok] - K[1][2]) * z / K[1][1]
    pc = np.stack([x, y, z, np.ones_like(z)], 1) @ np.asarray(T_world_cam, np.float64).reshape(4, 4).T
    bx, by, yaw = base0
    c, s = np.cos(-yaw), np.sin(-yaw)
    dx, dy = pc[:, 0] - bx, pc[:, 1] - by
    P = np.stack([c * dx - s * dy, s * dx + c * dy, pc[:, 2]], 1)
    col = (np.asarray(rgb)[::stride, ::stride][ok].astype(np.float32) / 255.0) if rgb is not None else np.zeros_like(P)
    m = np.ones(len(P), bool)
    for k, i in (('x', 0), ('y', 1), ('z', 2)):
        m &= (P[:, i] > crop[k][0]) & (P[:, i] < crop[k][1])
    return np.concatenate([P[m], col[m]], 1).astype(np.float32)


def sample(pts, n=1024, rng=None, torch_device=None):
    """Farthest-point sampling to exactly n points (pads by repeating when fewer)."""
    if len(pts) == 0:
        return np.zeros((n, pts.shape[1] if pts.ndim == 2 else 6), np.float32)
    if len(pts) <= n:
        idx = np.concatenate([np.arange(len(pts)), np.random.default_rng(0).integers(0, len(pts), n - len(pts))])
        return pts[idx]
    if torch_device is not None:
        import torch
        X = torch.as_tensor(pts[:, :3], device=torch_device)
        N = len(X); sel = torch.zeros(n, dtype=torch.long, device=torch_device)
        dist = torch.full((N,), 1e10, device=torch_device); far = 0
        for i in range(n):
            sel[i] = far
            dist = torch.minimum(dist, ((X - X[far]) ** 2).sum(1)); far = int(torch.argmax(dist))
        return pts[sel.cpu().numpy()]
    X = pts[:, :3]; sel = np.zeros(n, np.int64); dist = np.full(len(X), 1e10); far = 0
    for i in range(n):
        sel[i] = far
        dist = np.minimum(dist, ((X - X[far]) ** 2).sum(1)); far = int(np.argmax(dist))
    return pts[sel]


def fps_batch(clouds, n, dev):
    """Farthest-point sampling of a list of (Ni, 6) arrays to n points each, all at once on the GPU."""
    import torch
    B = len(clouds); M = max(max(len(c) for c in clouds), 1)
    X = torch.zeros(B, M, 6, device=dev); valid = torch.zeros(B, M, dtype=torch.bool, device=dev)
    for i, c in enumerate(clouds):
        if len(c):
            X[i, :len(c)] = torch.as_tensor(c, device=dev); valid[i, :len(c)] = True
    xyz = X[..., :3]
    dist = torch.full((B, M), 1e10, device=dev); dist[~valid] = -1
    far = torch.zeros(B, dtype=torch.long, device=dev)
    sel = torch.zeros(B, n, dtype=torch.long, device=dev)
    ar = torch.arange(B, device=dev)
    for k in range(n):
        sel[:, k] = far
        d = ((xyz - xyz[ar, far][:, None]) ** 2).sum(-1)
        dist = torch.where(valid, torch.minimum(dist, d), dist)
        far = torch.argmax(dist, 1)
    out = X[ar[:, None], sel].cpu().numpy()
    for i, c in enumerate(clouds):                                        # fewer points than n: FPS repeats the last
        if len(c) == 0:
            out[i] = 0
    return out


