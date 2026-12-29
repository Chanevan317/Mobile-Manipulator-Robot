"""GPU farthest-point sampling for the labelled clouds (convert.py zarr + the DP3 / PocketDP3 test server).

fps_batch(targets, others, n, n_target, dev, rng): per frame, up to n_target points from the target part (FPS) and the
rest from everything else (FPS), concatenated -> (B, n, 6). Pre-samples big parts at random to 8 n points first.
"""
import numpy as np
import torch


def _fps(clouds, k_list, dev, rng):
    """FPS of each (Ni, 6) array to k_list[i] points (k may differ per cloud); returns a list of arrays"""
    B = len(clouds)
    K = max(max(k_list), 1)
    pre = []
    for c, k in zip(clouds, k_list):
        lim = max(8 * k, 1)
        pre.append(c[rng.choice(len(c), lim, replace=False)] if len(c) > lim else c)
    M = max(max(len(c) for c in pre), 1)
    X = torch.zeros(B, M, 6, device=dev); valid = torch.zeros(B, M, dtype=torch.bool, device=dev)
    for i, c in enumerate(pre):
        if len(c):
            X[i, :len(c)] = torch.as_tensor(c, device=dev); valid[i, :len(c)] = True
    xyz = X[..., :3]
    dist = torch.full((B, M), 1e10, device=dev); dist[~valid] = -1
    far = torch.zeros(B, dtype=torch.long, device=dev)
    sel = torch.zeros(B, K, dtype=torch.long, device=dev)
    ar = torch.arange(B, device=dev)
    for j in range(K):
        sel[:, j] = far
        d = ((xyz - xyz[ar, far][:, None]) ** 2).sum(-1)
        dist = torch.where(valid, torch.minimum(dist, d), dist)
        far = torch.argmax(dist, 1)
    out = X[ar[:, None], sel].cpu().numpy()
    res = []
    for i, (c, k) in enumerate(zip(pre, k_list)):
        if k == 0:
            res.append(np.zeros((0, 6), np.float32))
        elif len(c) == 0:
            res.append(np.zeros((k, 6), np.float32))
        elif len(c) < k:                                                  # fewer points than wanted: repeat at random
            res.append(c[np.concatenate([np.arange(len(c)), rng.integers(0, len(c), k - len(c))])].astype(np.float32))
        else:
            res.append(out[i, :k])
    return res


def fps_batch(targets, others, n, n_target, dev, rng, chunk=256):
    outs = []
    for s in range(0, len(targets), chunk):
        T, O = targets[s:s + chunk], others[s:s + chunk]
        kt = [min(len(t), n_target) for t in T]
        a = _fps(T, kt, dev, rng)
        b = _fps(O, [n - k for k in kt], dev, rng)
        outs.append(np.stack([np.concatenate([x, y]) for x, y in zip(a, b)]).astype(np.float32))
    return np.concatenate(outs)
