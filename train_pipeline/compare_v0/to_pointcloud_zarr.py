"""Raw HDF5 episodes (record_sim.py --lift_out --depth) -> a DP3 / PocketDP3 zarr (policy comparison, 2026-12-04).

    conda activate pocketdp3
    python train_pipeline/compare_v0/to_pointcloud_zarr.py --raw v0cmp_milk_dr --out data/pc/v0cmp_full.zarr
    ... --from_handover        each episode from its handover_frame (the IK -> policy handover) on
    ... --handover_out data/pc/v0cmp_handover.zarr   ALSO write the from-handover zarr in the same pass (clouds made once)
    ... --points 1024

zarr layout (DP3's RobotDataset): data/point_cloud (T, N, 6: x y z r g b, robot base frame, pointcloud.CROP), data/state
(T, 7), data/action (T, 7: the recorded joint command, common.JOINT_NAMES order), meta/episode_ends.
"""
import argparse, io, sys, time
from pathlib import Path

import h5py
import numpy as np
import torch
import zarr
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
import common as C                                                        # noqa: E402
import pointcloud as PC                                                   # noqa: E402

PRE = 4096                                                                # random pre-sample before FPS


def fps_batch(clouds, n, dev):
    """Farthest-point sampling of a list of (Ni, 6) arrays to n points each, all at once on the GPU."""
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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--raw', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--from_handover', action='store_true')
    ap.add_argument('--points', type=int, default=1024)
    ap.add_argument('--batch', type=int, default=256)
    ap.add_argument('--max_episodes', type=int, default=None)
    ap.add_argument('--handover_out', default=None)
    args = ap.parse_args()
    raw = Path(args.raw) if Path(args.raw).is_dir() else C.RAW_DIR / args.raw
    files = []
    for p in sorted(raw.glob('episode_*.h5')):
        with h5py.File(p, 'r') as f:
            if f.attrs.get('success', True) and (not args.from_handover or int(f.attrs.get('handover_frame', -1)) >= 0):
                files.append(p)
    files = files[:args.max_episodes] if args.max_episodes else files
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'
    rng = np.random.default_rng(0)
    N = args.points

    def open_zarr(path):
        path = Path(path); path.parent.mkdir(parents=True, exist_ok=True)
        root = zarr.group(str(path), overwrite=True)
        data = root.create_group('data')
        return dict(root=root, ends=[], total=0,
                    pc=data.create_dataset('point_cloud', shape=(0, N, 6), chunks=(100, N, 6), dtype='float32'),
                    st=data.create_dataset('state', shape=(0, 7), chunks=(1000, 7), dtype='float32'),
                    ac=data.create_dataset('action', shape=(0, 7), chunks=(1000, 7), dtype='float32'))

    def put(z, pcs, st, ac):
        z['pc'].append(pcs.astype(np.float32)); z['st'].append(st.astype(np.float32)); z['ac'].append(ac.astype(np.float32))
        z['total'] += len(st); z['ends'].append(z['total'])

    outs = [open_zarr(args.out)]
    hz = open_zarr(args.handover_out) if args.handover_out else None
    t_start = time.time()
    for i, p in enumerate(files):
        with h5py.File(p, 'r') as f:
            K = f.attrs['scene_K']; b0 = f.attrs['base0']
            t0 = int(f.attrs['handover_frame']) if args.from_handover else 0
            n = len(f['action'])
            clouds = []
            for t in range(t0, n):
                rgb = np.asarray(Image.open(io.BytesIO(f['observation.images.scene'][t].tobytes())).convert('RGB'))
                c = PC.cloud(f['observation.depth.scene'][t], rgb, K, f['observation.scene_cam_pose'][t], b0)
                if len(c) > PRE:
                    c = c[rng.choice(len(c), PRE, replace=False)]
                clouds.append(c)
            pcs = np.concatenate([fps_batch(clouds[k:k + args.batch], N, dev) for k in range(0, len(clouds), args.batch)])
            st, ac = f['observation.state'][t0:n], f['action'][t0:n]
            put(outs[0], pcs, st, ac)
            h = int(f.attrs.get('handover_frame', -1))
            if hz is not None and h >= t0:
                put(hz, pcs[h - t0:], st[h - t0:], ac[h - t0:])
        print(f'[{i + 1}/{len(files)}] {p.name}: {n - t0} frames, mean {np.mean([len(c) for c in clouds]):.0f} pts in the crop '
              f'({time.time() - t_start:.0f} s)', flush=True)
    for z, path in ((outs[0], args.out), (hz, args.handover_out)):
        if z is not None:
            z['root'].create_group('meta').create_dataset('episode_ends', data=np.array(z['ends'], np.int64))
            print(f'done: {len(z["ends"])} episodes, {z["total"]} frames -> {path}')


if __name__ == '__main__':
    main()
