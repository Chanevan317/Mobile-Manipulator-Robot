"""Raw shape_v0 episodes -> training data, with depth noise + mask errors (perturb.py, seeded per episode).

    conda activate lerobot_env
    python train_pipeline/shape_v0/convert.py lerobot --raw shape_v0 --out train_pipeline/data/lerobot/shape_v0
    conda activate pocketdp3
    python train_pipeline/shape_v0/convert.py zarr --raw shape_v0 --out train_pipeline/data/pc/shape_v0.zarr

lerobot: observation.images.head / .wrist (both 180 x 320 x 3) = perturb.encode_image (mask, depth, depth
         near the target), stored as PNG images (no lossy video: the mask levels must stay exact); observation.state (8),
         action (8).
zarr:    DP3's RobotDataset layout: data/point_cloud (T, 1024, 6: x y z, is_target, is_other, from_wrist; robot frame,
         perturb.CROP), data/state (T, 8), data/action (T, 8), meta/episode_ends.
Both use the same noise (seed [7, episode index]), so the two policy families see equally bad sensors.
"""
import argparse
import os
import sys
import time
from pathlib import Path

import h5py
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
sys.path.insert(0, str(HERE))
import perturb as PT  # noqa: E402

NAMES = ['shoulder_pitch', 'shoulder_roll', 'elbow_pitch', 'forearm_roll', 'wrist_pitch', 'wrist_pan', 'gripper', 'lift']


def episodes(raws):
    """successful episodes of one or more raw folders (comma-separated names or paths)"""
    fs = []
    for raw in raws.split(','):
        fs += _episodes(raw)
    return fs


def _episodes(raw):
    raw = Path(raw) if Path(raw).is_dir() else REPO / 'train_pipeline' / 'data' / 'raw' / raw
    fs = []
    for p in sorted(raw.glob('episode_*.h5')):
        with h5py.File(p, 'r') as f:
            if f.attrs.get('success', False):
                fs.append(p)
    return fs


def frames(f, P):
    """yield (t, head_mask, head_depth, wrist_mask, wrist_depth) with noise"""
    for t in range(len(f['state'])):
        hm, hd = P.head(f['head_mask'][t], f['head_depth'][t])
        wm, wd = P.wrist(f['wrist_mask'][t], f['wrist_depth'][t])
        yield t, hm, hd, wm, wd


def to_lerobot(args):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    files = episodes(args.raw)[:args.max_episodes or None]
    out = Path(args.out)
    if out.exists() and any(out.iterdir()):
        sys.exit(f'{out} exists: delete it first')
    with h5py.File(files[0], 'r') as f:
        hs, ws = f['head_mask'].shape[1:], f['wrist_mask'].shape[1:]
        fps = int(f.attrs['fps'])
    feats = {'observation.state': {'dtype': 'float32', 'shape': (8,), 'names': NAMES},
             'action': {'dtype': 'float32', 'shape': (8,), 'names': NAMES},
             'observation.images.head': {'dtype': 'image', 'shape': (*hs, 3), 'names': ['height', 'width', 'channel']},
             'observation.images.wrist': {'dtype': 'image', 'shape': (min(ws[0], PT.WRIST_ROWS), ws[1], 3), 'names': ['height', 'width', 'channel']}}
    ds = LeRobotDataset.create(repo_id=f'local/{out.name}', root=out, fps=fps, features=feats, robot_type='mini_right_arm',
                               use_videos=False, image_writer_threads=8)
    t0 = time.time()
    for i, p in enumerate(files):
        P = PT.Perturb(np.random.default_rng([7, i]), depth=not args.clean, mask=not args.clean)
        with h5py.File(p, 'r') as f:
            st, ac = f['state'][:], f['action'][:]
            for t, hm, hd, wm, wd in frames(f, P):
                ex = dict(gripper=args.gripper, tcp=args.tcp)
                ds.add_frame({'observation.state': st[t], 'action': ac[t],
                              'observation.images.head': PT.encode('head', hm, hd, st[t], f['head_pose'][t], f.attrs['head_K'], **ex),
                              'observation.images.wrist': PT.encode('wrist', wm, wd, st[t], f['wrist_pose'][t], f.attrs['wrist_K'], **ex),
                              'task': 'pick the target and pull it out'})
        ds.save_episode()
        print(f'[{i + 1}/{len(files)}] {p.name} {len(st)} frames ({time.time() - t0:.0f} s)', flush=True)
    ds.finalize()
    import json
    json.dump(dict(gripper=args.gripper, tcp=args.tcp, raw=args.raw), open(out / 'meta' / 'shape_encoding.json', 'w'))
    print('done ->', out)


def to_zarr(args):
    import torch
    import zarr
    sys.path.insert(0, str(HERE))
    from pcl import fps_batch
    files = episodes(args.raw)[:args.max_episodes or None]
    N = args.points
    out = Path(args.out); out.parent.mkdir(parents=True, exist_ok=True)
    root = zarr.group(str(out), overwrite=True); data = root.create_group('data')
    pc = data.create_dataset('point_cloud', shape=(0, N, 6), chunks=(100, N, 6), dtype='float32')
    st_ = data.create_dataset('state', shape=(0, 8), chunks=(1000, 8), dtype='float32')
    ac_ = data.create_dataset('action', shape=(0, 8), chunks=(1000, 8), dtype='float32')
    ends, total, t0 = [], 0, time.time()
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'
    for i, p in enumerate(files):
        rng = np.random.default_rng([7, i])
        P = PT.Perturb(rng, depth=not args.clean, mask=not args.clean)
        with h5py.File(p, 'r') as f:
            hK, wK = f.attrs['head_K'], f.attrs['wrist_K']
            raw_t, raw_o = [], []
            for t, hm, hd, wm, wd in frames(f, P):
                c = PT.crop(np.concatenate([PT.backproject(hm, hd, hK, f['head_pose'][t], 0.0),
                                            PT.backproject(wm, wd, wK, f['wrist_pose'][t], 1.0)]))
                raw_t.append(c[c[:, 3] > 0.5]); raw_o.append(c[c[:, 3] <= 0.5])
            pcs = fps_batch(raw_t, raw_o, N, args.n_target, dev, rng)
            pc.append(pcs); st_.append(f['state'][:].astype(np.float32)); ac_.append(f['action'][:].astype(np.float32))
            total += len(pcs); ends.append(total)
        print(f'[{i + 1}/{len(files)}] {p.name} {len(pcs)} frames, target pts mean {np.mean([min(len(a), args.n_target) for a in raw_t]):.0f}'
              f' ({time.time() - t0:.0f} s)', flush=True)
    root.create_group('meta').create_dataset('episode_ends', data=np.array(ends, np.int64))
    print(f'done: {len(ends)} episodes, {total} frames -> {out}')


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('format', choices=('lerobot', 'zarr'))
    ap.add_argument('--raw', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--max_episodes', type=int, default=0)
    ap.add_argument('--points', type=int, default=1024)
    ap.add_argument('--n_target', type=int, default=256)
    ap.add_argument('--gripper', action='store_true', help='draw the gripper into the masks (levels 255 / 170 / 85)')
    ap.add_argument('--tcp', action='store_true', help='picture channel 1 = depth within +-12 cm of the jaws (TCP)')
    ap.add_argument('--clean', action='store_true', help='no depth noise / mask errors (for checks)')
    a = ap.parse_args()
    (to_lerobot if a.format == 'lerobot' else to_zarr)(a)
