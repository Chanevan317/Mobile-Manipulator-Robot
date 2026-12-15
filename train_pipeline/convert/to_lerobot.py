"""Raw HDF5 episodes -> a LeRobotDataset (v3, AV1 videos). Step 3 of the pipeline.

    conda activate lerobot_env            # LeRobot 0.6.1 (~/lerobot); NOT the Isaac env
    python train_pipeline/convert/to_lerobot.py --raw pick_tote_v1
    ... --out NAME          dataset folder name in data/lerobot/ (default: the raw folder's name)
    ... --kind pick|place   only that task (default: all episodes, each with its own instruction)
    ... --max_episodes N    quick test
    ... --push_to_hub --repo_id <hf user>/<name>
    ... --depth             also the scene camera's depth as a grey picture (common.depth_to_rgb) -> observation.images.scene_depth
    ... --from_handover     each episode from its handover_frame on (record_sim --lift_out: the IK -> policy handover)
    ... --pointcloud        also the scene as a point cloud -> observation.pointcloud (1024 x 6: x y z in the robot base
                            frame + r g b; compare_v0/pointcloud.py, crop CROP_WIDE; farthest-point sampled on the GPU)
    ... --depth_noise       real-camera depth noise (depth_noise.py, new noise every frame) on the depth picture and the
                            point cloud; the raw recording stays clean
    ... --wrist_pointcloud  also the WRIST camera's depth (Gemini 305 recordings, MM_WRIST_CAM=g305) as a second cloud ->
                            observation.wrist_pointcloud (--wrist_points x 6, same base frame + crop; with --depth_noise:
                            depth_noise.apply_g305, passive stereo)
    ... --cameras wrist     only these pictures (default: all; e.g. the point-cloud ACT needs only the wrist)

Reads train_pipeline/data/raw/<raw>/episode_*.h5 (record/record_sim.py), writes train_pipeline/data/lerobot/<out>/.
Features: observation.state / action (7, names in common.JOINT_NAMES), observation.images.scene / .wrist (video),
one language instruction per episode ('task'). Failed episodes (success=False, kept with --keep_failed) are skipped.
Refuses to mix action sources (planner vs leader), frame rates or sim wrist cameras (MM_WRIST_CAM) in one dataset.
"""
import argparse, io, sys
from pathlib import Path

import h5py
import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import common as C                                                       # noqa: E402
PC_KEY = 'observation.pointcloud'
WPC_KEY = 'observation.wrist_pointcloud'


def decode(b):
    return np.asarray(Image.open(io.BytesIO(b.tobytes())).convert('RGB'))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--raw', required=True, help='folder name in data/raw/ (or a path)')
    ap.add_argument('--out', default=None)
    ap.add_argument('--kind', choices=('pick', 'place'), default=None)
    ap.add_argument('--max_episodes', type=int, default=None)
    ap.add_argument('--repo_id', default=None, help='default local/<out>')
    ap.add_argument('--push_to_hub', action='store_true')
    ap.add_argument('--depth', action='store_true')
    ap.add_argument('--encoder_threads', type=int, default=None)
    ap.add_argument('--episodes', default=None, help='a slice of the episode list, e.g. 0:50 (parallel conversion; merge with '
                    'lerobot.datasets.aggregate)')
    ap.add_argument('--from_handover', action='store_true')
    ap.add_argument('--pointcloud', action='store_true')
    ap.add_argument('--depth_noise', action='store_true')
    ap.add_argument('--noise_seed', type=int, default=7)
    ap.add_argument('--points', type=int, default=1024)
    ap.add_argument('--wrist_pointcloud', action='store_true')
    ap.add_argument('--wrist_points', type=int, default=512)
    ap.add_argument('--cameras', default=None, help='comma-separated short names (scene, wrist); default all')
    args = ap.parse_args()

    cams = {k: v for k, v in C.CAMERAS.items() if not args.cameras or k.split('.')[-1] in args.cameras.split(',')}
    raw = Path(args.raw) if Path(args.raw).is_dir() else C.RAW_DIR / args.raw
    files = sorted(raw.glob('episode_*.h5'))
    if not files:
        sys.exit(f'no episode_*.h5 in {raw}')
    out = C.LEROBOT_DIR / (args.out or raw.name)
    repo_id = args.repo_id or f'local/{out.name}'
    if args.push_to_hub and repo_id.startswith('local/'):
        sys.exit('--push_to_hub needs --repo_id <your Hugging Face user>/<name>')
    if out.exists() and any(out.iterdir()):
        sys.exit(f'{out} exists and is not empty: delete it or pass another --out (LeRobotDataset.create needs a new folder)')
    if out.exists():
        out.rmdir()

    use, sources, fpss, wcams, shapes = [], set(), set(), set(), {}
    for p in files:
        with h5py.File(p, 'r') as f:
            a = f.attrs
            if not a.get('success', True):
                continue
            if args.kind and a.get('kind') != args.kind:
                continue
            if list(a['joint_names']) != C.JOINT_NAMES:
                sys.exit(f'{p.name}: joint names {list(a["joint_names"])} differ from common.JOINT_NAMES')
            sources.add(str(a['action_source'])); fpss.add(int(a['fps']))
            wcams.add(str(a.get('wrist_camera', 'ov2710')))     # recordings before 2026-12-15 = the OV2710 fisheye
            for key in cams:
                shapes.setdefault(key, decode(f[key][0]).shape)
            if args.wrist_pointcloud and not all(k in f for k in ('observation.depth.wrist', 'observation.wrist_cam_pose')):
                sys.exit(f'{p.name}: no wrist depth (record with MM_WRIST_CAM=g305 and --depth)')
            if args.pointcloud and not all(k in f for k in ('observation.depth.scene', 'observation.scene_cam_pose')):
                sys.exit(f'{p.name}: no depth / camera pose (record with --depth)')
            if args.depth:
                if 'observation.depth.scene' not in f:
                    sys.exit(f'{p.name}: no depth (record with --depth)')
                shapes.setdefault(C.DEPTH_KEY, f['observation.depth.scene'].shape[1:] + (3,))
            if args.from_handover and int(a.get('handover_frame', -1)) < 0:
                continue
            use.append(p)
    if args.max_episodes:
        use = use[:args.max_episodes]
    if args.episodes:
        a0, a1 = (int(v) if v else None for v in args.episodes.split(':'))
        use = use[a0:a1]
    if not use:
        sys.exit('no episodes to convert (all failed, or none of that --kind)')
    if len(sources) > 1:
        sys.exit(f'{raw} mixes action sources {sorted(sources)}: convert them into separate datasets')
    if len(fpss) > 1:
        sys.exit(f'{raw} mixes frame rates {sorted(fpss)}')
    if len(wcams) > 1:
        sys.exit(f'{raw} mixes wrist cameras {sorted(wcams)} (cameras.WRIST_MODEL): convert them into separate datasets')
    fps = fpss.pop()
    print(f'{len(use)} of {len(files)} episode(s), {fps} fps, action source {sources.pop()}, cameras '
          + ', '.join(f'{k.split(".")[-1]} {s[1]}x{s[0]}' for k, s in shapes.items()))
    print(f'writing {out}  (repo_id {repo_id})')

    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    features = {
        'observation.state': {'dtype': 'float32', 'shape': (len(C.JOINT_NAMES),), 'names': C.JOINT_NAMES},
        'action': {'dtype': 'float32', 'shape': (len(C.JOINT_NAMES),), 'names': C.JOINT_NAMES},
    }
    for key, shp in shapes.items():
        features[key] = {'dtype': 'video', 'shape': shp, 'names': ['height', 'width', 'channel']}
    if args.pointcloud or args.wrist_pointcloud:
        import torch
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'compare_v0'))
        import pointcloud as PC
        if args.pointcloud:
            features[PC_KEY] = {'dtype': 'float32', 'shape': (args.points, 6), 'names': None}
        if args.wrist_pointcloud:
            features[WPC_KEY] = {'dtype': 'float32', 'shape': (args.wrist_points, 6), 'names': None}
        dev = 'cuda' if torch.cuda.is_available() else 'cpu'; prng = np.random.default_rng(0)
    ds = LeRobotDataset.create(repo_id=repo_id, root=out, fps=fps, features=features, robot_type=C.ROBOT_TYPE,
                               streaming_encoding=True, encoder_threads=args.encoder_threads)   # encode while adding frames
    frames = 0
    for i, p in enumerate(use):
        with h5py.File(p, 'r') as f:
            task = str(f.attrs['task'])
            st, ac = f['observation.state'][:], f['action'][:]
            t0 = int(f.attrs['handover_frame']) if args.from_handover else 0
            n = len(st)
            for key in cams:
                if len(f[key]) != n:
                    sys.exit(f'{p.name}: {key} has {len(f[key])} frames, state {n}')
            print(f'[{i + 1}/{len(use)}] {p.name}: frames {t0}..{n - 1}, "{task}"', flush=True)
            dep = f['observation.depth.scene'] if args.depth else None
            noisy = None
            if args.depth_noise and (args.depth or args.pointcloud):   # noisy depth for this episode, every frame
                import depth_noise as DN
                nrng = np.random.default_rng([args.noise_seed, i]); npar = DN.episode_params(nrng)
                dd0 = f['observation.depth.scene']
                noisy = [DN.apply(dd0[t], npar, nrng, decode(f['observation.images.scene'][t])) for t in range(t0, n)]
            pcs = None
            if args.pointcloud:                         # clouds of the whole episode at once (GPU farthest-point sampling)
                K, b0, cp, dd = f.attrs['scene_K'], f.attrs['base0'], f['observation.scene_cam_pose'], f['observation.depth.scene']
                clouds = []
                for t in range(t0, n):
                    c = PC.cloud(dd[t] if noisy is None else noisy[t - t0], decode(f['observation.images.scene'][t]), K, cp[t], b0,
                                 crop=PC.CROP_WIDE)
                    clouds.append(c[prng.choice(len(c), PC.PRE, replace=False)] if len(c) > PC.PRE else c)
                pcs = np.concatenate([PC.fps_batch(clouds[k:k + 256], args.points, dev) for k in range(0, len(clouds), 256)])
            wpcs = None
            if args.wrist_pointcloud:
                import depth_noise as DN
                wK, wcp, wd, b0 = f.attrs['wrist_K'], f['observation.wrist_cam_pose'], f['observation.depth.wrist'], f.attrs['base0']
                wrng = np.random.default_rng([args.noise_seed, i, 1]); wpar = DN.episode_params_g305(wrng)
                clouds = []
                for t in range(t0, n):
                    rgb = decode(f['observation.images.wrist'][t])
                    dm = DN.apply_g305(wd[t], wpar, wrng, rgb) if args.depth_noise else wd[t]
                    c = PC.cloud(dm, rgb, wK, wcp[t], b0, crop=PC.CROP_WIDE)
                    clouds.append(c[prng.choice(len(c), PC.PRE, replace=False)] if len(c) > PC.PRE else c)
                wpcs = np.concatenate([PC.fps_batch(clouds[k:k + 256], args.wrist_points, dev) for k in range(0, len(clouds), 256)])
            for t in range(t0, n):
                fr = {'observation.state': st[t].astype(np.float32), 'action': ac[t].astype(np.float32), 'task': task}
                for key in cams:
                    fr[key] = decode(f[key][t])
                if pcs is not None:
                    fr[PC_KEY] = pcs[t - t0].astype(np.float32)
                if wpcs is not None:
                    fr[WPC_KEY] = wpcs[t - t0].astype(np.float32)
                if dep is not None:
                    fr[C.DEPTH_KEY] = C.depth_to_rgb(dep[t] if noisy is None else noisy[t - t0])
                ds.add_frame(fr)
            frames += n - t0
        ds.save_episode()
    ds.finalize()                       # writes the parquet footers: without it the dataset is invalid (LeRobot >= 0.4)
    if args.push_to_hub:
        ds.push_to_hub()
    print(f'done: {len(use)} episodes, {frames} frames ({frames / fps / 60:.1f} min) in {out}')


if __name__ == '__main__':
    main()
