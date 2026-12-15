"""Check a REAL dataset (record_real.py) before training: finds episodes that would teach the policy something wrong.
Run in lerobot_env; no robot needed.

    python train_pipeline/follower/check_dataset.py --dataset real_pick_place_v1 [--no_video]

Per episode it looks for:
    BAD (drop it)       shorter than --min_s; a jump in the commands (action) the speed limit should have stopped;
                        a camera that froze (the same picture for > 0.5 s) or lost frames
    CHECK (look at it)  hit the time limit (--max_s: maybe unfinished); the arm stuck behind its command for > 1 s
                        (blocked or too weak); a jump in the measured joints (a bad servo read); a joint held at its
                        limit for > 1 s; no grasp seen (the jaws were never held open by an object); a start pose far
                        from the others; a picture much darker / brighter than the rest (light changed); the arm
                        standing still > 3 s at the start or the end (trim habit: start moving soon after SPACE)
At the end: a summary, and the command that writes a copy WITHOUT the BAD episodes (the dataset itself is not changed).
Exit code 1 if any episode is BAD.
"""
import argparse, json, math, os, sys
from pathlib import Path
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import follower_arm as FA                                                 # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--dataset', required=True, help='folder name in train_pipeline/data/lerobot/ (or a path)')
ap.add_argument('--min_s', type=float, default=3.0)
ap.add_argument('--max_s', type=float, default=30.0, help="record_real.py's --max_s")
ap.add_argument('--max_speed', type=float, default=60.0, help="record_real.py's --max_speed (deg/s)")
ap.add_argument('--no_video', action='store_true', help='skip the camera checks (fast)')
ap.add_argument('--verbose', action='store_true', help='list every episode, also the good ones')
args = ap.parse_args()

root = Path(args.dataset) if os.sep in args.dataset else Path(HERE).parent / 'data' / 'lerobot' / args.dataset
if not (root / 'meta' / 'info.json').exists():
    sys.exit(f'no dataset at {root}')
info = json.load(open(root / 'meta' / 'info.json'))
fps = info['fps']
names = info['features']['action']['names']
cams = [k for k, v in info['features'].items() if v.get('dtype') == 'video']
LIMS = {n: lim for _, _, n, lim in FA.JOINTS}
ARM = [i for i, n in enumerate(names) if LIMS.get(n) is not None]
GRIP = names.index('gripper.pos') if 'gripper.pos' in names else None

import pandas as pd                                                       # noqa: E402
df = pd.concat(pd.read_parquet(f) for f in sorted((root / 'data').rglob('*.parquet')))
df = df.sort_values(['episode_index', 'frame_index'])
eps = {int(e): g for e, g in df.groupby('episode_index')}
meta = pd.concat(pd.read_parquet(f) for f in sorted((root / 'meta' / 'episodes').rglob('*.parquet')))
meta = meta.set_index('episode_index')

print(f'{root.name}: {len(eps)} episodes, {len(df)} frames ({len(df) / fps / 60:.1f} min) at {fps} fps, '
      f'robot {info.get("robot_type")}, cameras {[c.split(".")[-1] for c in cams]}')
problems = {e: [] for e in eps}                                           # (level, text)


def runs(mask):
    """Longest run of True (frames)."""
    best = cur = 0
    for m in mask:
        cur = cur + 1 if m else 0; best = max(best, cur)
    return best


# ------------------------------------------------------------------------------------------------ joints
deg = 180 / math.pi
step_lim = args.max_speed / fps * 1.5                                    # deg per frame, with margin
grip_step = 0.10 / fps * 1.5 * 1000                                      # mm per frame (real_common.GRIP_SPEED)
firsts = {}
for e, g in eps.items():
    S = np.stack(g['observation.state'].to_numpy()); A = np.stack(g['action'].to_numpy()); n = len(A)
    firsts[e] = S[0]
    P = problems[e]
    if n < args.min_s * fps:
        P.append(('BAD', f'only {n / fps:.1f} s'))
    if n >= (args.max_s - 0.2) * fps:
        P.append(('CHECK', f'hit the {args.max_s:.0f} s limit: finished?'))
    dA = np.abs(np.diff(A, axis=0)); dS = np.abs(np.diff(S, axis=0))
    if len(dA):
        jump = (dA[:, ARM] * deg).max()
        if jump > step_lim:
            j = names[ARM[int((dA[:, ARM] * deg).max(0).argmax())]]
            P.append(('BAD', f'command jump {jump:.1f} deg in one frame ({j.split(".")[0]})'))
        if GRIP is not None and dA[:, GRIP].max() * 1000 > grip_step:
            P.append(('BAD', f'gripper command jump {dA[:, GRIP].max() * 1000:.0f} mm in one frame'))
        sj = (dS[:, ARM] * deg).max()
        if sj > max(8.0, 2 * step_lim):
            P.append(('CHECK', f'measured joint jumped {sj:.0f} deg in one frame (servo read error?)'))
    lag = np.abs(A[:, ARM] - S[:, ARM]) * deg > 15
    if runs(lag.any(1)) > fps:
        P.append(('CHECK', f'arm > 15 deg behind its command for {runs(lag.any(1)) / fps:.1f} s (blocked / weak?)'))
    for i in ARM:
        lo, hi = LIMS[names[i]]
        at = (np.abs(A[:, i] * deg - lo) < 0.5) | (np.abs(A[:, i] * deg - hi) < 0.5)
        if runs(at) > fps:
            P.append(('CHECK', f'{names[i].split(".")[0]} held at its limit for {runs(at) / fps:.1f} s'))
    if GRIP is not None:
        squeeze = (S[:, GRIP] - A[:, GRIP]) > 0.005                      # told to close, jaws held open by something
        if runs(squeeze) < fps // 2:
            P.append(('CHECK', 'no grasp seen (the jaws never held an object)'))
    moving = (np.abs(np.diff(S[:, ARM], axis=0)) * deg).max(1) > 0.2 if n > 1 else np.zeros(0, bool)
    if len(moving) and moving.any():
        idle0 = int(np.argmax(moving)); idle1 = int(np.argmax(moving[::-1]))   # frames still before / after
        if idle0 > 3 * fps:
            P.append(('CHECK', f'still for {idle0 / fps:.1f} s at the start'))
        if idle1 > 3 * fps:
            P.append(('CHECK', f'still for {idle1 / fps:.1f} s at the end'))
    elif n > 1:
        P.append(('BAD', 'the arm never moved'))

F = np.stack(list(firsts.values()))
med = np.median(F, axis=0)
for e, f in firsts.items():
    off = np.abs(f[ARM] - med[ARM]) * deg
    if off.max() > 15:
        problems[e].append(('CHECK', f'start pose {off.max():.0f} deg from the usual ({names[ARM[int(off.argmax())]].split(".")[0]})'))

# ------------------------------------------------------------------------------------------------ cameras
bright = {c: {} for c in cams}
if cams and not args.no_video:
    from torchcodec.decoders import VideoDecoder
    vpath = info['video_path']
    decs = {}
    print('reading the videos ...', flush=True)
    for e in eps:
        n = len(eps[e])
        for c in cams:
            ch, fi = int(meta.loc[e, f'videos/{c}/chunk_index']), int(meta.loc[e, f'videos/{c}/file_index'])
            t0, t1 = float(meta.loc[e, f'videos/{c}/from_timestamp']), float(meta.loc[e, f'videos/{c}/to_timestamp'])
            p = root / vpath.format(video_key=c, chunk_index=ch, file_index=fi)
            if p not in decs:
                decs[p] = VideoDecoder(str(p), seek_mode='approximate')
            d, same, means, got, prev = decs[p], [], [], 0, None
            step = 3.0                                                   # decode 3 s at a time
            t = t0
            while t < t1 - 0.5 / fps:
                fb = d.get_frames_played_in_range(t, min(t + step, t1))
                x = fb.data[:, :, ::6, ::6].float().mean(1).numpy()     # grey, small
                got += len(x)
                means += x.mean((1, 2)).tolist()
                if prev is not None:
                    x = np.concatenate([prev[None], x])
                same += (np.abs(np.diff(x, axis=0)).mean((1, 2)) < 0.05).tolist()
                prev = x[-1]; t += step
            name = c.split('.')[-1]
            if abs(got - n) > 2:
                problems[e].append(('BAD', f'{name} camera: {got} pictures for {n} frames'))
            if runs(same) > fps // 2:
                problems[e].append(('BAD', f'{name} camera froze for {runs(same) / fps:.1f} s'))
            m = float(np.mean(means)) if means else 0.0
            bright[c][e] = m
            if m < 20 or m > 235:
                problems[e].append(('CHECK', f'{name} picture very {"dark" if m < 20 else "bright"} (mean {m:.0f} / 255)'))
    for c in cams:
        if bright[c]:
            mm = np.median(list(bright[c].values()))
            for e, m in bright[c].items():
                if abs(m - mm) > 0.25 * mm:
                    problems[e].append(('CHECK', f'{c.split(".")[-1]} picture {m / mm:.0%} as bright as usual (light changed?)'))
if 'observation.images.scene' in cams and not (root / 'meta' / 'cameras.json').exists():
    print('note: no meta/cameras.json: run_policy_real.py --dataset cannot restore the scene camera settings')

# ------------------------------------------------------------------------------------------------ report
bad = sorted(e for e, P in problems.items() if any(l == 'BAD' for l, _ in P))
chk = sorted(e for e, P in problems.items() if P and e not in bad)
print()
for e in sorted(eps):
    P = problems[e]
    if P or args.verbose:
        lvl = 'BAD  ' if e in bad else 'CHECK' if P else 'ok   '
        print(f'  episode {e:3d} {lvl} {len(eps[e]) / fps:5.1f} s  ' + ('; '.join(t for _, t in P) or ''))
L = np.array([len(g) for g in eps.values()]) / fps
print(f'\n{len(eps)} episodes: {len(eps) - len(bad) - len(chk)} ok, {len(chk)} to check, {len(bad)} bad. '
      f'Length {L.min():.1f} .. {L.max():.1f} s (median {np.median(L):.1f}). '
      f'Start pose spread {np.degrees(F[:, ARM].std(0)).round(1).tolist()} deg.')
if GRIP is not None:
    g = [e for e, P in problems.items() if any('no grasp' in t for _, t in P)]
    print(f'Grasp seen in {len(eps) - len(g)} / {len(eps)} episodes.')
if bad:
    keep = f'{root.name}_clean'
    print(f'\nTo write a copy without the BAD episodes (to {keep}; the original stays as it is):\n'
          f'  lerobot-edit-dataset --repo_id local/{root.name} --root {root} \\\n'
          f'      --new_repo_id local/{keep} --new_root {root.parent / keep} \\\n'
          f'      --operation.type delete_episodes --operation.episode_indices "{bad}"')
    if (root / 'meta' / 'cameras.json').exists():
        print(f'  cp {root}/meta/cameras.json {root.parent / keep}/meta/     # the scene camera settings')
sys.exit(1 if bad else 0)
