"""Replay recorded REAL episodes on the follower arm (no leader): plays an episode's actions again and tells how closely the
arm followed the recording. Run in lerobot_env.

    python train_pipeline/follower/replay_real.py --follower_port <follower> --dataset real_pick_place_v1 --episodes 0,3

What it tells you:
- the arm repeats a recorded move: the actions in the dataset are good commands (no jumps, nothing out of range);
- how far the measured joints end up from the RECORDED joints (observation.state), per joint: small (a few deg) = the arm
  behaves the same as while recording; large = it is weaker / slower now (supply voltage, a hot servo, a loose part) or
  something is in the way. The gripper only matches if the object is back where it was (without the object the jaws
  close further than in the recording: that is expected).

Keys in the terminal:
    H       go to the episode's start pose slowly
    SPACE   play the episode (H first); SPACE while playing = stop + hold
    N / P   next / previous episode (then H)
    Q       quit
--rate 0.5 plays at half speed (start with it the first time).

Safety, the same as teleop_real.py: goals clamped to the URDF limits, --max_speed per joint (60 deg/s = the recording's
limit), torque limit, stops if a joint is stuck > 25 deg behind for 1 s, a servo > 65 C or the supply < --min_volt.
Ctrl+C: hold, 3 s warning, torque off. Keep a hand near the servo power switch.
"""
import argparse, os, sys, time
from pathlib import Path
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import real_common as RC                                                  # noqa: E402
import follower_arm as FA                                                 # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--follower_port', default=os.environ.get('FOLLOWER_PORT'))
ap.add_argument('--dataset', required=True, help='folder name in train_pipeline/data/lerobot/ (or a path)')
ap.add_argument('--episodes', default='all', help='e.g. 0,3,7 or 2-5 (default: all, in order)')
ap.add_argument('--rate', type=float, default=1.0, help='playback speed (0.5 = half speed)')
ap.add_argument('--max_speed', type=float, default=60.0)
ap.add_argument('--start_speed', type=float, default=15.0)
ap.add_argument('--torque', type=float, default=50.0)
ap.add_argument('--gripper_torque', type=float, default=40.0)
ap.add_argument('--min_volt', type=float, default=6.0, help='5.0 with a 5 V supply')
ap.add_argument('--keep_torque', action='store_true')
args = ap.parse_args()
if not args.follower_port:
    ap.error('give --follower_port')
if not 0.1 <= args.rate <= 1.0:
    ap.error('--rate must be 0.1 .. 1.0')


def load(name):
    """{episode: (state [n, 6], action [n, 6])} from the dataset's parquet files."""
    import pandas as pd
    root = Path(name) if os.sep in name else Path(HERE).parent / 'data' / 'lerobot' / name
    if not (root / 'meta' / 'info.json').exists():
        sys.exit(f'no dataset at {root}')
    df = pd.concat(pd.read_parquet(f) for f in sorted((root / 'data').rglob('*.parquet')))
    names = __import__('json').load(open(root / 'meta' / 'info.json'))['features']['action']['names']
    if list(names) != RC.NAMES:
        sys.exit(f'this dataset has the joints {names}; the real arm has {RC.NAMES}')
    out = {}
    for ep, g in df.sort_values(['episode_index', 'frame_index']).groupby('episode_index'):
        out[int(ep)] = (np.stack(g['observation.state'].to_numpy()), np.stack(g['action'].to_numpy()))
    return out


def pick(spec, have):
    if spec == 'all':
        return sorted(have)
    eps = []
    for part in spec.split(','):
        a, _, b = part.partition('-')
        eps += list(range(int(a), int(b) + 1)) if b else [int(a)]
    bad = [e for e in eps if e not in have]
    if bad:
        sys.exit(f'episodes {bad} are not in the dataset (it has {min(have)} .. {max(have)})')
    return eps


def as_dict(row):
    return dict(zip(RC.NAMES, [float(v) for v in row]))


def report(ep, rec_state, meas):
    """Measured vs recorded joints, frame by frame (deg; gripper mm)."""
    n = min(len(rec_state), len(meas))
    d = np.asarray(meas[:n]) - rec_state[:n]
    scale = np.array([57.2958] * 5 + [1000.0])
    rms, worst = np.sqrt((d ** 2).mean(0)) * scale, np.abs(d).max(0) * scale
    print(f'\r\033[2K  episode {ep}: measured vs recorded joints ({n} frames)')
    print('     ' + ''.join(f'{nm.split(".")[0]:>12s}' for nm in RC.NAMES))
    print('     ' + ''.join(f'{v:11.1f}{"*" if v > lim else " "}' for v, lim in zip(rms, [3] * 5 + [5])) + '   average')
    print('     ' + ''.join(f'{v:11.1f}{"*" if v > lim else " "}' for v, lim in zip(worst, [8] * 5 + [15])) + '   worst')
    print('     (deg, gripper mm; * = more than usual: see the notes at the top of this script)', flush=True)


eps_all = load(args.dataset)
order = pick(args.episodes, eps_all)
print(f'{args.dataset}: {len(eps_all)} episodes; replaying {len(order)}: {order[:20]}{" ..." if len(order) > 20 else ""}')

fol = FA.Follower(port=args.follower_port)
guard = RC.Guard(fol.bus, args.min_volt)
dt = 1.0 / (2 * RC.FPS)
why = None
try:
    RC.configure(fol.bus, args.torque, args.gripper_torque)
    cur = RC.torque_on_here(fol)
    target, mode, k, i = dict(cur), 'hold', 0, 0
    ep = order[i]
    meas, t_play, at_start = [], 0.0, False
    print(f'torque ON, holding. Episode {ep} ({len(eps_all[ep][1]) / RC.FPS:.1f} s).  H = start pose   SPACE = play   '
          f'N / P = next / previous   Q = quit\n', flush=True)
    with RC.Keys() as keys:
        while True:
            tick = time.time()
            key = keys.get()
            state, action = eps_all[ep]
            if key == 'q':
                why = 'Q'; break
            if key in ('n', 'p') and mode != 'play':
                i = (i + (1 if key == 'n' else -1)) % len(order); ep = order[i]; at_start = False
                target, mode = dict(cur), 'hold'
                print(f'\r\033[2K  episode {ep} ({len(eps_all[ep][1]) / RC.FPS:.1f} s): H to go to its start', flush=True)
            elif key == 'h' and mode != 'play':
                target, mode = RC.clamp(fol, as_dict(action[0])), 'home'
            elif key == ' ':
                if mode == 'play':
                    target, mode = dict(cur), 'hold'
                    print(f'\r\033[2K  stopped by SPACE at {tick - t_play:.1f} s', flush=True)
                    report(ep, state, meas)
                elif not at_start:
                    print('\r\033[2K  not at the start pose: H first', flush=True)
                else:
                    mode, t_play, meas, at_start = 'play', tick, [], False
                    print(f'\r\033[2K  PLAY episode {ep} at rate {args.rate}', flush=True)
            if mode == 'play':
                f = int((tick - t_play) * RC.FPS * args.rate)
                if f >= len(action) + RC.FPS:                   # 1 s after the last frame: let it settle, then report
                    mode = 'hold'; target = dict(cur)
                    print(f'\r\033[2K  episode {ep} done', flush=True)
                    report(ep, state, meas)
                else:
                    target = RC.clamp(fol, as_dict(action[min(f, len(action) - 1)]))
            speed = args.max_speed if mode == 'play' else args.start_speed
            cur = RC.step_toward(cur, target, dt, speed)
            fol.bus.write_goals(fol.ticks(cur))
            if mode == 'home' and RC.reached(cur, target):
                mode, at_start = 'hold', True
                print(f'\r\033[2K  at the start of episode {ep}: SPACE to play', flush=True)
            if k % 2 == 0:
                now = fol.state()
                stop = guard.check(cur, now, tick)
                if stop:
                    why = stop; break
                if mode == 'play':
                    f = int((tick - t_play) * RC.FPS * args.rate)
                    while len(meas) <= min(f, len(action) - 1):   # one measured row per recorded frame
                        meas.append([now[n] for n in RC.NAMES])
                if k % 6 == 0:
                    sys.stdout.write(f'\r\033[2K  {mode.upper():5s} ep {ep} {RC.fmt(cur)}  {guard.health}'); sys.stdout.flush()
            k += 1
            time.sleep(max(0.0, dt - (time.time() - tick)))
except KeyboardInterrupt:
    why = why or 'Ctrl+C'
finally:
    RC.safe_stop(fol, why, args.keep_torque)
    fol.close()
