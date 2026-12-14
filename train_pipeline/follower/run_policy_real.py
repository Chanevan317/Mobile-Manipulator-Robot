"""Run a trained policy (ACT) on the REAL follower arm: wrist camera + 6 joints in, joint goals out. Run in lerobot_env.

    python train_pipeline/follower/run_policy_real.py --follower_port <follower> --camera <wrist cam> \
        --checkpoint train_pipeline/outputs/real/act_v1/checkpoints/last/pretrained_model \
        --dataset real_pick_place_v1 --preview

Keys in the terminal:
    H       go to the start pose slowly (the average first frame of --dataset's episodes)
    SPACE   start the policy (from where the arm is; H first)       SPACE again = stop + hold
    Q       quit
Each run also stops after --max_s (default 40 s). No leader needed.

Safety, the same as teleop_real.py: every goal clamped to the URDF limits (and the servos' own limits), speed limit
per joint (--max_speed, default 60 deg/s = the teleop speed of the demos), torque limit (--torque 50 %, gripper 40 %
with LeRobot's protections), stops if a joint is stuck > 25 deg behind for 1 s, a servo > 65 C, the supply < --min_volt,
or the camera stalls. Ctrl+C: hold, 3 s warning, torque off. KEEP A HAND NEAR THE SERVO POWER SWITCH the first times.
The policy's goals are followed at 60 Hz toward the newest action (30 Hz from the policy), so nothing jumps.
"""
import argparse, json, math, os, sys, time
from pathlib import Path
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import real_common as RC                                                  # noqa: E402
import follower_arm as FA                                                 # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--follower_port', default=os.environ.get('FOLLOWER_PORT'))
ap.add_argument('--camera', default=os.environ.get('WRIST_CAM'))
ap.add_argument('--checkpoint', required=True, help='.../checkpoints/last/pretrained_model')
ap.add_argument('--dataset', default=None, help='the training dataset (data/lerobot/<name>): its start pose for H')
ap.add_argument('--task', default='pick the object on the left and place it on the right')
ap.add_argument('--max_s', type=float, default=40.0)
ap.add_argument('--max_speed', type=float, default=60.0)
ap.add_argument('--start_speed', type=float, default=15.0)
ap.add_argument('--torque', type=float, default=50.0)
ap.add_argument('--gripper_torque', type=float, default=40.0)
ap.add_argument('--min_volt', type=float, default=6.0, help='5.0 with the 5.4 V test supply')
ap.add_argument('--n_action_steps', type=int, default=None, help='re-plan every N steps (default: the checkpoint\'s)')
ap.add_argument('--preview', action='store_true')
ap.add_argument('--keep_torque', action='store_true')
args = ap.parse_args()
if not (args.follower_port and args.camera):
    ap.error('give --follower_port and --camera')


def start_pose(name):
    """Average first frame (observation.state) of the dataset's episodes."""
    import pandas as pd
    root = Path(HERE).parent / 'data' / 'lerobot' / name
    df = pd.concat(pd.read_parquet(f) for f in sorted((root / 'data').rglob('*.parquet')))
    first = np.stack(df[df['frame_index'] == 0]['observation.state'].to_numpy())
    print(f'start pose = average of {len(first)} first frames (spread {np.degrees(first[:, :5].std(0)).round(1)} deg)')
    return dict(zip(RC.NAMES, first.mean(0).tolist()))


import torch                                                              # noqa: E402
from lerobot.configs.policies import PreTrainedConfig                     # noqa: E402
from lerobot.policies.factory import get_policy_class                     # noqa: E402
from lerobot.processor import PolicyProcessorPipeline                     # noqa: E402

typ = json.load(open(os.path.join(args.checkpoint, 'config.json')))['type']
cfg = PreTrainedConfig.from_pretrained(args.checkpoint)
if args.n_action_steps:
    cfg.n_action_steps = args.n_action_steps
policy = get_policy_class(typ).from_pretrained(args.checkpoint, config=cfg)
dev = 'cuda' if torch.cuda.is_available() else 'cpu'
policy.eval().to(dev)
pre = PolicyProcessorPipeline.from_pretrained(args.checkpoint, config_filename='policy_preprocessor.json')
post = PolicyProcessorPipeline.from_pretrained(args.checkpoint, config_filename='policy_postprocessor.json')
feats = policy.config.input_features
names = policy.config.output_features['action'].shape[0]
if set(feats) != {'observation.state', RC.WRIST_KEY} or names != len(RC.NAMES):
    sys.exit(f'this checkpoint wants {list(feats)} -> {names} actions; the real arm gives observation.state (6) + '
             f'{RC.WRIST_KEY}')
print(f'policy {typ} on {dev}: chunk {policy.config.chunk_size}, executes {policy.config.n_action_steps}', flush=True)
home = start_pose(args.dataset) if args.dataset else None


def act(now, img):
    batch = {'observation.state': torch.tensor([[now[n] for n in RC.NAMES]], dtype=torch.float32, device=dev),
             RC.WRIST_KEY: torch.from_numpy(img).permute(2, 0, 1).float().div(255.0)[None].to(dev),
             'task': [args.task]}
    with torch.inference_mode():
        a = policy.select_action(pre(batch))
        a = post({'action': a}) if not isinstance(a, dict) else post(a)
        a = a['action'] if isinstance(a, dict) else a
    return dict(zip(RC.NAMES, a.squeeze(0).float().cpu().tolist()))


cam = RC.Camera(args.camera)
fol = FA.Follower(port=args.follower_port)
view = RC.Preview(args.preview)
guard = RC.Guard(fol.bus, args.min_volt)
dt = 1.0 / (2 * RC.FPS)
why = None
try:
    RC.configure(fol.bus, args.torque, args.gripper_torque)
    cur = RC.torque_on_here(fol)
    target, mode, k, t_run, runs = dict(cur), 'hold', 0, 0.0, 0
    print('torque ON, holding.  H = start pose   SPACE = run / stop   Q = quit\n', flush=True)
    with RC.Keys() as keys:
        while True:
            tick = time.time()
            key = keys.get()
            if key == 'q':
                why = 'Q'; break
            if key == 'h' and mode != 'run':
                if home is None:
                    print('\r\033[2K  no --dataset: no start pose', flush=True)
                else:
                    target, mode = RC.clamp(fol, home), 'home'
            elif key == ' ':
                if mode == 'run':
                    target, mode = dict(cur), 'hold'
                    print(f'\r\033[2K  stopped by SPACE after {tick - t_run:.1f} s', flush=True)
                else:
                    policy.reset(); mode, t_run, runs = 'run', tick, runs + 1
                    print(f'\r\033[2K  RUN {runs}', flush=True)
            if mode == 'run' and tick - t_run > args.max_s:
                target, mode = dict(cur), 'hold'
                print(f'\r\033[2K  {args.max_s:.0f} s: stopped, holding', flush=True)
            speed = args.max_speed if mode == 'run' else args.start_speed
            cur = RC.step_toward(cur, target, dt, speed)
            fol.bus.write_goals(fol.ticks(cur))
            if mode == 'home' and RC.reached(cur, target):
                mode = 'hold'; print('\r\033[2K  at the start pose', flush=True)
            if k % 2 == 0:                                # 30 Hz: the policy's rate
                now = fol.state()
                stop = guard.check(cur, now, tick)
                if stop:
                    why = stop; break
                img, t_img = cam.latest()
                if tick - t_img > 0.2:
                    why = f'camera stalled ({tick - t_img:.1f} s without a frame)'; break
                if mode == 'run':
                    target = RC.clamp(fol, act(now, img))
                if k % 6 == 0:
                    sys.stdout.write(f'\r\033[2K  {mode.upper():5s} {RC.fmt(cur)}  {guard.health}'); sys.stdout.flush()
                    view.show(img, f'{mode.upper()}  run {runs}', (60, 255, 60) if mode == 'run' else (255, 255, 255))
            k += 1
            time.sleep(max(0.0, dt - (time.time() - tick)))
except KeyboardInterrupt:
    why = why or 'Ctrl+C'
finally:
    RC.safe_stop(fol, why, args.keep_torque)
    cam.close(); view.close(); fol.close()
