"""Record REAL demos with the leader -> a LeRobotDataset (wrist camera [+ scene camera] + 6 joints, 30 fps). Run in
lerobot_env.

    python train_pipeline/follower/record_real.py --leader_port <leader> --follower_port <follower> --camera <wrist cam> \
        [--scene_camera <scene cam>] --dataset real_pick_place_v1 --task "pick the cube on the left and place it on the right" --preview

The arm follows the leader all the time (teleop_real.py's speed / torque limits and stop rules). Keys in the terminal:
    SPACE   start recording an episode (put the object on the left and the arm at its start pose first)
    N       stop + SAVE the episode            X   stop + DISCARD it
    Q       quit (an episode still recording is discarded)
An episode also stops at --max_s (default 30 s) and waits for N / X.

Saved per frame: observation.state = the follower's measured joints, action = the command sent to the follower (the
leader pose, clamped + speed-limited: the same "action = command" rule as the sim data), observation.images.wrist
(+ observation.images.scene with --scene_camera).
Writes train_pipeline/data/lerobot/<dataset>/; run again with the same --dataset (and the same cameras) to add more
episodes. The scene camera's auto exposure / white balance settle for 2 s at the first session, then stay locked; the
values go to <dataset>/meta/cameras.json and every later session (and run_policy_real.py --dataset) uses them again.
Train: DATASET=<dataset> JOB=real/<name> STEPS=40000 train_pipeline/train/train_act.sh
"""
import argparse, os, sys, time
from pathlib import Path
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import real_common as RC                                                  # noqa: E402
import follower_arm as FA                                                 # noqa: E402
import leader_arm as LA                                                   # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--leader_port', default=os.environ.get('LEADER_PORT'))
ap.add_argument('--follower_port', default=os.environ.get('FOLLOWER_PORT'))
ap.add_argument('--camera', default=os.environ.get('WRIST_CAM'), help='wrist camera: /dev/v4l/by-id/... or an index')
ap.add_argument('--scene_camera', default=os.environ.get('SCENE_CAM'),
                help='scene camera on the mast (optional): /dev/v4l/by-id/... or an index')
ap.add_argument('--dataset', required=True, help='folder name in train_pipeline/data/lerobot/')
ap.add_argument('--task', default='pick the object on the left and place it on the right')
ap.add_argument('--max_s', type=float, default=30.0)
ap.add_argument('--max_speed', type=float, default=60.0)
ap.add_argument('--start_speed', type=float, default=15.0)
ap.add_argument('--torque', type=float, default=50.0)
ap.add_argument('--gripper_torque', type=float, default=40.0)
ap.add_argument('--min_volt', type=float, default=6.0, help='5.0 with the 5.4 V test supply')
ap.add_argument('--preview', action='store_true', help='window with the wrist picture')
ap.add_argument('--keep_torque', action='store_true')
args = ap.parse_args()
if not (args.leader_port and args.follower_port and args.camera):
    ap.error('give --leader_port, --follower_port and --camera')
if os.path.realpath(args.leader_port) == os.path.realpath(args.follower_port):
    ap.error('the leader and follower ports are the same device')
if args.scene_camera and os.path.realpath(str(args.scene_camera)) == os.path.realpath(str(args.camera)):
    ap.error('--camera and --scene_camera are the same device')
scene = bool(args.scene_camera)

from lerobot.datasets.lerobot_dataset import LeRobotDataset              # noqa: E402
root = Path(HERE).parent / 'data' / 'lerobot' / args.dataset
if (root / 'meta' / 'info.json').exists():
    ds = LeRobotDataset.resume(f'local/{args.dataset}', root=root, image_writer_threads=4)
    if list(ds.meta.features['action']['names']) != RC.NAMES or ds.meta.fps != RC.FPS:
        sys.exit(f'{root} is not a real-arm dataset ({ds.meta.features["action"]["names"]}, {ds.meta.fps} fps)')
    if (RC.SCENE_KEY in ds.meta.features) != scene:
        sys.exit(f'{root} was recorded {"WITH" if RC.SCENE_KEY in ds.meta.features else "WITHOUT"} a scene camera: '
                 f'{"give" if RC.SCENE_KEY in ds.meta.features else "leave out"} --scene_camera, or use a new --dataset')
    print(f'adding to {root}: {ds.meta.total_episodes} episodes already', flush=True)
else:
    ds = LeRobotDataset.create(f'local/{args.dataset}', fps=RC.FPS, features=RC.features(scene), root=root,
                               robot_type=RC.ROBOT_TYPE, image_writer_threads=4)
    print(f'new dataset {root}', flush=True)

cam = RC.Camera(args.camera, name='wrist camera')
scam, cam_file = None, root / 'meta' / 'cameras.json'
if scene:
    import json
    saved_ctrls = json.load(open(cam_file)).get('scene') if cam_file.exists() else None
    if saved_ctrls:
        print('scene camera: the settings saved with this dataset', flush=True)
        scam = RC.Camera(args.scene_camera, ctrls=saved_ctrls, name='scene camera')
    else:
        scam = RC.Camera(args.scene_camera, ctrls=None, lock_after=2.0, name='scene camera')
        json.dump({'scene': scam.locked, 'wrist': RC.CAM_CTRLS}, open(cam_file, 'w'), indent=1)
leader = LA.Leader(port=args.leader_port)
fol = FA.Follower(port=args.follower_port)
view = RC.Preview(args.preview, 2 if scene else 1)
guard = RC.Guard(fol.bus, args.min_volt)
dt = 1.0 / (2 * RC.FPS)                              # control at 60 Hz, a frame every 2nd tick
saved, why = 0, None
try:
    RC.configure(fol.bus, args.torque, args.gripper_torque)
    cur = RC.torque_on_here(fol)
    print('torque ON, moving to the leader pose slowly ...\n'
          'SPACE = record   N = save   X = discard   Q = quit\n', flush=True)
    mode, rec, misses, k, n_fr = 'start', False, 0, 0, 0
    with RC.Keys() as keys:
        while True:
            tick = time.time()
            try:
                lead = leader.read(); misses = 0
            except IOError:
                misses += 1
                if misses >= 10:
                    why = 'the leader could not be read 10 times in a row'; break
                time.sleep(dt); continue
            target = RC.clamp(fol, lead)
            cur = RC.step_toward(cur, target, dt, args.start_speed if mode == 'start' else args.max_speed)
            fol.bus.write_goals(fol.ticks(cur))
            if mode == 'start' and RC.reached(cur, target):
                mode = 'follow'
            key = keys.get()
            if key == 'q':
                why = 'Q'; break
            if key == ' ' and not rec and not n_fr and mode == 'follow':
                rec = True
                print(f'\r\033[2K  REC episode {ds.meta.total_episodes} ...', flush=True)
            if key in ('n', 'x') and (rec or n_fr):
                rec = False
                if key == 'n' and n_fr >= RC.FPS:
                    ds.save_episode(); saved += 1
                    print(f'\r\033[2K  SAVED episode {ds.meta.total_episodes - 1} ({n_fr / RC.FPS:.1f} s)', flush=True)
                else:
                    ds.clear_episode_buffer()
                    print(f'\r\033[2K  discarded ({n_fr / RC.FPS:.1f} s)', flush=True)
                n_fr = 0
            if k % 2 == 0:                                # 30 Hz: state, picture, guard, frame
                now = fol.state()
                stop = guard.check(cur, now, tick)
                if stop:
                    why = stop; break
                img, t_img = cam.latest()
                if tick - t_img > 0.2:
                    why = f'wrist camera stalled ({tick - t_img:.1f} s without a frame)'; break
                simg = None
                if scam:
                    simg, t_s = scam.latest()
                    if tick - t_s > 0.2:
                        why = f'scene camera stalled ({tick - t_s:.1f} s without a frame)'; break
                if rec:
                    fr = {'observation.state': np.array([now[n] for n in RC.NAMES], np.float32),
                          'action': np.array([cur[n] for n in RC.NAMES], np.float32),
                          RC.WRIST_KEY: img, 'task': args.task}
                    if scam:
                        fr[RC.SCENE_KEY] = simg
                    ds.add_frame(fr)
                    n_fr += 1
                    if n_fr >= args.max_s * RC.FPS:
                        rec = False
                        print(f'\r\033[2K  {args.max_s:.0f} s reached: N = save, X = discard', flush=True)
                state_txt = (f'REC {n_fr / RC.FPS:4.1f}s' if rec else ('wait N/X' if n_fr else mode.upper()))
                if k % 6 == 0:
                    sys.stdout.write(f'\r\033[2K  {state_txt:10s} saved {saved}  {RC.fmt(cur)}  {guard.health}')
                    sys.stdout.flush()
                    view.show(img, f'{state_txt}  saved {saved}', (255, 60, 60) if rec else (255, 255, 255),
                              *([simg] if scam else []))
            k += 1
            time.sleep(max(0.0, dt - (time.time() - tick)))
except KeyboardInterrupt:
    why = why or 'Ctrl+C'
finally:
    if ds.has_pending_frames():
        ds.clear_episode_buffer()
        print('\n  the episode being recorded was discarded')
    RC.safe_stop(fol, why, args.keep_torque)
    ds.finalize()
    print(f'{saved} episodes saved this session; {ds.meta.total_episodes} in {root}')
    cam.close(); view.close(); leader.close(); fol.close()
    if scam:
        scam.close()
