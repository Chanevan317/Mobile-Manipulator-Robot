"""Record planner demos for the shape-only policy test (mini, right arm) -> one HDF5 per kept episode.

    OMNI_KIT_ACCEPT_EULA=YES python train_pipeline/shape_v0/record.py --episodes 400 --name shape_v0 --seed 1

    --dart: 1-2 smooth random pushes per demo on the executed arm / lift command during the approach (before the last
            2.5 cm); the recorded action stays the planner's, so the demos show the way back from a slightly-off hand.
    --slow K: the last 2.5 cm before the grasp takes K times longer (more frames where precision matters).

Output: train_pipeline/data/raw/<name>/episode_XXXXXX.h5 (numbering continues). Only successful demos are kept.
Per frame (30 fps): head / wrist mask (uint8: target 255, other 128, rest 0), head / wrist depth (uint16 mm, 0 = none),
state (8: 6 arm joints rad, gripper angle rad, lift m), action (8: 6 arm joints + gripper command (rad) + lift (m)), camera poses
(4x4 optical, world = robot base). Attrs: intrinsics, episode randomization, objects, planner choices, success data.
The masks and depth are CLEAN: perturb.py adds depth noise / mask errors when converting and testing.
"""
import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(REPO, 'scripts', 'common'))
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--episodes', type=int, default=10, help='episodes to KEEP')
ap.add_argument('--max_tries', type=int, default=0, help='stop after this many tries (default 3 x episodes)')
ap.add_argument('--name', default='shape_v0')
ap.add_argument('--split', default='train', choices=('train', 'unseen'))
ap.add_argument('--seed', type=int, default=1)
ap.add_argument('--window', action='store_true')
ap.add_argument('--keep_failed', action='store_true')
ap.add_argument('--dart', action='store_true', help='noise pushes during the approach (recorded action stays clean)')
ap.add_argument('--slow', type=float, default=1.0, help='final approach (last 2.5 cm) this many times slower')
args = ap.parse_args()

import sim_app  # noqa: E402
app = sim_app.start(not args.window)
import h5py  # noqa: E402
import numpy as np  # noqa: E402
import sim_shape as SS  # noqa: E402
import planner as PL  # noqa: E402

OUT = os.path.join(REPO, 'train_pipeline', 'data', 'raw', args.name)
os.makedirs(OUT, exist_ok=True)


def next_index():
    ids = [int(f[8:14]) for f in os.listdir(OUT) if f.startswith('episode_') and f.endswith('.h5')]
    return max(ids) + 1 if ids else 0


def success(sim, ep, tol_others=0.03):
    """target: up >= 40 mm, tilted < 30 deg (still in the jaws); others moved < 3 cm"""
    p0 = sim.objs[0]['p0']; p, R = sim.pose(0)
    tilt = math.degrees(math.acos(min(1.0, abs(float((R @ sim.objs[0]['R0'].T)[2, 2])))))
    up, back = p[2] - p0[2], p0[0] - p[0]
    moved = [float(np.linalg.norm(sim.pose(k)[0] - sim.objs[k]['p0'])) for k in range(1, len(sim.objs))]
    ok = up >= 0.040 and tilt < 30 and all(m < tol_others for m in moved)
    return ok, dict(up=float(up), back=float(back), tilt=float(tilt), others_moved=moved)


def episode(sim, P, rng, split):
    """set up, plan, run one episode; returns (frames list, info) or (None, reason)"""
    ep = sim.new_episode(rng, split)
    sh = ep['shelf']
    tb = np.array([*ep['spots'][0], sh['H']])
    spec = ep['specs'][0]
    zrel = rng.uniform(0.15, 0.20)
    gz = P.grasp_point(spec, tb)[2]
    lift = float(np.clip(gz - zrel + rng.uniform(-0.01, 0.01), 0.0, 0.87))
    ready_q, ready_pos = P.ready(gz, lift, rng)
    if ready_q is None:
        return None, 'no ready pose'
    head = sim.head_aim(lift, np.array([0.45, -0.24, sh['H'] + 0.03]), rng)
    sim.set_robot(ready_q, ready_q['lift'], head)
    sim.settle(24)                                                  # objects settle on the board
    sim.mark()
    b, yaw, _ = sim.bottom(0)
    if abs(b[2] - sh['H']) > 0.01:
        return None, f'target not standing (z {b[2] - sh["H"]:+.3f})'
    plan = P.plan(spec, b, yaw, lift, ready_q, rng)
    if plan is None:
        return None, 'no reachable grasp'
    narrow = min(spec['size'][0], spec['size'][1]) * 1000
    g_close = SS.jaw(max(2.0, narrow - 8.0))
    frames, ev = P.timeline(ready_q, plan['waypoints'], SS.OPEN, g_close, rng, slow=args.slow)
    noise, pushes = (dart(len(frames), ev, rng) if args.dart else (np.zeros((len(frames), 8), np.float32), []))
    rec = []
    for k, (q, g) in enumerate(frames):
        o = sim.observe()
        a = np.array([q[n] for n in SS.ARM] + [g, q['lift']], np.float32)
        o['action'] = a                                             # the clean planner command is what gets learned
        rec.append(o)
        sim.act(a + noise[k])                                       # the robot is pushed off it (zero without --dart)
    ok, res = success(sim, ep)
    info = dict(ep=ep, lift=lift, head=head, ready_pos=ready_pos.tolist(), plan=dict(tilt=plan['tilt'], approach=plan['approach'].tolist(),
                jaw=plan['jaw'].tolist(), grasp=plan['grasp'].tolist()), events=ev, success=ok, result=res,
                target_bottom=b.tolist(), target_yaw=float(yaw), g_close=g_close,
                dart=pushes, slow=args.slow)
    return rec, info


ARM_STD, LIFT_STD = math.radians(2.0), 0.005


def dart(n, ev, rng):
    """(n, 8) offsets added to the executed command: 1-2 bumps (sin^2, 0.4-0.8 s) with a random size per joint
    (arm 2 deg, lift 5 mm std), all ending before the last 2.5 cm of the approach (event 'in2'), none on the gripper"""
    out = np.zeros((n, 8), np.float32)
    end = int(ev.get('in2', 0))
    pushes = []
    for _ in range(int(rng.integers(1, 3))):
        dur = int(rng.uniform(0.4, 0.8) * SS.FPS)
        if end - dur < 1:
            break
        t0 = int(rng.integers(0, end - dur))
        amp = np.r_[rng.normal(0, ARM_STD, 6), 0.0, rng.normal(0, LIFT_STD)]
        w = np.sin(np.pi * np.arange(dur) / dur) ** 2
        out[t0:t0 + dur] += w[:, None] * amp[None]
        pushes.append(dict(start=t0, frames=dur, amp=amp.tolist()))
    return out, pushes


def save(rec, info, idx):
    path = os.path.join(OUT, f'episode_{idx:06d}.h5')
    with h5py.File(path, 'w') as f:
        for k in ('head_mask', 'head_depth', 'wrist_mask', 'wrist_depth'):
            f.create_dataset(k, data=np.stack([r[k] for r in rec]), compression='gzip', compression_opts=4,
                             chunks=(1,) + rec[0][k].shape)
        for k in ('state', 'action', 'head_pose', 'wrist_pose'):
            f.create_dataset(k, data=np.stack([r[k] for r in rec]))
        f.attrs['fps'] = SS.FPS
        f.attrs['head_K'] = SS.K_of('head'); f.attrs['wrist_K'] = SS.K_of('wrist')
        f.attrs['info'] = json.dumps(info, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
        f.attrs['success'] = bool(info['success'])
        f.attrs['task'] = 'pick the target and pull it out'
    return path


sim = SS.ShapeSim(headless=not args.window)
P = PL.Planner(sim.K)
rng = np.random.default_rng(args.seed)
kept, tries, reasons, t0 = 0, 0, {}, time.time()
max_tries = args.max_tries or 3 * args.episodes
while kept < args.episodes and tries < max_tries and app.is_running():
    tries += 1
    try:
        rec, info = episode(sim, P, rng, args.split)
    except Exception as ex:                                          # keep going on a rare scene error
        import traceback; traceback.print_exc()
        rec, info = None, f'error {type(ex).__name__}'
    if rec is None:
        reasons[info] = reasons.get(info, 0) + 1
        print(f'try {tries}: skipped ({info})', flush=True); continue
    r = info['result']
    tag = 'OK ' if info['success'] else 'FAIL'
    if info['success'] or args.keep_failed:
        p = save(rec, info, next_index()); kept += info['success']
    if not info['success']:
        reasons['failed run'] = reasons.get('failed run', 0) + 1
    print(f"try {tries}: {tag} {len(rec)} frames  {info['ep']['specs'][0]['kind']}/{info['ep']['specs'][0]['shape']} tilt {info['plan']['tilt']}"
          f"  up {r['up'] * 1000:.0f} back {r['back'] * 1000:.0f} mm tilt {r['tilt']:.0f}  kept {kept}/{args.episodes}"
          f"  ({(time.time() - t0) / tries:.1f} s/try)", flush=True)
print(f'DONE kept {kept} of {tries} tries; skipped / failed: {reasons}', flush=True)
app.close()
