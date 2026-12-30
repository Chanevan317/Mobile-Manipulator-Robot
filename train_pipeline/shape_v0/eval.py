"""Test a shape_v0 policy (or the planner) in Isaac on fixed trials. Start policy_server.py first (or pass --server).

    OMNI_KIT_ACCEPT_EULA=YES python train_pipeline/shape_v0/eval.py --name act_train --split train --trials 50 --seed 5000 \
        --server "lerobot_env:train_pipeline/shape_v0/policy_server.py --checkpoint <ckpt>"
    ... --planner           the planner instead of a policy (upper bound; true object pose)

Trial i is built from rng [seed, i] the same way as the recorder: same shelf, background, objects, robot start, camera
noise / mask errors (perturb.py, rng [11, seed, i]), physics randomization for every model. Each step: observe ->
perturb -> request -> act. Success = target up >= 40 mm, tilted < 30 deg, other objects moved < 3 cm, all held for 1 s
(30 frames); a trial ends then, or after --max_s (default 15 s; demos take ~7 s).
Output outputs/shape_v0/eval/<name>/: results.json (per trial: success, frames, reason, planner reachable, kind / shape,
policy ms) + paths.npz (per trial: state, action, predicted flags, target height) for the smoothness metrics (summarize.py).
"""
import argparse
import json
import math
import os
import pickle
import shlex
import socket
import struct
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(REPO, 'scripts', 'common'))
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--name', required=True)
ap.add_argument('--split', default='train', choices=('train', 'unseen'))
ap.add_argument('--trials', type=int, default=50)
ap.add_argument('--seed', type=int, default=5000)
ap.add_argument('--first', type=int, default=0, help='start at this trial (resume)')
ap.add_argument('--max_s', type=float, default=15.0)
ap.add_argument('--port', type=int, default=9990)
ap.add_argument('--server', default=None, help='"<conda env>:<script> <args>": started here, stopped at the end')
ap.add_argument('--planner', action='store_true')
ap.add_argument('--clean', action='store_true', help='no depth noise / mask errors')
ap.add_argument('--window', action='store_true')
ap.add_argument('--steady_frames', type=int, default=40, help='extra still frames checked before a trial starts (0 = off, old behaviour)')
args = ap.parse_args()

import sim_app  # noqa: E402
app = sim_app.start(not args.window)
import numpy as np  # noqa: E402
import sim_shape as SS  # noqa: E402
import planner as PL  # noqa: E402
import perturb as PT  # noqa: E402

OUT = os.path.join(REPO, 'outputs', 'shape_v0', 'eval', args.name)
os.makedirs(OUT, exist_ok=True)
HOLD = 30


def _exact(s, n):
    buf = b''
    while len(buf) < n:
        part = s.recv(n - len(buf))
        if not part:
            raise ConnectionError('server closed')
        buf += part
    return buf


def ask(s, obj):
    data = pickle.dumps(obj, protocol=4)
    s.sendall(struct.pack('>I', len(data)) + data)
    return pickle.loads(_exact(s, struct.unpack('>I', _exact(s, 4))[0]))


def start_server():
    env, cmd = args.server.split(':', 1)
    py = os.path.expanduser(f'~/miniconda3/envs/{env}/bin/python')
    log = open(os.path.join(OUT, 'server.log'), 'a')
    p = subprocess.Popen([py] + shlex.split(cmd) + ['--port', str(args.port)], cwd=REPO, stdout=log, stderr=subprocess.STDOUT,
                         start_new_session=True)
    for _ in range(600):
        time.sleep(1)
        if p.poll() is not None:
            sys.exit(f'server exited, see {OUT}/server.log')
        if 'READY' in open(os.path.join(OUT, 'server.log')).read():
            return p
    sys.exit('server did not start in 10 min')


def status(sim):
    p0 = sim.objs[0]['p0']; p, R = sim.pose(0)
    tilt = math.degrees(math.acos(min(1.0, abs(float((R @ sim.objs[0]['R0'].T)[2, 2])))))
    moved = max([float(np.linalg.norm(sim.pose(k)[0] - sim.objs[k]['p0'])) for k in range(1, len(sim.objs))] or [0.0])
    return float(p[2] - p0[2]), tilt, moved


def setup(sim, P, i):
    """build trial i (re-draws with sub-index j until the target stands); same steps as record.episode"""
    for j in range(20):
        rng = np.random.default_rng([args.seed, i, j])
        ep = sim.new_episode(rng, args.split)
        sh = ep['shelf']; spec = ep['specs'][0]
        tb = np.array([*ep['spots'][0], sh['H']])
        zrel = rng.uniform(0.15, 0.20)
        gz = P.grasp_point(spec, tb)[2]
        lift = float(np.clip(gz - zrel + rng.uniform(-0.01, 0.01), 0.0, 0.87))
        ready_q, _ = P.ready(gz, lift, rng)
        if ready_q is None:
            continue
        head = sim.head_aim(lift, np.array([0.45, -0.24, sh['H'] + 0.03]), rng)
        sim.set_robot(ready_q, ready_q['lift'], head)
        sim.settle(24)
        sim.mark()
        if not steady(sim):                                           # 2026-12-30: objects still rolling / tipping after the
            continue                                                  # settle failed ~6 / 50 trials in their first 0.5 s
        b, yaw, _ = sim.bottom(0)
        if abs(b[2] - sh['H']) > 0.01:
            continue
        plan = P.plan(spec, b, yaw, lift, ready_q, rng)
        return dict(ep=ep, spec=spec, lift=lift, ready_q=ready_q, plan=plan, rng=rng, j=j)
    return None


def steady(sim, frames=None, max_move=0.002, max_tilt=3.0):
    """hold the robot still for `frames` more frames: every object must stay within max_move (m) and max_tilt (deg) of its
    pose at mark(), else the scene is rejected (next layout). Re-marks the poses when it passes."""
    frames = args.steady_frames if frames is None else frames
    if frames <= 0:
        return True
    sim.settle(frames)
    for k, o in enumerate(sim.objs):
        p, R = sim.pose(k)
        tilt = math.degrees(math.acos(min(1.0, abs(float((R @ o['R0'].T)[2, 2])))))
        if np.linalg.norm(p - o['p0']) > max_move or tilt > max_tilt:
            return False
    sim.mark()
    return True


sim = SS.ShapeSim(headless=not args.window)
P = PL.Planner(sim.K)
srv = sock = None
if not args.planner:
    if args.server:
        srv = start_server()
    sock = socket.create_connection(('127.0.0.1', args.port))
res_path = os.path.join(OUT, 'results.json')
results = json.load(open(res_path))['trials'] if args.first and os.path.exists(res_path) else []
paths = dict(np.load(os.path.join(OUT, 'paths.npz'), allow_pickle=True)) if args.first and os.path.exists(os.path.join(OUT, 'paths.npz')) else {}
max_f = int(args.max_s * SS.FPS)
t0 = time.time()
try:
    for i in range(args.first, args.trials):
        tr = setup(sim, P, i)
        if tr is None:
            results.append(dict(trial=i, success=False, reason='no setup')); continue
        spec = tr['spec']
        per = PT.Perturb(np.random.default_rng([11, args.seed, i]), depth=not args.clean, mask=not args.clean)
        if args.planner:
            if tr['plan'] is None:
                todo = []
            else:
                narrow = min(spec['size'][0], spec['size'][1]) * 1000
                fr, _ = P.timeline(tr['ready_q'], tr['plan']['waypoints'], SS.OPEN, SS.jaw(max(2.0, narrow - 8.0)), tr['rng'])
                todo = [np.array([q[n] for n in SS.ARM] + [g, q['lift']], np.float32) for q, g in fr]
                todo += [todo[-1]] * HOLD
        st, ac, pr, up_l, ms = [], [], [], [], []
        good, ok, reason = 0, False, 'timeout'
        for f in range(max_f):
            o = sim.observe()
            if args.planner:
                if f >= len(todo):
                    reason = 'no plan' if not todo else 'plan ended'; break
                a, p_, m_ = todo[f], f == 0, 0.0
            else:
                hm, hd = per.head(o['head_mask'], o['head_depth']); wm, wd = per.wrist(o['wrist_mask'], o['wrist_depth'])
                r = ask(sock, dict(state=o['state'], head_mask=hm, head_depth=hd, wrist_mask=wm, wrist_depth=wd,
                                   head_K=SS.K_of('head'), wrist_K=SS.K_of('wrist'), head_pose=o['head_pose'],
                                   wrist_pose=o['wrist_pose'], reset=f == 0))
                a, p_, m_ = np.asarray(r['action'], np.float32), r['predicted'], r['ms']
            if not np.all(np.isfinite(a)):
                reason = 'nan action'; break
            sim.act(a)
            up, tilt, moved = status(sim)
            st.append(o['state']); ac.append(a); pr.append(p_); up_l.append(up)
            if p_:
                ms.append(m_)
            if moved >= 0.03:
                reason = 'knocked another object'; break
            if tilt > 60 and up < 0.02:
                reason = 'target knocked over'; break
            good = good + 1 if (up >= 0.040 and tilt < 30) else 0
            if good >= HOLD:
                ok, reason = True, 'ok'; break
        up, tilt, moved = status(sim)
        results.append(dict(trial=i, j=tr['j'], success=ok, reason=reason, frames=len(ac), planner_reachable=tr['plan'] is not None,
                            kind=spec['kind'], shape=spec['shape'], name=spec.get('name'), up=up, tilt=tilt, others_moved=moved,
                            policy_ms=float(np.mean(ms)) if ms else None))
        paths[f't{i}'] = np.array(dict(state=np.array(st), action=np.array(ac), predicted=np.array(pr), up=np.array(up_l)), dtype=object)
        n_ok = sum(r['success'] for r in results)
        print(f"trial {i}: {'OK  ' if ok else 'FAIL'} {reason:22s} {len(ac):4d} frames  {spec['kind']}/{spec['shape']}"
              f"  up {up * 1000:.0f} mm tilt {tilt:.0f}  plan {'yes' if tr['plan'] else 'no '}  [{n_ok}/{len(results)}]"
              f"  ({(time.time() - t0) / (i - args.first + 1):.0f} s/trial)", flush=True)
        json.dump(dict(name=args.name, split=args.split, seed=args.seed, steady_frames=args.steady_frames, trials=results), open(res_path, 'w'), indent=1)
        np.savez_compressed(os.path.join(OUT, 'paths.npz'), **paths)
finally:
    if sock:
        sock.close()
    if srv:
        try:
            srv.wait(30)
        except subprocess.TimeoutExpired:
            srv.terminate()
n_ok = sum(r['success'] for r in results)
print(f'DONE {args.name}: success {n_ok}/{len(results)}', flush=True)
app.close()
