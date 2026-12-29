"""Smoke test of sim_shape: build 3 episodes, put the arm at a pose, save the masks + depth as one PNG each."""
import os, sys, math
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..', '..', 'scripts', 'common'))
import argparse
ap = argparse.ArgumentParser(); ap.add_argument('--window', action='store_true'); ap.add_argument('--out', default='/tmp')
args = ap.parse_args()
import sim_app
app = sim_app.start(not args.window)
import numpy as np, cv2
import sim_shape as SS

sim = SS.ShapeSim(headless=not args.window)
rng = np.random.default_rng(0)
for e in range(3):
    ep = sim.new_episode(rng, 'train')
    sh = ep['shelf']
    lift = float(np.clip(sh['H'] + 0.05 - 0.17, 0, 0.87))
    tgt = np.array([*ep['spots'][0], sh['H']])
    head = sim.head_aim(lift, tgt + [0, 0, 0.03], rng)
    q, err, ang = sim.K.ik('right', tgt + [0, 0, 0.15], (0, 0, -1), q0={'right_shoulder_pitch': -1.2, 'right_shoulder_roll': -0.5,
                           'right_elbow_pitch': -1.0}, lift=lift, restarts=8)
    print('ep', e, 'objects', len(ep['specs']), 'H %.3f lift %.3f' % (sh['H'], lift), 'ready IK err mm', round(err * 1000, 1), 'deg', round(ang, 1), flush=True)
    sim.set_robot({n: q[n] for n in SS.ARM}, lift, head)
    sim.settle(30)
    o = sim.observe()
    for k in ('head', 'wrist'):
        m, d = o[f'{k}_mask'], o[f'{k}_depth']
        print(f'  {k}: mask levels {np.unique(m).tolist()} target px {(m == 255).sum()} other px {(m == 128).sum()} depth valid {(d > 0).mean():.2f} range {d[d > 0].min() if (d > 0).any() else 0}-{d.max()} mm', flush=True)
        dv = (np.clip(d.astype(np.float32) / 1500.0, 0, 1) * 255).astype(np.uint8)
        cv2.imwrite(os.path.join(args.out, f'smoke_e{e}_{k}.png'), np.concatenate([m, dv], 1))
    print('  state', np.round(o['state'], 3).tolist(), flush=True)
if args.window:
    while app.is_running():
        sim.world.step(render=True)
app.close()
