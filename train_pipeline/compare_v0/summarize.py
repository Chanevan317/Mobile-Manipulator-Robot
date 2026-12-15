"""Collect every scene_v0 policy test into one file set (2026-12-14).

Reads   train_pipeline/outputs/compare_v0/eval/<name>/results.json (git-ignored)
Writes  train_pipeline/compare_v0/results_all.json  models (rank, type, inputs, training, verdict) + every test result
        train_pipeline/compare_v0/results_all.csv   one row per test run (open it as a sheet)

Run from the repo root:  python3 train_pipeline/compare_v0/summarize.py
The model descriptions and ranks below are written by hand (REPORT.md, section "Ranking of all models").
"""
import csv
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
EVAL = os.path.join(HERE, '..', 'outputs', 'compare_v0', 'eval')

# rank, type, inputs, training, verdict. Rank 0 = reference, not a policy.
MODELS = {
    'act_pc': (1, 'ACT + point-cloud encoder (64 patches x 32 points, mini PointNet)',
               'scene point cloud xyz + colour, wrist RGB, joints', '40k steps b32, 1 h 50, 4.2 GB, 0.15 s / step, 52 M',
               'BEST: rigorous 225 / 350, best in clutter / camera error / all together. Default model where products stand close.'),
    'act_pc_xyz': (3, 'ACT + point-cloud encoder', 'scene point cloud xyz only (no colour), wrist RGB, joints',
                   '40k steps, 1 h 47', 'Close second (207 / 350); best realrobot (38). Fallback if colour-to-depth '
                   'alignment is bad on the real camera.'),
    'act_pc_md': (4, 'ACT + point-cloud encoder + modality dropout (wrist / colour off 30 % of training samples)',
                  'as act_pc', '40k steps, loss 0.089',
                  '181 / 350: best push (28) but clutter 3, realrobot 19. Dropped.'),
    'act_pc_depthonly': (5, 'ACT + point-cloud encoder', 'scene point cloud xyz only, NO wrist camera, joints',
                         '40k steps, 34 min', 'Best on the easy test (92 / 100) but rigorous 162 / 350: clutter 3, '
                         'realrobot 16. Dropped.'),
    'dp_pc': (6, 'Diffusion Policy + act_pc point-cloud encoder, 2 obs steps, DDIM 10', 'as act_pc',
              '3 h 37; cloud every step (~144 ms / request)', '89 / 100, 28 / 30: no gain over ACT, slow.'),
    'act_base_nodepth': (2, 'ACT (ResNet-18), chunk 100', 'scene RGB, wrist RGB, joints', '40k, 2 h 41, 6.5 GB',
                         'TIE with act_pc: rigorous (6 tests, no camerr) 192 / 300 vs act_pc 182; best push (44) and '
                         'realrobot (43), weak in clutter (17). No depth camera needed.'),
    'act_wrist': (15, 'ACT (ResNet-18), chunk 100', 'wrist RGB, joints (no scene camera)', '40k, 1 h 33, 3.6 GB',
                  'Rigorous (6 tests) 54 / 300, base 4 / 50: drives into the milk and tips it. Not usable alone.'),
    'dp_color': (7, 'Diffusion Policy (LeRobot), DDIM 10', 'scene RGB, wrist RGB, joints', '60k b32, 4 h 03',
                 '85 / 100, 29 / 30: not worth the training time.'),
    'act_base': (8, 'ACT (ResNet-18)', 'scene RGB, depth as a picture, wrist RGB, joints', '40k, 10.1 GB, 0.34 s / step',
                 '83 / 100, 28 / 30: the depth picture does not help.'),
    'act_rgbd': (8, 'ACT, 4-channel ResNet stem', 'scene RGB-D in one image, wrist RGB, joints', '40k, 7.0 GB',
                 '83 / 100, 27 / 30: same as act_base.'),
    'smolvla': (10, 'SmolVLA (vision-language-action, from lerobot/smolvla_base), 450 M',
                'scene, wrist, depth pictures + task text', '20k b32, 6.2 h',
                'Robot fixed: 30 / 30, 20 / 20, but 250 ms per prediction. Only for spoken / written tasks.'),
    'pdp3': (11, 'PocketDP3 (3-D diffusion), 1.7 M', 'point cloud, joints', '60k b128, 75 min',
             'Robot fixed: 30 / 30, 17 / 20 (stalls with open jaws outside the trained range).'),
    'ik_pdp3': (12, 'IK approach, then PocketDP3', 'as pdp3 + camera milk finder', 'as pdp3',
                'Robot fixed: 29 / 30, 17 / 20: same as PDP3 with more parts.'),
    'act_full_old': (13, 'ACT, trained with the robot always at the same spot', 'scene RGB + depth picture, wrist, joints',
                     '40k, ~4 h', 'Robot fixed: 30 / 30, 20 / 20; robot moved: 7 / 30. Overfit to one parking spot.'),
    'act_nodepth_old': (13, 'ACT, trained with the robot always at the same spot', 'scene RGB, wrist, joints', '40k',
                        'Robot fixed: 30 / 30, 20 / 20; robot moved: 16 / 30.'),
    'ik_act': (14, 'IK approach, then ACT', 'RGB + camera milk finder', '40k',
               'Robot fixed: 12 / 30, 14 / 20: knocks the milk over in about half the trials.'),
    'planner_truth': (0, 'Our planner, true milk position (reference)', '-', '-', '30 / 30'),
    'planner_camera': (0, 'Our planner, milk found by the camera (reference)', 'scene RGB-D + OWLv2', '-',
                       'Robot fixed 30 / 30, hard 14 / 20; robot moved 22 / 30, hard moved 20 / 30.'),
}

# eval folder -> (round, test, model, setting). Rounds: r1 robot fixed, clean depth; r5 robot moved + depth noise;
# r6/r7 100 trials + hard 30 (robot moved, noise); rig = rigorous 7 x 50; replan = act_pc with shorter chunks.
RUNS = {
    'act_full': ('r1', 'normal30', 'act_full_old', ''), 'act_nodepth': ('r1', 'normal30', 'act_nodepth_old', ''),
    'smolvla_full': ('r1', 'normal30', 'smolvla', ''), 'pdp3_full': ('r1', 'normal30', 'pdp3', ''),
    'ik_pdp3': ('r1', 'normal30', 'ik_pdp3', ''), 'ik_act': ('r1', 'normal30', 'ik_act', ''),
    'ik_act_truth': ('r1', 'normal30', 'ik_act', 'true milk position'),
    'ik_with_actfull': ('r1', 'normal15', 'act_full_old', 'started from the IK handover pose'),
    'ik_act_n10': ('r1', 'normal15', 'ik_act', 'true position, n_action_steps 10'),
    'ik_act_20k': ('r1', 'normal15', 'ik_act', 'true position, 20k checkpoint'),
    'planner_truth': ('r1', 'normal30', 'planner_truth', ''), 'planner_camera': ('r1', 'normal30', 'planner_camera', ''),
    'hard_act_full': ('r1', 'hard20', 'act_full_old', ''), 'hard_act_nodepth': ('r1', 'hard20', 'act_nodepth_old', ''),
    'hard_smolvla_full': ('r1', 'hard20', 'smolvla', ''), 'hard_pdp3_full': ('r1', 'hard20', 'pdp3', ''),
    'hard_ik_pdp3': ('r1', 'hard20', 'ik_pdp3', ''), 'hard_ik_act': ('r1', 'hard20', 'ik_act', ''),
    'hard_planner_camera': ('r1', 'hard20', 'planner_camera', ''),
    'base_old_act_full': ('r5', 'moved30', 'act_full_old', ''), 'base_old_act_nodepth': ('r5', 'moved30', 'act_nodepth_old', ''),
    'base_act_base': ('r5', 'moved30', 'act_base', ''), 'base_act_base_nodepth': ('r5', 'moved30', 'act_base_nodepth', ''),
    'base_act_rgbd': ('r5', 'moved30', 'act_rgbd', ''), 'base_act_pc': ('r5', 'moved30', 'act_pc', ''),
    'base_planner_camera': ('r5', 'moved30', 'planner_camera', ''),
}
for m in ('act_base', 'act_rgbd', 'act_pc', 'act_pc_xyz', 'act_pc_depthonly', 'dp_color', 'dp_pc'):
    rnd = 'r7' if m in ('act_pc_xyz', 'act_pc_depthonly', 'dp_color', 'dp_pc') else 'r6'
    RUNS[f'n100_{m}'] = (rnd, 'n100', m, '')
    RUNS[f'hardmoved_{m}'] = (rnd, 'hardmoved30', m, '')
RUNS['n100_act_nodepth'] = ('r6', 'n100', 'act_base_nodepth', '')
RUNS['hardmoved_act_nodepth'] = ('r6', 'hardmoved30', 'act_base_nodepth', '')
RUNS['hardmoved_planner'] = ('r6', 'hardmoved30', 'planner_camera', '')
for m in ('act_pc', 'act_pc_xyz', 'act_pc_depthonly', 'act_pc_md'):
    for t in ('base', 'clutter', 'camerr', 'push', 'realrobot', 'far', 'all'):
        RUNS[f'rig_{t}_{m}'] = ('rig', t, m, '')
for m in ('act_wrist', 'act_base_nodepth'):          # run_wrist.sh: no camerr (colour-only models get no camera pose)
    for t in ('base', 'clutter', 'push', 'realrobot', 'far', 'all'):
        RUNS[f'rig_{t}_{m}'] = ('rig', t, m, '')
RUNS['rig_base_act_pc_r10'] = ('replan', 'base', 'act_pc', 'n_action_steps 10')
RUNS['rig_push_act_pc_r10'] = ('replan', 'push', 'act_pc', 'n_action_steps 10')
RUNS['rig_push_act_pc_r20'] = ('replan', 'push', 'act_pc', 'n_action_steps 20, stopped after 18 trials')

ROUNDS = {
    'r1': 'robot fixed, clean depth (2026-12-04 .. 06); normal = milk +-3 cm / +-15 deg seed 1000, hard = +-5 cm / +-25 deg seed 2000',
    'r5': 'robot moved +-5 cm / +-5 deg + depth noise, 30 trials seed 1000 (2026-12-07 .. 08)',
    'r6': 'robot moved + noise: 100 trials seed 3000 + hard moved 30 seed 2000 (2026-12-08)',
    'r7': 'round 7 challengers, same tests as r6 (2026-12-09 .. 10)',
    'rig': 'rigorous: 7 tests x 50, seed 4000, robot moved + noise (2026-12-10 .. 12): base, clutter (a product each side), '
           'camerr (camera pose off 1 cm / 1.5 deg), push (milk pushed 2.5 cm at 1 s), realrobot (67 ms delay + 1 deg '
           'joint error), far (milk +-5 cm / +-25, robot +-8 cm / +-8), all (clutter + camerr + push + realrobot)',
    'replan': 'act_pc with a new prediction every 10 / 20 steps instead of 100 (rigorous base / push placements)',
}


def score(name):
    d = json.load(open(os.path.join(EVAL, name, 'results.json')))
    t = d['trials'] if isinstance(d, dict) else d
    return sum(bool(x.get('success')) for x in t), len(t), [bool(x.get('success')) for x in t]


runs = []
for name, (rnd, test, model, setting) in RUNS.items():
    if not os.path.exists(os.path.join(EVAL, name, 'results.json')):
        print('missing', name)
        continue
    s, n, per = score(name)
    runs.append(dict(round=rnd, test=test, model=model, setting=setting, success=s, trials=n, eval_dir=name,
                     per_trial=per))

rig = {m: sum(r['success'] for r in runs if r['round'] == 'rig' and r['model'] == m)
       for m in ('act_pc', 'act_pc_xyz', 'act_pc_md', 'act_pc_depthonly', 'act_wrist', 'act_base_nodepth')}
models = [dict(name=k, rank=v[0], type=v[1], inputs=v[2], training=v[3], verdict=v[4],
               rigorous_total=rig.get(k) or None) for k, v in MODELS.items()]
models.sort(key=lambda m: (m['rank'] == 0, m['rank']))

out = dict(task='scene_v0: pick the milk carton off shelf board 1 and pull it out (up > 15 mm, out > 50 mm, '
                'tilt < 30 deg, held 1 s)', rounds=ROUNDS, models=models, runs=runs)
with open(os.path.join(HERE, 'results_all.json'), 'w') as f:
    json.dump(out, f, indent=1)
with open(os.path.join(HERE, 'results_all.csv'), 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['round', 'test', 'model', 'rank', 'setting', 'success', 'trials', 'rate', 'eval_dir'])
    for r in runs:
        w.writerow([r['round'], r['test'], r['model'], MODELS[r['model']][0], r['setting'], r['success'], r['trials'],
                    f"{r['success'] / r['trials']:.2f}", r['eval_dir']])
print(f'{len(runs)} runs, {len(models)} models; rigorous totals {rig}')
