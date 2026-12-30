"""Collect outputs/shape_v0/eval/*/ -> outputs/shape_v0/summary.json + a printed table.

    python train_pipeline/shape_v0/summarize.py

Per run: success, success on trials the planner could plan, failure reasons, network time per prediction, and
smoothness of the commanded arm joints (6 arm joints, rad; 30 fps), over the first 4 s (the reach + grasp, where
every run moves):
  jerk      median |third difference| x fps^3 (rad/s^3), averaged over joints: lower = smoother
  jump p99  99th percentile of |frame-to-frame command change| (rad/frame): large = sudden steps
  chunk     mean step at frames right after a new prediction / mean step elsewhere: ~1 = no chunk seams
  path      arm joint path length of the measured state until success / end (rad)
  pause %   frames before success with all arm joints slower than 0.03 rad/s (hesitation)
"""
import glob
import json
import os
import sys

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
FPS = 30
WIN = 4 * FPS


def smooth(p):
    a = np.asarray(p['action'], np.float64)
    if a.ndim < 2 or len(a) < 3: return {}
    a = a[:, :6]
    s = np.asarray(p['state'], np.float64)[:, :6]
    if len(a) < 8:
        return None
    w = a[:WIN]
    d1 = np.abs(np.diff(w, axis=0))
    jerk = float(np.mean(np.median(np.abs(np.diff(w, 3, axis=0)), axis=0)) * FPS ** 3)
    step = d1.max(1)
    pr = np.asarray(p['predicted'], bool)[1:len(w)]
    after = step[pr[:len(step)]] if pr.any() else np.array([])
    other = step[~pr[:len(step)]]
    chunk = float(after.mean() / max(other.mean(), 1e-6)) if len(after) and len(other) else float('nan')
    v = np.abs(np.diff(s, axis=0)).max(1) * FPS
    return dict(jerk=jerk, jump99=float(np.percentile(d1, 99)), chunk=chunk,
                path=float(np.abs(np.diff(s, axis=0)).sum()), pause=float(np.mean(v < 0.03) * 100))


def run_stats(d):
    r = json.load(open(os.path.join(d, 'results.json')))
    T = r['trials']
    paths = dict(np.load(os.path.join(d, 'paths.npz'), allow_pickle=True)) if os.path.exists(os.path.join(d, 'paths.npz')) else {}
    ok = [t for t in T if t['success']]
    reach = [t for t in T if t.get('planner_reachable')]
    reasons = {}
    for t in T:
        if not t['success']:
            reasons[t['reason']] = reasons.get(t['reason'], 0) + 1
    sm = [smooth(paths[f"t{t['trial']}"].item()) for t in T if f"t{t['trial']}" in paths]
    sm = [x for x in sm if x]
    agg = {k: float(np.nanmedian([x[k] for x in sm])) for k in sm[0]} if sm else {}
    by = {}
    for t in T:
        k = f"{t.get('kind')}/{t.get('shape')}"
        by.setdefault(k, [0, 0]); by[k][1] += 1; by[k][0] += int(t['success'])
    ms = [t['policy_ms'] for t in T if t.get('policy_ms')]
    return dict(name=r['name'], split=r['split'], n=len(T), success=len(ok), reachable=len(reach),
                success_reachable=sum(t['success'] for t in reach), reasons=reasons, by_shape=by,
                policy_ms=float(np.median(ms)) if ms else None, smooth=agg, success_ids=[t['trial'] for t in ok])


def main():
    runs = [run_stats(d) for d in sorted(glob.glob(os.path.join(REPO, 'outputs', 'shape_v0', 'eval', '*')))
            if os.path.exists(os.path.join(d, 'results.json')) and (len(sys.argv) < 2 or any(a in d for a in sys.argv[1:]))]
    json.dump(runs, open(os.path.join(REPO, 'outputs', 'shape_v0', 'summary.json'), 'w'), indent=1)
    print(f"{'run':28s} {'split':7s} {'success':>9s} {'reachable':>11s} {'ms':>6s} {'jerk':>7s} {'jump99':>7s} {'chunk':>6s} {'path':>6s} {'pause%':>6s}  failures")
    for r in runs:
        s = r['smooth']
        print(f"{r['name']:28s} {r['split']:7s} {r['success']:4d}/{r['n']:<4d} {r['success_reachable']:5d}/{r['reachable']:<5d} "
              f"{(r['policy_ms'] or 0):6.0f} {s.get('jerk', float('nan')):7.2f} {s.get('jump99', float('nan')):7.4f} "
              f"{s.get('chunk', float('nan')):6.2f} {s.get('path', float('nan')):6.2f} {s.get('pause', float('nan')):6.1f}  {r['reasons']}")


if __name__ == '__main__':
    main()
