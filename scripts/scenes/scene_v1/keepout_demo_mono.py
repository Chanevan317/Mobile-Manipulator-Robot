"""Forbidden-zone test + demo (keepout.py) for the EasyMech robot in the store scene (scene_v1), robot at home.

The zones (one box round each lidar + guard) are drawn as red boxes. The arm is then COMMANDED into the front-left zone
two ways; proto_task.Task.step_once must hold it at the edge:
  1. hand down, straight down onto the lidar (target: fingertips 4 cm under the zone's top)
  2. hand down at low height, sideways from in front of the robot toward the lidar
After each: the arm's measured position (fingertips vs the zone), whether a FORBIDDEN ZONE stop was logged, and whether
it can still move away (out of a zone is always allowed). Prints PASS / FAIL per test. In a window it repeats until closed.

    OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python scripts/scenes/scene_v1/keepout_demo_mono.py
    ... --headless   (one round, results only)
"""
import argparse, math, os, sys
here = os.path.dirname(os.path.abspath(__file__))
os.environ.setdefault('MM_LAYOUT', 'prototype_mono_easymech')
sys.path.insert(0, os.path.join(here, '..', '..', 'common')); import repo_paths as RP   # every script folder + repo paths
ap = argparse.ArgumentParser()
ap.add_argument('--headless', action='store_true')
args = ap.parse_args()
LAYOUT = os.environ['MM_LAYOUT']

import scene_robot as R
app = R.start_app(args.headless)
import numpy as np
from isaacsim.core.utils.extensions import enable_extension
enable_extension('isaacsim.util.debug_draw'); app.update()
from isaacsim.util.debug_draw import _debug_draw
import keepout as KO, scara_ik as K, mono_poses as MP
draw = _debug_draw.acquire_debug_draw_interface()

task, items, watch = R.load(app, args.headless, urdf=RP.urdf(LAYOUT), layout=LAYOUT)
task.settle_cap = 3.0
ZONES = KO.zones(LAYOUT)
assert ZONES, 'no forbidden zones for this layout'
zfl = dict(ZONES)['lidar_front_left']
P_DOWN = math.radians(89)


def to_world(p):
    bp, byaw = task.base_pose()
    c, s = math.cos(byaw), math.sin(byaw)
    return (float(bp[0]) + c * p[0] - s * p[1], float(bp[1]) + s * p[0] + c * p[1], float(bp[2]) + p[2])


def draw_zones(hit=None):
    draw.clear_lines()
    S, E, C, W = [], [], [], []
    for n, (x0, x1, y0, y1, z0, z1) in ZONES:
        col = (1.0, 0.1, 0.1, 1.0) if n == hit else (1.0, 0.25, 0.2, 0.6)
        P = [(x, y, z) for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)]
        for a, b in ((0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)):
            S.append(to_world(P[a])); E.append(to_world(P[b])); C.append(col); W.append(3.0 if n == hit else 2.0)
    draw.draw_lines(S, E, C, W)


def tips_base():
    """Fingertip point (base frame, m) and the arm's MEASURED joints (arm_now() is the commanded goal)."""
    qm = task.robot.get_joint_positions()
    qa = {k: float(qm[task.idx[f'left_{k}']]) for k in ('shoulder_pan', 'elbow_pan', 'wrist_pan', 'wrist_pitch', 'wrist_roll')}
    qa['lift'] = float(qm[task.idx['lift']])
    x, y, z, yaw = K.fk('left', qa)
    th = qa.get('wrist_pitch', 0.0)
    return np.array([x + KO.TIP * math.cos(th) * math.cos(yaw), y + KO.TIP * math.cos(th) * math.sin(yaw), z - KO.TIP * math.sin(th)]), qa


def ik(x, y, z, yaw):
    for e in (1, -1):
        q = K.ik('left', x, y, z, yaw, P_DOWN, elbow=e)
        if q:
            return e
    return None


def line(a, b):
    e = ik(*a[:3], a[3]) or ik(*b[:3], b[3])
    task.cart_move('left', (*a, P_DOWN), (*b, P_DOWN), e)


def test(name, start, target, back):
    """Move to start (outside), command a straight line to target (inside), then back out."""
    n0 = len(task.keepout_log)
    task.joint_move('left', {**K.ik('left', *start[:3], start[3], P_DOWN, elbow=ik(*start[:3], start[3])), 'wrist_roll': 0.0})
    draw_zones()
    print(f'\n--- {name}: commanding the fingertips to {np.round(np.array(target[:3]) - [0, 0, KO.TIP], 3)} (inside the zone)', flush=True)
    try:
        line(start, target)
    except RuntimeError as ex:
        print('   (IK)', ex)
    task.wait(0.5)
    tip, qa = tips_base()
    held = len(task.keepout_log) > n0
    d = KO.depth(LAYOUT, {**qa, 'jaw': 0.0})
    x0, x1, y0, y1, z0, z1 = zfl
    inside_box = x0 < tip[0] < x1 and y0 < tip[1] < y1 and z0 < tip[2] < z1
    draw_zones('lidar_front_left' if held else None)
    task.q_goal[:] = task.q_cmd                      # the held command becomes the goal (as a planner / policy would replan)
    task.wait(1.0)
    print(f'   stop logged: {held};  fingertips at {np.round(tip, 3)} (zone x {x0:.3f}..{x1:.3f}, y {y0:.3f}..{y1:.3f}, top {z1:.3f}); '
          f'inside the zone: {inside_box}; arm model depth {d * 1000:.1f} mm', flush=True)
    t0 = len(task.keepout_log)
    line(tuple(tip[:2]) + (tip[2] + KO.TIP, target[3]), back)
    tip2, _ = tips_base()
    moved = float(np.linalg.norm(tip2 - tip))
    ok = held and not inside_box and d <= 0.002 and moved > 0.03 and len(task.keepout_log) == t0
    print(f'   moved back out {moved * 1000:.0f} mm, no new stop: {len(task.keepout_log) == t0}   -> {"PASS" if ok else "FAIL"}', flush=True)
    draw_zones()
    return ok


lx, ly = 0.275, 0.19                                   # front-left lidar (urdf_build EM_LIDAR)
top = zfl[5]
TESTS = [('1. straight down onto the front-left lidar', (lx, ly, top + 0.10, math.pi / 2), (lx, ly, top - 0.04 + KO.TIP, math.pi / 2),
          (lx, ly, top + 0.12, math.pi / 2)),
         ('2. sideways at low height, from in front', (0.40, 0.05, 0.22, math.pi / 4), (0.29, 0.17, 0.22, math.pi / 4), (0.40, 0.05, 0.28, math.pi / 4))]
rounds = 0
while app.is_running():
    rounds += 1
    print(f'\n===== round {rounds}', flush=True)
    res = [test(*t) for t in TESTS]
    task.joint_move('left', {'lift': MP.STOW['lift'], **{k: v for k, v in MP.STOW.items() if k != 'lift'}})
    print(f'round {rounds}: {sum(res)}/{len(res)} PASS', flush=True)
    if args.headless:
        break
app.close()
