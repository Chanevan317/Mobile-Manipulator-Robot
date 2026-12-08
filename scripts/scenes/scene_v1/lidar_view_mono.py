"""The EasyMech robot's two corner lidars in the store scene (scene_v1), rays drawn live, for looking only.

The full wheeled robot (prototype_mono_easymech, mecanum rollers simulated, so its own wheels block rays as on the real
one) drives a loop of stations with the arm folded. Each lidar casts --rays rays round its scan plane (over the
floor, from the URDF frames lidar_*_scan, read from the sim every frame) against the
PhysX collision shapes:
  first lidar (by name): cyan, second: orange, each ray drawn up to what it hits (white dot); a ray that hits nothing within
  --range is drawn faint. Rays stopping on the robot itself (wheels, chassis, brackets) are each lidar's blind part.

    OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python scripts/scenes/scene_v1/lidar_view_mono.py
    ... --route home,shelf_b1_milk_b01,table_yogurt_a01,home   stations to drive (looped until the window is closed)
    ... --still                                               stay at home, no driving
    ... --random [--stay 2 --seed 1]                          product station to product station at random, until closed
    ... --rays 360 --range 4.0 --alpha 0.35     (ray opacity)
"""
import argparse, math, os, sys
here = os.path.dirname(os.path.abspath(__file__))
os.environ.setdefault('MM_LAYOUT', 'prototype_mono_easymech')      # before stations_mono / mono_poses are imported
sys.path.insert(0, os.path.join(here, '..', '..', 'common')); import repo_paths as RP   # every script folder + repo paths
ap = argparse.ArgumentParser()
ap.add_argument('--route', default='home,rack_b0_boxedCereal_l01,shelf_b1_milk_b01,shelf2_b1_ketchup_c01,table_yogurt_a01,home')
ap.add_argument('--still', action='store_true', help='stay at home (no driving)')
ap.add_argument('--random', action='store_true', help='drive to random product stations (never the same twice in a row), until closed')
ap.add_argument('--stay', type=float, default=2.0, help='--random: seconds at each station')
ap.add_argument('--seed', type=int, default=None, help='--random: random sequence (default: different every run)')
ap.add_argument('--rays', type=int, default=360, help='rays per lidar per turn')
ap.add_argument('--range', type=float, default=4.0, help='max range, m')
ap.add_argument('--alpha', type=float, default=0.2, help='ray opacity 0..1 (rays that hit nothing: a third of it)')
ap.add_argument('--scan_every', type=int, default=3, help='cast + draw the rays every Nth step (1 = every 1/60 s; the casts are slow Python)')
ap.add_argument('--physics_hz', type=int, default=240, help='240 (the mecanum rollers need it: at 120 the robot got stuck mid-drive)')
ap.add_argument('--render_every', type=int, default=1, help='draw every Nth frame only (2 = faster sim)')
ap.add_argument('--headless', action='store_true', help='quick check: prints the hit counts')
ap.add_argument('--duration', type=float, default=0.0, help='--still: seconds to run (0 = until the window is closed)')
args = ap.parse_args()
LAYOUT = os.environ['MM_LAYOUT']
COLOURS = [(0.10, 0.85, 0.95, 0.9), (1.00, 0.55, 0.10, 0.9), (0.6, 1.0, 0.3, 0.9), (1.0, 0.3, 0.8, 0.9)]   # per lidar, in URDF order
R_BODY = 0.042                                    # rays start just outside the lidar's own body (r 38 mm)

import stations_mono as ST
st = ST.load()
names = args.route.split(',')
unknown = [n for n in names if n not in st]
if unknown:
    sys.exit(f'unknown station(s): {unknown}')

import scene_robot as R
app = R.start_app(args.headless)
import numpy as np
import carb, omni.usd
from isaacsim.core.prims import SingleXFormPrim
from isaacsim.core.utils.extensions import enable_extension
from omni.physx import get_physx_scene_query_interface
enable_extension('isaacsim.util.debug_draw'); app.update()
from isaacsim.util.debug_draw import _debug_draw
draw = _debug_draw.acquire_debug_draw_interface()

task, items, watch = R.load(app, args.headless, urdf=RP.urdf(LAYOUT), wheels=True, layout=LAYOUT,
                            physics_hz=args.physics_hz, render_every=args.render_every)
stage = omni.usd.get_context().get_stage()
scan_prims = {}                                   # every lidar_*_scan frame of the robot (whatever the layout has)
for p in stage.Traverse():
    n = p.GetName()
    if n.startswith('lidar_') and n.endswith('_scan') and n[:-5] not in scan_prims:
        scan_prims[n[:-5]] = SingleXFormPrim(str(p.GetPath()))
if not scan_prims:
    print('no lidar_*_scan frames in this robot', flush=True); app.close(); sys.exit(1)
LIDARS = [(n, COLOURS[k % len(COLOURS)]) for k, n in enumerate(sorted(scan_prims))]
print('lidars:', ', '.join(f'{n} ({"cyan" if k == 0 else "orange" if k == 1 else "other"})' for k, (n, _) in enumerate(LIDARS)), flush=True)
robot_root = task.art_path.rsplit('/', 1)[0] if task.art_path.count('/') > 1 else task.art_path
sq = get_physx_scene_query_interface()
ang = np.linspace(0.0, 2 * math.pi, args.rays, endpoint=False)
stats = {}


def scan():
    starts, ends, cols, sizes, pts = [], [], [], [], []
    for name, col in LIDARS:
        pos, q = scan_prims[name].get_world_pose()
        w, x, y, z = [float(v) for v in q]
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        o = [float(v) for v in pos]; n_self = n_obj = n_free = 0
        for a in ang:
            d = (math.cos(yaw + a), math.sin(yaw + a), 0.0)
            s = (o[0] + R_BODY * d[0], o[1] + R_BODY * d[1], o[2])
            h = sq.raycast_closest(carb.Float3(*s), carb.Float3(*d), args.range)
            if h['hit']:
                p = h['position']; p = (p[0], p[1], p[2])
                starts.append(s); ends.append(p); cols.append((col[0], col[1], col[2], args.alpha)); sizes.append(1.5); pts.append(p)
                if str(h['rigidBody']).startswith(robot_root) or str(h['collision']).startswith(robot_root):
                    n_self += 1
                else:
                    n_obj += 1
            else:
                starts.append(s); ends.append((s[0] + args.range * d[0], s[1] + args.range * d[1], s[2]))
                cols.append((col[0], col[1], col[2], args.alpha / 3)); sizes.append(1.0); n_free += 1
        stats[name] = (n_self, n_obj, n_free)
    draw.clear_lines(); draw.clear_points()
    draw.draw_lines(starts, ends, cols, sizes)
    if pts:
        draw.draw_points(pts, [(1.0, 1.0, 1.0, min(1.0, 2 * args.alpha))] * len(pts), [5.0] * len(pts))


step = task.step_once
count = [0]
def step_and_scan():
    step(); count[0] += 1
    if count[0] % max(1, args.scan_every) == 0:
        scan()
    if count[0] % 240 == 0:
        print('  '.join(f'{n}: {a} rays on the robot ({100 * a / args.rays:.0f} % blind), {b} on the store, {c} free'
                        for n, (a, b, c) in stats.items()), flush=True)
task.step_once = step_and_scan

if args.random:
    import random
    rng = random.Random(args.seed)
    pool = [n for n, s_ in st.items() if s_.get('product') and 'x' in s_]
    print(f'random drive over {len(pool)} product stations', flush=True)
    here = 'home'
    while app.is_running():
        nxt = rng.choice([n for n in pool if n != here])
        print(f'[{task.t:7.1f} s] {here} -> {nxt}', flush=True)
        R.leg(task, st, here, nxt); here = nxt
        task.wait(args.stay)
        if args.headless and task.t > (args.duration or 60):
            break
elif args.still:
    t_end = task.t + args.duration if args.duration > 0 else float('inf')
    while app.is_running() and task.t < t_end:
        task.step_once()
else:
    while app.is_running():
        for a, b in zip(names[:-1], names[1:]):
            if not app.is_running():
                break
            R.leg(task, st, a, b)
        if args.headless or names[0] != names[-1]:
            break
app.close()
