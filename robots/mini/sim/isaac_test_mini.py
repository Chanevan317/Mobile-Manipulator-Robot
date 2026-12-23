"""Isaac Sim tests for the mini robot (like the big robot's scripts/robot_tests/isaac_joint_test.py), base fixed.
  sweep (default): every driven joint alone, home -> lower limit -> upper limit -> home (the 6 gripper joints as one 'jaw')
  --hold: 4 poses held 30 s each under gravity (both arms), error + drift per joint
Pass: reached within 3 deg (2 mm for the lift) of each limit, back home within that, no NaN; hold drift < 1 deg, error < 3 deg.
Gains: mini_drives.py. Run (ask first, it takes a few minutes):
  OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 conda run --no-capture-output -n env_isaaclab python sim/isaac_test_mini.py --headless [--hold]"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import argparse, os, sys, math, csv
here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(here, '..', '..', 'scripts', 'common')); sys.path.insert(0, here)
ap = argparse.ArgumentParser()
ap.add_argument('--headless', action='store_true')
ap.add_argument('--hold', action='store_true')
ap.add_argument('--hold_s', type=float, default=30.0)
ap.add_argument('--joint', default='', help='sweep only joints whose name contains this text')
args = ap.parse_args()
import sim_app
app = sim_app.start(args.headless)
import numpy as np, omni.kit.commands, omni.usd
from pxr import UsdLux, Sdf, UsdPhysics
from isaacsim.asset.importer.urdf import _urdf
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation as Articulation
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.stage import add_reference_to_stage
import mini_drives

world = World(stage_units_in_meters=1.0, physics_dt=1 / 240.0, rendering_dt=1 / 60.0)
world.scene.add_ground_plane()
stage = omni.usd.get_context().get_stage()
UsdLux.DistantLight.Define(stage, Sdf.Path('/DistantLight')).CreateIntensityAttr(3000)
_, cfg = omni.kit.commands.execute('URDFCreateImportConfig')
cfg.merge_fixed_joints = False; cfg.fix_base = True; cfg.make_default_prim = True
cfg.self_collision = False; cfg.import_inertia_tensor = True; cfg.convex_decomp = False; cfg.distance_scale = 1.0
cfg.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
usd = os.path.join(here, 'usd', 'mini_test.usd'); os.makedirs(os.path.dirname(usd), exist_ok=True)
omni.kit.commands.execute('URDFParseAndImportFile', urdf_path=os.path.join(here, 'mini.urdf'), import_config=cfg, dest_path=usd)
top = '/mini'
add_reference_to_stage(usd_path=usd, prim_path=top)
roots = [str(p.GetPath()) for p in stage.Traverse() if str(p.GetPath()).startswith(top + '/') and p.HasAPI(UsdPhysics.ArticulationRootAPI)]
assert len(roots) == 1, roots
print('drives', mini_drives.apply(stage, top))
robot = world.scene.add(Articulation(prim_path=roots[0], name='mini'))
world.reset(); robot.initialize()

names = list(robot.dof_names); n = len(names)
props = robot.dof_properties
lower = np.array(props['lower'], float); upper = np.array(props['upper'], float); vmax = np.array(props['maxVelocity'], float)
GRIP = ('crank_a', 'crank_b', 'rocker_a', 'rocker_b', 'finger_a', 'finger_b')
grip = {s: [i for i, nm in enumerate(names) if nm.startswith(s + '_') and nm.split('_', 1)[1] in GRIP] for s in ('left', 'right')}
home = np.clip(np.zeros(n), lower, upper)
HZ = 60; SUB = max(1, round((1.0 / HZ) / world.get_physics_dt()))


def tick():
    if args.headless:
        for _ in range(SUB): world.step(render=False)
    else:
        world.step(render=True)


def send(q):
    robot.apply_action(ArticulationAction(joint_positions=q, joint_indices=np.arange(n)))


def sweep(idx, lo, hi):
    """idx: list of joint indices moved together (the jaw group), the first one is reported"""
    i0 = idx[0]
    robot.set_joint_positions(home); robot.set_joint_velocities(np.zeros(n))
    for _ in range(30): send(home); tick()
    log = []
    cur = home[i0]
    for tgt in (lo, hi, home[i0]):
        dist = abs(tgt - cur)
        secs = max(1.5, math.pi / 2 * dist / (0.8 * vmax[i0])) if np.isfinite(vmax[i0]) and vmax[i0] > 0 else 1.5
        steps = int(secs * HZ)
        for k in range(steps + HZ // 2):
            s = 0.5 - 0.5 * math.cos(math.pi * min(1.0, (k + 1) / steps))
            c = cur + (tgt - cur) * s
            q = home.copy(); q[idx] = c
            send(q); tick()
            a = robot.get_joint_positions()
            log.append((c, a[i0], bool(np.all(np.isfinite(a)))))
            if not app.is_running(): return None
        cur = tgt
    return log


rows = []
if not args.hold:
    jobs = []
    for i, nm in enumerate(names):
        if 'roller' in nm or nm.startswith('wheel'): continue
        side = nm.split('_', 1)[0]
        if side in grip and i in grip[side]:
            if i == grip[side][0]: jobs.append((f'{side}_gripper (6 joints)', grip[side]))
            continue
        jobs.append((nm, [i]))
    jobs = [j for j in jobs if args.joint in j[0]]
    print(f'\nsweeping {len(jobs)} joints\n')
    for label, idx in jobs:
        i0 = idx[0]; lo, hi = lower[i0], upper[i0]
        log = sweep(idx, lo, hi)
        if log is None: break
        cmd = np.array([l[0] for l in log]); act = np.array([l[1] for l in log]); fin = all(l[2] for l in log)
        lin = names[i0] == 'lift'
        unit, sc, tol = ('mm', 1000.0, 2.0) if lin else ('deg', 180 / math.pi, 3.0)
        rlo, rhi = act.min() * sc, act.max() * sc; merr = np.abs(cmd - act).max() * sc; eerr = abs(act[-1] - home[i0]) * sc
        st = 'BLEW UP' if not fin else 'SHORT OF LIMIT' if (rlo > lo * sc + tol or rhi < hi * sc - tol) else \
             'DOES NOT RETURN' if eerr > tol else 'LAGS' if merr > 4 * tol else 'OK'
        rows.append(dict(joint=label, unit=unit, limit_lo=round(lo * sc, 1), limit_hi=round(hi * sc, 1), reached_lo=round(rlo, 1),
                         reached_hi=round(rhi, 1), max_tracking_error=round(merr, 2), final_error=round(eerr, 2), status=st))
        print(f'{label:30s} {unit:3s} limit [{lo*sc:7.1f},{hi*sc:7.1f}]  reached [{rlo:7.1f},{rhi:7.1f}]  max err {merr:6.2f}  '
              f'end err {eerr:5.2f}  {st}', flush=True)
else:
    D = math.pi / 180

    def pose(lift=0.0, **kw):
        q = home.copy()
        if 'lift' in names: q[names.index('lift')] = lift
        for side, sg in (('left', 1), ('right', -1)):
            for j, v in kw.items():
                k = f'{side}_{j}'
                if k in names: q[names.index(k)] = v * D * (sg if j in ('shoulder_roll', 'wrist_pan') else 1)
        return np.clip(q, lower, upper)
    poses = {'zero (arms hanging)': pose(),
             'stretched forward (lift top)': pose(lift=float(upper[names.index('lift')]) if 'lift' in names else 0.0, shoulder_pitch=-90),
             'out to the side (roll 90)': pose(lift=0.3, shoulder_roll=90),
             'folded (elbow -100, wrist pitched)': pose(lift=0.3, shoulder_pitch=-60, elbow_pitch=-100, forearm_roll=45, wrist_pitch=60)}
    watch = [i for i, nm in enumerate(names) if 'roller' not in nm and not nm.startswith('wheel') and not any(i in g for g in grip.values())]
    for label, q in poses.items():
        robot.set_joint_positions(q); robot.set_joint_velocities(np.zeros(n))
        q1 = None; peak = np.zeros(n); fin = True
        for k in range(int(args.hold_s * HZ)):
            send(q); tick()
            a = robot.get_joint_positions(); fin = fin and bool(np.all(np.isfinite(a)))
            if k == HZ: q1 = a.copy()
            if q1 is not None: peak = np.maximum(peak, np.abs(a - q1))
            if not app.is_running(): break
        a = robot.get_joint_positions()
        print(f'\nhold {args.hold_s:.0f} s: {label}')
        for i in watch:
            lin = names[i] == 'lift'
            sc, unit = (1000.0, 'mm') if lin else (180 / math.pi, 'deg')
            err = abs(a[i] - q[i]) * sc; dr = peak[i] * sc
            st = 'BLEW UP' if not fin else 'DRIFTS' if dr > 1.0 else 'SAGS' if err > (2.0 if lin else 3.0) else 'OK'
            print(f'  {names[i]:24s} {unit:3s} target {q[i]*sc:7.1f}  error {err:6.2f}  drift {dr:6.3f}  {st}')
            rows.append(dict(pose=label, joint=names[i], unit=unit, target=round(q[i] * sc, 1), error=round(err, 3), drift=round(dr, 4), status=st))

out = os.path.join(here, 'reports', 'isaac_hold_report.csv' if args.hold else 'isaac_sweep_report.csv')
with open(out, 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else ['joint']); w.writeheader(); w.writerows(rows)
bad = [r for r in rows if r['status'] != 'OK']
print(f'\n{len(rows) - len(bad)}/{len(rows)} OK. Report: {out}')
for r in bad: print('  needs a look:', r.get('pose', ''), r['joint'], '-', r['status'])
app.close()
