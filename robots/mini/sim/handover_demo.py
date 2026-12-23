"""Mini robot grasp + handover loop in Isaac Sim (user 2026-12-17; sped up 2026-12-18): a real product (SimReady chocolate
bar, 15 x 60 x 165 mm, 90 g) stands upright on the real stainless table (scene_v1's table, top 0.85 m, front edge 0.36 m).
Odd cycles: the LEFT arm picks it from the top (30 mm under it), holds it out at the handover with its hand tilted 50 deg
toward the right arm (the bar tilts with it); the RIGHT lines its hand up with the bar, grips it 45 mm lower from the side,
the left lets go; the right carries it to its side, its hand level and pointing 30 deg outward, turned so the bar stands
within ~1 deg (it tips at 5 deg on its 15 mm edge), the lift lowering the last ~2 cm; it lets go and backs off 3 cm.
Even cycles, the other way: the RIGHT picks it again with the same side grip, presents it at the handover exactly as
planned (it measures how the bar sits in its jaws), the LEFT takes it by the top and stands it up on its side from
above. Picker and placer swap every cycle; each arm keeps its grip, so no hand turns next to a standing bar.
The arms work at the same time: each runs its own script (a generator, one step per frame), synchronised by events
(picker at the handover, receiver has it, picker clear). Moves are smooth joint paths through IK points solved first,
timed from the servo limits (MINI_SPEED = fraction used at the peak, default 0.8: 2.35 rad/s geared, 4.7 direct).
Speed (20 cycles): ~9.5 s per cycle (one placement), ~19 s for a full left -> right -> left loop; the first slow
version took ~55 s per cycle. IK planning runs in 2 worker processes (mini_plan.py, forked before Isaac starts): done
in the sim loop it froze the window for up to ~20 s, in a thread it crawled (the physics step holds Python's global
lock). The next move is planned while the current one runs; answers are reused as seeds (the loop repeats). Runs until a cycle fails, --cycles N, or the window closes.

Why this shape: each hand reaches hand-down only on its own side (inward shoulder roll stops at -5 deg); a level hand
reaches only a thin band (z ~0.97-1.00 at lift 0.80 (0.72 before the torso moved 82 mm down the carriage): the lift drops the last ~2 cm and moves while backing off); hand-down
reach fades above z ~1.05. Handover / place / pick were searched offline with mini_ik.

Sim notes: PhysX averaged the pads' friction (1.0) with the bar's: the grip held almost no twist and the bar swung about
the jaw axis; the pad material now uses frictionCombineMode 'max' (MINI_COMBINE). Open just free of the bar (21 mm)
before backing off: opening wide at once, the pads dragged it over. The bar collides as its bounding box. A hand swept
fast through a waypoint lags and its fingers swing wide: stop at waypoints next to the bar. At the handover the bar
slowly turns in the holding jaws (up to ~15 deg a second): the receiver measures it again 25 mm before it closes. MINI_DEBUG=1 prints a timeline.

Poses come from mini_ik.py (IK on mini.urdf). Every grasp is planned from where the bar really is. Base fixed,
self-collision off (as view_mini.py).
Run: OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python sim/handover_demo.py [--headless] [--cycles N] [--loop]"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import argparse
import time, os, sys, math
import xml.etree.ElementTree as ET
here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.abspath(os.path.join(here, '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'scripts', 'common'))
ap = argparse.ArgumentParser()
ap.add_argument('--headless', action='store_true')
ap.add_argument('--loop', action='store_true', help='keep the window open after the run (the scene stays)')
ap.add_argument('--cycles', type=int, default=0, help='stop after N cycles (0 = until a cycle fails or the window closes)')
ap.add_argument('--mass', type=float, default=0.09, help='product mass, kg (user: under 100 g)')
args = ap.parse_args()
# IK planning runs in 2 worker processes (mini_plan.py), forked now, before Isaac starts: planned in the sim loop it froze
# the window for seconds, and in a thread it crawled (the physics step holds Python's global lock)
sys.path.insert(0, here)
import multiprocessing as mp, concurrent.futures as cf
import mini_plan
POOL = cf.ProcessPoolExecutor(max_workers=2, mp_context=mp.get_context('fork'), initializer=mini_plan.die_with_parent)
[f_.result() for f_ in [POOL.submit(mini_plan.ping) for _ in range(2)]]
import sim_app
app = sim_app.start(args.headless)
import numpy as np, omni.kit.commands, omni.usd
from pxr import Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Sdf, Gf, PhysxSchema
from isaacsim.asset.importer.urdf import _urdf
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation as Articulation
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.stage import add_reference_to_stage
sys.path.insert(0, here)
sys.path.insert(0, os.path.join(REPO, 'scripts', 'scenes', 'scene_v1', 'lib'))
import mini_drives, mini_ik
import scene as S, assets as SA

DEG = math.pi / 180
PRODUCT = 'food_processed_chocolate_e01'
LIFT = 0.802                                  # (0.72 + 82 mm: torso lower on the carriage, 2026-12-18) the lift stays here: pick, handover and place all reach from it (mini_ik search)
HAND = (0.46, 0.00, 1.00, 50.0)               # handover (picker = left; mirrored in y for the right): the picker's TCP x, y, z and
                                              # its hand's tilt (deg from straight down, toward the receiver; the bar tilts with
                                              # it). The receiver lines its hand up with the bar (hand x along it), pointing at the
                                              # picker's side and 50 deg down. Offline search (mini_ik): 0.0 mm / 0.0 deg for both
GRIP_A, GRIP_B = 0.030, 0.075                 # picker / receiver TCP under the bar's top: the receiver grips above its centre
                                              # (B's fingers end 17 mm under A's pads)
PLACE_YAW = 30.0                              # the placing hand points this far outward (deg): reaches low there, and the
                                              # same arm's next pick from above (jaws across the bar, as placed) is exact
SPOT_Y = 0.20                                 # the bar stands at (0.45, +-0.20): left side, then right, then left ...
PHC, GL = -7.581968802113216, 36.0            # arm_cad gripper: crank angle closed, link length (mm)
GR = ('crank_a', 'crank_b', 'rocker_a', 'rocker_b', 'finger_a', 'finger_b')


def jaw(gap_mm):
    """gripper joint angle (rad) for a gap between the Fin Ray contact faces (2 mm when closed)"""
    s = math.sin(math.radians(PHC)) + (gap_mm - 2.0) / 2.0 / GL
    return math.radians(math.degrees(math.asin(max(-1.0, min(1.0, s)))) - PHC)


OPEN, WIDE, GRIP = jaw(40.0), jaw(52.0), jaw(10.0)  # bar 15 thick: closing to 10 squeezes it; WIDE for picks from above

# ------------------------------------------------------------------ scene
world = World(stage_units_in_meters=1.0, physics_dt=1 / 240.0, rendering_dt=1 / 60.0)
world.scene.add_ground_plane()
stage = omni.usd.get_context().get_stage()
UsdLux.DomeLight.Define(stage, Sdf.Path('/World/dome')).CreateIntensityAttr(700.0)
UsdLux.DistantLight.Define(stage, Sdf.Path('/World/sun')).CreateIntensityAttr(2500.0)

pkg, xy, yaw, zb = S.FURNITURE['table']
tslot, tasset, _ = S._slot(stage, '/World/table', pkg, xy, yaw, zb)
S._make_static(tasset)


def product_slot(path, pkg, xy, z_bottom):
    """the bar standing upright (165 up, 60 along y, 15 along x), bottom centre at (xy, z)"""
    slot = UsdGeom.Xform.Define(stage, Sdf.Path(path))
    asset = stage.DefinePrim(Sdf.Path(path + '/asset'), 'Xform')
    asset.GetReferences().AddReference(os.path.abspath(SA.usd_path(S.ROOT, pkg)))
    vs = asset.GetVariantSets()
    if vs.HasVariantSet('PhysX'): vs.GetVariantSet('PhysX').SetVariantSelection('Enabled')
    S._deinstance(asset); S._fill_ops(asset)
    bs = S._bodies(asset); assert len(bs) == 1
    r = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']).ComputeRelativeBound(asset, slot.GetPrim()).ComputeAlignedRange()
    lo, hi = r.GetMin(), r.GetMax()
    slot.AddTranslateOp().Set(Gf.Vec3d(xy[0] - (lo[0] + hi[0]) / 2, xy[1] - (lo[1] + hi[1]) / 2, z_bottom - lo[2]))
    for c in S._colliders(asset):     # its bounding box (a single hull has rounded edges: it fell over; the convex decomposition
        UsdPhysics.MeshCollisionAPI.Apply(c).CreateApproximationAttr(os.environ.get('MINI_BAR_COLLIDER', 'boundingCube'))   # touched the pads at ~1 point)
    S._set_product_mass(asset, args.mass)
    return asset, bs[0]


passet, pbody = product_slot('/World/product', PRODUCT, (0.45, SPOT_Y), S.TABLE_TOP + S.DROP)

# ------------------------------------------------------------------ robot (as view_mini.py: fixed base, force drives, URDF colours)
_, cfg = omni.kit.commands.execute('URDFCreateImportConfig')
cfg.merge_fixed_joints = False; cfg.fix_base = True; cfg.make_default_prim = True
cfg.self_collision = False; cfg.import_inertia_tensor = True; cfg.convex_decomp = False; cfg.distance_scale = 1.0
cfg.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
URDF = os.path.join(here, 'mini.urdf')
usd = os.path.join(here, 'usd', 'mini.usd'); os.makedirs(os.path.dirname(usd), exist_ok=True)
omni.kit.commands.execute('URDFParseAndImportFile', urdf_path=URDF, import_config=cfg, dest_path=usd)
top = '/mini'
add_reference_to_stage(usd_path=usd, prim_path=top)
roots = [str(p.GetPath()) for p in stage.Traverse() if str(p.GetPath()).startswith(top + '/') and p.HasAPI(UsdPhysics.ArticulationRootAPI)]
assert len(roots) == 1, roots
mini_drives.apply(stage, top, {'lift': LIFT})
for prim in list(stage.Traverse()):
    if str(prim.GetPath()).startswith(top + '/') and prim.IsInstance(): prim.SetInstanceable(False)
ur = ET.parse(URDF).getroot(); mats = {}


def mat_for(rgb):
    if rgb in mats: return mats[rgb]
    mp = f'{top}/Looks/urdf_rgb_{len(mats)}'
    m = UsdShade.Material.Define(stage, mp); sh = UsdShade.Shader.Define(stage, mp + '/Shader'); sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.85)
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface'); mats[rgb] = m; return m


for lk in ur.findall('link'):
    for v in lk.findall('visual'):
        me = v.find('geometry/mesh'); col = v.find('material/color')
        if me is None or col is None: continue
        vp = stage.GetPrimAtPath(f'{top}/{lk.get("name")}/visuals/{v.get("name")}')
        if not vp: continue
        rgb = tuple(round(float(x), 3) for x in col.get('rgba').split()[:3])
        for p in Usd.PrimRange(vp):
            if p.GetTypeName() == 'Mesh':
                UsdShade.MaterialBindingAPI.Apply(p).Bind(mat_for(rgb), UsdShade.Tokens.strongerThanDescendants)
# finger pads grip like TPU: friction 1.0 on the finger links' colliders, and a torsional friction patch (PhysX gives
# a contact almost no twisting friction by default: held off its centre the bar swung about the jaw axis and fell; the
# real Fin Ray pads wrap the product and grip over an area)
def torsion(prim, r=float(os.environ.get('MINI_TORSION', 0.010))):
    api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    api.CreateTorsionalPatchRadiusAttr(r); api.CreateMinTorsionalPatchRadiusAttr(r / 2)


# finger pads grip like TPU: friction 1.0 on the finger links' colliders
pm = UsdShade.Material.Define(stage, '/World/tpu')
pa = UsdPhysics.MaterialAPI.Apply(pm.GetPrim()); pa.CreateStaticFrictionAttr(1.0); pa.CreateDynamicFrictionAttr(0.9); pa.CreateRestitutionAttr(0.0)
if os.environ.get('MINI_COMBINE', 'max'):                      # use the pad's friction, not the average with the bar's wrapper
    PhysxSchema.PhysxMaterialAPI.Apply(pm.GetPrim()).CreateFrictionCombineModeAttr().Set(os.environ.get('MINI_COMBINE', 'max'))
for cp in S._colliders(passet):                                # what the bar's own material says
    for rel in UsdShade.MaterialBindingAPI(cp).GetDirectBindingRel('physics').GetTargets() if UsdShade.MaterialBindingAPI(cp).GetDirectBindingRel('physics') else []:
        m_ = UsdPhysics.MaterialAPI(stage.GetPrimAtPath(rel))
        print('bar physics material', rel, m_.GetStaticFrictionAttr().Get(), m_.GetDynamicFrictionAttr().Get(), flush=True)
nf = 0
for side in ('left', 'right'):
    for f in ('finger_a', 'finger_b'):
        fp = stage.GetPrimAtPath(f'{top}/{side}_{f}')
        if fp:
            UsdShade.MaterialBindingAPI.Apply(fp).Bind(pm, UsdShade.Tokens.strongerThanDescendants, 'physics'); nf += 1
            for cp in Usd.PrimRange(fp):
                if cp.HasAPI(UsdPhysics.CollisionAPI): torsion(cp)
for cp in S._colliders(passet): torsion(cp)
nt = [str(p_.GetPath()) for p_ in stage.Traverse() if p_.HasAPI(PhysxSchema.PhysxCollisionAPI) and p_.GetAttribute('physxCollision:torsionalPatchRadius').Get()]
print('finger pads with friction 1.0:', nf, '| torsional patch on', len(nt), 'shapes, e.g.', nt[:3], flush=True)

ps = [p_ for p_ in stage.Traverse() if p_.IsA(UsdPhysics.Scene)]
FRICTION = os.environ.get('MINI_FRICTION', 'twoDirectional')
for p_ in ps:
    try:
        PhysxSchema.PhysxSceneAPI.Apply(p_).CreateFrictionTypeAttr().Set(FRICTION)
    except Exception as ex:
        print('friction type not set:', ex, flush=True)
print('physics scenes', [str(p_.GetPath()) for p_ in ps], 'friction type', FRICTION, flush=True)
world.reset()
robot = Articulation(prim_path=roots[0], name='mini'); robot.initialize()
names = list(robot.dof_names)
K = mini_ik.Mini()
arm_names = {s: [f'{s}_{n}' for n in mini_ik.ARM] for s in ('left', 'right')}
cmd = {n: 0.0 for n in names}; cmd['lift'] = LIFT
q_init = np.array([cmd[n] for n in names]); robot.set_joint_positions(q_init)
if not args.headless:
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=[1.55, 0.95, 1.45], target=[0.40, 0.0, 0.95])

state = dict(t=0.0, frames=0, min_hold_z={}, log=[])


def apply(c):
    robot.apply_action(ArticulationAction(joint_positions=np.array([c[n] for n in names]), joint_indices=np.arange(len(names))))


def step():
    apply(cmd)
    if args.headless:
        for _ in range(4): world.step(render=False)
    else:
        world.step(render=True)
    state['t'] += 1 / 60.0


def bar():
    """bar bounding box (world, aligned): (lo, hi) as numpy arrays, and its centre"""
    r = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']).ComputeWorldBound(passet).ComputeAlignedRange()
    lo, hi = np.array(r.GetMin()), np.array(r.GetMax())
    return lo, hi, (lo + hi) / 2


def bar_tilt():
    """angle (deg) of the bar's long axis (body z after the 90 deg turn = asset z) from horizontal, and its 60 mm axis from vertical"""
    m = np.array(UsdGeom.Xformable(pbody).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))[:3, :3]   # rows = body axes
    long_ax, up_ax = m[2] / np.linalg.norm(m[2]), m[1] / np.linalg.norm(m[1])
    return math.degrees(math.asin(abs(long_ax[2]))), math.degrees(math.acos(min(1.0, abs(up_ax[2]))))


def jaws(side):
    q = robot.get_joint_positions()
    return ' '.join(f'{g} {math.degrees(q[names.index(f"{side}_{g}")]):5.1f}' for g in GR)


def bar_axes():
    """the bar's own axes in the world: long (165, pointing +y), up (60, pointing +z), thick (15)"""
    m = np.array(UsdGeom.Xformable(pbody).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))[:3, :3]
    u, v, w = (m[i] / np.linalg.norm(m[i]) for i in (2, 1, 0))
    return (u if u[1] > 0 else -u), (v if v[2] > 0 else -v), w


def wait(s):
    for _ in range(int(s * 60)): step()


def move(target, speed=1.0, tmin=0.6):
    """joint move (cosine profile) from the current command to `target` (dict); time from the largest change"""
    start = dict(cmd)
    d = max([abs(target[n] - start[n]) / (0.1 if n == 'lift' else speed) for n in target] + [tmin])
    n = max(1, int(d * 60))
    for k in range(1, n + 1):
        a = 0.5 - 0.5 * math.cos(math.pi * k / n)
        for j, v in target.items(): cmd[j] = start[j] + (v - start[j]) * a
        step()


def gripper(side, q, t=0.6):
    move({f'{side}_{g}': q for g in GR}, tmin=t)


SEED = {'shoulder_pitch': -0.4, 'shoulder_roll': 0.6, 'elbow_pitch': -0.6, 'forearm_roll': -1.2, 'wrist_pitch': -0.5, 'wrist_pan': -1.1}


def seed(side):
    """a hand-down arm pose over the table (IK from the hanging pose falls into poor local solutions)"""
    s = 1 if side == 'left' else -1
    return {f'{side}_{k}': v * (s if k in ('shoulder_roll', 'wrist_pan', 'forearm_roll') else 1) for k, v in SEED.items()}


def solve(side, pos, approach, xaxis=None, jaw_ax=(1, 0, 0), tag='', start=None, w=0.3):
    q0 = {n: cmd[n] for n in names}
    if start: q0.update(start)
    q, e, a = K.ik(side, np.asarray(pos, float), approach, jaw_ax, q0=q0, lift=cmd['lift'], xaxis=xaxis, w_jaw=w, w_x=w)
    state['log'].append(f'{tag:26s} IK error {e * 1000:5.1f} mm {a:4.1f} deg')
    if e > 0.004 or a > 3.0: print(f'  WARNING {tag}: IK error {e * 1000:.1f} mm {a:.1f} deg', flush=True)
    return {n: q[n] for n in arm_names[side]}


def tcp(side):
    return K.link(f'{side}_tcp', {n: cmd[n] for n in names})


wait(1.0)                                                       # product settles
lo, hi, c = bar(); t0 = bar_tilt()
print(f'bar on the table: centre {np.round(c, 3)}, size {np.round((hi - lo) * 1000, 1)} mm, tilt {t0[0]:.1f} / {t0[1]:.1f} deg', flush=True)
DOWN = (0, 0, -1)
SGN = {'left': 1, 'right': -1}                                   # +y side of the robot = the left arm's
READY = {s_: (0.40, SGN[s_] * 0.30, 1.0) for s_ in SGN}
XOUT = {s_: (0, -SGN[s_], 0) for s_ in SGN}                       # hand x pointing at the middle: its servo is on the outer side

# both hands up from hanging to a ready pose over the table, in two stages: roll the arms out sideways first (from 0 the
# hands hang below the table top; straight up they would pass 9 cm under it), then the rest (>= 12 cm over the table,
# clear of the bar: offline check)
rq = {s_: solve(s_, READY[s_], DOWN, XOUT[s_], tag=f'{s_} ready', start=seed(s_)) for s_ in SGN}
move({n: v for s_ in rq for n, v in rq[s_].items() if n.endswith('shoulder_roll')}, speed=0.8)
move({**rq['left'], **rq['right']}, speed=0.8)


def unit(a):
    a = np.asarray(a, float); return a / np.linalg.norm(a)


def flat(a):
    a = np.array(a, float); a[2] = 0.0; return unit(a)


# ------------------------------------------------------------------ parallel motion: every arm runs its own script
# A script is a generator: each `yield` = one frame (1/60 s). run() advances every script one frame, then steps the sim.
# Moves are smooth joint paths through IK points solved first (no stop at every point), timed from the servo limits.
FRAC = float(os.environ.get('MINI_SPEED', 0.8))                # fraction of each joint's speed limit used at the peak
GEARED = ('shoulder_pitch', 'shoulder_roll', 'elbow_pitch')      # 2:1 geared: 2.35 rad/s; direct STS3215: 4.7 rad/s


def vlim(k):
    if k == 'lift': return 0.09
    return 2.35 if k.split('_', 1)[1] in GEARED else 4.7


def nfr(t):
    return max(1, int(round(t * 60)))


def go(qs, tmin=0.1, frac=None):
    """smooth joint path from the current command through the joint dicts qs (cosine time scaling over the whole path)"""
    frac = frac or FRAC
    keys = list(qs[0].keys())
    pts = [{k: cmd[k] for k in keys}] + list(qs)
    d = [max(abs(b[k] - a[k]) / (vlim(k) if k == 'lift' else vlim(k) * frac) for k in keys) for a, b in zip(pts, pts[1:])]
    D = sum(d); N = nfr(max(tmin, D * math.pi / 2)); cum = np.cumsum([0.0] + d)
    for i_ in range(1, N + 1):
        if D > 0:
            s_ = (0.5 - 0.5 * math.cos(math.pi * i_ / N)) * D
            j = min(max(int(np.searchsorted(cum, s_, side='right')) - 1, 0), len(d) - 1)
            f = 0.0 if d[j] == 0 else min(1.0, max(0.0, (s_ - cum[j]) / d[j]))
            for k in keys: cmd[k] = pts[j][k] + (pts[j + 1][k] - pts[j][k]) * f
        yield


def grip(side, q, t=0.25):
    yield from go([{f'{side}_{g}': q for g in GR}], tmin=t, frac=1.0)


def pause(t):
    for _ in range(nfr(t)): yield


def until(cond):
    while not cond(): yield


def think(fut, tag=''):
    """wait (stepping the sim, the arm holding still) for a planning job from the worker processes"""
    t0 = state['t']
    while not fut.done(): yield
    if DEBUG and state['t'] - t0 > 0.1: print(f'    thinking {state["t"] - t0:.2f} s: {tag}', flush=True)
    return fut.result()


def ik_job(side, pos, approach, jaw, q0, lift, xaxis=None, w=3.0, restarts=6):
    return POOL.submit(mini_plan.ik, side, np.asarray(pos, float), tuple(approach), tuple(jaw), {k: float(v) for k, v in q0.items()},
                       lift, None if xaxis is None else tuple(xaxis), w, w, restarts)


def par(*gs):
    gs = list(gs)
    while gs:
        alive = []
        for g_ in gs:
            try: next(g_); alive.append(g_)
            except StopIteration: pass
        gs = alive
        if gs: yield


WALL = {'plan': 0.0, 'worst': 0.0}


def run(*gs):
    gs = list(gs)
    while gs and app.is_running():
        alive = []
        w0 = time.time()
        for g_ in gs:
            try: next(g_); alive.append(g_)
            except StopIteration: pass
        w0 = time.time() - w0; WALL['plan'] += w0; WALL['worst'] = max(WALL['worst'], w0)
        if DEBUG and w0 > 0.1: print(f'    planning held the frame {w0:.2f} s (sim t {state["t"]:.1f})', flush=True)
        gs = alive
        step()


def frame_of(ap, ja=None, xa=None):
    """(approach, hand x, jaw) from an approach and either a jaw axis or a hand x"""
    ap = unit(ap)
    if xa is not None:
        xa = unit(np.asarray(xa, float) - (np.asarray(xa, float) @ ap) * ap)
        return ap, xa, np.cross(-ap, xa)
    ja = unit(np.asarray(ja, float) - (np.asarray(ja, float) @ ap) * ap)
    return ap, np.cross(ja, -ap), ja                             # x = y x z


PLAN_MEM = {}                                                    # last answer per (arm, move): the loop repeats


def plan_start(side, poses, tag='', q=None):
    """send IK for a list of (position, approach, hand x or None, jaw, weight), each seeded from the one before, to a
    worker process; q = the joints it starts from (default: the command now). Returns a job for plan_go"""
    q = {n_: float(v) for n_, v in {**cmd, **(q or {})}.items()}
    poses = [(np.asarray(p_, float), tuple(ap), None if xa is None else tuple(xa), tuple(ja), float(w_)) for p_, ap, xa, ja, w_ in poses]
    fut = POOL.submit(mini_plan.plan, side, poses, {n_: q[n_] for n_ in names}, float(cmd['lift']), [seed(side), rq[side]], PLAN_MEM.get((side, tag)))
    return dict(side=side, poses=poses, tag=tag, fut=fut)


def plan_result(job):
    """wait for a plan job (the sim keeps going); its joint dicts"""
    tag, poses = job['tag'], job['poses']
    out, errs = yield from think(job['fut'], tag)
    PLAN_MEM[(job['side'], tag)] = out
    for k, ((e, a), (_, _, _, _, w_)) in enumerate(zip(errs, poses)):
        state['log'].append(f'{tag} {k + 1}/{len(poses)} IK error {e * 1000:5.1f} mm {a:4.1f} deg')
        if DEBUG and os.environ.get('MINI_IKLOG'): print(f'    ik {tag} {k + 1}/{len(poses)}: {e * 1000:.1f} mm {a:.1f} deg', flush=True)
        if (e > 0.006 or a > 5.0) and w_ >= 1.0: print(f'  WARNING {tag} {k + 1}/{len(poses)}: IK error {e * 1000:.1f} mm {a:.1f} deg', flush=True)
    return out


def plan_go(job, frac=None, tmin=0.1):
    out = yield from plan_result(job)
    yield from go(out, tmin=tmin, frac=frac)


def goplan(side, poses, tag='', frac=None, tmin=0.1):
    """plan (worker process), then move"""
    out = yield from plan_result(plan_start(side, poses, tag))
    yield from go(out, tmin=tmin, frac=frac)


def blend(side, p1, ap1, xa1, n, rise=0.0, w_end=3.0):
    """n poses from the current TCP pose to (p1, ap1, xa1): position straight (+ a sine rise), frame blended"""
    W = tcp(side); p0, ap0, x0 = W[:3, 3], -W[:3, 2], W[:3, 0]
    xa1 = np.asarray(xa1, float)
    if x0 @ xa1 < -0.3: xa1 = xa1   # keep the target as given (jaw flips are planned by the caller)
    out = []
    for k in range(1, n + 1):
        t = k / n
        ap, xa, ja = frame_of((1 - t) * ap0 + t * np.asarray(ap1, float), xa=(1 - t) * x0 + t * xa1)
        out.append((p0 + (np.asarray(p1) - p0) * t + [0, 0, rise * math.sin(math.pi * t)], ap, xa, ja, w_end if k == n else 1.0))
    return out


def straight(side, p1, n, w_=3.0):
    """n poses along a straight line to p1, keeping the current hand frame"""
    W = tcp(side); p0 = W[:3, 3]
    return [(p0 + (np.asarray(p1) - p0) * k / n, -W[:3, 2], W[:3, 0], W[:3, 1], w_) for k in range(1, n + 1)]


ev = {}
T = {}
PLACE_Q = {}
MEM = {}                                                         # per arm: its side-grip poses (handover, over the spot, place), the lift drop
DEBUG = bool(os.environ.get('MINI_DEBUG'))


def dbg(side, tag):
    if DEBUG:
        lo_, hi_, c_ = bar()
        print(f'    [{state["t"]:6.2f}] {side} {tag}: bar {np.round(c_, 3)} tilt {bar_tilt()[0]:.1f}, tcp {np.round(tcp(side)[:3, 3], 3)}, jaws {jaws(side)}', flush=True)


def nominal_handover(A):
    """the picker's hand pose at the handover and the receiver's grasp, as planned (bar along the picker's approach)"""
    sa = SGN[A]
    side = np.array([0.0, sa * 1.0, 0.0])
    al = math.radians(HAND[3])
    apA = math.cos(al) * np.array(DOWN, float) - math.sin(al) * side
    pA = np.array([HAND[0], sa * HAND[1], HAND[2]])
    return pA, apA


def receiver_grasp(A, c, u, w):
    """receiver's grasp on the bar (centre c, long axis u, thickness w): position, approach, hand x, jaw"""
    sa = SGN[A]
    xB = u if u[2] > 0 else -u
    wB = w if w[0] > 0 else -w
    apB = -np.cross(wB, xB); apB = apB if apB[1] * sa > 0 else -apB
    gb = c + (0.0825 - GRIP_B) * xB + 0.010 * apB
    return gb, unit(apB), unit(xB), np.cross(-unit(apB), unit(xB))


def pick_role(A, B, n):
    sa = SGN[A]
    T[n] = state['t']
    lo, hi, c = bar(); u, v, w = bar_axes()
    wj = flat(w)
    g = np.array([c[0], c[1], hi[2] - GRIP_A])
    above = g + [0, 0, 0.06]                                     # hand-down reach fades above z ~1.05
    W = tcp(A); pa = W[:3, 3]
    poses = []
    if -W[2, 2] > -0.9:                                          # it just placed (hand level, 10 cm back): turn down on the way up
        poses += [(np.array([0.39, sa * 0.22, 1.04]), DOWN, None, wj, 3.0)]   # hand down behind the bar (reach map: exact)
    elif pa[2] < above[2] - 0.01:                                 # from the ready pose: climb first (it is under the bar's top)
        poses += [(np.array([pa[0], pa[1], above[2]]), DOWN, None, wj, 1.0)]
    poses += [((poses[-1][0] if poses else pa) * 0.5 + above * 0.5, DOWN, None, wj, 1.0), (above, DOWN, None, wj, 3.0)]
    if len(poses) > 2:                                           # stop there: swept through at speed, the lagging fingers hit the bar
        yield from goplan(A, poses[:1], f'{A} turn down'); dbg(A, 'turned down')
        poses = poses[1:]
    q_bar = yield from plan_result(plan_start(A, poses, f'{A} to the bar'))
    # the next moves are planned (worker process) while this one runs: down, then to the handover after the grip
    job_down = plan_start(A, [(above + (g - above) * k / 3, DOWN, None, wj, 3.0) for k in (1, 2, 3)], f'{A} down', q=q_bar[-1])
    yield from par(grip(A, WIDE, 0.3), go(q_bar))
    dbg(A, 'above the bar')
    q_down = yield from plan_result(job_down)
    # up, then to the handover: the hand tilts toward B's side (the bar with it), jaws turning to x
    pA, apA = nominal_handover(A)
    p0 = K.link(f'{A}_tcp', {**cmd, **q_down[-1]})[:3, 3]
    wh = np.array([1.0, 0.0, 0.0]); j0 = wj if wj @ wh > 0 else -wj
    poses = [(p0 + [0, 0, 0.05], DOWN, None, j0, 1.0)]
    for k in range(1, 6):
        t = k / 5
        poses.append((p0 + [0, 0, 0.05] + (pA - p0 - [0, 0, 0.05]) * t, unit((1 - t) * np.array(DOWN, float) + t * apA), None,
                      flat((1 - t) * j0 + t * wh), 3.0 if k == 5 else 1.0))
    job_hand = plan_start(A, poses, f'{A} to handover', q=q_down[-1])
    yield from go(q_down, frac=0.5)
    yield from pause(0.1)
    dbg(A, 'jaws round it')
    yield from grip(A, GRIP, 0.3)
    yield from pause(0.1)
    dbg(A, 'gripped')
    yield from plan_go(job_hand)
    dbg(A, 'at the handover')
    lo, hi, c = bar(); off = np.linalg.norm(c - tcp(A)[:3, 3])
    if off > 0.09:                                               # the bar's centre is ~55 mm from the TCP when held
        print(f'RESULT cycle {n} ({A} -> {B}): pick FAILED (bar centre {off * 1000:.0f} mm from the hand)', flush=True)
        ev['fail'] = True; return
    yield from pause(0.15)
    ev[(n, 'at_hand')] = True; tl_(n, 'at_hand')
    yield from until(lambda: ev.get((n, 'b_has')) or ev.get('fail'))
    yield from grip(A, OPEN, 0.25)
    yield from pause(0.05)
    W = tcp(A)
    yield from goplan(A, straight(A, W[:3, 3] + 0.06 * W[:3, 2], 2), f'{A} back off')
    ev[(n, 'a_clear')] = True; tl_(n, 'a_clear')


def receive_role(B, A, n):
    """B waits near the handover (jaws open) while A picks, takes the bar, carries it to its side and stands it up"""
    sb = SGN[B]
    pA, apA = nominal_handover(A)
    gb, apB, xB, jB = receiver_grasp(A, pA + (0.0825 - GRIP_A) * apA, -apA, np.array([1.0, 0.0, 0.0]))
    wait_p = gb - 0.05 * apB                                    # joint move there: it is in the air, clear of all
    if DEBUG: print(f'    {B} wait target {np.round(wait_p, 3)} ap {np.round(apB, 2)} x {np.round(xB, 2)} jaw {np.round(jB, 2)}; seed {[round(cmd[k], 2) for k in arm_names[B]]}, lift {cmd["lift"]:.3f}', flush=True)
    yield from par(grip(B, OPEN, 0.3), goplan(B, [(wait_p, apB, xB, jB, 3.0)], f'{B} to wait'))
    yield from until(lambda: ev.get((n, 'at_hand')) or ev.get('fail'))
    if ev.get('fail'): return
    lo, hi, c = bar(); u, v, w = bar_axes()
    if DEBUG: print(f'    {B} measures the bar: axis {np.round(u, 3)}', flush=True)
    gb, apB, xB, jB = receiver_grasp(A, c, u, w)
    yield from goplan(B, [(gb - 0.05 * apB, apB, xB, jB, 3.0), (gb - 0.025 * apB, apB, xB, jB, 3.0)], f'{B} in', frac=0.5)
    # the bar slowly turns in A's jaws under gravity (~15 deg a second): measure it again and correct the last 25 mm
    lo, hi, c = bar(); u, v, w = bar_axes()
    if DEBUG: print(f'    {B} measures it again: axis {np.round(u, 3)}', flush=True)
    gb, apB, xB, jB = receiver_grasp(A, c, u, w)
    yield from goplan(B, [(gb - 0.012 * apB, apB, xB, jB, 3.0), (gb, apB, xB, jB, 3.0)], f'{B} in 2', frac=0.5)
    yield from pause(0.08)
    yield from grip(B, GRIP, 0.3)
    yield from pause(0.1)
    ev[(n, 'b_has')] = True; tl_(n, 'b_has')
    MEM[(B, 'hand')] = {n_: cmd[n_] for n_ in arm_names[B]}
    if DEBUG: print(f'    {B} closes on it: bar axis {np.round(bar_axes()[0], 3)}', flush=True)
    if DEBUG: Wd = tcp(B); print(f'    {B} has it: bar axis in the hand {np.round(Wd[:3, :3].T @ bar_axes()[0], 2)}', flush=True)
    yield from until(lambda: ev.get((n, 'a_clear')))
    if DEBUG: Wd = tcp(B); print(f'    {A} clear: bar axis in the hand {np.round(Wd[:3, :3].T @ bar_axes()[0], 2)}', flush=True)
    # carry: the final hand frame is planned now from the bar's pose in the jaws: level, pointing PLACE_YAW outward,
    # turned so the bar stands vertical (it tips at 5 deg on its 15 mm edge); the bar's centre over the spot
    Wb = tcp(B); Rh = Wb[:3, :3]
    ub = Rh.T @ bar_axes()[0]
    lo, hi, c = bar(); c_l = Rh.T @ (c - Wb[:3, 3])
    psi = math.radians(sb * PLACE_YAW)
    F0 = np.array([[0.0, -math.sin(psi), -math.cos(psi)], [0.0, math.cos(psi), -math.sin(psi)], [1.0, 0.0, 0.0]])
    ubw = F0 @ ub; ubw = ubw if ubw[2] > 0 else -ubw
    kx = np.cross(ubw, [0.0, 0.0, 1.0]); sn = np.linalg.norm(kx)
    if sn > 1e-9:
        k_ = kx / sn; an = math.atan2(sn, ubw[2])
        Rc = math.cos(an) * np.eye(3) + math.sin(an) * np.array([[0, -k_[2], k_[1]], [k_[2], 0, -k_[0]], [-k_[1], k_[0], 0]]) + (1 - math.cos(an)) * np.outer(k_, k_)
    else:
        Rc = np.eye(3)
    Fc = Rc @ F0
    apf, xf, jf = -Fc[:, 2], Fc[:, 0], Fc[:, 1]
    place = np.array([0.45, sb * SPOT_Y])
    c_t = np.array([place[0], place[1], S.TABLE_TOP + 0.0825 + 0.003])
    p_t = c_t - Fc @ c_l                                         # TCP with the bar standing 3 mm over the spot
    oth = 'left' if B == 'right' else 'right'                   # the other arm's place pose, mirrored
    mir = {k.replace(oth, B): (-v if k.split('_', 1)[1] in ('shoulder_roll', 'forearm_roll', 'wrist_pan') else v)
           for k, v in PLACE_Q.get(oth, {}).items()}
    if B not in PLACE_Q and B in WARM:                           # first cycle: the startup guess of the place pose
        sc_, PLACE_Q[B] = yield from think(WARM.pop(B), f'{B} startup place guess')
        if DEBUG: print(f'    {B} startup place guess: score {sc_:.1f}', flush=True)
    q_now = {n_: float(cmd[n_]) for n_ in names}; lift_now = float(cmd['lift'])
    seeds = ([{**q_now, **PLACE_Q[B]}] if B in PLACE_Q else []) + [q_now, {**q_now, **mir}, {**q_now, **seed(B)}, {**q_now, **rq[B]}]
    zmin, q_fin = yield from think(POOL.submit(mini_plan.scan, B, p_t, apf, jf, xf, lift_now, seeds, seeds), f'{B} place scan')
    zmin = p_t[2] + 0.06 if zmin is None else zmin
    drop = max(0.0, zmin - p_t[2])
    p_hold = p_t + [0, 0, drop]                                  # in the arm's reach; the lift takes the rest
    if q_fin is not None: PLACE_Q[B] = q_fin
    if q_fin is None:
        print(f'  WARNING {B}: no reachable place pose (TCP {np.round(p_t, 3)}, approach {np.round(apf, 2)}, x {np.round(xf, 2)}, bar in the hand: centre {np.round(c_l, 3)} axis {np.round(ub, 2)})', flush=True)
        ev['fail'] = True; return

    q_, e_, a_ = yield from think(ik_job(B, p_hold + [0, 0, 0.03], apf, jf, {**{n_: cmd[n_] for n_ in names}, **q_fin}, float(cmd['lift']), xf), f'{B} over the spot')
    if e_ > 0.004 or a_ > 3.0: print(f'  WARNING {B} over the spot: IK error {e_ * 1000:.1f} mm {a_:.1f} deg', flush=True)
    q_pre = {n_: q_[n_] for n_ in arm_names[B]}
    yield from go([q_pre], frac=FRAC * 0.9)                     # joint path in the air (the hand turns on the way)
    yield from go([q_fin], frac=0.4)
    if drop > 0:
        yield from go([{'lift': LIFT - drop}], tmin=0.15)
    yield from pause(0.1)
    yield from grip(B, jaw(21.0), 0.35)                          # just free of it (wide and fast, the pads dragged it over)
    yield from pause(0.05)
    MEM[(B, 'pre')], MEM[(B, 'fin')], MEM[(B, 'drop')] = q_pre, q_fin, drop
    # let go: back off 3 cm straight out, hand level (out of the arm's thin level band, so the lift moves too: IK solves it)
    q_, e_, a_ = yield from think(ik_job(B, p_hold - 0.03 * apf, apf, jf, {**{n_: cmd[n_] for n_ in names}, **q_fin}, None, xf), f'{B} back off')
    if e_ > 0.004 or a_ > 3.0: print(f'  WARNING {B} back off: IK error {e_ * 1000:.1f} mm {a_:.1f} deg', flush=True)
    yield from go([{**{n_: q_[n_] for n_ in arm_names[B]}, 'lift': q_['lift']}], frac=0.4)
    yield from pause(0.2)
    lo, hi, c = bar(); tl = bar_tilt()
    ok = tl[0] > 80.0 and abs(lo[2] - S.TABLE_TOP) < 0.01
    report(n, A, B, place, c, tl, ok)
    if not ok: ev['fail'] = True


def tl_(n, what):
    if DEBUG: print(f'    t+{state["t"] - T.get(n, state["t"]):5.2f} cycle {n}: {what}', flush=True)


def report(n, A, B, place, c, tl, ok):
    tl_(n, 'placed')
    last = T.get('placed')
    T['placed'] = state['t']
    print(f'RESULT cycle {n} ({A} -> {B}): stood upright on the {B} side {math.hypot(c[0] - place[0], c[1] - place[1]) * 1000:.0f} mm '
          f'from the spot, long axis {tl[0]:.1f} deg -> {"OK" if ok else "FAILED"}; pick to placed {state["t"] - T[n]:.1f} s'
          + (f', since the last placement {state["t"] - last:.1f} s' if last else '') + f'  (sim {state["t"]:.1f} s)', flush=True)
    if not ok: ev['fail'] = True


def side_pick_role(P, R, n):
    """even cycles: P (it stood the bar up with its side grip and backed off 3 cm) comes back in, grips, carries it back to
    the handover along its own path reversed; R takes it by the top; P lets go and backs off"""
    T[n] = state['t']
    drop = MEM[(P, 'drop')]
    yield from par(grip(P, OPEN, 0.2), go([{**MEM[(P, 'fin')], 'lift': LIFT - drop}], frac=0.4))
    yield from pause(0.08)
    yield from grip(P, GRIP, 0.3)
    yield from pause(0.1)
    yield from go([{**MEM[(P, 'pre')], 'lift': LIFT}], frac=FRAC * 0.9)
    # present the bar exactly as planned for R's top grasp: measure how it sits in the jaws, solve the hand pose for it
    W = tcp(P); Rh = W[:3, :3]
    lo, hi, c = bar(); u, v, w = bar_axes()
    up_h = Rh.T @ (u if u[2] > 0 else -u); w_h = Rh.T @ (w if w[0] > 0 else -w); c_h = Rh.T @ (c - W[:3, 3])
    pR, apR = nominal_handover(R)
    up_t = -apR; w_t = np.array([1.0, 0.0, 0.0])                # target bar axis (up) and thickness
    Bh = np.column_stack([up_h, unit(np.cross(up_h, w_h)), unit(np.cross(unit(np.cross(up_h, w_h)), up_h))])
    Rref = K.link(f'{P}_tcp', {**{n_: cmd[n_] for n_ in names}, **MEM[(P, 'hand')]})[:3, :3]
    best = None
    for ws in (w_t, -w_t):                                       # the bar is symmetric: either sign of its thickness axis
        Bt = np.column_stack([up_t, unit(np.cross(up_t, ws)), unit(np.cross(unit(np.cross(up_t, ws)), up_t))])
        R_ = Bt @ Bh.T                                           # hand rotation that turns the bar onto the target
        d_ = np.trace(R_ @ Rref.T)                               # closest to the hand at its known handover pose
        if best is None or d_ > best[0]: best = (d_, R_)
    Rt = best[1]
    c_t = pR + (0.0825 - GRIP_A) * apR
    p_t = c_t - Rt @ c_h
    q_, e_, a_ = yield from think(ik_job(P, p_t, -Rt[:, 2], Rt[:, 1], {**{n_: cmd[n_] for n_ in names}, **MEM[(P, 'hand')]}, LIFT, Rt[:, 0]), f'{P} present')
    if e_ > 0.004 or a_ > 3.0: print(f'  WARNING {P} present the bar: IK error {e_ * 1000:.1f} mm {a_:.1f} deg', flush=True)
    yield from go([{n_: q_[n_] for n_ in arm_names[P]}], frac=FRAC * 0.9)
    lo, hi, c = bar(); off = np.linalg.norm(c - tcp(P)[:3, 3])
    if off > 0.09:
        print(f'RESULT cycle {n} ({P} -> {R}): pick FAILED (bar centre {off * 1000:.0f} mm from the hand)', flush=True)
        ev['fail'] = True; return
    yield from pause(0.15)
    ev[(n, 'at_hand')] = True; tl_(n, 'at_hand')
    yield from until(lambda: ev.get((n, 'b_has')) or ev.get('fail'))
    yield from grip(P, OPEN, 0.25)
    yield from pause(0.05)
    W = tcp(P)
    yield from goplan(P, straight(P, W[:3, 3] + 0.06 * W[:3, 2], 2), f'{P} back off')
    ev[(n, 'a_clear')] = True; tl_(n, 'a_clear')


def top_receive_role(R, P, n):
    """even cycles: R waits with its hand tilted over the handover, takes the bar by its top (fingers down along it),
    carries it to its side and stands it up from above (the same hand-down pose as its pick)"""
    sr = SGN[R]
    pA, apA = nominal_handover(R)
    yield from par(grip(R, OPEN, 0.3), goplan(R, [(pA - 0.07 * apA, apA, None, (1.0, 0.0, 0.0), 3.0)], f'{R} to wait'))
    yield from until(lambda: ev.get((n, 'at_hand')) or ev.get('fail'))
    if ev.get('fail'): return
    lo, hi, c = bar(); u, v, w = bar_axes()
    up = u if u[2] > 0 else -u
    g = c + (0.0825 - GRIP_A) * up                               # 30 mm under the top, fingers down along the bar
    ap = -up; ja = w - (w @ ap) * ap
    if DEBUG: print(f'    {R} grasp target {np.round(g, 3)} ap {np.round(ap, 2)} jaw {np.round(ja, 2)}; nominal {np.round(pA, 3)} ap {np.round(apA, 2)}; bar c {np.round(c, 3)}', flush=True)
    yield from goplan(R, [(g - 0.04 * ap, ap, None, ja, 3.0)], f'{R} approach')
    yield from goplan(R, [(g - 0.02 * ap, ap, None, ja, 3.0), (g, ap, None, ja, 3.0)], f'{R} in', frac=0.4)
    yield from pause(0.08)
    yield from grip(R, GRIP, 0.3)
    yield from pause(0.1)
    ev[(n, 'b_has')] = True; tl_(n, 'b_has')
    yield from until(lambda: ev.get((n, 'a_clear')))
    # carry to its spot: hand down, turned so the bar stands vertical, bar centre over the spot
    Wr = tcp(R); Rh = Wr[:3, :3]
    lo, hi, c = bar(); u = bar_axes()[0]
    ub = Rh.T @ (u if u[2] > 0 else -u); c_l = Rh.T @ (c - Wr[:3, 3])
    a0, x0, j0 = frame_of(DOWN, ja=flat(Wr[:3, 1]))
    F0 = np.column_stack([x0, j0, -a0])
    ubw = F0 @ ub; ubw = ubw if ubw[2] > 0 else -ubw
    kx = np.cross(ubw, [0.0, 0.0, 1.0]); sn = np.linalg.norm(kx)
    if sn > 1e-9:
        k_ = kx / sn; an = math.atan2(sn, ubw[2])
        Rc = math.cos(an) * np.eye(3) + math.sin(an) * np.array([[0, -k_[2], k_[1]], [k_[2], 0, -k_[0]], [-k_[1], k_[0], 0]]) + (1 - math.cos(an)) * np.outer(k_, k_)
    else:
        Rc = np.eye(3)
    Fc = Rc @ F0
    apf, xf, jf = -Fc[:, 2], Fc[:, 0], Fc[:, 1]
    place = np.array([0.45, sr * SPOT_Y])
    p_t = np.array([place[0], place[1], S.TABLE_TOP + 0.0825 + 0.003]) - Fc @ c_l
    yield from goplan(R, blend(R, p_t + [0, 0, 0.04], apf, xf, 5, rise=0.03), f'{R} carry', frac=FRAC * 0.9)
    yield from goplan(R, [(p_t + [0, 0, 0.02], apf, xf, jf, 3.0), (p_t, apf, xf, jf, 3.0)], f'{R} down', frac=0.4)
    yield from pause(0.1)
    yield from grip(R, jaw(21.0), 0.35)
    yield from pause(0.05)
    W = tcp(R)
    yield from goplan(R, straight(R, W[:3, 3] + [0, 0, 0.05], 2), f'{R} up', frac=0.5)
    yield from pause(0.2)
    lo, hi, c = bar(); tl = bar_tilt()
    ok = tl[0] > 80.0 and abs(lo[2] - S.TABLE_TOP) < 0.01
    report(n, P, R, place, c, tl, ok)
    if not ok: ev['fail'] = True


def arm_script(side):
    """odd cycles: left picks from the top, right takes it with its side grip and stands it up on the right; even cycles:
    right picks it again with its side grip, left takes it by the top and stands it up on the left. The roles (picker /
    placer) swap every cycle; each arm keeps its grip, so no hand turns next to a standing bar"""
    n = 1
    while not ev.get('fail') and not (args.cycles and n > args.cycles):
        if n % 2:
            if side == 'left': yield from pick_role('left', 'right', n)
            else: yield from receive_role('right', 'left', n)
        else:
            if side == 'right': yield from side_pick_role('right', 'left', n)
            else: yield from top_receive_role('left', 'right', n)
        n += 1


def place_frame(B):
    sb = SGN[B]; psi = math.radians(sb * PLACE_YAW)
    F0 = np.array([[0.0, -math.sin(psi), -math.cos(psi)], [0.0, math.cos(psi), -math.sin(psi)], [1.0, 0.0, 0.0]])
    return tuple(-F0[:, 2]), tuple(F0[:, 1]), tuple(F0[:, 0])


# startup guess of the right arm's place pose (hand level, PLACE_YAW outward, over its spot; slow search) while the first
# pick runs: the real place pose is then found from it at once
WARM = {'right': POOL.submit(mini_plan.place_guess, 'right', place_frame('right'), (0.45, -SPOT_Y), float(cmd['lift']),
                             [{**{k: float(v) for k, v in cmd.items()}, **seed('right')}, {**{k: float(v) for k, v in cmd.items()}, **rq['right']}])}
print('\n=== LOOP: odd cycles left picks / right places, even cycles right picks / left places', flush=True)
t_loop = state['t']
run(arm_script('left'), arm_script('right'))
print(f'planning: {WALL["plan"]:.1f} s wall in total, worst frame {WALL["worst"]:.2f} s', flush=True)
print(f'DONE: {"FAILED" if ev.get("fail") else "OK"}, sim time {state["t"] - t_loop:.1f} s', flush=True)
while args.loop and app.is_running():
    step()
POOL.shutdown(wait=False, cancel_futures=True)
app.close()
