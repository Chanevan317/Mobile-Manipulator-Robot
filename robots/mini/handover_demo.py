"""Mini robot grasp + handover loop in Isaac Sim (user 2026-12-17): a real product (SimReady chocolate bar, 15 x 60 x 165 mm,
90 g) stands upright on the real stainless table (scene_v1's table, top 0.85 m, front edge 0.36 m) on the robot's LEFT.
Each cycle: one arm picks it from above (30 mm under its top), lifts it and holds it out at the handover, its hand tilted
50 deg toward the other arm (the bar tilts with it); the other arm lines its hand up with the bar and grips it 45 mm lower,
the first lets go; the receiver carries it to its side, its hand turning level and pointing 30 deg outward (the bar
upright), straightens the bar to within ~1 deg (it tips at 5 deg on its 15 mm edge), and the lift lowers it onto the table.
Next cycle the arms swap: the arm that placed it picks it. Runs until a cycle fails, --cycles N, or the window closes.

Why this shape: each hand reaches hand-down only on its own side (inward shoulder roll stops at -5 deg), a level hand
reaches lowest pointing forward (z 0.97 at lift 0.72: the lift drops the last ~2 cm), and the handover / place / next
pick were searched offline with mini_ik (0.0 mm / 0.0 deg for both hands at the handover, exact pick after a 30 deg place).

Sim notes (2026-12-17): PhysX averaged the pads' friction (1.0) with the bar's: the grip held almost no twist and the bar
swung about the jaw axis. The pad material now uses frictionCombineMode 'max' (MINI_COMBINE): the bar stays put in the
jaws. Open just free of the bar (21 mm) before backing off: opening wide at once, the pads dragged it over. The bar
collides as its bounding box (convex decomposition: ~1 contact point per pad; one hull: rounded edges, it fell over).

Poses come from mini_ik.py (IK on mini.urdf). Each grasp is planned from where the bar really is at that moment, so slip
doesn't add up. Base fixed, self-collision off (as view_mini.py).
Run: OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python handover_demo.py [--headless] [--cycles N] [--loop]"""
import argparse, os, sys, math
import xml.etree.ElementTree as ET
here = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(here, '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'scripts', 'common'))
ap = argparse.ArgumentParser()
ap.add_argument('--headless', action='store_true')
ap.add_argument('--loop', action='store_true', help='keep the window open after the run (the scene stays)')
ap.add_argument('--cycles', type=int, default=0, help='stop after N cycles (0 = until a cycle fails or the window closes)')
ap.add_argument('--pick_only', action='store_true', help='stop after the left pick (debug)')
ap.add_argument('--mass', type=float, default=0.09, help='product mass, kg (user: under 100 g)')
args = ap.parse_args()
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
LIFT = 0.72                                   # the lift stays here: pick, handover and place all reach from it (mini_ik search)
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


def line(side, p0, p1, approach, xaxis, n=6, speed=0.6, tag='', jaw_ax=(1, 0, 0), w=0.3):
    """straight TCP line p0 -> p1 in n IK steps"""
    for k in range(1, n + 1):
        p = np.asarray(p0) + (np.asarray(p1) - np.asarray(p0)) * k / n
        move(solve(side, p, approach, xaxis, jaw_ax=jaw_ax, tag=f'{tag} {k}/{n}', w=w), speed=speed, tmin=0.12)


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


def rot(axis, ang, r):
    """r turned by ang (rad) about the unit axis (Rodrigues)"""
    k = unit(axis); return r * math.cos(ang) + np.cross(k, r) * math.sin(ang) + k * (k @ r) * (1 - math.cos(ang))


def cycle(A, B, n):
    """A (picker) lifts the standing bar by its top, holds it out at the handover; B (receiver) takes it from the side above
    its centre; A lets go; B turns its hand down and stands the bar up on its own side. The grip holds little twist in PhysX,
    so the bar hangs straight down from whichever jaws hold it: the whole move is planned around that"""
    sa, sb = SGN[A], SGN[B]
    print(f'\n=== CYCLE {n}: {A} picks, {B} places', flush=True)
    lo, hi, c = bar(); u, v, w = bar_axes()
    wj = flat(w)                                                 # jaws across the bar's 15 mm thickness
    # 1. A: climb (the ready pose is under the bar's top), over the bar, down, grip 30 mm under the top, lift
    g = np.array([c[0], c[1], hi[2] - GRIP_A])
    gripper(A, WIDE)
    pa = tcp(A)[:3, 3]; top = np.array([pa[0], pa[1], g[2] + 0.09])   # just over the top (higher, the hand-down climb wanders)
    line(A, pa, top, DOWN, None, n=3, speed=0.6, tag=f'{A} climb', jaw_ax=tuple(wj), w=3.0)
    line(A, top, g + [0, 0, 0.09], DOWN, None, n=5, speed=0.6, tag=f'{A} over the bar', jaw_ax=tuple(wj), w=3.0)
    line(A, g + [0, 0, 0.09], g, DOWN, None, n=4, speed=0.3, tag=f'{A} down', jaw_ax=tuple(wj), w=3.0)
    gripper(A, GRIP, 0.8); wait(0.4)
    line(A, g, g + [0, 0, 0.10], DOWN, None, n=4, speed=0.5, tag=f'{A} up', jaw_ax=tuple(wj), w=3.0)
    lo, hi, c = bar(); lifted = lo[2] - S.TABLE_TOP
    print(f'  {A} lifted the bar {lifted * 1000:.0f} mm, long axis {bar_tilt()[0]:.1f} deg from flat', flush=True)
    if lifted < 0.05 or args.pick_only:
        print(f'RESULT cycle {n} ({A} -> {B}): pick FAILED', flush=True)
        return False
    # 2. A to the handover: the hand tilts toward B's side (the bar with it), jaw axis turning to x
    side = np.array([0.0, sa * 1.0, 0.0])                        # from B toward A
    wh = np.array([1.0, 0.0, 0.0])
    al = math.radians(HAND[3])
    apA = math.cos(al) * np.array(DOWN, float) - math.sin(al) * side
    pA = np.array([HAND[0], sa * HAND[1], HAND[2]])
    p0 = tcp(A)[:3, 3]; j0 = wj if wj @ wh > 0 else -wj
    for k in range(1, 9):
        t = k / 8
        ap = unit((1 - t) * np.array(DOWN, float) + t * apA)
        p = p0 + (pA - p0) * t + [0, 0, 0.03 * math.sin(math.pi * t)]
        move(solve(A, p, tuple(ap), None, jaw_ax=tuple(flat((1 - t) * j0 + t * wh)), tag=f'{A} to handover {k}/8',
                   w=3.0 if k == 8 else 0.3), speed=0.6, tmin=0.2)
    wait(0.5)
    lo, hi, c = bar(); u, v, w = bar_axes()
    print(f'  handover: bar centre {np.round(c, 3)}, long axis {bar_tilt()[0]:.1f} deg from flat (A hand tilt {HAND[3]:.0f})', flush=True)
    # 3. B lines its hand up with the bar as it is (hand x up along it, jaws across it), comes in perpendicular to it from
    #    above B's side, grips 75 mm under the top, fingertips 10 mm past the centre line
    xB = u if u[2] > 0 else -u                                    # along the bar, up
    wB = w if w[0] > 0 else -w
    apB = -np.cross(wB, xB); apB = apB if apB[1] * sa > 0 else -apB   # toward A's side (and down)
    jB = np.cross(-apB, xB)                                       # hand y = z x x
    topp = c + 0.0825 * xB
    gb = topp - GRIP_B * xB + 0.010 * apB
    move(solve(B, gb - 0.08 * apB, tuple(apB), tuple(xB), jaw_ax=tuple(jB), tag=f'{B} approach', w=3.0), speed=0.8)
    gripper(B, OPEN)
    line(B, gb - 0.08 * apB, gb, tuple(apB), tuple(xB), n=5, speed=0.3, tag=f'{B} in', jaw_ax=tuple(jB), w=3.0)
    gripper(B, GRIP, 0.8); wait(0.4)
    # 4. A lets go and backs off along its fingers, then up and to its ready pose
    gripper(A, OPEN, 0.6); wait(0.4)
    Wa = tcp(A); pa = Wa[:3, 3]; ap = -Wa[:3, 2]
    line(A, pa, pa - 0.06 * ap, tuple(ap), tuple(Wa[:3, 0]), n=3, tag=f'{A} back off', jaw_ax=tuple(Wa[:3, 1]), w=3.0)
    move(rq[A], speed=0.8)
    lo, hi, c = bar()
    print(f'  {B} holds it: centre {np.round(c, 3)}, long axis {bar_tilt()[0]:.1f} deg from flat', flush=True)
    # 5. B carries it over its spot, its hand turning to level and pointing forward (a level hand reaches lowest pointing
    #    forward); pitched by the bar's angle in the jaws so the bar ends vertical. The lift drops the last few cm
    Wb = tcp(B); ub = Wb[:3, :3].T @ bar_axes()[0]
    ub = ub if ub[0] > 0 else -ub
    phi = -math.atan2(-ub[2], ub[0])                             # approach pitch (up +) that makes the bar vertical

    def frame(psi, ph):
        ap = (math.cos(ph) * math.cos(psi), math.cos(ph) * math.sin(psi), math.sin(ph))
        xa = (-math.sin(ph) * math.cos(psi), -math.sin(ph) * math.sin(psi), math.cos(ph))
        return ap, xa, (-math.sin(psi), math.cos(psi), 0.0)
    place = np.array([0.45, sb * SPOT_Y])
    lo, hi, c = bar()
    p0 = Wb[:3, 3]; ap0, x0 = -Wb[:3, 2], Wb[:3, 0]
    over = p0 + [place[0] - c[0], place[1] - c[1], 0.0]; over[2] = 1.0
    psi_p = math.radians(sb * PLACE_YAW)
    ap1, x1, _ = frame(psi_p, phi)
    for k in range(1, 9):
        t = k / 8
        ap = unit((1 - t) * ap0 + t * np.array(ap1)); xa = np.array(x0) * (1 - t) + t * np.array(x1)
        xa = unit(xa - (xa @ ap) * ap)
        p = p0 + (over - p0) * t + [0, 0, 0.04 * math.sin(math.pi * t)]
        move(solve(B, p, tuple(ap), tuple(xa), jaw_ax=tuple(np.cross(-ap, xa)), tag=f'{B} to its side {k}/8', w=3.0), speed=0.6, tmin=0.25)
    wait(0.4)
    lo, hi, c = bar()
    print(f'  {B} over its spot (hand pitched {math.degrees(phi):.0f} deg): bar long axis {bar_tilt()[0]:.1f} deg from flat, '
          f'bottom {lo[2] - S.TABLE_TOP:.3f} over the table', flush=True)
    # 6. centre it, hand down as low as it reaches, the lift lowers the rest until the bar stands; open, back off, lift up
    # the bar must stand within ~2 deg (on its 15 mm edge it tips at 5 deg): turn the hand by the rotation that takes the
    # bar's axis (measured, in the hand) to vertical, from the level forward frame (pitch and roll)
    Wb = tcp(B); ub = Wb[:3, :3].T @ bar_axes()[0]
    F0 = np.array([[0.0, -math.sin(psi_p), -math.cos(psi_p)], [0.0, math.cos(psi_p), -math.sin(psi_p)], [1.0, 0.0, 0.0]])   # columns: hand x, y, z, level
    ubw = F0 @ ub; ubw = ubw if ubw[2] > 0 else -ubw
    kx = np.cross(ubw, [0.0, 0.0, 1.0]); sn = np.linalg.norm(kx); cs = ubw[2]
    Rc = np.eye(3) if sn < 1e-9 else (lambda k, an: np.cos(an) * np.eye(3) + np.sin(an) * np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]]) + (1 - np.cos(an)) * np.outer(k, k))(kx / sn, math.atan2(sn, cs))
    Fc = Rc @ F0
    ap, xa, ja = tuple(-Fc[:, 2]), tuple(Fc[:, 0]), tuple(Fc[:, 1])
    print(f'  {B} straightens the bar: hand turned {math.degrees(math.atan2(sn, cs)):.1f} deg', flush=True)
    pb = tcp(B)[:3, 3]
    p1 = pb + [place[0] - c[0], place[1] - c[1], 0.0]
    need = pb[2] - (lo[2] - (S.TABLE_TOP + 0.003))
    zmin = pb[2]
    for z in np.arange(pb[2], need - 1e-6, -0.005):              # lowest hand height IK still reaches (< 3 mm, 3 deg)
        q_, e_, a_ = K.ik(B, np.array([p1[0], p1[1], z]), ap, ja, q0={n_: cmd[n_] for n_ in names}, lift=cmd['lift'], xaxis=xa,
                          w_jaw=3.0, w_x=3.0)
        if e_ > 0.003 or a_ > 3.0: break
        zmin = z
    p1[2] = max(zmin, need)
    line(B, pb, p1, ap, xa, n=4, speed=0.25, tag=f'{B} down', jaw_ax=ja, w=3.0)
    wait(0.2)
    lo, hi, c = bar()
    drop = lo[2] - (S.TABLE_TOP + 0.003)
    print(f'  {B} hand down at z {p1[2]:.3f} (lowest it reaches {zmin:.3f}): bar centre {np.round(c, 3)}, tilt {bar_tilt()[0]:.1f}, lift drops {max(drop, 0) * 1000:.0f} mm', flush=True)
    if drop > 0:
        move({'lift': cmd['lift'] - drop}, tmin=0.6)
        wait(0.3)
    lo, hi, c = bar()
    print(f'  {B} bar on the table: centre {np.round(c, 3)}, tilt {bar_tilt()[0]:.1f}, bottom {lo[2] - S.TABLE_TOP:.3f}', flush=True)
    gripper(B, jaw(21.0), 1.0); wait(0.4)                       # just free of it (wide and fast, the pads dragged it over)
    pb = tcp(B)[:3, 3]
    line(B, pb, pb - 0.08 * np.array(ap), ap, xa, n=3, speed=0.3, tag=f'{B} back off', jaw_ax=ja, w=3.0)
    gripper(B, OPEN, 0.5)
    move({'lift': LIFT}, tmin=0.6)
    lo, hi, c = bar()                                            # then over the bar's top, across, down into the ready pose
    pb = tcp(B)[:3, 3]; zc = hi[2] + 0.12
    line(B, pb, np.array([pb[0], pb[1], zc]), ap, xa, n=3, speed=0.5, tag=f'{B} rise', jaw_ax=ja, w=0.3)
    r = np.array(READY[B]); line(B, np.array([pb[0], pb[1], zc]), np.array([r[0], r[1], zc]), DOWN, None, n=4, speed=0.5, tag=f'{B} across')
    move(rq[B], speed=0.6)
    wait(1.0)
    lo, hi, c = bar(); tl = bar_tilt()
    upright = tl[0] > 80.0 and abs(lo[2] - S.TABLE_TOP) < 0.01
    print(f'RESULT cycle {n} ({A} -> {B}): lifted {lifted * 1000:.0f} mm, stood upright on the {B} side at {np.round(c, 3)}, '
          f'{math.hypot(c[0] - place[0], c[1] - place[1]) * 1000:.0f} mm from the spot, long axis {tl[0]:.1f} deg from flat '
          f'-> {"OK" if upright else "FAILED"}  ({state["t"]:.1f} s)', flush=True)
    return lifted > 0.05 and upright


n = 1
while app.is_running():                                          # odd cycles: left picks, right places; even: the other way
    ok = cycle('left', 'right', n) if n % 2 else cycle('right', 'left', n)
    if not ok or (args.cycles and n >= args.cycles):
        print(f'DONE: {n} cycle(s), last {"OK" if ok else "FAILED"}', flush=True)
        break
    n += 1
while args.loop and app.is_running():
    step()
app.close()
