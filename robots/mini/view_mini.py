"""Isaac viewer for mini v0 (experiment). Foot pinned; force drives hold a display pose.
Run: OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python view_mini.py
Options: --headless --duration S (stability check), --zero (all joints at 0)."""
import argparse, os, sys, math
import xml.etree.ElementTree as ET
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'scripts', 'common'))
ap = argparse.ArgumentParser()
ap.add_argument('--headless', action='store_true'); ap.add_argument('--duration', type=float, default=0.0)
ap.add_argument('--zero', action='store_true')
args = ap.parse_args()
import sim_app
app = sim_app.start(args.headless)
import numpy as np, omni.kit.commands, omni.usd
from pxr import Usd, UsdLux, UsdPhysics, UsdShade, Sdf, Gf
from isaacsim.asset.importer.urdf import _urdf
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation as Articulation

DEG = math.pi / 180
# display pose (degrees / metres): lift up a bit, left arm reaching forward to a shelf, right arm resting, head tilted down
POSE = {} if args.zero else {
    'lift': 0.35,
    'left_shoulder_pitch': -70, 'left_shoulder_roll': 8, 'left_elbow_pitch': -45, 'left_forearm_roll': 30, 'left_wrist_pitch': -20, 'left_wrist_pan': 25,
    'left_finger_a': 0.02, 'left_finger_b': 0.02,
    'right_shoulder_pitch': -25, 'right_shoulder_roll': -6, 'right_elbow_pitch': -80, 'right_wrist_pitch': -40, 'right_wrist_pan': -20,
    'head_pan': 10, 'head_tilt': 35}
def gains(n):            # (kind, kp, kd, fmax) SI, STS3215 values from the repo's drives.py; shoulder pitch = 2:1 belt
    if 'roller' in n: return ('angular', 0., 0., 0.)          # passive mecanum rollers (repo drives.py)
    if n.startswith('wheel'): return ('angular', 0., 2., 6.)   # wheels: velocity-driven; here just held by damping
    if n == 'lift': return ('linear', 100000., 2000., 2000.)
    if 'finger' in n: return ('linear', 2000., 100., 30.)
    if n.endswith('shoulder_pitch'): return ('angular', 80., 3., 3.8)
    return ('angular', 20., 0.8, 1.9)

world = World(stage_units_in_meters=1.0, physics_dt=1 / 240.0, rendering_dt=1 / 60.0)
world.scene.add_ground_plane()
stage = omni.usd.get_context().get_stage()
UsdLux.DistantLight.Define(stage, Sdf.Path('/DistantLight')).CreateIntensityAttr(3000)
_, cfg = omni.kit.commands.execute('URDFCreateImportConfig')
cfg.merge_fixed_joints = False; cfg.fix_base = True; cfg.make_default_prim = True
cfg.self_collision = False; cfg.import_inertia_tensor = True; cfg.convex_decomp = False; cfg.distance_scale = 1.0
cfg.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
URDF = os.path.join(here, 'mini.urdf')
usd = os.path.join(here, 'usd', 'mini.usd'); os.makedirs(os.path.dirname(usd), exist_ok=True)
omni.kit.commands.execute('URDFParseAndImportFile', urdf_path=URDF, import_config=cfg, dest_path=usd)
from isaacsim.core.utils.stage import add_reference_to_stage
top = '/mini'
add_reference_to_stage(usd_path=usd, prim_path=top)
roots = [str(p.GetPath()) for p in stage.Traverse() if str(p.GetPath()).startswith(top + '/') and p.HasAPI(UsdPhysics.ArticulationRootAPI)]
assert len(roots) == 1, roots
n = 0
for prim in stage.Traverse():
    if not str(prim.GetPath()).startswith(top + '/'): continue
    if not (prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint)): continue
    kind, kp, kd, fm = gains(prim.GetName())
    if kind == 'angular': kp, kd = kp * DEG, kd * DEG
    d = UsdPhysics.DriveAPI.Apply(prim, kind); d.CreateTypeAttr().Set('force')
    d.CreateStiffnessAttr().Set(kp); d.CreateDampingAttr().Set(kd); d.CreateMaxForceAttr().Set(fm)
    d.CreateTargetPositionAttr().Set(float(POSE.get(prim.GetName(), 0.0))); n += 1
print('drives', n)
for prim in stage.Traverse():
    if prim.GetName() in ('left_elbow_pitch', 'left_shoulder_pitch') and (prim.IsA(UsdPhysics.RevoluteJoint)):
        j = UsdPhysics.RevoluteJoint(prim); d = UsdPhysics.DriveAPI(prim, 'angular')
        print('JOINT', prim.GetPath(), 'axis', j.GetAxisAttr().Get(), 'lim', j.GetLowerLimitAttr().Get(), j.GetUpperLimitAttr().Get(),
              'target', d.GetTargetPositionAttr().Get(), 'body0', j.GetBody0Rel().GetTargets(), 'rot0', j.GetLocalRot0Attr().Get())

# colours: the importer drops URDF colours on STL visuals -> bind a matte material per URDF colour (as commercial v1)
for prim in list(stage.Traverse()):
    if str(prim.GetPath()).startswith(top + '/') and prim.IsInstance(): prim.SetInstanceable(False)
ur = ET.parse(URDF).getroot(); mats = {}; nb = 0
GLOW = {(1.0, 0.97, 0.9): 3.0, (0.1, 0.45, 0.95): 1.0}
def mat_for(rgb):
    if rgb in mats: return mats[rgb]
    mp = f'{top}/Looks/urdf_rgb_{len(mats)}'
    m = UsdShade.Material.Define(stage, mp); sh = UsdShade.Shader.Define(stage, mp + '/Shader'); sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.85); sh.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(0.0)
    sh.CreateInput('specularColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.2, 0.2, 0.2))
    g = [v for k, v in GLOW.items() if max(abs(a - b) for a, b in zip(k, rgb)) < 0.004]
    if g: sh.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*[c * g[0] for c in rgb]))
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface'); mats[rgb] = m; return m
for lk in ur.findall('link'):
    for v in lk.findall('visual'):
        me = v.find('geometry/mesh'); col = v.find('material/color')
        if me is None or col is None: continue
        rgb = tuple(round(float(x), 3) for x in col.get('rgba').split()[:3])
        vp = stage.GetPrimAtPath(f'{top}/{lk.get("name")}/visuals/{v.get("name")}')
        if not vp: continue
        for p in Usd.PrimRange(vp):
            if p.GetTypeName() == 'Mesh':
                UsdShade.MaterialBindingAPI.Apply(p).Bind(mat_for(rgb), UsdShade.Tokens.strongerThanDescendants); nb += 1
print('colours bound to', nb, 'meshes,', len(mats), 'colours')
# head work light (constant 5000 K, aimed 30 deg below forward), moves with the head
hp = stage.GetPrimAtPath(top + '/head')
if hp:
    lt = UsdLux.RectLight.Define(stage, hp.GetPath().AppendChild('work_light'))
    lt.CreateWidthAttr(0.08); lt.CreateHeightAttr(0.008); lt.CreateNormalizeAttr(True); lt.CreateIntensityAttr(2500.0)
    lt.CreateEnableColorTemperatureAttr(True); lt.CreateColorTemperatureAttr(5000.0)
    from pxr import UsdGeom
    xa = UsdGeom.XformCommonAPI(lt.GetPrim()); xa.SetTranslate(Gf.Vec3d(0.031, 0.0, -0.022)); xa.SetRotate(Gf.Vec3f(0.0, -60.0, 0.0))

world.reset()
robot = Articulation(prim_path=roots[0], name='mini'); robot.initialize()
names = robot.dof_names; print('dofs', names)
q0 = np.zeros(len(names))
for k, nm in enumerate(names):
    if nm in POSE: q0[k] = POSE[nm] * (1.0 if (nm == 'lift' or 'finger' in nm) else DEG)
robot.set_joint_positions(q0)
if not args.headless:
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=[1.6, -1.2, 1.25], target=[0.05, 0.0, 0.75])
k, steps = 0, int(args.duration * 60)
while app.is_running() and (steps <= 0 or k < steps):
    if args.headless:
        for _ in range(4): world.step(render=False)
    else:
        world.step(render=True)
    k += 1
q = robot.get_joint_positions()
err = {nm: (q[i] - q0[i]) / (1.0 if (nm == 'lift' or 'finger' in nm) else DEG) for i, nm in enumerate(names)}
worst = max(err, key=lambda s: abs(err[s]))
print('finite', bool(np.isfinite(q).all()), 'largest pose error', worst, f'{err[worst]:.2f}', '(deg or m)')
print('pose errors:', {k_: round(v, 2) for k_, v in err.items() if abs(v) > 0.3})
app.close()
