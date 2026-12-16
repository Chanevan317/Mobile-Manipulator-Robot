"""Isaac viewer (experiment, not part of the project): our EasyMech base + tote with MABEL's upper body on top.
Base pinned (fix_base); every joint holds its zero pose with force drives (gains below: guesses for a viewer, not
MABEL's real values). Run: OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python isaac_view_mabel.py
Options: --headless --duration S (stability test), --free_base."""
import argparse, os, sys, math
here = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(here, '..', '..'))   # robots/final -> repo root
sys.path.insert(0, os.path.join(REPO, 'scripts', 'common'))
ap = argparse.ArgumentParser()
ap.add_argument('--headless', action='store_true'); ap.add_argument('--duration', type=float, default=0.0)
ap.add_argument('--free_base', action='store_true')
args = ap.parse_args()
import sim_app
app = sim_app.start(args.headless)
import numpy as np, omni.kit.commands, omni.usd
from pxr import UsdLux, UsdPhysics, Sdf
from isaacsim.asset.importer.urdf import _urdf
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation as Articulation
import drives as D

DEG = math.pi / 180
JAW_OPEN_DEG = 25.0
GRIP_OPEN = 0.025          # m per finger (0 closed .. 0.044 open)
def mabel_gains(n):              # (kind, kp, kd, fmax) SI; None = not a MABEL joint
    if n.startswith('lift_'):                       return ('linear', 100000., 2000., 2000.)
    if n == 'torso':                                return ('angular', 3000., 100., 400.)
    if n == 'torso_yaw':                            return ('angular', 1500., 60., 120.)
    if n.startswith('neck'):                        return ('angular', 30., 1., 5.)
    if n.endswith(('arm_1', 'arm_2')):              return ('angular', 400., 15., 40.)
    if n.endswith(('arm_3', 'arm_4')):              return ('angular', 150., 6., 20.)
    if n.endswith(('arm_5', 'arm_6', 'arm_7', '_wrist')): return ('angular', 40., 1.5, 7.)
    if any(k in n for k in ('thumb', 'index', 'middle', 'ring_', 'pinky')): return ('angular', 2., 0.05, 1.5)
    return None

world = World(stage_units_in_meters=1.0, physics_dt=1 / 240.0, rendering_dt=1 / 60.0)
world.scene.add_ground_plane()
stage = omni.usd.get_context().get_stage()
UsdLux.DistantLight.Define(stage, Sdf.Path('/DistantLight')).CreateIntensityAttr(3000)
_, cfg = omni.kit.commands.execute('URDFCreateImportConfig')
cfg.merge_fixed_joints = False; cfg.fix_base = not args.free_base; cfg.make_default_prim = True
cfg.self_collision = False; cfg.import_inertia_tensor = True; cfg.convex_decomp = False; cfg.distance_scale = 1.0
cfg.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
usd = os.path.join(here, 'usd', 'final.usd'); os.makedirs(os.path.dirname(usd), exist_ok=True)
omni.kit.commands.execute('URDFParseAndImportFile', urdf_path=os.path.join(here, 'final.urdf'),
                          import_config=cfg, dest_path=usd)
from isaacsim.core.utils.stage import add_reference_to_stage
top = '/mabel_em'
add_reference_to_stage(usd_path=usd, prim_path=top)
roots = [str(p.GetPath()) for p in stage.Traverse() if str(p.GetPath()).startswith(top + '/') and p.HasAPI(UsdPhysics.ArticulationRootAPI)]
assert len(roots) == 1, roots
path = roots[0]
n = 0
for prim in stage.Traverse():
    if not str(prim.GetPath()).startswith(top + '/'): continue
    if not (prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint)): continue
    g = mabel_gains(prim.GetName()) or D.gains(prim.GetName())
    kind, kp, kd, fm = g
    if kind == 'angular': kp, kd = kp * DEG, kd * DEG
    d = UsdPhysics.DriveAPI.Apply(prim, kind); d.CreateTypeAttr().Set('force')
    d.CreateStiffnessAttr().Set(kp); d.CreateDampingAttr().Set(kd); d.CreateMaxForceAttr().Set(fm); n += 1
    if '_finger_' in prim.GetName(): d.CreateTargetPositionAttr().Set(GRIP_OPEN)   # show the grippers half open
    if '_jaw_' in prim.GetName(): d.CreateTargetPositionAttr().Set(JAW_OPEN_DEG)      # crab jaws: degrees
print('imported', path, 'drives', n)
# v13: MATTE finish on every material (URDF colours carry no roughness): rough, non-metal, low specular
from pxr import UsdShade, Sdf as _Sdf
nm_ = 0
for prim in stage.Traverse():
    if not str(prim.GetPath()).startswith(top + '/') or not prim.IsA(UsdShade.Shader): continue
    sh = UsdShade.Shader(prim); sid = sh.GetIdAttr().Get()
    if sid == 'UsdPreviewSurface':
        sh.CreateInput('roughness', _Sdf.ValueTypeNames.Float).Set(0.85); sh.CreateInput('metallic', _Sdf.ValueTypeNames.Float).Set(0.0)
        sh.CreateInput('useSpecularWorkflow', _Sdf.ValueTypeNames.Int).Set(0)
    else:                                                   # MDL (OmniPBR / OmniSurface)
        sh.CreateInput('reflection_roughness_constant', _Sdf.ValueTypeNames.Float).Set(0.85)
        sh.CreateInput('metallic_constant', _Sdf.ValueTypeNames.Float).Set(0.0)
        sh.CreateInput('specular_level', _Sdf.ValueTypeNames.Float).Set(0.2)
    nm_ += 1
print('matte shaders', nm_)
# v21: the head's WORK LIGHT (a real light, child of the head link: moves with the torso yaw / lift) + glow on the light
# diffuser and the status strip
from pxr import UsdLux, UsdGeom as _G, Gf as _Gf
heads = [p_ for p_ in stage.Traverse() if p_.GetName() == 'head_shell' and str(p_.GetPath()).startswith(top + '/')]
if heads:
    lt = UsdLux.RectLight.Define(stage, heads[0].GetPath().AppendChild('work_light'))
    lt.CreateWidthAttr(0.13); lt.CreateHeightAttr(0.012); lt.CreateNormalizeAttr(True); lt.CreateIntensityAttr(2500.0)
    lt.CreateEnableColorTemperatureAttr(True); lt.CreateColorTemperatureAttr(5000.0)
    xa = _G.XformCommonAPI(lt.GetPrim())
    xa.SetTranslate(_Gf.Vec3d(0.045, 0.0, 0.322 + 0.001)); xa.SetRotate(_Gf.Vec3f(0.0, -60.0, 0.0))   # emits along local -z -> 30 deg below forward
    print('work light at', lt.GetPath())
if os.environ.get('DEBUG_LOGO'):
    from pxr import UsdGeom as _UG
    for prim in stage.Traverse():
        if any(k in str(prim.GetPath()) for k in ('logo', 'chest', 'torso_frame', 'torso_cover', 'waist')):
            ex = _UG.Imageable(prim).ComputeWorldBound(0, _UG.Tokens.default_).ComputeAlignedRange() if prim.IsA(_UG.Imageable) else None
            print('LOGO', prim.GetPath(), prim.GetTypeName(), ex, _UG.Imageable(prim).ComputeVisibility() if prim.IsA(_UG.Imageable) else '')
# v23: the importer binds each STL to its own nested 'DefaultMaterial', which hides the URDF colour on some visuals (the
# logo came out white on the white chest, and the light strips never glowed). Make every URDF material binding win over
# the meshes below it.
from pxr import Usd as _U2
_n_inst = 0
for prim in list(stage.Traverse()):
    if str(prim.GetPath()).startswith(top + '/') and prim.IsInstance(): prim.SetInstanceable(False); _n_inst += 1
print('de-instanced', _n_inst)
# the importer drops URDF colours on STL visuals (each gets its own DefaultMaterial): read each visual's rgba from the
# URDF and bind a matte material of that colour to its meshes; light colours glow
import xml.etree.ElementTree as _ET
_ur = _ET.parse(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'final.urdf')).getroot()
_mats = {}; _nb = 0
GLOW_RGB = {(1.00, 0.97, 0.90): 3000.0, (0.10, 0.45, 0.95): 800.0}
def _mat_for(rgb):
    if rgb in _mats: return _mats[rgb]
    mp = f'{top}/Looks/urdf_rgb_{len(_mats)}'
    m = UsdShade.Material.Define(stage, mp); sh = UsdShade.Shader.Define(stage, mp + '/Shader')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('diffuseColor', _Sdf.ValueTypeNames.Color3f).Set(_Gf.Vec3f(*rgb))
    sh.CreateInput('roughness', _Sdf.ValueTypeNames.Float).Set(0.85); sh.CreateInput('metallic', _Sdf.ValueTypeNames.Float).Set(0.0)
    sh.CreateInput('specularColor', _Sdf.ValueTypeNames.Color3f).Set(_Gf.Vec3f(0.2, 0.2, 0.2))
    gl = [v for k, v in GLOW_RGB.items() if max(abs(a_ - b_) for a_, b_ in zip(k, rgb)) < 0.004]
    if gl: sh.CreateInput('emissiveColor', _Sdf.ValueTypeNames.Color3f).Set(_Gf.Vec3f(*[c * gl[0] / 800.0 for c in rgb]))
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface'); _mats[rgb] = m; return m
_named = {m.get('name'): m.find('color').get('rgba') for m in _ur.iter('material') if m.find('color') is not None}
for lk in _ur.findall('link'):
    for v in lk.findall('visual'):
        me = v.find('geometry/mesh'); mt = v.find('material')
        if me is None or mt is None: continue
        rgba = mt.find('color').get('rgba') if mt.find('color') is not None else _named.get(mt.get('name'))
        if not rgba: continue
        rgb = tuple(round(float(x), 3) for x in rgba.split()[:3])
        vn = v.get('name') or os.path.splitext(os.path.basename(me.get('filename')))[0]   # unnamed visual -> mesh file stem
        vp = stage.GetPrimAtPath(f'{top}/{lk.get("name")}/visuals/{vn}')
        if not vp: continue
        for prim in _U2.PrimRange(vp):
            if prim.IsA(UsdGeom.Mesh) if 'UsdGeom' in globals() else prim.GetTypeName() == 'Mesh':
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(_mat_for(rgb), UsdShade.Tokens.strongerThanDescendants); _nb += 1
print('urdf colours bound to', _nb, 'meshes,', len(_mats), 'colours')
if os.environ.get('DEBUG_LOGO3'):
    for pp in ('torso_cover/visuals/torso_logo', 'torso_cover/visuals/torso_chest', 'head_shell/visuals/head_work_light', 'torso_cover/visuals'):
        for prim in _U2.PrimRange(stage.GetPrimAtPath(top + '/' + pp)):
            r_ = UsdShade.MaterialBindingAPI(prim).GetDirectBindingRel()
            print('LOGO3', prim.GetPath(), prim.GetTypeName(), r_.GetTargets() if r_ else None, prim.HasAuthoredReferences())
if os.environ.get('DEBUG_KIDS'):
    for ln in ('l_forearm', 'l_shoulder_1', 'l_wrist', 'skirt', 'lift_base'):
        vp = stage.GetPrimAtPath(f'{top}/{ln}/visuals')
        if vp: print('KIDS', ln, [c.GetName() for c in vp.GetChildren()], [str(p_.GetPath()).split('/visuals/')[1] for p_ in _U2.PrimRange(vp) if p_.GetTypeName() == 'Mesh'][:6])
if os.environ.get('DEBUG_LOGO2'):
    from pxr import UsdGeom as _UG
    from pxr import Usd as _U
    for prim in _U.PrimRange(stage.GetPrimAtPath(top + '/torso_cover'), _U.TraverseInstanceProxies()):
        if prim.IsA(_UG.Gprim):
            ex = _UG.Imageable(prim).ComputeWorldBound(0, _UG.Tokens.default_).ComputeAlignedRange()
            mat, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
            print('LOGO2', prim.GetPath(), ex.GetMin()[0], ex.GetMax()[0], ex.GetMin()[2], ex.GetMax()[2], mat.GetPath() if mat else None)
if os.environ.get('DEBUG_SHADERS'):
    for prim in stage.Traverse():
        if str(prim.GetPath()).startswith(top + '/') and prim.IsA(UsdShade.Shader):
            sh = UsdShade.Shader(prim); print('SHADER', prim.GetPath(), sh.GetIdAttr().Get(), [(i.GetBaseName(), i.Get()) for i in sh.GetInputs()][:6],
                                              prim.GetAttribute('info:mdl:sourceAsset:subIdentifier').Get() if prim.HasAttribute('info:mdl:sourceAsset:subIdentifier') else '')
GLOW = {(1.00, 0.97, 0.90): ((1.0, 0.97, 0.9), 3000.0), (0.00, 0.64, 0.68): ((0.0, 0.64, 0.68), 800.0)}   # by base colour
for prim in stage.Traverse():
    pth = str(prim.GetPath())
    if not pth.startswith(top + '/') or not prim.IsA(UsdShade.Shader): continue
    sh = UsdShade.Shader(prim); col = None
    for nmi in ('diffuse_color_constant', 'diffuseColor'):
        ii = sh.GetInput(nmi)
        if ii and ii.Get() is not None: col = tuple(float(x) for x in ii.Get())
    hit = [v for k, v in GLOW.items() if col and max(abs(a_ - b_) for a_, b_ in zip(k, col)) < 0.004]
    if not hit: continue
    glow, inten = hit[0]
    if sh.GetIdAttr().Get() == 'UsdPreviewSurface':
        sh.CreateInput('emissiveColor', _Sdf.ValueTypeNames.Color3f).Set(_Gf.Vec3f(*glow))
    else:
        sh.CreateInput('enable_emission', _Sdf.ValueTypeNames.Bool).Set(True)
        sh.CreateInput('emissive_color', _Sdf.ValueTypeNames.Color3f).Set(_Gf.Vec3f(*glow))
        sh.CreateInput('emissive_intensity', _Sdf.ValueTypeNames.Float).Set(inten)
    print('glow', pth, col)
robot = world.scene.add(Articulation(prim_path=str(path), name='mabel_em'))
if not args.headless:
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=np.array([2.2, -1.8, 1.7]), target=np.array([0.1, 0.0, 0.8]))
world.reset()
p0 = np.array(robot.get_world_pose()[0]); k, steps = 0, int(args.duration * 60)
while app.is_running() and (steps <= 0 or k < steps):
    if args.headless:
        for _ in range(4): world.step(render=False)
    else:
        world.step(render=True)
    k += 1
if steps > 0:
    q = robot.get_joint_positions(); names = robot.dof_names
    i = int(np.argmax(np.abs(q)))
    print(f'base moved {np.linalg.norm(np.array(robot.get_world_pose()[0]) - p0) * 1000:.1f} mm, finite {bool(np.all(np.isfinite(q)))}, '
          f'largest |q| {abs(q[i]):.3f} at {names[i]} (dofs {len(q)})')
    big = [(nm, round(float(v), 3)) for nm, v in zip(names, q) if abs(v) > 0.05 and 'roller' not in nm and not nm.startswith('wheel')]
    print('joints off zero > 0.05:', big)
    print('fingers:', [(nm, round(float(v), 4)) for nm, v in zip(names, q) if '_finger_' in nm or '_jaw_' in nm])
app.close()
