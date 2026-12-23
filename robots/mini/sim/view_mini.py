"""Isaac viewer for mini v0 (experiment). Foot pinned; force drives hold a display pose.
Run: OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python sim/view_mini.py
Options: --headless --duration S (stability check), --zero (all joints at 0), --demo (arms move in a loop)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import argparse, os, sys, math
import xml.etree.ElementTree as ET
here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), '..', '..', 'scripts', 'common'))
ap = argparse.ArgumentParser()
ap.add_argument('--headless', action='store_true'); ap.add_argument('--duration', type=float, default=0.0)
ap.add_argument('--zero', action='store_true')
ap.add_argument('--no_arms', action='store_true', help='arms cut off after the shoulder-pitch link (torso inside visible)')
ap.add_argument('--demo', action='store_true', help='both arms run through a loop of moves (gripper opens / closes)')
ap.add_argument('--stand', action='store_true', help='on the bench stand (lift_stand.py) instead of the EasyMech: 17 cm lower, lift +0.17 in the pose')
ap.add_argument('--stand_base', action='store_true', help='(old flag: the stand on the EasyMech is now in mini.urdf, so this is the default view)')
args = ap.parse_args()
args.stand_base = False                                        # 2026-12-23: the base stand is in mini.urdf itself
import sim_app
app = sim_app.start(args.headless)
import numpy as np, omni.kit.commands, omni.usd
from pxr import Usd, UsdLux, UsdPhysics, UsdShade, Sdf, Gf
from isaacsim.asset.importer.urdf import _urdf
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation as Articulation
from isaacsim.core.utils.types import ArticulationAction

DEG = math.pi / 180
# display pose (degrees / metres): lift up a bit, left arm reaching forward to a shelf, right arm resting, head tilted down
POSE = {} if args.zero else {
    'lift': 0.35,
    'left_shoulder_pitch': -70, 'left_shoulder_roll': 8, 'left_elbow_pitch': -45, 'left_forearm_roll': 30, 'left_wrist_pitch': -20, 'left_wrist_pan': 25,
    **{'left_' + g: 25 for g in ('crank_a', 'crank_b', 'finger_a', 'finger_b', 'rocker_a', 'rocker_b')},   # gripper half open
    'right_shoulder_pitch': -25, 'right_shoulder_roll': -6, 'right_elbow_pitch': -80, 'right_wrist_pitch': -40, 'right_wrist_pan': -20,
    'head_pan': 10, 'head_tilt': 35}
sys.path.insert(0, here)
import mini_drives                                             # gains: THE place (geared joints 3.8 N m)

world = World(stage_units_in_meters=1.0, physics_dt=1 / 240.0, rendering_dt=1 / 60.0)
world.scene.add_ground_plane()
stage = omni.usd.get_context().get_stage()
UsdLux.DistantLight.Define(stage, Sdf.Path('/DistantLight')).CreateIntensityAttr(3000)
_, cfg = omni.kit.commands.execute('URDFCreateImportConfig')
cfg.merge_fixed_joints = False; cfg.fix_base = True; cfg.make_default_prim = True
cfg.self_collision = False; cfg.import_inertia_tensor = True; cfg.convex_decomp = False; cfg.distance_scale = 1.0
cfg.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
URDF = os.path.join(here, 'mini.urdf')
if args.no_arms:                                               # temp URDF without the upper arms and everything below
    tr = ET.parse(URDF); rt = tr.getroot()
    kids = {}
    for j in rt.findall('joint'): kids.setdefault(j.find('parent').get('link'), []).append((j, j.find('child').get('link')))
    drop = set(); stack = ['left_upper_arm', 'right_upper_arm']
    while stack:
        l = stack.pop(); drop.add(l); stack += [c for _, c in kids.get(l, [])]
    for j in list(rt.findall('joint')):
        if j.find('child').get('link') in drop: rt.remove(j)
    for l in list(rt.findall('link')):
        if l.get('name') in drop: rt.remove(l)
    for me in rt.iter('mesh'):
        me.set('filename', os.path.join(here, me.get('filename')))
    os.makedirs(os.path.join(here, 'usd'), exist_ok=True)
    URDF = os.path.join(here, 'usd', 'mini_no_arms.urdf'); tr.write(URDF)
    POSE = {k: v for k, v in POSE.items() if k in ('lift', 'head_pan', 'head_tilt')}
if args.stand:                              # temp URDF: column on the stand (bench: EasyMech / tote / chain out)
    sys.path.insert(0, here)
    import lift_stand as LS
    LS.configure(args.stand_base)
    tr = ET.parse(URDF); rt = tr.getroot()
    gone = lambda n: (not args.stand_base) and (n == 'base_body' or n.startswith(('wheel', 'roller', 'lidar')))
    for j in list(rt.findall('joint')):
        if gone(j.find('child').get('link')): rt.remove(j)
    for l in list(rt.findall('link')):
        if gone(l.get('name')): rt.remove(l)
    for l in rt.findall('link'):
        if l.get('name') in ('base_link', 'torso'):
            for tag in ('visual', 'collision'):
                for v in list(l.findall(tag)):
                    nm = v.get('name') or ''
                    if args.stand_base:
                        if l.get('name') == 'base_link' and nm.startswith(('foot_plate', 'post_4040')): l.remove(v)
                    elif l.get('name') == 'base_link' or nm.startswith(('chain_bracket', 'cable_in')): l.remove(v)
    for j in rt.findall('joint'):
        if j.get('name') == 'column_fixed':
            o = j.find('origin'); xyz = o.get('xyz').split(); xyz[2] = f'{LS.ZB / 1000:.4f}'; o.set('xyz', ' '.join(xyz))
    for me in rt.iter('mesh'):
        if not os.path.isabs(me.get('filename')): me.set('filename', os.path.join(here, me.get('filename')))
    base = next(l for l in rt.findall('link') if l.get('name') == 'base_link')
    os.makedirs(os.path.join(here, 'usd'), exist_ok=True)
    COL = {'desk_stand_ply': '0.80 0.68 0.50 1', 'desk_pillar': '0.72 0.58 0.40 1', 'stand_cradle': '0.92 0.92 0.90 1'}
    for nm, m in LS.scene_parts():
        fn = os.path.join(here, 'usd', f'stand_{nm}.stl'); LS.write_stl(fn, m, 1e-3)
        rgba = COL.get(nm, '0.30 0.30 0.32 1')
        for tag in ('visual', 'collision'):
            v = ET.SubElement(base, tag, name=f'{nm}_{tag[0]}'); ET.SubElement(v, 'origin', xyz='0 0 0', rpy='0 0 0')
            ET.SubElement(ET.SubElement(v, 'geometry'), 'mesh', filename=fn)
            if tag == 'visual':
                mt = ET.SubElement(v, 'material', name=f'stand_{nm}'); ET.SubElement(mt, 'color', rgba=rgba)
    URDF = os.path.join(here, 'usd', 'mini_stand_base.urdf' if args.stand_base else 'mini_stand.urdf'); tr.write(URDF)
    if 'lift' in POSE: POSE['lift'] = POSE['lift'] + (LS.SIM_ZB - LS.ZB) / 1000.0
    print(f'STAND: beam bottom {LS.ZB:.0f} mm, lift in the pose {POSE.get("lift", 0):.2f} (= sim {POSE.get("lift", 0) - (LS.SIM_ZB - LS.ZB) / 1000:.2f})')
usd = os.path.join(here, 'usd', ('mini_no_arms' if args.no_arms else 'mini') + ('_stand_base' if args.stand_base else '_stand' if args.stand else '') + '.usd'); os.makedirs(os.path.dirname(usd), exist_ok=True)
omni.kit.commands.execute('URDFParseAndImportFile', urdf_path=URDF, import_config=cfg, dest_path=usd)
from isaacsim.core.utils.stage import add_reference_to_stage
top = '/mini'
add_reference_to_stage(usd_path=usd, prim_path=top)
roots = [str(p.GetPath()) for p in stage.Traverse() if str(p.GetPath()).startswith(top + '/') and p.HasAPI(UsdPhysics.ArticulationRootAPI)]
assert len(roots) == 1, roots
n = mini_drives.apply(stage, top, POSE)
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
    if nm in POSE: q0[k] = POSE[nm] * (1.0 if nm == 'lift' else DEG)
robot.set_joint_positions(q0)
if not args.headless:
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=[1.6, -1.2, 1.25], target=[0.05, 0.0, 0.75])
    if args.no_arms:                                       # close look into the torso's open front
        from pxr import UsdGeom
        Mt = UsdGeom.Xformable(stage.GetPrimAtPath(top + '/torso')).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        P_ = lambda v: list(Mt.Transform(Gf.Vec3d(*v)))
        set_camera_view(eye=P_((0.42, -0.20, 0.16)), target=P_((0.040, 0.0, 0.035)))
# demo loop: keyframes for the LEFT arm (deg; lift m; 'jaw' = gripper opening), the right arm mirrors them half a loop later
GR = ('crank_a', 'crank_b', 'rocker_a', 'rocker_b', 'finger_a', 'finger_b')
KEYS = [  # (seconds to get there, pose)
    (2.0, dict(lift=0.35)),
    (2.5, dict(lift=0.35, shoulder_pitch=-70, shoulder_roll=8, elbow_pitch=-45, wrist_pitch=-20, wrist_pan=10, jaw=40)),
    (1.2, dict(lift=0.35, shoulder_pitch=-70, shoulder_roll=8, elbow_pitch=-45, wrist_pitch=-20, wrist_pan=10, jaw=8)),
    (2.5, dict(lift=0.50, shoulder_pitch=-110, shoulder_roll=15, elbow_pitch=-20, forearm_roll=60, wrist_pitch=-40, jaw=8)),
    (2.5, dict(lift=0.50, shoulder_pitch=-30, shoulder_roll=85, elbow_pitch=-60, forearm_roll=90, wrist_pitch=30, wrist_pan=40, jaw=8)),
    (2.5, dict(lift=0.40, shoulder_pitch=-60, shoulder_roll=0, elbow_pitch=-100, forearm_roll=-45, wrist_pitch=60, wrist_pan=-30, jaw=8)),
    (1.2, dict(lift=0.40, shoulder_pitch=-60, shoulder_roll=0, elbow_pitch=-100, forearm_roll=-45, wrist_pitch=60, wrist_pan=-30, jaw=40)),
    (2.5, dict(lift=0.35, jaw=0)),
]
T_LOOP = sum(t for t, _ in KEYS)
def arm_at(t):
    t = t % T_LOOP
    prev = KEYS[-1][1]
    for dt, p in KEYS:
        if t <= dt:
            a = 0.5 - 0.5 * math.cos(math.pi * t / dt)
            ks = set(prev) | set(p)
            return {k_: prev.get(k_, 0.0) + (p.get(k_, 0.0) - prev.get(k_, 0.0)) * a for k_ in ks}
        t -= dt; prev = p
    return KEYS[-1][1]
def demo_targets(t):
    q = q0.copy()
    for side, sg, ph in (('left', 1, 0.0), ('right', -1, T_LOOP / 2)):
        p = arm_at(t + ph)
        for j, v in p.items():
            if j == 'lift': continue
            for jn in ([f'{side}_{g}' for g in GR] if j == 'jaw' else [f'{side}_{j}']):
                if jn in names: q[names.index(jn)] = v * DEG * (sg if j in ('shoulder_roll', 'wrist_pan') else 1)
    if 'lift' in names: q[names.index('lift')] = arm_at(t)['lift']
    if 'head_pan' in names: q[names.index('head_pan')] = 25 * DEG * math.sin(2 * math.pi * t / T_LOOP)
    if 'head_tilt' in names: q[names.index('head_tilt')] = 35 * DEG
    return q
k, steps = 0, int(args.duration * 60)
while app.is_running() and (steps <= 0 or k < steps):
    if args.demo:
        robot.apply_action(ArticulationAction(joint_positions=demo_targets(k / 60.0), joint_indices=np.arange(len(names))))
    if args.headless:
        for _ in range(4): world.step(render=False)
    else:
        world.step(render=True)
    k += 1
q = robot.get_joint_positions()
err = {nm: (q[i] - q0[i]) / (1.0 if nm == 'lift' else DEG) for i, nm in enumerate(names)}
worst = max(err, key=lambda s: abs(err[s]))
print('finite', bool(np.isfinite(q).all()), 'largest pose error', worst, f'{err[worst]:.2f}', '(deg or m)')
print('pose errors:', {k_: round(v, 2) for k_, v in err.items() if abs(v) > 0.3})
app.close()
