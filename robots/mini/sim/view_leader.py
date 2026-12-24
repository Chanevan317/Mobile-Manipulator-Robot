"""Isaac viewer: the mini robot + its two LEADER arms (leader.urdf from build_leader.py) on a desk behind it.
The leader is moved through a demo loop (in real use: your hands); every frame the follower gets the leader's joint
angles 1:1 (same joint names); the squeeze handle (2 bars on the leader's twin claw) drives the follower's gripper 1:1. The lift stays put (foot pedal in real use).
Run (from robots/mini): OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python sim/view_leader.py
Options: --headless --duration S (check run), --still (no demo: leader hangs, follower copies it),
--closeup (camera on the left leader's pinch), --no_person (hide the see-through operator),
--leader_only (just the two leader arms on their station: no robot, desk or person)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import argparse, os, sys, math
import xml.etree.ElementTree as ET
here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(here, '..', '..', 'scripts', 'common'))
ap = argparse.ArgumentParser()
ap.add_argument('--headless', action='store_true'); ap.add_argument('--duration', type=float, default=0.0)
ap.add_argument('--still', action='store_true')
ap.add_argument('--front', action='store_true', help='camera in front of the leader (both hands)')
ap.add_argument('--sync', action='store_true', help='right arm mirrors the left at the same time (default: half a loop later)')
ap.add_argument('--closeup', action='store_true', help='camera close on the left leader hand (the pinch)')
ap.add_argument('--no_person', action='store_true', help='hide the see-through standing operator')
ap.add_argument('--leader_only', action='store_true', help='only the leader arms + station (no robot, desk, person)')
ap.add_argument('--shot', default='', help='save a viewport picture to this file after ~4 s (window mode)')
args = ap.parse_args()
if args.leader_only: args.no_person = True
import sim_app
app = sim_app.start(args.headless)
import numpy as np, omni.kit.commands, omni.usd
from pxr import Usd, UsdLux, UsdPhysics, UsdShade, UsdGeom, Sdf, Gf
from isaacsim.asset.importer.urdf import _urdf
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation as Articulation
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.stage import add_reference_to_stage
sys.path.insert(0, here)
import mini_drives
import leader_cad as LC                                       # hook position (operator's grip point)

DEG = math.pi / 180
LIFT = 0.35
LEADER_AT = (-1.15, 0.0)                     # leader (shoulder post) behind the robot; both face +x, operator behind the desk
import carb
carb.settings.get_settings().set('/rtx/raytracing/fractionalCutoutOpacity', True)
world = World(stage_units_in_meters=1.0, physics_dt=1 / 240.0, rendering_dt=1 / 60.0)
world.scene.add_ground_plane()
stage = omni.usd.get_context().get_stage()
UsdLux.DistantLight.Define(stage, Sdf.Path('/DistantLight')).CreateIntensityAttr(3000)
os.makedirs(os.path.join(here, 'usd'), exist_ok=True)


def import_robot(urdf, top, usd_name, xy=(0.0, 0.0)):
    _, cfg = omni.kit.commands.execute('URDFCreateImportConfig')
    cfg.merge_fixed_joints = False; cfg.fix_base = True; cfg.make_default_prim = True
    cfg.self_collision = False; cfg.import_inertia_tensor = True; cfg.convex_decomp = False; cfg.distance_scale = 1.0
    cfg.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
    usd = os.path.join(here, 'usd', usd_name)
    omni.kit.commands.execute('URDFParseAndImportFile', urdf_path=urdf, import_config=cfg, dest_path=usd)
    parent = UsdGeom.Xform.Define(stage, top + '_place')
    parent.AddTranslateOp().Set(Gf.Vec3d(xy[0], xy[1], 0.0))
    path = top + '_place/robot'
    add_reference_to_stage(usd_path=usd, prim_path=path)
    roots = [str(p.GetPath()) for p in stage.Traverse() if str(p.GetPath()).startswith(path + '/') and p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    assert len(roots) == 1, roots
    return path, roots[0]


if not args.leader_only:
    mini_top, mini_root = import_robot(os.path.join(here, 'mini.urdf'), '/mini', 'mini.usd')
ldr_top, ldr_root = import_robot(os.path.join(here, 'leader.urdf'), '/leader', 'leader.usd', LEADER_AT)
if not args.leader_only: print('drives mini', mini_drives.apply(stage, mini_top, {'lift': LIFT}))
nl = 0                                                       # leader: light position drives (in real use: your hands)
for prim in stage.Traverse():
    if not str(prim.GetPath()).startswith(ldr_top + '/'): continue
    if prim.IsA(UsdPhysics.RevoluteJoint):
        d = UsdPhysics.DriveAPI.Apply(prim, 'angular'); d.CreateTypeAttr().Set('force')
        d.CreateStiffnessAttr().Set(6.0 * DEG); d.CreateDampingAttr().Set(0.15 * DEG); d.CreateMaxForceAttr().Set(2.0); nl += 1
print('drives leader', nl)

# colours (the importer drops URDF colours on STL visuals): one matte material per URDF colour
mats = {}
def mat_for(rgb):
    if rgb in mats: return mats[rgb]
    mp = f'/Looks/urdf_rgb_{len(mats)}'
    m = UsdShade.Material.Define(stage, mp); sh = UsdShade.Shader.Define(stage, mp + '/Shader'); sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.85); sh.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(0.0)
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface'); mats[rgb] = m; return m
nb = 0
for urdf, top in ([] if args.leader_only else [(os.path.join(here, 'mini.urdf'), mini_top)]) + [(os.path.join(here, 'leader.urdf'), ldr_top)]:
    for prim in list(stage.Traverse()):
        if str(prim.GetPath()).startswith(top + '/') and prim.IsInstance(): prim.SetInstanceable(False)
    for lk in ET.parse(urdf).getroot().findall('link'):
        for v in lk.findall('visual'):
            col = v.find('material/color')
            if v.find('geometry/mesh') is None or col is None: continue
            rgb = tuple(round(float(x), 3) for x in col.get('rgba').split()[:3])
            vp = stage.GetPrimAtPath(f'{top}/{lk.get("name")}/visuals/{v.get("name")}')
            if not vp: continue
            for p in Usd.PrimRange(vp):
                if p.GetTypeName() == 'Mesh':
                    UsdShade.MaterialBindingAPI.Apply(p).Bind(mat_for(rgb), UsdShade.Tokens.strongerThanDescendants); nb += 1
print('colours bound to', nb, 'meshes')
if args.leader_only:                                         # hide the desk (a visual of the leader's torso link)
    for prim in stage.Traverse():
        if str(prim.GetPath()).startswith(ldr_top + '/') and '/visuals/desk' in str(prim.GetPath()):
            UsdGeom.Imageable(prim).MakeInvisible()

world.reset()
if not args.leader_only:
    mini = Articulation(prim_path=mini_root, name='mini'); mini.initialize()
ldr = Articulation(prim_path=ldr_root, name='leader'); ldr.initialize()
ln = ldr.dof_names
mn = mini.dof_names if not args.leader_only else []
print('leader dofs', ln)
q0 = np.zeros(len(mn))
if not args.leader_only: q0[mn.index('lift')] = LIFT; mini.set_joint_positions(q0)
GR = ('crank_a', 'crank_b', 'rocker_a', 'rocker_b', 'finger_a', 'finger_b')
SENSE = 'crank_a'                                            # the leader gripper joint with the AS5600
GRIP_X, GRIP_Z = 0.068, LC.BAR_Z / 1000                     # operator's hand on the bars, in front of the claw (hand frame)
if not args.headless:
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=[-2.35, -1.35, 1.75], target=[-0.45, 0.0, 0.85])
    if args.front:
        set_camera_view(eye=[LEADER_AT[0] + 0.75, LEADER_AT[1], 1.25], target=[LEADER_AT[0] + 0.10, LEADER_AT[1], 1.00])
    if args.closeup:
        set_camera_view(eye=[LEADER_AT[0] + 0.30, LEADER_AT[1] + 0.42, 1.05], target=[LEADER_AT[0] + 0.10, LEADER_AT[1] + 0.10, 0.90])
    if args.leader_only:
        set_camera_view(eye=[LEADER_AT[0] + 1.55, LEADER_AT[1] - 1.30, 1.45], target=[LEADER_AT[0] - 0.02, LEADER_AT[1], 0.62])   # whole station: leader + pedal tray on the floor

# STANDING operator (average adult, visual only; leader_ergo.py): shoulders 0.16 m behind and 0.16 m above the leader's
# shoulder joints (1.42 m above the floor at a 0.75 m desk), 0.36 m apart; upper arm 0.30 m, elbow -> pinch point 0.36 m.
# Hands follow the handle bars (2-link IK, elbows down and out); a grip farther than the arm reaches is counted.
L_UP, L_FORE = 0.30, 0.36
LT = np.array([LEADER_AT[0], LEADER_AT[1], 0.75 - LC.TABLE_Z / 1000])   # leader torso frame origin in the world
SH = {s: LT + np.array([LC.CHAIN[0][3][0] / 1000 - 0.16, m * 0.18, LC.CHAIN[0][3][2] / 1000 + 0.16]) for s, m in (('left', 1), ('right', -1))}
SKIN, CLOTH = (0.80, 0.62, 0.50), (0.25, 0.32, 0.45)
OPACITY = 0.30                                               # faded, so the leader stays visible
_ghost = {}
def ghost_mat(col):
    """matte, faded (cutout opacity: no refraction / reflections, so it does not look like glass)"""
    if col not in _ghost:
        mp = f'/Looks/operator_{len(_ghost)}'
        m_ = UsdShade.Material.Define(stage, mp); sh = UsdShade.Shader.Define(stage, mp + '/Shader')
        sh.SetSourceAsset('OmniPBR.mdl', 'mdl'); sh.SetSourceAssetSubIdentifier('OmniPBR', 'mdl')
        sh.CreateInput('diffuse_color_constant', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*col))
        sh.CreateInput('enable_opacity', Sdf.ValueTypeNames.Bool).Set(True)
        sh.CreateInput('opacity_constant', Sdf.ValueTypeNames.Float).Set(OPACITY)
        sh.CreateInput('reflection_roughness_constant', Sdf.ValueTypeNames.Float).Set(1.0)
        sh.CreateInput('specular_level', Sdf.ValueTypeNames.Float).Set(0.0)
        m_.CreateSurfaceOutput('mdl').ConnectToSource(sh.ConnectableAPI(), 'out')
        _ghost[col] = m_
    return _ghost[col]
def capsule_prim(path, r, col):
    c = UsdGeom.Capsule.Define(stage, path); c.CreateRadiusAttr(r); c.CreateAxisAttr('Z')
    c.CreateDisplayColorAttr([Gf.Vec3f(*col)]); c.CreateDisplayOpacityAttr([OPACITY])
    UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(ghost_mat(col))
    if args.no_person: UsdGeom.Imageable(c.GetPrim()).MakeInvisible()
    return c
def place(c, p0, p1):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float); d = p1 - p0; L = float(np.linalg.norm(d))
    c.GetHeightAttr().Set(max(L, 1e-4))
    rot = Gf.Rotation(Gf.Vec3d(0, 0, 1), Gf.Vec3d(*(d / max(L, 1e-9))))
    M = Gf.Matrix4d(); M.SetRotate(rot); M.SetTranslateOnly(Gf.Vec3d(*((p0 + p1) / 2)))
    xf = UsdGeom.Xformable(c.GetPrim()); xf.ClearXformOpOrder(); xf.AddTransformOp().Set(M)
PERSON = {}
if True:                                                     # body, standing
    shz = SH['left'][2]; bx = SH['left'][0] - LT[0] - 0.02; floor = -LT[2]   # bx: relative to LT
    hip = LT + np.array([bx - 0.01, 0.0, shz - LT[2] - 0.50])
    place(capsule_prim('/operator/torso', 0.13, CLOTH), hip + [0, 0, 0.08], LT + [bx, 0, shz - LT[2] - 0.08])
    place(capsule_prim('/operator/neck', 0.05, SKIN), LT + [bx, 0, shz - LT[2] + 0.02], LT + [bx + 0.01, 0, shz - LT[2] + 0.10])
    place(capsule_prim('/operator/head', 0.095, SKIN), LT + [bx + 0.02, 0, shz - LT[2] + 0.17], LT + [bx + 0.02, 0, shz - LT[2] + 0.21])
    place(capsule_prim('/operator/shoulders', 0.06, CLOTH), SH['left'], SH['right'])
    for s, m in (('left', 1), ('right', -1)):
        knee = hip + [0.02, m * 0.10, -0.45]; foot = np.array([hip[0] + 0.0, hip[1] + m * 0.11, LT[2] + floor + 0.05])
        place(capsule_prim(f'/operator/thigh_{s}', 0.075, CLOTH), hip + [0.0, m * 0.10, 0.0], knee)
        place(capsule_prim(f'/operator/shin_{s}', 0.055, CLOTH), knee, foot)
        PERSON[s] = [capsule_prim(f'/operator/upper_arm_{s}', 0.048, CLOTH), capsule_prim(f'/operator/forearm_{s}', 0.038, SKIN),
                     capsule_prim(f'/operator/hand_{s}', 0.040, SKIN)]
_J = {j.find('child').get('link'): (j.get('name'), [float(v) for v in j.find('origin').get('xyz').split()],
       j.find('axis').get('xyz') if j.find('axis') is not None else None, j.find('parent').get('link'))
      for j in ET.parse(os.path.join(here, 'leader.urdf')).getroot().findall('joint')}
def _rot(axis, t):
    c, s_ = math.cos(t), math.sin(t)
    return {'1 0 0': np.array([[1, 0, 0], [0, c, -s_], [0, s_, c]]), '0 1 0': np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]]),
            '0 0 1': np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])}[axis]
def grip_world(side, qd):
    """leader joint angles -> handle grip point in the world (leader URDF chain; torso frame = world axes)"""
    chain, l = [], f'leader_{side}_hand'
    while l != 'leader_torso': chain.append(_J[l]); l = _J[l][3]
    Rm, p = np.eye(3), np.zeros(3)
    for name, xyz, ax, _ in reversed(chain):
        p = p + Rm @ np.array(xyz); Rm = Rm @ _rot(ax, qd.get(name, 0.0))
    return LT + p + Rm @ np.array([GRIP_X, 0.0, GRIP_Z])         # between the 2 bars
REACH = {'left': [0, 0], 'right': [0, 0]}                     # frames beyond reach, frames
def pose_person(qd):
    for s, m in (('left', 1), ('right', -1)):
        sh, g = SH[s], grip_world(s, qd); d = g - sh; D = float(np.linalg.norm(d)); u = d / D
        REACH[s][1] += 1
        if D > L_UP + L_FORE - 0.005: REACH[s][0] += 1
        Dc = min(D, L_UP + L_FORE - 0.005)
        a = (L_UP ** 2 + Dc ** 2 - L_FORE ** 2) / (2 * Dc); h = math.sqrt(max(L_UP ** 2 - a * a, 0.0))
        pole = np.array([0.0, m * 0.6, -1.0]); pole -= u * (pole @ u); pole /= np.linalg.norm(pole)
        elbow = sh + u * a + pole * h; wrist = sh + u * Dc
        ua, fa, hd = PERSON[s]
        place(ua, sh, elbow); place(fa, elbow, wrist - u * 0.04); place(hd, wrist - u * 0.03, g)

# demo: keyframes for the LEFT leader (deg; 'jaw' = gripper angle, 0 closed .. 47.8 open), the right one mirrors them half
# a loop later. Work poses (top pick in front, top place to the side, side grasp) picked by leader_ergo.py as comfortable
# for the standing operator (first picked with the old finger rings; the handle study says they suit the bars too).
PICK = dict(shoulder_pitch=-14, shoulder_roll=5, elbow_pitch=-80, forearm_roll=67, wrist_pitch=96, wrist_pan=39)
PLACE = dict(shoulder_pitch=2, shoulder_roll=38, elbow_pitch=-55, forearm_roll=26, wrist_pitch=72, wrist_pan=-34)
SIDE = dict(shoulder_pitch=2, shoulder_roll=9, elbow_pitch=-9, forearm_roll=95, wrist_pitch=-64, wrist_pan=-69)
KEYS = [   # (no rest pose: hanging straight down the leader is ~1 cm beyond a standing person's reach; it only hangs there
           # when let go)
    (2.5, dict(PICK, jaw=40)), (1.0, dict(PICK, jaw=6)),
    (2.5, dict(PLACE, jaw=6)), (1.0, dict(PLACE, jaw=40)),
    (2.5, dict(SIDE, jaw=40)), (1.0, dict(SIDE, jaw=6)),
]
T_LOOP = sum(t for t, _ in KEYS)
def arm_at(t):
    t = t % T_LOOP; prev = KEYS[-1][1]
    for dt, p in KEYS:
        if t <= dt:
            a = 0.5 - 0.5 * math.cos(math.pi * t / dt)
            return {k: prev.get(k, 0.0) + (p.get(k, 0.0) - prev.get(k, 0.0)) * a for k in set(prev) | set(p)}
        t -= dt; prev = p
    return KEYS[-1][1]
def leader_targets(t):
    q = np.zeros(len(ln))
    if args.still: return q
    for side, sg, ph in (('left', 1, 0.0), ('right', -1, 0.0 if args.sync else T_LOOP / 2)):
        for j, v in arm_at(t + ph).items():
            if j == 'jaw':                                       # all 6 gripper joints at the same angle (as the follower)
                for g_ in GR: q[ln.index(f'{side}_{g_}')] = v * DEG
                continue
            jn = f'{side}_{j}'
            # mirror image of the left pose: joints about x (shoulder roll, wrist pan) AND about z (forearm roll) change sign
            if jn in ln: q[ln.index(jn)] = v * DEG * (sg if j in ('shoulder_roll', 'wrist_pan', 'forearm_roll') else 1)
    return q

k, steps, worst = 0, int(args.duration * 60), 0.0
while app.is_running() and (steps <= 0 or k < steps):
    ldr.apply_action(ArticulationAction(joint_positions=leader_targets(k / 60.0), joint_indices=np.arange(len(ln))))
    ql = ldr.get_joint_positions()                           # what the encoders would read
    qf = q0.copy()
    for i, nm in enumerate(ln if not args.leader_only else []):
        if nm.endswith('_' + SENSE):                             # the AS5600 on crank_a -> all 6 follower gripper joints
            side = nm.split('_')[0]
            for g in GR: qf[mn.index(f'{side}_{g}')] = ql[i]
        elif nm.split('_', 1)[1] in GR:
            continue
        elif nm in mn:
            qf[mn.index(nm)] = ql[i]
    if not args.leader_only: mini.apply_action(ArticulationAction(joint_positions=qf, joint_indices=np.arange(len(mn))))
    pose_person({nm: float(ql[i]) for i, nm in enumerate(ln)})
    if args.shot and k == 240:
        from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
        capture_viewport_to_file(get_active_viewport(), args.shot); print('shot', args.shot)
    if args.headless:
        for _ in range(4): world.step(render=False)
    else:
        world.step(render=True)
    if k > 120 and not args.leader_only:                     # follower tracking error vs the leader (arm joints)
        qm = mini.get_joint_positions()
        for i, nm in enumerate(ln):
            if nm in mn: worst = max(worst, abs(qm[mn.index(nm)] - ql[i]))
    k += 1
ql = ldr.get_joint_positions(); qm = mini.get_joint_positions() if not args.leader_only else ql
for s_, (out, n_) in REACH.items():
    print(f'operator {s_} hand: handle out of reach in {out} of {n_} frames ({100.0 * out / max(n_, 1):.1f} %)')
print('finite', bool(np.isfinite(ql).all() and np.isfinite(qm).all()), f'follower lag behind the leader, worst {worst / DEG:.1f} deg')
app.close()
