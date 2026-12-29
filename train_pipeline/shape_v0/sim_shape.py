"""Isaac Sim scene for the shape-only policy test on the MINI (2026-12-29). Import AFTER sim_app.start().

    import sim_shape as SS
    sim = SS.ShapeSim(headless=True)
    ep = sim.new_episode(rng, split='train')      # new shelf, background, objects, robot randomization; robot at READY
    obs = sim.observe()                           # masks + depth of head / wrist camera, joint state, camera poses
    sim.act(action7)                              # one 1/30 s step with an arm + gripper command
    sim.result(ep)                                # success check

The robot: mini.urdf, base fixed at the world origin (base frame = world frame), RIGHT arm only; the left arm stays
folded down; the lift is set by the 'planner' (a known action) so the shelf is in the arm's reach, and held.
Cameras (no RGB is used anywhere):
    head   Orbbec Gemini 2 on the head_camera link (86 deg H, depth 0.15-10 m), rendered 320 x 180
    wrist  Orbbec Gemini 305 on right_wrist_camera_optical (94 deg H, depth 0.04-1 m), rendered 320 x 200
    each gives distance-to-image-plane depth + a semantic mask: 'target' -> 255, 'other' products -> 128, rest 0.
Randomized every episode (DR):
    shelf      board height 0.70-0.95, front edge x 0.33-0.37, depth 0.20-0.28, width, thickness, front lip 0-15 mm,
               back wall / side walls on or off, a lower board
    background back wall 0.05-1.2 m behind the shelf, side wall, 3-8 clutter boxes / cylinders (static), floor stays
    objects    2-6 (objects.py: random shapes + SimReady, per split), yaw, spacing; mass 20-90 g, friction 0.4-1.0
    robot      drive stiffness x0.7-1.3, command latency 0-2 frames, joint calibration error +-1.5 deg, lift +-1 cm
    cameras    head pan / tilt +-3 deg around its look-at, wrist camera mount +-2 deg
Depth noise and mask corruption are NOT here: perturb.py adds them when converting and when testing.
"""
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
MINI = os.path.join(REPO, 'robots', 'mini')
for p in (HERE, MINI, os.path.join(MINI, 'sim'), os.path.join(REPO, 'scripts', 'common'),
          os.path.join(REPO, 'scripts', 'scenes', 'scene_v1', 'lib')):
    if p not in sys.path:
        sys.path.insert(0, p)
import mini_paths  # noqa: E402,F401
import mini_drives  # noqa: E402
import mini_ik  # noqa: E402
import objects as OB  # noqa: E402

import omni.kit.commands  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, PhysxSchema  # noqa: E402
from isaacsim.asset.importer.urdf import _urdf  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation as Articulation  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.sensors.camera import Camera  # noqa: E402

FPS = 30
SIDE = 'right'
ARM = [f'{SIDE}_{n}' for n in mini_ik.ARM]                       # 6 arm joints, policy order
GR = ('crank_a', 'crank_b', 'rocker_a', 'rocker_b', 'finger_a', 'finger_b')
GRIP_J = [f'{SIDE}_{g}' for g in GR]
PHC, GL = -7.581968802113216, 36.0                               # arm_cad gripper: crank angle closed, link (mm)


def jaw(gap_mm):
    """gripper joint angle (rad) for a gap between the Fin Ray contact faces (2 mm when closed); handover_demo.py"""
    s = math.sin(math.radians(PHC)) + (gap_mm - 2.0) / 2.0 / GL
    return math.radians(math.degrees(math.asin(max(-1.0, min(1.0, s)))) - PHC)


OPEN = jaw(52.0)
CAMS = {
    'head': dict(res=(320, 180), hfov=86.0, depth=(0.15, 10.0)),
    'wrist': dict(res=(320, 200), hfov=94.0, depth=(0.04, 1.0)),
}
LABEL = {'target': 255, 'other': 128}
SR_ROOT = os.path.join(REPO, 'scenes', 'assets', 'simready')


def K_of(name):
    c = CAMS[name]; W, H = c['res']
    f = (W / 2) / math.tan(math.radians(c['hfov'] / 2))
    return np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.0]])


def _quat(R):
    """3x3 rotation -> Gf.Quatf (w, x, y, z)"""
    m = np.asarray(R, float); t = np.trace(m)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2; w = 0.25 * s
        x, y, z = (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    else:
        i = int(np.argmax(np.diag(m)))
        if i == 0:
            s = math.sqrt(1 + m[0, 0] - m[1, 1] - m[2, 2]) * 2; w = (m[2, 1] - m[1, 2]) / s; x = 0.25 * s
            y = (m[0, 1] + m[1, 0]) / s; z = (m[0, 2] + m[2, 0]) / s
        elif i == 1:
            s = math.sqrt(1 + m[1, 1] - m[0, 0] - m[2, 2]) * 2; w = (m[0, 2] - m[2, 0]) / s; y = 0.25 * s
            x = (m[0, 1] + m[1, 0]) / s; z = (m[1, 2] + m[2, 1]) / s
        else:
            s = math.sqrt(1 + m[2, 2] - m[0, 0] - m[1, 1]) * 2; w = (m[1, 0] - m[0, 1]) / s; z = 0.25 * s
            x = (m[0, 2] + m[2, 0]) / s; y = (m[1, 2] + m[2, 1]) / s
    return Gf.Quatf(float(w), float(x), float(y), float(z))


def _rot(axis, deg):
    a = math.radians(deg); ax = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


# USD camera looks along its -Z with +Y up. Optical frame (wrist): z forward, y down -> 180 deg about x.
R_OPT = np.diag([1.0, -1.0, -1.0])
# head_camera link: x forward, y left, z up -> camera -Z = +x, camera +Y = +z, camera +X = -y
R_HEAD = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], float)


def _labels(prim, label):
    try:
        from isaacsim.core.utils.semantics import add_labels, remove_labels
        remove_labels(prim, include_descendants=True)
        add_labels(prim, labels=[label], instance_name='class')
    except ImportError:
        from isaacsim.core.utils.semantics import add_update_semantics
        add_update_semantics(prim, label)


class ShapeSim:
    def __init__(self, headless=True):
        self.headless = headless
        self.world = World(stage_units_in_meters=1.0, physics_dt=1 / 240.0, rendering_dt=1 / FPS)
        self.world.scene.add_ground_plane()
        self.stage = omni.usd.get_context().get_stage()
        UsdLux.DomeLight.Define(self.stage, Sdf.Path('/World/dome')).CreateIntensityAttr(800.0)
        self.K = mini_ik.Mini()
        self._robot()
        self._materials()
        self.ep_n = 0
        self.ep_root = '/World/ep0'; UsdGeom.Xform.Define(self.stage, self.ep_root)
        self.world.reset()
        self.robot = Articulation(prim_path=self.root, name='mini'); self.robot.initialize()
        self.names = list(self.robot.dof_names)
        self._cameras()

    # ------------------------------------------------------------------ build once
    def _robot(self):
        _, cfg = omni.kit.commands.execute('URDFCreateImportConfig')
        cfg.merge_fixed_joints = False; cfg.fix_base = True; cfg.make_default_prim = True
        cfg.self_collision = False; cfg.import_inertia_tensor = True; cfg.convex_decomp = False; cfg.distance_scale = 1.0
        cfg.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
        urdf = os.path.join(MINI, 'mini.urdf')
        usd = os.path.join(MINI, 'usd', 'mini_shape.usd'); os.makedirs(os.path.dirname(usd), exist_ok=True)
        omni.kit.commands.execute('URDFParseAndImportFile', urdf_path=urdf, import_config=cfg, dest_path=usd)
        self.top = '/mini'
        add_reference_to_stage(usd_path=usd, prim_path=self.top)
        roots = [str(p.GetPath()) for p in self.stage.Traverse()
                 if str(p.GetPath()).startswith(self.top + '/') and p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        assert len(roots) == 1, roots
        self.root = roots[0]
        mini_drives.apply(self.stage, self.top, {'lift': 0.7})
        self.drives = {}
        for prim in list(self.stage.Traverse()):
            ps = str(prim.GetPath())
            if not ps.startswith(self.top + '/'):
                continue
            if prim.IsInstance():
                prim.SetInstanceable(False)
            if prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint):
                kind = 'angular' if prim.IsA(UsdPhysics.RevoluteJoint) else 'linear'
                d = UsdPhysics.DriveAPI(prim, kind)
                self.drives[prim.GetName()] = (d, d.GetStiffnessAttr().Get(), d.GetDampingAttr().Get())
        ur = ET.parse(urdf).getroot()                     # colours from the URDF (only for the viewer)
        mats = {}
        for lk in ur.findall('link'):
            for v in lk.findall('visual'):
                col = v.find('material/color')
                vp = self.stage.GetPrimAtPath(f'{self.top}/{lk.get("name")}/visuals/{v.get("name")}')
                if col is None or not vp:
                    continue
                rgb = tuple(round(float(x), 3) for x in col.get('rgba').split()[:3])
                if rgb not in mats:
                    mats[rgb] = self._mat(f'{self.top}/Looks/c{len(mats)}', rgb)
                for p in Usd.PrimRange(vp):
                    if p.GetTypeName() == 'Mesh':
                        UsdShade.MaterialBindingAPI.Apply(p).Bind(mats[rgb], UsdShade.Tokens.strongerThanDescendants)

    def _mat(self, path, rgb):
        m = UsdShade.Material.Define(self.stage, path); sh = UsdShade.Shader.Define(self.stage, path + '/Shader')
        sh.CreateIdAttr('UsdPreviewSurface')
        sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
        m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
        return m

    def _materials(self):
        """finger pads: TPU friction 1.0, 'max' combine + torsional patch (handover_demo.py's sim lessons)"""
        pm = UsdShade.Material.Define(self.stage, '/World/tpu')
        pa = UsdPhysics.MaterialAPI.Apply(pm.GetPrim()); pa.CreateStaticFrictionAttr(1.0); pa.CreateDynamicFrictionAttr(0.9)
        pa.CreateRestitutionAttr(0.0)
        PhysxSchema.PhysxMaterialAPI.Apply(pm.GetPrim()).CreateFrictionCombineModeAttr().Set('max')
        for f in ('finger_a', 'finger_b'):
            fp = self.stage.GetPrimAtPath(f'{self.top}/{SIDE}_{f}')
            if fp:
                UsdShade.MaterialBindingAPI.Apply(fp).Bind(pm, UsdShade.Tokens.strongerThanDescendants, 'physics')
                for cp in Usd.PrimRange(fp):
                    if cp.HasAPI(UsdPhysics.CollisionAPI):
                        self._torsion(cp)
        self.obj_mat = UsdShade.Material.Define(self.stage, '/World/objmat')
        self.obj_mat_api = UsdPhysics.MaterialAPI.Apply(self.obj_mat.GetPrim())
        self.obj_mat_api.CreateStaticFrictionAttr(0.7); self.obj_mat_api.CreateDynamicFrictionAttr(0.6)
        for p_ in self.stage.Traverse():
            if p_.IsA(UsdPhysics.Scene):
                PhysxSchema.PhysxSceneAPI.Apply(p_).CreateFrictionTypeAttr().Set('twoDirectional')

    @staticmethod
    def _torsion(prim, r=0.010):
        api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
        api.CreateTorsionalPatchRadiusAttr(r); api.CreateMinTorsionalPatchRadiusAttr(r / 2)

    def _cameras(self):
        """camera prims under the head_camera / wrist optical links, with depth + semantic segmentation"""
        self.cam_prims, self.cams = {}, {}
        for name, link in (('head', 'head_camera'), ('wrist', f'{SIDE}_wrist_camera_optical')):
            c = CAMS[name]
            path = f'{self.top}/{link}/shape_cam'
            cam = UsdGeom.Camera.Define(self.stage, path)
            f = 10.0; ha = 2 * f * math.tan(math.radians(c['hfov'] / 2))
            cam.CreateFocalLengthAttr(f); cam.CreateHorizontalApertureAttr(ha)
            cam.CreateVerticalApertureAttr(ha * c['res'][1] / c['res'][0])
            cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 30.0))
            x = UsdGeom.Xformable(cam.GetPrim()); x.ClearXformOpOrder()
            if name == 'wrist':                                    # G305 lens 16.5 mm in front of the mount (cameras.WRIST_G305)
                x.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.0165))
            self.cam_prims[name] = (x.AddOrientOp(), R_HEAD if name == 'head' else R_OPT)
            self.cam_prims[name][0].Set(_quat(self.cam_prims[name][1]))
            k = Camera(prim_path=path, name=f'shape_{name}', resolution=c['res'])
            k.initialize()
            k.add_distance_to_image_plane_to_frame()
            k.add_semantic_segmentation_to_frame()
            self.cams[name] = k
        self.cam_R = {n: v[1] for n, v in self.cam_prims.items()}

    # ------------------------------------------------------------------ per episode
    def _box(self, path, c, s, static=True, label=None):
        g = UsdGeom.Cube.Define(self.stage, path); g.CreateSizeAttr(1.0)
        x = UsdGeom.Xformable(g.GetPrim()); x.AddTranslateOp().Set(Gf.Vec3d(*map(float, c)))
        x.AddScaleOp().Set(Gf.Vec3f(*map(float, s)))
        UsdPhysics.CollisionAPI.Apply(g.GetPrim())
        g.CreateDisplayColorAttr([Gf.Vec3f(*np.random.uniform(0.2, 0.9, 3))])
        return g.GetPrim()

    def _cyl(self, path, c, r, h):
        g = UsdGeom.Cylinder.Define(self.stage, path); g.CreateRadiusAttr(float(r)); g.CreateHeightAttr(float(h))
        g.CreateAxisAttr('Z')
        UsdGeom.Xformable(g.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(*map(float, c)))
        UsdPhysics.CollisionAPI.Apply(g.GetPrim())
        return g.GetPrim()

    def _shelf(self, rng):
        e = dict(H=rng.uniform(0.70, 0.95), xf=rng.uniform(0.33, 0.37), dep=rng.uniform(0.20, 0.28),
                 y0=rng.uniform(-0.48, -0.40), y1=rng.uniform(-0.06, 0.02), t=rng.uniform(0.012, 0.025),
                 lip=rng.choice([0.0, rng.uniform(0.004, 0.015)]), back=rng.random() < 0.8,
                 sides=rng.random() < 0.6, lower=rng.random() < 0.5)
        r = self.ep_root + '/shelf'
        xc, yc = e['xf'] + e['dep'] / 2, (e['y0'] + e['y1']) / 2; wy = e['y1'] - e['y0']
        self._box(r + '/board', (xc, yc, e['H'] - e['t'] / 2), (e['dep'], wy, e['t']))
        if e['lip'] > 0:
            self._box(r + '/lip', (e['xf'] + 0.004, yc, e['H'] + e['lip'] / 2), (0.008, wy, e['lip']))
        if e['back']:
            self._box(r + '/back', (e['xf'] + e['dep'] + 0.008, yc, e['H'] + 0.15), (0.016, wy, 0.30))
        if e['sides']:
            for k, yy in (('sideL', e['y1'] + 0.008), ('sideR', e['y0'] - 0.008)):
                self._box(f'{r}/{k}', (xc, yy, e['H'] + 0.10), (e['dep'], 0.016, 0.20))
        if e['lower']:
            hl = e['H'] - rng.uniform(0.25, 0.40)
            self._box(r + '/lower', (xc, yc, hl), (e['dep'], wy, e['t']))
        for k, yy in (('postL', e['y1']), ('postR', e['y0'])):      # legs down to the floor
            self._box(f'{r}/{k}', (e['xf'] + 0.01, yy, e['H'] / 2), (0.02, 0.02, e['H']))
        return e

    def _background(self, rng, sh):
        r = self.ep_root + '/bg'
        xb = sh['xf'] + sh['dep'] + rng.uniform(0.05, 1.2)
        out = dict(wall_x=xb)
        if rng.random() < 0.85:
            self._box(r + '/wall', (xb + 0.05, rng.uniform(-1, 0.5), 1.2), (0.1, rng.uniform(2.0, 4.0), 2.4))
        if rng.random() < 0.5:
            ys = rng.uniform(-1.4, -0.6)
            self._box(r + '/swall', (rng.uniform(0.2, 1.2), ys - 0.05, 1.2), (rng.uniform(1.0, 2.5), 0.1, 2.4))
        n = int(rng.integers(3, 9))
        for i in range(n):
            x = rng.uniform(sh['xf'], xb); y = rng.uniform(-1.2, 0.8)
            if sh['xf'] - 0.02 < x < sh['xf'] + sh['dep'] + 0.05 and sh['y0'] - 0.05 < y < sh['y1'] + 0.05:
                x = sh['xf'] + sh['dep'] + rng.uniform(0.05, 0.4)         # never on the board itself
            if x < 0.25 and abs(y) < 0.45:
                continue
            h = rng.uniform(0.05, 1.4)
            if rng.random() < 0.6:
                self._box(f'{r}/c{i}', (x, y, h / 2), (rng.uniform(0.05, 0.5), rng.uniform(0.05, 0.5), h))
            else:
                self._cyl(f'{r}/c{i}', (x, y, h / 2), rng.uniform(0.03, 0.2), h)
        out['clutter'] = n
        return out

    def _object(self, path, spec, x, y, yaw, z, label):
        """a dynamic object: random shape from primitives, or a scaled SimReady package. Origin at the bottom centre."""
        slot = UsdGeom.Xform.Define(self.stage, path)
        xf = UsdGeom.Xformable(slot.GetPrim())
        xf.AddTranslateOp().Set(Gf.Vec3d(float(x), float(y), float(z)))
        xf.AddRotateZOp().Set(float(math.degrees(yaw)))
        prim = slot.GetPrim()
        if spec['kind'] == 'random':
            UsdPhysics.RigidBodyAPI.Apply(prim)
            for i, p in enumerate(spec['parts']):
                if p['geom'] == 'box':
                    g = UsdGeom.Cube.Define(self.stage, f'{path}/p{i}'); g.CreateSizeAttr(1.0)
                    gx = UsdGeom.Xformable(g.GetPrim())
                    gx.AddTranslateOp().Set(Gf.Vec3d(0, 0, p['z0'] + p['size'][2] / 2)); gx.AddScaleOp().Set(Gf.Vec3f(*p['size']))
                else:
                    g = UsdGeom.Cylinder.Define(self.stage, f'{path}/p{i}'); g.CreateRadiusAttr(p['d'] / 2)
                    g.CreateHeightAttr(p['h']); g.CreateAxisAttr('Z')
                    UsdGeom.Xformable(g.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(0, 0, p['z0'] + p['h'] / 2))
                UsdPhysics.CollisionAPI.Apply(g.GetPrim())
                UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(self.obj_mat, UsdShade.Tokens.strongerThanDescendants, 'physics')
                self._torsion(g.GetPrim())
            UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(spec['mass'])
        else:
            import scene as S
            import assets as SA
            asset = self.stage.DefinePrim(Sdf.Path(path + '/asset'), 'Xform')
            asset.GetReferences().AddReference(os.path.abspath(SA.usd_path(SR_ROOT, spec['pkg'])))
            vs = asset.GetVariantSets()
            if vs.HasVariantSet('PhysX'):
                vs.GetVariantSet('PhysX').SetVariantSelection('Enabled')
            S._deinstance(asset); S._fill_ops(asset)
            ax = UsdGeom.Xformable(asset)
            s = spec['scale']
            # scale, then move so the bounding box's bottom centre is at the slot origin
            ax.AddScaleOp(opSuffix='shape').Set(Gf.Vec3f(s, s, s))
            r = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']).ComputeRelativeBound(asset, prim).ComputeAlignedRange()
            lo, hi = r.GetMin(), r.GetMax()
            ax.AddTranslateOp(opSuffix='centre').Set(Gf.Vec3d(-(lo[0] + hi[0]) / 2 / s, -(lo[1] + hi[1]) / 2 / s, -lo[2] / s))
            ops = ax.GetOrderedXformOps()                          # centre must apply before the scale
            ax.SetXformOpOrder([o for o in ops if o.GetOpName().endswith('shape')] + [o for o in ops if o.GetOpName().endswith('centre')]
                               + [o for o in ops if not (o.GetOpName().endswith('shape') or o.GetOpName().endswith('centre'))])
            for c in S._colliders(asset):
                UsdPhysics.MeshCollisionAPI.Apply(c).CreateApproximationAttr('convexHull')
                UsdShade.MaterialBindingAPI.Apply(c).Bind(self.obj_mat, UsdShade.Tokens.strongerThanDescendants, 'physics')
                self._torsion(c)
            S._set_product_mass(asset, spec['mass'])
            for b in S._bodies(asset):                             # let PhysX compute the (scaled) inertia
                UsdPhysics.MassAPI.Apply(b).CreateDiagonalInertiaAttr().Set(Gf.Vec3f(0, 0, 0))
        _labels(prim, label)
        return prim

    def body(self, k):
        """the rigid-body prim of object k (pose read from it)"""
        prim = self.objs[k]['prim']
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return prim
        for p in Usd.PrimRange(prim):
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                return p
        return prim

    def pose(self, k):
        """object k's rigid body: (position, rotation 3x3) in the world"""
        M = np.array(UsdGeom.Xformable(self.body(k)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
        return M[:3, 3].copy(), M[:3, :3] / np.linalg.norm(M[:3, :3], axis=0)

    def mark(self):
        """remember every object's body pose now (after settling): the reference for bottom() and the success check"""
        for k, o in enumerate(self.objs):
            o['p0'], o['R0'] = self.pose(k)

    def bottom(self, k):
        """object k's bottom centre and yaw now (spawn spot moved / turned as its body moved since mark())"""
        o = self.objs[k]; p, R = self.pose(k)
        dR = R @ o['R0'].T
        base = np.array([o['xy0'][0], o['xy0'][1], o['z0']])
        b = p + dR @ (base - o['p0'])
        yaw = o['yaw0'] + math.atan2(dR[1, 0], dR[0, 0])
        return b, yaw, dR

    def _layout(self, rng, sh, split, n_obj):
        """object specs + spots on the board; the target inside the reachable patch. None if it can't be placed."""
        specs = [OB.sample(rng, split) for _ in range(n_obj)]
        xmin, xmax = sh['xf'] + 0.03, sh['xf'] + sh['dep'] - 0.03
        ymin, ymax = sh['y0'] + 0.03, sh['y1'] - 0.03
        spots = []
        tx = (max(xmin, 0.40), min(xmax, 0.50)); ty = (max(ymin, -0.32), min(ymax, -0.16))
        if tx[0] >= tx[1] or ty[0] >= ty[1]:
            return None
        for i, s in enumerate(specs):
            rad = OB.footprint_r(s)
            for _ in range(200):
                if i == 0:
                    x, y = rng.uniform(*tx), rng.uniform(*ty)
                else:
                    x, y = rng.uniform(xmin + rad, xmax - rad), rng.uniform(ymin + rad, ymax - rad)
                if all(math.hypot(x - a, y - b) > rad + ra + (0.040 if j == 0 else 0.012) for j, (a, b, ra) in enumerate(spots)):
                    spots.append((x, y, rad)); break
            else:
                if i == 0:
                    return None
                specs = specs[:i]; break
        return specs, [(x, y) for x, y, _ in spots]

    def new_episode(self, rng, split='train', n_obj=None, layout_tries=30):
        """rebuild shelf / background / objects, randomize the robot; robot at READY. Returns the episode dict."""
        self.world.stop()
        if self.stage.GetPrimAtPath(self.ep_root):
            self.stage.RemovePrim(self.ep_root)
        self.ep_n += 1
        self.ep_root = f'/World/ep{self.ep_n}'
        UsdGeom.Xform.Define(self.stage, self.ep_root)
        for _ in range(layout_tries):
            sh = self._shelf(rng)
            lay = self._layout(rng, sh, split, n_obj or int(rng.integers(2, 7)))
            if lay is not None:
                break
            self.stage.RemovePrim(self.ep_root + '/shelf')
        else:
            raise RuntimeError('no layout')
        specs, spots = lay
        bg = self._background(rng, sh)
        self.objs = []
        fr = float(rng.uniform(0.4, 1.0))
        for i, (s, (x, y)) in enumerate(zip(specs, spots)):
            yaw = rng.uniform(-math.pi, math.pi)
            prim = self._object(f'{self.ep_root}/obj{i}', s, x, y, yaw, sh['H'] + sh['lip'] * 0 + 0.002, 'target' if i == 0 else 'other')
            self.objs.append(dict(spec=s, prim=prim, yaw0=yaw, xy0=(x, y), z0=sh['H']))
        self.obj_mat_api.GetStaticFrictionAttr().Set(fr); self.obj_mat_api.GetDynamicFrictionAttr().Set(fr * 0.85)
        # robot randomization
        kps = float(rng.uniform(0.7, 1.3))
        for n, (d, kp, kd) in self.drives.items():
            if n.startswith(SIDE) or n == 'lift':
                d.GetStiffnessAttr().Set(kp * kps); d.GetDampingAttr().Set(kd * math.sqrt(kps))
        self.latency = int(rng.integers(0, 3))
        self.calib = {n: math.radians(rng.uniform(-1.5, 1.5)) for n in ARM}
        Rw = _rot(rng.normal(size=3), rng.uniform(0, 2.0))
        self.cam_prims['wrist'][0].Set(_quat(R_OPT @ Rw)); self.cam_R['wrist'] = R_OPT @ Rw
        self.world.reset()
        self.robot.initialize()
        self.names = list(self.robot.dof_names)
        ep = dict(shelf=sh, bg=bg, split=split, specs=specs, spots=spots, kp_scale=kps, latency=self.latency,
                  calib_deg={n: math.degrees(v) for n, v in self.calib.items()}, friction=fr)
        return ep

    # ------------------------------------------------------------------ control
    def set_robot(self, q, lift, head):
        """teleport the robot: q = dict of arm joints (model angles), gripper OPEN, lift, head (pan, tilt)"""
        self.cmd = {n: 0.0 for n in self.names}
        self.cmd.update({n: v for n, v in q.items()}); self.cmd['lift'] = lift
        self.cmd['head_pan'], self.cmd['head_tilt'] = head
        for g in GRIP_J:
            self.cmd[g] = OPEN
        # the left arm folded straight down (zero pose) is clear of everything
        real = self._real(self.cmd)
        self.robot.set_joint_positions(np.array([real[n] for n in self.names]))
        self.queue = [dict(real)] * (self.latency + 1)
        self._apply(real)

    def _real(self, c):
        """model command -> what the sim joint gets (the calibration error moves the real arm off the model pose)"""
        r = dict(c)
        for n, d in self.calib.items():
            r[n] = c[n] + d
        return r

    def _apply(self, real):
        self.robot.apply_action(ArticulationAction(joint_positions=np.array([real[n] for n in self.names]),
                                                   joint_indices=np.arange(len(self.names))))

    def act(self, a):
        """one control step (1/30 s): a = 6 arm joints (rad, model), gripper angle (rad), lift (m)"""
        for n, v in zip(ARM, a[:6]):
            self.cmd[n] = float(v)
        for g in GRIP_J:
            self.cmd[g] = float(a[6])
        self.cmd['lift'] = float(np.clip(a[7], 0.0, 0.871))
        self.queue.append(self._real(self.cmd))
        self._apply(self.queue.pop(0))
        self.world.step(render=True)

    def settle(self, n):
        for _ in range(n):
            self._apply(self.queue[-1]); self.world.step(render=True)

    def state(self):
        """8 values: 6 arm joints (model angles, i.e. measured minus the calibration error), gripper angle, lift"""
        q = self.robot.get_joint_positions()
        ix = {n: i for i, n in enumerate(self.names)}
        arm = [float(q[ix[n]]) - self.calib[n] for n in ARM]
        return np.array(arm + [float(q[ix[f'{SIDE}_crank_a']]), float(q[ix['lift']])], np.float32)

    def model_q(self):
        s = self.state()
        return {**{n: float(v) for n, v in zip(ARM, s[:6])}, 'lift': float(s[7])}

    # ------------------------------------------------------------------ cameras
    def cam_pose(self, name):
        """camera optical pose (x right, y down, z forward) in the world, 4x4, from the real (simulated) joints"""
        k = self.cams[name]
        prim = self.stage.GetPrimAtPath(k.prim_path)
        M = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
        M[:3, :3] = M[:3, :3] @ R_OPT                              # USD camera (-Z fwd, +Y up) -> optical
        return M

    def observe(self, renders=2):
        """{'head_mask', 'head_depth' (uint16 mm), 'wrist_mask', 'wrist_depth', 'state', 'head_pose', 'wrist_pose'}.
        Extra renders without physics so the pictures match the joints (stale render lesson, train_pipeline item 30)."""
        for _ in range(renders):
            self.world.render()
        out = {}
        for name, k in self.cams.items():
            d = np.asarray(k.get_depth(), np.float32)
            lo, hi = CAMS[name]['depth']
            d = np.where(np.isfinite(d) & (d >= lo) & (d <= hi), d, 0.0)
            seg = k._custom_annotators['semantic_segmentation'].get_data()
            ids = np.asarray(seg['data'])
            if ids.ndim == 3:
                ids = ids[..., 0]
            m = np.zeros(ids.shape, np.uint8)
            for i, lab in seg['info'].get('idToLabels', {}).items():
                cl = lab.get('class') if isinstance(lab, dict) else lab
                if cl in LABEL:
                    m[ids == int(i)] = LABEL[cl]
            out[f'{name}_mask'] = m
            out[f'{name}_depth'] = np.clip(d * 1000.0, 0, 65535).astype(np.uint16)
            out[f'{name}_pose'] = self.cam_pose(name).astype(np.float32)
        out['state'] = self.state()
        return out

    # ------------------------------------------------------------------ head aim
    def head_aim(self, lift, target, rng=None, jitter=3.0):
        """pan / tilt that points the head camera's x axis at target (+ jitter deg)"""
        best = None
        for pan in np.radians(np.arange(-60, 1, 2)):
            for tilt in np.radians(np.arange(0, 60, 2)):
                W = self.K.link('head_camera', {'lift': lift, 'head_pan': pan, 'head_tilt': tilt})
                v = target - W[:3, 3]; v /= np.linalg.norm(v)
                e = 1 - float(W[:3, 0] @ v)
                if best is None or e < best[0]:
                    best = (e, pan, tilt)
        pan, tilt = best[1], best[2]
        if rng is not None:
            pan += math.radians(rng.uniform(-jitter, jitter)); tilt += math.radians(rng.uniform(-jitter, jitter))
        return float(pan), float(tilt)
