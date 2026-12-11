"""Full robot URDF: mobile base (mecanum with passive rollers), lift, carriage, two SCARA arms built from the CAD parts.
Writes a package:  <out>/meshes/visual/*.stl, <out>/meshes/collision/*.stl (metres) and
  urdf/mobile_manipulator_prototype.urdf (+ _ros)  column 0.18 m toward the front (working face), arms right beside it at
                                              y = +-0.15 with their zero pose 45 deg toward the rear tote (layout study 2026-11-06)
The old v0 layout (column at the rear, arms forward on carriage beams) was deleted on 2026-11-09 (user).
  urdf/mobile_manipulator_prototype_mono_arm.urdf (+ _ros)  EXPERIMENT (user, 2026-11-10; does not replace prototype):
                                              one arm whose shoulder is a ring bearing AROUND the lift column
                                              (shoulder axis = column axis), +-170 deg, ring driven by an STS3215 + 4:1 gear"""
import sys, os, math, collections, json
import numpy as np
sys.path.insert(0, '.')
from build import *
from stlio import write_stl, read_stl

OUT = sys.argv[1] if len(sys.argv) > 1 else 'out/mobile_manipulator_description'
VIS = os.path.join(OUT, 'meshes', 'visual'); COL = os.path.join(OUT, 'meshes', 'collision')
for d in (VIS, COL, os.path.join(OUT, 'urdf')):
    os.makedirs(d, exist_ok=True)

MM = 0.001
RHO_PRINT = 0.80e-3 * (1.24 / 1.27)  # PLA 1.24 vs PETG 1.27 g/cm^3, same effective fill
# prototype layout (see the docstring): column x, arm mount y, arm zero-pose yaw (left; right is mirrored)
PROTO_CX, PROTO_ARM_Y, PROTO_YAW = 0.18, 0.15, math.radians(90.0)   # mount yaw +-90 since 2026-11-25 (was 135: each arm's
# blind sector pointed forward-inward, nothing in the centre strip was reachable; dual layout study)
# SIDE layout test (user, 2026-11-18: "side tote, side lift"): the one-arm robot with the column in the middle of the
# right side edge and the tote turned lengthwise along the left side. The arm works over the front edge with a ~90 deg
# swing to the tote (front layout: ~180), and the scene camera sits 0.18 m further back from what it looks at.
SIDE_CX, SIDE_CY = 0.0, -0.18               # column axis in base_link (front layout: (PROTO_CX, 0))
SIDE_TOTE = (0.0, 0.075, math.pi / 2)       # tote centre x, y and yaw (0.48 along x, y -0.10 .. 0.25)
# ONE-ARM PROTOTYPE since 2026-11-23 (user: the ring replaced by the mono HOLDER; front only; "the lift slightly on the
# side to keep the carriage at center", the carriage facing the side it was shifted from): mono_holder.py. The column
# stands MH.ARM_DX right of the centre, turned -90 deg (its gantry plate faces the centre); the arm's own shoulder on the
# centreline, zero pose to the LEFT; the tote on the BASE behind the arm, as in the original design (MH.BASE_TOTE). Layout name 'prototype_mono_arm' (the ring layouts are parked as
# 'prototype_mono_ring' / 'prototype_mono_ring_side').
import mono_holder as MH
import dual_holder as DH
SINGLE_CX, SINGLE_CY = MH.ROBOT_X, -MH.ARM_DX * 0.001   # column axis in base_link: ROBOT_X forward, 0.122 right (shoulder at (ROBOT_X + ARM_DY, 0))
SINGLE_YAW = -math.pi / 2                   # column / carriage yaw: carriage +y = robot front, carriage -x = robot left
# lift speed limit (m/s): 0.10 since 2026-11-06 (user decision; 8 mm-lead C-Beam + closed-loop NEMA 23 at ~750 rpm).
# Was 0.05 until then. Re-time on the real lift and keep sim and real equal (it shapes the motion policies learn).
LIFT_SPEED = 0.10
RHO_STEEL = 7.85e-3
RHO_BRASS = 8.5e-3


# ---------------------------------------------------------------- mass properties
def mass_props(V, F, mass=None, rho=None):
    """Return (mass_kg, com_m, inertia_kg_m2 about com) for a closed mesh in mm."""
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    v = np.einsum('ij,ij->i', a, np.cross(b, c)) / 6.0
    vol = v.sum()
    com = (v[:, None] * (a + b + c) / 4.0).sum(0) / vol
    s = a + b + c
    C = np.zeros((3, 3))
    for x in (a, b, c, s):
        C += np.einsum('i,ij,ik->jk', v, x, x)
    C /= 20.0
    m = mass if mass is not None else vol * rho / 1000.0          # kg (rho in g/mm^3)
    k = m / vol
    C = C * k                                                      # kg mm^2
    I0 = np.trace(C) * np.eye(3) - C
    Icom = I0 - m * (np.dot(com, com) * np.eye(3) - np.outer(com, com))
    return m, com * MM, Icom * MM * MM


def combine(props):
    m = sum(p[0] for p in props)
    com = sum(p[0] * p[1] for p in props) / m
    I = np.zeros((3, 3))
    for mi, ci, Ii in props:
        d = ci - com
        I += Ii + mi * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return m, com, I


def box_props(m, size, xyz=(0, 0, 0)):
    x, y, z = size
    return m, np.asarray(xyz, float), np.diag([m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12])


def cyl_props(m, r, h, xyz=(0, 0, 0), axis=2):
    Ia = m * r * r / 2; It = m * (3 * r * r + h * h) / 12
    d = [It, It, It]; d[axis] = Ia
    return m, np.asarray(xyz, float), np.diag(d)


# ---------------------------------------------------------------- convex pieces for collision
def convex_pieces(solid, cell=32.0, min_vol=30.0):
    bb = solid.bounding_box()
    out = []
    xs = np.arange(bb[0], bb[3] + cell, cell); ys = np.arange(bb[1], bb[4] + cell, cell); zs = np.arange(bb[2], bb[5] + cell, cell)
    for x0 in xs:
        for y0 in ys:
            for z0 in zs:
                ch = solid ^ box(x0, x0 + cell, y0, y0 + cell, z0, z0 + cell)
                if ch.is_empty():
                    continue
                for comp in ch.decompose():
                    if comp.volume() > min_vol:
                        out.append(comp.hull())
    return out


def mesh_m(solid, mat=np.eye(4)):
    V, F = mesh_arrays(xf(solid, mat))
    return V * MM, F


# ---------------------------------------------------------------- build the arm at zero pose, fingers closed
F0 = frames((0, 0, 0), 0.0, 0.0, 0.0)
build_parts(F0)
BOUGHT = bought(F0)
FAST = fasteners()

LINKF = {
    'base': np.eye(4), 'upper_arm': np.eye(4), 'forearm': T(L1, 0, 0), 'wrist': T(L1 + L2, 0, 0),
    'tilt': T(L1 + L2 + 40.0, 0, PZ), 'hand': T(L1 + L2 + 40.0 + ROLL_X, 0, PZ),
    'finger_right': T(L1 + L2 + 40.0 + ROLL_X, 0, PZ), 'finger_left': T(L1 + L2 + 40.0 + ROLL_X, 0, PZ),
}


def part_link(nm):
    if nm.startswith('base'): return 'base'
    if nm.startswith('upper_arm'): return 'upper_arm'
    if nm.startswith('forearm'): return 'forearm'
    if nm.startswith(('wrist', 'pitch')): return 'wrist'
    if nm.startswith(('tilt', 'camera')): return 'tilt'
    if nm.endswith('_right') and nm.startswith('finger'): return 'finger_right'
    if nm.endswith('_left') and nm.startswith('finger'): return 'finger_left'
    return 'hand'


def bought_link(nm):
    if 'shoulder' in nm or '_J1_' in nm: return 'base'
    if 'elbow' in nm or '_J2_' in nm: return 'upper_arm'
    if 'wrist_pan' in nm or '_J3_' in nm: return 'forearm'
    if 'pitch' in nm: return 'wrist'
    if 'roll_' in nm or 'wrist_cam' in nm: return 'tilt'
    if 'MGN9H_block_right' in nm: return 'finger_right'
    if 'MGN9H_block_left' in nm: return 'finger_left'
    return 'hand'


BOUGHT_MASS = {'STS3215': 0.055, 'bearing': 0.025, 'MGN9_rail': 0.065, 'MGN9H': 0.026, 'wrist_cam': 0.015}

LINKS = collections.OrderedDict((k, dict(vis=[], col=[], props=[])) for k in LINKF)


def add_vis(link, fname, solid_world, color):
    inv = np.linalg.inv(LINKF[link])
    V, F = mesh_m(solid_world, inv)
    write_stl(os.path.join(VIS, fname + '.stl'), V, F)
    LINKS[link]['vis'].append((fname, color))
    return V, F


for nm, p in arm.PARTS.items():
    lk = part_link(nm)
    sw = xf(p['solid'], p['frame'])
    V, F = add_vis(lk, 'arm_' + nm, sw, p['color'])
    LINKS[lk]['props'].append(mass_props(V / MM, F, rho=RHO_PRINT))
    loc = xf(sw, np.linalg.inv(LINKF[lk]))
    if nm.startswith('finger_carrier'):          # the racks sit behind the other finger's plate: collide with the plate only
        loc = loc ^ box(83.9, 93.0, -100, 100, -100, 100)
    for k, h in enumerate(convex_pieces(loc)):
        Vc, Fc = mesh_arrays(h)
        fn = f'arm_{nm}_c{k:02d}'
        write_stl(os.path.join(COL, fn + '.stl'), Vc * MM, Fc)
        LINKS[lk]['col'].append(fn)

bear_groups = collections.defaultdict(list)
for b in BOUGHT:
    nm = b['name']; lk = bought_link(nm)
    key = next(k for k in BOUGHT_MASS if k in nm)
    if key == 'bearing':
        bear_groups[lk].append(b['solid']); continue
    fname = 'arm_' + nm.split(' ')[0]
    V, F = add_vis(lk, fname, b['solid'], b['color'])
    LINKS[lk]['props'].append(mass_props(V / MM, F, mass=BOUGHT_MASS[key]))
    if key in ('STS3215', 'MGN9_rail', 'MGN9H', 'wrist_cam'):
        Vc, Fc = mesh_arrays(xf(b['solid'], np.linalg.inv(LINKF[lk])).hull())
        write_stl(os.path.join(COL, fname + '_c.stl'), Vc * MM, Fc)
        LINKS[lk]['col'].append(fname + '_c')
for lk, sols in bear_groups.items():
    V, F = add_vis(lk, f'arm_{lk}_bearings', union(sols), (0.72, 0.74, 0.78))
    for s in sols:
        Vb, Fb = mesh_arrays(xf(s, np.linalg.inv(LINKF[lk])))
        LINKS[lk]['props'].append(mass_props(Vb, Fb, mass=BOUGHT_MASS['bearing']))

fast_groups = collections.defaultdict(list)
for f in FAST:
    fast_groups[part_link(f['part'])].append(f)
for lk, fs in fast_groups.items():
    sols = [fastener_solid(f) for f in fs]
    u = union(sols)
    V, F = add_vis(lk, f'arm_{lk}_fasteners', u, (0.08, 0.08, 0.09))
    for f, s in zip(fs, sols):
        Vs, Fs = mesh_arrays(xf(s, np.linalg.inv(LINKF[lk])))
        if len(Fs):
            LINKS[lk]['props'].append(mass_props(Vs, Fs, rho=RHO_BRASS if f['kind'] == 'insert' else RHO_STEEL))

INERTIA = {k: combine(v['props']) for k, v in LINKS.items()}

# ---------------------------------------------------------------- mono arm (user 2026-11-10; layout B since 2026-11-13)
# One arm whose shoulder is a ring around the C-Beam (ring axis = column axis = carriage origin), mono_ring.py: 2 x 6820-2RS
# bearings, PETG rotor + 72 / 18 T gear, drive STS3215 under the disc. The prototype's own arm base (01 + 02 + its
# shoulder servo) bolts onto the rotor's shelf, 161 mm out; then one 130 mm link (the forearm part) and the wrist.
# Joint names stay those of the 3-pan arm: left_shoulder_pan = the RING, left_elbow_pan = the base's SHOULDER servo
# (0.161 m out), left_wrist_pan 0.13 m further. Links: left_base = fixed ring parts (carriage), left_upper_arm = rotor +
# tray, left_arm_base = the prototype base (fixed to the rotor), left_forearm = the 130 mm link + wrist-pan servo.
import mono_ring as MRB
MONO = dict(ratio=MRB.ZR / MRB.ZP, az=MRB.AZ, l1=MRB.L1)   # gear ratio 4, arm plane (carriage mm), shoulder offset (mm)
RING_TORQUE = round(0.6 * 1.9 * MRB.ZR / MRB.ZP, 2)   # ring drive servo at a 60 % torque limit (4.56 N m): the PETG gear teeth (mono_ring_strength.py)
MLINKS = {k: dict(vis=list(v['vis']), col=list(v['col']), props=list(v['props'])) for k, v in LINKS.items()}
MLINKS['base'] = dict(vis=[], col=[], props=[]); MLINKS['upper_arm'] = dict(vis=[], col=[], props=[])
RHO_PETG = 0.80e-3                          # same fill assumption as RHO_PRINT


def m_add(lk, fname, loc, color, mass=None, rho=None, col=True):
    V, F = mesh_m(loc)
    write_stl(os.path.join(VIS, fname + '.stl'), V, F)
    MLINKS[lk]['vis'].append((fname, color)); MLINKS[lk]['props'].append(mass_props(V / MM, F, mass=mass, rho=rho))
    if col:
        for k, h in enumerate(convex_pieces(loc)):
            Vc, Fc = mesh_arrays(h); fn = f'{fname}_c{k:02d}'
            write_stl(os.path.join(COL, fn + '.stl'), Vc * MM, Fc); MLINKS[lk]['col'].append(fn)


def _mono_links():
    """mono_ring.py: fixed parts -> left_base, turning parts (rotor, tray) -> left_upper_arm, bearings split."""
    for f in os.listdir(VIS):                          # old ring meshes (earlier designs) go
        if f.startswith('mono_'): os.remove(os.path.join(VIS, f))
    for f in os.listdir(COL):
        if f.startswith('mono_'): os.remove(os.path.join(COL, f))
    MRB.build_all()
    toarm = T(0, 0, -MONO['az'])                       # carriage frame (mm) -> arm frame (z 0 = arm plane)
    for nm, p in MRB.PARTS.items():
        lk = 'upper_arm' if p['moving'] else 'base'
        m_add(lk, 'mono_' + nm, xf(p['solid'], toarm), p['color'], rho=RHO_PETG if p['material'] == 'PETG' else RHO_PRINT)
    for k in ('bearing_1', 'bearing_2'):               # 6820-2RS ~0.25 kg: inner ring fixed, outer ring + balls turning
        b = MRB.CONTEXT[k]
        m_add('base', f'mono_{k}_inner', xf(b['inner'], toarm), (0.72, 0.74, 0.78), mass=0.10, col=False)
        m_add('upper_arm', f'mono_{k}_outer', xf(union([b['outer'], b['band']]), toarm), (0.72, 0.74, 0.78), mass=0.15, col=False)
    m_add('base', 'mono_ring_drive_STS3215', xf(MRB.CONTEXT['drive_servo'], toarm), (0.12, 0.12, 0.14), mass=0.055)
    m_add('base', 'mono_servo_board', xf(MRB.CONTEXT['servo_board'], toarm), (0.10, 0.35, 0.20), mass=0.045)   # plate + Waveshare board


def mono_mast_xml(z0=0.066):
    """Scene camera on the CARRIAGE, always facing forward (user, 2026-11-10: it moves with the lift and sees the front by
    default). The arm sweeps all the way round the column at the carriage, so the post stands in the socket on the
    (fixed) clamp ring, inside the cable channel, in front of the beam: x 0.031..0.045 (outside the column's top cap,
    |x| <= 0.030). Above the arm (nothing of it rises past
    carriage z ~0.11) a bar carries the camera forward to the prototype's spot: (0.14, 0, 0.19), pitched 0.95 rad down."""
    # z0: bottom of the post socket (mono_ring.py clamp: 0.066; dual_holder.py front bridge: 0.0275)
    parts = [((0.014, 0.016, 0.20 - z0), (0.038, 0.0, (z0 + 0.20) / 2)), ((0.119, 0.02, 0.02), (0.0905, 0.0, 0.19))]
    v = ''.join(vprim(f3(c), bx(*sz), ALU) for sz, c in parts); c_ = ''.join(cprim(f3(c), bx(*sz)) for sz, c in parts)
    o = '  <link name="camera_mast">\n' + inertial(*combine([box_props(0.06, sz, c) for sz, c in parts])) + v + c_ + '  </link>\n'
    o += joint('camera_mast_fixed', 'fixed', 'carriage', 'camera_mast', '0 0 0')
    o += '  <link name="scene_camera">\n' + inertial(*box_props(0.07, (0.03, 0.097, 0.029))) + vprim('0 0 0', bx(0.03, 0.097, 0.029), ORANGE) + \
         cprim('0 0 0', bx(0.03, 0.097, 0.029)) + '  </link>\n'
    o += joint('scene_camera_fixed', 'fixed', 'camera_mast', 'scene_camera', '0.14 0 0.19', '0 0.95 0')
    o += frame_link('scene_camera_optical')
    o += joint('scene_camera_optical_fixed', 'fixed', 'scene_camera', 'scene_camera_optical', '0.016 0 0', '-1.5708 0 -1.5708')
    return o


# ---------------------------------------------------------------- URDF text helpers
def f3(v): return ' '.join(f'{x:.6g}' for x in v)


def rpy_from_R(R):
    p = math.asin(-max(-1, min(1, R[2, 0])))
    if abs(math.cos(p)) > 1e-6:
        r = math.atan2(R[2, 1], R[2, 2]); y = math.atan2(R[1, 0], R[0, 0])
    else:
        r = 0.0; y = math.atan2(-R[0, 1], R[1, 1])
    return r, p, y


def inertial(m, com, I, rpy='0 0 0'):
    return (f'    <inertial><origin xyz="{f3(com)}" rpy="{rpy}"/><mass value="{m:.6g}"/>'
            f'<inertia ixx="{I[0,0]:.6g}" ixy="{I[0,1]:.6g}" ixz="{I[0,2]:.6g}" iyy="{I[1,1]:.6g}" iyz="{I[1,2]:.6g}" izz="{I[2,2]:.6g}"/></inertial>\n')


def frame_link(name):
    """A massless-in-practice frame link (camera / optical / tcp / root frames).

    It needs an explicit tiny <inertial>: without one, Isaac Sim's importer gives the link a
    default mass of 1 kg, which put 3 kg of phantom mass on every hand.
    """
    return f'  <link name="{name}">\n' + inertial(1e-3, (0, 0, 0), np.eye(3) * 1e-8) + '  </link>\n'


MATS = {}


def mat(rgba):
    key = tuple(round(x, 3) for x in rgba)
    if key not in MATS:
        MATS[key] = f'mat_{len(MATS):02d}'
    return MATS[key]


def vis_mesh(fname, color):
    rgba = list(color) + [1.0]
    return (f'    <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="../meshes/visual/{fname}.stl"/></geometry>'
            f'<material name="{mat(rgba)}"/></visual>\n')


def col_mesh(fname):
    return f'    <collision><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="../meshes/collision/{fname}.stl"/></geometry></collision>\n'


_VNAMES = {}
def vprim(xyz, geom, rgba, rpy='0 0 0', name=None):
    # visual names must be UNIQUE: Isaac's URDF importer makes one prim per name and puts a second geometry of the same
    # name inside the first one's prim (with the first's scale: the lidar bracket's boxes became 1 m cubes, 2026-12-08).
    # Repeats get '__k'; readers group by the part before '__'.
    if name:
        k = _VNAMES.get(name, 0); _VNAMES[name] = k + 1
        name = name if k == 0 else f'{name}__{k}'
    nm = f' name="{name}"' if name else ''
    return f'    <visual{nm}><origin xyz="{xyz}" rpy="{rpy}"/><geometry>{geom}</geometry><material name="{mat(rgba)}"/></visual>\n'


def cprim(xyz, geom, rpy='0 0 0'):
    return f'    <collision><origin xyz="{xyz}" rpy="{rpy}"/><geometry>{geom}</geometry></collision>\n'


def bx(x, y, z): return f'<box size="{x:.6g} {y:.6g} {z:.6g}"/>'
def cy(r, l): return f'<cylinder radius="{r:.6g}" length="{l:.6g}"/>'
def sp(r): return f'<sphere radius="{r:.6g}"/>'


def joint(name, typ, parent, child, xyz, rpy='0 0 0', axis=None, lim=None, extra=''):
    s = f'  <joint name="{name}" type="{typ}"><parent link="{parent}"/><child link="{child}"/><origin xyz="{xyz}" rpy="{rpy}"/>'
    if axis: s += f'<axis xyz="{axis}"/>'
    if lim: s += f'<limit lower="{lim[0]:.6g}" upper="{lim[1]:.6g}" effort="{lim[2]:.6g}" velocity="{lim[3]:.6g}"/>'
    if len(lim or ()) > 4: s += f'<dynamics damping="{lim[4]:.6g}" friction="{lim[5]:.6g}"/>'
    return s + extra + '</joint>\n'


# ---------------------------------------------------------------- arm links and joints
D = math.radians
STS15 = (1.9, 4.7, 0.05, 0.02)          # effort N m, velocity rad/s, damping, friction (STS3215 7.4 V, the SO-100 version)


def arm_xml(side, links=None, inertia=None, shoulder=None, elbow=D(125), l1=None):
    """One arm. links / inertia / shoulder (limit tuple) override the default (prototype) ones: the mono-arm experiment."""
    links = links or LINKS; inertia = inertia or INERTIA; shoulder = shoulder or ((-D(115), D(115)) + STS15)
    p = side
    o = ''
    for lk in LINKF:
        m, com, I = inertia[lk]
        body = ''.join(vis_mesh(fn, c) for fn, c in links[lk]['vis']) + ''.join(col_mesh(fn) for fn in links[lk]['col'])
        o += f'  <link name="{p}_{lk}">\n' + inertial(m, com, I) + body + '  </link>\n'
    o += joint(f'{p}_shoulder_pan', 'revolute', f'{p}_base', f'{p}_upper_arm', '0 0 0', axis='0 0 1', lim=shoulder)
    o += joint(f'{p}_elbow_pan', 'revolute', f'{p}_upper_arm', f'{p}_forearm', f'{(l1 or L1)*MM:.6g} 0 0', axis='0 0 1', lim=(-elbow, elbow) + STS15)
    o += joint(f'{p}_wrist_pan', 'revolute', f'{p}_forearm', f'{p}_wrist', f'{L2*MM:.6g} 0 0', axis='0 0 1', lim=(-D(122), D(122)) + STS15)
    o += joint(f'{p}_wrist_pitch', 'revolute', f'{p}_wrist', f'{p}_tilt', f'{40*MM:.6g} 0 {PZ*MM:.6g}', axis='0 1 0', lim=(-D(15), D(115)) + STS15)
    o += joint(f'{p}_wrist_roll', 'revolute', f'{p}_tilt', f'{p}_hand', f'{ROLL_X*MM:.6g} 0 0', axis='1 0 0', lim=(-D(120), D(120)) + STS15)   # +-120 (user, 2026-11-09): cable loop
    o += joint(f'{p}_finger_right', 'prismatic', f'{p}_hand', f'{p}_finger_right', '0 0 0', axis='0 1 0',
               lim=(0.0, 0.045, 80.0, 0.056, 2.0, 0.5))
    o += joint(f'{p}_finger_left', 'prismatic', f'{p}_hand', f'{p}_finger_left', '0 0 0', axis='0 -1 0',
               lim=(0.0, 0.045, 80.0, 0.056, 2.0, 0.5))   # driven on its own: command it with the same value as finger_right
    # wrist camera optical frame (REP-103 optical: z forward, x right, y down)
    from arm import CAM_C, CAM_TILT
    camf = T(*CAM_C) @ Ry(CAM_TILT)
    r, pp, y = rpy_from_R(camf[:3, :3])
    o += frame_link(f'{p}_wrist_camera')
    o += joint(f'{p}_wrist_camera_fixed', 'fixed', f'{p}_tilt', f'{p}_wrist_camera', f3(camf[:3, 3] * MM), f'{r:.6g} {pp:.6g} {y:.6g}')
    o += frame_link(f'{p}_wrist_camera_optical')
    o += joint(f'{p}_wrist_camera_optical_fixed', 'fixed', f'{p}_wrist_camera', f'{p}_wrist_camera_optical', '0 0 0', '-1.5708 0 -1.5708')
    # tool centre point between the fingertips (12 mm in from the tip)
    o += frame_link(f'{p}_tcp')
    o += joint(f'{p}_tcp_fixed', 'fixed', f'{p}_hand', f'{p}_tcp', f'{(142.0 - 12.0)*MM:.6g} 0 0')
    return o


# ---------------------------------------------------------------- mobile base, lift, carriage (catalogue / placeholder parts)
SHELL = (0.94, 0.95, 0.96, 1); TRIM = (0.18, 0.21, 0.25, 1); ANOD = (0.30, 0.33, 0.37, 1); ALU = (0.78, 0.80, 0.83, 1)
ORANGE = (0.90, 0.45, 0.12, 1); BLUE = (0.29, 0.55, 0.80, 1); RED = (0.85, 0.16, 0.14, 1); RUBBER = (0.10, 0.11, 0.12, 1)


# ---------------------------------------------------------------- real C-Beam XLarge actuator (cbeam_import.py)
CB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'cbeam')
CB = json.load(open(os.path.join(CB_DIR, 'cbeam.json')))
CB_L = CB['_frame']['beam_len'] * MM                  # 1.000
CB_PH = CB['_frame']['plate_h'] * MM                  # 0.125
LIFT_STOP = 0.002                                     # lift ends: the plate stops 2 mm before each end mount
CB_TRAVEL = round(CB_L - CB_PH - 2 * LIFT_STOP, 4)    # 0.871
CB_PZ = 0.02 - CB_PH / 2                              # plate centre, carriage frame
CB_Z0 = 0.42 + CB_PZ - CB_PH / 2 - LIFT_STOP          # beam bottom (bottom end mount's inner face), base frame: 0.313
CB_PX = (CB['_frame']['plate_back_x'] + CB['_frame']['plate_front_x']) / 2 * MM
DECK_TOP = 0.246
CB_VIS, CB_PROPS = {'column': [], 'top_beam': [], 'carriage': []}, {'column': [], 'top_beam': [], 'carriage': []}
for g, link, dz, color in (('beam', 'column', 0.0, ANOD),
                           ('column_hw', 'column', 0.0, (0.78, 0.80, 0.83, 1)), ('motor', 'column', 0.0, (0.10, 0.11, 0.12, 1)),
                           ('top', 'top_beam', -CB_L / MM, (0.78, 0.80, 0.83, 1)), ('carriage', 'carriage', CB_PZ / MM, (0.30, 0.33, 0.37, 1))):
    T3 = read_stl(os.path.join(CB_DIR, g + '.stl')).astype(float) + np.array([0, 0, dz])   # (n, 3, 3) mm in the link frame
    V, F = T3.reshape(-1, 3), np.arange(len(T3) * 3).reshape(-1, 3)
    write_stl(os.path.join(VIS, 'cbeam_' + g + '.stl'), V * MM, F)
    CB_VIS[link].append(('cbeam_' + g, color[:3]))
    CB_PROPS[link].append(mass_props(V, F, mass=CB[g]['mass']))
    if g == 'carriage':                               # V-wheel envelope (beside the beam's 80 mm sides)
        w = V[(np.abs(V[:, 1]) > 37.0) & (V[:, 0] > -20.0)]
        CB_WX, CB_WY = (w[:, 0].min() + w[:, 0].max()) / 2 * MM, (np.abs(w[:, 1]).min() + np.abs(w[:, 1]).max()) / 2 * MM
        CB_WDX, CB_WDY = (w[:, 0].max() - w[:, 0].min()) * MM, (np.abs(w[:, 1]).max() - np.abs(w[:, 1]).min()) * MM
_hw = read_stl(os.path.join(CB_DIR, 'column_hw.stl')).reshape(-1, 3); _mo = read_stl(os.path.join(CB_DIR, 'motor.stl')).reshape(-1, 3)
_lo = np.vstack([_hw[_hw[:, 2] < 0], _mo]) * MM       # bottom end mount + spacers + coupler + motor
CB_BOTTOM_BOX = (f3((_lo.min(0) + _lo.max(0)) / 2), bx(*(_lo.max(0) - _lo.min(0))))
# ESTIMATE (ours, not the kit): a 6 mm aluminium angle on the beam's closed front face, its foot bolted to the deck
CB_FOOT = dict(x0=0.020, t=0.006, w=0.080, h=0.12, foot=0.08)
CB_FOOT_BOX = (f'{CB_FOOT["x0"] + CB_FOOT["t"]/2:.6g} 0 {DECK_TOP - CB_Z0 + CB_FOOT["h"]/2:.6g}', bx(CB_FOOT['t'], CB_FOOT['w'], CB_FOOT['h']))
CB_FOOT_VIS = (vprim(CB_FOOT_BOX[0], CB_FOOT_BOX[1], ALU) +
               vprim(f'{CB_FOOT["x0"] + CB_FOOT["t"] + 0.02:.6g} 0 {DECK_TOP - CB_Z0 + CB_FOOT["t"]/2:.6g}', bx(0.04, CB_FOOT['w'], CB_FOOT['t']), ALU))
CB_PROPS['column'].append(box_props(0.20, (CB_FOOT['t'], CB_FOOT['w'], CB_FOOT['h']), (CB_FOOT['x0'] + CB_FOOT['t'] / 2, 0, DECK_TOP - CB_Z0 + CB_FOOT['h'] / 2)))
MONO_LIFT_MAX = 0.81                                  # mono ring (layout B): its clamp meets the top end mount between 0.815 and 0.820


# ---------------------------------------------------------------- DRAFT (2026-12-07): bought EasyMech chassis
# EasyMech "Independent Suspension Shock Absorber Chassis" (Robu SKU 1363935, rated 60 kg). From Robu's drawing
# (suspension-chassis-SKETCH, mm) EXACT: overall 580 x 580 with the wheels, 2020 frame 550 (x, driving direction) x 380 (y),
# wheelbase 430, top surface 168 over the floor, ground clearance 38 (bottom plate), bottom plate 234 wide, linkage span
# 420, 4 x 152 mm mecanum. Wheel width 45 (EasyMech wheel listing) -> track 580 - 45 = 535. From the assembly guide: top
# frame + lower frame of 2020 (380 / 310 / 550 / 100 mm pieces; the 310s 70 mm in from the 380's ends -> y +-110), 4
# parallel linkages + a 98 mm spring shock per wheel, Orange PGM45775 motor + 6902ZZ bearing housing + 10 mm shaft per
# wheel, two top plates (M4 sliding nuts), bottom plate on M6. ESTIMATED: plate thicknesses, the inner rails' heights,
# motor size (45 x 140), linkage / shock placement (visual only), every mass. The suspension is RIGID here (drawn, no
# joint): plan = the 2 front shocks replaced by solid struts; the rear springs are not simulated yet.
EM = dict(L=0.550, W=0.380, TOP=0.168, TPL=0.003, CLEAR=0.038, BPL=0.003, BOT_W=0.234, BOT_L=0.350, WB=0.430,
          R=0.076, WW=0.045, TRACK=0.535, NR=15, RR=0.0135, LINK_Y=0.210,
          M_WHEEL=0.53, M_MOTOR=0.80, M_UNIT=0.40, M_TOP=3.0, M_LOW=1.5, M_BATT=5.0)
EM_CX = round(EM['L'] / 2 - 0.07, 3)          # 0.205: column / shoulder 70 mm behind the frame's front edge, as on the 0.45 base
EM_TOTE_DEPTH = 0.190   # m: tote bottom .. rim (user 2026-12-08: 'make the walls taller'; was MH.TOTE_DEPTH 0.12)
EM_TOTE = MH.base_tote(EM['L'], EM['W'], EM_CX, round(EM['TOP'] + 0.010, 3), simple=True, ramp=(-0.070, 28.0), depth=EM_TOTE_DEPTH,
                   ys=(-0.133, 0.183), front=0.125)   # front wall 10 mm forward (user 2026-12-10: x 0.115 -> 0.125, so the dual
# EasyMech's second round bottle goes down low instead of falling 11 cm; the foot plate + electronics box start at x 0.135)
# right wall moved in 50 mm (outer y -0.140) for the rear-right lidar + its guard (2026-12-08)   # plain 4-sided box behind the arm, full length, slanted back board (user 2026-12-08: option 2), on the top plates (10 mm as before)
EM_FOOT = dict(t=0.008, x=(EM_CX - 0.070, EM['L'] / 2), y=(-EM['W'] / 2, -0.050))   # 8 mm aluminium plate under the column,
# 140 x 140 (150 until 2026-12-10), flush with the frame's front / right edges; 3 mm in front of the tote's outer wall (x 0.132)
EM_DZ = -0.020   # m: column, carriage and arm 20 mm LOWER than prototype_mono_arm (user 2026-12-08): the hand-down TCP at lift 0
# was z 0.196, only 11 mm over the tote floor (0.185): flat products in the tote were out of reach. Now 0.176. NEMA 23 ~17 mm
# over the top plate (was ~37); every reachable height 20 mm lower (scara_ik ARM_GEOM Z0)
EM_POST = dict(x0=0.020, a=0.040, z0=EM['TOP'] + 0.008, z1=round(CB_Z0 + EM_DZ + 0.135, 4))  # 4040 on the C-Beam's closed face (lift
# frame x 0.020..0.060), from the foot plate to 135 mm up the beam (base_frame_parts.py: same overlap)
TOTE_EM = dict(vis=[], col=[])
EM_LIDAR = dict(x=0.275, y=0.190, z0=0.176, scan=0.206, r=0.038, h=0.041, m=0.19)   # TWO lidars CENTRED ON the frame's
# diagonal corners, ABOVE the wheels (user 2026-12-08: "keep the lidar on the base itself and have the tote less wide enough
# for the lidar", the holder may stick out "no more than 5" cm): front-left at (x, y), rear-right at (-x, -y) turned 180 deg,
# each on an 8 mm printed plate lying on the top plate (sticks out 40 mm past the frame). Body bottom z0 = 24 mm over the
# wheel tops (0.152), scan plane 0.206: the wheels never block; centred on the corner each lidar sees along both faces, so
# together they see the full circle with nothing blind next to the robot. Misses obstacles lower than ~0.2 m. Needs the
# tote's right wall moved in (EM_TOTE ys) and a corner notch in the electronics box (EM_EBOX notch). A placeholder of
# RPLIDAR A2 size (dia 76 x 41, 190 g; model not chosen). (Before: low lidars beside the wheels on long printed arms, then
# pods 35 mm outside the corners; both history.)
EM_LIDAR_BRK = dict(plate_z=(0.168, 0.176), disc_r=0.040, tab_x=(0.195, 0.240), tab_y=(0.168, 0.190), bolts_x=(0.205, 0.218),
                    bolt_y=0.180)
EM_LIDAR_GUARD = dict(roof_z=(0.222, 0.227), roof_r=0.046, post_r=0.005, post_rr=0.046, post_deg=200.0)
# printed guard over each lidar (user 2026-12-08: "some protection above each lidar"): a 5 mm roof 5 mm over the lidar's top
# (0.217), on ONE 10 mm post standing on the plate's tab at post_deg (front-left lidar frame; the rear-right one turned 180):
# that direction looks into the electronics box (front-left) / the tote (rear-right), so the post blocks nothing the robot
# doesn't already block. Screwed on with one M3 through the post into an insert in the plate. The arm keeps out of a box
# round lidar + guard (scripts/common/keepout.py).
# printed lidar plate (easymech_build.py; base-frame numbers for the front-left one): a disc r 40 under the lidar centred on
# the frame corner + a tab along the side rail with 2 x M5 into the rail's top slot (through the top plate) beside the lidar
# (reachable with the lidar on). The lidar screws to the disc from below BEFORE the plate goes on. Rear-right: same part
# turned 180 deg.
EM_EBOX = dict(x=(0.135, 0.272), y=(-0.045, 0.185), h=0.085, m=1.7, notch=(0.188, 0.140))   # notch: corner x >= / y >= cut out for the front-left lidar, its plate tab and guard roof   # electronics box on the top plate, front-left beside the
# column (user 2026-12-08: 'keep compute and so on near the lift'): compute (Jetson AGX Orin dev kit 110 x 110 x 72) + lift
# stepper driver (120 x 80 x 35) + USB hub, lid on top; ESTIMATE until the parts are chosen. In the arm's reach: collision box
EM_UNDER = dict(batt=((-0.165, -0.065, -0.07, 0.07, 0.08), 4.0), drv=((0.025, 0.160, -0.09, 0.09, 0.035), 1.0))   # under the top
# plate, on the bottom plate: battery 24 V LiFePO4 ~20 Ah (230 x 140 x 80, rear) + 4 drive-motor drivers / fuses / DC-DC (front)


# DUAL on the EasyMech (DRAFT 2026-12-09, user: "work on the design of dual on the same base"; chose: column CENTRED at the
# front (EM_CX, y 0, the dual holder with arms at +-90 / y +-0.15 as on `prototype`), electronics UNDER the top plate, URDF +
# offline checks only). Same heights as the mono draft (EM_DZ: carriage 0.40 at lift 0), same tote (EM_TOTE) and lidars.
EMD_FOOT = dict(t=0.008, x=(EM_CX - 0.070, EM['L'] / 2), y=(-0.075, 0.075))   # 8 mm aluminium plate under the centred column,
# 150 x 150, flush with the frame's front edge; bolts into the front end rail + the cross rail (x 0.165) through the top plate
EMD_POST_Z1 = 0.395     # m: 4040 post top. The dual holder's front bridge wraps the beam's closed face (carriage x 21..60 mm,
# bottom at carriage z 1.5 mm = base z 0.4015 at lift 0), right where the post is: the post stops 6.5 mm under it (beam
# overlap 102 mm; the mono's post overlaps 135)
EMD_UNDER = dict(        # ESTIMATES (parts not chosen) under the top plate: ((x0, x1, y0, y1, z0, z1), kg). Lower frame:
    # 2020 rails at x +-0.165 (along y) and y +-0.110 (along x), top z 0.061; bottom plate top z 0.041; top frame from 0.145
    # (rails), top-plate underside 0.165. Battery across the rear, resting on the y +-0.110 rails (rear = the light wheels)
    battery=((-0.150, -0.010, -0.115, 0.115, 0.061, 0.141), 4.0),          # 24 V LiFePO4 ~20 Ah, 230 x 140 x 80
    compute=((0.005, 0.115, -0.098, 0.012, 0.041, 0.113), 1.2),            # Jetson AGX Orin dev kit 110 x 110 x 72 + USB hub
    drivers=((0.005, 0.150, 0.017, 0.098, 0.041, 0.141), 1.5))             # lift stepper driver + 4 drive-motor drivers, DC-DC, fuses (2 layers)


def base_easymech_xml(dual=False):
    """The EasyMech chassis as base_body + 4 wheels (15 rollers each); then the one-arm robot (lift_single(em=True))."""
    o = frame_link('base_link')
    L, W, top, R = EM['L'], EM['W'], EM['TOP'], EM['R']
    WX, WY = EM['WB'] / 2, EM['TRACK'] / 2                 # 0.215, 0.2675
    zt = top - EM['TPL']                                   # top frame's top
    v = c = ''
    for sx in (1, -1):                                     # two top plates (front / rear half)
        v += vprim(f'{sx*L/4:.6g} 0 {top - EM["TPL"]/2:.6g}', bx(L / 2 - 0.001, W, EM['TPL']), (0.20, 0.21, 0.23, 1), name='top_plate')
    rails = [(0, sy * (W / 2 - 0.01), L, 'x') for sy in (1, -1)]                       # top frame: 2 x 550
    rails += [(sx * x, 0, W - 0.04, 'y') for sx in (1, -1) for x in (L / 2 - 0.01, L / 2 - 0.11)]   # ends + cross (100 in)
    for x, y, ln, ax in rails:
        v += vprim(f'{x:.6g} {y:.6g} {zt - 0.01:.6g}', bx(ln, 0.02, 0.02) if ax == 'x' else bx(0.02, ln, 0.02), ALU, name='frame_2020')
    zl = EM['CLEAR'] + EM['BPL'] + 0.01                     # lower frame centre (on the bottom plate)
    low = [(sx * 0.165, 0, W, 'y') for sx in (1, -1)] + [(0, sy * 0.110, 0.310, 'x') for sy in (1, -1)]
    for x, y, ln, ax in low:
        v += vprim(f'{x:.6g} {y:.6g} {zl:.6g}', bx(ln, 0.02, 0.02) if ax == 'x' else bx(0.02, ln, 0.02), ALU, name='frame_2020')
    hp = (zt - 0.02) - (zl + 0.01)                          # posts between the frames
    for sx in (1, -1):
        for sy in (1, -1):
            v += vprim(f'{sx*0.165:.6g} {sy*0.110:.6g} {zl + 0.01 + hp/2:.6g}', bx(0.02, 0.02, hp), ALU, name='frame_2020')
    v += vprim(f'0 0 {EM["CLEAR"] + EM["BPL"]/2:.6g}', bx(EM['BOT_L'], EM['BOT_W'], EM['BPL']), (0.20, 0.21, 0.23, 1), name='bottom_plate')
    zb = EM['CLEAR'] + EM['BPL']                           # bottom plate top
    if dual:                                               # dual: everything under the top plate (EMD_UNDER)
        for nm_, ((x0, x1, y0, y1, z0, z1), _) in EMD_UNDER.items():
            v += vprim(f'{(x0+x1)/2:.6g} {(y0+y1)/2:.6g} {(z0+z1)/2:.6g}', bx(x1 - x0, y1 - y0, z1 - z0), TRIM, name=nm_)
    for nm_, ((x0, x1, y0, y1, h), _) in ({} if dual else EM_UNDER).items():       # battery + drivers (ESTIMATE)
        v += vprim(f'{(x0+x1)/2:.6g} {(y0+y1)/2:.6g} {zb + h/2:.6g}', bx(x1 - x0, y1 - y0, h), TRIM, name=nm_)
    e = EM_EBOX                                            # electronics box beside the column (ESTIMATE)
    nx_, ny_ = e['notch']                                  # L-shaped: the front-left corner is cut out for the lidar
    for (ax0, ax1), (ay0, ay1) in (() if dual else (((e['x'][0], e['x'][1]), (e['y'][0], ny_)), ((e['x'][0], nx_), (ny_, e['y'][1])))):
        ebc = (f'{(ax0+ax1)/2:.6g} {(ay0+ay1)/2:.6g} {top + e["h"]/2:.6g}', bx(ax1 - ax0, ay1 - ay0, e['h']))
        v += vprim(*ebc, (0.16, 0.17, 0.19, 1), name='electronics_box'); c += cprim(*ebc)
    units = []
    for sx in (1, -1):
        for sy in (1, -1):
            x, y = sx * WX, sy * WY
            yi = sy * (WY - EM['WW'] / 2)                   # wheel's inner face
            v += vprim(f'{x:.6g} {yi - sy*0.02:.6g} {R:.6g}', bx(0.05, 0.03, 0.06), ALU, name='suspension')                 # 6902ZZ bearing housing
            v += vprim(f'{x:.6g} {yi - sy*0.105:.6g} {R:.6g}', cy(0.0225, 0.14), ORANGE, '1.5708 0 0', name='drive_motor')  # PGM45775 motor
            for dz in (-0.018, 0.018):                      # parallel linkage (frame side rail -> bearing housing)
                v += vprim(f'{x - sx*0.035:.6g} {sy*(W/2 + EM["LINK_Y"])/2:.6g} {R + 0.03 + dz:.6g}', bx(0.008, EM['LINK_Y'] - W / 2 + 0.02, 0.012), TRIM, name='suspension')
            v += vprim(f'{x + sx*0.035:.6g} {sy*(W/2 + 0.012):.6g} {R + 0.035:.6g}', cy(0.011, 0.098), RED, f'{sy*0.35:.6g} 0 0', name='suspension')   # 98 mm shock
            units.append((x, y, yi))
    c += cprim(f'0 0 {(EM["CLEAR"] + top)/2:.6g}', bx(L, W, top - EM['CLEAR']))
    for x, y, yi in units:
        c += cprim(f'{x:.6g} {yi - (y > 0 and 0.09 or -0.09):.6g} {R:.6g}', bx(0.05, 0.17, 0.06))
    props = [box_props(EM['M_TOP'], (L, W, 0.023), (0, 0, zt - 0.01)), box_props(EM['M_LOW'], (EM['BOT_L'], EM['BOT_W'], 0.023), (0, 0, zl))]
    if dual:
        props += [box_props(m_, (x1 - x0, y1 - y0, z1 - z0), ((x0+x1)/2, (y0+y1)/2, (z0+z1)/2))
                  for (x0, x1, y0, y1, z0, z1), m_ in EMD_UNDER.values()]
    else:
        props += [*[box_props(m_, (x1 - x0, y1 - y0, h), ((x0+x1)/2, (y0+y1)/2, EM['CLEAR'] + EM['BPL'] + h/2))
                    for (x0, x1, y0, y1, h), m_ in EM_UNDER.values()],
                  box_props(EM_EBOX['m'], (EM_EBOX['x'][1] - EM_EBOX['x'][0], EM_EBOX['y'][1] - EM_EBOX['y'][0], EM_EBOX['h']),
                            (sum(EM_EBOX['x']) / 2, sum(EM_EBOX['y']) / 2, top + EM_EBOX['h'] / 2))]
    for x, y, yi in units:
        props += [cyl_props(EM['M_MOTOR'], 0.0225, 0.14, (x, yi - (0.105 if y > 0 else -0.105), R), axis=1),
                  box_props(EM['M_UNIT'], (0.05, 0.06, 0.06), (x, yi - (0.02 if y > 0 else -0.02), R + 0.02))]
    ft = EMD_FOOT if dual else EM_FOOT                      # our 8 mm foot plate under the column (on the top plates)
    v += vprim(f'{(ft["x"][0]+ft["x"][1])/2:.6g} {(ft["y"][0]+ft["y"][1])/2:.6g} {top + ft["t"]/2:.6g}',
               bx(ft['x'][1] - ft['x'][0], ft['y'][1] - ft['y'][0], ft['t']), ALU, name='foot_plate')
    c += cprim(f'{(ft["x"][0]+ft["x"][1])/2:.6g} {(ft["y"][0]+ft["y"][1])/2:.6g} {top + ft["t"]/2:.6g}',
               bx(ft['x'][1] - ft['x'][0], ft['y'][1] - ft['y'][0], ft['t']))
    fdx, fdy = ft['x'][1] - ft['x'][0], ft['y'][1] - ft['y'][0]
    props.append(box_props(2700 * fdx * fdy * ft['t'], (fdx, fdy, ft['t']), ((ft['x'][0]+ft['x'][1])/2, (ft['y'][0]+ft['y'][1])/2, top + ft['t'] / 2)))
    m, com, I = combine(props)
    o += '  <link name="base_body">\n' + inertial(m, com, I) + v + c + '  </link>\n'
    o += joint('base_body_fixed', 'fixed', 'base_link', 'base_body', '0 0 0')
    # mecanum wheels: same roller layout / hand rule as base_xml (X pattern of the ground-contact roller axes)
    R0, WW, RR, NR = R, EM['WW'], EM['RR'], EM['NR']
    for nm, x, y, hand in (('wheel_fl', WX, WY, -1), ('wheel_fr', WX, -WY, 1), ('wheel_rl', -WX, WY, 1), ('wheel_rr', -WX, -WY, -1)):
        hub = vprim('0 0 0', cy(0.05, WW + 0.004), (0.62, 0.66, 0.70, 1), '1.5708 0 0')
        m, com, I = cyl_props(EM['M_WHEEL'] - NR * 0.012, 0.05, WW, axis=1)
        o += f'  <link name="{nm}">\n' + inertial(m, com, I) + hub + cprim('0 0 0', cy(0.048, WW), '1.5708 0 0') + '  </link>\n'
        # PGM45775-19.2K: 256 rpm (26.8 rad/s) no-load-ish; 0.955 N m rated, stall not published -> 3 N m (ESTIMATE)
        o += joint(f'{nm}_joint', 'continuous', 'base_link', nm, f'{x:.6g} {y:.6g} {R0:.6g}', axis='0 1 0', lim=(-1e9, 1e9, 3.0, 26.8, 0.1, 0.05))
        for k in range(NR):
            t = 2 * math.pi * k / NR
            rad = np.array([math.sin(t), 0, math.cos(t)]); ax = np.array([0, 1.0, 0])
            c_, s_ = math.cos(math.pi / 4 * hand), math.sin(math.pi / 4 * hand)
            K = np.array([[0, -rad[2], rad[1]], [rad[2], 0, -rad[0]], [-rad[1], rad[0], 0]])
            a = (np.eye(3) + s_ * K + (1 - c_) * K @ K) @ ax
            z = np.array([0, 0, 1.0]); vv = np.cross(z, a); sn = np.linalg.norm(vv); cc = z @ a
            Kv = np.array([[0, -vv[2], vv[1]], [vv[2], 0, -vv[0]], [-vv[1], vv[0], 0]])
            Rm = np.eye(3) + Kv + Kv @ Kv * ((1 - cc) / sn ** 2) if sn > 1e-9 else np.eye(3)
            r_, p_, y_ = rpy_from_R(Rm); pos = (R0 - RR) * rad
            rn = f'{nm}_roller_{k}'
            vis = vprim('0 0 0', cy(RR, 0.040), (0.13, 0.16, 0.19, 1))
            col = cprim('0 0 0', sp(RR)) + cprim('0 0 0.016', sp(RR * 0.85)) + cprim('0 0 -0.016', sp(RR * 0.85))
            m, com, I = cyl_props(0.012, RR, 0.04)
            o += f'  <link name="{rn}">\n' + inertial(m, com, I) + vis + col + '  </link>\n'
            o += joint(f'{rn}_joint', 'continuous', nm, rn, f3(pos), f'{r_:.6g} {p_:.6g} {y_:.6g}', axis='0 0 1',
                       lim=(-1e9, 1e9, 0.0, 200.0, 0.0005, 0.0))
    # TWO CORNER LIDARS (EM_LIDAR, EM_LIDAR_BRK): front-left and rear-right (turned 180 deg), centred on the frame corners
    # above the wheels, each on a printed plate on the top plate. Link frame = lidar axis at its body bottom; *_scan = scan
    # plane centre (ROS: x forward of that lidar, z up). Collision: the lidar body + the plate's disc.
    Ld, Bk = EM_LIDAR, EM_LIDAR_BRK; PETG = (0.92, 0.92, 0.95, 1)
    pz0, pz1 = Bk['plate_z']; pzc = (pz0 + pz1) / 2 - Ld['z0']
    disc = (f'0 0 {pzc:.6g}', cy(Bk['disc_r'], pz1 - pz0))
    tab = (f'{sum(Bk["tab_x"])/2 - Ld["x"]:.6g} {sum(Bk["tab_y"])/2 - Ld["y"]:.6g} {pzc:.6g}',
           bx(Bk['tab_x'][1] - Bk['tab_x'][0], Bk['tab_y'][1] - Bk['tab_y'][0], pz1 - pz0))
    Gd = EM_LIDAR_GUARD; rz0, rz1 = Gd['roof_z']; pa = math.radians(Gd['post_deg'])
    px, py = Gd['post_rr'] * math.cos(pa), Gd['post_rr'] * math.sin(pa)
    guard = [(f'0 0 {(rz0 + rz1)/2 - Ld["z0"]:.6g}', cy(Gd['roof_r'], rz1 - rz0)),                         # roof
             (f'{px:.6g} {py:.6g} {(rz0 + rz1)/2 - Ld["z0"]:.6g}', cy(Gd['post_r'] + 0.002, rz1 - rz0)),     # roof lobe over the post
             (f'{px:.6g} {py:.6g} {(pz1 + rz0)/2 - Ld["z0"]:.6g}', cy(Gd['post_r'], rz0 - pz1))]             # post
    for nm, sg in (('lidar_front_left', 1), ('lidar_rear_right', -1)):
        lv = vprim(f'0 0 {Ld["h"]/2:.6g}', cy(Ld['r'], Ld['h']), (0.10, 0.10, 0.11, 1), name='lidar')
        lv += vprim(*disc, PETG, name='lidar_bracket') + vprim(*tab, PETG, name='lidar_bracket')
        lv += ''.join(vprim(xyz, g, PETG, name='lidar_guard') for xyz, g in guard)
        props = [cyl_props(Ld['m'], Ld['r'], Ld['h'], (0, 0, Ld['h'] / 2)), cyl_props(0.04, Bk['disc_r'], pz1 - pz0, (0, 0, pzc))]
        o += f'  <link name="{nm}">\n' + inertial(*combine(props)) + lv + cprim(f'0 0 {Ld["h"]/2:.6g}', cy(Ld['r'], Ld['h'])) + \
             cprim(*disc) + cprim(*guard[0]) + '  </link>\n'
        o += joint(f'{nm}_fixed', 'fixed', 'base_link', nm, f'{sg * Ld["x"]:.6g} {sg * Ld["y"]:.6g} {Ld["z0"]:.6g}',
                   f'0 0 {0 if sg > 0 else math.pi:.6g}')
        o += frame_link(f'{nm}_scan')
        o += joint(f'{nm}_scan_fixed', 'fixed', nm, f'{nm}_scan', f'0 0 {Ld["scan"] - Ld["z0"]:.6g}')
    o += lift_dual_em() if dual else lift_single(em=True)
    return o


def base_xml(mono=False, side=False, single=False):
    o = frame_link('base_link')
    B = MH.BASE if single else (DH.BASE if not (mono or side) else 0.50)   # one-arm robot 0.45 since 2026-11-24, the dual
    # robot DH.BASE (0.45 since 2026-11-25); the parked ring robots keep 0.50
    r4 = lambda v_: round(v_, 4)
    h, sb, pc, pr, bm = r4(B / 2), r4(B / 2 - 0.0275), r4(B / 2 - 0.015), r4(B / 2 - 0.025), r4(B / 2 + 0.003)
    v = vprim('0 0 0.22', bx(B, B, 0.04), SHELL) + vprim('0 0 0.243', bx(B - 0.01, B - 0.01, 0.006), TRIM)
    v += vprim('0 0 0.08', bx(B, B - 0.11, 0.10), SHELL)
    for sy in (1, -1):
        v += vprim(f'0 {sy*sb} 0.08', bx(B - 0.26, 0.055, 0.10), SHELL)
    for x, y in [(pc, pc), (pc, -pc), (-pc, pc), (-pc, -pc), (-pr, 0.035), (-pr, -0.035)]:
        v += vprim(f'{x} {y} 0.165', bx(0.015, 0.015, 0.07), ALU)
    v += vprim(f'{bm} 0 0.07', bx(0.012, B - 0.02, 0.035), RUBBER) + vprim(f'-{bm} 0 0.07', bx(0.012, B - 0.02, 0.035), RUBBER)
    v += vprim(f'{r4(B / 2 - 0.002)} 0 0.205', bx(0.006, 0.30, 0.008), BLUE)
    c = cprim('0 0 0.22', bx(B, B, 0.04)) + cprim('0 0 0.08', bx(B, B - 0.11, 0.10))
    for sy in (1, -1):
        c += cprim(f'0 {sy*sb} 0.08', bx(B - 0.26, 0.055, 0.10))
    m, com, I = combine([box_props(14.0, (B, B - 0.11, 0.10), (0, 0, 0.08)), box_props(4.0, (B, B, 0.04), (0, 0, 0.22)),
                         box_props(1.0, (B - 0.03, B - 0.03, 0.07), (0, 0, 0.165))])
    o += '  <link name="base_body">\n' + inertial(m, com, I) + v + c + '  </link>\n'
    o += joint('base_body_fixed', 'fixed', 'base_link', 'base_body', '0 0 0')
    # mecanum wheels with passive rollers, standard layout: the ground-contact roller axes form an X
    # around the base centre, so a pure turn has lever arm LX + LY. With +wheel speed = roll forward:
    #   fl = (vx - vy - (LX+LY) wz) / R    fr = (vx + vy + (LX+LY) wz) / R
    #   rl = (vx + vy - (LX+LY) wz) / R    rr = (vx - vy + (LX+LY) wz) / R
    # (hand signs were the other way round before 2026-11-03: sideways moves came out reversed and a
    #  pure turn only had a lever arm of LY - LX = 5 cm.)
    R0, W, RR, NR = 0.05, 0.045, 0.011, 9
    WX, WY = r4(B / 2 - 0.08), r4(B / 2 - 0.028)          # wheel centres (0.17, 0.222 on the 0.50 base)
    for nm, x, y, hand in (('wheel_fl', WX, WY, -1), ('wheel_fr', WX, -WY, 1), ('wheel_rl', -WX, WY, 1), ('wheel_rr', -WX, -WY, -1)):
        hub = vprim('0 0 0', cy(0.030, W + 0.006), (0.62, 0.66, 0.70, 1), '1.5708 0 0')
        m, com, I = cyl_props(0.30, 0.03, W, axis=1)
        o += f'  <link name="{nm}">\n' + inertial(m, com, I) + hub + cprim('0 0 0', cy(0.028, W), '1.5708 0 0') + '  </link>\n'
        o += joint(f'{nm}_joint', 'continuous', 'base_link', nm, f'{x} {y} {R0}', axis='0 1 0', lim=(-1e9, 1e9, 6.0, 25.0, 0.1, 0.05))
        for k in range(NR):
            t = 2 * math.pi * k / NR
            rad = np.array([math.sin(t), 0, math.cos(t)]); ax = np.array([0, 1.0, 0])
            c_, s_ = math.cos(math.pi / 4 * hand), math.sin(math.pi / 4 * hand)
            K = np.array([[0, -rad[2], rad[1]], [rad[2], 0, -rad[0]], [-rad[1], rad[0], 0]])
            a = (np.eye(3) + s_ * K + (1 - c_) * K @ K) @ ax
            z = np.array([0, 0, 1.0]); vv = np.cross(z, a); sn = np.linalg.norm(vv); cc = z @ a
            Kv = np.array([[0, -vv[2], vv[1]], [vv[2], 0, -vv[0]], [-vv[1], vv[0], 0]])
            Rm = np.eye(3) + Kv + Kv @ Kv * ((1 - cc) / sn ** 2) if sn > 1e-9 else np.eye(3)
            r_, p_, y_ = rpy_from_R(Rm); pos = (R0 - RR) * rad
            rn = f'{nm}_roller_{k}'
            vis = vprim('0 0 0', cy(RR, 0.040), (0.13, 0.16, 0.19, 1))
            col = cprim('0 0 0', sp(RR)) + cprim('0 0 0.016', sp(0.0094)) + cprim('0 0 -0.016', sp(0.0094))
            m, com, I = cyl_props(0.012, RR, 0.04)
            o += f'  <link name="{rn}">\n' + inertial(m, com, I) + vis + col + '  </link>\n'
            o += joint(f'{rn}_joint', 'continuous', nm, rn, f3(pos), f'{r_:.6g} {p_:.6g} {y_:.6g}', axis='0 0 1',
                       lim=(-1e9, 1e9, 0.0, 200.0, 0.0005, 0.0))
    # lidar
    o += '  <link name="lidar_link">\n' + inertial(*cyl_props(0.17, 0.035, 0.055)) + vprim('0 0 0', cy(0.035, 0.055), TRIM) + '  </link>\n'
    o += joint('lidar_fixed', 'fixed', 'base_link', 'lidar_link', '0.04 0 0.165')
    o += lift_single() if single else lift_prototype(mono, side)
    return o


def tote_link(L, Wt, H, t):
    """The open tote on the base deck (simple boxes, estimated mass), link origin at its floor's underside centre."""
    tv = vprim(f'0 0 {t/2}', bx(L, Wt, t), BLUE)
    for sx in (1, -1): tv += vprim(f'{sx*(L/2-t/2)} 0 {H/2}', bx(t, Wt, H), BLUE)
    for sy in (1, -1): tv += vprim(f'0 {sy*(Wt/2-t/2)} {H/2}', bx(L - 2 * t, t, H), BLUE)
    tc = cprim(f'0 0 {t/2}', bx(L, Wt, t)) + ''.join(cprim(f'{sx*(L/2-t/2)} 0 {H/2}', bx(t, Wt, H)) for sx in (1, -1)) + \
         ''.join(cprim(f'0 {sy*(Wt/2-t/2)} {H/2}', bx(L - 2 * t, t, H)) for sy in (1, -1))
    return '  <link name="tote">\n' + inertial(*box_props(1.05 * L / 0.35, (L, Wt, H), (0, 0, 0.04))) + tv + tc + '  </link>\n'


def lift_prototype(mono=False, side=False):
    """Prototype: column 0.18 m toward the front (working face), arms right beside it, tote behind it,
    scene camera on a carriage bracket in front of the column. Compact carriage: gantry plate on the column's rear face + two 8 mm arm brackets."""
    o = ''
    CX, CY = (SIDE_CX, SIDE_CY) if side else ((PROTO_CX, 0) if mono else (DH.ROBOT_X, 0))   # dual: column with the base
    # tote behind the column (x -0.245 .. 0.105), full width
    L, Wt, H, t = 0.35, 0.48, 0.12, 0.007; TX = -0.07
    if not mono and not side:     # the dual robot: the box sized to its base (dual_holder.dual_tote, 0.45 since 2026-11-25)
        T_ = DH.dual_tote(); L, Wt = T_['x'][1] - T_['x'][0] + 2 * t, 2 * T_['y'][1] + 2 * t; TX = (T_['x'][0] + T_['x'][1]) / 2
        o += tote_link(L, Wt, H, t)
        o += joint('tote_fixed', 'fixed', 'base_link', 'tote', f'{TX:.6g} 0 0.256')
    else:
        o += tote_link(L, Wt, H, t)
    if side:                      # turned lengthwise along the left side, beside the column
        o += joint('tote_fixed', 'fixed', 'base_link', 'tote', f'{SIDE_TOTE[0]} {SIDE_TOTE[1]} 0.256', f'0 0 {SIDE_TOTE[2]:.6g}')
    elif mono:
        o += joint('tote_fixed', 'fixed', 'base_link', 'tote', f'{TX} 0 0.256')   # the ring robots: the old flat box
    # Lift (user's hardware): OpenBuilds C-Beam XLarge actuator, 1000 mm, from the kit's STEP (cbeam_import.py ->
    # cbeam/*.stl, every part as in the kit; the 500 mm beam and lead screw stretched to 1000). NEMA 23 at the BOTTOM,
    # on 40 mm spacers under the bottom end mount: it goes through a hole in the deck (motor bottom at base z 0.205).
    # The beam's open 80 mm face (gantry plate, V-wheels) faces the rear (tote): 40 mm along x, 80 along y.
    # Heights are set by the carriage: carriage origin at base z 0.42 at lift 0 (arm / IK heights unchanged), plate top at
    # carriage z 0.02, lift 0 = plate LIFT_STOP above the bottom end mount -> beam bottom at base z CB_Z0.
    o += '  <link name="column">\n' + inertial(*combine(CB_PROPS['column'])) + ''.join(vis_mesh(f, c) for f, c in CB_VIS['column']) + CB_FOOT_VIS + \
         cprim(f'0 0 {CB_L/2:.6g}', bx(0.04, 0.08, CB_L)) + cprim(*CB_BOTTOM_BOX) + cprim(*CB_FOOT_BOX) + '  </link>\n'
    o += joint('column_fixed', 'fixed', 'base_link', 'column', f'{CX} {CY} {CB_Z0:.6g}')
    o += '  <link name="top_beam">\n' + inertial(*combine(CB_PROPS['top_beam'])) + ''.join(vis_mesh(f, c) for f, c in CB_VIS['top_beam']) + \
         cprim('-0.005 0 0.006', bx(0.05, 0.08, 0.012)) + '  </link>\n'
    o += joint('top_beam_fixed', 'fixed', 'base_link', 'top_beam', f'{CX} {CY} {CB_Z0 + CB_L:.6g}')
    o += '  <link name="estop">\n' + inertial(*cyl_props(0.03, 0.022, 0.02)) + vprim('0 0 0', cy(0.022, 0.02), RED) + '  </link>\n'
    o += joint('estop_fixed', 'fixed', 'top_beam', 'estop', '-0.005 0 0.022')
    o += SCENE_XML['prototype_mono_ring' if mono else 'prototype']
    # carriage (origin on the column axis): the kit's gantry plate (125 x 125 x 6, 1.5 mm behind the beam's open face) with
    # its 4 V-wheels in the beam's V-grooves and the lead-screw nut block, + (two-arm robot) the printed dual-arm holder
    # (dual_holder.py, since 2026-11-13; was two estimated 8 mm aluminium brackets). The plate's top is at carriage
    # z 0.02: the arms sweep 0.032 m above it, and an upper arm pointing back over the column would hit a taller one.
    cv = ''.join(vis_mesh(f, c) for f, c in CB_VIS['carriage'])
    cc_ = cprim(f'{CB_PX:.6g} 0 {CB_PZ:.6g}', bx(0.006, 0.125, 0.125))
    for sy in (1, -1):                                                               # V-wheels (beside the beam's sides)
        cc_ += cprim(f'{CB_WX:.6g} {sy*CB_WY:.6g} {CB_PZ:.6g}', bx(CB_WDX, CB_WDY, 0.125))
    props = list(CB_PROPS['carriage'])
    if not mono:                  # the printed dual-arm holder (dual_holder.py): both halves on the carriage
        cv += ''.join(vis_mesh(f, c) for f, c in HOLDER['vis']); cc_ += ''.join(col_mesh(f) for f in HOLDER['col'])
        props += HOLDER['props']
    o += '  <link name="carriage">\n' + inertial(*combine(props)) + cv + cc_ + '  </link>\n'
    o += joint('lift', 'prismatic', 'base_link', 'carriage', f'{CX} {CY} 0.42', axis='0 0 1',
               lim=(0.0, MONO_LIFT_MAX if mono else CB_TRAVEL, 300.0, LIFT_SPEED, 50.0, 5.0))
    if mono:                      # mono: mono_mast_xml() from the ring's clamp socket (added with the arm)
        return o
    # scene camera: OAK-D Pro on a pitch servo, on a mast in the dual holder's front bridge (scene_cam.py, SCENE_XML)
    return o


def lift_single(em=False):
    """One-arm prototype (mono_holder.py): column at (0, SINGLE_CY) turned SINGLE_YAW, carriage = kit plate + the mono
    holder, the scene camera mast on the holder's camera arm; the tote on the base behind the arm (MH.BASE_TOTE).
    em: on the EasyMech chassis (DRAFT): column EM_CX forward, held by the 4040 post on the foot plate, tote EM_TOTE."""
    TT = TOTE_EM if em else TOTE1                      # the whole-deck L tote with sloped edges (mono_holder.tote_solid)
    o = '  <link name="tote">\n' + inertial(*TT['inertial']) + ''.join(vis_mesh(f, c) for f, c in TT['vis']) + \
        ''.join(col_mesh(f) for f in TT['col']) + '  </link>\n'
    o += joint('tote_fixed', 'fixed', 'base_link', 'tote', '0 0 0')
    CX, CY, yaw = (EM_CX if em else SINGLE_CX), SINGLE_CY, f'0 0 {SINGLE_YAW:.6g}'
    BZ = CB_Z0 + (EM_DZ if em else 0.0)               # beam bottom, base frame
    if em:                                             # 4040 post (lift frame: x toward the closed face), base z -> column z
        P_ = EM_POST; pb = (f'{P_["x0"] + P_["a"]/2:.6g} 0 {(P_["z0"] + P_["z1"]) / 2 - BZ:.6g}', bx(P_['a'], P_['a'], P_['z1'] - P_['z0']))
        foot_v, foot_c = vprim(*pb, ALU, name='post_4040'), cprim(*pb)
        cprops = CB_PROPS['column'][:-1] + [box_props(1.5 * (P_['z1'] - P_['z0']), (P_['a'], P_['a'], P_['z1'] - P_['z0']),
                                                      (P_['x0'] + P_['a'] / 2, 0, (P_['z0'] + P_['z1']) / 2 - BZ))]   # 4040 ~1.5 kg/m
    else:
        foot_v, foot_c, cprops = CB_FOOT_VIS, cprim(*CB_FOOT_BOX), CB_PROPS['column']
    o += '  <link name="column">\n' + inertial(*combine(cprops)) + ''.join(vis_mesh(f, c) for f, c in CB_VIS['column']) + foot_v + \
         cprim(f'0 0 {CB_L/2:.6g}', bx(0.04, 0.08, CB_L)) + cprim(*CB_BOTTOM_BOX) + foot_c + '  </link>\n'
    o += joint('column_fixed', 'fixed', 'base_link', 'column', f'{CX} {CY} {BZ:.6g}', yaw)
    o += '  <link name="top_beam">\n' + inertial(*combine(CB_PROPS['top_beam'])) + ''.join(vis_mesh(f, c) for f, c in CB_VIS['top_beam']) + \
         cprim('-0.005 0 0.006', bx(0.05, 0.08, 0.012)) + '  </link>\n'
    o += joint('top_beam_fixed', 'fixed', 'base_link', 'top_beam', f'{CX} {CY} {BZ + CB_L:.6g}', yaw)
    o += '  <link name="estop">\n' + inertial(*cyl_props(0.03, 0.022, 0.02)) + vprim('0 0 0', cy(0.022, 0.02), RED) + '  </link>\n'
    o += joint('estop_fixed', 'fixed', 'top_beam', 'estop', '-0.005 0 0.022')
    cv = ''.join(vis_mesh(f, c) for f, c in CB_VIS['carriage']) + ''.join(vis_mesh(f, c) for L_ in SHOLDER.values() for f, c in L_['vis'])
    cc_ = cprim(f'{CB_PX:.6g} 0 {CB_PZ:.6g}', bx(0.006, 0.125, 0.125)) + ''.join(col_mesh(f) for L_ in SHOLDER.values() for f in L_['col'])
    for sy in (1, -1):
        cc_ += cprim(f'{CB_WX:.6g} {sy*CB_WY:.6g} {CB_PZ:.6g}', bx(CB_WDX, CB_WDY, 0.125))
    o += '  <link name="carriage">\n' + inertial(*combine(list(CB_PROPS['carriage']) + [q for L_ in SHOLDER.values() for q in L_['props']])) + cv + cc_ + '  </link>\n'
    o += joint('lift', 'prismatic', 'base_link', 'carriage', f'{CX} {CY} {0.42 + BZ - CB_Z0:.6g}', yaw, axis='0 0 1',
               lim=(MH.LIFT_MIN, CB_TRAVEL, 300.0, LIFT_SPEED, 50.0, 5.0))
    o += SCENE_XML['prototype_mono_arm']
    return o


def lift_dual_em():
    """DUAL on the EasyMech (DRAFT 2026-12-09): the dual robot's lift (lift_prototype: column turned so its open face looks
    back at the tote, kit carriage + the printed dual holder, scene camera on the holder's front bridge) at (EM_CX, 0),
    EM_DZ lower, held by a 4040 post on the beam's closed (front) face up to EMD_POST_Z1, on the foot plate EMD_FOOT;
    the mono draft's box tote EM_TOTE."""
    o = '  <link name="tote">\n' + inertial(*TOTE_EM['inertial']) + ''.join(vis_mesh(f, c) for f, c in TOTE_EM['vis']) + \
        ''.join(col_mesh(f) for f in TOTE_EM['col']) + '  </link>\n'
    o += joint('tote_fixed', 'fixed', 'base_link', 'tote', '0 0 0')
    CX, CY = EM_CX, 0.0
    BZ = CB_Z0 + EM_DZ
    P_ = dict(EM_POST, z1=EMD_POST_Z1)
    pb = (f'{P_["x0"] + P_["a"]/2:.6g} 0 {(P_["z0"] + P_["z1"]) / 2 - BZ:.6g}', bx(P_['a'], P_['a'], P_['z1'] - P_['z0']))
    cprops = CB_PROPS['column'][:-1] + [box_props(1.5 * (P_['z1'] - P_['z0']), (P_['a'], P_['a'], P_['z1'] - P_['z0']),
                                                  (P_['x0'] + P_['a'] / 2, 0, (P_['z0'] + P_['z1']) / 2 - BZ))]
    o += '  <link name="column">\n' + inertial(*combine(cprops)) + ''.join(vis_mesh(f, c) for f, c in CB_VIS['column']) + \
         vprim(*pb, ALU, name='post_4040') + cprim(f'0 0 {CB_L/2:.6g}', bx(0.04, 0.08, CB_L)) + cprim(*CB_BOTTOM_BOX) + cprim(*pb) + '  </link>\n'
    o += joint('column_fixed', 'fixed', 'base_link', 'column', f'{CX} {CY} {BZ:.6g}')
    o += '  <link name="top_beam">\n' + inertial(*combine(CB_PROPS['top_beam'])) + ''.join(vis_mesh(f, c) for f, c in CB_VIS['top_beam']) + \
         cprim('-0.005 0 0.006', bx(0.05, 0.08, 0.012)) + '  </link>\n'
    o += joint('top_beam_fixed', 'fixed', 'base_link', 'top_beam', f'{CX} {CY} {BZ + CB_L:.6g}')
    o += '  <link name="estop">\n' + inertial(*cyl_props(0.03, 0.022, 0.02)) + vprim('0 0 0', cy(0.022, 0.02), RED) + '  </link>\n'
    o += joint('estop_fixed', 'fixed', 'top_beam', 'estop', '-0.005 0 0.022')
    o += SCENE_XML['prototype']
    cv = ''.join(vis_mesh(f, c) for f, c in CB_VIS['carriage']) + ''.join(vis_mesh(f, c) for f, c in HOLDER['vis'])
    cc_ = cprim(f'{CB_PX:.6g} 0 {CB_PZ:.6g}', bx(0.006, 0.125, 0.125)) + ''.join(col_mesh(f) for f in HOLDER['col'])
    for sy in (1, -1):
        cc_ += cprim(f'{CB_WX:.6g} {sy*CB_WY:.6g} {CB_PZ:.6g}', bx(CB_WDX, CB_WDY, 0.125))
    o += '  <link name="carriage">\n' + inertial(*combine(list(CB_PROPS['carriage']) + HOLDER['props'])) + cv + cc_ + '  </link>\n'
    o += joint('lift', 'prismatic', 'base_link', 'carriage', f'{CX} {CY} {0.42 + EM_DZ:.6g}', axis='0 0 1',
               lim=(0.0, CB_TRAVEL, 300.0, LIFT_SPEED, 50.0, 5.0))
    return o


SHOLDER = {k: dict(vis=[], col=[], props=[]) for k in ('holder', 'board_clip', 'servo_board')}
TOTE1 = dict(vis=[], col=[])


def _tote_links(prefix='mtote_', t=None, store=None):
    """The one-arm robot's tote (mono_holder.tote_solid, robot frame): visual mesh; collision = floor + slopes and the
    walls as separate convex pieces (a hull over a floor + wall corner would fill the corner)."""
    t = t or MH.BASE_TOTE; store = TOTE1 if store is None else store
    for f in os.listdir(VIS) + os.listdir(COL):
        if f.startswith(prefix):
            for d in (VIS, COL):
                if os.path.exists(os.path.join(d, f)): os.remove(os.path.join(d, f))
    ts = MH.tote_solid(t); z0, w = t['z'][0] * 1000, t['wall'] * 1000
    TOTE1_ = store
    inner = union([box(r[0] * 1000, r[1] * 1000, r[2] * 1000, r[3] * 1000, z0 - 1, z0 + 1000) for r in t['rects']])
    floor = ts ^ inner; wall = ts - inner
    V, F = mesh_m(ts); write_stl(os.path.join(VIS, prefix + 'tote.stl'), V, F); TOTE1_['vis'].append((prefix + 'tote', BLUE[:3]))
    k = 0
    if t.get('simple'):   # plain box: floor + 4 walls, one convex box each
        (x0, x1, y0, y1), z1 = (v * 1000 for v in t['rects'][0]), t['z'][1] * 1000
        boxes = [box(x0 - w, x1 + w, y0 - w, y1 + w, z0, z0 + w), box(x0 - w, x0, y0 - w, y1 + w, z0, z1),
                 box(x1, x1 + w, y0 - w, y1 + w, z0, z1), box(x0, x1, y0 - w, y0, z0, z1), box(x0, x1, y1, y1 + w, z0, z1)]
        if MH.tote_ramp(t) is not None:
            boxes.append(MH.tote_ramp(t))
        for hh in boxes:
            Vc, Fc = mesh_arrays(hh); fn = f'{prefix}c{k:02d}'; k += 1
            write_stl(os.path.join(COL, fn + '.stl'), Vc * MM, Fc); TOTE1_['col'].append(fn)
    for part, cell in (() if t.get('simple') else ((floor, 45.0), (wall, 45.0))):
        for hh in convex_pieces(part, cell=cell):
            Vc, Fc = mesh_arrays(hh); fn = f'{prefix}c{k:02d}'; k += 1
            write_stl(os.path.join(COL, fn + '.stl'), Vc * MM, Fc); TOTE1_['col'].append(fn)
    area = sum((r[1] - r[0]) * (r[3] - r[2]) for r in t['rects'])
    TOTE1_['inertial'] = mass_props(V / MM, F, mass=round(1.05 * area / (0.35 * 0.48) * (1.0 if t.get('simple') else 1.3), 3))   # sheet (+ the slope inserts)


def _single_holder_links():
    """mono_holder.py's holder (-> carriage), PETG, carriage frame."""
    for f in os.listdir(VIS) + os.listdir(COL):
        if f.startswith('mholder_'):
            for d in (VIS, COL):
                if os.path.exists(os.path.join(d, f)): os.remove(os.path.join(d, f))
    MH.build_all()
    for nm, p in MH.PARTS.items():
        fname = 'mholder_' + nm; L_ = SHOLDER[nm]
        V, F = mesh_m(p['solid']); write_stl(os.path.join(VIS, fname + '.stl'), V, F)
        L_['vis'].append((fname, p['color'])); L_['props'].append(mass_props(V / MM, F, rho=RHO_PETG))
        for k, h in enumerate(convex_pieces(p['solid'])):
            Vc, Fc = mesh_arrays(h); fn = f'{fname}_c{k:02d}'
            write_stl(os.path.join(COL, fn + '.stl'), Vc * MM, Fc); L_['col'].append(fn)
    # the Waveshare board on its SO-101 plate in the board clip (envelope with the plugs; plate + board ~45 g)
    fname = 'mholder_servo_board'; L_ = SHOLDER['servo_board']
    V, F = mesh_m(MH.CONTEXT['servo_board']); write_stl(os.path.join(VIS, fname + '.stl'), V, F)
    L_['vis'].append((fname, (0.10, 0.35, 0.20))); L_['props'].append(mass_props(V / MM, F, mass=0.045))
    for k, h in enumerate(convex_pieces(MH.CONTEXT['servo_board'])):
        Vc, Fc = mesh_arrays(h); fn = f'{fname}_c{k:02d}'
        write_stl(os.path.join(COL, fn + '.stl'), Vc * MM, Fc); L_['col'].append(fn)


import dual_holder as DH
HOLDER = dict(vis=[], col=[], props=[])


def _holder_links():
    """dual_holder.py's two printed halves (PETG) as carriage meshes (carriage frame mm = carriage link frame)."""
    DH.build_all()
    for nm, p in DH.PARTS.items():
        fname = 'dual_' + nm
        V, F = mesh_m(p['solid']); write_stl(os.path.join(VIS, fname + '.stl'), V, F)
        HOLDER['vis'].append((fname, p['color'])); HOLDER['props'].append(mass_props(V / MM, F, rho=RHO_PETG))
        for k, h in enumerate(convex_pieces(p['solid'])):
            Vc, Fc = mesh_arrays(h); fn = f'{fname}_c{k:02d}'
            write_stl(os.path.join(COL, fn + '.stl'), Vc * MM, Fc); HOLDER['col'].append(fn)


_holder_links()
_single_holder_links()
_tote_links()
_tote_links('emtote_', EM_TOTE, TOTE_EM)               # DRAFT EasyMech layout: plain box tote behind the arm


def _scene_cam_xml(layout, mast_T=None):
    """Scene camera (scene_cam.py: SC.CAMERA, the Orbbec Gemini 2 since 2026-11-24) on an STS3215 pitch servo, on a mast on the carriage (two-arm: the dual
    holder's front bridge; one-arm: the ring clamp's pedestal); it moves with the lift. scene_mast (fixed to the
    carriage) -> scene_camera_pitch (revolute about y, + = tilt down, -10 .. +80 deg) -> scene_camera (origin on the
    tilt axis, x forward) -> scene_camera_optical (the RGB lens)."""
    import scene_cam as SC
    SC.build_all(layout)
    mast = dict(vis=[], col=[], props=[]); cam = dict(vis=[], col=[], props=[])
    def put(L, fname, solid, color, mass=None, rho=None, col=True):
        V, F = mesh_m(solid); write_stl(os.path.join(VIS, fname + '.stl'), V, F)
        L['vis'].append((fname, color)); L['props'].append(mass_props(V / MM, F, mass=mass, rho=rho))
        if col:
            for k, h in enumerate(convex_pieces(solid)):
                Vc, Fc = mesh_arrays(h); fn = f'{fname}_c{k:02d}'
                write_stl(os.path.join(COL, fn + '.stl'), Vc * MM, Fc); L['col'].append(fn)
    for nm in [k for k in SC.PARTS if k != 'camera_cradle']:
        put(mast, 'scene_' + nm, SC.PARTS[nm]['solid'], SC.PARTS[nm]['color'], rho=RHO_PETG)
    put(mast, 'scene_pitch_STS3215', SC.CONTEXT['servo'], (0.12, 0.12, 0.14), mass=0.055, col=False)
    toax = T(-SC.CAM['axis_x'], 0, 0)                       # camera frame C -> the scene_camera link (origin on the axis)
    put(cam, 'scene_camera_cradle', xf(SC.CONTEXT['cradle_C'], toax), SC.PARTS['camera_cradle']['color'], rho=RHO_PETG)
    E = SC.camera_mesh_C() + np.array([-SC.CAM['axis_x'], 0, 0])
    V = E.reshape(-1, 3); F = np.arange(len(V)).reshape(-1, 3)
    write_stl(os.path.join(VIS, 'scene_camera_body.stl'), V * MM, F); cam['vis'].append(('scene_camera_body', (0.15, 0.15, 0.17)))
    body = xf(SC.CONTEXT['cam_body_C'], toax)
    Vb, Fb = mesh_arrays(body); cam['props'].append(mass_props(Vb, Fb, mass=SC.CAM['mass']))
    for k, h in enumerate(convex_pieces(body)):
        Vc, Fc = mesh_arrays(h); fn = f'scene_camera_body_c{k:02d}'
        write_stl(os.path.join(COL, fn + '.stl'), Vc * MM, Fc); cam['col'].append(fn)
    def link(name, L):
        return (f'  <link name="{name}">\n' + inertial(*combine(L['props'])) + ''.join(vis_mesh(f, c) for f, c in L['vis']) +
                ''.join(col_mesh(f) for f in L['col']) + '  </link>\n')
    if mast_T is None:
        o = link('scene_mast', mast) + joint('scene_mast_fixed', 'fixed', 'carriage', 'scene_mast', '0 0 0')
    else:                                                    # mono holder: the mast turned onto its camera arm
        r_, p_, y_ = rpy_from_R(mast_T[:3, :3])
        o = link('scene_mast', mast) + joint('scene_mast_fixed', 'fixed', 'carriage', 'scene_mast', f3(mast_T[:3, 3] * MM),
                                             f'{r_:.6g} {p_:.6g} {y_:.6g}')
    o += link('scene_camera', cam)
    ax = (SC.AX * MM, 0.0, (SC.CONTEXT['zh'] + SC.HEAD_AXIS) * MM)
    o += joint('scene_camera_pitch', 'revolute', 'scene_mast', 'scene_camera', f3(ax), axis='0 1 0',
               lim=(math.radians(SC.PITCH[0]), math.radians(SC.PITCH[1]), 1.9, 4.7, 0.05, 0.02))
    lx, ly, lz = SC.CAM['lens']
    o += frame_link('scene_camera_optical')
    o += joint('scene_camera_optical_fixed', 'fixed', 'scene_camera', 'scene_camera_optical', f3(((lx - SC.CAM['axis_x']) * MM, ly * MM, lz * MM)), '-1.5708 0 -1.5708')
    return o


for _f in os.listdir(VIS) + os.listdir(COL):
    if _f.startswith('scene_'):
        for _d in (VIS, COL):
            if os.path.exists(os.path.join(_d, _f)): os.remove(os.path.join(_d, _f))
SCENE_XML = {lay: _scene_cam_xml(lay) for lay in ('prototype', 'prototype_mono_ring')}
SCENE_XML['prototype_mono_arm'] = _scene_cam_xml('prototype_mono_arm', MH.MAST_T)
_mono_links()
MINERTIA = {k: combine(v['props']) for k, v in MLINKS.items()}

ARM_Z = 0.0255 + 0.040        # arm frame origin: 40 mm above the 8 mm mount plate whose top is at carriage z 0.0255
ARMS = ''.join(arm_xml(side) for side in ('left', 'right'))
BODY = {}
for layout in ('prototype',):
    body = base_xml() + ARMS
    for side, sy in (('left', 1), ('right', -1)):
        body += joint(f'{side}_arm_mount', 'fixed', 'carriage', f'{side}_base', f'0 {sy*PROTO_ARM_Y} {ARM_Z}', f'0 0 {sy*PROTO_YAW:.6g}')
    BODY[layout] = body
# mono-arm experiment: one arm on the shoulder ring around the column (ring drive: STS3215 x 4:1 gear)
_ab = ''.join(vis_mesh(fn, c) for fn, c in LINKS['base']['vis']) + ''.join(col_mesh(fn) for fn in LINKS['base']['col'])
def _mono_body(side=False):
    return (base_xml(mono=True, side=side) + arm_xml('left', MLINKS, MINERTIA, (-D(180), D(180), RING_TORQUE,
                               4.7 / MONO['ratio'], 0.05, 0.02), elbow=D(115), l1=MONO['l1']) +   # elbow = the base's shoulder servo: +-115 as on the prototype
                               '  <link name="left_arm_base">\n' + inertial(*INERTIA['base']) + _ab + '  </link>\n' +
                               joint('left_arm_base_fixed', 'fixed', 'left_upper_arm', 'left_arm_base', f"{MONO['l1']*MM:.6g} 0 0") +
                               joint('left_arm_mount', 'fixed', 'carriage', 'left_base', f"0 0 {MONO['az']*MM:.6g}"))


# PARKED since 2026-11-23 (the one-arm prototype is the mono holder now): the ring layouts, URDF only
BODY['prototype_mono_ring'] = _mono_body()
BODY['prototype_mono_ring_side'] = _mono_body(side=True)  # TEST layout (2026-11-18): column on the right side, tote along the left
# THE one-arm prototype: mono holder (mono_holder.py); the prototype's own arm, shoulder on the centreline
BODY['prototype_mono_arm'] = (base_xml(single=True) + arm_xml('left') +
                              joint('left_arm_mount', 'fixed', 'carriage', 'left_base', f'{-MH.ARM_DX * MM:.6g} {MH.ARM_DY * MM:.6g} {ARM_Z}', f'0 0 {math.radians(MH.ARM_YAW):.6g}'))

# DRAFT (2026-12-07): the same one-arm robot on the bought EasyMech chassis (base_easymech_xml); everything above the
# top plates as on prototype_mono_arm, moved 0.05 forward with the column (EM_CX), 20 mm lower (EM_DZ: carriage 0.40 at lift 0)
BODY['prototype_mono_easymech'] = (base_easymech_xml() + arm_xml('left') +
                                   joint('left_arm_mount', 'fixed', 'carriage', 'left_base', f'{-MH.ARM_DX * MM:.6g} {MH.ARM_DY * MM:.6g} {ARM_Z}', f'0 0 {math.radians(MH.ARM_YAW):.6g}'))

# DRAFT (2026-12-09): the two-arm robot on the EasyMech chassis (column centred, lift_dual_em; arms as on `prototype`)
BODY['prototype_dual_easymech'] = base_easymech_xml(dual=True) + ARMS + ''.join(
    joint(f'{side}_arm_mount', 'fixed', 'carriage', f'{side}_base', f'0 {sy*PROTO_ARM_Y} {ARM_Z}', f'0 0 {sy*PROTO_YAW:.6g}')
    for side, sy in (('left', 1), ('right', -1)))

mats = ''.join(f'  <material name="{n}"><color rgba="{f3(k)}"/></material>\n' for k, n in MATS.items())
xml = ('<?xml version="1.0" encoding="utf-8"?>\n'
       '<!-- Wheeled dual-arm picking robot (prototype). Units: metres, kg, radians.\n'
       '     Arms: meshes, masses and inertias computed from printed-part CAD (PLA at 0.781 g/cm3 effective),\n'
       '     STS3215 55 g (every joint, same servo as the SO-100), 6808 25 g, MGN9 rail 65 g, MGN9H 26 g, plus every screw and insert.\n'
       '     Base, lift and carriage: primitive shapes with estimated masses.\n'
       '     Joint limits are the collision-free ranges of the CAD minus a 5 deg margin. -->\n'
       '<robot name="mobile_manipulator">\n' + mats + '%BODY%' + '</robot>\n')
for layout, body in BODY.items():
    used = ''.join(l for l in mats.splitlines(True) if f'name="{l.split(chr(34))[1]}"' in body)   # only this layout's materials
    x = xml.replace(mats, used).replace('%BODY%', body).replace('<!-- Wheeled dual-arm picking robot (prototype).',
                                            f'<!-- Wheeled dual-arm picking robot, layout {layout}.')
    open(os.path.join(OUT, 'urdf', f'mobile_manipulator_{layout}.urdf'), 'w').write(x)
    open(os.path.join(OUT, 'urdf', f'mobile_manipulator_{layout}_ros.urdf'), 'w').write(
        x.replace('filename="../meshes/', 'filename="package://mobile_manipulator_description/meshes/'))
summary = {k: dict(mass_kg=round(v[0], 4), com_m=[round(x, 4) for x in v[1]]) for k, v in INERTIA.items()}
json.dump(summary, open(os.path.join(OUT, 'arm_link_masses.json'), 'w'), indent=1)
print(json.dumps(summary, indent=1))
print('collision pieces', {k: len(v['col']) for k, v in LINKS.items()})
