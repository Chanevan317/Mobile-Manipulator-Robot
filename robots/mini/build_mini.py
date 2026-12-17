"""Mini: the small robot to build now (2026-12-16). Writes mini.urdf + meshes/ (run: python build_mini.py, ~1 min).
Base: the EasyMech chassis (base meshes from the repo's prototype_dual URDF) with the electronics box (Jetson, drivers,
battery) on it; our real C-Beam XLarge lift on a 4040 post; a printed torso on the carriage (2 shoulder blocks, servo
board, USB hub, 24 V -> 7.4 V DC-DC); 24 V + one USB up the lift in a drag chain.
Arms (2 x 6 DOF + gripper, all STS3215, 3D printed, few metal parts): shoulder pitch (2:1 printed gears, 6808 bearings, in
the torso), shoulder roll, elbow pitch (2:1 printed gears, 6808 bearings), forearm roll (mid forearm), wrist pitch,
wrist pan, parallel twin-claw gripper. Reach shoulder -> TCP 0.464 m. Head: Orbbec Gemini 2 on pan (torso top) + tilt.
Masses are ESTIMATES (PLA 0.781 g/cm3 effective, servos 55 g). Frames: base_link on the floor, +x forward, z up."""
import os, sys, json, math, struct, numpy as np, manifold3d as m3
import xml.etree.ElementTree as ET
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))   # robots/mini -> repo root
CBD = os.path.join(REPO, 'mobile_manipulator_description', 'generator', 'cbeam')
MESH = os.path.join(HERE, 'meshes'); os.makedirs(MESH, exist_ok=True)
MW, MB, DARK = '0.90 0.90 0.89 1', '0.07 0.07 0.08 1', '0.20 0.21 0.23 1'
ANOD, ALU, LIGHT, BLUE = '0.12 0.12 0.13 1', '0.72 0.74 0.77 1', '1.00 0.97 0.90 1', '0.10 0.45 0.95 1'
R = m3.Manifold

# ------------------------------------------------------------------ geometry helpers (metres)
def write_stl(man, path):
    mm = man.to_mesh(); v = np.asarray(mm.vert_properties)[:, :3]; t = np.asarray(mm.tri_verts)
    T = v[t]; n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    with open(path, 'wb') as f:
        f.write(b'\0' * 80); f.write(struct.pack('<I', len(T)))
        rec = np.zeros(len(T), dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
        rec['n'] = n; rec['v'] = T.reshape(-1, 9); f.write(rec.tobytes())
def rrect(x0, x1, y0, y1, r, n=16):
    pts = []
    for cx, cy, a0 in ((x1 - r, y1 - r, 0), (x0 + r, y1 - r, 90), (x0 + r, y0 + r, 180), (x1 - r, y0 + r, 270)):
        for k in range(n + 1):
            t = math.radians(a0 + 90 * k / n); pts.append((cx + r * math.cos(t), cy + r * math.sin(t)))
    return m3.CrossSection([pts])
def prism(cs, z0, z1): return R.extrude(cs, z1 - z0).translate((0, 0, z0))
def boxy(x0, x1, y0, y1, z0, z1, r):                  # box with its edges along y rounded (windows cut through y)
    return prism(rrect(x0, x1, z0, z1, r), y0, y1).transform(np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0]], float))
def box(x0, x1, y0, y1, z0, z1, r=0.0):
    if r <= 0: return R.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))
    return prism(rrect(x0, x1, y0, y1, r), z0, z1)
def cyl(axis, c, r, h0, h1, n=48):
    """cylinder of radius r along axis 'x' | 'y' | 'z' through point c, from h0 to h1 along that axis"""
    m = R.cylinder(h1 - h0, r, r, n).translate((0, 0, h0))
    if axis == 'x': m = m.rotate((0, 90, 0))
    if axis == 'y': m = m.rotate((-90, 0, 0))
    return m.translate(c)
def drum(axis, c, r, L, cap=True):
    """black joint housing (servo inside), rounded look: a cylinder with 3 mm chamfer-like end rings"""
    m = cyl(axis, c, r, -L / 2, L / 2)
    return m

# ------------------------------------------------------------------ URDF helpers
robot = ET.Element('robot', name='mini')
LINKS = {}
def link(name, mass, com=(0, 0, 0), size=(0.05, 0.05, 0.05)):
    l = ET.SubElement(robot, 'link', name=name); LINKS[name] = l
    if mass:
        i = ET.SubElement(l, 'inertial'); ET.SubElement(i, 'origin', xyz=' '.join(f'{v:.5f}' for v in com), rpy='0 0 0')
        ET.SubElement(i, 'mass', value=f'{mass:.4f}'); a, b, c = size
        ET.SubElement(i, 'inertia', ixx=f'{mass * (b * b + c * c) / 12:.3e}', iyy=f'{mass * (a * a + c * c) / 12:.3e}',
                      izz=f'{mass * (a * a + b * b) / 12:.3e}', ixy='0', ixz='0', iyz='0')
    return l
NAMED = {}                                                   # (link, visual name) -> manifold (every mesh visual)
def vis(l, name, man, rgba, coll=False):
    """mesh visual (unique name per link: the Isaac importer nests same-named visuals); optional box collision"""
    NAMED[(l.get('name'), name)] = man                                            # by name (GEOM has no entry for pure visuals)
    path = os.path.join(MESH, f'{l.get("name")}__{name}.stl'); write_stl(man, path)
    v = ET.SubElement(l, 'visual', name=name); ET.SubElement(v, 'origin', xyz='0 0 0', rpy='0 0 0')
    ET.SubElement(ET.SubElement(v, 'geometry'), 'mesh', filename=os.path.relpath(path, HERE))   # relative: the folder can move
    ET.SubElement(ET.SubElement(v, 'material', name=f'{l.get("name")}_{name}_m'), 'color', rgba=rgba)
    if coll:
        b = man.bounding_box(); c = ET.SubElement(l, 'collision', name=name + '_c')
        ET.SubElement(c, 'origin', xyz=' '.join(f'{(b[k] + b[k + 3]) / 2:.5f}' for k in range(3)), rpy='0 0 0')
        ET.SubElement(ET.SubElement(c, 'geometry'), 'box', size=' '.join(f'{b[k + 3] - b[k]:.5f}' for k in range(3)))
def stl_vis(l, name, path, rgba, xyz='0 0 0', rpy='0 0 0'):
    v = ET.SubElement(l, 'visual', name=name); ET.SubElement(v, 'origin', xyz=xyz, rpy=rpy)
    ET.SubElement(ET.SubElement(v, 'geometry'), 'mesh', filename=os.path.relpath(path, HERE), scale='0.001 0.001 0.001')
    ET.SubElement(ET.SubElement(v, 'material', name=f'{l.get("name")}_{name}_m'), 'color', rgba=rgba)
def coll_box(l, name, xyz, size):
    c = ET.SubElement(l, 'collision', name=name); ET.SubElement(c, 'origin', xyz=xyz, rpy='0 0 0')
    ET.SubElement(ET.SubElement(c, 'geometry'), 'box', size=size)
def joint(name, kind, parent, child, xyz, rpy='0 0 0', axis=None, lo=None, hi=None, effort=1.9, vel=4.7):
    j = ET.SubElement(robot, 'joint', name=name, type=kind)
    ET.SubElement(j, 'parent', link=parent); ET.SubElement(j, 'child', link=child)
    ET.SubElement(j, 'origin', xyz=' '.join(f'{v:.5f}' for v in xyz), rpy=rpy)
    if axis: ET.SubElement(j, 'axis', xyz=axis)
    if kind in ('revolute', 'prismatic'):
        ET.SubElement(j, 'limit', lower=f'{lo:.5f}', upper=f'{hi:.5f}', effort=f'{effort}', velocity=f'{vel}')
        ET.SubElement(j, 'dynamics', damping='0.0', friction='0.0')
D = math.radians

# ------------------------------------------------------------------ fixed foot + C-Beam column
CX, Z0 = 0.16, 0.30           # column axis x (user 2026-12-16: forward, so the arms reach shelves; was -0.06); beam bottom z (motor hangs to Z0 - 0.108)
CBJ = json.load(open(os.path.join(CBD, 'cbeam.json')))
PH = CBJ['_frame']['plate_h'] / 1000; STOP = 0.002
TRAVEL = round(CBJ['_frame']['beam_len'] / 1000 - PH - 2 * STOP, 4)       # 0.871
# base (2026-12-16, user: EasyMech chassis): the bare EasyMech from the repo's generated URDF (base_body = frame, plates,
# electronics under the top plate, suspension / motors drawn; 4 mecanum wheels with 15 rollers each; 2 corner lidars),
# copied in as is minus the main robot's column foot plate. Column on its own 8 mm foot plate on the top plates + 4040 post.
EM_URDF = os.path.join(REPO, 'mobile_manipulator_description', 'urdf', 'mobile_manipulator_prototype_dual.urdf')
EM_TOP = 0.168                                                                  # EasyMech top-plate surface
base = link('base_link', 0.001, size=(0.01, 0.01, 0.01))
def splice_easymech():
    src = ET.parse(EM_URDF).getroot()
    mats = {m.get('name'): m for m in src.findall('material')}
    keep = lambda n: n == 'base_body' or n.startswith(('wheel_', 'lidar_'))
    used = set()
    for l in src.findall('link'):
        if not keep(l.get('name')): continue
        if l.get('name') == 'base_body':
            for v in l.findall('visual'):
                if (v.get('name') or '').startswith('foot_plate'): l.remove(v)
            for c in l.findall('collision'):
                if c.find('geometry/box') is not None and c.find('origin').get('xyz').endswith(' 0.172'): l.remove(c)
        for me in l.iter('mesh'):                        # the source's paths are relative to its own urdf/ folder
            f = me.get('filename')
            if not os.path.isabs(f) and not f.startswith('package:'):
                me.set('filename', os.path.relpath(os.path.normpath(os.path.join(os.path.dirname(EM_URDF), f)), HERE))
        for m in l.iter('material'):
            if m.find('color') is None and m.get('name') in mats:
                used.add(m.get('name')); m.set('name', 'em_' + m.get('name'))
        robot.append(l)
    for n in sorted(used):
        m = ET.SubElement(robot, 'material', name='em_' + n); ET.SubElement(m, 'color', rgba=mats[n].find('color').get('rgba'))
    for j in src.findall('joint'):
        if keep(j.find('child').get('link')): robot.append(j)
splice_easymech()
foot = box(CX - 0.095, CX + 0.015, -0.070, 0.070, EM_TOP, EM_TOP + 0.008)      # 8 mm aluminium foot plate for the column
vis(base, 'foot_plate', foot, ALU, coll=True)
# ELECTRONICS CONTAINER (user 2026-12-16: electronics on the base, "a container placeholder for the components"): a printed box
# between the EasyMech's bottom plate (top z 0.041) and its top frame (rails from 0.145), in the front half under the top plate,
# inside the lower frame's rails (x 0.165 / y +-0.110). Holds the repo dual's estimated parts (Jetson AGX Orin dev kit 110 x 110 x
# 72 + USB hub, lift stepper driver, 4 drive-motor drivers, DC-DC, fuses) + room for MCUs (a 2nd shelf over the Jetson);
# the battery stays across the rear. Vent slots on both sides (Jetson air); cables out through the open bottom / back.
EB = (0.000, 0.153, -0.120, 0.120, 0.0615, 0.143)   # open-bottom box ON the lower y rails (y 0.100..0.120, top 0.061): bottom plate = floor
x0, x1, y0, y1, z0, z1 = EB; tw = 0.002
ebox = box(x0, x1, y0, y1, z0, z1, 0.006) - box(x0 + tw, x1 - tw, y0 + tw, y1 - tw, z0 - 0.01, z1 - tw, 0.004)   # lid on top, open bottom
for k in range(8):                                     # side vents
    xs = x0 + 0.022 + k * 0.016
    ebox = ebox - box(xs, xs + 0.008, y0 - 0.01, y1 + 0.01, z0 + 0.012, z1 - 0.014, 0.003)
ebox = ebox + box(x0 + tw, 0.118, -0.102, 0.014, 0.118, 0.121)          # MCU shelf over the Jetson (z 0.121, 22 mm under the frame)
vis(base, 'electronics_box', ebox, '0.95 0.55 0.10 1')
vis(base, 'mcu_boards', box(0.010, 0.060, -0.095, -0.025, 0.121, 0.135), '0.05 0.35 0.15 1')     # e.g. 2 MCU boards (ESTIMATE)
post = box(CX - 0.060, CX - 0.020, -0.020, 0.020, EM_TOP + 0.008, Z0 + 0.10)   # 4040 post on the beam's closed (rear) face
vis(base, 'post_4040', post, DARK, coll=True)
# ONE RAISED REAR TOTE (user 2026-12-16, after the column moved forward): behind the column's foot plate, full width,
# raised like the main robot's (bottom z 0.235 over the rear-right lidar's guard 0.227; the lidars' scan plane 0.206 stays
# open), printed / ply, 5 mm walls, on 4 x 2020 posts from the top plate.
TOTE = dict(x=(-0.290, 0.050), y=(-0.290, 0.290), z0=0.235, depth=0.170, t=0.005)
x0, x1 = TOTE['x']; y0, y1 = TOTE['y']; z0, z1 = TOTE['z0'], TOTE['z0'] + TOTE['depth']; t = TOTE['t']
vis(base, 'tote', box(x0, x1, y0, y1, z0, z1, 0.015) - box(x0 + t, x1 - t, y0 + t, y1 - t, z0 + t, z1 + 0.01, 0.010), '0.20 0.45 0.80 1')
for nm, b in (('floor', (x0, x1, y0, y1, z0, z0 + t)), ('wx0', (x0, x0 + t, y0, y1, z0, z1)), ('wx1', (x1 - t, x1, y0, y1, z0, z1)),
              ('wy0', (x0, x1, y0, y0 + t, z0, z1)), ('wy1', (x0, x1, y1 - t, y1, z0, z1))):
    coll_box(base, f'tote_{nm}_c', f'{(b[0]+b[1])/2:.5f} {(b[2]+b[3])/2:.5f} {(b[4]+b[5])/2:.5f}', f'{b[1]-b[0]:.5f} {b[3]-b[2]:.5f} {b[5]-b[4]:.5f}')
for k, (px, py) in enumerate(((-0.200, 0.150), (-0.200, -0.150), (0.020, 0.150), (0.020, -0.150))):   # inside the top plate (y +-0.19), clear of the rear lidar
    vis(base, f'tote_post_{k}', box(px - 0.010, px + 0.010, py - 0.010, py + 0.010, EM_TOP, z0), ALU, coll=True)
col = link('column', 4.4, (0, 0, 0.5), (0.06, 0.08, 1.0))
for g, rgba in (('beam', ANOD), ('column_hw', ALU), ('motor', MB), ('top', ALU)):
    stl_vis(col, f'cbeam_{g}', os.path.join(CBD, g + '.stl'), rgba)
coll_box(col, 'beam_c', '0 0 0.5', '0.04 0.08 1.0')
joint('column_fixed', 'fixed', 'base_link', 'column', (CX, 0, Z0), rpy=f'0 0 {math.pi}')   # lift frame turned: plate faces +x
car = link('carriage', 0.40, (-0.015, 0, 0), (0.03, 0.125, 0.125))
stl_vis(car, 'cbeam_carriage', os.path.join(CBD, 'carriage.stl'), ANOD)
coll_box(car, 'plate_c', '-0.0245 0 0', '0.006 0.125 0.125')
joint('lift', 'prismatic', 'column', 'carriage', (0, 0, STOP + PH / 2), axis='0 0 1', lo=0.0, hi=TRAVEL, effort=2000, vel=0.10)

# ------------------------------------------------------------------ functional body (2026-12-16, user: "no need for light or
# anything, just a structure that works and can hold our components"): every joint = a real STS3215 (repo servo model) in a
# printed housing (3 mm walls) on the proximal link; the distal link is a clevis over the servo's horn + idler faces.
# Printed parts: PLA, mass = volume x RHO_PRINT (repo estimate, ~60 % effective fill; the real 4 walls / 15 % prints lighter).
sys.path.insert(0, os.path.join(REPO, 'mobile_manipulator_description', 'generator'))
import servo as _SV
SERVO = _SV.servo_solid().scale((0.001, 0.001, 0.001))      # shaft = z, horn +z (19.4 mm), idler -z (20.2), body toward -x (35.2), +x 10.2, y +-12.4
S_M, RHO, W = 0.055, 781.0, 0.003                            # servo kg, printed kg/m3, wall
CASE = 0.0187                                                # case face on each side of the shaft axis (horn / idler faces)
CH0, CH1 = 0.0225, 0.0265                                    # clevis cheek planes (axial) over the horn / idler
GEOM = {}                                                    # link -> list of (manifold, kind) kind: 'print' | 'servo' | 'part'
PARTS_KG = {}                                                # link -> extra bought-part kg (servos counted separately)
def place(shaft, body, o):
    """servo transform: shaft (horn) direction, body direction, shaft-axis origin -> 3x4 matrix"""
    sZ = np.array(shaft, float); sX = -np.array(body, float); sY = np.cross(sZ, sX)
    return np.hstack([np.stack([sX, sY, sZ], 1), np.array(o, float)[:, None]])
def servo_in(l, name, M):
    s = SERVO.transform(M); GEOM.setdefault(l.get('name'), []).append((s, 'servo'))
    vis(l, name, s, '0.10 0.10 0.11 1'); return s
def printed(l, name, man, rgba=MW, coll=True):
    GEOM.setdefault(l.get('name'), []).append((man, 'print')); vis(l, name, man, rgba, coll=coll)
def part(l, name, man, kg, rgba=ALU):
    GEOM.setdefault(l.get('name'), []).append((man, 'part')); PARTS_KG[l.get('name')] = PARTS_KG.get(l.get('name'), 0) + kg
    vis(l, name, man, rgba)
def env(M, grow=W, axial=CASE, win=True):
    """housing round a placed servo case: the servo's bounding box grown by `grow`, axially only to the case faces.
    v7 (user: "lighter build"): a window through both broad faces, 5 mm frame left round it (case screws go in the frame)"""
    c = R.cube((0.0352 + 0.0102 + 2 * grow, 0.0248 + 2 * grow, 2 * axial)).translate((-0.0352 - grow, -0.0124 - grow, -axial))
    if win: c = c - box(-0.0352 + 0.005, 0.0102 - 0.005, -0.05, 0.05, -axial + 0.005, axial - 0.005, 0.003)
    return c.transform(M)
def cheeks(axis, r, below, half, z_end):
    """clevis: two cheeks normal to `axis` ('x' | 'y') at CH0..CH1 each side: disc r round the joint + a strip down to z_end
    (link frame, joint at the origin), half = the strip's half width across"""
    out = None
    for s in (1, -1):
        disc = cyl(axis, (0, 0, 0), r, s * CH0 if s > 0 else -CH1, CH1 if s > 0 else -CH0)
        if axis == 'x': strip = box(CH0 if s > 0 else -CH1, CH1 if s > 0 else -CH0, -half, half, z_end, 0.0)
        else:           strip = box(-half, half, CH0 if s > 0 else -CH1, CH1 if s > 0 else -CH0, z_end, 0.0)
        c = disc + strip; out = c if out is None else out + c
    return out

# ------------------------------------------------------------------ torso: printed shell on the carriage plate, open front
# torso frame: x forward from the plate's front face, z = plate centre height. Holds: 2 shoulder-pitch servos with a 2:1 GT2
# belt each (20T on the servo, 40T on the output shaft, bearing boss in the side wall), the head pan servo, the servo bus
# board + USB hub. Sized to its contents (v3, user: "big enough, not too big"); the front is a framed opening (parts visible,
# a cover can clip into the frame later).
TW, SHX, SHZ, SHY = 0.085, 0.060, 0.140, 0.081        # half-width, shoulder-pitch axis x / z, shoulder flange |y| (v5: inside the wall, was 0.100)
TD, TZ0, TZ1 = 0.092, -0.030, 0.178                   # v8: 25 mm shorter (Jetson / MCUs / power on the base)                   # depth (plate face -> front), bottom, top
tor = link('torso', 1.0)
joint('torso_fixed', 'fixed', 'carriage', 'torso', (-0.0276, 0, 0), rpy=f'0 0 {math.pi}')
def rbox(x0, x1, y0, y1, z0, z1, r):                   # box rounded on every edge (hull of 8 spheres)
    return R.batch_hull([R.sphere(r, 24).translate((x, y, z)) for x in (x0 + r, x1 - r) for y in (y0 + r, y1 - r) for z in (z0 + r, z1 - r)])
WT = 0.0024                                           # torso wall (6 perimeters); v7 lighter, was 3 mm
# v10 (user: "if no battery ... we can remove that space"): the chest is full depth only above the shoulder servos; below it the
# front slopes back to 62 mm deep at the bottom (the bottom stays: the shoulder blocks bolt to the carriage plate down there)
TDB, ZSL = 0.062, 0.050                                # depth at the bottom, height where the full depth starts
RT = 0.014
def torso_solid(r):                                    # hull of spheres (radius r) on the profile's corners: r = RT outside, RT - WT inside
    pts = [(RT, TZ0 + RT), (TDB - RT, TZ0 + RT), (TD - RT, ZSL), (TD - RT, TZ1 - RT), (RT, TZ1 - RT)]
    return R.batch_hull([R.sphere(r, 24).translate((x, y, z)) for x, z in pts for y in (-TW + RT, TW - RT)])
INNER = torso_solid(RT - WT)
shell = torso_solid(RT) - INNER
win = prism(rrect(ZSL + 0.006, TZ1 - 0.016, -TW + 0.014, TW - 0.014, 0.012), TD - 0.010, TD + 0.010).transform(np.array([[0, 0, 1, 0], [0, 1, 0, 0], [1, 0, 0, 0]], float))
shell = shell - win
# v13 (user: "why did you cover the part below the servos, we need to handle the parts inside"): the sloped lower front is OPEN too,
# one opening from a 12 mm lip over the floor up into the chest window -> servo board / USB hub / DC-DC reachable from the front
LOW = prism(rrect(TZ0 + 0.012, ZSL + 0.020, -TW + 0.014, TW - 0.014, 0.010), 0.045, TD + 0.010).transform(np.array([[0, 0, 1, 0], [0, 1, 0, 0], [1, 0, 0, 0]], float))
shell = shell - LOW
for sy in (1, -1):                                     # side-wall opening round the shoulder axis (the shoulder's web turns in it)
    shell = shell - cyl('y', (SHX, 0, SHZ), 0.028, -TW - 0.01, TW + 0.01)
shell = shell - prism(rrect(0.016, TDB - 0.016, TZ0 + 0.016, SHZ - 0.045, 0.010), -TW - 0.01, TW + 0.01).transform(np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0]], float))   # side windows (v7)
shell = shell - cyl('z', (0.040, 0, 0), 0.0215, TZ1 - 0.01, TZ1 + 0.01)    # pan horn hole in the top
shell = shell - cyl('z', (0.050, 0.069, 0), 0.007, TZ0 - 0.01, TZ0 + 0.01)   # cable hole in the floor (from the drag chain)
printed(tor, 'shell', shell)
printed(tor, 'window_frame', prism(rrect(ZSL + 0.003, TZ1 - 0.013, -TW + 0.011, TW - 0.011, 0.014), TD - 0.001, TD + 0.0005).transform(
        np.array([[0, 0, 1, 0], [0, 1, 0, 0], [1, 0, 0, 0]], float)) - win - box(TD - 0.01, TD + 0.01, -TW, TW, ZSL, ZSL + 0.016), MB, coll=False)   # U frame: no bottom bar
# v5 (user: no belts to buy; shoulders close to / a little inside the torso): PRINTED spur gears 20T : 40T, module 1 (PETG),
# centre 30 mm; output shaft (10 mm, steel or printed) on 2 bearings (6800 10 x 19 x 5, or printed bushes) in 2 printed ribs
# v6 (user 2026-12-16: "how strong will printed gears be?"; has 16 x 6808 from the SCARA arm): module 1.5, 12 mm wide, centre
# 45 mm (Lewis bending at the 1.9 N m servo stall ~22 MPa, at a 200 g load held level ~12 MPa: PETG, gears printed SOLID);
# output = a printed HOLLOW hub (dia 39.9, like the SCARA joints) in 2 x 6808 (seat 52.15) in 2 printed ribs: cables pass through it
GEAR_C, M_, GW = 0.045, 0.0015, 0.012
GY = (0.058, 0.058 + GW)                               # gear faces |y|
RIBS = ((0.050, 0.057), (GY[1] + 0.002, GY[1] + 0.009)) # bearing ribs |y| (7 mm = the 6808 width)
def gear(n, c, y0, y1, phase=0.0, bore=0.005):
    rr, rt = M_ * (n / 2 - 1.25), M_ * (n / 2 + 1)
    cs = m3.CrossSection.circle(rr, 64)
    hole = m3.CrossSection.circle(bore, 32)
    for k in range(n):
        a_ = 2 * math.pi * k / n + math.radians(phase); t = m3.CrossSection.square((rt - rr + 0.0002, 1.6 * M_)).translate((rr - 0.0001, -0.8 * M_)).rotate(math.degrees(a_))
        cs = cs + t
    g = R.extrude(cs - hole, y1 - y0).translate((0, 0, y0))            # along z, then z -> y
    return g.transform(np.array([[1, 0, 0, c[0]], [0, 0, 1, 0], [0, 1, 0, c[2]]], float))
import arm_cad as AC
AC_PARTS = AC.build()
def ac_solid(solid, sy):
    s = solid.scale((0.001, 0.001, 0.001))
    return s if sy > 0 else s.transform(np.array([[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 1, 0]], float))
import cables as CAB_
CABLES = CAB_.tubes()                                  # 2026-12-17: cable runs (visual only; loops across the joints not drawn)
CABLE_RGBA = '0.10 0.10 0.12 1'
def ac_put(l, ln, sy):
    if ln in CABLES:
        vis(l, 'cables', ac_solid(CABLES[ln], sy), CABLE_RGBA)
    for (lk, nm), d in AC_PARTS.items():
        if lk != ln: continue
        s = ac_solid(d['solid'], sy)
        if d['kind'] == 'servo':
            GEOM.setdefault(l.get('name'), []).append((s, 'servo')); vis(l, SERVO_NAMES[nm], s, '0.10 0.10 0.11 1')
        elif d['kind'] == 'part':
            part(l, nm, s, d['kg'])
        else:
            gear_ = nm.startswith(('gear', 'pinion'))
            printed(l, nm, s, MB if gear_ else MW, coll=not gear_)
SERVO_NAMES = {'S2': 'roll_servo', 'S3': 'elbow_servo', 'S4': 'forearm_roll_servo', 'S5': 'wrist_pitch_servo',
               'S6': 'wrist_pan_servo', 'S7': 'gripper_servo'}
for k, sy in enumerate((1, -1)):
    # v16: the OUTPUT face (servo -Z) faces the gear (it was the socket / idler face): servo frame from arm_cad (mirrored for the right)
    Ms = place((0, sy, 0), (0, 0, -1), (SHX, sy * 0.0373, SHZ - GEAR_C))   # envelope only (symmetric along the shaft)
    vis(tor, f'cables_{k}', ac_solid(CABLES['torso'], sy), CABLE_RGBA)
    S1m = ac_solid(AC.xf(AC.SERVO, AC.frames()['S1'][1]), sy)
    GEOM.setdefault('torso', []).append((S1m, 'servo')); vis(tor, f'shoulder_servo_{k}', S1m, '0.10 0.10 0.11 1')
    # v8 (user: "a lot of parts to hold the servo"): ONE printed shoulder block per side = servo sleeve + both 6808 ribs + a back
    # plate, bolted to the carriage plate THROUGH the torso's back wall (arm loads skip the thin shell; the shell is a cover)
    sl = env(Ms); bb = sl.bounding_box()
    blk = sl + box(WT, bb[0] + 0.001, bb[1], bb[4], bb[2], bb[5])
    ys = [bb[1], bb[4]] + [sy * v for r in RIBS for v in r]
    # v9 (user: "strong enough to hold the whole arm?" - it was not: the block sat ABOVE the carriage plate, its load went into
    # the 2.4 mm shell): the back plate (6 mm) now runs DOWN over the carriage plate, 4 x M5 through the plate's own 5.2 holes
    # (y +-30 at plate z 0 / +30, y +-40 at z +-10); the ribs are solid below the bearing (6 mm ring + web down to the servo sleeve)
    yb = (sy * 0.020, sy * max(abs(v) for v in ys))
    blk = blk + box(WT, WT + 0.006, min(yb), max(yb), -0.020, TZ1 - WT - 0.001, 0.002)
    # v14 (user: "lighten the shoulder blocks ... while maintaining rigidity, strength"; FEA v13: SF >= 9 normal / 2.8 crash, most
    # material barely loaded): the solid slab servo -> back plate becomes a FRAME = 4 mm top + bottom plates + a diagonal, open
    # through y (cables pass); the back plate stops at the inner rib above the slab; ribs / webs get windows (6 mm flanges kept)
    xw0, xw1, zw0, zw1 = WT + 0.010, bb[0] - 0.003, bb[2] + 0.006, bb[5] - 0.004   # bottom plate 6 mm (crash: peak at the web's front corner)
    blk = blk - boxy(xw0, xw1, -1, 1, zw0, zw1, 0.003)
    blk = blk + R.batch_hull([box(xw0, xw0 + 0.005, bb[1], bb[4], zw0, zw0 + 0.001), box(xw1 - 0.005, xw1, bb[1], bb[4], zw1 - 0.001, zw1)])
    # (trimming the back plate above the slab doubled the side-reach sag 0.46 -> 1.0 mm: kept full)
    for by, bz in ((0.030, 0.0), (0.030, 0.030), (0.040, 0.010), (0.040, -0.010)):   # plate holes: y 30 at z 0 / 30, y 40 at z +-10
        if True:
            blk = blk - cyl('x', (0, sy * by, bz), 0.0027, -0.01, 0.03)
            part(tor, f'm5_{k}_{int(by*1000)}_{int(bz*1000)}', cyl('x', (0, sy * by, bz), 0.0045, WT + 0.006, WT + 0.010), 0.004)   # M5 head + washer (the nut is behind the carriage plate)
    gy = sorted((sy * GY[0], sy * GY[1]))
    printed(tor, f'gear20_{k}', ac_solid(AC_PARTS[('torso', 'pinion_shoulder')]['solid'], sy), MB, coll=False)
    for r0, r1 in RIBS:                                # the two bearing ribs (part of the block)
        y0, y1 = sorted((sy * r0, sy * r1))
        rib = box(WT, SHX + 0.029, y0, y1, SHZ - 0.030, TZ1 - WT - 0.001) + cyl('y', (SHX, 0, SHZ), 0.032, y0, y1)
        web = box(WT, 0.040, y0, y1, -0.020, SHZ - 0.029)   # rib continues DOWN to the bolts as a web (beside the servo)
        # (a window below the slab too: hand sag 0.35 -> 1.07 mm, bolt pull x 2.4 in the FEA: the webs carry the arm's moment to the bolts)
        # (rib / outer-web windows tried: side-reach sag 0.46 -> 0.83 mm with the slab frame: kept solid)
        if r0 < RIBS[0][1] + 0.001:                      # inner web: gusset from its front edge to the sleeve (no notch under the slab)
            web = web + R.batch_hull([box(0.034, 0.040, y0, y1, bb[2] - 0.025, bb[2] - 0.024), box(0.034, bb[0] + 0.001, y0, y1, bb[2], bb[2] + 0.003)])
        blk = blk + rib + web
        part(tor, f'bearing_6808_{k}_{int(r0*1000)}', cyl('y', (SHX, 0, SHZ), 0.026, y0, y1) - cyl('y', (SHX, 0, SHZ), 0.020, -1, 1), 0.030)
    blk = blk ^ INNER   # fits the shell's inner rounds
    # 6808 seats with a lip on each rib's OUTER side (bearings go in from the gear slot); servo sleeve open toward the centre
    seats = [cyl('y', (SHX, 0, SHZ), 0.026075, *sorted((sy * r0, sy * r1))) + cyl('y', (SHX, 0, SHZ), AC.LIP_R / 1000, *sorted((sy * (r0 - 0.003 if r0 < 0.06 else r1), sy * (r0 if r0 < 0.06 else r1 + 0.003))))
             for r0, r1 in RIBS]
    printed(tor, f'shoulder_block_{k}', blk - seats[0] - seats[1] - ac_solid(AC.shoulder_seat_cut(), sy))
Mp = place((0, 0, 1), (1, 0, 0), (0.040, 0, TZ1 - W - 0.0187 - 0.0005)); servo_in(tor, 'pan_servo', Mp)
pb = env(Mp).bounding_box()                            # pan servo holder: sleeve + hangers to the top wall (case screws from below)
printed(tor, 'pan_holder', ((env(Mp) + box(pb[3] - 0.014, pb[3], pb[1], pb[4], pb[2], TZ1 - WT + 0.001)) ^ INNER) - SERVO.transform(Mp))   # body forward (the back wall is 5 mm behind)
part(tor, 'servo_board', box(WT + 0.012, WT + 0.028, -0.035, 0.035, -0.026, 0.016), 0.030, '0.05 0.35 0.15 1')   # bus servo board (ESTIMATE size)
part(tor, 'usb_hub', box(WT + 0.012, WT + 0.024, -0.040, 0.040, 0.020, 0.045), 0.040, '0.12 0.12 0.13 1')         # USB 3 hub (ESTIMATE): Gemini 2 + servo board -> ONE USB up the lift
part(tor, 'dcdc', box(0.033, 0.055, -0.030, 0.030, -0.024, 0.026), 0.060, '0.55 0.55 0.58 1')   # step-down 24 V (base battery) -> 7.4 V servos, ~15 A (ESTIMATE 60 x 50 x 22)

# ------------------------------------------------------------------ arms (v3, user: forearm roll inside the forearm + a wrist pan,
# like the final robot): shoulder pitch, shoulder roll, elbow, FOREARM ROLL (mid forearm), wrist pitch, wrist pan, gripper
# v14 (user: "lighten ... the overall arm"): arm servo housings 2.4 mm walls (6 perimeters, like the torso), was 3; forks / spines
# narrowed with them; the upper arm's spine has a through window (cable path)
WA = 0.0024
HW = 0.0124 + WA                                       # half width of a housing across the servo (was 0.0154)
EZ = 0.085                                             # shoulder roll -> elbow (v4 shortest the housings allow; was 0.110)
FA = 0.130                                             # elbow -> wrist pitch (was 0.150)
FR = 0.084                                             # elbow -> forearm roll horn face (v16: 88 -> 84, no kinematic change)
PP = 0.062                                             # wrist pitch -> wrist pan axis
GZ = 0.062                                             # wrist pan -> gripper servo axis
def clevis_y(r=0.024, bot=-0.040):                     # fork over a servo with its shaft along y (cheeks + bridge below)
    return cheeks('y', r, 0, HW, bot) + box(-HW, HW, -CH1, CH1, bot - 0.006, bot, 0.003)
# v16 (2026-12-16 night, user: "design the arm parts for printing ... make sure it would work in real life"): the arm is now
# built from the PRINT CAD in arm_cad.py (mm, same link frames): real servo faces (outputs drive the gears / forks), leader-arm
# clamps + forks with plug room, keyed 40 T gears on hubs in 6808s, parallel twin-claw gripper (was rack + pinion on an MGN9). Left arm built, the
# right arm is its mirror image. FR 88 -> 84 mm (roll joint along its own axis: no kinematic change).
def rpy_str(Rm):
    """URDF rpy (fixed x-y-z) of a rotation matrix"""
    p_ = math.asin(max(-1.0, min(1.0, -Rm[2, 0])))
    r_ = math.atan2(Rm[2, 1], Rm[2, 2]); y_ = math.atan2(Rm[1, 0], Rm[0, 0])
    return f'{r_:.6f} {p_:.6f} {y_:.6f}'
def arm(side, sy):
    p = side + '_'
    # J1 shoulder pitch (axis y; - = forward / up), 2:1 gears in the torso (20 T on the servo output, 40 T on the hub): 3.8 N m, 2.35 rad/s
    l1 = link(p + 'shoulder', 0.1)
    # v16: -145..25 (was -150..30): with the 2:1 gear the servo turns 2 x the joint, and the STS3215 position range is ONE turn
    # (360 deg, single-turn mode): 170 deg of joint = 340 deg of servo leaves ~10 deg at each end
    joint(p + 'shoulder_pitch', 'revolute', 'torso', p + 'shoulder', (SHX, sy * SHY, SHZ), axis='0 1 0', lo=D(-145), hi=D(25), effort=3.8, vel=2.35)
    ac_put(l1, 'shoulder', sy)
    # J2 shoulder roll (axis x)
    l2 = link(p + 'upper_arm', 0.2)
    # v17: geared 2:1 like the pitch / elbow (only C001 7.4 V servos: direct, the roll needed up to 107 % of stall), axis 7 mm further out
    joint(p + 'shoulder_roll', 'revolute', p + 'shoulder', p + 'upper_arm', (0, sy * AC.ROLL[1] / 1000, AC.ROLL[2] / 1000), axis='1 0 0',
          lo=D(-AC.ROLL_LIM_IN) if sy > 0 else D(-100), hi=D(100) if sy > 0 else D(AC.ROLL_LIM_IN), effort=3.8, vel=2.35)
    # 2026-12-17: the parts allow -20 inward (frame corner trimmed, sector extended); the limit is -5 (user): at -5 nothing touches
    # the torso in any pose (hanging down, the forearm meets it from ~-10). Centre picks: slide the base sideways
    ac_put(l2, 'upper_arm', sy)
    # J3 elbow (axis y), geared 2:1 like the shoulder: 3.8 N m, 2.35 rad/s
    l3 = link(p + 'forearm', 0.15)
    # v17: -110 (was -115): folded further, the forearm reaches the roll frame's bearing plate
    joint(p + 'elbow_pitch', 'revolute', p + 'upper_arm', p + 'forearm', (0, 0, -EZ), axis='0 1 0', lo=D(-110), hi=D(0), effort=3.8, vel=2.35)
    ac_put(l3, 'forearm', sy)
    # J4 forearm roll (axis z)
    l4 = link(p + 'forearm_lower', 0.12)
    joint(p + 'forearm_roll', 'revolute', p + 'forearm', p + 'forearm_lower', (0, 0, -FR), axis='0 0 1', lo=D(-120), hi=D(120))
    ac_put(l4, 'forearm_lower', sy)
    WZ = -(FA - FR)
    # J5 wrist pitch (axis y)
    l5 = link(p + 'wrist', 0.1)
    joint(p + 'wrist_pitch', 'revolute', p + 'forearm_lower', p + 'wrist', (0, 0, WZ), axis='0 1 0', lo=D(-100), hi=D(100))
    ac_put(l5, 'wrist', sy)
    # J6 wrist pan (axis x)
    l6 = link(p + 'hand', 0.1)
    joint(p + 'wrist_pan', 'revolute', p + 'wrist', p + 'hand', (0, 0, -PP), axis='1 0 0', lo=D(-90) if sy > 0 else D(-55), hi=D(55) if sy > 0 else D(90))
    ac_put(l6, 'hand', sy)
    # gripper (2026-12-17): parallel twin claw = 2 parallelograms (crank + rocker + finger) whose cranks mesh. No mimic (ground
    # rule): 6 revolute joints, ALL commanded with the same value q (rad, 0 = closed .. JAW_MAX = open; the axes carry the signs).
    # The rocker joints only carry the rocker (no closed loop in the articulation): their targets keep it on the finger pin.
    for ch, par, O, sg in AC.grip_joints():
        lf = link(p + ch, 0.010)
        xyz = (O[0, 3] / 1000, sy * O[1, 3] / 1000, O[2, 3] / 1000)
        roll = sy * math.atan2(O[2, 1], O[1, 1])
        joint(p + ch, 'revolute', p + par, p + ch, xyz, rpy=f'{roll:.6f} 0 0', axis=f'{sy * sg} 0 0', lo=0.0, hi=D(AC.JAW_MAX),
              effort=1.9, vel=4.7)
        ac_put(lf, ch, sy)
    tcp = link(p + 'tcp', 0.001, size=(0.01, 0.01, 0.01))
    joint(p + 'tcp_fixed', 'fixed', p + 'hand', p + 'tcp', (0, 0, AC.TCP_Z / 1000))      # 15 mm above the Fin Ray tips
    # wrist camera (arm_cad.cam_frame: x = optical axis, z = image up) + its ROS optical frame (z forward, x right, y down)
    C = AC.cam_frame(); Mi = np.diag([1.0, sy, 1.0]); Rc = Mi @ C[:3, :3] @ Mi
    cam = link(p + 'wrist_camera', 0.001, size=(0.01, 0.01, 0.01))
    joint(p + 'wrist_camera_fixed', 'fixed', p + 'hand', p + 'wrist_camera', (C[0, 3] / 1000, sy * C[1, 3] / 1000, C[2, 3] / 1000), rpy=rpy_str(Rc))
    opt = link(p + 'wrist_camera_optical', 0.001, size=(0.01, 0.01, 0.01))
    joint(p + 'wrist_camera_optical_fixed', 'fixed', p + 'wrist_camera', p + 'wrist_camera_optical', (0, 0, 0), rpy=f'{-math.pi / 2:.6f} 0 {-math.pi / 2:.6f}')
arm('left', 1); arm('right', -1)

# ------------------------------------------------------------------ head: ORBBEC GEMINI 2 (the one bought; model from the repo's
# scene_cam.py, Orbbec drawing: 89.5 x 25 x 30, 97 g, 2 x M3 on the back 45 mm apart) on pan (torso top) + tilt
import scene_cam as _SC
GEM = _SC.gemini2_model().scale((0.001, 0.001, 0.001))      # camera frame: x forward (lenses), body x -0.0151..0.0151
PANX, TZ = 0.040, 0.045                                      # pan axis x (torso centre 0.046), pan horn face -> tilt axis
# v4 (user: "closer to the centre of the torso, as back as possible while still able to see down"): the tilt axis runs through
# the camera's centre, the tilt servo beside the camera's +y end (body back), one-sided cradle on its horn; the torso front edge
# hides only rays steeper than ~55 deg down; tilt -20 (up) .. +60 (down)
nk = link('neck', 0.05)
# head servos: STS3215 C046 (pan) / C044 (tilt), the low-gear versions (~0.8 / ~1.0 N m estimated from the gear ratios); the
# 14 C001 all go to the arms
joint('head_pan', 'revolute', 'torso', 'neck', (PANX, 0, TZ1), axis='0 0 1', lo=D(-90), hi=D(90), effort=0.8, vel=4.7)
YH = 0.0447 + 0.0053                                         # tilt horn face (y): camera end 44.7 + cradle cheek 4 + 1.3 gap
MT = place((0, -1, 0), (-1, 0, 0), (0, YH + 0.0194, TZ))     # shaft along -y (horn toward the camera), body back
servo_in(nk, 'tilt_servo', MT)
neck = cyl('z', (0, 0, 0), 0.020, -0.0028, 0.006) + box(-0.015, 0.015, -0.012, YH + 0.040, 0.002, 0.006, 0.003) + \
       box(-0.0352 - W, 0.0102 + W, YH + 0.0007, YH + 0.0387, 0.002, TZ - 0.012, 0.003) + env(MT)
printed(nk, 'tilt_bracket', neck - SERVO.transform(MT))
hd = link('head', 0.1)
joint('head_tilt', 'revolute', 'neck', 'head', (0, 0, TZ), axis='0 1 0', lo=D(-20), hi=D(60), effort=1.0, vel=4.7)
CAMX = 0.0
cradle = box(-0.0151 - 0.004, -0.0151, -0.035, YH, -0.010, 0.010, 0.002) + cyl('y', (0, 0, 0), 0.014, YH - 0.004, YH) + \
         box(-0.0191, 0.0, YH - 0.004, YH, -0.008, 0.008)
cradle = cradle - cyl('x', (0, 0.0225, 0), 0.0017, -0.03, 0.0) - cyl('x', (0, -0.0225, 0), 0.0017, -0.03, 0.0)
printed(hd, 'camera_cradle', cradle, MB)
GEOM.setdefault('head', []).append((GEM.translate((CAMX, 0, 0)), 'part')); PARTS_KG['head'] = PARTS_KG.get('head', 0) + 0.097
vis(hd, 'gemini2', GEM.translate((CAMX, 0, 0)), '0.08 0.08 0.09 1', coll=True)
cam = link('head_camera', 0.001, size=(0.01, 0.01, 0.01))
joint('head_camera_fixed', 'fixed', 'head', 'head_camera', (CAMX + 0.0151, 0.011, 0))   # colour lens (Orbbec: +11 mm)

# ------------------------------------------------------------------ POWER + USB UP THE LIFT (user 2026-12-16: "route power from the base")
# 24 V (the base battery) + one USB (Jetson <-> torso hub) in a 15 x 30 mm drag chain hanging in a U loop BESIDE the column (+y side,
# y 0.045..0.075, behind the carriage, clear of the beam / post / wheels and 14 mm from the left arm's inner face y 0.0895):
#   fixed run (x 0.103) clamped to the beam's back face at z CH_FIX, moving run (x 0.139) on a bracket under the torso's back,
#   loop at (CH_FIX + z_moving - CH_L) / 2: 0.232 at lift 0 (bottom 0.207, over the foot plate) .. 0.668 at the top (under CH_FIX).
# A URDF is rigid: the loop is drawn for CHAIN_LIFT (= the viewer's lift); at other lifts the drawing doesn't follow.
CH_FIX, CH_L, CH_R, CH_H, CH_Y = 0.700, 0.600, 0.018, 0.015, (0.045, 0.075)
CHAIN_LIFT = float(os.environ.get('MINI_CHAIN_LIFT', '0.35'))
ZT0 = Z0 + STOP + PH / 2                               # torso origin z at lift 0 (torso axes = base axes, x origin CX + 0.0276)
XT = CX + 0.0276
XF, XM = 0.103, 0.139                                  # fixed / moving run centre x (base)
def drag_chain(lift):
    zm = ZT0 + lift                                    # moving end = torso z 0
    zl = (CH_FIX + zm - CH_L) / 2
    y0, y1 = CH_Y
    runs = box(XF - CH_H / 2, XF + CH_H / 2, y0, y1, zl, CH_FIX) + box(XM - CH_H / 2, XM + CH_H / 2, y0, y1, zl, zm)
    ring = m3.CrossSection.circle(CH_R + CH_H / 2, 48) - m3.CrossSection.circle(CH_R - CH_H / 2, 48)
    ring = ring ^ m3.CrossSection.square((1, 1)).translate((-0.5, -1.0))          # lower half
    bend = R.extrude(ring, y1 - y0).transform(np.array([[1, 0, 0, (XF + XM) / 2], [0, 0, 1, y0], [0, 1, 0, zl]], float))
    return runs + bend, zl
chain, zl = drag_chain(CHAIN_LIFT)
vis(base, 'drag_chain', chain, '0.12 0.12 0.13 1')
vis(base, 'chain_fixed_bracket', box(XF - CH_H / 2, XF + CH_H / 2, 0.020, CH_Y[0], CH_FIX - 0.010, CH_FIX + 0.005) +
    box(XF - CH_H / 2, CX - 0.020, 0.020, 0.040, CH_FIX - 0.010, CH_FIX + 0.005), MW)          # to the beam's back face (T-nuts)
def cable(pts, r=0.0045):
    out = None
    for a, b in zip(pts, pts[1:]):
        a, b = np.array(a, float), np.array(b, float); d = b - a; L_ = np.linalg.norm(d)
        z = d / L_; x = np.cross(z, [0, 0, 1] if abs(z[2]) < 0.9 else [1, 0, 0]); x /= np.linalg.norm(x); y = np.cross(z, x)
        seg = R.cylinder(L_, r, r, 16).transform(np.hstack([np.stack([x, y, z], 1), a[:, None]])) + R.sphere(r, 12).translate(tuple(b))
        out = seg if out is None else out + seg
    return out
# base side: out of the fixed end, down between the post (|y| <= 0.02) and the chain, round the foot plate, into the box (top plate hole)
vis(base, 'cable_to_base', cable([(XF, 0.060, CH_FIX), (XF, 0.060, CH_FIX + 0.012), (0.090, 0.032, CH_FIX + 0.012), (0.090, 0.032, 0.195),
                                   (0.090, 0.078, 0.195), (0.090, 0.078, EB[5] - 0.004)]), '0.05 0.05 0.05 1')   # clipped to the post's back; outside the foot plate (y 0.07)
# torso side: bracket from the torso's back (beside the carriage plate, |y| > 0.0625) to the moving run; cable under the torso, in through its floor
xm_t = XM - XT
printed(tor, 'chain_bracket', box(xm_t - CH_H / 2, xm_t + CH_H / 2, CH_Y[0], CH_Y[1], -0.006, 0.0) + box(xm_t - CH_H / 2, 0.001, 0.064, 0.075, -0.006, 0.006, 0.002))
vis(tor, 'cable_in', cable([(xm_t, 0.060, 0.0), (xm_t, 0.069, -0.010), (xm_t, 0.069, TZ0 - 0.007), (0.050, 0.069, TZ0 - 0.007), (0.050, 0.069, -0.015),
                            (0.050, 0.035, -0.015), (0.044, 0.030, -0.015)]), '0.05 0.05 0.05 1')

# ------------------------------------------------------------------ masses from the geometry
def mprops(man):
    mm = man.to_mesh(); v = np.asarray(mm.vert_properties)[:, :3].astype(float); t = np.asarray(mm.tri_verts)
    a, b, c = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]; vol6 = np.einsum('ij,ij->i', a, np.cross(b, c))
    V = vol6.sum() / 6; com = ((a + b + c) * vol6[:, None]).sum(0) / (4 * vol6.sum()) if V > 1e-12 else np.zeros(3)
    return V, com
for ln, items in GEOM.items():
    ms, cs = [], []
    for man, kind in items:
        V, c = mprops(man)
        m_ = S_M if kind == 'servo' else (V * RHO if kind == 'print' else 0.0); ms.append(m_); cs.append(c)
    extra = PARTS_KG.get(ln, 0.0); parts = [(man, k) for man, k in items if k == 'part']
    for man, _ in parts:
        V, c = mprops(man); ms.append(extra * V / max(1e-12, sum(mprops(x)[0] for x, _ in parts))); cs.append(c)
    M_ = sum(ms); C_ = sum(m * c for m, c in zip(ms, cs)) / M_
    lo_, hi_ = np.min([man.bounding_box()[:3] for man, _ in items], 0), np.max([man.bounding_box()[3:] for man, _ in items], 0)
    a, b, c = hi_ - lo_
    l = LINKS[ln]; i = l.find('inertial')
    i.find('origin').set('xyz', ' '.join(f'{v:.5f}' for v in C_)); i.find('mass').set('value', f'{M_:.4f}')
    k = i.find('inertia'); k.set('ixx', f'{M_ * (b*b + c*c) / 20:.3e}'); k.set('iyy', f'{M_ * (a*a + c*c) / 20:.3e}'); k.set('izz', f'{M_ * (a*a + b*b) / 20:.3e}')

ET.indent(robot)
out = os.path.join(HERE, 'mini.urdf'); ET.ElementTree(robot).write(out)
# summary
J = [j for j in robot.findall('joint') if j.get('type') != 'fixed']
mass = sum(float(l.find('inertial/mass').get('value')) for l in robot.findall('link') if l.find('inertial') is not None)
print(out, len(robot.findall('link')), 'links', len(J), 'moving joints', f'{mass:.2f} kg (estimates)')
