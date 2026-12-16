"""Combined URDF (experiment, not part of the project): our EasyMech base + tote (column / arm / camera removed) with
MABEL's lift_base subtree (lift, torso, arms, ORCA hands, head) on the top plate at (MX, 0, 0.176), facing +x."""
import os, sys, re, copy, xml.etree.ElementTree as ET
# RECORD of how final.urdf was made (frozen 2026-12-16). Re-running needs two inputs that are NOT in this repo:
#   FINAL_OURS: the EasyMech mono URDF of 2026-12-16 before the raised tote (layout prototype_mono_easymech; git 24b81d4^ era)
#   FINAL_MABEL: open_mabel's ros/src/mabel_description (https://github.com/robotmabel/open_mabel, commit ddaf996)
# Usage: FINAL_OURS=... FINAL_MABEL=... python build_urdf.py out.urdf   (writes body_meshes / mabel_meshes / gripper_meshes beside it)
OURS = os.environ['FINAL_OURS']
MD = os.environ['FINAL_MABEL'].rstrip('/')
MX = float(os.environ.get('MX', '0.17'))
MZ = 0.176 + 0.031          # v2: lift_base mesh bottom (0.137 at z0 0.176) raised onto the deck top 0.168
DECK = 0.168                # EasyMech top-plate surface
OUT = 0.312                 # v5 outline 624 x 624: wheels + rollers reach +-0.292; skirt >= 11 mm from them (corners closest)
TOTE_X = (-OUT, 0.015)      # v2 full-width tote: from the deck's rear edge to 10 mm behind MABEL's lift base (x 0.025)
TOTE_Y = (-OUT, OUT)
TOTE_TOP, WALL = 0.368, 0.006
NOTCH = (-0.214, -0.129)    # tote corner cut around the rear-right lidar + guard (r 46 at (-0.275, -0.19)) + 15 mm
DROP = ('column', 'top_beam', 'estop', 'carriage', 'scene_', 'left_', 'tote')
out = sys.argv[1]

o = ET.parse(OURS).getroot(); m = ET.parse(MD + '/urdf/mabel_full.urdf').getroot()
udir = os.path.dirname(OURS)
def subtree(root, start):
    kids = {}
    for j in root.findall('joint'): kids.setdefault(j.find('parent').get('link'), []).append(j.find('child').get('link'))
    s, st = set(), [start]
    while st:
        l = st.pop(); s.add(l); st += kids.get(l, [])
    return s
# ours: drop links by prefix + everything under them
drop = set()
for l in o.findall('link'):
    if l.get('name').startswith(DROP): drop |= subtree(o, l.get('name'))
for e in list(o):
    if e.tag == 'link' and e.get('name') in drop: o.remove(e)
    if e.tag == 'joint' and e.find('child').get('link') in drop: o.remove(e)
# v2: electronics box + C-Beam foot plate overlap MABEL's lift base -> removed (MABEL brings its own electronics)
GONE = {('0.137 0.185 0.085', '0.2035 0.0475 0.2105'), ('0.053 0.045 0.085', '0.1615 0.1625 0.2105'),
        ('0.14 0.14 0.008', '0.205 -0.12 0.172')}
for l in o.findall('link'):
    for g in list(l.findall('visual')) + list(l.findall('collision')):
        b = g.find('geometry/box')
        if b is not None and (b.get('size'), g.find('origin').get('xyz')) in GONE: l.remove(g)
def box_link(name, boxes, mass, rgba):
    l = ET.SubElement(o, 'link', name=name)
    ET.SubElement(ET.SubElement(l, 'material', name=name + '_mat'), 'color', rgba=rgba)
    for k, (lo, hi) in enumerate(boxes):
        size = ' '.join(f'{b - a:.4f}' for a, b in zip(lo, hi)); c = ' '.join(f'{(a + b) / 2:.4f}' for a, b in zip(lo, hi))
        for tag in ('visual', 'collision'):
            e = ET.SubElement(l, tag, name=f'{name}_{k}'); ET.SubElement(e, 'origin', xyz=c, rpy='0 0 0')
            ET.SubElement(ET.SubElement(e, 'geometry'), 'box', size=size)
            if tag == 'visual': ET.SubElement(e, 'material', name=name + '_mat')
    i = ET.SubElement(l, 'inertial'); ET.SubElement(i, 'mass', value=str(mass))
    lo = [min(b[0][d] for b in boxes) for d in range(3)]; hi = [max(b[1][d] for b in boxes) for d in range(3)]
    ET.SubElement(i, 'origin', xyz=' '.join(f'{(a + b) / 2:.4f}' for a, b in zip(lo, hi)), rpy='0 0 0')
    ET.SubElement(i, 'inertia', ixx='0.01', iyy='0.01', izz='0.01', ixy='0', ixz='0', iyz='0')
    j = ET.SubElement(o, 'joint', name=name + '_fixed', type='fixed')
    ET.SubElement(j, 'parent', link='base_link'); ET.SubElement(j, 'child', link=name)
    ET.SubElement(j, 'origin', xyz='0 0 0', rpy='0 0 0')
# ---- v3: product-like body. Outline 592 x 592 (OUT 0.296). Height bands:
#   skirt   z 0.045..0.168  covers wheels + frame (38 mm ground clearance under it)
#   SLOT    z 0.168..0.235  open lidar band; lidars sit at the two diagonal corners, flush with the outline, so their
#                           ~270 deg never cross the body; only an inset dark core (support + storage) inside it
#   body    z 0.235..       full-width tote (rear) + front hood around MABEL's lift (electronics go here)
SLOT_TOP = 0.235
# ---- v4: rounded outline corners (R = lidar guard radius, so each corner lidar sits concentric with its corner) + colours
import numpy as np, manifold3d as m3, struct, math
R = 0.046
COL = dict(skirt='0.07 0.07 0.08 1', accent='0.00 0.62 0.66 1', deck='0.07 0.07 0.08 1', core='0.04 0.04 0.05 1',   # v13: matte black base, white top
           body='0.90 0.90 0.89 1', tote='0.90 0.90 0.89 1')
mesh_dir = os.path.join(os.path.dirname(os.path.abspath(out)), 'body_meshes'); os.makedirs(mesh_dir, exist_ok=True)
def rrect(x0, x1, y0, y1, r, n=20):
    """rounded rectangle polygon; r = radii at corners (x0y0, x1y0, x1y1, x0y1)"""
    pts = []
    for (cx, cy, rr, a0) in ((x0, y0, r[0], 180), (x1, y0, r[1], 270), (x1, y1, r[2], 0), (x0, y1, r[3], 90)):
        sx = 1 if cx == x0 else -1; sy = 1 if cy == y0 else -1
        if rr <= 0: pts.append((cx, cy)); continue
        ox, oy = cx + sx * rr, cy + sy * rr
        for k in range(n + 1):
            t = math.radians(a0 + 90 * k / n); pts.append((ox + rr * math.cos(t), oy + rr * math.sin(t)))
    return m3.CrossSection([pts])
def prism(cs, z0, z1): return m3.Manifold.extrude(cs, z1 - z0).translate((0, 0, z0))
def write_stl(man, path):
    mm = man.to_mesh(); v = np.asarray(mm.vert_properties)[:, :3]; t = np.asarray(mm.tri_verts)
    with open(path, 'wb') as f:
        f.write(b'\0' * 80); f.write(struct.pack('<I', len(t)))
        for tri in t:
            p = v[tri]; nrm = np.cross(p[1] - p[0], p[2] - p[0]); nrm = nrm / (np.linalg.norm(nrm) or 1)
            f.write(struct.pack('<12fH', *nrm, *p.ravel(), 0))
def mesh_link(name, man, boxes, mass, rgba):
    path = os.path.join(mesh_dir, name + '.stl'); write_stl(man, path)
    l = ET.SubElement(o, 'link', name=name)
    ET.SubElement(ET.SubElement(l, 'material', name=name + '_mat'), 'color', rgba=rgba)
    v = ET.SubElement(l, 'visual', name=name + '_vis'); ET.SubElement(v, 'origin', xyz='0 0 0', rpy='0 0 0')
    ET.SubElement(ET.SubElement(v, 'geometry'), 'mesh', filename=path); ET.SubElement(v, 'material', name=name + '_mat')
    for k, (lo, hi) in enumerate(boxes):
        e = ET.SubElement(l, 'collision', name=f'{name}_c{k}')
        ET.SubElement(e, 'origin', xyz=' '.join(f'{(p + q) / 2:.4f}' for p, q in zip(lo, hi)), rpy='0 0 0')
        ET.SubElement(ET.SubElement(e, 'geometry'), 'box', size=' '.join(f'{q - p:.4f}' for p, q in zip(lo, hi)))
    bb = man.bounding_box(); i = ET.SubElement(l, 'inertial'); ET.SubElement(i, 'mass', value=str(mass))
    ET.SubElement(i, 'origin', xyz=' '.join(f'{(bb[d] + bb[d + 3]) / 2:.4f}' for d in range(3)), rpy='0 0 0')
    ET.SubElement(i, 'inertia', ixx='0.01', iyy='0.01', izz='0.01', ixy='0', ixz='0', iyz='0')
    j = ET.SubElement(o, 'joint', name=name + '_fixed', type='fixed')
    ET.SubElement(j, 'parent', link='base_link'); ET.SubElement(j, 'child', link=name); ET.SubElement(j, 'origin', xyz='0 0 0', rpy='0 0 0')
R4 = (R, R, R, R); S, ACC = 0.004, 0.010
outline = rrect(-OUT, OUT, -OUT, OUT, R4); inner = rrect(-OUT + S, OUT - S, -OUT + S, OUT - S, tuple(R - S for _ in R4))
plate = m3.CrossSection.square((0.548, 0.38), center=True)
mesh_link('deck_ext', prism(outline - plate, DECK - 0.003, DECK), [((-OUT, 0.19, DECK - 0.003), (OUT, OUT, DECK)),
          ((-OUT, -OUT, DECK - 0.003), (OUT, -0.19, DECK))], 1.0, COL['deck'])
# wheel windows in the side panels (wheel centres x +-0.215, axle z 0.076): arch r 0.070, open at the bottom
WIN_R, AXLE = 0.070, 0.076
cut = None
for cx in (0.215, -0.215):
    for sy in (1, -1):
        yc = sy * (OUT - S / 2)
        c = (m3.Manifold.cylinder(0.03, WIN_R, WIN_R, 48).translate((0, 0, -0.015)).rotate((90, 0, 0)).translate((cx, yc, AXLE))
             + m3.Manifold.cube((2 * WIN_R, 0.03, AXLE + 0.01)).translate((cx - WIN_R, yc - 0.015, -0.01)))
        cut = c if cut is None else cut + c
mesh_link('skirt', prism(outline - inner, 0.045, DECK - ACC) - cut, [((-OUT, OUT - S, 0.045), (OUT, OUT, DECK)),
          ((-OUT, -OUT, 0.045), (OUT, -OUT + S, DECK)), ((OUT - S, -OUT, 0.045), (OUT, OUT, DECK)),
          ((-OUT, -OUT, 0.045), (-OUT + S, OUT, DECK))], 2.0, COL['skirt'])
mesh_link('accent', prism(outline - inner, DECK - ACC, DECK), [], 0.2, COL['accent'])
C, LB = 0.21, (0.020, 0.075)
core = prism(rrect(-C, C, -C, C, (0.02,) * 4), DECK, SLOT_TOP) - prism(m3.CrossSection.square((0.2, 2 * LB[1])).translate((LB[0], -LB[1])), DECK - 0.01, SLOT_TOP + 0.01)
mesh_link('slot_core', core, [((-C, -C, DECK), (LB[0], C, SLOT_TOP)), ((LB[0], LB[1], DECK), (C, C, SLOT_TOP)),
          ((LB[0], -C, DECK), (C, -LB[1], SLOT_TOP))], 1.5, COL['core'])
X1, b, W_ = 0.015, SLOT_TOP, WALL; TT = SLOT_TOP + 0.200
tote = prism(rrect(-OUT, X1, -OUT, OUT, (R, 0, 0, R)), b, TT) - prism(rrect(-OUT + W_, X1 - W_, -OUT + W_, OUT - W_, (R - W_, 0, 0, R - W_)), b + W_, TT + 0.01)
mesh_link('tote', tote, [((-OUT, -OUT, b), (X1, OUT, b + W_)), ((X1 - W_, -OUT, b), (X1, OUT, TT)), ((-OUT, -OUT, b), (-OUT + W_, OUT, TT)),
          ((-OUT, OUT - W_, b), (X1, OUT, TT)), ((-OUT, -OUT, b), (X1, -OUT + W_, TT))], 2.5, COL['tote'])
HT, H = 0.300, (0.015, 0.220, 0.075)
hood = prism(rrect(H[0], OUT, -OUT, OUT, (0, R, R, 0)), b, HT) - prism(m3.CrossSection.square((H[1], 2 * H[2])).translate((0.0, -H[2])), b - 0.01, HT + 0.01)
mesh_link('hood', hood, [((H[1], -OUT, b), (OUT, OUT, HT)), ((H[0], H[2], b), (H[1], OUT, HT)), ((H[0], -OUT, b), (H[1], -H[2], HT))], 1.5, COL['body'])
# lidars concentric with the rounded corners: centre (OUT - R): guard flush with the outline, rays along both sides in the slot
for j in o.findall('joint'):
    c = j.find('child').get('link'); org = j.find('origin')
    if c == 'lidar_front_left': org.set('xyz', f'{OUT - R} {OUT - R} 0.176')
    if c == 'lidar_rear_right': org.set('xyz', f'{-(OUT - R)} {-(OUT - R)} 0.176')
for mesh in o.iter('mesh'):
    f = mesh.get('filename')
    if not os.path.isabs(f): mesh.set('filename', os.path.normpath(os.path.join(udir, f)))
names = {l.get('name') for l in o.findall('link')} | {j.get('name') for j in o.findall('joint')}
# MABEL: lift_base subtree, prefixed materials
keep = subtree(m, 'lift_base')
clash = [n for n in keep if n in names]
assert not clash, clash
for e in m:
    if e.tag == 'material': e.set('name', 'mabel_' + e.get('name')); o.append(e)
for e in m:
    if e.tag == 'link' and e.get('name') in keep:
        for mt in e.iter('material'): mt.set('name', 'mabel_' + mt.get('name'))
        for mesh in e.iter('mesh'): mesh.set('filename', mesh.get('filename').replace('package://mabel_description', MD))
        o.append(e)
    if e.tag == 'joint' and e.find('child').get('link') in keep and e.find('child').get('link') != 'lift_base':
        assert e.get('name') not in names, e.get('name'); o.append(e)
j = ET.SubElement(o, 'joint', name='mabel_mount', type='fixed')
ET.SubElement(j, 'parent', link='base_link'); ET.SubElement(j, 'child', link='lift_base')
ET.SubElement(j, 'origin', xyz=f'{MX} 0 {MZ}', rpy='0 0 0')
# USD prim names: no leading digit, only [A-Za-z0-9_]; also unique per link
for l in o.findall('link'):
    seen = set()
    for g in list(l.findall('visual')) + list(l.findall('collision')):
        nm = g.get('name')
        if nm is None: continue
        nm = re.sub(r'[^A-Za-z0-9_]', '_', nm)
        if nm[0].isdigit(): nm = 'm' + nm
        while nm in seen: nm += '_'
        seen.add(nm); g.set('name', nm)
bad = [x.get('name') for x in o if x.tag in ('link', 'joint') and not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', x.get('name'))]
assert not bad, bad
# the importer names mesh prims after the file stem: copy badly named files under a safe name
import shutil
mdir = os.path.join(os.path.dirname(os.path.abspath(out)), 'mabel_meshes'); os.makedirs(mdir, exist_ok=True)
for mesh in o.iter('mesh'):
    f = mesh.get('filename'); stem, ext = os.path.splitext(os.path.basename(f))
    if re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', stem): continue
    # include the folder: left / right arm parts share file names (arms/left/2_shoulder.stl vs arms/right/2_shoulder.stl)
    rel = os.path.relpath(os.path.splitext(f)[0], MD + '/meshes') if f.startswith(MD) else stem
    safe = 'm_' + re.sub(r'[^A-Za-z0-9_]', '_', rel)
    dst = os.path.join(mdir, safe + ext)
    if not os.path.exists(dst): shutil.copy(f, dst)
    mesh.set('filename', dst)
# ================= v6: lighter upper body =================
# torso pitch removed -> torso YAW (turn left / right) on top of the column; MABEL's solid torso + pitch actuator mount
# replaced by an aluminium frame; arms 6 DOF (joint 3 = upper-arm rotation locked); ORCA hands -> parallel grippers;
# neck + head -> small cylinder head (Atlas-like). Masses of the new parts are ESTIMATES.
import numpy as np
LK = {l.get('name'): l for l in o.findall('link')}
JT = {j.get('name'): j for j in o.findall('joint')}
def sub_o(start):
    kids = {}
    for j in o.findall('joint'): kids.setdefault(j.find('parent').get('link'), []).append(j.find('child').get('link'))
    out, st = [], [start]
    while st:
        l = st.pop(); out.append(l); st += kids.get(l, [])
    return out
def remove_links(names):
    names = set(names)
    for e in list(o):
        if e.tag == 'link' and e.get('name') in names: o.remove(e)
        if e.tag == 'joint' and e.find('child').get('link') in names: o.remove(e)
def strip_visuals(l, mass=0.01):
    for g in list(LK[l].findall('visual')) + list(LK[l].findall('collision')): LK[l].remove(g)
    LK[l].find('inertial/mass').set('value', str(mass))
# hands + head out
remove_links(sub_o('left_tower') + sub_o('right_tower') + sub_o('head_mount'))
# torso pitch: fixed; MABEL torso block + its column-to-body mount: no geometry (the frame below replaces them)
JT['torso'].set('type', 'fixed'); [JT['torso'].remove(x) for x in list(JT['torso']) if x.tag in ('axis', 'limit', 'dynamics')]
strip_visuals('torso'); strip_visuals('body_mount')
# arms: 6 DOF (joint 3 locked)
for side in ('left', 'right'):
    j = JT[f'{side}_arm_3']; j.set('type', 'fixed'); [j.remove(x) for x in list(j) if x.tag in ('axis', 'limit', 'dynamics')]
# torso yaw joint on the column top (lift_top mesh top = 0.495 above its origin)
COL_TOP, YAW_H = 0.495, 0.050
l = ET.SubElement(o, 'link', name='torso_frame')
JT['body_mount_fixed'].find('parent').set('link', 'torso_frame')
JT['body_mount_fixed'].find('origin').set('xyz', f'0 -0.043 {0.560 - COL_TOP:.3f}')
j = ET.SubElement(o, 'joint', name='torso_yaw', type='revolute')
ET.SubElement(j, 'parent', link='lift_top'); ET.SubElement(j, 'child', link='torso_frame')
ET.SubElement(j, 'origin', xyz=f'0 0 {COL_TOP}', rpy='0 0 0'); ET.SubElement(j, 'axis', xyz='0 0 1')
ET.SubElement(j, 'limit', lower=str(-math.pi), upper=str(math.pi), effort='60', velocity='2')
# frame geometry in torso_frame coords (origin = yaw axis at the column top; world z 1.043 at mid lift)
def vbox(link, nm, lo, hi, rgba, coll=True):
    c = ' '.join(f'{(a + b) / 2:.4f}' for a, b in zip(lo, hi)); sz = ' '.join(f'{b - a:.4f}' for a, b in zip(lo, hi))
    for tag in (('visual', 'collision') if coll else ('visual',)):
        e = ET.SubElement(link, tag, name=nm if tag == 'visual' else nm + '_c'); ET.SubElement(e, 'origin', xyz=c, rpy='0 0 0')
        ET.SubElement(ET.SubElement(e, 'geometry'), 'box', size=sz)
        if tag == 'visual': ET.SubElement(ET.SubElement(e, 'material', name=nm + '_m'), 'color', rgba=rgba)
def vcyl(link, nm, xyz, rpy, r, h, rgba, coll=True):
    for tag in (('visual', 'collision') if coll else ('visual',)):
        e = ET.SubElement(link, tag, name=nm if tag == 'visual' else nm + '_c'); ET.SubElement(e, 'origin', xyz=xyz, rpy=rpy)
        ET.SubElement(ET.SubElement(e, 'geometry'), 'cylinder', radius=str(r), length=str(h))
        if tag == 'visual': ET.SubElement(ET.SubElement(e, 'material', name=nm + '_m'), 'color', rgba=rgba)
ALU, DARK, WHITE, TEAL = '0.72 0.74 0.77 1', '0.12 0.12 0.13 1', '0.95 0.95 0.94 1', '0.00 0.62 0.66 1'
F = l
vcyl(F, 'yaw_actuator', f'0 0 {YAW_H / 2}', '0 0 0', 0.052, YAW_H, DARK)          # pancake motor (DM8009P class)
z0 = YAW_H
vbox(F, 'frame_plate', (-0.06, -0.07, z0), (0.06, 0.07, z0 + 0.008), ALU)         # 8 mm plate on the yaw output
z1 = z0 + 0.008
for k, y in enumerate((-0.045, 0.045)):                                             # 2 x 25 mm square tube posts
    vbox(F, f'frame_post_{k}', (-0.0125, y - 0.0125, z1), (0.0125, y + 0.0125, 0.270), ALU)
# shoulder bar: between the two OpenArm shoulder adapters (world z ~1.18..1.31 -> frame 0.135..0.267)
vbox(F, 'shoulder_bar', (-0.0125, -0.095, 0.180), (0.0125, 0.095, 0.205), ALU)
vbox(F, 'top_plate', (-0.04, -0.06, 0.270), (0.04, 0.06, 0.278), ALU)
vbox(F, 'electronics_plate', (-0.055, -0.035, 0.070), (-0.0125, 0.035, 0.160), DARK)   # small board stack behind
# head: short neck + cylinder facing forward (axis along x), dark face, teal ring
vcyl(F, 'neck', '0 0 0.316', '0 0 0', 0.014, 0.076, '0.07 0.07 0.08 1')   # v27: neck 0.278..0.354 = up INTO the head to the tilt pivot (hidden)
# head: v8 rounded-rectangle head (like MABEL's original shape), built with the torso cover below
i = ET.SubElement(F, 'inertial'); ET.SubElement(i, 'mass', value='3.3')                 # yaw motor ~1.2 + frame ~1.5 + head / boards ~0.6 (estimates)
ET.SubElement(i, 'origin', xyz='0 0 0.12', rpy='0 0 0'); ET.SubElement(i, 'inertia', ixx='0.03', iyy='0.03', izz='0.01', ixy='0', ixz='0', iyz='0')
# ---- v13 SIMPLE LOOK (2026-12-16, user: "simpler yet aesthetic shapes, easier to build"; "mix in matte white and matte
# black"): every cover is a STRAIGHT EXTRUSION of a rounded rectangle (bent sheet / printed walls / one 2D profile), no
# hulls, no facets. Two-tone: black lower parts + joints, white upper covers; one teal accent line (base) + a status dot.
MW, MB = '0.90 0.90 0.89 1', '0.07 0.07 0.08 1'          # matte white / matte black (roughness set in the viewer)
COV_Y = 0.084
def slab(x0, x1, y0, y1, z0, z1):
    return m3.Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))
def add_vis(link, nm, man, col):
    pth = os.path.join(mesh_dir, nm + '.stl'); write_stl(man, pth)
    v = ET.SubElement(link, 'visual', name=nm); ET.SubElement(v, 'origin', xyz='0 0 0', rpy='0 0 0')
    ET.SubElement(ET.SubElement(v, 'geometry'), 'mesh', filename=pth); ET.SubElement(ET.SubElement(v, 'material', name=nm + '_m'), 'color', rgba=col)
c = ET.SubElement(o, 'link', name='torso_cover')
add_vis(c, 'torso_waist', prism(rrect(-0.064, 0.064, -0.072, 0.072, (0.030,) * 4), 0.0, 0.150), MB)          # round the yaw motor + posts
add_vis(c, 'torso_chest', prism(rrect(-0.075, 0.068, -COV_Y, COV_Y, (0.030,) * 4), 0.150, 0.288), MW)        # between the shoulders
# v22 (user: "gm-logo-icon from Downloads on its torso"): the logo (assets/gm-logo-icon.png, traced at alpha 0.5) as a
# 1 mm raised matte black INLAY on the chest front, 70 mm wide, centred (URDF has no image textures; a printed inlay is
# buildable). Seen from the front the picture reads as in the file (image right = robot +y).
def _logo_mesh(png, width, xface, zc, t=0.001):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as _plt
    img = _plt.imread(png); al = img[:, :, 3] if img.shape[2] == 4 else 1 - img[:, :, :3].mean(2)
    al = np.pad(al, 2); fig = _plt.figure(); cs_ = _plt.contour(al, levels=[0.5]); _plt.close(fig)
    polys = [p_ for p_ in cs_.allsegs[0] if len(p_) > 5]
    sec = m3.CrossSection([[(float(x), float(-y)) for x, y in p_] for p_ in polys], m3.FillRule.EvenOdd)
    b0 = sec.bounds(); k = width / (b0[2] - b0[0]); cu, cv = (b0[0] + b0[2]) / 2, (b0[1] + b0[3]) / 2
    sec = sec.translate((-cu, -cv)).scale((k, k))
    ex = m3.Manifold.extrude(sec, t)                                # (u, v, w): u -> y, v -> z, w -> x
    return ex.transform(np.array([[0, 0, 1, xface], [1, 0, 0, 0], [0, 1, 0, zc]], dtype=float))
add_vis(c, 'torso_logo', _logo_mesh(os.path.join(os.path.dirname(os.path.abspath(out)), 'assets', 'gm-logo-icon.png'), 0.095, 0.0675, 0.219, t=0.004), MB)   # v23: 95 mm wide, 3.5 mm proud (was 70 / 0.8: not visible)
i = ET.SubElement(c, 'inertial'); ET.SubElement(i, 'mass', value='0.6'); ET.SubElement(i, 'origin', xyz='0 0 0.15', rpy='0 0 0')
ET.SubElement(i, 'inertia', ixx='0.005', iyy='0.005', izz='0.003', ixy='0', ixz='0', iyz='0')
j = ET.SubElement(o, 'joint', name='torso_cover_fixed', type='fixed')
ET.SubElement(j, 'parent', link='torso_frame'); ET.SubElement(j, 'child', link='torso_cover'); ET.SubElement(j, 'origin', xyz='0 0 0', rpy='0 0 0')
# ---- v14 head (user 2026-12-16: "keep the head still like a long camera shape"): a long camera bar = ONE stadium
# profile (fully rounded ends, seen from the front) extruded front to back; matte white body, matte black front face
# with two lenses (stereo, 110 mm apart), small teal status dot. 180 wide x 64 tall x 90 deep.
HZ0, HW, HH, HD = 0.322, 0.180, 0.064, 0.090
ZC = HZ0 + HH / 2
def stadium_x(w, h, x0, t):                 # profile in the y-z plane, extruded along +x from x0, centred at ZC
    cs = rrect(-w / 2, w / 2, -h / 2, h / 2, ((h / 2) * 0.999,) * 4)
    return m3.Manifold.extrude(cs, t).rotate((0, 90, 0)).rotate((90, 0, 0)).translate((x0, 0, ZC))
hl = ET.SubElement(o, 'link', name='head_shell')
# v27 (user: the yoke "does not look good"): the tilt pivot is INSIDE the head; the neck goes up into it through a slot
# in the underside = the neck's sweep over +-30 deg (+1 deg, +2 mm), cut from every head part. Only visible from below
# (at +-45 the slot broke through the face edges: tilt range +-30, 7 mm of material left at the front / back).
_neck = m3.Manifold.cylinder(0.08, 0.016, 0.016, 40).translate((0, 0, ZC - 0.08))
HEAD_CUT = None
for _d in range(-31, 32, 2):
    _c = _neck.translate((0, 0, -ZC)).rotate((0, -_d, 0)).translate((0, 0, ZC))
    HEAD_CUT = _c if HEAD_CUT is None else HEAD_CUT + _c
HEAD_CUT = HEAD_CUT - m3.Manifold.cube((1, 1, 1)).translate((-0.5, -0.5, ZC - 0.006)) + m3.Manifold.sphere(0.0175, 48).translate((0, 0, ZC))   # + room for the neck's top (the pivot hub) at any tilt
add_vis(hl, 'head_body', stadium_x(HW, HH, -HD / 2, HD) - HEAD_CUT, MW)
add_vis(hl, 'head_face', stadium_x(HW - 0.008, HH - 0.008, HD / 2 - 0.001, 0.003) - HEAD_CUT, MB)
for k, y in enumerate((-0.055, 0.055)):
    vcyl(hl, f'head_lens_{k}', f'{HD / 2 + 0.003} {y} {ZC}', '0 1.5708 0', 0.012, 0.002, '0.02 0.02 0.025 1', coll=False)
# v21 (user: "add the work light and status strip to the head"):
# WORK LIGHT: a slim diffuser (130 x 10 mm, neutral white) along the bottom front edge, facing forward-down to the shelf;
# the viewer adds the real light there (RectLight, constant 5000 K, aimed 30 deg below forward). Keep it always on and
# constant in recordings. STATUS STRIP: a thin teal ring round the REAR half of the head (outside every camera's view,
# for people: moving / grasping / recording); the old front status dot is gone (it faced the scene).
wl = m3.Manifold.cube((0.012, 0.130, 0.004)).translate((-0.006, -0.065, -0.002)).rotate((0, -30, 0)).translate((HD / 2 - 0.010, 0, HZ0 + 0.004))
add_vis(hl, 'head_work_light', wl - HEAD_CUT, '1.00 0.97 0.90 1')
# v24 (user: lights not at the back; blue is good): the status ring wraps the head's FRONT edge, just behind the black face
# (seen from the front and both sides; the head cameras sit in the face and can't see it; keep it steady while recording)
ring = stadium_x(HW + 0.003, HH + 0.003, HD / 2 - 0.016, 0.006) - stadium_x(HW - 0.004, HH - 0.004, HD / 2 - 0.017, 0.008)
add_vis(hl, 'head_status_strip', ring - HEAD_CUT, '0.10 0.45 0.95 1')   # blue; the viewer makes this colour glow
cl = ET.SubElement(hl, 'collision', name='head_c'); ET.SubElement(cl, 'origin', xyz=f'0 0 {ZC}', rpy='0 0 0')
ET.SubElement(ET.SubElement(cl, 'geometry'), 'box', size=f'{HD} {HW} {HH}')
i = ET.SubElement(hl, 'inertial'); ET.SubElement(i, 'mass', value='0.30'); ET.SubElement(i, 'origin', xyz=f'0 0 {ZC}', rpy='0 0 0')
ET.SubElement(i, 'inertia', ixx='0.001', iyy='0.001', izz='0.001', ixy='0', ixz='0', iyz='0')
# v26 (user: "tilt is enough ... have it in v1"): HEAD TILT. MABEL had neck yaw / pitch / roll; v1 keeps only pitch: the
# camera bar tilts about its own centre (y axis, + = looks down), +-45 deg like MABEL's neck_pitch. Pan is not needed on
# v1: the head rides on the torso yaw (+-180) and the base turns. head_tilt = pivot frame; head_shell keeps its geometry.
ht = ET.SubElement(o, 'link', name='head_tilt')
i = ET.SubElement(ht, 'inertial'); ET.SubElement(i, 'mass', value='0.001'); ET.SubElement(i, 'origin', xyz='0 0 0', rpy='0 0 0')
ET.SubElement(i, 'inertia', ixx='1e-7', iyy='1e-7', izz='1e-7', ixy='0', ixz='0', iyz='0')
j = ET.SubElement(o, 'joint', name='head_pitch', type='revolute')
ET.SubElement(j, 'parent', link='torso_frame'); ET.SubElement(j, 'child', link='head_tilt'); ET.SubElement(j, 'origin', xyz=f'0 0 {ZC}', rpy='0 0 0')
ET.SubElement(j, 'axis', xyz='0 1 0'); ET.SubElement(j, 'limit', lower='-0.523599', upper='0.523599', effort='5', velocity='3')   # +-30 deg (v27)
j = ET.SubElement(o, 'joint', name='head_fixed', type='fixed')
ET.SubElement(j, 'parent', link='head_tilt'); ET.SubElement(j, 'child', link='head_shell'); ET.SubElement(j, 'origin', xyz=f'0 0 {-ZC}', rpy='0 0 0')
# ---- v11 grippers: OpenArm v1 parallel gripper (two fingers, both move, mirrored), as MABEL's own gripper option:
# meshes + placement from open_mabel apps/.../MabelRig/mabel_gripper_v1_<side>.json (OpenArm / Enactic, CERN-OHL-S-2.0).
# Like MABEL's gripper mode, the ORCA hand adapter on J7 (<s>_hand_mount visual) is hidden. Masses: ESTIMATES.
import json
RIG = os.path.join(os.path.dirname(MD.rstrip('/')).replace('ros/src', ''), '..', 'apps', 'visionos', 'MabelTeleop', 'Resources', 'MabelRig')
RIG = os.path.normpath(os.path.join(MD, '..', '..', '..', 'apps', 'visionos', 'MabelTeleop', 'Resources', 'MabelRig'))
gdir = os.path.join(os.path.dirname(os.path.abspath(out)), 'gripper_meshes'); os.makedirs(gdir, exist_ok=True)
def ply_to_stl(src, dst):
    d = open(src, 'rb').read(); h = d.index(b'end_header\n') + len(b'end_header\n'); head = d[:h].decode()
    nv = int(head.split('element vertex ')[1].split()[0]); nf = int(head.split('element face ')[1].split()[0])
    V = np.frombuffer(d[h:h + 12 * nv], '<f4').reshape(-1, 3); F = np.frombuffer(d[h + 12 * nv:h + 12 * nv + 13 * nf], dtype=np.dtype([('n', 'u1'), ('i', '<3i4')]))
    assert (F['n'] == 3).all(); T = V[F['i']]
    with open(dst, 'wb') as f:
        f.write(b'\0' * 80); f.write(struct.pack('<I', len(T)))
        for t in T:
            nrm = np.cross(t[1] - t[0], t[2] - t[0]); nrm = nrm / (np.linalg.norm(nrm) or 1); f.write(struct.pack('<12fH', *nrm, *t.ravel(), 0))
def rot_to_rpy(R):
    b = -math.asin(max(-1, min(1, R[2, 0]))); a = math.atan2(R[2, 1], R[2, 2]); c = math.atan2(R[1, 0], R[0, 0]); return a, b, c
def m_to_xyz_rpy(mv):
    M = np.array(mv).reshape(4, 4).T                 # column-major
    a_, b_, c_ = rot_to_rpy(M[:3, :3]); return ' '.join(f'{v:.6f}' for v in M[:3, 3]), f'{a_:.6f} {b_:.6f} {c_:.6f}'
MASS = {'openarm_link7': 0.35, 'gripper_base': 0.25, 'gripper_finger1': 0.03, 'gripper_finger2': 0.03}
for side, s0 in (('left', 'l'), ('right', 'r')):
    strip_visuals(f'{s0}_hand_mount', mass=float(LK[f'{s0}_hand_mount'].find('inertial/mass').get('value')))
    rig = json.load(open(os.path.join(RIG, f'mabel_gripper_v1_{side}.json')))
    for g in rig['groups']:
        nm = g['name']; short = nm.split(side + '_', 1)[1]
        lname = {'gripper_finger1': f'{side}_finger_a', 'gripper_finger2': f'{side}_finger_b'}.get(short, nm)
        l = ET.SubElement(o, 'link', name=lname)
        for k, p in enumerate(g['parts']):
            dst = os.path.join(gdir, p['file'].replace('.ply', '.stl')); ply_to_stl(os.path.join(RIG, p['file']), dst)
            v = ET.SubElement(l, 'visual', name=f'{lname}_v{k}'); ET.SubElement(v, 'origin', xyz='0 0 0', rpy='0 0 0')
            ET.SubElement(ET.SubElement(v, 'geometry'), 'mesh', filename=dst)
            rgb = p['rgb']; col = TEAL if (short.startswith('gripper_finger') and rgb[0] < 100) else f'{rgb[0] / 255:.3f} {rgb[1] / 255:.3f} {rgb[2] / 255:.3f} 1'
            ET.SubElement(ET.SubElement(v, 'material', name=f'{lname}_m{k}'), 'color', rgba=col)
            c = ET.SubElement(l, 'collision', name=f'{lname}_c{k}'); ET.SubElement(c, 'origin', xyz='0 0 0', rpy='0 0 0')
            ET.SubElement(ET.SubElement(c, 'geometry'), 'mesh', filename=dst)
        i = ET.SubElement(l, 'inertial'); ET.SubElement(i, 'mass', value=str(MASS[short])); ET.SubElement(i, 'origin', xyz='0 0 0.02', rpy='0 0 0')
        ET.SubElement(i, 'inertia', ixx='1e-4', iyy='1e-4', izz='1e-4', ixy='0', ixz='0', iyz='0')
        par = g['parent']; par = {f'{side}_gripper_finger1': f'{side}_finger_a'}.get(par, par)
        j = ET.SubElement(o, 'joint', name=(lname if g['type'] == 'prismatic' else lname + '_fixed'), type=g['type'])
        ET.SubElement(j, 'parent', link=par); ET.SubElement(j, 'child', link=lname)
        xyz, rpy = m_to_xyz_rpy(g['m']); ET.SubElement(j, 'origin', xyz=xyz, rpy=rpy)
        if g['type'] == 'prismatic':                   # one finger's opening 0 (closed) .. 0.044 m; both fingers get the same target
            ET.SubElement(j, 'axis', xyz=' '.join(str(x) for x in g['axis']))
            ET.SubElement(j, 'limit', lower='0', upper='0.044', effort='60', velocity='0.1')
# ---- v13 arm covers (visual only; the OpenArm collision meshes stay): STRAIGHT white rounded-rectangle tubes over the
# upper arm and the forearm (link frames: z along the link), clear of the elbow / wrist housings
# v18 (user: "more like a cylinder, not a perfect cylinder"): ROUNDED-OVAL tubes, corner radius 80 % of the half-width;
# smallest that still encloses the arm (offline fit, 2 mm margin): 92 x 128 mm, corners r 37
SLEEVES = {'shoulder_3': (0.046, 0.064, 0.012, 0.100),      # upper arm
           'forearm': (0.064, 0.046, 0.010, 0.082)}         # forearm
# ---- v20 (user: "can you directly modify them without adding something on top?"): the upper-arm and forearm MESHES
# themselves get rounded long edges: each is intersected with a rounded rectangle of its own width (corner r 28 mm), over
# its whole length; ~8-12 % of the material (only the sharp corners) goes. A centred round motor up to the link's
# narrow width (~82 mm) is never cut. Visual only: the collision keeps the original mesh.
ROUND_R = 28.0                                         # mm
def _load_mm(f):
    d = open(f, 'rb').read(); n = struct.unpack('<I', d[80:84])[0]
    T = np.frombuffer(d[84:84 + 50 * n], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))['v'].reshape(-1, 3).astype(np.float64)
    u, inv = np.unique(np.round(T, 4), axis=0, return_inverse=True)
    return m3.Manifold(m3.Mesh(vert_properties=u.astype(np.float32), tri_verts=inv.reshape(-1, 3).astype(np.uint32)))
for s0 in ('l', 'r'):
    for part in ('shoulder_3', 'forearm'):
        ln = f'{s0}_{part}'; v = LK[ln].find('visual'); mh = v.find('geometry/mesh')
        M = _load_mm(mh.get('filename')); bb = M.bounding_box()
        hx, hy = max(-bb[0], bb[3]), max(-bb[1], bb[4])
        cut = prism(rrect(-hx, hx, -hy, hy, (ROUND_R,) * 4), bb[2] - 1, bb[5] + 1)     # mm (prism / rrect are unit-free)
        dst = os.path.join(mesh_dir, f'{ln}_rounded.stl'); write_stl(M ^ cut, dst)
        mh.set('filename', dst)                                                        # keeps scale 0.001
SLEEVES = {}   # v19 (user: "just remove the blocks you added on top of the links"): no arm covers; the original links show
for s0 in ('l', 'r'):
    for part, (hx, hy, z0, z1) in SLEEVES.items():
        ln = f'{s0}_{part}'
        if s0 == 'r' and part == 'forearm':                   # the right forearm mesh is turned 90 deg (x <-> y)
            hx, hy = hy, hx
        add_vis(LK[ln], f'{ln}_sleeve', prism(rrect(-hx, hx, -hy, hy, (0.037,) * 4), z0, z1), MW)
# palette on the parts kept from the source (lift column, arm housings, grippers): dark -> matte black, light -> matte white,
# the teal finger pads -> black
for mt in o.iter('material'):
    cl_ = mt.find('color'); nm = mt.get('name', '')
    if cl_ is None or not (nm.startswith('mabel_') or 'finger' in nm or 'gripper' in nm or 'openarm' in nm): continue
    g = [float(v) for v in cl_.get('rgba').split()]
    grey = abs(g[0] - g[1]) < 0.02 and abs(g[1] - g[2]) < 0.02
    cl_.set('rgba', MB if (not grey or g[0] < 0.3) else MW)
o.set('name', 'shelf_robot_concept')
# v25 (user: "make it black"): the EasyMech top plates (seen only as a strip in the lidar slot) matte black, so the slot
# reads as one dark band (real robot: black vinyl / paint on the visible edge, or black anodised plates)
for lk in o.findall('link'):
    if lk.get('name') == 'base_body':
        for v in lk.findall('visual'):
            if (v.get('name') or '').startswith('top_plate'):
                mt = v.find('material'); mt.set('name', 'top_plate_black')
                for c_ in list(mt): mt.remove(c_)
                ET.SubElement(mt, 'color', rgba=MB)
ET.ElementTree(o).write(out)
n_j = [x.get('type') for x in o.findall('joint')]
print(out, len(o.findall('link')), 'links', {t: n_j.count(t) for t in set(n_j)})
