"""Scene camera (user 2026-11-13). Camera since 2026-11-24: ORBBEC GEMINI 2 (user: the OAK-D Pro W was sold out in India;
"we ordered orbbec gemini2 for reBot arm ... reuse it for the scene"; "the camera normally mounted and create a mount or support
for cable"); before: OAK-D Pro W OV9782 (2026-11-19) / OAK-D Pro AF (drawn for). `CAMERA` picks the set (CAMS). On a pitch
servo (Feetech STS3215 7.4 V), riding on the
CARRIAGE (it moves up and down with the arms, as the old scene camera did), in front of the column. Built from
SWAPPABLE printed parts joined by the same flange, so a different height (or later a forward offset) is one
replacement part.

Units mm. CARRIAGE frame: origin on the column axis at the carriage origin, x forward, z up (= the frame of
dual_holder.py and mono_ring.py).

    mount         not a part of its own: two-arm robot = a 2 mm pocket across the dual holder's front bridge (4 x M3 x 8
                  inserts in its floor, z 23.5); one-arm robot = a pedestal on the mono ring's clamp (inserts at z 90,
                  over the turning cable tray and rotor ribs)
    mast_<L>      36 (x) x 26 (y) box, 3 mm walls, hollow for the USB + servo cables (window at the top front, exit at the
                  bottom), a flange at each end; prints lying on its front face. L = flange to flange: 240 (two-arm) /
                  173 (one-arm) put the lens 0.33 m over the carriage origin
    head          flange + crossbar + the STS3215 cradle (output face toward the camera, body hanging down) on the -y
                  side + the pivot upright on the +y side
    cradle        bolted to the camera's two back M4 holes (VESA 75) on 3 mm standoffs (cooling fins stay open); one
                  arm on the servo horn (4 x M3), the other on an M5 pivot bolt; the bottom (USB-C plug) left open
FLANGE: 40 (x) x 44 (y) x 6, 4 x M3 from above into M3 x 8 inserts in the part below, on (MX +-14, +-17); x 22..62:
clear of the beam and of the lift's top end mount (both x <= 20).
Cameras (CAMS):
  gemini2  Orbbec Gemini 2 (G20155; Orbbec CAD package Gemini2&Gemini335_CAD_Files_V2.0: drawing 20241107 + STEP, mesh in
           generator/gemini2/): 89.46 x 25 x 30, 97 g; back 2 x M3 45 mm apart on the centre line, MAX 3 mm deep; 1/4-20 in
           the bottom (max 5 mm); USB-C in the camera's RIGHT end (seen from behind; the end away from the colour lens),
           centred, 2 x M2 cable-lock threads 15 mm apart (max 3 mm); colour lens 11 mm LEFT of centre, IR pair +-25, the IR
           projector at the centre. Colour 86 x 55 deg (16:9, rolling shutter), depth 91 x 66 deg (active stereo, 0.15-10 m).
           Mounted upright (user): the USB end faces the lift column, so the SERVO sits on the camera's LEFT end and the
           pivot arm on the right end PLUG_CLR beyond the end face, with the cable led back through the cradle (CABLE).
  oakd     Luxonis OAK-D Pro (W): 97 x 29.7 x 23.4 with the bezel, lenses 4.8 mm above the body centre, back M4 pair 75 mm
           apart, USB-C in the bottom 13.5 mm right of centre (servo on the right, pivot on the left).

    python3 scene_cam.py [out_dir]     checks + export (default ../../CAD/scene_cam)
"""
import math, os, sys, csv, collections
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import M, CS, box, cyl, ring, union, xf, T, Rx, Ry, Rz, basis, along, print_mesh
from hw import screw_cut, insert_cut, nut_cut, Reg
from joint import SERVO, HORN_HOLES, OUT_FACE, RIM, CTR_D, OUT_CTR, SO100, FIT, case_screw

MX = 42.0                                     # mast axis x: the flange (x 22..62) stays clear of the beam and the top end mount
FL = dict(wx=40.0, wy=44.0, t=6.0, bx=14.0, by=17.0)   # flange; bolts on (MX +- bx, +-by)
# mast box (2026-11-16, stiffer: was 24 x 24 x 2.5 centred on MX, printed standing): x 26..62 (6 mm in front of the
# beam / end mounts at x <= 20; front face flush with the flanges, so it prints LYING on its front face: no supports,
# and bending then runs along the layers), y +-13 (the flange screw heads at y +-17 and their counterbores stay
# outside), wall 3 (with 4 perimeters per surface the wall prints solid). Cavity peaked at the back (45 deg) so the
# lying print has no long bridge.
BOX = dict(x0=26.0, x1=62.0, wy=26.0, wall=3.0, chamfer=14.0)
FL0 = dict(t=6.0, cb=3.2, screw=10, note='mast to its mount (from above, beside the box; ball-end key)')   # bottom flange: on the dual robot it sits in the holder's 2 mm pocket
CABLE_WIN = dict(wy=16.0, h=14.0)             # cable window in the front face under the top chamfer (USB-C plug passes)
# mount face + mast length per layout: dual holder bridge pocket (dual_holder.CAM_Z); one-arm robot since 2026-11-23 = the
# mono holder's camera arm pocket (same face height, same 240 mast, turned 90 deg: mono_holder.MAST_T); the parked
# mono ring layout = a pedestal on its clamp (173 mast)
MOUNT = {'prototype': dict(z=23.5), 'prototype_mono_ring': dict(z=90.0),
         # mono holder (2026-11-24): on the bar over the arm (mono_holder.CAM_Z 165), lens again ~0.330 over the carriage
         'prototype_mono_arm': dict(z=165.0)}
AX = MX + 23.0                                # tilt axis x: 23 mm in front of the mast (the USB-C plug clears the beam at 80 deg)
HEAD_AXIS = 62.0                              # head flange face -> tilt axis (the USB-C plug under the camera clears the crossbar)
LENS_DZ = 330.0                               # lens over the carriage origin (study: 0.30-0.35 best, scene_cam README)
# cameras (camera frame C: origin at the body centre, x forward along the lenses, y left, z up). servo: the end of the
# camera the pitch servo is on (+1 = camera left, -1 = right); plug_clr: room between the pivot-side end face and the
# pivot arm (the Gemini's USB plug + its cable turning back); holes: back mounting threads (y, z), size, max depth
CAMS = {
    'oakd': dict(name='Luxonis OAK-D Pro W (OV9782)', x=(-11.68, 11.68), y=(-48.55, 48.55), z=(-14.86, 14.86), front=11.68,
                 lens=(11.7, 0.0, 4.8), holes=[(-37.5, -0.8), (37.5, -0.8)], hole='M4', hole_depth=5.0, standoff=3.0,
                 usb=dict(kind='bottom', y=13.5, x=4.7), axis_x=-3.0, servo=-1, plug_clr=0.0, mass=0.091,
                 mesh=('oakd', 'oakd_pro_enclosure.stl'), r_end=0.0),
    'gemini2': dict(name='Orbbec Gemini 2', x=(-15.1, 15.1), y=(-44.73, 44.73), z=(-12.5, 12.5), front=15.1,
                    lens=(15.1, 11.0, 0.0), holes=[(-22.5, 0.0), (22.5, 0.0)], hole='M3', hole_depth=3.0, standoff=2.0,
                    usb=dict(kind='end', side=-1, x=1.1, z=0.0, plug=(10.0, 22.0, 26.0)), axis_x=-3.0, servo=1,
                    plug_clr=40.0, mass=0.097, mesh=None, r_end=12.5),
}
CAMERA = os.environ.get('MM_SCENE_HW', 'gemini2')
CAM = CAMS[CAMERA]
SS = CAM['servo']                             # servo side: +1 = +y (camera left)
STANDOFF, BACK_T = CAM['standoff'], 4.0
ARM_T, ARM_GAP = 6.0, 1.0
ARM_TP = 8.0                                  # the pivot-side arm (room for the M5 x 6 insert)
PITCH = (-10.0, 80.0)                         # deg, + = tip down (as the arm's wrist pitch)
# the servo: output face toward the camera, body hanging down (servo -x = down); SS = the side it is on
HALF_Y = CAM['y'][1]
HORN_Y = SS * (HALF_Y + ARM_GAP + ARM_T)      # horn face y = the horn-side arm's outer face (OAK-D: -55.55)
SRV_Y = HORN_Y + SS * OUT_FACE                # servo origin y
PIVOT_Y = -SS * (HALF_Y + ARM_GAP + CAM['plug_clr'])   # the idler-side arm's inner face (OAK-D: +49.55)
LIP = lambda a, b: (min(a, b), max(a, b))

for _m in MOUNT.values():                     # mast length: the lens LENS_DZ over the carriage origin (OAK-D: 240 / 173 / 98)
    _m['L'] = float(round(LENS_DZ - _m['z'] - HEAD_AXIS - CAM['lens'][2]))

PARTS, CONTEXT = {}, {}


def add(name, solid, color, reg, note, print_rot=np.eye(4), material='PETG'):
    PARTS[name] = dict(solid=solid, color=color, reg=reg, note=note, print_rot=print_rot, material=material)


def flange(z0, cb=0.0):
    """Flange at z0 .. z0 + t around the mast axis with the 4 clearance holes (M3 from above), heads sunk cb deep."""
    f = box(MX - FL['wx'] / 2, MX + FL['wx'] / 2, -FL['wy'] / 2, FL['wy'] / 2, z0, z0 + FL['t'])
    cut = [screw_cut((MX + sx * FL['bx'], sy * FL['by'], z0 + FL['t'] - cb), (0, 0, -1), 'M3', FL['t'] - cb + 0.5, cb=cb + 30.0 if cb else 0.0)
           for sx in (-1, 1) for sy in (-1, 1)]
    return f, cut


def flange0():
    """The mast's bottom flange (mast frame z 0 = its underside), screw heads sunk FL0['cb']."""
    return flange(0.0, cb=FL0['cb']) if FL0['t'] == FL['t'] else _flange_t(FL0['t'], FL0['cb'])


def _flange_t(t, cb):
    f = box(MX - FL['wx'] / 2, MX + FL['wx'] / 2, -FL['wy'] / 2, FL['wy'] / 2, 0.0, t)
    cut = [screw_cut((MX + sx * FL['bx'], sy * FL['by'], t - cb), (0, 0, -1), 'M3', t - cb + 0.5, cb=cb + 30.0)
           for sx in (-1, 1) for sy in (-1, 1)]
    return f, cut


def flange_inserts(z_top, reg, note):
    """The 4 M3 x 8 inserts in the top of the part below a flange."""
    cut = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = (MX + sx * FL['bx'], sy * FL['by'], z_top)
            cut.append(insert_cut(p, (0, 0, -1), 'M3', length=8)); reg.add('insert', 'M3', p, (0, 0, -1), 8, note)
    return cut


def flange_screws(z_top, reg, note, length=14):
    for sx in (-1, 1):
        for sy in (-1, 1):
            reg.add('SHCS', 'M3', (MX + sx * FL['bx'], sy * FL['by'], z_top), (0, 0, -1), length, note)


def head_frame(z_head):
    """Tilt-axis frame at the camera's zero pitch: origin on the axis, x forward, y left, z up."""
    return T(AX, 0.0, z_head + HEAD_AXIS)


def servo_frame(z_head):
    """STS3215: servo z = SS * y (output face toward the camera), servo x = +z (body hangs down along servo -x), origin on the axis."""
    return T(AX, SRV_Y, z_head + HEAD_AXIS) @ basis((0, 0, 1), (SS, 0, 0), (0, SS, 0))


# ------------------------------------------------------------------ parts
def mast(L):
    """Mast in its own frame (lower flange face at z 0)."""
    r = Reg()
    x0, x1, hy, w = BOX['x0'], BOX['x1'], BOX['wy'] / 2, BOX['wall']
    b = box(x0, x1, -hy, hy, 0, L)
    yi = hy - w                                                    # cavity half width
    inner = M.hull(union([box(x0 + w + yi, x1 - w, -yi, yi, -1, L + 1), box(x0 + w, x0 + w + 0.2, -0.1, 0.1, -1, L + 1)]))
    f0, c0 = flange0()                                             # dual: sits in the holder's 2 mm pocket (screw heads lower)
    f1, _ = flange(L - FL['t'])
    zc = L - FL['t'] - BOX['chamfer']
    ch = M.hull(union([box(x0, x1, -hy, hy, zc, L - FL['t']),
                       box(MX - FL['wx'] / 2, MX + FL['wx'] / 2, -FL['wy'] / 2, FL['wy'] / 2, L - FL['t'] - 0.01, L - FL['t'])]))
    win = box(x1 - w - 1, x1 + 1, -CABLE_WIN['wy'] / 2, CABLE_WIN['wy'] / 2, zc - 2.0 - CABLE_WIN['h'], zc - 2.0)   # cables in (top, front)
    exit_ = box(MX - 8.0, MX + 8.0, -hy - 1, -hy + w + 1, FL0['t'] + 4.0, FL0['t'] + 18.0)       # cables out at the bottom (-y side)
    s = union([b, f0, f1, ch]) - union([inner, win, exit_] + c0 + flange_inserts(L, r, 'mast top (head)'))
    flange_screws(FL0['t'] - FL0['cb'], r, FL0['note'], length=FL0['screw'])
    add(f'mast_{int(L)}', s, (0.20, 0.55, 0.62), r,
        f'{int(L)} mm flange to flange, {x1 - x0:.0f} x {2 * hy:.0f} box (wall {w:.0f}), hollow for the cables (window at the top front, exit at the bottom); prints LYING on its front face (no supports)',
        print_rot=Ry(90))
    return s


def head(zh):
    """zh: the head's flange face (column-top frame)."""
    r = Reg()
    f, fcut = flange(zh)
    fcut += [cyl(3.3, zh + FL['t'] - 0.01, zh + FL['t'] + 11.0, MX + sx * FL['bx'], sy * FL['by'], hole=True) for sx in (-1, 1) for sy in (-1, 1)]   # key access through the crossbar
    flange_screws(zh + FL['t'], r, 'head to the mast (into its inserts)')
    za = zh + HEAD_AXIS
    Fs = servo_frame(zh)
    bar = box(MX - 14.0, AX + 14.8, *LIP(SRV_Y + SS * (RIM + 4.0), PIVOT_Y - SS * (ARM_TP + 9.0)), zh + FL['t'] - 0.01, zh + FL['t'] + 10.0)
    # servo cradle: walls round the case (servo y +-12.4 -> world x; servo x -35.2 .. 10.2 -> world z), open toward +y
    # (the horn) with lips over the output-face rim corners, a floor under its rear end, a strap on the idler face
    # fit = the leader / follower rule (joint.FIT, 2026-12-04, user: "servo clearance the same as leader"; was 0.05 mm):
    # 0.2 around the case, 0.5 over its top end (a bridge: the head prints flange down); walls stay W thick
    W, c, rf = 2.4, FIT['c'], FIT['roof']
    yi, yo = SRV_Y + SS * RIM, SRV_Y - SS * RIM                # idler face (outer), output face rim (inner, toward the camera)
    walls = box(AX - 12.4 - c - W, AX + 12.4 + c + W, *LIP(yi, yo - SS * 2.0), min(za - 35.2 - c - W, zh + FL['t'] + 9.99), za + 10.2 + rf + W)
    pocket = box(AX - 12.4 - c, AX + 12.4 + c, *LIP(yi + SS * 1.0, yo - SS * 0.01), za - 35.2 - c, za + 10.2 + rf)
    horn_win = box(AX - 10.4, AX + 10.4, *LIP(yo + SS * 0.01, yo - SS * 3.0), za - 35.3, za + 10.3)        # lips stay at |x| > 10.4
    pu = LIP(PIVOT_Y - SS * (ARM_TP + 1.0), PIVOT_Y - SS * (ARM_TP + 9.0))
    up = box(AX - 10.0, AX + 10.0, *pu, zh + FL['t'], za + 14.0)                              # pivot upright
    s = union([f, bar, walls, up, xf(along(cyl(14.0, *pu), 'y'), T(AX, 0, za))])
    cut = fcut + [pocket, horn_win, xf(along(cyl(2.65, *LIP(PIVOT_Y, PIVOT_Y - SS * (ARM_TP + 12.0)), hole=True), 'y'), T(AX, 0, za)),     # M5 pivot (5.3)
                  box(AX - 6.0, AX + 6.0, *LIP(yi + SS * 1.0, yi - SS * 6.0), za - 30.0, za - 10.0)]          # servo cable out of the strap side
    # strap across the idler face at the case screws (SO-100 idler pattern (-29, +-10.25)), M2 into the walls
    sr = Reg(); zs = za - 29.0
    strap = box(AX - 21.0, AX + 21.0, *LIP(yi + SS * 3.0, yi), zs - 5.0, zs + 5.0)
    sc = []
    for (xc, yc) in SO100['idler']:
        pc = Fs @ np.array([xc, yc, RIM + 2.0, 1.0])
        sc.append(case_screw(tuple(pc[:3]), (0, -SS, 0), sr, 'servo case (idler face)', cb=1.0))
    for sx in (-1, 1):
        p = (AX + sx * 17.6, yi + SS * 3.0, zs)
        sc.append(screw_cut(p, (0, -SS, 0), 'M2', 3.0 + 3.0, cb=0.0)); sr.add('SHCS', 'M2', p, (0, -SS, 0), 6, 'strap to cradle')
        cut.append(insert_cut((AX + sx * 17.6, yi, zs), (0, -SS, 0), 'M2', length=4)); r.add('insert', 'M2', (AX + sx * 17.6, yi, zs), (0, -SS, 0), 4, 'strap')
    r.add('SHCS', 'M5', (AX, PIVOT_Y - SS * (ARM_TP + 9.0), za), (0, SS, 0), 16, 'pivot bolt (into the cradle arm insert; turns in the upright: washer)')
    add('head', s - union(cut), (0.55, 0.57, 0.60), r, 'flange + crossbar + STS3215 cradle (output toward the camera) + pivot upright; prints flange down')
    add('servo_strap', strap - union(sc), (0.55, 0.57, 0.60), sr, 'holds the pitch servo in the head; prints flat')
    CONTEXT['servo'] = xf(SERVO, Fs)


CABLE = dict(d=5.0, bend=6.0, tie=dict(w=5.0, h=2.0))   # USB cable (Gemini 2: its USB-C plug, then turned back behind the
                                                          # camera, through the cradle's back plate, tied to it)


def _cable_y():
    """y of the cable's run back from the end plug (between the camera end and the pivot arm)."""
    u = CAM['usb']
    return u['side'] * (HALF_Y + u['plug'][2] + CABLE['bend'])


def cradle(zh):
    """Camera frame C (origin body centre, at zero pitch: x forward, y left, z up); the axis sits at C (axis_x, 0, 0).
    Horn arm on the SS side (outer face = the horn face HORN_Y), pivot arm on the other (inner face PIVOT_Y)."""
    r = Reg(); C = CAM
    bx0 = C['x'][0] - STANDOFF - BACK_T
    piv_out = PIVOT_Y - SS * ARM_TP
    back = box(bx0, C['x'][0] - STANDOFF, *LIP(HORN_Y, piv_out), C['z'][0], C['z'][1])
    offs = [xf(along(cyl(4.5, C['x'][0] - STANDOFF - 0.01, C['x'][0]), 'x'), T(0, y, z)) for (y, z) in C['holes']]
    arms = []
    for y0, y1 in (LIP(SS * (HALF_Y + ARM_GAP), HORN_Y), LIP(PIVOT_Y, piv_out)):
        arms += [box(bx0, C['axis_x'], y0, y1, C['z'][0], C['z'][1]), xf(along(cyl(13.0, y0, y1), 'y'), T(C['axis_x'], 0, 0))]
    parts = [back] + offs + arms
    cut = []
    hl = BACK_T + STANDOFF + C['hole_depth'] - 1.0                  # screw: through plate + standoff, 1 mm short of the max depth
    hl_std = max(L_ for L_ in (6, 8, 10, 12, 16) if L_ <= hl)
    for (y, z) in C['holes']:                  # into the camera's back threads
        p = (bx0, y, z)
        cut.append(screw_cut(p, (1, 0, 0), C['hole'], BACK_T + STANDOFF, cb=0.0))
        r.add('SHCS', C['hole'], p, (1, 0, 0), hl_std, f"camera back {C['hole']} ({hl_std - BACK_T - STANDOFF:.0f} mm into the camera, max {C['hole_depth']:.0f})")
    if C['usb']['kind'] == 'end':              # cable: through a slot in the back plate, then down the back, held by a tie bridge
        yc, w = _cable_y(), CABLE['d'] / 2 + 1.0
        cut.append(box(bx0 - 1, C['x'][0] - STANDOFF + 1, yc - w, yc + w, -w, w))
        tb = dict(x=(bx0 - 4.0, bx0 + 0.01), z=(C['z'][0] - 14.0, C['z'][0] + 2.0))     # bridge on the back face, below the slot
        parts.append(box(*tb['x'], yc - 9.0, yc + 9.0, *tb['z']))
        zt = C['z'][0] - 6.0
        cut.append(box(tb['x'][0] + 1.4, tb['x'][1] + 0.1, yc - 10.0, yc + 10.0, zt - CABLE['tie']['w'] / 2, zt + CABLE['tie']['w'] / 2))
        r.add('cable tie', '2.5 x 100', (bx0 - 4.0, yc, zt), (0, 1, 0), 100, 'USB cable to the cradle (bridge on the back)')
    s = union(parts)
    # horn side: 4 x M3 into the output horn + centre-screw recess; idler side: M5 insert for the pivot bolt
    for (a, b) in HORN_HOLES:                                         # horn plane: servo (x, y) -> C (z = x_s, x = -SS * y_s)
        p = (C['axis_x'] + SS * b, HORN_Y - SS * (ARM_T + 0.01), a)
        cut.append(screw_cut(p, (0, SS, 0), 'M3', ARM_T, cb=0.0)); r.add('SHCS', 'M3', p, (0, SS, 0), 8, 'cradle to the servo horn')
    cut.append(xf(along(cyl(CTR_D / 2, *LIP(HORN_Y + SS * 0.1, HORN_Y - SS * (OUT_CTR - OUT_FACE))), 'y'), T(C['axis_x'], 0, 0)))
    cut.append(insert_cut((C['axis_x'], piv_out, 0.0), (0, SS, 0), 'M5', length=6)); r.add('insert', 'M5', (C['axis_x'], piv_out, 0), (0, SS, 0), 6, 'pivot bolt')
    s = s - union(cut)
    G = head_frame(zh) @ T(-C['axis_x'], 0, 0)                        # C -> column-top frame at pitch 0
    CONTEXT['C_to_top'] = G
    add('camera_cradle', xf(s, G), (0.20, 0.55, 0.62), r,
        f"holds the {C['name']} by its 2 back {C['hole']} (standoffs: the fins stay open), horn arm + pivot arm"
        + ('; the USB cable turns back through the back plate and is tied to it' if C['usb']['kind'] == 'end' else '')
        + '; prints back plate down')
    CONTEXT['cradle_C'] = s


def camera_envelope():
    """(body, plug + cable) in the camera frame C."""
    C = CAM; x0, x1 = C['x'][0], C['front']
    if C['r_end']:                             # rounded ends (Gemini 2): a stadium seen from the front
        re = C['r_end']
        body = M.hull(union([xf(along(cyl(re, x0, x1), 'x'), T(0, sy * (HALF_Y - re), 0)) for sy in (-1, 1)]))
    else:
        body = box(x0, x1, C['y'][0], C['y'][1], C['z'][0], C['z'][1])
    u = C['usb']
    if u['kind'] == 'bottom':
        plug = box(u['x'] - 3.5, u['x'] + 3.5, u['y'] - 6.5, u['y'] + 6.5, C['z'][0] - 28.0, C['z'][0] + 0.01)   # USB-C plug + strain relief
    else:                                      # plug out of the end, the cable turning back, through the cradle, down its back
        px, pz, pl = u['plug']; sd = u['side']; yc = _cable_y(); rc = CABLE['d'] / 2
        bx0 = x0 - STANDOFF - BACK_T
        plug = union([box(u['x'] - px / 2, u['x'] + px / 2, *LIP(sd * (HALF_Y - 0.5), sd * (HALF_Y + pl)), -pz / 2, pz / 2),
                      box(bx0 - 4.0 - CABLE['d'], u['x'] + rc, *LIP(sd * (HALF_Y + pl - 0.5), yc + sd * rc), -rc, rc),
                      box(bx0 - 4.0 - CABLE['d'], bx0 - 4.0, yc - rc, yc + rc, C['z'][0] - 16.0, rc)])   # to below the tie (flexible beyond)
    return body, plug


def cbeam_top(length=150.0):
    """The real C-Beam top for previews (generator/cbeam: the kit's top end mount + the beam's last `length` mm), as
    (triangles, colour) in the column-top frame (the lift frame shifted down by the beam + end mount: z 0 = mount top)."""
    from stlio import read_stl
    from manifold3d import Manifold, Mesh
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'cbeam')
    out = []
    for nm, col, clip in (('top', (0.78, 0.80, 0.83), None), ('beam', (0.30, 0.33, 0.37), length), ('column_hw', (0.70, 0.72, 0.75), length)):
        T3 = read_stl(os.path.join(d, nm + '.stl')).astype(float) - np.array([0, 0, 1012.0])
        if clip is not None:
            V, inv = np.unique(np.round(T3.reshape(-1, 3), 4), axis=0, return_inverse=True)
            try:
                m = Manifold(Mesh(vert_properties=V.astype(np.float32), tri_verts=inv.reshape(-1, 3).astype(np.uint32)))
                m = m ^ box(-60, 60, -60, 60, -12.0 - clip, -11.99)
                mm = m.to_mesh(); T3 = np.asarray(mm.vert_properties)[:, :3][np.asarray(mm.tri_verts)]
            except Exception:
                T3 = T3[(T3[..., 2] > -12.0 - clip).all(axis=1)]
        out.append((T3, col))
    return out


def camera_mesh_C():
    """The camera's enclosure mesh in the camera frame C (mm). OAK-D (Luxonis STEP): enclosure (xe, ye, ze) ->
    (ze + 1.48, xe - 44.5, ye + 11.8); Gemini 2 (Orbbec STEP, gemini2/: written in C already)."""
    if CAMERA == 'gemini2':
        return _tris(gemini2_model())
    from stlio import read_stl
    E = read_stl(os.path.join(os.path.dirname(os.path.abspath(__file__)), *CAM['mesh'])).astype(float)
    return np.stack([E[..., 2] + 1.48, E[..., 0] - 44.5, E[..., 1] + 11.8], axis=-1)


def _tris(sol):
    m = sol.to_mesh(); return np.asarray(m.vert_properties)[:, :3][np.asarray(m.tri_verts)]


def gemini2_model():
    """A light visual model of the Gemini 2 from Orbbec's drawing (20241107): stadium body 89.46 x 25, 30 deep (back 10 mm
    finned), the front glass with the IR pair (+-25, dia 14), colour (+11, dia 9), projector (0, dia 7) windows."""
    re, hy = 12.5, HALF_Y
    stad = lambda x0, x1, r, h: M.hull(union([xf(along(cyl(r, x0, x1), 'x'), T(0, sy * (h - r), 0)) for sy in (-1, 1)]))
    body = stad(-5.0, CAM['x'][1], re, hy)
    core = stad(-15.1, -4.9, re - 2.6, hy - 6.0)                         # finned back block
    fins = union([box(-15.1, -5.0, y - 0.6, y + 0.6, -12.0, 12.0) for y in np.arange(-34.0, 34.1, 3.4)]) ^ stad(-15.2, -4.9, re, hy - 5.0)
    glass = stad(CAM['x'][1] - 0.6, CAM['x'][1] + 0.01, re - 2.2, hy - 2.2)
    wins = union([xf(along(cyl(d / 2, CAM['x'][1] - 0.3, CAM['x'][1] + 0.4), 'x'), T(0, y, 0)) for y, d in ((25, 14), (-25, 14), (11, 9), (0, 7))])
    return union([body - glass, core, fins, glass - wins, wins.translate((-0.25, 0, 0))])


def build_all(layout='prototype'):
    PARTS.clear(); CONTEXT.clear()
    m = MOUNT[layout]; L = m['L']
    mast_s = mast(L)
    PARTS[f'mast_{int(L)}']['solid'] = xf(mast_s, T(0, 0, m['z']))
    zh = m['z'] + L
    head(zh); cradle(zh)
    CONTEXT['zh'] = zh; CONTEXT['layout'] = layout
    body, plug = camera_envelope()
    CONTEXT['cam_body_C'], CONTEXT['cam_plug_C'] = body, plug


def pitched(sol_C, deg, zh):
    """A solid given in camera frame C, at pitch `deg` (+ = down), in the column-top frame."""
    return xf(sol_C, head_frame(zh) @ Ry(deg) @ T(-CAM['axis_x'], 0, 0))


def mount_context(layout):
    """The robot side under the mast, carriage frame: (fixed solids dict, turning solids for the mono ring or None)."""
    if layout == 'prototype_mono_arm':           # mono holder: its parts, moved into the mast's own frame
        import mono_holder as MH
        MH.build_all()
        inv = np.linalg.inv(MH.MAST_T)
        fixed = {'holder': xf(MH.PARTS['holder']['solid'], inv), 'base tote at lift 0': xf(MH.base_tote_C(0.0), inv),
                 'arm_base': xf(MH.CONTEXT['base'], inv)}
        return fixed, None
    if layout == 'prototype':
        import dual_holder as DH
        DH.build_all()
        fixed = {'holder_left': DH.PARTS['holder_left']['solid'], 'holder_right': DH.PARTS['holder_right']['solid'], 'arm_bases': DH.CONTEXT['bases']}
        return fixed, None
    import mono_ring as MR                       # 'prototype_mono_ring' (parked since 2026-11-23)
    MR.build_all()
    fixed = {k: p['solid'] for k, p in MR.PARTS.items() if not p['moving']}
    turning = union([p['solid'] for p in MR.PARTS.values() if p['moving']])
    return fixed, turning


def lift_kit():
    """The kit's carriage (plate, wheels, nut block) and a 1 m beam window, carriage frame (lift 0.3 for the beam)."""
    from stlio import read_stl
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'cbeam')
    car = read_stl(os.path.join(d, 'carriage.stl')).astype(float) + np.array([0, 0, 20.0 - 62.5])
    beam = read_stl(os.path.join(d, 'beam.stl')).astype(float) + np.array([0, 0, 313.0 - 420.0 - 300.0])
    hw = read_stl(os.path.join(d, 'column_hw.stl')).astype(float) + np.array([0, 0, 313.0 - 420.0 - 300.0])
    from manifold3d import Manifold, Mesh

    def window(t, z0, z1):                        # cut the long beam faces to a window (as a solid, part by part)
        V, inv = np.unique(np.round(t.reshape(-1, 3), 4), axis=0, return_inverse=True)
        m = Manifold(Mesh(vert_properties=V.astype(np.float32), tri_verts=inv.reshape(-1, 3).astype(np.uint32)))
        if m.is_empty() or m.volume() <= 0:
            return t[((t[..., 2] > z0) & (t[..., 2] < z1)).all(axis=1)]
        mm = (m ^ box(-60, 60, -60, 60, z0, z1)).to_mesh()
        return np.asarray(mm.vert_properties)[:, :3][np.asarray(mm.tri_verts)]
    from render_robot import subdivide
    return [(car, (0.30, 0.33, 0.37)), (subdivide(window(beam, -160, 470), 12.0), (0.24, 0.26, 0.30)), (subdivide(window(hw, -160, 470), 12.0), (0.70, 0.72, 0.75))]


def check(layout):
    res, info = [], []
    zh = CONTEXT['zh']
    fixed = {k: p['solid'] for k, p in PARTS.items() if k not in ('camera_cradle',)}
    fixed['servo'] = CONTEXT['servo']
    names = list(fixed)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if {a, b} in ({'head', 'servo'}, {'servo_strap', 'servo'}, {'head', 'servo_strap'}): continue
            v = (fixed[a] ^ fixed[b]).volume()
            if v > 0.5: res.append(f'{a} x {b}: {v:.1f} mm3')
    turning = union([CONTEXT['cradle_C'], CONTEXT['cam_body_C'], CONTEXT['cam_plug_C']])
    sweep = [pitched(turning, d, zh) for d in range(int(PITCH[0]), int(PITCH[1]) + 1, 10)]
    ours = union(list(fixed.values()) + sweep)
    # beam + both end mounts (x <= 20, |y| <= 40) at any lift, kit carriage plate / wheels
    kit_checks = (('beam / end mounts (any lift)', box(-30.0, 20.0, -40.0, 40.0, -600.0, 1200.0)),
                    ('gantry plate', box(-27.5, -21.5, -62.5, 62.5, -105.0, 20.0)),
                    ('V-wheels', union([box(-16.0, 0.5, 38.0, 62.0, -105.0, 20.0), box(-16.0, 0.5, -62.0, -38.0, -105.0, 20.0)])))
    if layout == 'prototype_mono_arm':           # turned mast: the kit is checked in the carriage frame by mono_holder.check()
        kit_checks = ()
    for nm, sol in kit_checks:
        v = (ours ^ sol).volume()
        if v > 0.1: res.append(f'camera mount x {nm}: {v:.1f} mm3')
    # the mount under it (holder + arm bases / mono ring: fixed parts, and the rotor + tray all the way round)
    env, rot = mount_context(layout)
    for nm, sol in env.items():
        v = (ours ^ sol).volume()
        if v > 0.1: res.append(f'camera mount x {nm}: {v:.1f} mm3')
    if rot is not None:
        worst = max(((ours ^ xf(rot, Rz(a))).volume(), a) for a in range(0, 360, 10))
        if worst[0] > 0.1: res.append(f'camera mount x mono rotor / tray at {worst[1]} deg: {worst[0]:.1f} mm3')
        info.append(f'mono rotor + cable tray all the way round: closest {worst[0]:.2f} mm3')
    # the mast's bottom flange sits on the mount's insert face
    mast = fixed[[k for k in names if k.startswith('mast')][0]]
    z0 = MOUNT[layout]['z']
    seat = (union(list(env.values())) ^ box(MX - 20, MX + 20, -22, 22, z0 - 0.5, z0)).volume()
    info.append(f'{layout}: mount face at z {z0}: {seat / 1000:.2f} cm3 of mount in the 0.5 mm under the flange (seat area ~{seat / 0.5:.0f} mm2 of 1760)')
    # pitch sweep: cradle + camera + USB plug against the head, the strap, the servo and the mast
    still = union([fixed['head'], fixed['servo_strap'], CONTEXT['servo'] - xf(along(cyl(11.0, -100, 100), 'y'), head_frame(zh)), mast])
    free = [(d, (pitched(turning, d, zh) ^ still).volume()) for d in range(-40, 121, 5)]
    lo = min(d for d, v in free if all(vv <= 0.5 for dd, vv in free if d <= dd <= 0))
    hi = max(d for d, v in free if all(vv <= 0.5 for dd, vv in free if 0 <= dd <= d))
    info.append(f'pitch clear from {lo} to {hi} deg (camera, cradle, USB plug + cable against the head, servo and mast); limits {PITCH}')
    if lo > PITCH[0] or hi < PITCH[1]: res.append(f'pitch range {PITCH} not clear (clear {lo}..{hi})')
    lens = head_frame(zh) @ T(-CAM['axis_x'], 0, 0) @ np.array([*CAM['lens'], 1.0])
    info.append(f'lens at pitch 0: {lens[2]:.1f} mm over the carriage origin, {lens[0]:.1f} mm in front of the column axis')
    return res, info


# ------------------------------------------------------------------ export
def _write(path, solid):
    from stlio import write_stl
    V, F = print_mesh(solid); write_stl(path, V, F)


def export(out):
    for d in ('print_ready_stl', 'assembly_stl', 'assembly_stl/context'):
        os.makedirs(os.path.join(out, d), exist_ok=True)
        for f in os.listdir(os.path.join(out, d)):
            if f.endswith('.stl'): os.remove(os.path.join(out, d, f))
    rows, fast = [], collections.Counter()
    build_all('prototype_mono_ring'); ring_mast = dict(PARTS[f"mast_{int(MOUNT['prototype_mono_ring']['L'])}"])
    build_all('prototype_mono_arm'); mono_mast = dict(PARTS[f"mast_{int(MOUNT['prototype_mono_arm']['L'])}"])
    for m_ in (ring_mast, mono_mast):                    # back to the mast's own frame (lower flange face at z 0)
        m_['solid'] = m_['solid'].translate((0, 0, -m_['solid'].bounding_box()[2]))
    build_all('prototype')
    order = [f"mast_{int(MOUNT['prototype']['L'])}", 'mono', 'ring', 'head', 'servo_strap', 'camera_cradle']
    for i, nm in enumerate(order, 1):
        if nm == 'mono':
            nm = f"mast_{int(MOUNT['prototype_mono_arm']['L'])}_mono"; p = mono_mast
        elif nm == 'ring':
            continue                                     # C03 = the parked ring robot's mast: no longer exported (2026-12-23)
        else:
            p = PARTS[nm]
        num = f'C{i:02d}_{nm}'
        _write(os.path.join(out, 'assembly_stl', num + '.stl'), p['solid'])
        s = p['solid']
        if nm == 'camera_cradle': s = xf(CONTEXT['cradle_C'], Ry(90))             # back plate down
        if nm == 'servo_strap': s = xf(s, Rx(90))
        if nm.startswith('mast'): s = xf(s, p['print_rot'])                        # lying on its front face
        bb = s.bounding_box(); s = s.translate((-(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2, -bb[2])); bb = s.bounding_box()
        _write(os.path.join(out, 'print_ready_stl', num + '.stl'), s)
        rows.append(dict(file=num + '.stl', part=nm, material=p['material'], size_mm=f'{bb[3]-bb[0]:.1f} x {bb[4]-bb[1]:.1f} x {bb[5]-bb[2]:.1f}',
                         volume_cm3=round(p['solid'].volume() / 1000, 1), note=p['note']))
        if nm.startswith('mast') and (p is mono_mast or p is ring_mast): continue   # one robot's set: count the dual mast only
        for it in p['reg'].items:
            fast[(it['kind'], it['size'], it['length'], it['note'])] += 1
    fast[('servo', 'Feetech STS3215 7.4 V', '', 'camera pitch')] = 1
    fast[('camera', CAM['name'], '', 'scene camera (+ its USB-C cable)')] = 1
    _write(os.path.join(out, 'assembly_stl', 'context', 'pitch_servo_STS3215.stl'), CONTEXT['servo'])
    _write(os.path.join(out, 'assembly_stl', 'context', f'{CAMERA}_envelope.stl'), pitched(union([CONTEXT['cam_body_C'], CONTEXT['cam_plug_C']]), 0, CONTEXT['zh']))
    with open(os.path.join(out, 'printed_parts.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    with open(os.path.join(out, 'fasteners.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['kind', 'size', 'length_mm', 'qty', 'where'])
        for (k, s, L, n), q in sorted(fast.items(), key=lambda t: (str(t[0][1]), t[0][0], str(t[0][2]))):
            w.writerow([k, s, L, q, n])
    render(os.path.join(out, 'preview_scene_cam.png'))
    print(f'exported {len(rows)} parts to {out}')


def render(path):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    BG = (0.906, 0.922, 0.941)
    camE = camera_mesh_C()

    def tris_of(s):
        m = s.to_mesh(); return np.asarray(m.vert_properties)[:, :3][np.asarray(m.tri_verts)]

    def draw(ax, items, el, az, title, lim):
        r_ = lim[1]
        from render_robot import subdivide
        T_, C_ = [], []
        for t, c in items:
            t = subdivide(t, 12.0 if r_ > 120 else 6.0)
            T_.append(t); C_.append(np.tile(np.r_[c[:3]], (len(t), 1)))
        T_ = np.vstack(T_); C_ = np.vstack(C_)
        N = np.cross(T_[:, 1] - T_[:, 0], T_[:, 2] - T_[:, 0]); N /= np.linalg.norm(N, axis=1, keepdims=True) + 1e-12
        Ld = np.array([math.cos(math.radians(el + 25)) * math.cos(math.radians(az + 30)), math.cos(math.radians(el + 25)) * math.sin(math.radians(az + 30)), math.sin(math.radians(el + 25))])
        sh = 0.35 + 0.65 * np.abs(N @ Ld)
        ax.add_collection3d(Poly3DCollection(T_, facecolors=np.c_[C_ * sh[:, None], np.ones(len(sh))], edgecolor='none'))
        c, r = lim
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
        ax.view_init(el, az); ax.set_proj_type('ortho'); ax.set_axis_off(); ax.set_title(title, fontsize=13); ax.set_facecolor(BG)

    def scene(layout, deg):
        build_all(layout); zh = CONTEXT['zh']
        G = head_frame(zh) @ Ry(deg) @ T(-CAM['axis_x'], 0, 0)
        P = camE.reshape(-1, 3); P = (G[:3, :3] @ P.T).T + G[:3, 3]
        items = [(tris_of(p['solid']), p['color']) for k, p in PARTS.items() if k != 'camera_cradle']
        items += [(tris_of(CONTEXT['servo']), (0.12, 0.12, 0.14)), (P.reshape(-1, 3, 3), (0.15, 0.15, 0.17)),
                  (tris_of(pitched(CONTEXT['cradle_C'], deg, zh)), PARTS['camera_cradle']['color'])]
        return items, zh

    kit = lift_kit()
    fig = plt.figure(figsize=(21, 9), facecolor=BG)
    # two-arm: dual holder + both arm bases
    import dual_holder as DH
    DH.build_all()
    dual_mount = [(tris_of(DH.PARTS['holder_left']['solid']), DH.PARTS['holder_left']['color']),
                  (tris_of(DH.PARTS['holder_right']['solid']), DH.PARTS['holder_right']['color']),
                  (tris_of(DH.CONTEXT['bases']), (0.93, 0.55, 0.20))]
    cam, zh = scene('prototype', 20)
    draw(fig.add_subplot(1, 3, 1, projection='3d'), kit + dual_mount + cam, 16, -55,
         f"two-arm robot: mast {int(MOUNT['prototype']['L'])} on the holder's front bridge", (np.array([20.0, 0.0, 150.0]), 175.0))
    # one-arm (official since 2026-11-23): the short mast turned 90 deg on the mono holder's bar over the arm (2026-11-24)
    import mono_holder as MH
    MH.build_all()
    mono_mount = [(tris_of(xf(MH.PARTS['holder']['solid'], np.linalg.inv(MH.MAST_T))), MH.PARTS['holder']['color']),
                  (tris_of(xf(MH.CONTEXT['base'], np.linalg.inv(MH.MAST_T))), (0.93, 0.55, 0.20))]
    kit_m = [(np.einsum('ij,ntj->nti', np.linalg.inv(MH.MAST_T)[:3, :3], t) + np.linalg.inv(MH.MAST_T)[:3, 3], c) for t, c in kit]
    cam, zh = scene('prototype_mono_arm', 20)
    draw(fig.add_subplot(1, 3, 2, projection='3d'), kit_m + mono_mount + cam, 16, -55,
         f"one-arm robot: mast {int(MOUNT['prototype_mono_arm']['L'])} on the mono holder's bar over the arm", (np.array([40.0, 40.0, 120.0]), 230.0))
    # head close-up, tilted down
    cam, zh = scene('prototype', 55)
    draw(fig.add_subplot(1, 3, 3, projection='3d'), cam, 20, -40, 'head: STS3215 pitch, camera 55 deg down',
         (np.array([MX, -15.0, zh + HEAD_AXIS - 10.0]), 90.0))
    plt.subplots_adjust(left=0, right=1, bottom=0, top=0.93, wspace=-0.05)
    plt.savefig(path, dpi=90, facecolor=BG); plt.close(fig)


if __name__ == '__main__':
    import scene_cam as SC
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    out = args[0] if args else os.path.join('..', '..', 'CAD', 'scene_cam')
    bad = []
    for lay in ('prototype', 'prototype_mono_arm', 'prototype_mono_ring'):
        SC.build_all(lay)
        res, info = SC.check(lay)
        for line in info: print(line)
        bad += res
    print('problems:', bad if bad else 'none')
    if '--no_export' not in sys.argv: SC.export(out)
