"""Build package for the EasyMech draft robot (layout prototype_mono_easymech): the parts we add to the bought EasyMech
chassis, made from the same numbers as the URDF (urdf_build.py EM_*), so the real robot matches the sim.

    python3 easymech_build.py ../../CAD/easymech_build        (about 1 min: imports urdf_build, renders 4 pictures)

Writes:
  foot_plate_aluminium_8mm.dxf + holes_foot_plate.csv   laser / waterjet service (8 mm aluminium)
  tote_plywood_6mm.dxf + tote_panels.csv                CNC service (6 mm birch plywood, finger joints, glue only)
  print/*.stl                                           PETG prints: corner lidar plate + guard (x2 each), electronics box + lid, 2 front struts
  drawing_*.png, layout_*.png                           drawings and where everything goes (from the URDF)
  shopping_list.csv, checks.txt                         what to buy; the geometry checks of this package
The README.md next to them is written by hand.

Robot frame: x forward (the arm's working side), y left, z up, origin on the floor under the chassis centre. mm below.
"""
import csv, math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import shutil, tempfile                                  # noqa: E402
_argv, _tmp = sys.argv[:], tempfile.mkdtemp()           # urdf_build is a script: importing it writes a whole package to
sys.argv = [_argv[0], _tmp]                              # sys.argv[1] -> point it at a temp folder, keep only its numbers
import urdf_build as U                                  # noqa: E402  (builds the arm once: ~20 s)
sys.argv = _argv; shutil.rmtree(_tmp, ignore_errors=True)
from lib import box, cyl, union, xf, T, Rx, Ry, Rz, print_mesh, CS, M   # noqa: E402
from stlio import write_stl                              # noqa: E402

MM = 1000.0
EM = U.EM
TOP = EM['TOP'] * MM                                     # 168: top plate surface
RAIL_FRONT_X = (EM['L'] / 2 - 0.01) * MM                 # 265: top frame front rail (2020) centre line
RAIL_CROSS_X = (EM['L'] / 2 - 0.11) * MM                 # 165: cross rail 100 mm in
RAIL_SIDE_Y = (EM['W'] / 2 - 0.01) * MM                  # 180: side rails (+-)
RAIL_TOP_Z = TOP - EM['TPL'] * MM                        # 165: rail top face (under the 3 mm top plate)
FOOT = {k: (tuple(v * MM for v in U.EM_FOOT[k]) if isinstance(U.EM_FOOT[k], tuple) else U.EM_FOOT[k] * MM) for k in U.EM_FOOT}
POST = dict(x=(185.0, 225.0), y=(-182.0, -142.0), z=(U.EM_POST['z0'] * MM, U.EM_POST['z1'] * MM))   # 4040 (urdf post_4040)
BEAM_X, BEAM_CLOSED_Y = (165.0, 245.0), -142.0           # C-Beam 80 along x, closed face toward -y (urdf column bbox)
BEAM_BOT = (U.CB_Z0 + U.EM_DZ) * MM                      # 293: bottom of the beam extrusion
MOTOR = dict(x=(176.8, 233.2), y=(-137.7, -81.3), z=(185.0, 261.6))   # NEMA 23 under the beam (urdf column bbox)
EBOX = dict(x=tuple(v * MM for v in U.EM_EBOX['x']), y=tuple(v * MM for v in U.EM_EBOX['y']), h=U.EM_EBOX['h'] * MM,
            notch=tuple(v * MM for v in U.EM_EBOX['notch']))
LID = U.EM_LIDAR; LB = U.EM_LIDAR_BRK; LG = U.EM_LIDAR_GUARD
TOTE = U.EM_TOTE
PLY = 6.0                                                # tote plywood
BRK40 = 20.0                                             # 40-series L bracket: bolt 20 mm from the post face (CHECK the bought one)


# ================================================================== foot plate
def foot_holes():
    """[(x, y, kind, note)] robot frame mm. 'rail': Ø5.5 through plate + top plate into a T-nut in the rail under it;
    'slot': 5.5 x 12 along x for a post bracket bolt (into a rail T-nut, or a nut + washer under the top plate)."""
    h = [(RAIL_FRONT_X, -120.0, 'rail', 'front rail'), (RAIL_FRONT_X, -70.0, 'rail', 'front rail'),
         (RAIL_CROSS_X, -120.0, 'rail', 'cross rail'), (RAIL_CROSS_X, -70.0, 'rail', 'cross rail'),
         (FOOT['x'][0] + 10.0, -RAIL_SIDE_Y, 'rail', 'right side rail')]
    for y in (POST['y'][0] + 10, POST['y'][1] - 10):     # 2 bolts per bracket, 10 mm either side of the post's middle
        h.append((POST['x'][0] - BRK40, y, 'slot', 'rear post bracket -> cross rail T-nut'))
        h.append((POST['x'][1] + BRK40, y, 'slot', 'front post bracket -> nut + washer under the top plate'))
    return h


def to_page_plate(x, y):
    """robot -> plate drawing (mm): seen from above, robot front at the top, origin the plate's rear-left corner."""
    return FOOT['y'][1] - y, x - FOOT['x'][0]


def dxf_write(path, ents):
    L = ['0', 'SECTION', '2', 'HEADER', '9', '$INSUNITS', '70', '4', '9', '$MEASUREMENT', '70', '1', '0', 'ENDSEC',
         '0', 'SECTION', '2', 'ENTITIES']
    for e in ents:
        if e[0] == 'line':
            (x1, y1), (x2, y2) = e[1], e[2]
            L += ['0', 'LINE', '8', 'CUT', '10', f'{x1:.3f}', '20', f'{y1:.3f}', '30', '0', '11', f'{x2:.3f}', '21', f'{y2:.3f}', '31', '0']
        elif e[0] == 'circle':
            L += ['0', 'CIRCLE', '8', 'CUT', '10', f'{e[1][0]:.3f}', '20', f'{e[1][1]:.3f}', '30', '0', '40', f'{e[2]:.3f}']
        elif e[0] == 'arc':
            L += ['0', 'ARC', '8', 'CUT', '10', f'{e[1][0]:.3f}', '20', f'{e[1][1]:.3f}', '30', '0', '40', f'{e[2]:.3f}',
                  '50', f'{e[3]:.3f}', '51', f'{e[4]:.3f}']
        elif e[0] == 'poly':                             # closed polyline as lines
            P = e[1]
            for i in range(len(P)):
                (x1, y1), (x2, y2) = P[i], P[(i + 1) % len(P)]
                L += ['0', 'LINE', '8', 'CUT', '10', f'{x1:.3f}', '20', f'{y1:.3f}', '30', '0', '11', f'{x2:.3f}', '21', f'{y2:.3f}', '31', '0']
    L += ['0', 'ENDSEC', '0', 'EOF']
    open(path, 'w').write('\n'.join(L) + '\n')


def rounded_rect(x0, y0, x1, y1, r):
    return [('line', (x0 + r, y0), (x1 - r, y0)), ('line', (x1, y0 + r), (x1, y1 - r)), ('line', (x1 - r, y1), (x0 + r, y1)),
            ('line', (x0, y1 - r), (x0, y0 + r)), ('arc', (x1 - r, y0 + r), r, 270, 360), ('arc', (x1 - r, y1 - r), r, 0, 90),
            ('arc', (x0 + r, y1 - r), r, 90, 180), ('arc', (x0 + r, y0 + r), r, 180, 270)]


def slot_v(cx, cy, w, l):
    """obround slot along page Y (= robot x)."""
    r, d = w / 2, (l - w) / 2
    return [('line', (cx - r, cy - d), (cx - r, cy + d)), ('line', (cx + r, cy - d), (cx + r, cy + d)),
            ('arc', (cx, cy + d), r, 0, 180), ('arc', (cx, cy - d), r, 180, 360)]


def foot_plate(out):
    W, H = FOOT['y'][1] - FOOT['y'][0], FOOT['x'][1] - FOOT['x'][0]
    ents = rounded_rect(0, 0, W, H, 5.0); rows = []
    for x, y, k, note in foot_holes():
        X, Y = to_page_plate(x, y)
        if k == 'rail':
            ents.append(('circle', (X, Y), 2.75)); size = 'Ø5.5'
        else:
            ents += slot_v(X, Y, 5.5, 12.0); size = 'slot 5.5 x 12 (front-back)'
        rows.append((note, size, round(X, 1), round(Y, 1)))
    dxf_write(os.path.join(out, 'foot_plate_aluminium_8mm.dxf'), ents)
    with open(os.path.join(out, 'holes_foot_plate.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['what', 'size (mm)', 'X from the left edge (mm)', 'Y from the rear edge (mm)']); w.writerows(rows)
    return ents, (W, H), rows


# ================================================================== tote (6 mm plywood, finger joints)
def tote_dims():
    x0, x1 = TOTE['x'][0] * MM - TOTE['wall'] * MM, TOTE['x'][1] * MM + TOTE['wall'] * MM      # outer, as the sim: -275..122
    y0, y1 = TOTE['y'][0] * MM - TOTE['wall'] * MM, TOTE['y'][1] * MM + TOTE['wall'] * MM   # -145 .. 190 (right wall moved in)
    z0, z1 = TOTE['z'][0] * MM, TOTE['z'][1] * MM                                             # 178 .. 368
    return dict(L=x1 - x0, W=y1 - y0, H=z1 - z0, x0=x0, x1=x1, y0=y0, y1=y1, z0=z0)


def nseg(length, pitch=30.0):
    n = max(3, int(round(length / pitch)))
    return n if n % 2 else n + 1


def finger_panel(w, h, edges):
    """Panel outline (w x h, mm) with finger joints; edges = dict(bottom, right, top, left) each 'A' (keeps even
    segments, incl. both corners), 'B' (keeps odd) or None (plain). Built as the rectangle minus notches of depth PLY,
    so the corner cubes of the box belong to exactly one panel (the A panel of both edges)."""
    cs = CS.square((w, h))
    cut = []
    for side, kind in edges.items():
        if kind is None:
            continue
        ln = w if side in ('bottom', 'top') else h
        n = nseg(ln); s = ln / n
        for i in range(n):
            if (kind == 'A' and i % 2 == 1) or (kind == 'B' and i % 2 == 0):
                a, b = i * s, (i + 1) * s
                if side == 'bottom': cut.append(CS.square((b - a, PLY)).translate((a, 0)))
                if side == 'top': cut.append(CS.square((b - a, PLY)).translate((a, h - PLY)))
                if side == 'left': cut.append(CS.square((PLY, b - a)).translate((0, a)))
                if side == 'right': cut.append(CS.square((PLY, b - a)).translate((w - PLY, a)))
    for c in cut:
        cs = cs - c
    return cs


def tote_panels():
    d = tote_dims(); L, W, H = d['L'], d['W'], d['H']
    P = {}
    # sides: along x (L) x height; vertical edges A, bottom A.  front / back: along y (W) x height; vertical B, bottom A.
    # floor: L x W, all edges B.  Segment counts follow the shared edge length, so mating edges match.
    P['side wall (x2)'] = (finger_panel(L, H, dict(bottom='A', left='A', right='A', top=None)), 2)
    P['front / back wall (x2)'] = (finger_panel(W, H, dict(bottom='A', left='B', right='B', top=None)), 2)
    P['floor'] = (finger_panel(L, W, dict(bottom='B', top='B', left='B', right='B')), 1)
    # slanted back board on two ribs (sim: tote floor rises from x_foot at 28 deg toward the back wall)
    xf_, ang = TOTE['ramp'][0] * MM, math.radians(TOTE['ramp'][1])
    run = xf_ - (d['x0'] + PLY)                          # floor foot -> inside of the back wall (~199)
    rise = run * math.tan(ang)
    P['back board'] = (CS.square((run / math.cos(ang) - 2.0, W - 2 * PLY - 1.0)), 1)
    rib = CS([[(0, 0), (run - PLY / math.sin(ang) - 1.0, 0), (0, rise - PLY / math.cos(ang))]])   # under the board: the board's
    # TOP face then follows the sim's floor line (0 at x_foot, rising 28 deg to the back wall)
    P['board rib (x2)'] = (rib, 2)
    return P, dict(run=run, rise=rise, top_z=d['z0'] + PLY + rise)


def tote_dxf(out):
    P, info = tote_panels(); ents = []; rows = []; xo = 0.0
    for name, (cs, n) in P.items():
        for k in range(n):
            b = cs.bounds()
            for poly in cs.translate((xo - b[0], -b[1])).to_polygons():
                ents.append(('poly', [tuple(p) for p in poly]))
            xo += (b[2] - b[0]) + 10.0
        b = cs.bounds(); rows.append((name, n, round(b[2] - b[0], 1), round(b[3] - b[1], 1)))
    dxf_write(os.path.join(out, 'tote_plywood_6mm.dxf'), ents)
    with open(os.path.join(out, 'tote_panels.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['panel', 'qty', 'length (mm)', 'width (mm)']); w.writerows(rows)
    return P, info, rows


# ================================================================== printed parts (mm, robot frame where placed)
def lidar_bracket():
    """Lidar plate (front-left one, robot frame mm; the rear-right one is the SAME part turned 180 deg), 8 mm, lying on
    the top plate: a disc under the lidar centred on the frame corner (sticks out 40 mm), 4 radial slots for the lidar's
    screws from below (fits most small lidars: 4 holes on a 32..64 mm circle or square; the model is not chosen yet), and
    a tab along the side rail with 2 x M5 into the rail's top slot, beside the lidar so they stay reachable."""
    B = {k: (tuple(v * MM for v in val) if isinstance(val, tuple) else val * MM) for k, val in LB.items()}
    lx, ly = LID['x'] * MM, LID['y'] * MM
    z0, z1 = B['plate_z']
    b = union([cyl(B['disc_r'], z0, z1, lx, ly), box(*B['tab_x'], *B['tab_y'], z0, z1), box(B['tab_x'][0], lx, B['tab_y'][0], ly, z0, z1)])
    cut = [cyl(2.75, z0 - 1, z1 + 1, x, B['bolt_y'], hole=True) for x in B['bolts_x']]       # M5 through the top plate
    for k in range(4):                                    # radial slots, M3 / M2.5
        a = math.radians(45 + 90 * k)
        for rr in np.arange(16.0, 32.01, 0.5):
            cut.append(cyl(1.7, z0 - 1, z1 + 1, lx + rr * math.cos(a), ly + rr * math.sin(a), n=16))
    cut.append(cyl(8.0, z0 - 1, z1 + 1, lx, ly))
    gx, gy = guard_post_xy()
    cut.append(cyl(2.1, z0 - 1, z1 + 1, gx, gy, hole=True))          # M3 x 6 insert (Ø4.2) for the guard's post, through the plate
    return b - union(cut)


def guard_post_xy():
    a = math.radians(LG['post_deg'])
    return LID['x'] * MM + LG['post_rr'] * MM * math.cos(a), LID['y'] * MM + LG['post_rr'] * MM * math.sin(a)


def lidar_guard():
    """Guard over the lidar (front-left one, robot frame mm): a 5 mm roof 5 mm over the lidar's top on one 10 mm post
    that stands on the plate's tab, toward the electronics box (the rear-right one: toward the tote), where the robot
    already blocks the lidar's view. One M3 x 55 through the post into the plate's M3 x 6 insert; head in the roof."""
    lx, ly = LID['x'] * MM, LID['y'] * MM; gx, gy = guard_post_xy()
    (r0, r1), pz = [v * MM for v in LG['roof_z']], LB['plate_z'][1] * MM
    g = union([cyl(LG['roof_r'] * MM, r0, r1, lx, ly), cyl(LG['post_r'] * MM + 2, r0, r1, gx, gy),
               cyl(LG['post_r'] * MM, pz, r0 + 0.5, gx, gy)])
    return g - union([cyl(1.7, pz - 1, r1 + 1, gx, gy, hole=True), cyl(3.0, r1 - 3, r1 + 1, gx, gy, hole=True)])


def lshape(x0, x1, y0, y1, nx, ny, z0, z1, d=0.0):
    """The electronics box outline (L: the corner x > nx, y > ny cut out for the lidar), inset by d (mm)."""
    return union([box(x0 + d, x1 - d, y0 + d, ny - d, z0, z1), box(x0 + d, nx - d, y0 + d, y1 - d, z0, z1)])


def ebox():
    """Electronics box (tray + lid) on the top plate, front-left beside the column; L-shaped: its front-left corner is cut
    out for the lidar and its plate. Floor slots over the front and cross rails (M5 into T-nuts) or Dual Lock tape; cable
    openings toward the column (lift motor) and the front (power from under the top plate, round the front edge)."""
    (x0, x1), (y0, y1), h = EBOX['x'], EBOX['y'], EBOX['h']
    nx, ny = EBOX['notch']
    z0 = TOP; zl = z0 + h - 3.0;   # tray up to zl, 3 mm lid on top
    w, fl = 2.4, 3.0
    tray = lshape(x0, x1, y0, y1, nx, ny, z0, zl) - lshape(x0, x1, y0, y1, nx, ny, z0 + fl, zl + 1, w)
    P = [(x0 + 7, y0 + 7), (x1 - 7, y0 + 7), (x0 + 7, y1 - 7), (nx - 7, y1 - 7), (x1 - 7, ny - 7)]   # lid screw posts
    tray = tray + union([cyl(5.0, z0, zl, x, y) for x, y in P])
    cut = [cyl(2.1, zl - 9, zl + 1, x, y, hole=True) for x, y in P]   # M3 x 8 inserts (Ø4.2)
    for x in (RAIL_FRONT_X, RAIL_CROSS_X):
        for y in (0.0, 120.0):
            if x < nx or y < ny - 10:
                cut.append(union([cyl(2.75, z0 - 1, z0 + fl + 1, x, y + dy, hole=True, n=24) for dy in np.arange(-4, 4.01, 0.5)]))
    cut.append(box(x0 + 30, x0 + 90, y0 - 1, y0 + w + 1, z0 + fl, z0 + fl + 22))     # toward the column: lift motor / driver
    cut.append(box(x1 - w - 1, x1 + 1, 40, 110, z0 + fl, z0 + fl + 22))              # front: power from under the plate
    for k in range(6):                                                                # vents, left wall (+y)
        if x0 + 33 + 17 * k < nx - 8:
            cut.append(box(x0 + 25 + 17 * k, x0 + 33 + 17 * k, y1 - w - 1, y1 + 1, z0 + 30, zl - 12))
    tray = tray - union(cut)
    lid = lshape(x0, x1, y0, y1, nx, ny, zl, z0 + h) + lshape(x0, x1, y0, y1, nx, ny, zl - 3, zl, w + 0.3)
    lid = lid - union([cyl(1.7, zl - 4, z0 + h + 1, x, y, hole=True) for x, y in P] +
                      [lshape(x0, x1, y0, y1, nx, ny, zl - 4, zl, 2 * w + 2)] +       # hollow lip
                      [box(x0 + 20 + 16 * k, x0 + 26 + 16 * k, y0 + 40, min(y1, ny if x0 + 26 + 16 * k > nx else y1) - 40, zl - 4, z0 + h + 1) for k in range(7)])
    lid = lid - union([cyl(5.4, zl - 4, zl, x, y) for x, y in P])   # lip clears the posts
    return tray, lid


STRUT_L, STRUT_EYE, STRUT_T = 98.0, 4.3, 8.0             # eye-to-eye = the shock's; M4 bolts; eye width: MEASURE the shock


def strut():
    """Rigid strut that replaces a front shock (same eye-to-eye), printed flat, 100 % infill."""
    s = union([cyl(7.0, 0, STRUT_T, 0, 0), cyl(7.0, 0, STRUT_T, STRUT_L, 0), box(0, STRUT_L, -5.0, 5.0, 0, STRUT_T)])
    return s - union([cyl(STRUT_EYE / 2, -1, STRUT_T + 1, 0, 0, hole=True), cyl(STRUT_EYE / 2, -1, STRUT_T + 1, STRUT_L, 0, hole=True)])


def print_parts():
    tray, lid = ebox()
    lb = lidar_bracket(); lg = lidar_guard()
    placed = {'lidar_bracket': union([lb, lg, xf(lb, Rz(180)), xf(lg, Rz(180))]), 'electronics_box': tray, 'electronics_box_lid': lid}
    # print orientation: lidar plate flat, box upright, lid upside down
    bed = {'P1_lidar_plate': lb, 'P5_lidar_guard': xf(lg, Rx(180)),
           'P2_electronics_box': tray,
           'P3_electronics_box_lid': xf(lid, Rx(180)),
           'P4_front_strut': strut()}
    out = {}
    for k, s in bed.items():
        b = s.bounding_box(); out[k] = s.translate((-b[0], -b[1], -b[2]))
    return placed, out


# ================================================================== checks
def checks(rows_tote, info):
    import urdf_fk as F
    R = F.Robot(os.path.join(HERE, '..'), 'prototype_mono_easymech')
    lines = []
    def ok(c, txt):
        lines.append(('OK   ' if c else 'FAIL ') + txt)
    # foot plate holes vs the post, motor, plate edges
    for x, y, k, note in foot_holes():
        r = 6.0 if k == 'slot' else 5.0                  # washer / head radius
        inside = FOOT['x'][0] + r <= x <= FOOT['x'][1] - r and FOOT['y'][0] + r <= y <= FOOT['y'][1] - r
        off_post = not (POST['x'][0] - r < x < POST['x'][1] + r and POST['y'][0] - r < y < POST['y'][1] + r)
        ok(inside and off_post, f'foot plate hole ({x:.0f}, {y:.0f}) {note}: inside the plate, head clear of the post')
    ok(MOTOR['z'][0] - (TOP + FOOT['t']) >= 5.0, f'lift motor {MOTOR["z"][0] - TOP - FOOT["t"]:.1f} mm over the foot plate (bolt heads 3 mm)')
    ok(POST['y'][0] >= FOOT['y'][0], f'post inside the plate (outer face y {POST["y"][0]:.0f}, plate edge {FOOT["y"][0]:.0f})')
    ok(abs(POST['y'][1] - BEAM_CLOSED_Y) < 0.1, 'post against the C-Beam closed face')
    ok(POST['z'][1] - BEAM_BOT >= 120, f'post overlaps the beam by {POST["z"][1] - BEAM_BOT:.0f} mm (2 rows of brackets)')
    # corner lidar plates + lidars vs the chassis: no overlap, >= 3 mm from the chassis (shifted 3 mm every way)
    import itertools
    W0 = R.fk({'lift': 0}); body = []
    for nm, l in R.links.items():
        if nm.startswith(('base_body', 'wheel')):
            for v in l.findall('visual'):
                if (v.get('name') or '').split('__')[0] in ('frame_2020', 'top_plate', 'foot_plate'):
                    continue                             # the web bolts to the side rail, under the top plate's edge (the
                                                         # right one 3 mm under the foot plate, top plate between)
                body.append((nm.split('_roller')[0], (v.get('name') or '').split('__')[0], F.xf(R.geom(v.find('geometry')), W0[nm] @ F.org(v)).scale((MM, MM, MM))))
    lb = lidar_bracket() + lidar_guard(); worst = set()
    for brk in (lb, xf(lb, Rz(180))):
        for d_ in itertools.product((-3.0, 0.0, 3.0), repeat=3):
            t_ = brk.translate(d_)
            worst |= {(b, n) for b, n, s_ in body if (t_ ^ s_).volume() > 1e-3}
    ok(not worst, f'corner lidar plates + guards >= 3 mm from the chassis, wheels and electronics box{"" if not worst else ": " + str(sorted(worst))}')
    wheel_top = (EM['R'] * 2) * MM
    ok(LID['z0'] * MM - wheel_top >= 15, f'lidar base {LID["z0"] * MM - wheel_top:.0f} mm over the wheel tops')
    ok(abs(LB['plate_z'][1] - LID['z0']) < 1e-6 and abs(LB['plate_z'][0] - EM['TOP']) < 1e-6, 'lidar plate on the top plate, lidar on the plate')
    out_ = max(LID['x'] + LB['disc_r'] - EM['L'] / 2, LID['y'] + LB['disc_r'] - EM['W'] / 2) * MM
    ok(out_ <= 50, f'lidar plate sticks out {out_:.0f} mm past the frame (limit 50)')
    gap_t = (LID['y'] - LID['r']) * MM - (-(TOTE['y'][0] - TOTE['wall'])) * MM
    ok(gap_t >= 5, f'rear-right lidar {gap_t:.0f} mm from the tote wall')
    gx, gy = guard_post_xy()
    ok(LG['roof_z'][0] * MM - (LID['z0'] + LID['h']) * MM >= 4, f'guard roof {LG["roof_z"][0] * MM - (LID["z0"] + LID["h"]) * MM:.0f} mm over the lidar top')
    ok(math.hypot(gx - LID['x'] * MM, gy - LID['y'] * MM) - LG['post_r'] * MM - LID['r'] * MM >= 2, 'guard post clear of the lidar')
    seat = LG['roof_z'][1] * MM - 3.0; tip = seat - 55.0; pz0, pz1 = [v * MM for v in LB['plate_z']]     # M3 x 55, head 3 mm deep in the roof
    ok(pz1 - max(tip, pz1 - 6.0) >= 5.0 and tip >= pz0, f'guard screw M3 x 55: {pz1 - max(tip, pz1 - 6.0):.0f} mm in the 6 mm insert, tip {tip - pz0:.0f} mm over the top plate')
    for bxp in LB['bolts_x']:
        ok(math.hypot(bxp * MM - gx, LB['bolt_y'] * MM - gy) - LG['post_r'] * MM - 4.5 >= 2, f'plate bolt at x {bxp * MM:.0f} clear of the guard post')
    tg = (-(TOTE['y'][0] - TOTE['wall']) - LID['y']) * MM                                     # tote wall vs rear guard roof
    ok(math.hypot(0, tg) >= (LG['roof_r'] * MM + 3), f'rear guard roof {abs(tg) - LG["roof_r"] * MM:.0f} mm from the tote wall')
    for bxp in LB['bolts_x']:
        ok(math.hypot(bxp - LID['x'], LB['bolt_y'] - LID['y']) * MM - 4.5 >= LID['r'] * MM, f'plate bolt at x {bxp * MM:.0f} reachable beside the lidar')
    # electronics box vs foot plate, tote, column
    d = tote_dims()
    ok(EBOX['x'][0] - d['x1'] >= 2, f'box {EBOX["x"][0] - d["x1"]:.0f} mm in front of the tote')
    ok(EBOX['y'][0] - FOOT['y'][1] >= 2 and EBOX['y'][0] - MOTOR['y'][1] >= 2,
       f'box {EBOX["y"][0] - FOOT["y"][1]:.0f} mm from the foot plate, {EBOX["y"][0] - MOTOR["y"][1]:.0f} mm from the lift motor')
    ok(d['x1'] <= FOOT['x'][0] - 2, f'tote {FOOT["x"][0] - d["x1"]:.0f} mm behind the foot plate')
    ok(abs(info['top_z'] - U.MH.tote_floor_z(TOTE, TOTE['x'][0], 0) * MM) < 3,
       f'back board top z {info["top_z"]:.0f} vs sim {U.MH.tote_floor_z(TOTE, TOTE["x"][0], 0) * MM:.0f}')
    # field of view of the two corner lidars in the scan plane (URDF bodies, lift 0)
    W = R.fk({'lift': 0}); z = W['lidar_front_left_scan'][2, 3]; segs = []
    for nm, l in R.links.items():
        if nm.startswith('lidar_') and not any((v.get('name') or '').startswith('lidar_guard') for v in l.findall('visual')):
            continue
        for v in l.findall('visual'):
            if nm.startswith('lidar_') and not (v.get('name') or '').startswith('lidar_guard'):
                continue                                     # the lidars' own bodies, plates; their guard posts DO count
            s = F.xf(R.geom(v.find('geometry')), W[nm] @ F.org(v)); bb = s.bounding_box()
            if bb[2] <= z <= bb[5]:
                for poly in s.slice(z).to_polygons():
                    P = np.asarray(poly); segs += [(P[i], P[(i + 1) % len(P)]) for i in range(len(P))]
    A = np.array([s_[0] for s_ in segs]); B = np.array([s_[1] for s_ in segs]); E_ = B - A
    def vis(Lc, Pt):
        dv = Pt - Lc; o = A - Lc; den = dv[0] * E_[:, 1] - dv[1] * E_[:, 0]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (o[:, 0] * E_[:, 1] - o[:, 1] * E_[:, 0]) / den; u = (o[:, 0] * dv[1] - o[:, 1] * dv[0]) / den
        return not ((np.abs(den) > 1e-12) & (t > 0) & (t < 1) & (u >= 0) & (u <= 1)).any()
    Ls = [W[n][:2, 3] for n in ('lidar_front_left_scan', 'lidar_rear_right_scan')]
    own = [sum(vis(Lc, Lc + 3 * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])) for a in range(360)) for Lc in Ls]
    ring = []
    for r_ in (0.5, 1.0, 2.0):
        pts = [np.array([r_ * math.cos(math.radians(a)), r_ * math.sin(math.radians(a))]) for a in range(360)]
        ring.append(100 * np.mean([any(vis(Lc, p) for Lc in Ls) for p in pts]))
    front = [np.array([x_, y_]) for x_ in np.arange(0.30, 1.305, 0.01) for y_ in np.arange(-0.60, 0.605, 0.01)]
    blind = sum(not any(vis(Lc, p) for Lc in Ls) for p in front)
    ok(blind == 0, f'no blind spot in front of the robot (x 0.30..1.30, y +-0.60, 1 cm grid): {blind} cm2 blind')
    lines.append(f'INFO lidars: front-left sees {own[0]} deg, rear-right {own[1]} deg; together they cover {ring[0]:.0f} / '
                 f'{ring[1]:.0f} / {ring[2]:.0f} % of a circle round the robot at 0.5 / 1 / 2 m')
    return lines


# ================================================================== drawings
def drawings(out, plate_ents, plate_wh, plate_rows, P, info):
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Arc
    def draw(ax, ents, col='k'):
        for e in ents:
            if e[0] == 'line':
                ax.plot([e[1][0], e[2][0]], [e[1][1], e[2][1]], col, lw=1)
            elif e[0] == 'circle':
                ax.add_patch(plt.Circle(e[1], e[2], fill=False, color=col, lw=1))
            elif e[0] == 'arc':
                ax.add_patch(Arc(e[1], 2 * e[2], 2 * e[2], theta1=e[3], theta2=e[4], color=col, lw=1))
            elif e[0] == 'poly':
                Q = np.array(e[1] + [e[1][0]]); ax.plot(Q[:, 0], Q[:, 1], col, lw=1)
    # foot plate
    fig, ax = plt.subplots(figsize=(9, 9)); W, H = plate_wh
    draw(ax, plate_ents)
    for i, (note, size, X, Y) in enumerate(plate_rows):
        ax.annotate(f'{i + 1}', (X, Y), (X + 7, Y + 5), fontsize=10, color='tab:blue')
    for X0, Y0, X1, Y1, c, t in ((*[v for v in (FOOT['y'][1] - POST['y'][1], POST['x'][0] - FOOT['x'][0])],
                                  FOOT['y'][1] - POST['y'][0], POST['x'][1] - FOOT['x'][0], 'tab:red', '4040 post'),
                                 (FOOT['y'][1] - MOTOR['y'][1], MOTOR['x'][0] - FOOT['x'][0], FOOT['y'][1] - MOTOR['y'][0],
                                  MOTOR['x'][1] - FOOT['x'][0], 'tab:gray', 'lift motor (above)')):
        ax.add_patch(plt.Rectangle((X0, Y0), X1 - X0, Y1 - Y0, fill=False, ls='--', color=c)); ax.text(X0 + 2, Y1 + 2, t, color=c, fontsize=9)
    ax.set_aspect('equal'); ax.set_xlim(-15, W + 15); ax.set_ylim(-15, H + 25); ax.grid(alpha=0.3)
    ax.set_title(f'Foot plate, 8 mm aluminium, {W:.0f} x {H:.0f} mm, corners R5 (seen from above; robot front at the top)\n'
                 'holes: ' + '; '.join(f'{i + 1} {r[1]} at ({r[2]}, {r[3]})' for i, r in enumerate(plate_rows[:5])) + '\n' +
                 '; '.join(f'{i + 6} {r[1].split(" (")[0]} at ({r[2]}, {r[3]})' for i, r in enumerate(plate_rows[5:])), fontsize=8)
    ax.set_xlabel('X from the left edge (mm)'); ax.set_ylabel('Y from the rear edge (mm)')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'drawing_foot_plate.png'), dpi=110); plt.close(fig)
    # tote panels
    fig, axs = plt.subplots(1, len(P), figsize=(4.2 * len(P), 5))
    for ax, (name, (cs, n)) in zip(axs, P.items()):
        b = cs.bounds()
        for poly in cs.to_polygons():
            Q = np.array(list(poly) + [poly[0]]); ax.fill(Q[:, 0], Q[:, 1], color=(0.86, 0.74, 0.52)); ax.plot(Q[:, 0], Q[:, 1], 'k', lw=0.8)
        ax.set_aspect('equal'); ax.set_title(f'{name}\n{b[2] - b[0]:.0f} x {b[3] - b[1]:.0f} mm', fontsize=10); ax.grid(alpha=0.3)
    fig.suptitle(f'Tote, 6 mm birch plywood (finger joints, wood glue). Back board at {TOTE["ramp"][1]:.0f} deg on 2 ribs, '
                 f'top {info["top_z"] - tote_dims()["z0"]:.0f} mm over the tote bottom', fontsize=12)
    fig.tight_layout(); fig.savefig(os.path.join(out, 'drawing_tote_panels.png'), dpi=90); plt.close(fig)


def layout_pictures(out, placed):
    """Where everything goes (from the URDF), as in the layout preview the user checked."""
    import urdf_fk as F
    from lib import mesh_arrays
    _a = sys.argv[:]; sys.argv = [sys.argv[0], os.path.join(HERE, '..', '..', 'CAD', 'SCARA_arm')]
    import arm_assembly_guide as AG
    sys.argv = _a
    R = F.Robot(os.path.join(HERE, '..'), 'prototype_mono_easymech')
    W = R.fk({'lift': 0.25, 'left_shoulder_pan': 0.1745, 'left_elbow_pan': 1.9199, 'left_wrist_pan': 1.0472})
    ALU, DARK = (0.72, 0.74, 0.78), (0.30, 0.31, 0.34)
    COL = {'frame_2020': ALU, 'suspension': ALU, 'bottom_plate': DARK, 'top_plate': DARK, 'wheel': (0.25, 0.25, 0.27),
           'drive_motor': (0.95, 0.55, 0.15), 'batt': (0.35, 0.75, 0.35), 'drv': (0.30, 0.50, 0.90),
           'electronics_box': (0.62, 0.38, 0.85), 'foot_plate': (0.90, 0.25, 0.25), 'post_4040': (0.90, 0.25, 0.25),
           'lidar': (0.10, 0.75, 0.80), 'lidar_bracket': (0.95, 0.85, 0.30), 'tote': (0.86, 0.74, 0.52),
           'column': (0.80, 0.80, 0.82), 'carriage': (0.55, 0.70, 0.90), 'arm': (0.80, 0.84, 0.90), 'estop': (0.9, 0.1, 0.1)}
    def key(link, vname):
        if vname == 'lidar_guard': return 'lidar_bracket'   # drawn from the printed plate + guard meshes
        if vname: return vname
        if link.startswith('wheel'): return 'wheel'
        if link in ('column', 'top_beam'): return 'column'
        if link in ('tote', 'estop'): return link
        if link in ('carriage', 'scene_mast', 'scene_camera'): return 'carriage'
        return 'arm' if link.startswith('left_') else 'other'
    parts = {}
    for nm, l in R.links.items():
        for v in l.findall('visual'):
            k = key(nm, (v.get('name') or '').split('__')[0] or None)
            if k in ('electronics_box', 'lidar_bracket'):
                continue                                  # drawn from the real printed parts below
            P, Tr = mesh_arrays(F.xf(R.geom(v.find('geometry')), W[nm] @ F.org(v)))
            parts.setdefault(k, []).append(P[Tr] * MM)
    for k, s in (('electronics_box', placed['electronics_box'] + placed['electronics_box_lid']), ('lidar_bracket', placed['lidar_bracket'])):
        P, Tr = mesh_arrays(s); parts[k] = [P[Tr]]
    parts = {k: np.vstack(v) for k, v in parts.items()}
    LBL = {'electronics_box': 'Electronics box (print P2 + P3)\ncomputer + lift driver + USB hub', 'foot_plate': 'Foot plate, 8 mm aluminium\n(laser cut)',
           'post_4040': '4040 post, holds the C-Beam', 'lidar': 'Corner lidar (x2: front-left, rear-right)\nscan plane 206 mm, above the wheels', 'lidar_bracket': 'Lidar plate + guard (P1 + P5, x2)\non the top plate corner',
           'tote': 'Tote, 6 mm plywood (CNC)\nslanted back board inside', 'column': 'C-Beam lift column', 'carriage': 'Carriage + scene camera',
           'arm': 'SCARA arm (folded)', 'batt': 'Battery (under the top plate)', 'drv': 'Motor drivers, fuses, DC-DC\n(under the top plate)',
           'drive_motor': 'Drive motor (x4)', 'wheel': '152 mm mecanum wheel (x4)', 'frame_2020': 'EasyMech 2020 frame', 'estop': 'E-stop'}
    leg = [(COL['foot_plate'], 'column mount'), (COL['electronics_box'], 'electronics box'), (COL['lidar'], 'lidar'),
           (COL['lidar_bracket'], 'lidar plate + guard'), (COL['batt'], 'battery'), (COL['drv'], 'drivers'), (COL['tote'], 'tote')]
    def pic(name, keys, az, el, ttl, sub, labels):
        items = [(k, parts[k], COL.get(k, (0.6, 0.6, 0.6))) for k in keys if k in parts]
        im, anc, _ = AG.render(items, az, el)
        AG.callouts(im, [(anc[k], LBL[k], None) for k in labels if k in anc]); AG.title(im, ttl, sub); AG.legend(im, leg)
        im.save(os.path.join(out, name))
    ALL = list(parts)
    pic('layout_1_overview.png', ALL, 35, 28, 'EasyMech robot: where everything goes',
        'Front-left view (front = the side the arm works on). The parts of this package are coloured.',
        ['electronics_box', 'foot_plate', 'post_4040', 'tote', 'column', 'carriage', 'arm', 'wheel', 'estop', 'lidar'])
    pic('layout_2_under_top_plate.png', [k for k in ALL if k not in ('top_plate', 'tote', 'arm', 'carriage', 'electronics_box')], 30, 55,
        'Under the top plate (top plates, tote and arm hidden)',
        'Battery at the rear (evens the wheel loads), drivers in front of it; the lidars sit on the frame corners, above the wheels.',
        ['batt', 'drv', 'lidar', 'lidar_bracket', 'foot_plate', 'post_4040', 'drive_motor', 'frame_2020'])
    pic('layout_3_top.png', ALL, 0, 89.5, 'Top view (robot front at the bottom)',
        'The arm folds for travel above the electronics box; the tote takes the rear two thirds of the deck.',
        ['electronics_box', 'foot_plate', 'tote', 'arm', 'wheel'])
    pic('layout_4_front.png', ALL, 0, 6, 'Front view: the corner lidars above the wheels, scan plane 206 mm',
        'The lidar plates stick out 40 mm at two corners; the robot stays 0.58 m wide (wheels).', ['lidar', 'lidar_bracket', 'electronics_box', 'column', 'arm', 'wheel', 'foot_plate'])


# ================================================================== lists
def shopping(out, plate_rows, tote_rows):
    n_rail = sum(1 for *_, k, _n in foot_holes() if k == 'rail')
    rows = [
        ('chassis', 'EasyMech Independent Suspension Shock Absorber Chassis (Robu SKU 1363935)', 'the base', 1),
        ('column mount', 'foot plate, laser / waterjet cut from foot_plate_aluminium_8mm.dxf', '8 mm aluminium 5052 or 6061, 150 x 140, holes cut', 1),
        ('column mount', 'V-slot 4040 extrusion, cut to ' + f'{POST["z"][1] - POST["z"][0]:.0f} mm', 'the post; square ends, no tapping', 1),
        ('column mount', '40-series L bracket for 4040 (40 wide, 2 holes per leg)', 'post to the foot plate (front + rear). CHECK: bolt 20 mm from the corner', 2),
        ('column mount', '20-series L bracket (2020)', 'post to the C-Beam: 2 rows x 2 sides', 4),
        ('column mount', 'M5 drop-in T-nut for 2020 (6 mm slot)', f'foot plate into the chassis rails ({n_rail}), rear post bracket (2), lidar plates (4), box (4), +spares', 16),
        ('column mount', 'M5 drop-in T-nut, V-slot 20 / 40 series', 'post brackets into the C-Beam and the 4040', 12),
        ('column mount', 'M5 x 20 button head screw + washer', 'foot plate (8 mm) + top plate (3 mm) into the rail T-nuts', n_rail + 2),
        ('column mount', 'M5 x 25 button head screw + washer + M5 nyloc nut', 'front post bracket: nut under the top plate', 2),
        ('column mount', 'M5 x 10 button head screw', 'bracket legs into T-nuts (post, beam)', 12),
        ('suspension', 'printed strut P4 (PETG, 100 % infill) + 2 x M4 x 25 bolt + nyloc each', 'replaces each FRONT shock (same 98 mm eye-to-eye)', 2),
        ('lidar', 'lidar (not chosen; RPLIDAR A2 / C1 / S2 size, Ø <= 80 mm)', 'front-left + rear-right frame corners, scan plane 206 mm', 2),
        ('lidar', 'printed plate P1 (PETG) + 2 x M5 x 16 + 2 T-nuts (above) + 4 x M2.5 / M3 x 10 each', 'on the top plate corner, bolted into the side rail', 2),
        ('lidar', 'printed guard P5 (PETG) + 1 x M3 x 55 + 1 M3 x 6 heat-set insert each', 'roof over the lidar, screwed to the plate', 2),
        ('electronics', 'printed box P2 + lid P3 (PETG) + 4 x M3 x 8 heat-set insert + 4 x M3 x 12', 'computer + lift driver + USB hub', 1),
        ('electronics', '4 x M5 x 12 button head + washer (or 3M Dual Lock tape, no drilling)', 'box floor into the front / cross rails', 4),
        ('electronics', 'battery 24 V LiFePO4 ~20 Ah, <= 230 x 140 x 80 (or what the base owner picks)', 'under the top plate, at the rear', 1),
        ('electronics', 'drag chain 10 x 20 mm inside, 1 m', 'lift cables (power, USB, servo bus) from the box to the carriage', 1),
        ('tote', 'tote panels, CNC-cut from tote_plywood_6mm.dxf', '6 mm birch plywood, ' + ', '.join(f'{r[1]} x {r[0]}' for r in tote_rows), 1),
        ('tote', 'wood glue (PVA) + masking tape', 'tote joints; tape holds them while the glue dries', 1),
        ('tote', '4 x self-adhesive rubber foot 10 mm tall + 3M Dual Lock 25 mm', 'the tote stands 10 mm over the top plate (sim), Dual Lock holds it', 1),
        ('tools', 'hand drill + 5.5 mm bit (HSS)', 'only to drill the EasyMech top plate through the foot plate / box holes (3 mm aluminium)', 1),
    ]
    with open(os.path.join(out, 'shopping_list.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['group', 'item', 'notes', 'qty']); w.writerows(rows)
    return rows


def main():
    out = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, '..', '..', 'CAD', 'easymech_build'))
    os.makedirs(os.path.join(out, 'print'), exist_ok=True)
    pe, pwh, prow = foot_plate(out)
    P, info, trows = tote_dxf(out)
    placed, bed = print_parts()
    for k, s in bed.items():
        V, Fc = print_mesh(s); write_stl(os.path.join(out, 'print', k + '.stl'), V, Fc)
        b = s.bounding_box(); print(f'{k}: {b[3]:.0f} x {b[4]:.0f} x {b[5]:.0f} mm, {s.volume() / 1000:.0f} cm3')
    lines = checks(trows, info)
    for k, s in bed.items():
        b = s.bounding_box(); lines.append(('OK   ' if max(b[3], b[4]) <= 256 and b[5] <= 256 else 'FAIL ') + f'{k} fits the A1 bed (256): {b[3]:.0f} x {b[4]:.0f} x {b[5]:.0f}')
    open(os.path.join(out, 'checks.txt'), 'w').write('\n'.join(lines) + '\n'); print('\n'.join(lines))
    shopping(out, prow, trows)
    drawings(out, pe, pwh, prow, P, info)
    layout_pictures(out, placed)
    print('wrote', out)


if __name__ == '__main__':
    main()
