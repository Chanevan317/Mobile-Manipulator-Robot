"""Base frame, option C: the final parts with exact dimensions (2026-12-07, user: "i do not have the tools to cut it. we
need a careful plan").

    conda run -n env_isaaclab python base_frame_parts.py [--out ../../CAD/base_frame/build] [--no_fe]

No cutting or drilling at home: every extrusion is ordered cut to length, the plywood deck and the aluminium foot plate
are cut (with all their holes) by a CNC / laser service from the DXF files written here, and every joint is a bought
bracket with T-nuts in the extrusion slots (hex keys only).

Changes vs the study (base_frame_study.py, option C), found while placing the real parts:
  - the lift motor (NEMA 23) is NOT under the column's centre: it sits under the lead screw, 12.5 mm toward the robot's
    left (cbeam/motor.stl, column joint yaw -90). Hole and the two rails beside it are centred on the motor.
  - the C-Beam's bottom end is 73 mm above the deck (urdf: beam bottom z 0.313, deck top 0.240), the motor + end mount
    stack below it carries nothing. The column is held by a short vertical 2040 POST against its closed (outer) face:
    the C-Beam's closed face has 4 T-slots (x 0.125 / 0.145 / 0.165 / 0.185 in the robot frame, sliced from beam.stl),
    and 20-series L brackets in the corners between post and beam land exactly on the outer two.
  - the rear rail beside the motor box is kept on the right (y -0.1515); the second rear rail sits on the centre line
    (y 0) to carry the rocker pivot later.
Checks (printed, written to checks.txt): holes on slot centre lines and clear of ends / edges / cut-outs, motor clear of
rails and of the deck hole, post vs beam slots, tote / cable hole, sim heights. Then a beam-model check of THIS layout
(post foot instead of the study's rigid foot) with the study's load cases.
"""
import argparse, csv, json, math, os, sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import base_frame_study as S                                     # noqa: E402

MM = 1000.0
# ---------------------------------------------------------------- heights (robot base frame, m; must match the URDF)
Z_DECK_TOP = 0.240               # urdf base box top
T_PLY = 0.012
Z_RAIL_TOP = Z_DECK_TOP - T_PLY   # 0.228: rails right under the plywood
Z_RAIL_BOT = Z_RAIL_TOP - 0.040   # 0.188
T_PLATE = 0.008                  # 8 mm: 5 mm bent 2x more at the post's bolts (beam model)
Z_BEAM_BOT = 0.313               # urdf CB_Z0: the C-Beam's bottom end
# ---------------------------------------------------------------- the column / motor (robot frame)
COL = (0.155, -0.122)            # beam axis
BEAM_X = (0.115, 0.195)          # 80 mm side along x
BEAM_CLOSED_Y = -0.142           # closed face (robot right); open face (carriage) at y -0.102
BEAM_SLOTS_X = (0.125, 0.145, 0.165, 0.185)   # T-slots on the closed face (beam.stl slice: lift-frame y = +-10, +-30)
MOTOR = dict(x=(0.155 - 0.0282, 0.155 + 0.0282), y=(-0.122 - 0.01573, -0.122 + 0.04067), z=(0.205, 0.2816))
MCX, MCY = 0.155, (MOTOR['y'][0] + MOTOR['y'][1]) / 2           # motor centre -0.1095
HOLE = 0.064                     # deck + plate cut-out for the motor (56.4 mm body, 3.8 mm around)
HOLE_R = 0.003                   # corner radius (a 6 mm router bit)
# ---------------------------------------------------------------- rails (2040 standing: 20 wide, 40 tall; slot on top centred)
E = 0.225                        # half the base
RW = 0.020
RAILS = [  # name, along, line (x for 'y'-rails, y for 'x'-rails), from, to
    ('R1 front rail',             'y', E - 0.010, -E, E),
    ('R2 rear rail',              'y', -E + 0.010, -E, E),
    ('R3 left side rail',         'x', E - 0.010, -E + RW, E - RW),
    ('R4 right side rail',        'x', -E + 0.010, -E + RW, E - RW),
    ('R5 cross rail',             'y', MCX - HOLE / 2 - 0.028, -E + RW, E - RW),      # x 0.095 (face 0.105)
    ('R6 motor box, right',       'x', MCY - HOLE / 2 - 0.010, None, E - RW),         # y -0.1515 (face -0.1415)
    ('R7 motor box, left',        'x', MCY + HOLE / 2 + 0.010, None, E - RW),         # y -0.0675
    ('R8 rear, right',            'x', MCY - HOLE / 2 - 0.010, -E + RW, None),
    ('R9 rear, centre (rocker)',  'x', 0.0, -E + RW, None),
]
R5X = RAILS[4][2]
RAILS = [(n, a, l, (R5X + RW / 2 if f is None else f), (R5X - RW / 2 if t is None else t)) for n, a, l, f, t in RAILS]
# ---------------------------------------------------------------- post + foot plate
POST = dict(x=(0.135, 0.175), y=(BEAM_CLOSED_Y - 0.040, BEAM_CLOSED_Y), z=(Z_DECK_TOP + T_PLATE, None))   # 4040: a 2040 was
# 2.8 mm / 10 N sideways (20 mm deep, brackets 20 mm apart across)
POST_LEN = 0.200                 # 0.245 .. 0.445; nothing on the carriage reaches past the beam's closed face (carriage.stl
                                 # x <= 0.5 mm vs the face at 20 mm), holder / mast / arm base clear of it at lift 0
POST['z'] = (POST['z'][0], POST['z'][0] + POST_LEN)


def post_rows():
    """z of the 2 rows of post-to-beam brackets (bracket centre): just above the beam's end, and at the post's top."""
    return (round(Z_BEAM_BOT + 0.012, 4), round(POST['z'][1] - 0.012, 4))
PLATE = dict(x=(R5X - 0.010, E), y=(-0.205, -0.045), r=0.005)
CABLE = (0.050, MCY, 0.030)      # Ø30 for the lift's cables, behind the cross rail, between R8 and R9
TOTE_X = (-0.245, 0.030)          # urdf tote (on the deck)
S4040 = dict(A=4.5e-4, Iv=7.5e-8, Ih=7.5e-8, J=1.5e-8, kgm=1.5, h=0.040)   # 4040 (catalogue ~7-9 cm4), torsion estimate
BRK = 0.010                      # 20-series L bracket: hole ~10 mm from the inside corner (varies by maker -> slots)


def r(v):
    return round(v, 4)


# ---------------------------------------------------------------- holes
def plate_holes():
    """(x, y, kind, w, l, angle) in the robot frame. kind: 'rail' Ø5.5 into a T-nut; 'slot' 5.5 x 11 for a bracket;
    'nut' bracket hole off any rail (nut from below)."""
    h = []
    for y in (-0.170, -0.110, -0.060):
        h.append((RAILS[0][2], y, 'rail'))           # R1 front rail line
        h.append((R5X, y, 'rail'))                   # R5 cross rail line
    for x in (R5X + 0.018, E - 0.028):
        h.append((x, RAILS[6][2], 'rail'))           # R7 line (left of the motor)
    for x in (POST['x'][0] - BRK, POST['x'][1] + BRK):
        h.append((x, RAILS[5][2], 'slot_x'))         # 40-series L brackets on the post's front / back faces: inner hole
        h.append((x, POST['y'][1] - 0.030, 'slot_xn'))   # into R6's T-nut, outer hole (y -0.172) with a nut below
    for x in (0.145, 0.165):
        h.append((x, POST['y'][0] - BRK, 'slot_y'))  # 40-series L bracket on the post's outer face (nut from below)
    return h


def in_plate(x, y, m=0.0):
    return PLATE['x'][0] - m <= x <= PLATE['x'][1] + m and PLATE['y'][0] - m <= y <= PLATE['y'][1] + m


def deck_holes():
    """deck screws every <= 100 mm along every rail's top slot, 20 mm in from its ends, not under the plate
    (the plate's own holes go through the deck there) -> [(x, y, kind)]"""
    out = []
    for name, along, line, a0, a1 in RAILS:
        lo, hi = sorted((a0, a1))
        # parts of the segment outside the plate (12 mm margin)
        cuts = []
        if along == 'y' and PLATE['x'][0] < line < PLATE['x'][1]:          # rail under the plate: its holes are the plate's
            cuts = [(PLATE['y'][0] - 0.012, PLATE['y'][1] + 0.012)]
        if along == 'x' and PLATE['y'][0] < line < PLATE['y'][1]:
            cuts = [(PLATE['x'][0] - 0.012, PLATE['x'][1] + 0.012)]
        pieces = [(lo, hi)]
        for c0, c1 in cuts:
            nxt = []
            for p0, p1 in pieces:
                if c1 <= p0 or c0 >= p1:
                    nxt.append((p0, p1)); continue
                if c0 > p0: nxt.append((p0, c0))
                if c1 < p1: nxt.append((c1, p1))
            pieces = nxt
        for p0, p1 in pieces:
            q0, q1 = p0 + 0.020, p1 - 0.020
            if q1 - q0 < 0:
                if p1 - p0 >= 0.024:
                    q0 = q1 = (p0 + p1) / 2
                else:
                    continue
            n = max(1, math.ceil((q1 - q0) / 0.100) + 1) if q1 > q0 else 1
            for v in np.linspace(q0, q1, n):
                x, y = (line, v) if along == 'y' else (v, line)
                if not any(math.hypot(x - a, y - b) < 0.015 for a, b, _ in out):   # two rails' lines cross: one screw
                    out.append((r(x), r(y), name))
    return out


# ---------------------------------------------------------------- checks
def checks():
    res = []

    def ok(cond, text):
        res.append(('OK  ' if cond else 'FAIL') + '  ' + text)
        return cond

    def rail_of(x, y):
        for name, along, line, a0, a1 in RAILS:
            lo, hi = sorted((a0, a1))
            if along == 'y' and abs(x - line) < 1e-6 and lo + 0.005 <= y <= hi - 0.005: return name
            if along == 'x' and abs(y - line) < 1.5e-3 and lo + 0.005 <= x <= hi - 0.005: return name
        return None

    hx0, hx1, hy0, hy1 = MCX - HOLE / 2, MCX + HOLE / 2, MCY - HOLE / 2, MCY + HOLE / 2
    # motor vs rails and hole
    for name, along, line, a0, a1 in RAILS:
        lo, hi = sorted((a0, a1))
        if along == 'x':
            rx, ry = (lo, hi), (line - RW / 2, line + RW / 2)
        else:
            rx, ry = (line - RW / 2, line + RW / 2), (lo, hi)
        gx = max(rx[0] - MOTOR['x'][1], MOTOR['x'][0] - rx[1]); gy = max(ry[0] - MOTOR['y'][1], MOTOR['y'][0] - ry[1])
        gap = max(gx, gy)
        if gap < 0.05:
            ok(gap >= 0.003, f'motor clear of {name}: {gap * MM:.1f} mm (>= 3)')
    g = min(MOTOR['x'][0] - hx0, hx1 - MOTOR['x'][1], MOTOR['y'][0] - hy0, hy1 - MOTOR['y'][1])
    ok(g >= 0.003, f'motor clear of the deck / plate cut-out: {g * MM:.1f} mm (>= 3)')
    ok(MOTOR['z'][0] > Z_RAIL_BOT - 0.05, f'motor bottom {MOTOR["z"][0] * MM:.0f} mm above the floor (frame bottom {Z_RAIL_BOT * MM:.0f})')
    # rails don't overlap each other (except where they butt)
    # deck holes on rails, clear of the motor hole, cable hole, deck edge
    dh = deck_holes()
    bad = [h for h in dh if rail_of(h[0], h[1]) is None]
    ok(not bad, f'{len(dh)} deck screw holes all on a rail slot line {bad[:3]}')
    head = [h for h in dh if in_plate(h[0], h[1], 0.0055)]
    ok(not head, f'deck screw washers (10 mm) clear of the foot plate {head[:3]}')
    near = [h for h in dh if abs(h[0]) > E - 0.009 or abs(h[1]) > E - 0.009]
    ok(not near, f'deck holes >= 9 mm from the deck edge {near[:3]}')
    # plate holes
    ph = plate_holes()
    for x, y, k in ph:
        on = rail_of(x, y)
        if k in ('rail', 'slot_x'):
            ok(on is not None, f'plate hole ({x * MM:.1f}, {y * MM:.1f}) {k} on {on}')
        e = min(x - PLATE['x'][0], PLATE['x'][1] - x, y - PLATE['y'][0], PLATE['y'][1] - y)
        c = max(hx0 - x, x - hx1, hy0 - y, y - hy1)
        ok(e >= 0.0085 and c >= 0.006, f'plate hole ({x * MM:.1f}, {y * MM:.1f}) {e * MM:.1f} mm from the plate edge, {c * MM:.1f} from the cut-out')
        if k in ('slot_y', 'slot_xn'):
            free = not any(rail_of(x, y + d) for d in (-0.003, 0, 0.003)) and RAILS[5][2] - RW / 2 - y > 0.004 \
                and y - (RAILS[3][2] + RW / 2) > 0.008
            ok(free, f'bracket hole ({x * MM:.1f}, {y * MM:.1f}) over open space (nut from below)')
    # T-nuts on one rail line not closer than 12 mm (drop-in T-nuts are ~10 mm long)
    pts = [(x, y) for x, y, k in ph if k not in ('slot_y', 'slot_xn')] + [(x, y) for x, y, _ in dh]
    dmin = min(math.hypot(a[0] - b[0], a[1] - b[1]) for i, a in enumerate(pts) for b in pts[i + 1:])
    ok(dmin >= 0.012, f'T-nuts at least 12 mm apart: {dmin * MM:.1f} mm')
    # post vs beam
    ok(abs(POST['y'][1] - BEAM_CLOSED_Y) < 1e-9, 'post flat against the C-Beam closed face')
    for xs in (POST['x'][0] - BRK, POST['x'][1] + BRK):
        ok(min(abs(xs - s) for s in BEAM_SLOTS_X) < 1e-6, f'post-to-beam bracket hole at x {xs * MM:.0f} on a beam slot')
    py = POST['y'][1] - 0.010
    ok(abs(py - RAILS[5][2]) <= 0.001, f'post inner slot line y {py * MM:.1f} over R6 slot line {RAILS[5][2] * MM:.1f}')
    ov = POST['z'][1] - Z_BEAM_BOT
    z0, z1 = post_rows()
    ok(ov >= 0.055 and z1 - z0 >= 0.03, f'post overlaps the beam by {ov * MM:.0f} mm, bracket rows at z {z0 * MM:.0f} / {z1 * MM:.0f}')
    import stlio
    cv = stlio.read_stl(os.path.join(HERE, 'cbeam', 'carriage.stl')).reshape(-1, 3)
    ok(cv[:, 0].max() < 19.0, f'nothing on the C-Beam carriage passes the closed face (carriage x max {cv[:, 0].max():.1f} mm, face 20)')
    # cable hole + tote
    cx, cy, cd = CABLE
    ok(cx - cd / 2 > TOTE_X[1] and cx + cd / 2 < R5X - RW / 2 - 0.004, f'cable hole x {(cx - cd / 2) * MM:.0f}..{(cx + cd / 2) * MM:.0f} between tote and cross rail')
    ok(cy - cd / 2 > RAILS[7][2] + RW / 2 + 0.004 and cy + cd / 2 < RAILS[8][2] - RW / 2 - 0.004, 'cable hole between rails R8 and R9')
    ok(not any(math.hypot(x - cx, y - cy) < cd / 2 + 0.01 for x, y, _ in dh), 'no deck screw at the cable hole')
    # plate inside the deck
    ok(PLATE['x'][1] <= E and PLATE['y'][0] >= -E, 'foot plate inside the deck')
    return res


# ---------------------------------------------------------------- DXF (R12, mm), drawing frame: X = left -> right seen from above
def to_page(x, y):
    """robot (x fwd, y left) -> page mm, origin the deck's rear-left corner seen from above, front at the top."""
    return ((E - y) * MM, (x + E) * MM)


def dxf_write(path, entities):
    L = ['0', 'SECTION', '2', 'HEADER', '9', '$INSUNITS', '70', '4', '9', '$MEASUREMENT', '70', '1', '0', 'ENDSEC',
         '0', 'SECTION', '2', 'ENTITIES']
    for e in entities:
        if e[0] == 'line':
            _, (x1, y1), (x2, y2) = e
            L += ['0', 'LINE', '8', 'CUT', '10', f'{x1:.3f}', '20', f'{y1:.3f}', '30', '0', '11', f'{x2:.3f}', '21', f'{y2:.3f}', '31', '0']
        elif e[0] == 'circle':
            _, (x, y), rr = e
            L += ['0', 'CIRCLE', '8', 'CUT', '10', f'{x:.3f}', '20', f'{y:.3f}', '30', '0', '40', f'{rr:.3f}']
        elif e[0] == 'arc':
            _, (x, y), rr, a0, a1 = e
            L += ['0', 'ARC', '8', 'CUT', '10', f'{x:.3f}', '20', f'{y:.3f}', '30', '0', '40', f'{rr:.3f}', '50', f'{a0:.3f}', '51', f'{a1:.3f}']
    L += ['0', 'ENDSEC', '0', 'EOF']
    open(path, 'w').write('\n'.join(L) + '\n')


def rounded_rect(x0, y0, x1, y1, rr):
    """page coords (mm) -> DXF entities + a polyline for drawing."""
    ent = [('line', (x0 + rr, y0), (x1 - rr, y0)), ('line', (x1, y0 + rr), (x1, y1 - rr)),
           ('line', (x1 - rr, y1), (x0 + rr, y1)), ('line', (x0, y1 - rr), (x0, y0 + rr))]
    if rr > 0:
        ent += [('arc', (x1 - rr, y0 + rr), rr, 270, 360), ('arc', (x1 - rr, y1 - rr), rr, 0, 90),
                ('arc', (x0 + rr, y1 - rr), rr, 90, 180), ('arc', (x0 + rr, y0 + rr), rr, 180, 270)]
    return ent


def slot(cx, cy, w, l, horizontal):
    """obround slot, page coords, length l along page X (horizontal) or Y."""
    rr = w / 2; d = (l - w) / 2
    if horizontal:
        return [('line', (cx - d, cy - rr), (cx + d, cy - rr)), ('line', (cx - d, cy + rr), (cx + d, cy + rr)),
                ('arc', (cx + d, cy), rr, 270, 90), ('arc', (cx - d, cy), rr, 90, 270)]
    return [('line', (cx - rr, cy - d), (cx - rr, cy + d)), ('line', (cx + rr, cy - d), (cx + rr, cy + d)),
            ('arc', (cx, cy + d), rr, 0, 180), ('arc', (cx, cy - d), rr, 180, 360)]


def hole_page(x, y, origin=(0, 0)):
    X, Y = to_page(x, y); return X - origin[0], Y - origin[1]


def parts_dxf(out):
    """-> rows of the hole tables."""
    rows = {'deck': [], 'plate': []}
    # deck
    ent = rounded_rect(0, 0, 2 * E * MM, 2 * E * MM, 0)
    X0, Y0 = hole_page(MCX + HOLE / 2, MCY + HOLE / 2); X1, Y1 = hole_page(MCX - HOLE / 2, MCY - HOLE / 2)
    ent += rounded_rect(min(X0, X1), min(Y0, Y1), max(X0, X1), max(Y0, Y1), HOLE_R * MM)
    rows['deck'].append(('motor cut-out', 'square 64 x 64, corners R3', *[round(v, 1) for v in hole_page(MCX, MCY)]))
    X, Y = hole_page(CABLE[0], CABLE[1]); ent.append(('circle', (X, Y), CABLE[2] / 2 * MM))
    rows['deck'].append(('cable hole', 'Ø30', round(X, 1), round(Y, 1)))
    for x, y, name in deck_holes():
        X, Y = hole_page(x, y); ent.append(('circle', (X, Y), 3.0)); rows['deck'].append((f'screw ({name})', 'Ø6', round(X, 1), round(Y, 1)))
    for x, y, k in plate_holes():
        X, Y = hole_page(x, y)
        if k == 'rail':
            ent.append(('circle', (X, Y), 3.0)); rows['deck'].append(('under the foot plate', 'Ø6', round(X, 1), round(Y, 1)))
        else:   # robot x -> page Y; robot y -> page X
            ent += slot(X, Y, 6.0, 12.0, horizontal=(k == 'slot_y'))
            rows['deck'].append(('under a foot-plate slot', 'slot 6 x 12 ' + ('left-right' if k == 'slot_y' else 'front-back'), round(X, 1), round(Y, 1)))
    dxf_write(os.path.join(out, 'deck_plywood_12mm.dxf'), ent)
    deck_ent = ent
    # foot plate: its own origin = its rear-left corner seen from above
    PX0, PY0 = to_page(PLATE['x'][0], PLATE['y'][1])          # rear-left corner (x min, y max)
    W = (PLATE['y'][1] - PLATE['y'][0]) * MM; H = (PLATE['x'][1] - PLATE['x'][0]) * MM
    ent = rounded_rect(0, 0, W, H, PLATE['r'] * MM)
    a = hole_page(MCX + HOLE / 2, MCY + HOLE / 2, (PX0, PY0)); b = hole_page(MCX - HOLE / 2, MCY - HOLE / 2, (PX0, PY0))
    ent += rounded_rect(min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1]), HOLE_R * MM)
    rows['plate'].append(('motor cut-out', 'square 64 x 64, corners R3', *[round(v, 1) for v in hole_page(MCX, MCY, (PX0, PY0))]))
    for x, y, k in plate_holes():
        X, Y = hole_page(x, y, (PX0, PY0))
        if k == 'rail':
            ent.append(('circle', (X, Y), 2.75)); rows['plate'].append(('into a rail T-nut', 'Ø5.5', round(X, 1), round(Y, 1)))
        else:
            ent += slot(X, Y, 5.5, 11.0, horizontal=(k == 'slot_y'))
            rows['plate'].append(('post bracket', 'slot 5.5 x 11 ' + ('left-right' if k == 'slot_y' else 'front-back'), round(X, 1), round(Y, 1)))
    dxf_write(os.path.join(out, 'foot_plate_aluminium_8mm.dxf'), ent)
    for k, rr in rows.items():
        with open(os.path.join(out, f'holes_{k}.csv'), 'w', newline='') as f:
            w = csv.writer(f); w.writerow(['what', 'size (mm)', 'X from the left edge (mm)', 'Y from the rear edge (mm)']); w.writerows(rr)
    return deck_ent, ent, (W, H)


# ---------------------------------------------------------------- drawings
def drawings(out, deck_ent, plate_ent, plate_wh):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    def draw(ax, ents, color='k', lw=1.0):
        for e in ents:
            if e[0] == 'line':
                ax.plot([e[1][0], e[2][0]], [e[1][1], e[2][1]], color=color, lw=lw)
            elif e[0] == 'circle':
                t = np.linspace(0, 2 * np.pi, 40); ax.plot(e[1][0] + e[2] * np.cos(t), e[1][1] + e[2] * np.sin(t), color=color, lw=lw)
            elif e[0] == 'arc':
                a0, a1 = e[3], e[4] if e[4] > e[3] else e[4] + 360
                t = np.radians(np.linspace(a0, a1, 20)); ax.plot(e[1][0] + e[2] * np.cos(t), e[1][1] + e[2] * np.sin(t), color=color, lw=lw)

    fig, axs = plt.subplots(1, 3, figsize=(21, 7.6))
    # 1. frame
    ax = axs[0]
    cols = ['#1f77b4'] * 5 + ['#d62728'] * 2 + ['#2ca02c'] * 2
    for (name, along, line, a0, a1), c in zip(RAILS, cols):
        lo, hi = sorted((a0, a1))
        if along == 'y':
            X0, Y0 = to_page(line + RW / 2, hi); X1, Y1 = to_page(line - RW / 2, lo)
        else:
            X0, Y0 = to_page(hi, line + RW / 2); X1, Y1 = to_page(lo, line - RW / 2)
        ax.add_patch(Rectangle((min(X0, X1), min(Y0, Y1)), abs(X1 - X0), abs(Y1 - Y0), fc=c, alpha=0.35, ec=c))
        L = (hi - lo) * MM
        ax.text((X0 + X1) / 2, (Y0 + Y1) / 2, f'{name.split()[0]}\n{L:.0f}', ha='center', va='center', fontsize=7,
                rotation=0 if along == 'y' else 90)
    X0, Y0 = to_page(POST['x'][1], POST['y'][1]); X1, Y1 = to_page(POST['x'][0], POST['y'][0])
    ax.add_patch(Rectangle((min(X0, X1), min(Y0, Y1)), abs(X1 - X0), abs(Y1 - Y0), fc='orange', ec='k'))
    X0, Y0 = to_page(BEAM_X[1], BEAM_CLOSED_Y + 0.040); X1, Y1 = to_page(BEAM_X[0], BEAM_CLOSED_Y)
    ax.add_patch(Rectangle((min(X0, X1), min(Y0, Y1)), abs(X1 - X0), abs(Y1 - Y0), fc='none', ec='k', ls='--'))
    X0, Y0 = to_page(MOTOR['x'][1], MOTOR['y'][1]); X1, Y1 = to_page(MOTOR['x'][0], MOTOR['y'][0])
    ax.add_patch(Rectangle((min(X0, X1), min(Y0, Y1)), abs(X1 - X0), abs(Y1 - Y0), fc='none', ec='purple', ls=':'))
    ax.text(*to_page(0.155, -0.122 + 0.02), 'C-Beam (dashed)\nmotor (dotted)\npost (orange)', fontsize=6, ha='center')
    # dimensions of the rail lines from the rear-left corner
    for name, along, line, a0, a1 in RAILS:
        if along == 'y':
            ax.annotate(f'{(line + E) * MM:.1f}', xy=(2 * E * MM + 4, (line + E) * MM), fontsize=7, va='center')
        else:
            ax.annotate(f'{(E - line) * MM:.1f}', xy=((E - line) * MM, -14), fontsize=7, ha='center', rotation=90)
    ax.set_title('FRAME seen from above (front at the top)\nrail lengths in mm; numbers outside = rail centre line from the\nrear edge (right) / left edge (bottom)', fontsize=9)
    # 2. deck
    ax = axs[1]; draw(ax, deck_ent)
    ax.set_title('DECK: 12 mm birch plywood 450 x 450\n(deck_plywood_12mm.dxf, holes in holes_deck.csv)', fontsize=9)
    # 3. plate
    ax = axs[2]; draw(ax, plate_ent)
    ax.set_title(f'FOOT PLATE: 8 mm aluminium {plate_wh[0]:.0f} x {plate_wh[1]:.0f}\n(foot_plate_aluminium_8mm.dxf, holes in holes_plate.csv)', fontsize=9)
    for ax in axs:
        ax.set_aspect('equal'); ax.grid(alpha=0.2)
        ax.text(0.5, 1.0, 'FRONT', transform=ax.transAxes, ha='center', va='bottom', fontsize=8, color='gray')
    axs[0].set_xlim(-20, 480); axs[0].set_ylim(-35, 470); axs[1].set_xlim(-10, 460); axs[1].set_ylim(-10, 460)
    plt.tight_layout(); plt.savefig(os.path.join(out, 'drawing_frame_deck_plate.png'), dpi=120); plt.close()


# ---------------------------------------------------------------- lists
def lists(out):
    cut = [(n, '2040', round((max(a0, a1) - min(a0, a1)) * MM)) for n, _, _, a0, a1 in RAILS]
    cut.append(('P1 column post (stands up against the C-Beam)', '4040', round(POST_LEN * MM)))
    with open(os.path.join(out, 'cut_list.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['part', 'profile (V-slot, like the C-Beam)', 'length (mm), +-0.5, square ends, no tapping'])
        w.writerows(cut)
    ph = plate_holes()
    n_deck = len(deck_holes())
    n_rail = sum(1 for *_, k in ph if k == 'rail')
    n_into = sum(1 for *_, k in ph if k == 'slot_x')                 # post bracket bolts into R6 T-nuts
    n_nut = sum(1 for *_, k in ph if k in ('slot_y', 'slot_xn'))    # post bracket bolts with a nut under the deck
    joints = sum(1 for n, a, l, a0, a1 in RAILS if not n.startswith(('R1', 'R2'))) * 2   # every other rail butts at both ends
    frame_br = 2 * joints                                           # one 40-series L bracket each side of every joint
    post_br40, post_br20 = 3, 4
    m5x10 = 4 * frame_br + 2 * post_br40 + 2 * post_br20
    tn = 4 * frame_br + 2 * post_br40 + post_br20 + n_deck + n_rail + n_into          # + 4 more for the post side of post_br20
    tn += post_br20
    rows = [
        ('frame', 'V-slot 2040 + 4040 extrusion, cut to length by the seller', 'cut_list.csv (10 pieces, 3.11 m of 2040 + 0.2 m of 4040)', len(cut)),
        ('frame', '40-series (2040) L bracket, 2 holes per leg', f'rail joints: {joints} joints x 2 (one on each side)', frame_br),
        ('frame', 'M5 x 10 button head screw', 'all brackets into T-nuts', math.ceil(m5x10 * 1.1)),
        ('frame', 'M5 drop-in T-nut, V-slot (same as the C-Beam)', 'brackets, deck, plate, post (+10 %)', math.ceil(tn * 1.1)),
        ('deck', 'plywood deck, CNC-cut by a service from deck_plywood_12mm.dxf', '12 mm birch plywood, 450 x 450, every hole cut', 1),
        ('deck', 'M5 x 20 button head screw + M5 washer', 'deck into the rails', n_deck),
        ('foot', 'foot plate, laser / waterjet cut from foot_plate_aluminium_8mm.dxf', '8 mm aluminium, 5052 or 6061', 1),
        ('foot', 'M5 x 30 button head screw + M5 washer', 'plate + deck into rail T-nuts', n_rail + n_into),
        ('foot', 'M5 x 35 button head screw + washer + M5 nyloc nut', 'post brackets where no rail is below (nut under the deck)', n_nut),
        ('foot', '40-series (2040) L bracket, 2 holes per leg', 'post to the plate (front, back, outer face)', post_br40),
        ('foot', '20-series (2020) L bracket', 'post to the C-Beam: 2 rows x 2 sides', post_br20),
        ('later', 'rear rocker (beam, pivot shaft, bearings, pivot plate), wheel motor brackets, battery mount',
         'design after the wheels / motors are chosen; rail R9 is there for the pivot', 0),
    ]
    with open(os.path.join(out, 'shopping_list.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['group', 'item', 'notes', 'qty']); w.writerows(rows)
    return cut, rows
# ---------------------------------------------------------------- beam-model check of THIS layout
def fe_check(push=50.0):
    M = S.Model()
    pl_x, pl_y = PLATE['x'], PLATE['y']
    hx0, hx1, hy0, hy1 = MCX - HOLE / 2, MCX + HOLE / 2, MCY - HOLE / 2, MCY + HOLE / 2
    ex = [n[2] for n in RAILS if n[1] == 'y'] + [hx0, hx1, *pl_x, 0.145, -0.145, COL[0], 0.135, 0.175, R5X + RW / 2,
                                               E - RW]
    ey = [n[2] for n in RAILS if n[1] == 'x'] + [hy0, hy1, *pl_y, -0.152, -0.172, POST['y'][0], POST['y'][0] - BRK, 0.197, -0.197]
    xs = np.array(sorted(set(np.round(np.r_[np.linspace(-E, E, 19), ex], 4)))); ys = np.array(sorted(set(np.round(np.r_[np.linspace(-E, E, 19), ey], 4))))
    xs = xs[(xs >= -E) & (xs <= E)]; ys = ys[(ys >= -E) & (ys <= E)]
    in_hole = lambda x, y: hx0 + 1e-6 < x < hx1 - 1e-6 and hy0 + 1e-6 < y < hy1 - 1e-6
    in_pl = lambda x, y: pl_x[0] - 1e-6 <= x <= pl_x[1] + 1e-6 and pl_y[0] - 1e-6 <= y <= pl_y[1] + 1e-6
    nid = {(r(x), r(y)): M.node((x, y, S.Z_DECK)) for x in xs for y in ys}
    t = T_PLY
    for axis in (0, 1):
        a_l, b_l = (xs, ys) if axis == 0 else (ys, xs)
        for j, b in enumerate(b_l):
            w = (b_l[min(j + 1, len(b_l) - 1)] - b_l[max(j - 1, 0)]) / 2
            for i in range(len(a_l) - 1):
                p0 = (a_l[i], b) if axis == 0 else (b, a_l[i]); p1 = (a_l[i + 1], b) if axis == 0 else (b, a_l[i + 1])
                mid = ((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2)
                if in_hole(*mid):
                    continue
                for thick, mat, tag in ((t, S.PLY, 'ply'), (T_PLATE, S.AL, 'foot')):
                    if tag == 'foot' and not in_pl(*mid):
                        continue
                    A = w * thick
                    M.beam(nid[(r(p0[0]), r(p0[1]))], nid[(r(p1[0]), r(p1[1]))], mat['E'], mat['G'], A, w * thick ** 3 / 12,
                           thick * w ** 3 / 12, w * thick ** 3 / 6, tag, c=(thick / 2, w / 2))
    Sx = S.S2040
    for name, along, line, a0, a1 in RAILS:
        lo, hi = sorted((a0, a1))
        grid = xs if along == 'x' else ys
        # rails meet at the neighbour's centre line in the model (their real ends stop at its face)
        lo2 = max([g for g in grid if g <= lo + 1e-9] + [grid[0]]) if True else lo
        lo2 = min(grid, key=lambda g: abs(g - (lo - RW / 2 if lo > -E + 1e-6 else lo)))
        hi2 = min(grid, key=lambda g: abs(g - (hi + RW / 2 if hi < E - 1e-6 else hi)))
        pts = [g for g in grid if lo2 - 1e-9 <= g <= hi2 + 1e-9]
        for g0, g1 in zip(pts[:-1], pts[1:]):
            q0 = (line, g0) if along == 'y' else (g0, line); q1 = (line, g1) if along == 'y' else (g1, line)
            M.beam(nid[(r(q0[0]), r(q0[1]))], nid[(r(q1[0]), r(q1[1]))], S.AL['E'], S.AL['G'], Sx['A'], Sx['Iv'], Sx['Ih'],
                   Sx['J'], 'ext', c=(Sx['h'] / 2, 0.010))
    rigid = dict(E=S.AL['E'] * 1e3, G=S.AL['G'] * 1e3, A=1e-3, I=1e-7)

    def rig(a, b):
        M.beam(a, b, rigid['E'], rigid['G'], rigid['A'], rigid['I'], rigid['I'], rigid['I'], 'rigid')
    # post: 2040 standing, 40 along x (bending toward x: 4.6 cm4), from the deck to its top; bottom clamped to the deck
    # nodes its brackets bolt to; tied to the beam at the 2 bracket rows (z 0.325, 0.355)
    px, py = 0.155, (POST['y'][0] + POST['y'][1]) / 2
    Sx = S4040
    rows = post_rows()
    pz = sorted({S.Z_DECK, 0.300, *rows, POST['z'][1]})
    pn = [M.node((px, py, z)) for z in pz]
    for a, b in zip(pn[:-1], pn[1:]):
        M.beam(a, b, S.AL['E'], S.AL['G'], Sx['A'], Sx['Iv'], Sx['Ih'], Sx['J'], 'post', up=(1, 0, 0), c=(0.02, 0.01))
    for x, y, *_ in plate_holes() + [(POST['x'][i], POST['y'][j], '') for i in (0, 1) for j in (0, 1)]:
        if not (POST['x'][0] - 0.02 <= x <= POST['x'][1] + 0.02 and POST['y'][0] - 0.02 <= y <= POST['y'][1]):
            continue
        n = nid[(r(min(xs, key=lambda g: abs(g - x))), r(min(ys, key=lambda g: abs(g - y))))]
        if n != pn[0]:
            rig(pn[0], n)
    zs = sorted(set(np.round(np.r_[Z_BEAM_BOT, rows, np.arange(0.40, S.Z_COL_TOP, 0.05), S.Z_COL_TOP,
                                   np.arange(0.42, 0.42 + 0.871 + 1e-9, 0.871 / 4)], 4)))
    cn = [M.node((COL[0], COL[1], z)) for z in zs]
    for a, b in zip(cn[:-1], cn[1:]):
        M.beam(a, b, S.AL['E'], S.AL['G'], S.CBEAM['A'], S.CBEAM['I_x'], S.CBEAM['I_y'], S.CBEAM['J'], 'column', up=(1, 0, 0), c=(0.04, 0.02))
    zc = dict(zip(np.round(zs, 4), cn))
    for z in rows:
        rig(zc[round(z, 4)], pn[pz.index(z)])
    Sx = S.S2040
    wn = []
    for x, y in S.WHEELS:
        top = nid[(r(x), r(math.copysign(E - 0.010, y)))]
        n = M.node((x, math.copysign(E - 0.010, y), 0.0)); rig(top, n)
        M.spring(n, 2, S.K_WHEEL); M.spring(n, 0, S.K_GRIP); M.spring(n, 1, S.K_GRIP); wn.append(n)
    info = dict(wheels=wn, col=zc, deck=dict(xs=xs, ys=ys, nid=nid), hole=in_hole)
    # weights: structure spread on the deck (rails 3.0 m x 0.8 + post + ply + plate + brackets ~0.6)
    s_kg = 0.8 * sum(abs(a1 - a0) for *_, a0, a1 in RAILS) + 1.5 * POST_LEN + S.PLY['rho'] * (4 * E * E - HOLE ** 2) * T_PLY \
        + S.AL['rho'] * ((pl_x[1] - pl_x[0]) * (pl_y[1] - pl_y[0]) - HOLE ** 2) * T_PLATE + 0.6
    nodes = [n for (x, y), n in nid.items() if not in_hole(x, y)]
    sm = [(s_kg / len(nodes), M.nodes[n], 'deck') for n in nodes]
    fk = S.FK()
    res = dict(structure_kg=round(s_kg, 2))
    top = zc[max(zc)]
    for d, f in (('x', (10, 0, 0)), ('y', (0, 10, 0))):
        U = M.solve(S.load_vector(M, info, [], extra=[(top, np.array(f, float), np.zeros(3))]))
        res[f'push_10N_{d}_mm'] = round(U[6 * top + (0 if d == 'x' else 1)] * MM, 2)
    q_f = S.pose(math.radians(-30), math.radians(125), math.radians(-120), lift=0.871)
    for name, dirn in (('front', 0), ('right', -90), ('left', 90)):
        q, _ = fk.pointing(dirn, 0.871)
        U0 = M.solve(S.load_vector(M, info, fk.masses(q_f)[0])); U1 = M.solve(S.load_vector(M, info, fk.masses(q, 0.5)[0]))
        res[f'carriage_shift_reach_{name}_mm'] = [round(v * MM, 2) for v in (U1 - U0)[6 * top:6 * top + 3]]
    for bat in ('centre', 'rear_left'):
        worst = None
        for name, dirn in (('folded', None), ('front', 0), ('right', -90), ('left', 90), ('back', 180)):
            q = q_f if dirn is None else fk.pointing(dirn, 0.871)[0]
            allm = fk.masses(q, 0.0 if dirn is None else 0.5)[0] + [(m, np.array([x, y, z]), 'deck') for m, x, y, z in S.base_parts(bat, 0)] + sm
            wl = S.wheel_loads(M, info, M.solve(S.load_vector(M, info, allm)))
            if worst is None or min(wl) < min(worst[1]):
                worst = (name, [round(v, 1) for v in wl])
        res[f'lightest_wheel_case_battery_{bat}'] = worst
    # rough case stresses: arm out front at the top, 0.5 kg, tote 3 kg, braking 1.5 m/s2, 50 N on the carriage
    q, _ = fk.pointing(0, 0.871)
    allm = fk.masses(q, 0.5)[0] + [(m, np.array([x, y, z]), 'deck') for m, x, y, z in S.base_parts('rear_left', 3.0)] + sm
    worst = {}
    where = {}
    for a, f in (((-1.5, 0, 0), (push, 0, 0)), ((0, -1.5, 0), (0, push, 0)), ((0, 1.5, 0), (0, -push, 0))):
        s = M.forces(M.solve(S.load_vector(M, info, allm, acc=a, extra=[(top, np.array(f, float), np.zeros(3))])))
        for tag in ('ply', 'ext', 'foot', 'post', 'column'):
            sel = [i for i, e in enumerate(M.el) if e['tag'] == tag]
            if sel:
                i = max(sel, key=lambda k: s[k])
                if s[i] > worst.get(tag, 0):
                    worst[tag] = s[i]; e = M.el[i]
                    where[tag] = [round(v * MM) for v in (M.nodes[e['a']] + M.nodes[e['b']]) / 2]
    res['rough_case_where_mm'] = where
    res['rough_case_MPa'] = {k: round(v / 1e6, 1) for k, v in worst.items()}
    res['rough_case_safety'] = {k: round(((S.PLY['f_allow'] * 2) if k == 'ply' else 110e6) / v, 1) for k, v in worst.items() if v > 0}
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default=os.path.join(HERE, '..', '..', 'CAD', 'base_frame', 'build'))
    ap.add_argument('--no_fe', action='store_true')
    ap.add_argument('--post', type=float, default=None, help='post length (m) for a what-if run (files not meant for ordering)')
    args = ap.parse_args()
    if args.post:
        global POST_LEN
        POST_LEN = args.post; POST['z'] = (POST['z'][0], POST['z'][0] + POST_LEN)
    os.makedirs(args.out, exist_ok=True)
    ch = checks()
    print('\n'.join(ch))
    deck_ent, plate_ent, wh = parts_dxf(args.out)
    drawings(args.out, deck_ent, plate_ent, wh)
    cut, rows = lists(args.out)
    fe = None if args.no_fe else fe_check()
    with open(os.path.join(args.out, 'checks.txt'), 'w') as f:
        f.write('\n'.join(ch) + '\n')
        if fe:
            f.write('\nbeam model of this layout (post foot):\n' + json.dumps(fe, indent=1) + '\n')
    print('cut list:', cut)
    print('fails:', sum(1 for c in ch if c.startswith('FAIL')))
    if fe:
        print(json.dumps(fe, indent=1))


if __name__ == '__main__':
    main()
