"""Bench stand for the mini robot's C-Beam lift, v2 (2026-12-23, user's design: "plywood sheet as the base, a short
plywood pillar at the back held by L holders on each side, holding the C-Beam a few cm high, and a printed slot screwed
on the bottom sheet that houses the NEMA stepper"; v1 = a 4040 post on small brackets: user doubted it, rightly).

Until the robot has its wheeled base this holds the C-Beam upright on the floor (mini base frame, floor z 0, robot faces
+x, column axis x CX, as in mini.urdf). Parts:
  - SHEET: 18 mm plywood 600 x 700 (the shop cuts it), flat on the floor on a thin rubber mat.
  - CRADLE (printed, PLA+): a box round the NEMA 23 standing on the sheet. The motor rests on its floor rim, so the
    column's weight goes down the motor (end mount -> 40 mm spacers -> motor flange -> body) into the sheet, and the
    walls hold the column's bottom sideways. Back wall thin (the pillar is 4 mm behind the motor), front / side walls
    8 mm with gussets, a flange screwed to the sheet (4 wood screws). The motor's cable comes out of its RIGHT side (user, 2026-12-23):
    the right wall has an open slot from the floor to the top, so the motor goes in with its cable on.
    Beam bottom = sheet + floor + 108 mm (motor body + spacers, from the C-Beam CAD: CHANGE MOTOR_DROP if your motor is
    longer, e.g. a closed-loop one with an encoder on its back).
  - PILLAR: 18 mm plywood 200 wide x 260 tall (user: 400 was too tall), right behind the C-Beam's closed face, held to
    the sheet by 4 steel heavy-duty L brackets (100 x 100 x 30, 3 mm, with a gusset): 2 on its back face, 2 on its front
    face beside the cradle; wood screws 4.5 x 16. The beam is bolted to it with 4 x M5 x 25 (+ washer) through holes in
    the pillar into drop-in T-nuts in the beam's back-face slots (|y| 30), at 2 heights.
  So the column is held at two heights (cradle, pillar bolts): a sideways push becomes two opposite forces, not a
  bending joint at the floor.
The robot stands 17 cm lower than on the EasyMech (beam bottom 0.13 m, not 0.30): bench lift L = sim lift L - 0.17.
Not on the bench: the drag chain (its planned path runs where the pillar is; the cables hang free on the bench).
Run (from robots/mini): python export/lift_stand.py -> CAD/mini/stand/ (cradle STL, drawings, preview, fasteners.csv).
Tests: python checks/check_stand.py.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, math, csv
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.normpath(os.path.join(HERE, '..', '..'))
GEN = os.path.join(REPO, 'mobile_manipulator_description', 'generator')
sys.path.insert(0, HERE); sys.path.insert(0, GEN)
from lib import M, box, cyl, union, xf, T, Rz
import stlio

OUT = os.path.join(REPO, 'CAD', 'mini', 'stand')
CX = 160.0                                   # column axis x (= build_mini.CX, mm)
SHEET = (-150.0, 450.0, -350.0, 350.0, 18.0)
TB = SHEET[4]
FLOOR = 4.0                                  # cradle floor under the motor
MOTOR_DROP = 108.0                           # beam bottom -> motor's bottom end (C-Beam CAD, plain NEMA 23)
MOTOR = dict(x=(144.3, 200.7), y=28.2)       # motor body footprint in the base frame (C-Beam CAD, turned like mini.urdf)
FLANGE_TOP = MOTOR_DROP - 31.4               # motor flange top, above the motor's bottom end
ZB = TB + FLOOR + MOTOR_DROP                 # beam bottom (130)
SIM_ZB = 168.0 + 18.0 + FLOOR + MOTOR_DROP   # beam bottom on the EasyMech (mini.urdf: the stand on its deck, 298)
CLOSED = CX - 20.0                           # beam's closed (back) face x
# pillar OFF-CENTRE (2026-12-23): on the base the drag chain, its cable to the base and the torso's cable come down behind the
# beam's LEFT half (y 26..83, x 85..147, the chain loop down to 2 cm over the deck at lift 0) -> the pillar stops at y +22.
# Same pillar on the bench and the base. Bolts in the beam's back-face slots at y -30 / +10 (slots at +-10 / +-30).
PIL_Y = (-125.0, 22.0)                       # 147 wide: room for 2 front brackets right of the cradle
BOLT_Y = (-30.0, 10.0)
PILLAR = (CLOSED - 18.0, CLOSED, *PIL_Y, TB, TB + 260.0)
BOLTS = [(y, z) for z in (ZB + 20.0, ZB + 110.0) for y in BOLT_Y]              # M5 through the pillar into the beam slots
WALL, PLAY, CR_TOP = 8.0, 0.3, 68.0          # cradle wall, play round the motor (0.3: the arm servo-pocket fit; 0.8 let the column rock 0.33 deg = 6 mm at the top), wall top z
L_SIZE = (100.0, 30.0, 3.0)                  # steel L bracket: leg length, width, thickness
L_BACK = (-85.0, 0.0)                        # bracket centre y: 2 on the pillar's back face (clear of the chain cable, y >= 27)
L_FRONT = (-75.0, -108.0)                    # 2 on its front face, right of the cradle (the left is the chain's lane)
CABLE_SIDE = -1.0                            # motor cable on the robot's RIGHT (-y); +1 = left
CABLE_SLOT = (172.5, 24.0)                   # open slot in that wall: centre x (motor centre), width
SCREWS_CRADLE = [(CLOSED + 6.0, -48.0), (CLOSED + 6.0, 48.0), (MOTOR['x'][1] + PLAY + WALL + 14.0, -48.0),
                 (MOTOR['x'][1] + PLAY + WALL + 14.0, 48.0)]


def steel_L(corner, ang):
    """heavy-duty steel L: corner on the sheet at `corner`, horizontal leg along local +x, upright leg at x 0..t"""
    a, w, t = L_SIZE
    one = union([box(0, a, -w / 2, w / 2, 0, t), box(0, t, -w / 2, w / 2, 0, a),
                 M.batch_hull([box(0, 60, -1.5, 1.5, 0, t), box(0, t, -1.5, 1.5, 0, 60)])])
    return xf(one, T(corner[0], corner[1], TB) @ Rz(ang))


def brackets():
    """4 L brackets + their wood-screw spots (sheet and pillar)"""
    out, sheet_pts, pillar_pts = [], [], []
    for y in L_BACK:
        out.append(steel_L((PILLAR[0], y), 180.0))                    # on the pillar's back face, leg toward -x
        for d in (35.0, 75.0): sheet_pts.append((PILLAR[0] - d, y)); pillar_pts.append(('back', y, TB + d))
    for y in L_FRONT:
        out.append(steel_L((PILLAR[1], y), 0.0))                      # on the front face, right of the cradle
        for d in (35.0, 75.0): sheet_pts.append((PILLAR[1] + d, y)); pillar_pts.append(('front', y, TB + d))
    return out, sheet_pts, pillar_pts


def cradle():
    x0, x1 = MOTOR['x'][0] - PLAY, MOTOR['x'][1] + PLAY
    y0 = MOTOR['y'] + PLAY
    z0, zf, zt = TB, TB + FLOOR, CR_TOP
    body = box(CLOSED, x1 + WALL, -y0 - WALL, y0 + WALL, z0, zt)
    flange = box(CLOSED, x1 + WALL + 22.0, -56.0, 56.0, z0, z0 + 6.0)
    gus = []
    for sg in (1, -1):                                                # side gussets (clear of the cable slot)
        for x in ((150.0, 197.0) if sg == CABLE_SIDE else (165.0, 190.0)):
            gus.append(M.batch_hull([box(x - 3, x + 3, *sorted((sg * (y0 + WALL - 0.5), sg * (y0 + WALL))), z0, zt - 4.0),
                                     box(x - 3, x + 3, *sorted((sg * (y0 + WALL - 0.5), sg * 55.0)), z0, z0 + 6.0)]))
    for y in (-18.0, 18.0):                                           # front gussets
        gus.append(M.batch_hull([box(x1 + WALL - 0.5, x1 + WALL, y - 3, y + 3, z0, zt - 4.0),
                                 box(x1 + WALL - 0.5, x1 + WALL + 20.0, y - 3, y + 3, z0, z0 + 6.0)]))
    c = union([body, flange] + gus)
    cuts = [box(x0, x1, -y0, y0, zf, zt + 1.0),                        # motor pocket
            box(CABLE_SLOT[0] - CABLE_SLOT[1] / 2, CABLE_SLOT[0] + CABLE_SLOT[1] / 2,     # cable slot, open to the top
                *sorted((CABLE_SIDE * (y0 - 1.0), CABLE_SIDE * 60.0)), zf, zt + 1.0),
            box(x0 + 8.0, x1 - 8.0, -y0 + 8.0, y0 - 8.0, z0 + 1.2, zf + 0.01)]   # floor window: motor sits on an 8 mm rim
    cuts += [cyl(2.6, z0 - 1.0, z0 + 7.0, x, y) for x, y in SCREWS_CRADLE]
    return c - union(cuts)


DECK_HOLE = (90.0, 78.0, 15.0)               # on the base: hole (x, y, r) for the drag chain's cable down to the electronics box


def sheet():
    x0, x1, y0, y1, t = SHEET
    s = box(x0, x1, y0, y1, TB - t, TB)
    if BASE:                                 # 2026-12-23 (check_chain): the chain cable goes down through the deck here
        s = s - cyl(DECK_HOLE[2], TB - t - 1.0, TB + 1.0, DECK_HOLE[0], DECK_HOLE[1])
    return s


# ON THE EASYMECH BASE (2026-12-23, user: "try having it on the base"): the same pillar / brackets / cradle on an 18 mm
# plywood DECK bolted onto the EasyMech top plate (M5 through deck + top plate into T-nuts in the frame rails). Beam bottom
# then = 168 + 18 + 4 + 108 = 298 mm: the sim's 300 (mini.urdf Z0), so heights match the sim. The deck stays between the
# raised tote's front posts (x 0.02, y +-0.15) and the top plate's front edge.
EM_TOP = 168.0
DECK = (15.0, 270.0, -130.0, 130.0, 18.0)
BASE = False


def configure(base):
    global SHEET, TB, ZB, PILLAR, BOLTS, CR_TOP, BASE
    BASE = base
    SHEET = DECK if base else (-150.0, 450.0, -350.0, 350.0, 18.0)
    TB = (EM_TOP if base else 0.0) + SHEET[4]
    ZB = TB + FLOOR + MOTOR_DROP
    PILLAR = (CLOSED - 18.0, CLOSED, *PIL_Y, TB, TB + 260.0)
    BOLTS = [(y, z) for z in (ZB + 20.0, ZB + 110.0) for y in BOLT_Y]
    CR_TOP = TB + 50.0                       # walls stop under the motor-flange screw ends (they hang to TB + 54)


def pillar():
    x0, x1, y0, y1, z0, z1 = PILLAR
    holes = [box(x0 - 1, x1 + 1, y - 2.75, y + 2.75, z - 2.75, z + 2.75) for y, z in BOLTS]
    return box(x0, x1, y0, y1, z0, z1) - union(holes)


def motor_box():
    return box(MOTOR['x'][0], MOTOR['x'][1], -MOTOR['y'], MOTOR['y'], TB + FLOOR, TB + FLOOR + FLANGE_TOP)


def write_stl(path, m, scale=1.0):
    me = m.to_mesh(); stlio.write_stl(path, np.asarray(me.vert_properties)[:, :3] * scale, np.asarray(me.tri_verts))


def drawings(sheet_pts, path_sheet, path_pillar):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    x0, x1, y0, y1, t = SHEET
    fig, ax = plt.subplots(figsize=(9, 10))
    ax.add_patch(plt.Rectangle((y0, x0), y1 - y0, x1 - x0, fc=(0.93, 0.86, 0.72), ec='k'))
    px0, px1, py0, py1 = PILLAR[:4]
    ax.add_patch(plt.Rectangle((py0, px0), py1 - py0, px1 - px0, fc=(0.80, 0.70, 0.52), ec='k'))
    c = cradle().bounding_box()
    ax.add_patch(plt.Rectangle((c[1], c[0]), c[4] - c[1], c[3] - c[0], fc=(0.85, 0.85, 0.88), ec='k'))
    for hx, hy in sheet_pts: ax.plot(hy, hx, 'o', ms=6, mfc='w', mec='r', mew=2)
    for hx, hy in SCREWS_CRADLE: ax.plot(hy, hx, 's', ms=6, mfc='w', mec='b', mew=2)
    if BASE:
        ax.add_patch(plt.Circle((DECK_HOLE[1], DECK_HOLE[0]), DECK_HOLE[2], fc='w', ec='g', lw=2))
        ax.text(DECK_HOLE[1] + 18, DECK_HOLE[0], f'cable hole {2 * DECK_HOLE[2]:.0f} mm\n(hole saw)', fontsize=8, color='g', va='center', ha='right')
    ax.annotate('', (y0, x0 - 25), (y1, x0 - 25), arrowprops=dict(arrowstyle='<->')); ax.text(0, x0 - 45, f'{y1 - y0:.0f} mm', ha='center')
    ax.annotate('', (y1 + 25, x0), (y1 + 25, x1), arrowprops=dict(arrowstyle='<->'))
    ax.text(y1 + 35, (x0 + x1) / 2, f'{x1 - x0:.0f} mm', rotation=90, va='center')
    ax.text(0, x1 - 30, 'FRONT (robot faces this way)', ha='center', fontsize=11)
    ax.text((py0 + py1) / 2, px0 - 16, f'pillar: back face {px0 - x0:.0f} mm from the back edge; {y1 - py1:.0f} mm from the LEFT edge, {py0 - y0:.0f} mm from the RIGHT edge', fontsize=8, ha='center', va='top')
    ax.text(c[1] - 6, (c[0] + c[3]) / 2, 'printed motor cradle', fontsize=9)
    ax.text((y0 + y1) / 2, x0 + 15, 'red: L-bracket wood screws (4.5 x 16); blue: cradle wood screws', fontsize=8, color='r', ha='center')
    ax.set_xlim(y1 + 70, y0 - 60); ax.set_ylim(x0 - 70, x1 + 20); ax.set_aspect('equal'); ax.axis('off')   # +y (robot's left) on the LEFT
    ax.text(y1 - 5, x0 + 40, "robot's LEFT", fontsize=9); ax.text(y0 + 5, x0 + 40, "robot's RIGHT", fontsize=9, ha='right')
    ax.set_title('Deck on the EasyMech, 18 mm plywood, top view (4 M5 bolts to the base: drill to match its rails)' if BASE else 'Stand sheet, 18 mm plywood, top view')
    fig.savefig(path_sheet, dpi=110, bbox_inches='tight'); plt.close(fig)
    fig, ax = plt.subplots(figsize=(6, 7))
    x0, x1, y0, y1, z0, z1 = PILLAR
    ax.add_patch(plt.Rectangle((y0, 0), y1 - y0, z1 - z0, fc=(0.80, 0.70, 0.52), ec='k'))
    for y, z in BOLTS:
        ax.add_patch(plt.Circle((y, z - z0), 2.75, fc='w', ec='r', lw=2)); ax.text(y + 5, z - z0 + 4, f'{z - z0:.0f}', fontsize=8)
    ax.text(0, z1 - z0 + 12, f'pillar {y1 - y0:.0f} x {z1 - z0:.0f} x 18 mm plywood; 4 holes 5.5 mm, 40 mm apart; seen from the BACK, the holes are 95 / 135 mm from the RIGHT edge', ha='center', fontsize=9)
    ax.text(0, -18, 'heights from the BOTTOM edge (the edge on the sheet)', ha='center', fontsize=8)
    ax.set_xlim(y0 - 20, y1 + 20); ax.set_ylim(-30, z1 - z0 + 30); ax.set_aspect('equal'); ax.axis('off')
    fig.savefig(path_pillar, dpi=110, bbox_inches='tight'); plt.close(fig)


def scene_parts():
    L, _, _ = brackets()
    return [('desk_stand_ply', sheet()), ('desk_pillar', pillar()), ('stand_cradle', cradle())] + \
           [(f'm5_steel_L{k}', m) for k, m in enumerate(L)]


def scene():
    """guide_render Scene of mini.urdf with the column lowered onto the stand + the stand parts (base_link:<name>)"""
    import tempfile
    from guide_render import Scene
    S = Scene('mini.urdf')
    parts = scene_parts()
    for k in [k for k in S.vis if k[0] == 'base_link' and k[1] in [n for n, _ in parts]]: del S.vis[k]   # mini.urdf's own copy
    if not BASE:
        for k in [k for k in S.vis if k[0] == 'base_link']: del S.vis[k]
    par, O, typ, ax, nm = S.joints['column']; O = O.copy(); O[2, 3] = ZB / 1000.0; S.joints['column'] = (par, O, typ, ax, nm)
    tmp = tempfile.mkdtemp(); names = []
    for n, m in parts:
        fn = os.path.join(tmp, n + '.stl'); write_stl(fn, m, 1e-3)
        S.vis[('base_link', n)] = (np.eye(4), fn, np.ones(3)); names.append('base_link:' + n)
    return S, names


ROBOT = ['column:*', 'carriage:*', 'torso:*', 'neck:*', 'head*:*', 'left_*:*', 'right_*:*']


def main():
    os.makedirs(os.path.join(OUT, 'print_ready_stl'), exist_ok=True)
    L, sheet_pts, pillar_pts = brackets()
    write_stl(os.path.join(OUT, 'print_ready_stl', '01_motor_cradle.stl'), cradle())
    for p in (os.path.join(OUT, 'print_ready_stl', '01_carriage_stop_x2.stl'), os.path.join(OUT, 'board_drawing.png'),
              os.path.join(OUT, 'preview_stand_foot.png')):                 # v1 outputs
        if os.path.exists(p): os.remove(p)
    drawings(sheet_pts, os.path.join(OUT, 'sheet_drawing.png'), os.path.join(OUT, 'pillar_drawing.png'))
    # the deck for the EasyMech (same pillar / brackets / cradle + the chain-cable hole); its 4 M5 bolts into the base's
    # rails are drilled to match the real rails when the base comes, so they are not drawn
    import tempfile
    configure(True); _, deck_pts, _ = brackets()
    drawings(deck_pts, os.path.join(OUT, 'deck_drawing.png'), os.path.join(tempfile.mkdtemp(), 'pillar.png'))
    configure(False)
    with open(os.path.join(OUT, 'fasteners.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['kind', 'size', 'length_mm', 'qty', 'where'])
        w.writerow(['wood screw (pan head)', '4.5', 16, len(sheet_pts) + len(pillar_pts) + len(SCREWS_CRADLE),
                    f'{len(sheet_pts)} L brackets to the sheet, {len(pillar_pts)} L brackets to the pillar, 4 cradle to the sheet; start each with a nail'])
        w.writerow(['socket head', 'M5', 25, len(BOLTS), 'through the pillar into drop-in T-nuts in the C-Beam back-face slots (+ washer)'])
        w.writerow(['fender washer (20 mm outside)', 'M5', '', len(BOLTS), 'under the pillar bolts: spreads the clamp on the plywood'])
        w.writerow(['drop-in T-nut (20-series)', 'M5', '', len(BOLTS), 'C-Beam back-face slots'])
        w.writerow(['steel L bracket, heavy duty with gusset', '100 x 100 x 30, 3 mm', '-', 4, '2 behind the pillar, 2 in front right of the cradle'])
        w.writerow(['plywood 18 mm, cut by the shop', f'600 x 700 + {PILLAR[3] - PILLAR[2]:.0f} x 260', '-', 1, "the sheet + the pillar (ask the shop to drill the pillar's 4 holes)"])
        w.writerow(['rubber mat / anti-slip sheet', '~600 x 700', '-', 1, 'under the sheet'])
    S, names = scene()
    q = {'lift': 0.35 + (SIM_ZB - ZB) / 1000.0, 'left_shoulder_pitch': -0.5, 'right_shoulder_pitch': -0.5,
         'left_elbow_pitch': -0.9, 'right_elbow_pitch': -0.9}
    S.shot(os.path.join(OUT, 'preview_stand.png'), done=ROBOT + names, view=(35, 18), q=q, size=(1000, 1250),
           label='mini on its bench stand')
    S.shot(os.path.join(OUT, 'preview_stand_front.png'), done=ROBOT, new=names[1:], view=(40, 15), q=q, size=(1100, 900),
           fit='new', label='pillar, steel L brackets, motor cradle (orange)')
    S.shot(os.path.join(OUT, 'preview_stand_back.png'), done=ROBOT, new=names[1:], view=(-145, 22), q=q, size=(1100, 900),
           fit='new', label='from behind')
    c = cradle(); print(f'cradle {c.volume() / 1000:.1f} cm3, genus {c.genus()}, bbox {np.round(c.bounding_box(), 1)}')
    print('wrote', OUT)


if __name__ == '__main__':
    main()
