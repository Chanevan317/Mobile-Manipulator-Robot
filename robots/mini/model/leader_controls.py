"""Mini leader CONTROLS (2026-12-23, user chose every recommendation of CAD/mini/leader/controls_proposal.md):
  - 4 FS-1 momentary foot switches on a printed PEDAL TRAY on the floor: left foot HOLD (outer) + EPISODE (inner), right foot
    LIFT DOWN (inner) + LIFT UP (outer); the 4 pedal cables join in a wiring box on the tray's bridge -> ONE 6-core cable
    -> GX12 5-pin socket in the FLOOR of the leader's electronics case (next to the Pico's USB, down the post).
  - In the case: REST + HEAD 16 mm metal push buttons and a WS2812 status LED in the TOP face (the operator stands behind
    the post and looks down on it), a 12 mm passive buzzer glued under the top (sound holes), and a small INPUT BOARD
    (perfboard: per input a 4.7 k pull-up, 1 k in series, 100 nF to GND) on the case floor, held by 2 more case clips.
  - E-STOP: 22 mm latching red mushroom with 2 NC contact blocks in a printed box on the desk; it cuts the 7.5 V lines from
    both Mean Well supplies to the follower's servo boards (hardware, whatever the PC / Pico do).
Bought-part sizes are ASSUMED (sellers differ): measure each when it arrives and change the numbers below, then run
export/export_leader.py again. Everything prints without support (checks/check_leader_controls.py).
Frames: case parts in the leader TORSO frame (leader_cad: case x 77.5..120 (lid in front, +x), y +-72, z 112..170; it
prints on its back wall, +x up); pedal tray: x forward (toes), y left, z up, floor z 0, centred between the feet; e-stop
box: z up from the desk, panel on top. mm."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import math
import numpy as np
from lib import M, box, cyl, union, xf, T, Rz, basis
from hw import screw_cut, insert_cut
import leader_cad as L

# ------------------------------------------------------------------ bought parts (ASSUMED, measure)
FS1 = dict(L=100.0, W=66.0, H=33.0)        # FS-1 foot switch: length (heel -> toe), width, height; cable out at the heel
PLAY = 1.0                                 # pocket play round the pedal, each side
GX12 = dict(r=6.1, nut_r=8.0, depth=22.0)  # GX12 5-pin panel socket: M12 thread (12.2 hole), nut ~16, inside incl. solder cups
BTN = dict(r=8.1, nut_r=10.0, depth=31.0)  # 16 mm metal momentary button (hole 16.2), nut ~20, body + tabs behind the panel
LED = dict(pcb_r=5.2, hole_r=2.0, pocket=1.2)   # WS2812B on its ~10 mm round PCB, glued into a pocket behind a 4 mm hole
BUZ = dict(r=6.2, h=9.5, pocket=0.8)       # 12 mm passive piezo buzzer, glued into a shallow pocket, 3 sound holes
INB = dict(x=(94.0, 116.0), y=(24.0, 54.0))    # input perfboard 22 x 30 (8 x 11 holes) on the case floor
ESTOP = dict(r=11.15, head_r=20.0, depth=62.0, key=(3.2, 1.7))   # 22 mm e-stop: hole 22.3 + anti-turn notch, 2 NC blocks
CABLE6_R = 3.0                             # 6-core pedal cable (or a cut Ethernet cable) radius
PEDAL_CABLE_R = 3.0                        # each FS-1's own cable

# ------------------------------------------------------------------ helpers
SQ2 = math.sqrt(2.0)


def tear(p, axis, r, d0, d1, up):
    """hole along `axis` from p + d0 * axis to p + d1 * axis, radius r, with a 45 deg point toward `up` (support-free)"""
    a = np.asarray(axis, float); a /= np.linalg.norm(a)
    u = np.asarray(up, float); u = u - a * (u @ a); u /= np.linalg.norm(u)
    c = M.batch_hull([cyl(r, d0, d1, hole=True), cyl(0.05, d0, d1, n=6).translate((r * SQ2, 0, 0))])
    return xf(c, basis(tuple(u), tuple(np.cross(a, u)), tuple(a), tuple(p)))


def zip_anchor(x, y, z0, along='x'):
    """printed zip-tie anchor on a floor at z0: a 6 mm bridge 2 mm over the floor (the tie passes under it, across
    `along`), posts 2 mm; the cable lies across the bridge"""
    if along == 'x':
        return union([box(x - 5.0, x - 3.0, y - 2.5, y + 2.5, z0 - 0.01, z0 + 4.0), box(x + 3.0, x + 5.0, y - 2.5, y + 2.5, z0 - 0.01, z0 + 4.0),
                      box(x - 5.0, x + 5.0, y - 2.5, y + 2.5, z0 + 2.2, z0 + 4.0)])
    return xf(zip_anchor(0.0, 0.0, z0), T(x, y, 0) @ Rz(90))


# ------------------------------------------------------------------ in the leader's electronics case (torso frame)
X0, X1 = L.CASE_X; Z0, Z1 = L.CASE_Z; CW = L.CW; XI = X0 + CW
UP_CASE = (1.0, 0.0, 0.0)                  # the case prints on its back wall: +x up
BTNS = {'rest': (109.0, 36.0), 'head': (109.0, -36.0)}    # (x, y) on the top face; nuts clear the TCA9548As' headers (x <= ~95)
LED_AT = (106.0, 0.0)
BUZ_AT = (103.0, 55.0)
GX_AT = (106.0, -52.0)                     # on the floor, off to the side: clear of the HEAD button's solder tabs above it
INB_PAD = 2.5                              # input board pad height (as the case modules)


def _floor_block(x0, x1, y0, y1, h):
    """block on the case floor's inner face, h tall, with a 45 deg underside toward -x (the case prints +x up)"""
    zf = Z0 + CW - 0.5
    return M.batch_hull([box(x0, x1, y0, y1, zf, zf + 0.5 + h), box(x0 - h, x0, y0, y1, zf, zf + 0.5)])


def input_clip_spots():
    """[(screw x, y, unit vector toward the board (dy))]: 2 clips on the input board's short (y) ends"""
    xc = sum(INB['x']) / 2
    return [(xc, INB['y'][0] - L.CLIP_SCR, 1.0), (xc, INB['y'][1] + L.CLIP_SCR, -1.0)]


def input_clip_frame(x, y, u):
    zt = Z0 + CW + INB_PAD + L.PCB_T
    return basis((0.0, u, 0.0), tuple(np.cross((0, 0, 1.0), (0.0, u, 0.0))), (0.0, 0.0, 1.0), (x, y, zt))


def case_adds():
    """solids added inside the case: the input board pad + its 2 clip bosses"""
    out = [_floor_block(*INB['x'], *INB['y'], INB_PAD)]
    out += [_floor_block(x - 3.0, x + 3.0, y - 3.0, y + 3.0, INB_PAD + L.PCB_T) for x, y, u in input_clip_spots()]
    return out


def case_cuts():
    """holes / pockets in the case: buttons + LED + buzzer in the top, GX12 in the floor, the clips' pilot holes"""
    c = []
    for x, y in BTNS.values():
        c.append(tear((x, y, Z1), (0, 0, -1), BTN['r'], -1.0, CW + 1.0, UP_CASE))
    zi = Z1 - CW                                                  # top's inner face
    c.append(tear((*LED_AT, zi), (0, 0, 1), LED['hole_r'], -1.0, CW + 1.0, UP_CASE))
    c.append(tear((*LED_AT, zi), (0, 0, 1), LED['pcb_r'], -1.0, LED['pocket'], UP_CASE))
    c.append(tear((*BUZ_AT, zi), (0, 0, 1), BUZ['r'], -1.0, BUZ['pocket'], UP_CASE))
    for dy in (-3.5, 0.0, 3.5):                                   # sound holes
        c.append(tear((BUZ_AT[0], BUZ_AT[1] + dy, zi), (0, 0, 1), 1.0, -1.0, CW + 1.0, UP_CASE))
    c.append(tear((*GX_AT, Z0), (0, 0, 1), GX12['r'], -1.0, CW + 1.0, UP_CASE))
    zt = Z0 + CW + INB_PAD + L.PCB_T
    c += [cyl(0.8, zt - 5.0, zt + 0.1, x, y, hole=True) for x, y, u in input_clip_spots()]
    return c


def case_parts():
    """bought parts in the case, for the pictures / sim: [(name, solid, rgba)]"""
    METAL, BLACK, GREEN = '0.75 0.75 0.78 1', '0.08 0.08 0.09 1', '0.10 0.45 0.20 1'
    out = []
    for nm, (x, y) in BTNS.items():
        out.append((f'button_{nm}', union([cyl(9.0, Z1, Z1 + 2.5, x, y), cyl(6.5, Z1 + 2.5, Z1 + 4.0, x, y),
                                           cyl(BTN['r'] - 0.1, Z1 - BTN['depth'], Z1, x, y), cyl(BTN['nut_r'], Z1 - CW - 3.0, Z1 - CW, x, y)]), METAL))
    out.append(('status_led', cyl(LED['pcb_r'] - 0.2, Z1 - CW - 1.6, Z1 - CW + LED['pocket'], *LED_AT), GREEN))
    out.append(('buzzer', cyl(BUZ['r'] - 0.2, Z1 - CW - BUZ['h'], Z1 - CW + BUZ['pocket'], *BUZ_AT), BLACK))
    out.append(('gx12_socket', union([cyl(7.5, Z0 - 2.0, Z0, *GX_AT), cyl(GX12['r'] - 0.1, Z0 - 6.0, Z0 + GX12['depth'], *GX_AT),
                                      cyl(GX12['nut_r'], Z0 + CW, Z0 + CW + 2.5, *GX_AT)]), METAL))
    zb = Z0 + CW + INB_PAD
    out.append(('input_board', box(*INB['x'], *INB['y'], zb, zb + L.PCB_T), GREEN))
    return out


# ------------------------------------------------------------------ pedal tray (tray frame, floor z 0)
FT = 3.0                                   # floor plate
RIB_W, RIB_H = 8.0, 16.0                   # ribs between / beside the pedals, height over the floor plate (the foot feels them)
LIP = (4.0, 8.0)                           # front / rear lip: thickness, height (the pedal cable passes over the rear lip)
CH = 26.0                                  # cable channel behind the pockets
PW, PL = FS1['W'] + 2 * PLAY, FS1['L'] + 2 * PLAY
MOD_HW = PW + 1.5 * RIB_W                  # module half width
PAIR_Y = 150.0                             # each foot pair's centre |y| (pocket centres 112 / 188: a natural stance)
XF0, XF1 = -LIP[0] - CH, PL + LIP[0]       # tray x range
BR_Y = PAIR_Y - MOD_HW                     # bridge half width (70)
JB = dict(x=(-CH - LIP[0], 16.0), y=29.4, h=26.0, w=2.4)   # wiring box on the bridge: x range, inner half width, height, wall
RUBBER = 5.5                               # recesses for 10 mm stick-on rubber feet, 1 mm deep
PEDALS = {'hold': 1, 'episode': 1, 'lift_down': -1, 'lift_up': -1}


def pocket_y(name):
    s = PEDALS[name]; outer = name in ('hold', 'lift_up')
    return s * (PAIR_Y + (1 if outer else -1) * (PW / 2 + RIB_W / 2))


def _feet(pts):
    return [cyl(RUBBER, -0.1, 1.0, x, y, hole=True) for x, y in pts]


def tray_module(s):
    """one foot's pair of pockets (s = +1 left, -1 right), with 2 inserts in the inner rib for the bridge"""
    yc = s * PAIR_Y
    y0, y1 = yc - MOD_HW, yc + MOD_HW
    base = box(XF0, XF1, y0, y1, 0.0, FT)
    rib_y = [yc - MOD_HW + RIB_W / 2, yc, yc + MOD_HW - RIB_W / 2]
    ribs = [box(-LIP[0], XF1, y - RIB_W / 2, y + RIB_W / 2, FT, FT + RIB_H) for y in rib_y]
    lips = [box(PL, XF1, y0, y1, FT, FT + LIP[1]), box(-LIP[0], 0.0, y0, y1, FT, FT + LIP[1])]
    back = box(XF0, XF0 + 2.4, y0, y1, FT, FT + 10.0)            # channel back wall
    anchors = [zip_anchor(XF0 + CH / 2 + 1.0, y, FT, along='x') for y in (yc - 38.0, yc + 38.0)]
    m = union([base] + ribs + lips + [back] + anchors)
    face = yc - s * MOD_HW                                       # inner face (toward the bridge)
    cuts = [insert_cut((x, face, FT + RIB_H / 2), (0, s, 0), 'M3', length=5.7) for x in (25.0, 75.0)]
    cuts += _feet([(XF0 + 12, yc - MOD_HW + 12), (XF0 + 12, yc + MOD_HW - 12), (XF1 - 12, yc - MOD_HW + 12), (XF1 - 12, yc + MOD_HW - 12)])
    # (the channel is open at both ends: the pedal cables run on to the bridge's wiring box)
    return m - union(cuts)


def tray_bridge():
    """plate between the modules, 2 flanges (2 x M3 x 16 into each module's inner rib), the wiring box (lid separate)"""
    base = box(XF0, XF1, -BR_Y, BR_Y, 0.0, FT)
    fl = [box(0.0, PL, *sorted((s * (BR_Y - 8.0), s * BR_Y)), FT, FT + RIB_H) for s in (1, -1)]
    x0, x1 = JB['x']; yi, w, h = JB['y'], JB['w'], JB['h']
    jb = box(x0, x1, -yi - w, yi + w, FT, FT + h) - box(x0 + w, x1 - w, -yi, yi, FT, FT + h + 1.0)
    posts = [box(x, x + 7.0, y, y + 7.0, FT, FT + h) for x in (x0 + w - 0.01, x1 - w - 6.99) for y in (-yi - 0.01, yi - 6.99)]
    anch = [zip_anchor(x0 + 14.0, y, FT, along='x') for y in (-yi + 9.0, yi - 9.0)] + [zip_anchor(x1 - 12.0, 0.0, FT, along='y')]
    m = union([base] + fl + [jb] + posts + anch)
    zc = FT + 9.0
    cuts = []
    for s in (1, -1):
        cuts += [screw_cut((x, s * (BR_Y - 8.0), FT + RIB_H / 2), (0, s, 0), 'M3', 16.0, cb=20.0) for x in (25.0, 75.0)]
        cuts += [tear((x0 + 12.0 + k * 13.0, s * (yi + w), zc), (0, s, 0), PEDAL_CABLE_R + 0.4, -w - 1.0, 1.0, (0, 0, 1)) for k in (0, 1)]
    cuts.append(tear((x1, 0.0, zc), (1, 0, 0), CABLE6_R + 0.4, -w - 1.0, 1.0, (0, 0, 1)))          # out to the leader case
    cuts += [insert_cut((x + 3.5, y + 3.5, FT + h), (0, 0, -1), 'M3', length=5.7) for x in (x0 + w, x1 - w - 7.0) for y in (-yi, yi - 7.0)]
    cuts += _feet([(XF0 + 12, -BR_Y + 14), (XF0 + 12, BR_Y - 14), (XF1 - 12, -BR_Y + 14), (XF1 - 12, BR_Y - 14)])
    return m - union(cuts)


def tray_lid():
    x0, x1 = JB['x']; yi, w, h = JB['y'], JB['w'], JB['h']
    lid = box(x0, x1, -yi - w, yi + w, FT + h, FT + h + 2.5)
    return lid - union([screw_cut((x + 3.5, y + 3.5, FT + h + 2.5), (0, 0, -1), 'M3', 6.0) for x in (x0 + w, x1 - w - 7.0) for y in (-yi, yi - 7.0)])


def pedal_dummy(name):
    """an FS-1 in its pocket (picture / sim): body + hinged top"""
    y = pocket_y(name); L_, W_, H_ = FS1['L'], FS1['W'], FS1['H']
    body = box(PLAY, PLAY + L_, y - W_ / 2, y + W_ / 2, FT, FT + 12.0)
    top = M.batch_hull([box(PLAY, PLAY + 10.0, y - W_ / 2 + 2, y + W_ / 2 - 2, FT + 12.0, FT + H_),
                        box(PLAY + L_ - 6.0, PLAY + L_, y - W_ / 2 + 2, y + W_ / 2 - 2, FT + 12.0, FT + 16.0)])
    return union([body, top])


# ------------------------------------------------------------------ e-stop box (box frame: z up from the desk, panel on top)
EB_O, EB_W, EB_P, EB_L = 64.0, 3.0, 4.0, 3.0    # outer square, wall, panel, bottom lid
EB_H = EB_L + ESTOP['depth'] + 10.0 + EB_P       # bottom lid + e-stop body + 10 mm for the wires + panel


def estop_box():
    """the box, printed upside down (panel on the bed): 22.3 hole + notch, 4 corner posts with inserts at the open end,
    2 cable holes in the back wall (-x: supplies in / boards out)"""
    h = EB_O / 2
    m = box(-h, h, -h, h, EB_L, EB_H) - box(-h + EB_W, h - EB_W, -h + EB_W, h - EB_W, EB_L - 1.0, EB_H - EB_P)
    posts = [box(x, x + 8.0, y, y + 8.0, EB_L, EB_H - EB_P + 0.01) for x in (-h + EB_W - 0.01, h - EB_W - 7.99) for y in (-h + EB_W - 0.01, h - EB_W - 7.99)]
    m = union([m] + posts)
    k = ESTOP['key']
    cuts = [cyl(ESTOP['r'], EB_H - EB_P - 1.0, EB_H + 1.0, hole=True), box(-k[0] / 2, k[0] / 2, ESTOP['r'] - 0.5, ESTOP['r'] + k[1], EB_H - EB_P - 1.0, EB_H + 1.0)]
    cuts += [tear((-h, y, EB_L + 14.0), (1, 0, 0), PEDAL_CABLE_R + 0.6, -1.0, EB_W + 1.0, (0, 0, -1)) for y in (-12.0, 12.0)]   # print up = -z
    cuts += [insert_cut((x + 4.0, y + 4.0, EB_L), (0, 0, 1), 'M3', length=5.7) for x in (-h + EB_W, h - EB_W - 8.0) for y in (-h + EB_W, h - EB_W - 8.0)]
    return m - union(cuts)


def estop_lid():
    """bottom lid with 2 ears (wood screws / clamp to the desk) and 2 zip-tie anchors for the 2 cables (strain relief)"""
    h = EB_O / 2
    lid = union([box(-h, h, -h, h, 0.0, EB_L), box(-h, h - 30.0, -h - 18.0, h + 18.0, 0.0, EB_L)] +
                [zip_anchor(-h + EB_W + 10.0, y, EB_L, along='y') for y in (-12.0, 12.0)])
    cuts = [screw_cut((x + 4.0, y + 4.0, EB_L), (0, 0, 1), 'M3', 6.0, cb=EB_L + 1.0) for x in (-h + EB_W, h - EB_W - 8.0) for y in (-h + EB_W, h - EB_W - 8.0)]
    cuts += [cyl(2.3, -1.0, EB_L + 1.0, -h + 12.0, s * (h + 9.0), hole=True) for s in (1, -1)]
    return lid - union(cuts)


def estop_dummy():
    """the mushroom + its blocks (picture / sim)"""
    return union([cyl(ESTOP['head_r'], EB_H + 8.0, EB_H + 20.0), cyl(14.0, EB_H, EB_H + 8.0),
                  box(-18.0, 18.0, -15.0, 15.0, EB_H - EB_P - ESTOP['depth'], EB_H - EB_P)])


# ------------------------------------------------------------------ all printed parts + where they sit in the leader scene
def parts():
    """{name: solid} in their own frames (case parts are inside leader_cad's station)"""
    return {'pedal_tray_left': tray_module(1), 'pedal_tray_right': tray_module(-1), 'pedal_bridge': tray_bridge(),
            'pedal_box_lid': tray_lid(), 'estop_box': estop_box(), 'estop_lid': estop_lid()}


TRAY_AT = (-60.0, 0.0)                     # tray origin in the torso frame (x, y): pockets in front of the standing operator's feet
ESTOP_AT = (200.0, -230.0)                 # e-stop box on the desk, right of the leader


def scene_parts(floor_z):
    """[(name, solid in the torso frame, rgba)] for the leader scene: tray + pedals on the floor, e-stop on the desk
    (named desk_*: view_leader.py --leader_only hides it with the desk)"""
    PRINT, DARK, RED, YEL = '0.25 0.45 0.80 1', '0.15 0.15 0.16 1', '0.85 0.10 0.10 1', '0.95 0.80 0.10 1'
    Tt = T(TRAY_AT[0], TRAY_AT[1], floor_z); Te = T(ESTOP_AT[0], ESTOP_AT[1], L.TABLE_Z)
    P = parts()
    out = [(n, xf(P[n], Tt), PRINT) for n in ('pedal_tray_left', 'pedal_tray_right', 'pedal_bridge', 'pedal_box_lid')]
    out += [(f'pedal_{n}', xf(pedal_dummy(n), Tt), DARK) for n in PEDALS]
    out += [('desk_estop_box', xf(union([P['estop_box'], P['estop_lid']]), Te), YEL), ('desk_estop', xf(estop_dummy(), Te), RED)]
    return out
