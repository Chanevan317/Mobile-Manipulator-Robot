"""Mini STATIC head (2026-12-29), print CAD in mm: the Orbbec Gemini 2 fixed, no servos. Swaps with the pan / tilt head
(head_cad.py, v5) on the SAME torso, with no change to the torso: the torso's pan-servo sleeve, its top hole and its 4 servo
case screw holes are all it uses.

User (2026-12-29): "a static head holding the gemini2 ... no moving part ... on top of our current torso without changing the
torso ... swap them anytime". Chosen: camera straight ahead, 50 deg down, at the same place as the pan / tilt head's camera at
pan 0 / tilt 50 (camera pose in the model unchanged: neck frame N + head frame H as head_cad, head_pan = 0, head_tilt = 50 deg).

Parts: 01 anchor + 02 static neck (printed, new) + the pan / tilt head's own 02_camera_fork (head_cad.fork, unchanged):
  01 anchor        a copy of the pan servo's case (head_cad's servo frame Sp, cut flat at the output face: no output nub), so it
                   fits the torso's sleeve wherever the servo fits (check: anchor inside the servo's shape). Goes in exactly like
                   the pan servo (up from below ~1 cm in front of its place, then slid back onto the holder's floor). M2 pilots
                   where the servo's case threads are: 2 on top (output face, x -29, y +-10.25), 2 underneath (x -32.8).
  02 static neck   foot plate flat ON the torso top (r 28 round the pan axis + a tab back over the torso's 2 top screw holes),
                   riser, and a cylinder r 12 on the tilt axis between the tilt servo's two horn faces (y -18.7 .. +17.7): the
                   camera fork's prongs sit on its ends as on the servo's horns.
                   ADJUSTABLE TILT (2026-12-30, user): 30..70 deg down, default 50. Each end has a 3 mm wall with 4 curved
                   slots (the fork's 4 screws over the whole range); behind it an open slot (round a hub r 4, open on top)
                   holds an INSERT RING: 2 printed halves (tilt_ring, x 4 in all), 2 M3 inserts each (user has inserts, not
                   nuts), turning with the fork. Screws M3 x 12 (user has them): the fork seats its screw heads 3.5 mm inside
                   its prongs (made for M3 x 6 into a servo horn, 2.5 mm past the prong), so x 6 can't pass the wall; x 12
                   goes 5.5 mm into the insert. Tightening clamps the wall between prong and ring. Loosen 8, turn, tighten.
                   Angle dial on the -y side (output prong side): a 3 mm plate just inside the prong, behind / above the tilt
                   axis, radial ticks every 5 deg, long ticks + 4 mm numbers at 30..70 (40 / 60 nearer, 30 / 50 / 70 farther
                   out), engraved 0.6 mm. Read against the fork's pointer line (head_cad.pointer_cut: a 0.6 mm groove on the
                   output prong, straight back from the axis; cosmetic, the fork still fits the tilt servo). Held by 2 x M2 x 6 into a NECK PLUG (see PLUG) or 2 x M2 x 16 from
                   above through the tab and the torso's 2 top holes into the anchor; the anchor's box shape in the sleeve
                   stops it turning.
  fork             the moving head's camera fork with the Gemini 2 on it, as built (no change, camera stays on it).
Prints: both new parts support-free (foot on the bed; the anchor on its side; the dial plate stands on the bed too).
Swap to static: fork off the tilt servo (8 x M3), tilt servo out of the neck clamp (4 x M2), neck off the pan horn (4 x M3
through its channels), pan servo out (2 x M2 from above, 2 from below), anchor in (2 x M2 x 6 from below), static neck on
(2 x M2 x 16), insert rings in, fork on (8 x M3 x 12 into the ring inserts). Back: the same in reverse (fork onto the tilt servo with its
M3 x 6), then docs/mini_build/04_head.md.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401
import os, sys, math
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import arm_cad as AC
import head_cad as HC
from arm_cad import xf, T, union, cyl, hull, bx, sv
from joint import SERVO, RIM

TILT = 50.0                     # camera tilt, deg down (head_tilt in the URDF): the default setting, model pose
TILT_RANGE = (30.0, 70.0)       # adjustable range (curved slots), deg down
SCREW_L = 12.0                  # fork screws M3 x 12 (user has them): the fork seats their heads 3.5 mm inside its prongs (made for
                                # M3 x 6 into the servo horn: 2.5 mm past the prong), so 8.5 mm past it here: 3 mm wall + 5.5 mm
                                # into the insert (5.7 long, hole 6.0 deep)
SLOT_W = 3.6                    # slot width (M3 shank 3.0)
FACE_WALL = 3.0                 # slotted wall at each end of the axis cylinder
GAP = 7.2                       # open slot behind each wall (along the axis) for the insert ring, round a hub
HUB_R = 4.0                     # hub joining the wall to the bar through the slot
GAP_R = 11.9                    # slot radius (bar r 12: the slot is open all round, and open on top to drop the ring halves in)
RING = dict(r_in=4.4, r_out=11.4, t=6.8, split=0.3, ins_depth=6.0)   # insert ring, 2 halves per end, 4 x M3 insert (your kit)
DIAL = dict(y0=-AC.LD.OUT_F + 0.5, t=2.5, r_in=13.6, minor=(15.5, 19.0), major=(15.5, 21.0), deep=0.6, stroke=0.6, digit_h=4.0)
FOOT_T = 4.0                    # foot plate thickness (z 0..4 on the torso top)
FOOT_R = 28.0                   # as the moving neck's flange
TAB = dict(x=(-34.0, -10.0), y=(-15.0, 15.0))      # foot tab over the 2 top screw holes (N frame)
TOP_HOLES = [(-29.0, 10.25), (-29.0, -10.25)]      # servo-frame case holes on the output face (screws from above)
BOT_HOLES = [(-32.8, 10.25), (-32.8, -10.25)]      # on the socket face (screws from below, as the pan servo's)
M2_PILOT = 1.7                  # M2 self-tapping into PLA
M2_LONG = 16.0                  # head -> anchor screw length (optional route through the torso's 2 top holes)
# NECK PLUG (2026-12-30, user: only M2 x 6, has M2 inserts): a printed plug in the torso top's r 21.5 hole (the moving neck's
# disc turns there; empty in the static head), down onto the anchor's flat top (z -9). Plug -> anchor 2 x M2 x 6 (heads in
# the plug, M2 inserts in the anchor), neck foot -> plug 2 x M2 x 6 (M2 inserts in the plug top). Torso unchanged.
PLUG = dict(r_top=21.0, z_flush=-0.2, z_mid=-4.3, z_bot=-9.0, r_core=11.3)   # flat disc (top z -0.2) on the holder's roof (z -4.4)
# INSERT SLEEVES (x 2): hex tube, M2 insert at its top, flange at its bottom. Up through a hex hole in the plug from below;
# the flange sits in a recess in the disc's underside (trapped by the holder roof), the top stands 2.7 mm over the torso
# into a small pocket under the neck foot: 6.8 mm under the neck's insert, so M2 screws of 4 to 8 mm all work. (Bosses on the
# plug itself: the plug prints top down, they'd hold the disc 2.7 mm off the bed; one wide pocket: a 42 mm roof in the foot.)
SLEEVE = dict(af=5.6, z_top=2.5, z_bot=-4.3, flange_r=3.6, flange_t=1.2, play=0.15)
POCKET = dict(r=3.6, top=2.7)                      # per sleeve, in the neck foot's underside (hex corners r 3.23 + play)
PLUG_NECK = [(16.5, 0.0), (-16.5, 0.0)]           # neck foot -> plug (N), inserts in the plug's disc (4.1 thick); channels ~17 mm down the riser (its lowest spots)
NECK_INS_DEPTH = 4.0                               # M2 inserts up to 4 mm long; below them a 2.2 clearance hole to the disc's bottom
PLUG_ANCH = [(4.0, 6.0), (4.0, -6.0)]              # plug -> anchor (N), inserts in the anchor top
M2I = dict(r=1.6, depth=4.5)                       # M2 heat-set insert hole (hw M2 'ins' 3.2 x 4.5)
M2_HEAD = dict(cb_r=2.3)                           # M2 head counterbore r
NECK_SEAT = FOOT_T                                 # neck screw heads on the foot's top (1.3 mm of foot over the plug)
PLUG_FLOOR = 1.5                                   # plug -> anchor screw heads on a 1.5 mm floor
ANCH_DEEP = 20.0                                   # anchor: 2.2 clearance under its inserts, this deep (long screws)
PARTS = {}


def anchor():
    """dummy pan servo in N: a plain block inside the servo's own shape (Sp), so it fits the torso's sleeve wherever the servo
    fits. The servo's main body (servo z -14..14) is one clean prism; its end caps (|z| 14..15.9) are ribbed, so only two
    solid pads are kept there, round the case screw holes at the back (x -34.9..-24), where the screws go: the top pad seats
    on the holder's lip like the servo, the 4 M2 pilots sit in the pads. No output boss (nothing sits on it)."""
    body = SERVO.slice(0.0).extrude(28.0).translate((0, 0, -14.0))
    pads = union([bx(-34.9, -24.0, -12.2, 12.2, 14.0 - 0.01, RIM), bx(-34.9, -24.0, -12.2, 12.2, -RIM, -14.0 + 0.01)])
    holes = union([cyl(1.3, -RIM - 1.0, RIM + 1.0, x=x, y=y) for (x, y) in TOP_HOLES + BOT_HOLES])
    blk = union([body, pads]) ^ union([SERVO, holes])                     # stays inside the servo (its own screw holes filled)
    cut = []
    for (x, y) in TOP_HOLES:                                             # from the output face side (-z) into the case
        cut.append(cyl(M2_PILOT / 2, -RIM - 1.0, -RIM + 9.0, x=x, y=y, hole=True))
    for (x, y) in BOT_HOLES:                                             # from the socket face side (+z)
        cut.append(cyl(M2_PILOT / 2, RIM - 9.0, RIM + 1.0, x=x, y=y, hole=True))
    ins = [cyl(M2I['r'], PLUG['z_bot'] - M2I['depth'], PLUG['z_bot'] + 1.0, x=x, y=y, hole=True) for (x, y) in PLUG_ANCH] + \
          [hull(cyl(1.1, PLUG['z_bot'] - ANCH_DEEP, PLUG['z_bot'], x=x, y=y), cyl(0.05, PLUG['z_bot'] - ANCH_DEEP, PLUG['z_bot'], x=x - 1.56, y=y))
           for (x, y) in PLUG_ANCH]                                      # teardrop toward N -x (the anchor prints with -x up)
    return xf(blk - union(cut), HC.Sp) - union(ins)          # + 2 M2 inserts in its top for the neck plug


def plug():
    """neck plug in N: disc in the torso top's hole + core and back leg down onto the anchor's top (see PLUG)"""
    P_ = PLUG
    body = union([cyl(P_['r_top'], P_['z_mid'], P_['z_flush']), cyl(P_['r_core'], P_['z_bot'], P_['z_mid'] + 0.1)])
    cut = []
    for (x, y) in PLUG_NECK:                                             # inserts for the neck foot's 2 x M2 x 6
        cut.append(_hex(SLEEVE['af'] + 2 * SLEEVE['play'], P_['z_mid'] - 1.0, P_['z_flush'] + 1.0, x, y))      # sleeve hole
        cut.append(cyl(SLEEVE['flange_r'] + SLEEVE['play'], P_['z_mid'] - 1.0, P_['z_mid'] + SLEEVE['flange_t'] + 0.1, x=x, y=y))  # flange recess
    for (x, y) in PLUG_ANCH:                                             # 2 x M2 x 6 down into the anchor: clearance + head pocket
        cut.append(cyl(1.2, P_['z_bot'] - 1.0, P_['z_flush'] + 1.0, x=x, y=y, hole=True))
        cut.append(cyl(M2_HEAD['cb_r'], P_['z_bot'] + PLUG_FLOOR, P_['z_flush'] + 1.0, x=x, y=y, hole=True))
    return body - union(cut)


def _hex(af, z0, z1, x=0.0, y=0.0):
    """hexagonal prism, af across the flats (flats along y)"""
    r = af / math.sqrt(3.0)
    pts = [(x + r * math.cos(math.radians(60 * k)), y + r * math.sin(math.radians(60 * k))) for k in range(6)]
    return hull(*[cyl(0.01, z0, z1, x=px, y=py) for px, py in pts])


def sleeve(x=0.0, y=0.0):
    """insert sleeve in N at (x, y): hex body + round flange at the bottom, M2 insert from the top, clearance below"""
    S_ = SLEEVE
    body = union([_hex(S_['af'], S_['z_bot'] + S_['flange_t'] - 0.1, S_['z_top'], x, y), cyl(S_['flange_r'], S_['z_bot'], S_['z_bot'] + S_['flange_t'], x=x, y=y)])
    cut = [cyl(M2I['r'], S_['z_top'] - NECK_INS_DEPTH, S_['z_top'] + 1.0, x=x, y=y, hole=True),
           cyl(1.1, S_['z_bot'] - 1.0, S_['z_top'], x=x, y=y, hole=True)]
    return body - union(cut)


def cam_frame(tilt=None):
    """H at the tilt (default TILT), in N (the moving head's head link at pan 0 / that tilt)"""
    return T(0, 0, HC.TZ) @ AC.Ry(TILT if tilt is None else tilt)


CYL_R = 12.0                    # axis cylinder (inside the servo's outline round its shaft: the fork clears it at any tilt)


def hole_points(tilt):
    """the fork's 8 screw axes at a tilt: (servo-frame points on each face, z_face, direction into the neck)"""
    Rt = np.linalg.inv(HC.St) @ cam_frame(tilt) @ T(0, 0, -HC.TZ) @ HC.St    # fork motion seen in the servo frame (turn about z)
    out = []
    for z_face, d in ((-AC.LD.OUT_F, +1.0), (AC.LD.IDL_F, -1.0)):
        for (x, y) in AC.HORN_HOLES:
            p = Rt @ np.array([x, y, z_face, 1.0])
            out.append((p[:2], z_face, d))
    return out


def _zcyl(x, y, r, z0, z1):
    import manifold3d as m3
    return m3.Manifold.cylinder(z1 - z0, r, r, 48).translate((x, y, z0))


def _gap_z(z_face, d):
    return (z_face + d * FACE_WALL, z_face + d * (FACE_WALL + GAP))


def slot_cuts():
    """in the servo frame, both ends: 4 curved slots per face through the wall (the 4 fork screws over the whole tilt range)
    and the open slot behind the wall for the insert ring (round the hub, open on top); returned in N"""
    tilts = np.arange(TILT_RANGE[0], TILT_RANGE[1] + 0.01, 2.0)
    per = [hole_points(t) for t in tilts]
    cuts = []
    for k in range(8):
        z_face, d = per[0][k][1], per[0][k][2]
        z0, z1 = (z_face - 0.5, z_face + FACE_WALL + 0.5) if d > 0 else (z_face - FACE_WALL - 0.5, z_face + 0.5)
        pts = [p[k][0] for p in per]
        for a_, b_ in zip(pts[:-1], pts[1:]):
            cuts.append(hull(_zcyl(*a_, SLOT_W / 2, z0, z1), _zcyl(*b_, SLOT_W / 2, z0, z1)))
    for z_face, d in ((-AC.LD.OUT_F, +1.0), (AC.LD.IDL_F, -1.0)):
        g0, g1 = sorted(_gap_z(z_face, d))
        slot = union([_zcyl(0, 0, GAP_R, g0, g1), bx(-GAP_R, GAP_R, -GAP_R - 2.0, 0.0, g0, g1)])   # servo -y = up (N +z)
        cuts.append(slot - _zcyl(0, 0, HUB_R, g0 - 1, g1 + 1))
    return xf(union(cuts), HC.St)


def ring_half(face=-1, tilt=None):
    """one insert-ring half (servo frame -> N), at the out (-1) or idler (+1) end, turned with the fork to the tilt: a half
    annulus with 2 M3 insert holes opening toward the wall (the fork screws go through the wall's slots into them)"""
    import manifold3d as m3
    R = RING
    z_face, d = (-AC.LD.OUT_F, +1.0) if face < 0 else (AC.LD.IDL_F, -1.0)
    g0, g1 = sorted(_gap_z(z_face, d)); m = (GAP - R['t']) / 2
    z0, z1 = g0 + m, g1 - m
    ann = _zcyl(0, 0, R['r_out'], z0, z1) - _zcyl(0, 0, R['r_in'], z0 - 1, z1 + 1)
    half = ann ^ bx(-20.0, 20.0, R['split'] / 2, 20.0, z0 - 1, z1 + 1)         # the half on servo +y (holes at y +4.95)
    ri = AC.SPEC['M3']['ins'] / 2; cut = []
    for (x, y) in AC.HORN_HOLES:
        if y < 0: continue
        if d > 0:                                                            # wall side = low z
            cut += [_zcyl(x, y, ri, z0 - 0.5, z0 + R['ins_depth']), _zcyl(x, y, ri + 0.4, z0 - 0.5, z0 + 0.6)]
        else:
            cut += [_zcyl(x, y, ri, z1 - R['ins_depth'], z1 + 0.5), _zcyl(x, y, ri + 0.4, z1 - 0.6, z1 + 0.5)]
    half = half - union(cut)
    Rt = np.linalg.inv(HC.St) @ cam_frame(tilt) @ T(0, 0, -HC.TZ) @ HC.St
    return xf(xf(half, Rt), HC.St)


# --------------------------------------------------------------------------- angle dial
DIGITS = {'0': [[(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]], '3': [[(0, 1), (1, 1), (1, 0), (0, 0)], [(0.15, 0.5), (1, 0.5)]],
          '4': [[(0.7, 0), (0.7, 1), (0, 0.35), (1, 0.35)]], '5': [[(1, 1), (0, 1), (0, 0.55), (1, 0.55), (1, 0), (0, 0)]],
          '6': [[(1, 1), (0, 1), (0, 0), (1, 0), (1, 0.5), (0, 0.5)]], '7': [[(0, 1), (1, 1), (0.35, 0)]]}


def tick_dir(t):
    """unit vector (N x, z) from the tilt axis to the dial tick for tilt t: where the fork's pointer line (back of the
    output prong's rim, head frame -x, head_cad.fork) points when the camera is t deg down"""
    return np.array([-math.cos(math.radians(t)), math.sin(math.radians(t))])


def _stroke(p, q, w, y0, y1):
    """engraving groove from 2D (x, z) point p to q, width w, between N y0 .. y1"""
    import manifold3d as m3
    c = [m3.Manifold.cylinder(y1 - y0, w / 2, w / 2, 12).translate((pt[0], pt[1], y0)) for pt in (p, q)]
    return xf(hull(*c), _XZY)


def _xz(r, t):
    return np.array([0.0, HC.TZ]) + r * tick_dir(t)


def dial():
    """(plate, engraving cuts) on the -y side (output prong side): a 3 mm plate just inside the fork prong, behind and above
    the tilt axis, radial ticks every 5 deg (long at 30..70) with numbers; read against the fork's pointer line"""
    import manifold3d as m3
    D = DIAL; y0, y1 = D['y0'], D['y0'] + D['t']
    h = D['digit_h']; w = 0.6 * h; gap = 0.35 * h
    r_near = D['major'][1] + 1.5                                        # 40 / 60 labels (base of the text)
    r_far = r_near + h + 1.5                                            # 30 / 50 / 70 labels (staggered: 10 deg apart is too tight)
    r_out = r_far + h + 1.2
    ts = np.arange(TILT_RANGE[0], TILT_RANGE[1] + 0.01, 5.0)
    pts = [_xz(r, t) for t in np.linspace(ts[0] - 9.0, ts[-1] + 9.0, 25) for r in (D['r_in'], r_out)]
    pts = np.array(pts)
    poly = np.vstack([pts, [[pts[:, 0].min(), 0.0], [0.0, 0.0]]])     # down to the foot: prints on the bed, no overhang
    plate = xf(m3.CrossSection.hull_points(poly.tolist()).extrude(y1 - y0).translate((0, 0, y0)), _XZY)
    plate = plate - xf(cyl(D['r_in'], -60.0, 60.0), HC.St)               # clear of the prong's rim
    cut = []
    ge0, ge1 = y0 - 0.5, y0 + D['deep']
    for t in ts:
        major = abs(t % 10.0) < 1e-6
        r0, r1 = D['major'] if major else D['minor']
        cut.append(_stroke(_xz(r0, t), _xz(r1, t), D['stroke'], ge0, ge1))
        if not major:
            continue
        txt = f'{int(t)}'; up = tick_dir(t); right = np.array([up[1], -up[0]])   # viewer on -y looking +y: x right, z up
        c0 = _xz(r_near if int(t) % 20 == 0 else r_far, t)
        total = len(txt) * w + (len(txt) - 1) * gap
        for i, ch in enumerate(txt):
            ox = -total / 2 + i * (w + gap)
            for pl in DIGITS[ch]:
                q = [c0 + right * (ox + px * w) + up * (py * h) for (px, py) in pl]
                for p1, p2 in zip(q[:-1], q[1:]):
                    cut.append(_stroke(p1, p2, D['stroke'], ge0, ge1))
    return plate, union(cut)


_XZY = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])   # (x, z, y) -> N (x, y, z)


def neck_static():
    axis_cyl = xf(cyl(CYL_R, -AC.LD.OUT_F, AC.LD.IDL_F), HC.St)            # on the tilt axis, y -18.7 .. +17.7
    base = cyl(20.0, FOOT_T - 0.1, FOOT_T) ^ bx(-20.0, 20.0, -AC.LD.OUT_F + 0.5, AC.LD.IDL_F - 0.5, FOOT_T - 0.2, FOOT_T + 0.1)
    riser = hull(base, axis_cyl)                                         # stays between the two horn faces: the prongs clear it
    foot = union([cyl(FOOT_R, 0.0, FOOT_T), bx(*TAB['x'], *TAB['y'], 0.0, FOOT_T)])
    plate, marks = dial()
    body = union([foot, riser, axis_cyl, plate])
    cut = [slot_cuts(), marks]
    for (x, y) in TOP_HOLES:                                              # M2 x 16 down into the anchor: clearance + head counterbore
        cut.append(cyl(1.2, -1.0, FOOT_T + 1.0, x=x, y=y, hole=True))
        cut.append(cyl(2.3, FOOT_T - 1.8, FOOT_T + 60.0, x=x, y=y, hole=True))
    for (x, y) in PLUG_NECK:                                              # M2 x 6 down into the plug's inserts
        cut.append(cyl(1.2, -1.0, FOOT_T + 1.0, x=x, y=y, hole=True))
        cut.append(cyl(M2_HEAD['cb_r'], NECK_SEAT, FOOT_T + 60.0, x=x, y=y, hole=True))
    for (x, y) in PLUG_NECK:                                              # pockets for the plug's 2 bosses
        cut.append(cyl(POCKET['r'], -1.0, POCKET['top'], x=x, y=y))
    return body - union(cut)


def _ring_rest():
    """the other 3 ring halves in place: the second half at each end is the same part turned 180 deg about the axis"""
    out = []
    for face in (-1, +1):
        h = ring_half(face)
        R180 = T(0, 0, HC.TZ) @ AC.Ry(180.0) @ T(0, 0, -HC.TZ)
        out += [h, xf(h, R180)] if face > 0 else [xf(h, R180)]
    return union(out)


def build():
    PARTS.clear()
    PARTS['anchor'] = dict(solid=anchor(), kind='print', note='dummy pan servo in the torso sleeve, 4 x M2 pilots')
    PARTS['neck_static'] = dict(solid=neck_static(), kind='print', note='foot + riser + tilt-axis cylinder with curved slots + insert-ring slots (tilt 30..70, 8 x M3 x 10) + angle dial')
    PARTS['plug'] = dict(solid=plug(), kind='print', note='neck plug in the torso top hole, onto the anchor: 2 x M2 x 6 down + 2 M2 inserts for the neck')
    PARTS['sleeves'] = dict(solid=union([sleeve(x, y) for (x, y) in PLUG_NECK]), kind='print', note='2 insert sleeves in the plug, placed (preview / checks)')
    PARTS['sleeve'] = dict(solid=sleeve(*PLUG_NECK[0]), kind='print', note='insert sleeve (x 2): M2 insert at the top, flange under the plug')
    PARTS['tilt_ring'] = dict(solid=ring_half(-1), kind='print', note='insert ring half (x 4: 2 per end, the other half and the other end alike), 2 x M3 insert')
    PARTS['tilt_rings_rest'] = dict(solid=_ring_rest(), kind='print (same part)', note='the other 3 ring halves, placed (preview / checks)')
    PARTS['camera_fork'] = dict(solid=xf(HC.fork(), cam_frame()), kind='print (head)', note='the pan / tilt head\'s 02_camera_fork, unchanged')
    c, p = HC.camera_solid()
    PARTS['gemini2'] = dict(solid=xf(c, cam_frame()), kind='part', note='Orbbec Gemini 2, 97 g')
    PARTS['usb_plug'] = dict(solid=xf(p, cam_frame()), kind='part', note='90 deg USB-C plug envelope')
    return PARTS


def screw_check():
    """M2 x 16 from the foot tab's counterbore: how deep it goes into the anchor"""
    head_seat = FOOT_T - 1.8
    tip = head_seat - M2_LONG
    case_top = (HC.Sp @ np.array([0, 0, -RIM, 1.0]))[2]                  # anchor's top face under the holes (N z)
    return head_seat, tip, case_top, case_top - tip


if __name__ == '__main__':
    P = build()
    for k, d in P.items():
        bb = d['solid'].bounding_box()
        print(f"{k:12s} {d['kind']:5s} {d['solid'].volume() / 1000:6.1f} cm3  bbox {[round(v, 1) for v in bb]}")
    a = P['anchor']['solid']
    print('anchor outside the pan servo shape (mm3, must be 0):', round((a - sv(HC.Sp)).volume(), 3))
    h = P['neck_static']['solid']
    for n in ('gemini2', 'usb_plug', 'anchor'):
        print(f'static neck vs {n} overlap (mm3):', round((h ^ P[n]['solid']).volume(), 2))
    print('fork / camera / USB plug vs the neck over the tilt range (mm3, must be 0):')
    c_, p_ = HC.camera_solid(); worst = 0.0
    for t in np.arange(TILT_RANGE[0], TILT_RANGE[1] + 0.01, 2.5):
        v = [(h ^ xf(x, cam_frame(t))).volume() for x in (HC.fork(), c_, p_)]
        worst = max(worst, max(v))
        if max(v) > 0.01: print(f'   tilt {t:.1f}: fork {v[0]:.2f}, camera {v[1]:.2f}, plug {v[2]:.2f}')
    print(f'   worst {worst:.3f}')
    bad, n_ok, worst_r = 0, 0, 0.0
    prot = SCREW_L - (AC.LD.HORN_SCREW - 2.5)                          # 8.5 mm past the prong face
    for t in np.arange(TILT_RANGE[0], TILT_RANGE[1] + 0.01, 1.0):     # every screw clear of the neck and inside its insert hole
        rings = union([ring_half(-1, t), ring_half(+1, t)])
        R180 = T(0, 0, HC.TZ) @ AC.Ry(180.0) @ T(0, 0, -HC.TZ)
        rings = union([rings, xf(rings, R180)])
        worst_r = max(worst_r, (h ^ rings).volume())
        for (xy, z_face, d) in hole_points(t):
            z0, z1 = (z_face, z_face + prot) if d > 0 else (z_face - prot, z_face)
            shank = xf(_zcyl(*xy, 1.45, z0 + 0.05 * d, z1), HC.St)
            if (h ^ shank).volume() > 0.01 or (rings ^ shank).volume() > 0.01: bad += 1
            else: n_ok += 1
    print(f'screws M3 x {SCREW_L:.0f}, tilt 30..70 every 1 deg: {n_ok} clear of the neck and inside their insert holes, {bad} not; '
          f'{prot - FACE_WALL:.1f} mm into the insert (hole {RING["ins_depth"]} deep); ring halves vs the neck, worst {worst_r:.3f} mm3')
    a_ = ring_half(-1); print('ring halves at one end overlap each other (mm3):', round((a_ ^ xf(a_, T(0, 0, HC.TZ) @ AC.Ry(180.0) @ T(0, 0, -HC.TZ))).volume(), 3))
    print('dial ticks vs the fork pointer: tick t sits where the pointer is at tilt t (by construction, tick_dir)')
    hs, tip, ct, eng = screw_check()
    print(f'(optional route) M2 x {M2_LONG:.0f}: head seat z {hs:.1f}, tip z {tip:.1f}, anchor top z {ct:.1f} -> {eng:.1f} mm into the anchor')
    pl = P['plug']['solid']; s_, c_ = HC.pan_holder()
    print('neck plug vs torso holder / anchor / neck (mm3, must be 0):', round((pl ^ (s_ - c_)).volume(), 3), round((pl ^ P['anchor']['solid']).volume(), 3),
          round((pl ^ P['neck_static']['solid']).volume(), 3), '| pieces', len(pl.decompose()))
    for L in (4, 5, 6, 8, 10, 12, 16, 20):
        tn = NECK_SEAT - L; ta = PLUG['z_bot'] + PLUG_FLOOR - L
        en = SLEEVE['z_top'] - tn if tn >= SLEEVE['z_bot'] else None; ea = PLUG['z_bot'] - ta if ta >= PLUG['z_bot'] - ANCH_DEEP else None
        print(f"M2 x {L}: neck -> plug {'%.1f mm in' % en if en else 'too long (stops on the torso)'}  |  plug -> anchor {'%.1f mm in' % ea if ea else 'too long'}")
