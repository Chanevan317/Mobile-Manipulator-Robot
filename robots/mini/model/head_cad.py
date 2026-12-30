"""Mini head v5 (2026-12-18), print CAD in mm: Orbbec Gemini 2 on a pan (torso top) + tilt pair of STS3215.

Why v5: the v4 head had the tilt servo beside the camera's end, 89 mm from the pan axis: from pan +15 deg it hit the C-Beam
behind the torso (head_vs_column check), and the camera hung on a one-sided 4 mm plate (~15 mm deflection for 20 N pushed
front-back on its free end, beam estimate). Now everything stays inside a small circle round the pan axis:
  - tilt servo UNDER the camera, centred, shaft along y, body to the back; held at its rear end by a leader clamp on the NECK
  - camera on a FORK hung on both tilt-servo horns (output + idler, 8 x M3 x 6, as the arm's wrist fork); the fork's top
    is an L seat: bottom plate (1/4-20 tripod screw, optional) + back plate (the camera's 2 x M3 on its back, 45 mm apart)
  - neck = disc on the pan horn (4 x M3 x 6, put in through channels before the tilt servo goes in) + riser to the clamp
Frames (mm): neck N = on the pan axis at the torso's top surface, x forward, z up (pan 0); head H = on the tilt axis
(N (0, 0, TZ)), same axes at tilt 0. Servo frames use arm_cad's convention (SF: socket/idler face +Z, output face -Z).
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, math
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import arm_cad as AC
from arm_cad import SF, sv, clamp, prongs, hull, ycyl, bx, xf, T, union, CL, PR_B, PR_T, LD, OUT_F, cyl
from lib import box
from hw import screw_cut

W_TOP = 3.0                  # build_mini W: pan holder grow under the top wall
PAN_C = -(W_TOP + 18.7 + 0.5) - 0.8      # pan servo centre z in N (output face 4.3 under the top: 1.9 under the top wall; build_mini v25 takes Sp from here)
TZ = 27.0                    # tilt axis over the torso top
FLANGE_R, FLANGE_GAP = 28.0, 0.8   # neck flange over the torso top: radius, gap (bump stop for the pan servo's shaft)
CAM = dict(x=(-15.1, 15.1), y=(-44.75, 44.75), z=12.5)   # Gemini 2 body round its centre (x back..front glass, y ends, +-z)
SEAT = 25.0                  # camera seat (bottom plate's lower face) over the tilt axis: clears the servo / clamp from -25 to +65 deg tilt
PLT = 4.0                    # seat plate thickness
CAMZ = SEAT + PLT + CAM['z'] # camera centre over the tilt axis
BACK = (CAM['x'][0] - 8.0, CAM['x'][0])   # back plate x: 8 mm (2026-12-30, was 4: camera screws M3 x 10, user has no M3 x 6)
PLATE_Y = 34.0               # seat plate half length (y): over both fork arms, short of the camera's ends (USB plug on -y)
Sp = SF((0, 0, -1), (-1, 0, 0), (0.0, 0.0, PAN_C))       # pan servo in N: output up, body to the back
St = SF((0, 1, 0), (-1, 0, 0), (0.0, 0.0, TZ))           # tilt servo in N: output toward -y, idler / sockets toward +y
StH = T(0, 0, -TZ) @ St                                  # tilt servo in H
PARTS = {}


def neck():
    disc = cyl(20.0, PAN_C + 18.7, 3.7)                  # on the pan horn disc (z -4.3 .. 3.7; the top wall's hole is r 21.5)
    disc = disc + cyl(FLANGE_R, FLANGE_GAP, 3.7)         # bump stop: flange 0.8 mm over the torso top (a push lands on the shell)
    cs, cc = clamp(St)
    zc0 = TZ - CL['y']                                   # clamp bottom
    riser = hull(cyl(20.0, 0.0, 3.7), bx(CL['x'][0], CL['x'][1], -CL['z'], CL['z'], zc0, zc0 + 2.0))
    body = union([disc, riser, cs])
    cut = union([cc, sv(St), sv(Sp), xf(LD.horn_cut(OUT_F, 40.0, LD.HORN_SCREW), Sp)])   # 4 x M3 x 6, screw channels open upward
    return body - cut


HOLD_BOT = 4.0    # holder sleeve reaches this far past the socket-end rim (servo frame z RIM + HOLD_BOT)
PAN_IN = 11.0     # v25c: the servo comes up this far in front of its seat, then slides back


def pan_holder():
    """v25 (2026-12-22, user: "how do I insert the head servo, there is no entry ... the shaft is not facing up, it is
    completely closed"): the torso's old holder had the servo upside down (output down) in a closed box. Now (N frame, mm,
    output UP, Sp as the neck uses): a sleeve under the top wall, OPEN AT THE BOTTOM: the servo goes in from below,
    output first (sockets down, cables straight down), and its output end stops on a 2 mm lip (the top wall + collar).
    2 x M2 x 6 from ABOVE through the top wall into the output face's case holes (before the neck goes on; the heads sit
    in 2 holes just outside the neck flange). Front half OPEN (a U): the shell prints on its back, so every face of the
    holder grows straight up (no bridge, no support).
    Returns (solid, cut) in N; the caller intersects the solid with the shell's inside and joins it to the back wall."""
    s = xf(bx(-35.2 - 3.0, 13.5, -12.4 - 3.0, 12.4 + 3.0, -21.0, AC.RIM + HOLD_BOT), Sp)
    play = AC.LD.CLAMP_PLAY
    front = xf(bx(0.0, 30.0, -12.4 - play, 12.4 + play, -18.6, AC.RIM + 40.0), Sp)   # up to the neck cut: no lip ring in front
    # sleeve (arm_cad.sleeve_output_cut, but swept from just past the case's output end: its narrow top (y +-10, to z
    # -18.4) must pass every layer below it on the way out; from the rim only, it caught on a 1.5 mm step; -18.8: the
    # 0.1 mm layers then start on the rim plane z -15.9, no slivers)
    # v25c (2026-12-22, user: "2 screws are not enough ... have the bottom of the servo also covered and screwed, make a small
    # gap at the top for the servo to be inserted, a gap from the curving inward wall"): the sleeve is now CLOSED at the
    # bottom under the servo's back half (a 4 mm floor, 2 x M2 x 6 from below into the socket face's case holes at
    # x -32.8). Way in: the servo comes up from below PAN_IN mm in front of its seat (past the floor), then slides back
    # onto it. The space for that L-shaped path is cut out of the holder, the top wall and the curved front wall (the
    # small gap in front of the neck hole).
    rot = [[0, 0, -1, 0], [0, 1, 0, 0], [1, 0, 0, 0]]          # servo x -> sweep z (exit +1 = toward the front)
    unrot = [[0, 0, 1, 0], [0, 1, 0, 0], [-1, 0, 0, 0]]
    slide = AC.sweep(AC.SERVO.transform(rot), +1, -36.0, 11.0 + PAN_IN, c=play, cz=play).transform(unrot)
    drop = AC.sweep(AC.SERVO, +1, -26.0, AC.RIM + 60.0, c=play, cz=play).translate((PAN_IN, 0.0, 0.0))
    c = [slide, drop, cyl(12.0, -40.0, -AC.RIM, hole=True)]
    for (x, y) in [(-29.0, 10.25), (-29.0, -10.25)]:          # output-face case holes, screws from above (head on a 2 mm lip)
        c.append(AC.case_screw((x, y, -AC.RIM - 0.1 - 2.0), (0, 0, 1), None, cb=30.0))
    for (x, y) in [(-32.8, 10.25), (-32.8, -10.25)]:                       # socket-face case holes (-32.8, +-10.25), screws from below
        c.append(AC.case_screw((x, y, AC.RIM + play + 2.0), (0, 0, -1), None, cb=30.0))
    c.append(cyl(21.5, -30.0, -18.6, hole=True))             # neck disc (r 20) turns down to the horn face: as the top-wall hole
    # v25b (2026-12-22, user: "I don't see any holes for the screws"): the sweep above cleared the plastic over the whole
    # case outline, so the 2 mm lip under the screw heads was gone (the case top sits 2.9 mm below the roof there: the
    # head hole ran straight into that gap). Put back a pad (r 2.8, nothing of the servo's top is within 3 mm of the holes)
    # from the roof down to 0.1 mm over the case: the heads seat on it, and it stops the servo going up.
    pads = []
    for (x, y) in [(-29.0, 10.25), (-29.0, -10.25)]:
        pad = cyl(2.8, -19.0, -AC.RIM - 0.1, x=x, y=y)
        pads.append(pad - AC.case_screw((x, y, -AC.RIM - 0.1 - 2.0), (0, 0, 1), None, cb=30.0))
    return s, union([xf(union(c) - union(pads), Sp), front])


def fork():
    """in H: prongs on both tilt-servo horns, arms up to the camera seat (L: bottom + back plate)"""
    ps, pc = prongs(StH)
    z0 = SEAT
    arms = []
    for zr in (PR_B, PR_T):                                  # servo-frame z ranges of the prongs -> y in H (Z = +y)
        arms.append(hull(ycyl(13.0, *zr), bx(-12.0, 12.0, *zr, z0, z0 + PLT)))
    seat = bx(BACK[0], CAM['x'][1] - 3.0, -PLATE_Y, PLATE_Y, z0, z0 + PLT)
    back = bx(*BACK, -PLATE_Y, PLATE_Y, z0, CAMZ + 9.0)
    gus = [hull(bx(BACK[0], BACK[1], y - 2.0, y + 2.0, z0 + PLT, CAMZ + 6.0), bx(BACK[0], BACK[1] + 12.0, y - 2.0, y + 2.0, z0 + PLT, z0 + PLT + 0.1))
           for y in (-PLATE_Y + 2.0, PLATE_Y - 2.0)]
    body = union([ps] + arms + [seat, back] + gus)
    cut = [pc, sv(StH)]
    for y in (-22.5, 22.5):                                  # camera back M3s: M3 x 10 from behind, head sunk 1 mm in the 8 mm plate -> 3 mm into the camera (max 3)
        cut.append(xf(cyl(1.7, -20.0, 20.0, hole=True), T(0, y, CAMZ) @ AC.Ry(90)).translate((BACK[0] + 0.01, 0, 0)))
        cut.append(xf(cyl(3.1, -10.0, 1.0, hole=True), T(BACK[0], y, CAMZ) @ AC.Ry(90)))
    h = 4.0 / math.sqrt(2)                                   # 4 mm 45 deg chamfer on the back plate's bottom edge (the 8 mm plate
    cut.append(xf(bx(-h, h, -40.0, 40.0, -h, h), T(BACK[0], 0, z0) @ AC.Ry(45)))   # touched the clamp at -23 deg; clear to -25 again)
    cut.append(cyl(3.4, z0 - 1.0, z0 + PLT + 1.0))           # 1/4-20 tripod screw (6.8 mm) under the camera centre
    cut.append(pointer_cut())
    return body - union(cut)


def pointer_cut():
    """tilt pointer for the STATIC head's angle dial (head_static_cad): a 0.6 mm groove on the output prong, straight back
    from the tilt axis (H -x): across the rim and on the outer face from r 9.5 to the rim. Cosmetic: the fork still fits the
    tilt servo as before."""
    import numpy as np, math
    d = np.linalg.inv(StH)[:3, :3] @ np.array([-1.0, 0.0, 0.0])        # H -x in the servo frame (in its x-y plane)
    a = math.degrees(math.atan2(d[1], d[0]))
    rim = bx(12.4, 13.5, -0.4, 0.4, PR_B[0] - 0.5, PR_B[1] - 0.6)       # along the rim (stops short of the inner face)
    face = bx(9.5, 13.5, -0.4, 0.4, PR_B[0] - 0.5, PR_B[0] + 0.6)       # on the outer face
    return xf(union([rim, face]), StH @ AC.Rz(a))


def camera_solid():
    """Gemini 2 envelope in H (box + a 90 deg USB-C plug in the -y end, cable down)"""
    c = bx(*CAM['x'], *CAM['y'], CAMZ - CAM['z'], CAMZ + CAM['z'])
    plug = bx(-6.0, 6.0, CAM['y'][0] - 12.0, CAM['y'][0], CAMZ - 16.0, CAMZ + 6.0)   # 90 deg USB-C plug, cable pointing down
    return c, plug


def build():
    PARTS.clear()
    PARTS[('neck', 'neck')] = dict(solid=neck(), kind='print', note='disc on the pan horn (4 x M3 x 6) + riser + tilt-servo clamp (4 x M2 x 6)')
    PARTS[('neck', 'tilt_servo')] = dict(solid=sv(St), kind='servo', note='STS3215 (C044)')
    PARTS[('head', 'camera_fork')] = dict(solid=fork(), kind='print', note='fork on both tilt horns (8 x M3 x 6) + camera seat (2 x M3 x 10, opt. 1/4-20 x 5/16")')
    c, p = camera_solid()
    PARTS[('head', 'gemini2')] = dict(solid=c, kind='part', note='Orbbec Gemini 2, 97 g')
    PARTS[('head', 'usb_plug')] = dict(solid=p, kind='part', note='USB-C plug envelope')
    return PARTS


if __name__ == '__main__':
    P = build()
    for k, d in P.items():
        bb = d['solid'].bounding_box()
        print(k, d['kind'], f"{d['solid'].volume() / 1000:.1f} cm3", [round(v, 1) for v in bb])
    # tilt sweep: fork + camera vs neck + tilt servo
    fixed = P[('neck', 'neck')]['solid'] + P[('neck', 'tilt_servo')]['solid']
    for tdeg in range(-30, 76, 5):
        R = T(0, 0, TZ) @ AC.Ry(tdeg)
        mov = [xf(P[('head', n)]['solid'], R) for n in ('camera_fork', 'gemini2', 'usb_plug')]
        hits = [round((m ^ fixed).volume(), 1) for m in mov]
        if any(h > 0.5 for h in hits): print('tilt', tdeg, 'fork / camera / plug vs neck + servo mm3:', hits)
