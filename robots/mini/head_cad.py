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
import os, sys, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import arm_cad as AC
from arm_cad import SF, sv, clamp, prongs, hull, ycyl, bx, xf, T, union, CL, PR_B, PR_T, LD, OUT_F, cyl
from lib import box
from hw import screw_cut

W_TOP = 3.0                  # build_mini W: pan holder grow under the top wall
PAN_C = -(W_TOP + 18.7 + 0.5) - 0.8      # pan servo centre z in N (build_mini Mp, arm-frame convention: -0.8 along the shaft)
TZ = 27.0                    # tilt axis over the torso top
FLANGE_R, FLANGE_GAP = 28.0, 0.8   # neck flange over the torso top: radius, gap (bump stop for the pan servo's shaft)
CAM = dict(x=(-15.1, 15.1), y=(-44.75, 44.75), z=12.5)   # Gemini 2 body round its centre (x back..front glass, y ends, +-z)
SEAT = 25.0                  # camera seat (bottom plate's lower face) over the tilt axis: clears the servo / clamp from -25 to +65 deg tilt
PLT = 4.0                    # seat plate thickness
CAMZ = SEAT + PLT + CAM['z'] # camera centre over the tilt axis
BACK = (CAM['x'][0] - 4.0, CAM['x'][0])   # back plate x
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
    for y in (-22.5, 22.5):                                  # camera back M3s: M3 x 6 from behind, head sunk 1 mm -> 3 mm into the camera (max 3)
        cut.append(xf(cyl(1.7, -20.0, 20.0, hole=True), T(0, y, CAMZ) @ AC.Ry(90)).translate((BACK[0] + 0.01, 0, 0)))
        cut.append(xf(cyl(3.1, -10.0, 1.0, hole=True), T(BACK[0], y, CAMZ) @ AC.Ry(90)))
    cut.append(cyl(3.4, z0 - 1.0, z0 + PLT + 1.0))           # 1/4-20 tripod screw (6.8 mm) under the camera centre
    return body - union(cut)


def camera_solid():
    """Gemini 2 envelope in H (box + a 90 deg USB-C plug in the -y end, cable down)"""
    c = bx(*CAM['x'], *CAM['y'], CAMZ - CAM['z'], CAMZ + CAM['z'])
    plug = bx(-6.0, 6.0, CAM['y'][0] - 12.0, CAM['y'][0], CAMZ - 16.0, CAMZ + 6.0)   # 90 deg USB-C plug, cable pointing down
    return c, plug


def build():
    PARTS.clear()
    PARTS[('neck', 'neck')] = dict(solid=neck(), kind='print', note='disc on the pan horn (4 x M3 x 6) + riser + tilt-servo clamp (4 x M2 x 6)')
    PARTS[('neck', 'tilt_servo')] = dict(solid=sv(St), kind='servo', note='STS3215 (C044)')
    PARTS[('head', 'camera_fork')] = dict(solid=fork(), kind='print', note='fork on both tilt horns (8 x M3 x 6) + camera seat (2 x M3 x 6, opt. 1/4-20 x 5/16")')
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
