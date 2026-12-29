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
                   camera fork's prongs sit on its ends as on the servo's horns, 4 + 4 M3 x 6 into M3 heat-set inserts placed
                   on the horn hole pattern turned 50 deg, so the fork can only go on at tilt 50. Held by 2 x M2 x 16 from
                   above through the tab and the torso's 2 top holes into the anchor; the anchor's box shape in the sleeve
                   stops it turning.
  fork             the moving head's camera fork with the Gemini 2 on it, as built (no change, camera stays on it).
Prints: both new parts support-free (foot on the bed; the anchor on its side).
Swap to static: fork off the tilt servo (8 x M3), tilt servo out of the neck clamp (4 x M2), neck off the pan horn (4 x M3
through its channels), pan servo out (2 x M2 from above, 2 from below), anchor in (2 x M2 x 6 from below), static neck on
(2 x M2 x 16), fork on (8 x M3 x 6). Back: the same in reverse, then docs/mini_build/04_head.md.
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

TILT = 50.0                     # camera tilt, deg down (head_tilt in the URDF)
FOOT_T = 4.0                    # foot plate thickness (z 0..4 on the torso top)
FOOT_R = 28.0                   # as the moving neck's flange
TAB = dict(x=(-34.0, -10.0), y=(-15.0, 15.0))      # foot tab over the 2 top screw holes (N frame)
TOP_HOLES = [(-29.0, 10.25), (-29.0, -10.25)]      # servo-frame case holes on the output face (screws from above)
BOT_HOLES = [(-32.8, 10.25), (-32.8, -10.25)]      # on the socket face (screws from below, as the pan servo's)
M2_PILOT = 1.7                  # M2 self-tapping into PLA
M2_LONG = 16.0                  # head -> anchor screw length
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
    return xf(blk - union(cut), HC.Sp)


def cam_frame():
    """H at the fixed tilt, in N (the moving head's head link at pan 0 / tilt TILT)"""
    return T(0, 0, HC.TZ) @ AC.Ry(TILT)


CYL_R = 12.0                    # axis cylinder (inside the servo's outline round its shaft: the fork clears it at any tilt)


def tear_insert(x, y, z_face, d, r=AC.SPEC['M3']['ins'] / 2, depth=AC.SPEC['M3']['ins_d']):
    """M3 heat-set insert hole along servo z (sideways in print): teardrop pointing up (N +z = servo -y), so it prints
    without support; mouth widened 0.4 for the insert's lead-in"""
    import manifold3d as m3
    def tear(rr):
        c = m3.CrossSection.circle(rr / math.cos(math.pi / 32), 32)
        a = math.radians(50.0)                                           # sides 50 deg from horizontal (45 sits on the limit)
        tip = m3.CrossSection([[(rr * math.sin(a), -rr * math.cos(a)), (-rr * math.sin(a), -rr * math.cos(a)), (0.0, -rr / math.cos(a))]])   # counter-clockwise
        return (c + tip).translate((x, y))
    z0, z1 = (z_face - 0.5, z_face + depth) if d > 0 else (z_face - depth, z_face + 0.5)
    hole = tear(r).extrude(z1 - z0).translate((0, 0, z0))
    lead = tear(r + 0.4).extrude(0.9).translate((0, 0, z_face - 0.5 if d > 0 else z_face - 0.4))
    return hole + lead


def horn_inserts():
    """M3 insert holes (N frame) on both horn faces, on the hole pattern turned with the fork to TILT; returns (cuts, points)"""
    Rt = np.linalg.inv(HC.St) @ cam_frame() @ T(0, 0, -HC.TZ) @ HC.St    # fork motion seen in the servo frame (turn about z)
    cuts, pts = [], []
    for z_face, d in ((-AC.LD.OUT_F, +1.0), (AC.LD.IDL_F, -1.0)):        # into the cylinder from each face
        for (x, y) in AC.HORN_HOLES:
            p = Rt @ np.array([x, y, z_face, 1.0])
            cuts.append(xf(tear_insert(p[0], p[1], z_face, d), HC.St))
            pts.append((HC.St @ np.array([p[0], p[1], z_face, 1.0]))[:3])
    return cuts, pts


def neck_static():
    axis_cyl = xf(cyl(CYL_R, -AC.LD.OUT_F, AC.LD.IDL_F), HC.St)            # on the tilt axis, y -18.7 .. +17.7
    base = cyl(20.0, FOOT_T - 0.1, FOOT_T) ^ bx(-20.0, 20.0, -AC.LD.OUT_F + 0.5, AC.LD.IDL_F - 0.5, FOOT_T - 0.2, FOOT_T + 0.1)
    riser = hull(base, axis_cyl)                                         # stays between the two horn faces: the prongs clear it
    foot = union([cyl(FOOT_R, 0.0, FOOT_T), bx(*TAB['x'], *TAB['y'], 0.0, FOOT_T)])
    body = union([foot, riser, axis_cyl])
    cut, _ = horn_inserts()
    for (x, y) in TOP_HOLES:                                              # M2 x 16 down into the anchor: clearance + head counterbore
        cut.append(cyl(1.2, -1.0, FOOT_T + 1.0, x=x, y=y, hole=True))
        cut.append(cyl(2.3, FOOT_T - 1.8, FOOT_T + 60.0, x=x, y=y, hole=True))
    fork = xf(HC.fork(), cam_frame())                                     # fork at TILT: must not overlap (check), cut anyway
    return body - union(cut) - fork


def build():
    PARTS.clear()
    PARTS['anchor'] = dict(solid=anchor(), kind='print', note='dummy pan servo in the torso sleeve, 4 x M2 pilots')
    PARTS['neck_static'] = dict(solid=neck_static(), kind='print', note='foot + riser + tilt-axis cylinder, 8 x M3 inserts (fork at 50 deg)')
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
    fork_raw = xf(HC.fork(), cam_frame())
    for n in ('gemini2', 'usb_plug', 'anchor'):
        print(f'static neck vs {n} overlap (mm3):', round((h ^ P[n]['solid']).volume(), 2))
    body_nocut = union([cyl(FOOT_R, 0.0, FOOT_T), hull(cyl(20.0, FOOT_T - 0.1, FOOT_T) ^ bx(-20.0, 20.0, -AC.LD.OUT_F + 0.5, AC.LD.IDL_F - 0.5, FOOT_T - 0.2, FOOT_T + 0.1), xf(cyl(CYL_R, -AC.LD.OUT_F, AC.LD.IDL_F), HC.St))])
    print('fork vs the neck before the fork cut (mm3, must be ~0):', round((fork_raw ^ body_nocut).volume(), 2))
    _, pts = horn_inserts()
    # every fork screw hole axis must pass through an insert centre: fork's screw cuts at TILT vs the insert points
    fc = xf(union([AC.LD.horn_cut(AC.LD.OUT_F, AC.LD.PT, AC.LD.HORN_SCREW), AC.LD.horn_cut(AC.LD.IDL_F, AC.LD.PT + AC.LD.BOSS, AC.LD.IDL_SCREW, side=+1)]), HC.StH)
    fc = xf(fc, cam_frame())
    import manifold3d as m3
    ok = sum((fc ^ m3.Manifold.sphere(0.3, 8).translate(tuple(p))).volume() > 0.01 for p in pts)
    print(f'fork screw holes lined up with the inserts: {ok} / {len(pts)}')
    for n in ('camera_fork',):
        print(f'static neck vs {n} overlap (mm3):', round((h ^ P[n]['solid']).volume(), 2))
    hs, tip, ct, eng = screw_check()
    print(f'M2 x {M2_LONG:.0f}: head seat z {hs:.1f}, tip z {tip:.1f}, anchor top z {ct:.1f} -> {eng:.1f} mm into the anchor')
