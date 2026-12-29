"""Mini LEADER arm v2: printable parts (mm).

v2 (2026-12-21, user: XJX-134 MT6701 boards, "no more simple shape in isaacsim but real parts", case for the Pico and a
regulator for all 14 encoders): encoder pocket + screw-on CAP per knuckle (board size EB_W ASSUMED 23 mm), links = beams
swept along a CABLE CHANNEL (one 4-core cable per encoder, up to the yoke), friction-screw bosses moved to the free side
(BOSS_ANG), cable bridge on the gripper's front plate, electronics CASE in the yoke (Pico, 2 x TCA9548A, AMS1117-3.3,
power strip). Checks: 1500 random pose pairs, no clash (links, yoke / case / caps, left vs right). The rest of this
docstring is v1 and still holds for the kinematics, gripper and station. Used by build_leader.py (URDF) and export_leader.py (print files).

Reference designs (2026-12-21): OpenBot Giraffe servo-less leader (AS5600 + TCA9548A instead of servos), GELLO
(1:1 kinematic copy, joint angles sent straight to the follower), ALOHA 2 (leader gripper = a pinch with Velcro finger
loops: rated best vs a scissor and a spring trigger; opening force 0.84 N), the 2026 passive compliant leader paper.

Arm = a 1:1 kinematic copy of the follower (same joint positions, axes, limits and joint names). Every joint is an
ENCODER KNUCKLE (frame: axis +z, child side z > 0):
  parent CUP   r 14, bore r 10.2 x 16 deep, 1 mm floor, AS5600 board pocket (23.6 square, 4 deep) behind the floor,
               2 radial bosses with M3 heat-set inserts at z -8;
  child SPIGOT r 10.0 x 15.5 (0.2 mm play), a 3 mm groove (r 8) at z -8, a 6 x 2.5 mm diametric magnet in its tip;
               flange r 14 x 3 runs on the cup's rim.
  2 x M3 x 10 through the bosses: their tips ride in the groove = they hold the spigot in AND set the joint friction
  (turn in = stiffer), so the arm stays where it is left. Magnet -> chip 1.5 mm (AS5600: 0.5..3).
Gripper = the follower's PARALLEL TWIN CLAW turned into a pinch: same parallelograms (pivots 13 / 29 mm off centre,
same closed angle, same 26 T m1 gear sectors, so the same angle q = 1:1 with the follower), links 44 mm (follower 36)
turned into a SQUEEZE HANDLE (user's idea, 2026-12-21, leader_ergo.py handle study): one bar on each finger, crosswise
to the leader's hand, sticking out on the front-plate side only (the end that is up in side grasps); 4 fingers round one bar, thumb + palm on the
other, the operator's forearm along the leader's hand. Squeeze = close; an O-ring per side opens it when relaxed;
the two finger forks touch at exactly closed (hard stop). Links 28 mm so the bars go ~46 -> ~90 mm apart (outside).
The AS5600 reads crank_a (printed stubs instead of a pin, magnet in the front stub, board in the front plate). Other
pivots: M3 x 20 / x 16 pins into inserts (as the follower). Station: yoke with both shoulder cups clamped at any height
on a 2020 post, foot clamped to the desk edge; electronics box (1 Pico + 2 TCA9548A, 0x70 / 0x71) low on the post's
front. The operator STANDS (leader_ergo.py: seated at a desk the leader would sit too high for the wrist).
Run: python model/leader_cad.py (builds, prints volumes)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, math
import numpy as np
import manifold3d as m3
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
GEN = os.path.join(HERE, '..', '..', 'mobile_manipulator_description', 'generator')
sys.path.insert(0, GEN)
from lib import M, CS, box, cyl, cone, union, xf, T, Rx, Ry, Rz, basis
from hw import screw_cut, insert_cut
from arm import involute_gear

# ------------------------------------------------------------------ follower kinematics (mm / deg; left arm, torso frame)
CHAIN = [  # (joint, parent, child, origin in the parent, axis, lower, upper, cup side s: cup toward -s * axis)
    ('shoulder_pitch', 'torso', 'shoulder', (60.0, 81.0, 140.0), 'y', -145.0, 25.0, +1),
    ('shoulder_roll', 'shoulder', 'upper_arm', (0.0, 42.0, -40.0), 'x', -5.0, 100.0, +1),
    ('elbow_pitch', 'upper_arm', 'forearm', (0.0, 0.0, -85.0), 'y', -110.0, 0.0, -1),
    ('forearm_roll', 'forearm', 'forearm_lower', (0.0, 0.0, -84.0), 'z', -120.0, 120.0, -1),
    ('wrist_pitch', 'forearm_lower', 'wrist', (0.0, 0.0, -46.0), 'y', -100.0, 100.0, -1),
    ('wrist_pan', 'wrist', 'hand', (0.0, 0.0, -62.0), 'x', -90.0, 55.0, +1),
]
AXV = {'x': (1.0, 0, 0), 'y': (0, 1.0, 0), 'z': (0, 0, 1.0)}

# knuckle
CUP_R, BORE_R, BORE_D, FLOOR = 14.0, 10.2, 16.0, 1.0
SPIG_R, SPIG_L, FLANGE_T = 10.0, 15.5, 3.0
GROOVE = (-9.5, -6.5, 8.0)            # z0, z1, inner radius
# v2 (2026-12-21, user: "no more simple shape ... real parts"): ENCODER BOARD in a pocket. 2026-12-22 (user): the common
# AS5600 module (23 x 23 x 1.6, holes on a ~16 mm square (unused), chip in the middle, pin rows ~5 mm either side of
# it) instead of the XJX-134 MT6701: same pocket. 23 x 23 and the ~16 mm holes MEASURED by the user 2026-12-29 (holes
# at +-8 sit inside the cap rim's 10..11.5 band and over the 19 mm parts recess: nothing to change). PCB 1.6 still assumed.
# The board lies chip side down in a pocket under the cup floor (its back flush with the base), a printed CAP (2 x M2 x 6)
# presses its edges; the cap's hollow takes the pin solder joints, its rim notch lets the 4-core cable out.
EB_W, EB_T = 23.0, 1.6                # board size (measured 2026-12-29), PCB thickness (assumed)
EB_POCK = EB_W + 0.6                  # pocket
EB_COMP = 1.8                         # recess under the board for the chip / parts (19 x 19)
EB_REC = 19.0
EB_D = EB_COMP + EB_T                 # pocket depth below the cup floor
AS_W, AS_D = EB_POCK, EB_D            # (old names, still used by the gripper plate)
BASE = 33.0                           # square base round the pocket (cap screws at its corners)
CAP_PL, CAP_RIM = 1.6, 3.2            # cap: plate + rim (the rim presses 1.5 mm of the board's edge; hollow for wires)
CAP_T = CAP_PL + CAP_RIM
CAP_SCR = ((14.0, -14.0), (-14.0, 14.0))   # M2 x 6 (SO-100 case screw), 2 in the cap, 4 into the base
CBL_D = 3.0                           # 4-core cable (VDD, GND, SCL, SDA), outer dia <= 3.0 mm
BOSS_R, BOSS_OUT, SCREW_Z = 4.5, 18.0, -8.0
BOSS_ANG = (225.0, 315.0)             # v2: friction-screw bosses on the free side (local x = toward the parent link,
                                      # -x the child, +y the cable): v1's link bodies covered the screw at 0 deg
EXIT_ANG = 90.0                       # cable side of every knuckle (local +y)
MAG_R, MAG_D = 3.1, 2.6               # 6 x 2.5 mm magnet, press fit

# gripper (hand frame: origin on the wrist-pan axis, x forward, z down the hand)
GP, GS, ZP = 13.0, 16.0, -36.0        # crank pivot |y| (= gear pitch radius), rocker offset, pivot z
GL = 28.0                             # link length (follower 36): bar span 46 -> 90 mm for a squeeze grip
PHC = math.degrees(math.asin((8.25 - GP) / 36.0))   # closed angle = the follower's (-7.58 deg)
JAW_MAX = 47.81                       # follower's full stroke (deg)
GT = 26                               # 26 T m1 sectors (as the follower)
X_RP = (-1.8, 4.7)                    # rear plate (x -1.8 only below z -16: the wrist cup's r 14 above)
X_MID = (5.3, 11.3)                   # cranks / rockers
X_FP = (11.9, 18.9)                   # front plate (AS5600 pocket in its front face)
X_CH = ((-1.3, 4.7), (11.9, 15.9))    # finger fork cheeks (rear thicker: insert)
# squeeze-handle BARS (2026-12-21): rounded bars along the hand x, one per finger, held by a web under the fork
BAR_W, BAR_H, BAR_R = 14.0, 22.0, 5.0      # bar thickness along the squeeze (y), height (z), corner radius
BAR_Y = 16.0                               # bar centre |y| when closed (inner gap 18, outside span 46)
BAR_Z = -110.0                             # bar centre z (hand frame): the hand clear of the leader's wrist
BAR_X = (-6.0, 120.0)                      # bar ends: ONE grip zone, in front of the claw (front-plate side, x ~ +68): the
                                           # end that points UP when the jaws point forward (user 2026-12-21: no handle
                                           # below the wrist, "teleop from below the wrist would be a nightmare")
# return spring: one rubber band / O-ring per side, from a post on the finger to a post on an ear of the hand, both
# behind the plates (x -9 .. -1.8); the band runs along y, so it pulls the finger open over the whole stroke
EAR_Y, EAR_Z = 64.0, -70.0                 # ear post (|y|, z); the ear goes out at z -45 then down, round the finger's path
POST_X0 = -9.0
# HAND-SHAPED GRIP (2026-12-21, user: "it won't be easy to hold these plain handles, design it according to human hand and
# fingers ... rest the lower part of the hand on something"). Squeeze grip like a hand gripper: the PALM presses one bar,
# the 4 fingers wrap round the other, the hand's width along the bars, INDEX at the far end (it is the upper end in side
# grasps), LITTLE FINGER at the claw end. Sized for an adult hand (breadth ~85 mm; finger widths at the middle phalanx
# 17 / 19 / 20 / 20 little -> index).
# BOTH bars get the same shape (palm swell + heel rest), so the hand can take either bar in the palm: leader_ergo.py with
# the palm fixed on one bar: palm on a -> top grasps wrist 62 deg, palm on b -> side grasps upper arm 77 deg; free choice
# per grasp keeps both comfortable. Finger grooves (FGROOVE) also fix the hand to one bar and fit one hand size only
# (hand-tool guidelines advise against them): kept as an option, OFF.
GROOVE_BAR = None                          # 'a' / 'b': that bar gets finger grooves instead of the palm swell
GRIP_X0, GRIP_X1 = 24.0, 112.0             # grip zone: heel rest (claw end) .. far end
FINGERS = [17.0, 19.0, 20.0, 20.0]         # little, ring, middle, index (mm along the bar from GRIP_X0)
FGROOVE = 2.0                              # finger groove depth on the finger bar (outer face + 60 % on the bottom)
# THUMB RING + FINGER LOOP (2026-12-21, user: "one end should have one thumb and another the 4 other fingers ... the
# separation for each finger like a real handle"; replaced the strap slots): like scissors. THUMB_BAR gets a ring for the
# thumb, the other bar a loop with 4 bays (one per finger, dividers between). Both stick out on the bar's OUTER side and
# sit flush with its free end (z bottom): the hand comes from the bars' free end, palm under them, thumb and fingers
# reaching toward the claw through the holes. Squeeze = close, spread = open (the hand drives both ways).
THUMB_BAR = 'b'   # 2026-12-22 (user: "the thumb should be inwards"): with 'a' the ring was on the OUTER bar in every
                  # demo pose (both arms); 'b' is the inner one (toward the body's middle), as a palm-down hand holds it
# v3b (2026-12-22, user: "refine the handles for a human hand"): bays sized per finger (adult finger breadth at the middle
# joint ~17 / 19 / 20 / 20 mm little -> index, + room for large hands), stadium-shaped bays, an OVAL thumb hole (longer
# toward the palm), every edge a finger touches rounded top and bottom (EDGE_R, round-topped dividers), loops 14 mm tall.
LOOP_H = 14.0                              # ring / loop height (z), from the bar's bottom face up
LOOP_WALL = 4.0
EDGE_R = 1.8                               # rounded profile of every loop / ring edge (top and bottom)
BAYS = [20.0, 22.0, 23.0, 23.0]            # bay length along the bar: little, ring, middle, index (claw end -> far end)
BAY_W, BAY_D, BAY_DIV = 22.0, 24.0, 3.0    # (old: equal bays) bay depth across the bar (y); divider thickness
BAY_X0 = 14.0                              # first bay's start (little finger, claw end); index bay at the far end
THUMB_D = 25.0                             # thumb hole: 25 along the bar (x) ...
THUMB_L = 28.0                             # ... x 28 across it (y, toward the palm)
THUMB_X = BAY_X0 + 4 * BAY_DIV + sum(BAYS[:3])   # opposite the middle / index divider
CHAMF = 1.5                                # hole edges flared by this much at both faces
SWELL = 6.0                                # palm swell: outer face out by this much at the palm's centre, top up by 12
REST_X, REST_Y, REST_Z = (17.0, 24.0), 50.0, (-132.0, -86.0)   # heel / little-finger rest on the palm bar (|y| out to)


def capsule(p0, p1, r):
    return M.batch_hull([M.sphere(r, 32).translate(tuple(p0)), M.sphere(r, 32).translate(tuple(p1))])


def axis_frame(axis, s, o):
    """local knuckle frame (z = s * axis, child side) -> link frame, at o"""
    z = np.array(AXV[axis]) * s
    x = np.array((0, 0, 1.0)) if axis != 'z' else np.array((1.0, 0, 0))
    y = np.cross(z, x)
    return basis(x, y, z, o)


# ------------------------------------------------------------------ knuckle
def boss(a):
    return xf(cyl(BOSS_R, BORE_R - 0.5, BOSS_OUT), Rz(a) @ T(0, 0, SCREW_Z) @ Ry(90))


Z_EB = -BORE_D - FLOOR - EB_D          # base bottom = board back face (local)


def cup_cuts():
    cut = [cyl(BORE_R, -BORE_D, 0.5, hole=True),
           box(-EB_POCK / 2, EB_POCK / 2, -EB_POCK / 2, EB_POCK / 2, Z_EB - 0.5, Z_EB + EB_T),
           box(-EB_REC / 2, EB_REC / 2, -EB_REC / 2, EB_REC / 2, Z_EB + EB_T - 0.01, -BORE_D - FLOOR)]
    cut += [cyl(0.8, Z_EB - 0.5, -BORE_D + 0.5, hole=True).translate((x, y, 0)) for x, y in CAP_SCR]   # M2 pilots
    for a in BOSS_ANG:
        R_ = Rz(a)
        p = R_[:3, :3] @ np.array((BOSS_OUT, 0.0, SCREW_Z)); d = R_[:3, :3] @ np.array((-1.0, 0, 0))
        cut += [insert_cut(tuple(p), tuple(d), 'M3', length=5.7),
                xf(cyl(1.7, BORE_R - 1.0, BOSS_OUT - 5.0, hole=True), R_ @ T(0, 0, SCREW_Z) @ Ry(90))]
    return union(cut)


def cup_local():
    """cup + base with the encoder pocket + 2 friction-screw bosses (v2)"""
    body = union([cyl(CUP_R, -BORE_D, 0.0), box(-BASE / 2, BASE / 2, -BASE / 2, BASE / 2, Z_EB, -BORE_D)] + [boss(a) for a in BOSS_ANG])
    return body - cup_cuts()


def cap_local():
    """encoder cap (cup-local frame, under the base): plate + rim, hollow 20 x 20, cable notches on +-y (fits either way)"""
    z0 = Z_EB
    cap = box(-BASE / 2, BASE / 2, -BASE / 2, BASE / 2, z0 - CAP_T, z0)
    cut = [box(-(EB_W / 2 - 1.5), EB_W / 2 - 1.5, -(EB_W / 2 - 1.5), EB_W / 2 - 1.5, z0 - CAP_RIM, z0 + 0.5)]
    cut += [box(-(CBL_D / 2 + 0.3), CBL_D / 2 + 0.3, *sorted((sg * 8.0, sg * (BASE / 2 + 1.0))), z0 - CAP_RIM, z0 + 0.5) for sg in (1, -1)]
    for x, y in CAP_SCR:
        cut += [cyl(1.15, z0 - CAP_T - 0.5, z0 + 0.5, hole=True).translate((x, y, 0)),
                cyl(2.1, z0 - CAP_T - 0.5, z0 - 2.0, hole=True).translate((x, y, 0))]
    return cap - union(cut)


def spigot_local():
    body = union([cyl(CUP_R, 0.0, FLANGE_T), cyl(SPIG_R, -SPIG_L, 0.0)])
    cut = union([cyl(SPIG_R + 1.0, GROOVE[0], GROOVE[1]) - cyl(GROOVE[2], GROOVE[0] - 0.1, GROOVE[1] + 0.1),
                 cyl(MAG_R, -SPIG_L - 0.1, -SPIG_L + MAG_D, hole=True)])
    if SUPPORT_FREE:   # the groove's tip-side wall at 45 deg (it faces down in print: the spigot prints tip up)
        d = SPIG_R - GROOVE[2]
        cut = cut + (cyl(SPIG_R + 1.0, GROOVE[0] - d, GROOVE[0] + 0.01) - cone(SPIG_R, GROOVE[2], GROOVE[0] - d, GROOVE[0] + 0.01))
    return body - cut


CUP, SPIGOT, CUP_BODY, CUP_VOID, CAP = None, None, None, None, None


def knuckle(axis, o, s):
    """(cup in the parent frame, spigot in the child frame)"""
    global CUP, SPIGOT, CUP_BODY, CUP_VOID, CAP
    if CUP is None:
        CUP, SPIGOT, CAP = cup_local(), spigot_local(), cap_local()
        CUP_BODY = CUP                                       # cup + base + bosses (voids already cut)
        CUP_VOID = cup_cuts()
    return xf(CUP, axis_frame(axis, s, o)), xf(SPIGOT, axis_frame(axis, s, (0, 0, 0)))


# ------------------------------------------------------------------ arm links v2 (left arm, link frames, mm)
# Every link = its knuckle parts + a BEAM swept along a cable path with the CABLE CHANNEL inside (one 4-core cable per
# encoder, all running up to the yoke). Path per link: S (beside the upstream spigot's flange, on the knuckle's cable
# side, channel open toward the parent) -> body waypoints -> E (beside the downstream cup's cap: the incoming bundle
# drops in from above, the cup's own board cable comes in from the cap's notch). Between S and the parent's E the
# bundle runs along the outside of the knuckle (a slack loop for the joint's turn; not in the model).
NCAB = {'shoulder': 6, 'upper_arm': 5, 'forearm': 4, 'forearm_lower': 3, 'wrist': 2, 'hand': 1}
PACK = [1.0, 2.0, 2.155, 2.414, 2.701, 3.0]   # bundle dia / cable dia for 1..6 cables
WALL = 2.6                                    # beam wall round the channel


def ch_r(n): return (PACK[n - 1] * CBL_D + 1.2) / 2
def beam_r(n): return max(ch_r(n) + WALL, 6.5)


# BOX BEAMS (2026-12-22, user: "the links appear quite weak" -> "switch the links to box beams"): the v2 tubes (13-15 mm,
# 2.6 mm wall) are replaced by rounded box beams along the SAME hand-routed paths (the routing is what keeps the arm
# clash-free). Size per cable count: (channel + 12) x (channel + 8), at least 18 x 14; the wide side along the link
# frame's x (forward / back: the operator's push). About 3-4 x the tubes' bending strength in the weak direction.
BOX_R = 3.0


def box_wh(n): return max(2 * ch_r(n) + 12.0, 18.0), max(2 * ch_r(n) + 8.0, 14.0)


def _slab(p, d, w, h):
    d = d / np.linalg.norm(d)
    x = np.array((1.0, 0, 0)) - d * d[0]
    if np.linalg.norm(x) < 0.3: x = np.array((0, 1.0, 0)) - d * d[1]
    x /= np.linalg.norm(x); y = np.cross(d, x)
    r = BOX_R
    return xf(M.batch_hull([cyl(r, -0.05, 0.05).translate((a, b, 0)) for a in (-w / 2 + r, w / 2 - r) for b in (-h / 2 + r, h / 2 - r)]),
              basis(tuple(x), tuple(y), tuple(d), tuple(p)))


def box_beam(pts, n):
    """rounded box beam along the polyline pts (each segment a hull of two end sections; corners: hull of the two sections)"""
    w, h = box_wh(n)
    pts = [np.asarray(p, float) for p in pts]
    segs = [(a, b, b - a) for a, b in zip(pts, pts[1:]) if np.linalg.norm(b - a) > 0.5]
    out = [M.batch_hull([_slab(a, d, w, h), _slab(b, d, w, h)]) for a, b, d in segs]
    out += [M.batch_hull([_slab(b0, d0, w, h), _slab(a1, d1, w, h)]) for (a0, b0, d0), (a1, b1, d1) in zip(segs, segs[1:])]
    return union(out)


BODY = {   # waypoints (link frame) from the upstream spigot to the downstream cup (v1's capsule axes, rerouted)
    'shoulder': [(6.0, 9.0, -6.0), (0.0, 9.0, -26.0), (-11.0, 20.0, -38.0)],
    'upper_arm': [(8.0, -8.0, -8.0), (6.0, 4.0, -40.0), (-6.0, 12.0, -72.0)],
    'forearm': [(-8.0, -8.0, -8.0), (-6.0, -14.0, -40.0), (6.0, -12.0, -66.0)],
    'forearm_lower': [(-8.0, -2.0, -10.0), (-6.0, 8.0, -24.0)],
    'wrist': [(-8.0, -8.0, -8.0), (-10.0, -6.0, -40.0)],
}


def sweep(pts, r, n=24):
    pts = [np.asarray(p, float) for p in pts]
    if len(pts) == 1: return M.sphere(r, n).translate(tuple(pts[0]))
    return union([M.batch_hull([M.sphere(r, n).translate(tuple(a)), M.sphere(r, n).translate(tuple(b))]) for a, b in zip(pts, pts[1:])])


def _loc(F, p): return (np.linalg.inv(F) @ np.array([*p, 1.0]))[:3]
def _glob(F, p): return (F @ np.array([*p, 1.0]))[:3]


def joints_of(link):
    up = [c for c in CHAIN if c[2] == link]; down = [c for c in CHAIN if c[1] == link]
    return (up[0] if up else None), down


def cable_path(link):
    """[S_open, S, body..., E] (link frame) + the cup frames to keep the channel out of"""
    up, down = joints_of(link); n = NCAB[link]; rc = ch_r(n)
    pts = []
    if up:
        j, par, ch, o, ax, lo, hi, s = up
        F0 = axis_frame(ax, s, (0, 0, 0)); rs = CUP_R + 0.8 + rc
        pts += [_glob(F0, (0, rs, FLANGE_T - 2.0)), _glob(F0, (0, rs, FLANGE_T + beam_r(n)))]
    pts += [np.array(p, float) for p in BODY.get(link, [])]
    for j, par, ch, o, ax, lo, hi, s in down:
        F = axis_frame(ax, s, o)
        pts += [_glob(F, (0, BASE / 2 + rc + 0.8, Z_EB + 1.5))]
    return pts


def _push(pts, cups, rc, step=1.5):
    """densify, then push every point out of each cup's keep-out (bore + wall, base / pocket, cap)"""
    dense = []
    for a, b in zip(pts, pts[1:]):
        k = max(int(np.linalg.norm(b - a) / step), 1)
        dense += [a + (b - a) * t for t in np.linspace(0, 1, k, endpoint=False)]
    dense.append(pts[-1])
    out = []
    for p in dense:
        for F in cups:
            q = _loc(F, p); r = math.hypot(q[0], q[1])
            if -BORE_D - 1.0 < q[2] < 1.0 and r < BORE_R + 1.5 + rc:
                f = (BORE_R + 1.5 + rc) / max(r, 1e-6); q[0] *= f; q[1] *= f
            elif Z_EB - CAP_T - 1.0 < q[2] <= -BORE_D - 1.0 and max(abs(q[0]), abs(q[1])) < BASE / 2 + rc + 0.6:
                if abs(q[1]) >= abs(q[0]): q[1] = math.copysign(BASE / 2 + rc + 0.6, q[1] if q[1] else 1.0)
                else: q[0] = math.copysign(BASE / 2 + rc + 0.6, q[0])
            p = _glob(F, q)
        out.append(p)
    return out


def keepouts(link):
    """volumes the link must leave free: the child's swept side of each downstream joint, its cap (+ screwdriver),
    the friction-screw access; the parent's side of the upstream joint (outside the flange)"""
    up, down = joints_of(link); K = []
    for j, par, ch, o, ax, lo, hi, s in down:
        F = axis_frame(ax, s, o)
        k = [cyl(36.0, -0.3, 45.0),                                                   # child side of the joint
             box(-BASE / 2 - 0.6, BASE / 2 + 0.6, -BASE / 2 - 0.6, BASE / 2 + 0.6, Z_EB - CAP_T - 0.6, Z_EB + 0.01)]   # cap
        k += [cyl(3.0, Z_EB - CAP_T - 30.0, Z_EB - CAP_T + 0.1).translate((x, y, 0)) for x, y in CAP_SCR]               # M2 driver
        k += [xf(cyl(3.6, BOSS_OUT, BOSS_OUT + 30.0), Rz(a) @ T(0, 0, SCREW_Z) @ Ry(90)) for a in BOSS_ANG]          # M3 key
        K.append(xf(union(k), F))
    if up:
        j, par, ch, o, ax, lo, hi, s = up
        F0 = axis_frame(ax, s, (0, 0, 0))
        K.append(xf(cyl(40.0, -45.0, FLANGE_T), F0))                                  # parent side (spigot added after)
    return union(K) if K else None


def link_solid(link, extra=(), post=(), up=True):
    """the printed link: beam (+ extra solids) - keep-outs + knuckle parts - channel - knuckle voids"""
    up, down = joints_of(link); n = NCAB[link]
    cups = [axis_frame(ax, s, o) for j, par, ch, o, ax, lo, hi, s in down]
    path = _push(cable_path(link), cups, ch_r(n))
    raw = cable_path(link)                              # the waypoints (the densified, pushed path is for the channel)
    beam = box_beam(raw[1:] if up else raw, n)
    body = union([beam] + list(extra))
    ko = keepouts(link)
    if ko is not None: body = body - ko
    parts = [body] + list(post)                        # post: solids added after the keep-outs
    if CUP is None: knuckle('x', (0, 0, 0), 1)
    for F in cups: parts.append(xf(CUP_BODY, F))
    if up:
        j, par, ch, o, ax, lo, hi, s = up
        parts.append(xf(SPIGOT, axis_frame(ax, s, (0, 0, 0))))
    solid = union(parts)
    chan = sweep(path, ch_r(n), 16)
    for F in cups:                                     # E: open upward (the bundle drops in) + a branch to the cap notch
        e = _loc(F, path[-1]) if len(cups) == 1 else None
    for j, par, ch, o, ax, lo, hi, s in down:
        F = axis_frame(ax, s, o); rc = ch_r(n)
        e = (0, BASE / 2 + rc + 0.8, Z_EB + 1.5)
        chan = union([chan, xf(sweep([e, (0, e[1], 8.0)], rc, 16), F),
                      xf(sweep([e, (0, BASE / 2 - 1.0, Z_EB - CAP_RIM / 2)], ch_r(1), 16), F)])
    solid = solid - chan
    for F in cups: solid = solid - xf(CUP_VOID, F)
    if SUPPORT_FREE and up:
        u = up_of(link)
        voids = [tsweep(path, ch_r(n), u)]                      # the channel with 45 deg roofs
        for j, par, ch, o, ax, lo, hi, s in down:
            F = axis_frame(ax, s, o); rc = ch_r(n); e = (0, BASE / 2 + rc + 0.8, Z_EB + 1.5); uF = _rot_in(F, u)
            voids += [xf(tsweep([e, (0, e[1], 8.0)], rc, uF), F),
                      xf(tsweep([e, (0, BASE / 2 - 1.0, Z_EB - CAP_RIM / 2)], ch_r(1), uF), F),
                      xf(CUP_VOID, F), xf(bore_tear(uF), F)]
        voids = union(voids)
        solid = solid - voids
        solid = printable(solid, u, union([ko, voids]) if ko is not None else voids, voids)
    return solid, path


# ------------------------------------------------------------------ support-free printing (2026-12-23, user)
# Every link prints with its spigot standing UP (the round journal is then a vertical cylinder: no overhang, true
# round). Under every overhang left (the downstream cup lying on its side, bosses, beam bends) a 45 deg keel is added
# automatically (printable.fill45, layer by layer), except where things must stay free: the moving clearances
# (keepouts), the cable channel, the bore, the board pocket, the cap and its screwdriver path. The channel and the
# bore get 45 deg roofs (teardrops) instead, so their tops print too.
SUPPORT_FREE = True


def print_up(part, link):
    """print 'up' (part's link frame) for the parts made support-free for one direction; None = free choice"""
    if not SUPPORT_FREE: return None
    if part == link and link in NCAB and link != 'hand': return up_of(link)
    return {'hand': (-1.0, 0, 0), 'spacer': (1.0, 0, 0), 'finger_a': (0, 0, 1.0), 'finger_b': (0, 0, 1.0),
            'yoke': (1.0, 0, 0), 'case': (1.0, 0, 0), 'foot': (0, 0, 1.0), 'knob': (0, -1.0, 0)}.get(part)


def up_of(link):
    """print 'up' in the link frame: the upstream spigot's tip (spigot built along local -z)"""
    up, _ = joints_of(link)
    j, par, ch, o, ax, lo, hi, s = up
    return -s * np.array(AXV[ax])


def _rot_in(F, v): return np.linalg.inv(F[:3, :3]) @ np.asarray(v, float)


def print_rot(up):
    """rotation (4x4) that turns `up` to +z (the same as export_arm.on_bed)"""
    u = np.asarray(up, float) / np.linalg.norm(up); Zc = np.cross(u, [1, 0, 0] if abs(u[0]) < 0.9 else [0, 1, 0]); Zc /= np.linalg.norm(Zc)
    R = np.eye(4); R[:3, :3] = np.stack([Zc, np.cross(u, Zc), u]); return R


def _tear_pt(p, r, u, n):
    """sphere r at p with a 45 deg cone on top (tip r * sqrt 2 along u)"""
    return [M.sphere(r, n).translate(tuple(p)), M.sphere(0.05, 6).translate(tuple(np.asarray(p) + u * r * math.sqrt(2)))]


def tsweep(pts, r, u, n=16):
    """sweep() with a 45 deg roof everywhere (u = print up in the pts' frame)"""
    u = np.asarray(u, float) / np.linalg.norm(u); pts = [np.asarray(p, float) for p in pts]
    if len(pts) == 1: return M.batch_hull(_tear_pt(pts[0], r, u, n))
    return union([M.batch_hull(_tear_pt(a, r, u, n) + _tear_pt(b, r, u, n)) for a, b in zip(pts, pts[1:])])


def bore_tear(uL, r=BORE_R, z0=-BORE_D, z1=0.5):
    """the cup bore (local z axis) with a 45 deg roof when it lies on its side (uL = print up, cup-local)"""
    c = cyl(r, z0, z1, hole=True)
    w = np.array([uL[0], uL[1], 0.0])
    if np.linalg.norm(w) < 0.3: return c
    w /= np.linalg.norm(w); t = w * r * math.sqrt(2)
    return M.batch_hull([c, cyl(0.05, z0, z1, n=6).translate((t[0], t[1], 0))])


def printable(solid, up, protect, voids, rounds=2):
    """add 45 deg keels under the overhangs of `solid` (print up = `up`), keep `protect` free, cut `voids` again"""
    import printable as PR
    R = print_rot(up); Ri = np.linalg.inv(R)
    for _ in range(rounds):
        f = PR.fill45(xf(solid, R))
        if f.is_empty() or f.volume() < 1.0: break
        f = xf(f, Ri) - protect
        if f.is_empty() or f.volume() < 1.0: break
        solid = (solid + f) - voids
    return biggest(solid)


def biggest(s):
    """drop loose crumbs (bits of fill cut off by the protected volumes)"""
    parts = s.decompose()
    return max(parts, key=lambda p: p.volume()) if len(parts) > 1 else s


def arm_links():
    """v2 links (left arm): {link: solid}, the torso cups, the hand spigot; cable paths in ARM_PATHS"""
    if CUP is None: knuckle('x', (0, 0, 0), 1)
    P, torso, hand = {}, [], []
    for j, par, ch, o, ax, lo, hi, s in CHAIN:
        if par == 'torso': torso.append(xf(CUP, axis_frame(ax, s, o)))
        if ch == 'hand': hand.append(xf(SPIGOT, axis_frame(ax, s, (0, 0, 0))))
    for ln in ('shoulder', 'upper_arm', 'forearm', 'forearm_lower', 'wrist'):
        P[ln], ARM_PATHS[ln] = link_solid(ln)
    return P, torso, hand


ARM_PATHS = {}


# ------------------------------------------------------------------ gripper (hand frame at q = 0 = closed)
def tip(s, q=0.0, rocker=False):
    ph = math.radians(PHC + q)
    return (s * (GP + (GS if rocker else 0.0) + GL * math.sin(ph)), ZP - GL * math.cos(ph))


def yz(cs, x0, x1):
    return xf(cs.extrude(x1 - x0), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (x0, 0, 0)))


def circ(r, y, z):
    return CS.circle(r, max(32, int(r * 8))).translate((y, z))


def bar2(p0, p1, w):
    """2D bar with round ends between (y, z) points"""
    return CS.batch_hull([circ(w / 2, *p0), circ(w / 2, *p1)])


def sector(s):
    g = involute_gear(GT, 1.0).offset(-0.1, m3.JoinType.Round)
    if s < 0: g = g.rotate(180.0 / GT)
    a0, a1 = (180.0 - JAW_MAX - 12.0, 192.0) if s > 0 else (-12.0, JAW_MAX + 12.0)
    pts = [(0.0, 0.0)] + [(20 * math.cos(math.radians(a)), 20 * math.sin(math.radians(a))) for a in np.linspace(a0, a1, 24)]
    return (g ^ CS([pts])).translate((s * GP, ZP))


PLATE_CS = None


def plate_outline():
    """rear / front plate outline (y, z) round the 4 pivots and 2 spacer posts"""
    return CS.batch_hull([circ(7.0, -GP - GS, ZP), circ(7.0, GP + GS, ZP), circ(9.0, -GP, ZP - 5.0), circ(9.0, GP, ZP - 5.0),
                    circ(6.0, -30.0, -22.0), circ(6.0, 30.0, -22.0)])


POSTS = ((-30.0, -22.0), (30.0, -22.0))


def _bump(x):                              # 0 at the grip ends, 1 at the palm's centre (smooth)
    if x <= GRIP_X0 or x >= GRIP_X1: return 0.0
    return math.sin(math.pi * (x - GRIP_X0) / (GRIP_X1 - GRIP_X0)) ** 1.5


def _groove(x):                            # finger grooves: 0 at the ridges between fingers, FGROOVE at each finger's centre
    x0 = GRIP_X0
    for w in FINGERS:
        if x0 <= x <= x0 + w: return FGROOVE * math.sin(math.pi * (x - x0) / w) ** 2
        x0 += w
    return 0.0


def grip_bar(s, palm):
    """one handle bar (closed position, hand frame), built from cross-sections every 2 mm along x hulled pairwise:
    palm = swell on its outer face rising toward the heel + the heel rest; else 4 finger grooves (option)"""
    yi, zb0, zt0, r = BAR_Y - BAR_W / 2, BAR_Z - BAR_H / 2, BAR_Z + BAR_H / 2, BAR_R
    x0, x1 = BAR_X[0], GRIP_X1 + 6.0
    def section(x):
        f = 1.0
        if x < x0 + 5.0: f = math.sqrt(max(1 - ((x0 + 5.0 - x) / 5.0) ** 2, 0.05))     # rounded ends
        if x > x1 - 6.0: f = math.sqrt(max(1 - ((x - (x1 - 6.0)) / 6.0) ** 2, 0.05))
        if palm:
            bmp = _bump(x); yo = BAR_Y + BAR_W / 2 + SWELL * bmp; zt = zt0 + 12.0 * bmp; zb = zb0
            pts = [(yi + r, zb + r), (yi + r, zt - r), (yo - r, zb + r), (yo - r, zt - r),
                   (yo - r + 2.5 * bmp, (zb + zt) / 2)]
        else:
            g = _groove(x); yo = BAR_Y + BAR_W / 2 - g; zb = zb0 + 0.6 * g
            pts = [(yi + r, zb + r), (yi + r, zt0 - r), (yo - r, zb + r), (yo - r, zt0 - r)]
        cy, cz = BAR_Y, BAR_Z
        return CS.batch_hull([circ(r * f, s * (cy + (py - cy) * f), cz + (pz - cz) * f) for py, pz in pts])
    xs = list(np.arange(x0, x1, 2.0)) + [x1 - 0.2]
    sl = [yz(section(x), x, x + 0.2) for x in xs]
    bar = union([M.batch_hull([sl[i], sl[i + 1]]) for i in range(len(sl) - 1)])
    if palm:                                # heel / little-finger rest: a rounded plate across the bar at the claw end
        rest = yz(CS.batch_hull([circ(8.0, s * yy, zz) for yy in (BAR_Y - BAR_W / 2 + 8.0, REST_Y - 8.0)
                                 for zz in (REST_Z[0] + 8.0, REST_Z[1] - 8.0)]), *REST_X)
        bar = union([bar, rest])
    return bar


def _rr(x0, x1, y0, y1, r, z0, z1):           # rounded rectangle (x-y) extruded z0..z1
    r = min(r, (x1 - x0) / 2 - 0.01, (y1 - y0) / 2 - 0.01)
    return M.batch_hull([cyl(r, z0, z1).translate((x, y, 0)) for x in (x0 + r, x1 - r) for y in (y0 + r, y1 - r)])


def _hole(x0, x1, y0, y1, r, z0, z1):         # through hole, edges flared by CHAMF at both faces
    c = CHAMF
    return M.batch_hull([_rr(x0, x1, y0, y1, r, z0 + c, z1 - c),
                         _rr(x0 - c, x1 + c, y0 - c, y1 + c, r + c, z0 - 0.01, z0 + 0.01),
                         _rr(x0 - c, x1 + c, y0 - c, y1 + c, r + c, z1 - 0.01, z1 + 0.01)])


def _rounded_slab(cs, z0, z1, r, dz=0.2):
    """2-D outline (with holes) extruded z0..z1 with every edge rounded (radius r) at both faces: stacked layers, each
    inset by r - sqrt(r^2 - d^2) (d = distance into the rounding); holes grow by the same amount"""
    out, z = [], z0
    while z < z1 - 1e-6:
        zt = min(z + dz, z1); zm = (z + zt) / 2
        d = max(0.0, r - (zm - z0), r - (z1 - zm))
        ins = r - math.sqrt(max(r * r - d * d, 0.0))
        c = cs.offset(-ins, circular_segments=32) if ins > 1e-3 else cs
        if c.area() > 0.01: out.append(c.extrude(zt - z).translate((0, 0, z)))
        z = zt
    return M.batch_boolean(out, m3.OpType.Add)


def _stadium(x0, x1, y0, y1):
    """rounded-end slot (x-y): ends rounded with half the smaller side"""
    r = min(x1 - x0, y1 - y0) / 2 - 0.01
    return CS.batch_hull([circ(r, x, y) for x in (x0 + r, x1 - r) for y in (y0 + r, y1 - r)])


def handle_bar(s, thumb):
    """plain bar + thumb ring (thumb=True) or 4-bay finger loop, on the bar's outer side (|y| out), flush with its
    bottom face (closed position, hand frame). v3b: per-finger bays, oval thumb hole, rounded edges (EDGE_R)."""
    bar = grip_bar(s, False) if FGROOVE == 0 else None
    if bar is None:
        g = globals(); old = g['FGROOVE']; g['FGROOVE'] = 0.0; bar = grip_bar(s, False); g['FGROOVE'] = old
    yo = BAR_Y + BAR_W / 2                    # bar's outer face
    z0 = BAR_Z - BAR_H / 2; z1 = z0 + LOOP_H; w = LOOP_WALL
    if thumb:
        ra, rb = THUMB_D / 2, THUMB_L / 2; cy = yo - 1.0 + w + rb
        hole = CS.circle(1.0, 64).scale((ra, rb)).translate((THUMB_X, cy))
        outer = CS.circle(1.0, 64).scale((ra + w, rb + w)).translate((THUMB_X, cy))
        outer = CS.batch_hull([outer, CS.square((1.6 * ra, 3.0)).translate((THUMB_X - 0.8 * ra, yo - 2.5))])
        ring = _rounded_slab(outer - hole, z0, z1, EDGE_R)
    else:
        xa = BAY_X0; xb = BAY_X0 + sum(BAYS) + 5 * BAY_DIV
        body = _stadium(xa, xb, yo - 2.5, yo + BAY_D + w)
        x = xa + BAY_DIV; holes = []
        for bw in BAYS:
            holes.append(_stadium(x, x + bw, yo, yo + BAY_D)); x += bw + BAY_DIV
        ring = _rounded_slab(body - CS.batch_boolean(holes, m3.OpType.Add), z0, z1, EDGE_R)
    if s < 0: ring = ring.mirror((0, 1, 0))
    return union([bar, ring])


HAND_PATH = []


def grip_enc_frame():
    """cup-like frame of the gripper encoder (front plate): local z = -x (into the plate), board back at x = X_FP[1] + 0.5"""
    return basis((0, 0, 1), (0, 1, 0), (-1, 0, 0), (X_FP[1] + 0.5 + Z_EB, GP, ZP))


def eb_pocket_cuts():
    return union([box(-EB_POCK / 2, EB_POCK / 2, -EB_POCK / 2, EB_POCK / 2, Z_EB - 0.5, Z_EB + EB_T),
                  box(-EB_REC / 2, EB_REC / 2, -EB_REC / 2, EB_REC / 2, Z_EB + EB_T - 0.01, Z_EB + EB_D)]
                 + [cyl(0.8, Z_EB - 0.5, Z_EB + 4.6, hole=True).translate((x, y, 0)) for x, y in CAP_SCR])


FPINS = {}


def hand_parts(hand_spigot):
    """rear plate (= the hand link, with the wrist-pan spigot), front plate, cranks, rockers, fingers (hand frame, q = 0)"""
    out = {}
    if CAP is None: knuckle('x', (0, 0, 0), 1)
    pins = [(-GP, ZP), (GP + GS, ZP), (-GP - GS, ZP)]                   # M3 x 20 pins: crank b, rockers a / b
    # rear plate: neck (z +14 .. -22) 4.7 thick on the flange, lower plate x -1.8 .. 4.7
    neck = yz(CS.batch_hull([circ(14.0, 0.0, 0.0), circ(10.0, 0.0, -20.0)]), 0.0, X_RP[1])
    low = yz(plate_outline(), X_RP[0], X_RP[1]) ^ box(-5, 10, -60, 60, -80, -16.5)
    up = yz(plate_outline(), 0.0, X_RP[1])
    # 2026-12-23 (support-free): the 2 posts between the plates are loose printed SPACERS now (part 'spacer'), on M3 x 20
    # screws from the front plate into inserts in the rear plate (like the 3 pins): the rear plate then prints flat on
    # its front face with the spigot standing up, no support.
    posts = None if SUPPORT_FREE else union([yz(circ(4.0, y, z), X_RP[1] - 0.01, X_FP[0] + 0.01) for y, z in POSTS])
    ears = []
    for s_ in (1, -1):
        e = CS.batch_boolean([bar2((s_ * 20.0, -44.0), (s_ * EAR_Y, -44.0), 8.0), bar2((s_ * EAR_Y, -44.0), (s_ * EAR_Y, EAR_Z), 8.0)], m3.OpType.Add)
        ears += [yz(e, POST_X0 + 2.0, X_RP[0] + 0.01),
                 xf(cyl(2.5, POST_X0 + 1.5, X_RP[0]), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (0, s_ * EAR_Y, EAR_Z))),
                 xf(cyl(3.5, POST_X0, POST_X0 + 1.5), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (0, s_ * EAR_Y, EAR_Z)))]
    rear = union([hand_spigot, neck, low, up, posts] + ears)
    rcut = [insert_cut((X_RP[1], y, z), (-1, 0, 0), 'M3', length=5.7) for y, z in pins]
    if SUPPORT_FREE: rcut += [insert_cut((X_RP[1], y, z), (-1, 0, 0), 'M3', length=5.7) for y, z in POSTS]   # spacer screws
    else: rcut += [insert_cut((X_FP[0], y, z), (-1, 0, 0), 'M3', length=5.7) for y, z in POSTS]     # posts: insert in their front end
    rcut += [xf(cyl(4.2, 0.0, 3.6, hole=True), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (X_RP[1] - 3.2 + 0.01, GP, ZP)))]   # crank_a rear stub bore
    out['hand'] = rear - union(rcut)
    # front plate: crank_a front stub bore + floor + encoder pocket on its front face (v2: a 1.5 mm pad brings the face
    # out to the board's back, the cap screws on like on the knuckles) + the CABLE BRIDGE: a beam from the cap's -y notch
    # up to beside the wrist-pan knuckle (S, open toward the wrist: the cable then runs along the knuckle to the wrist's cup)
    Fg = grip_enc_frame()
    fp = union([yz(plate_outline(), *X_FP), xf(box(-BASE / 2, BASE / 2, -BASE / 2, BASE / 2, Z_EB, Z_EB + 1.6), Fg)])
    rc, rb = ch_r(1), beam_r(1)
    j_, par_, ch_, o_, ax_, lo_, hi_, s_ = [c for c in CHAIN if c[2] == 'hand'][0]
    F0 = axis_frame(ax_, s_, (0, 0, 0)); rs = CUP_R + 0.8 + rc
    e = _glob(Fg, (0, -(BASE / 2 + rc + 0.8), Z_EB - CAP_RIM / 2 + 1.0))
    s_in = _glob(F0, (0, rs, X_RP[1] + 0.6 + rb))                  # clear of the rear plate's neck
    s_open = _glob(F0, (0, rs, FLANGE_T - 2.0))
    bpath = [s_open, s_in, np.array((X_FP[1] - 2.0, -rs, -12.0)), e]
    bridge = sweep(bpath[1:], rb, 20) - box(-50, X_FP[0] - 0.3, -60, 60, -120, 40)    # stays in front of the middle layer
    fp = union([fp, bridge])
    HAND_PATH[:] = bpath
    fc = [screw_cut((X_FP[1], y, z), (-1, 0, 0), 'M3', 20.0) for y, z in pins]
    fc += [screw_cut((X_FP[1], y, z), (-1, 0, 0), 'M3', 20.0 if SUPPORT_FREE else 8.0) for y, z in POSTS]
    if SUPPORT_FREE:   # the loose spacer (one per post), standing on the bed
        out['spacer'] = yz(circ(4.0, *POSTS[0]), X_RP[1], X_FP[0]) - yz(circ(1.7, *POSTS[0]), X_RP[1] - 1.0, X_FP[0] + 1.0)
        out['spacer_2'] = yz(circ(4.0, *POSTS[1]), X_RP[1], X_FP[0]) - yz(circ(1.7, *POSTS[1]), X_RP[1] - 1.0, X_FP[0] + 1.0)
    fc += [xf(cyl(6.2, -0.5, 3.1, hole=True), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (X_FP[0], GP, ZP))),
           xf(eb_pocket_cuts(), Fg),
           xf(box(-BASE / 2 - 0.6, BASE / 2 + 0.6, -BASE / 2 - 0.6, BASE / 2 + 0.6, Z_EB - CAP_T - 0.6, Z_EB + 0.01), Fg),
           sweep(bpath, rc, 16), xf(sweep([(0, -(BASE / 2 + rc + 0.8), Z_EB - CAP_RIM / 2 + 1.0), (0, -(BASE / 2 - 1.0), Z_EB - CAP_RIM / 2)], rc, 16), Fg)]
    out['front_plate'] = fp - union(fc)
    out['cap_grip'] = xf(CAP, Fg)
    # cranks (with gear sectors) and rockers, middle layer
    for s, k in ((1, 'a'), (-1, 'b')):
        t = tip(s)
        cs = CS.batch_boolean([sector(s), circ(7.5 if s > 0 else 6.0, s * GP, ZP), bar2((s * GP, ZP), t, 9.0)], m3.OpType.Add)
        cr = yz(cs, *X_MID)
        cc = [yz(circ(1.7, *t), X_MID[0] - 1, X_MID[1] + 1)]
        if s > 0:   # crank a: printed stubs (rear r 4 into the rear plate, front r 6 into the front plate + the magnet)
            cr = union([cr, xf(cyl(4.0, 0.0, X_MID[0] - (X_RP[1] - 3.0)), basis((0, 1, 0), (0, 0, 1), (-1, 0, 0), (X_MID[0] + 0.01, GP, ZP))),
                        xf(cyl(6.0, 0.0, 3.3), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (X_MID[1] - 0.01, GP, ZP)))])
            cc += [xf(cyl(MAG_R, -MAG_D, 0.1, hole=True), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (X_MID[1] + 3.3, GP, ZP)))]
        else:
            cc += [yz(circ(1.7, s * GP, ZP), X_MID[0] - 1, X_MID[1] + 1)]
        out['crank_' + k] = cr - union(cc)
        tr = tip(s, rocker=True)
        out['rocker_' + k] = yz(bar2((s * (GP + GS), ZP), tr, 9.0), *X_MID) - union(
            [yz(circ(1.7, s * (GP + GS), ZP), X_MID[0] - 1, X_MID[1] + 1), yz(circ(1.7, *tr), X_MID[0] - 1, X_MID[1] + 1)])
        # finger: fork (2 cheeks round the crank + rocker tips, bridge below) + C hook with 2 strap slots
        y0, y1 = sorted((t[0], tr[0])); zt = t[1]
        cheek = bar2((y0, zt), (y1, zt), 11.0)
        fork = union([yz(cheek, *X_CH[0]), yz(cheek, *X_CH[1]),
                      box(X_CH[0][0], X_CH[1][1], y0 - 5.5, y1 + 5.5, zt - 12.0, zt - 6.0)])
        xm = (X_CH[0][0] + X_CH[1][1]) / 2
        # hard stop: the bridges reach to 0.4 mm from the centre line, so the two forks touch at exactly q = 0
        fork = union([fork, box(X_CH[0][0], X_CH[1][1], *sorted((s * 0.4, y0 if s > 0 else y1)), zt - 12.0, zt - 6.0)])
        # (fix 2026-12-21: the cheeks (zt +- 5.5) floated 0.5 mm over the bridge (top zt - 6): join each cheek down to the
        # bridge within its own thickness; between the cheeks the bridge stays low for the crank / rocker tips)
        fork = union([fork] + [box(c0, c1, y0 - 5.5, y1 + 5.5, zt - 12.0, zt) for c0, c1 in X_CH])
        bc = (s * BAR_Y, BAR_Z)                                                        # bar centre (y, z), closed
        bar = handle_bar(s, k == THUMB_BAR)
        ends = []
        web = box(xm - 8.0, xm + 8.0, bc[0] - 6.0, bc[0] + 6.0, bc[1], zt - 8.0)
        post = union([xf(cyl(2.5, POST_X0 + 1.5, X_CH[0][0] + 0.5), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (0, s * (abs(y1 if s > 0 else y0) + 2.0), zt - 9.0))),
                      xf(cyl(3.5, POST_X0, POST_X0 + 0.5) + cone(3.5, 2.5, POST_X0 + 0.5, POST_X0 + 1.5) if SUPPORT_FREE else cyl(3.5, POST_X0, POST_X0 + 1.5),
                         basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (0, s * (abs(y1 if s > 0 else y0) + 2.0), zt - 9.0)))])   # cap: 45 deg cone (support-free)
        fork = union([fork, bar] + ends + [web, post])
        out['_bar_' + k] = bc
        fc_ = [screw_cut((X_CH[1][1], y, zt), (-1, 0, 0), 'M3', 16.0) for y in (y0, y1)]
        fc_ += [insert_cut((X_CH[0][1], y, zt), (-1, 0, 0), 'M3', length=5.7) for y in (y0, y1)]
        # the M3 x 16 enters the rear cheek's insert from its inner face: cut the insert from the inner face
        out['finger_' + k] = fork - union(fc_[:2]) - union(fc_[2:])
        FPINS[k] = [(y, zt) for y in (y0, y1)]
    if SUPPORT_FREE:   # rear plate: 45 deg keels under the band ears, clear of everything that moves (fingers / cranks /
        # rockers over the whole stroke, 1 mm margin) and of the parent side of the wrist-pan knuckle
        W0 = grip_frames(0.0); mv = []
        for q in np.linspace(0.0, JAW_MAX, 17):
            Wq = grip_frames(q)
            mv += [xf(out[k], Wq[k] @ np.linalg.inv(W0[k])) for k in out if k[:6] in ('finger', 'crank_', 'rocker')]
        mv = union(mv)
        mv = union([mv] + [mv.translate(d) for d in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))])
        F0 = axis_frame(ax_, s_, (0, 0, 0))
        prot = union([mv, xf(cyl(40.0, -45.0, FLANGE_T), F0), box(X_RP[1], 60, -100, 100, -200, 100)])
        out['hand'] = printable(out['hand'], np.array((-1.0, 0, 0)), prot, union(rcut))
        # fingers (print standing on the bar, fork up): a 45 deg keel under the fork's bridge, clear of the other
        # finger, the cranks / rockers and both plates over the whole stroke (relative motion, 1 mm margin)
        for k in ('a', 'b'):
            fk = 'finger_' + k; others = []
            (ya, za), (yb, _) = FPINS[k]                     # only the space under the fork's bridge matters
            zone = box(X_CH[0][0] - 2, X_CH[1][1] + 2, ya - 8.0, yb + 8.0, za - 34.0, za - 5.9)
            for q in np.linspace(0.0, JAW_MAX, 13):
                Wq = grip_frames(q); Rel = W0[fk] @ np.linalg.inv(Wq[fk])          # hand frame at q -> finger at q = 0
                others += [xf(out[o], Rel @ Wq[o] @ np.linalg.inv(W0[o])) for o in out
                           if o != fk and not o.startswith('_') and o[:6] in ('finger', 'crank_', 'rocker')]
                others += [xf(out[o], Rel) for o in ('hand', 'front_plate')]
            ot = union([o_ ^ zone for o_ in others])
            ot = union([ot] + [ot.translate(d) for d in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))])
            fcut = union([screw_cut((X_CH[1][1], y, zz), (-1, 0, 0), 'M3', 16.0) for y, zz in FPINS[k]] +
                         [insert_cut((X_CH[0][1], y, zz), (-1, 0, 0), 'M3', length=5.7) for y, zz in FPINS[k]])
            out[fk] = printable(out[fk], W0[fk][:3, 2], ot + (box(-500, 500, -500, 500, -500, 500) - zone), fcut)
    return out


# ------------------------------------------------------------------ station (torso frame, mm)
# Operator STANDS at the desk (leader_ergo.py): shoulders 0.16 m behind and 0.16 m above the leader's shoulder joints
# (seated at a 0.75 m desk the leader cannot be this low: its hands reach 0.34 m below the torso frame). The yoke
# clamps anywhere on the post (2 x M5 + T-nuts): +-40 mm for the operator's height; cut the post for bigger changes.
POST_X, YOKE_Z0 = 60.0, 120.0                    # post axis x; yoke sleeve bottom z
TABLE_Z = -370.0                                  # desk top in the torso frame (desk near edge at x DESK_X)
DESK_X = 90.0

# FOOT PLATE (2026-12-23, user: "printed plate and metal brackets, strong and sturdy"; no cutting / tapping tools).
# The post is a STOCK 750 mm 2020 (Robu sells 500 / 750; 500 is too short: the yoke top needs >= 530 mm over the plate).
# 2026-12-28 SLIDING POST (user: "the 750 is too long after all ... height can be adjusted anytime"; chose: post slides
# through the plate, printed knobs, no tools): the yoke sits FIXED at the post's TOP (its 2 M5 clamp screws, set once),
# and the post slides through a square hole in the plate's tongue; the spare length hangs below the desk top, in front
# of the desk edge (212 mm at the design height). The 4 cast-aluminium 20-series L brackets are now UNDER the plate
# (the tongue overhangs the desk: free room for the hands): M5 x 25 DOWN through a slot in the plate (20 mm fender washer
# on top: the bracket's pry pulls the head into the plate; a nut in a pocket crushed its floor in the FEA, SF 0.7 at a
# 50 N shove) and the bracket's horizontal leg, nut under the leg. Slots +-3.5 mm: bracket holes vary by seller.
# Height lock: the 2 SIDE brackets (+-y) hold the post with a printed KNOB on an M5 x 60 hex bolt into a drop-in T-nut;
# the knob's long stem puts the grip outside the plate (|y| > 62), where fingers fit. The front (-x, toward the operator)
# and back (+x, at the desk edge) brackets are STOPS: pushed against the post, not screwed to it. The plate's hole (14 mm
# deep) and the brackets 20 mm below it form the couple that holds the post upright. Raise: up to ~190 mm (the post's
# bottom must stay below the brackets); lower: ~30 mm (the hanging hands reach the desk), as before.
# The C-clamps go on two EARS that lie wholly on the desk (x >= DESK_X), right beside the desk edge, so their frames
# pass the desk edge where nothing overhangs (2-3" C-clamps, throat >= 50 mm). Pad spots: 1 mm recesses.
FOOT_T = 14.0                                     # plate thickness
FOOT_X = (POST_X - 38.0, POST_X + 140.0)          # plate (tongue + desk part) x
FOOT_Y = 60.0                                     # half width of the main plate
EAR = (DESK_X, DESK_X + 80.0, 64.0, 106.0)        # clamp ears: x0, x1, |y| from, |y| to
CLAMP_PAD = (DESK_X + 40.0, 85.0, 14.0)           # pad spot x, |y|, radius
RIB = (47.0, 54.0, 24.0)                          # rib |y| from, to, height over the plate
BRK_R = (18.5, 25.5)                              # bracket hole slot: distance from the post axis (hole ~22 on common brackets)
BRK_HZ = 12.0                                     # bracket's post-side hole below the plate (ESTIMATED: ~ same as BRK_R hole)
POST_HOLE = 10.25                                 # half side of the plate's post hole (post 20.0)
POST_TOP = 168.0                                  # post top = the yoke sleeve's top
POST_L = 750.0                                    # stock length
POST_Z0 = POST_TOP - POST_L                       # post bottom (design height)
KNOB = dict(r_stem=6.0, r_grip=15.0, y0=62.0, y1=72.0, head=66.0)   # knob along |y|: stem from the bracket leg (|y| 14) to y0,
                                                  # grip y0..y1, bolt head seat at |y| head (M5 x 60: tip at |y| 6, in the T-nut)
BRK_DIRS = [(1, 0), (-1, 0), (0, 1), (0, -1)]


def _rrect(x0, x1, y0, y1, z0, z1, r):
    """box with rounded vertical edges"""
    return M.batch_hull([cyl(r, z0, z1, x, y) for x in (x0 + r, x1 - r) for y in (y0 + r, y1 - r)])


def foot_plate():
    z0, z1 = TABLE_Z, TABLE_Z + FOOT_T
    plate = _rrect(FOOT_X[0], FOOT_X[1], -FOOT_Y, FOOT_Y, z0, z1, 10.0)
    for sg in (1, -1):
        ys = sorted((sg * (EAR[2] - 12.0), sg * EAR[3]))
        plate = plate + _rrect(EAR[0], EAR[1], ys[0], ys[1], z0, z1, 8.0)
        yr = sorted((sg * RIB[0], sg * RIB[1]))
        xa, xb = FOOT_X[0] + 8.0, FOOT_X[1] - 8.0
        plate = plate + M.batch_hull([box(xa, xb, *yr, z1 - 0.01, z1 + 0.5),
                                      box(xa + RIB[2], xb - RIB[2], *yr, z1 - 0.01, z1 + RIB[2])])   # 45 deg ends
    cuts = [box(POST_X - POST_HOLE, POST_X + POST_HOLE, -POST_HOLE, POST_HOLE, z0 - 1.0, z1 + 1.0)]   # post goes through
    for sg in (1, -1):
        cuts.append(cyl(CLAMP_PAD[2], z1 - 1.0, z1 + 1.0, CLAMP_PAD[0], sg * CLAMP_PAD[1]))
    for dx, dy in BRK_DIRS:                        # bracket screws: M5 x 25 down from the top (20 mm fender washer on the
        p0, p1 = [(POST_X + dx * r, dy * r) for r in BRK_R]    # plate spreads the pull), nut under the bracket's leg
        cuts.append(M.batch_hull([cyl(2.8, z0 - 1.0, z1 + 1.0, *p0, hole=True), cyl(2.8, z0 - 1.0, z1 + 1.0, *p1, hole=True)]))
    return plate - union(cuts)


def foot_brackets():
    """the 4 bought L brackets UNDER the plate (visual + clash), common 20 x 20 x 20 cast shape: 2 legs 4 mm + a side web
    on each edge (y 8..10: the holes are in the middle, so the knob's stem sits between the webs; CHECK on the real one)"""
    z0 = TABLE_Z
    one = union([box(10.0, 30.0, -10.0, 10.0, z0 - 4.0, z0), box(10.0, 14.0, -10.0, 10.0, z0 - 20.0, z0)] +
                [M.batch_hull([box(10.0, 30.0, y0, y0 + 2.0, z0 - 4.0, z0), box(10.0, 14.0, y0, y0 + 2.0, z0 - 20.0, z0)])
                 for y0 in (-10.0, 8.0)])
    return union([xf(one, T(POST_X, 0, 0) @ Rz(a)) for a in (0.0, 180.0, 90.0, -90.0)])


def knob():
    """height-lock knob, built along +z (z = |y| from the post axis): stem from the bracket leg to the grip, 6-lobe grip,
    hex pocket for the M5 x 60 hex bolt's head in the outer end. Prints outer end down (pocket open to the bed)."""
    k = KNOB; zs = 14.0 + 0.3                                         # bracket leg outer face (post 10 + leg 4)
    stem = cyl(k['r_stem'], zs, k['y0'] + 0.5)
    lobes = union([cyl(4.0, k['y0'], k['y1']).translate((11.0 * math.cos(math.radians(a)), 11.0 * math.sin(math.radians(a)), 0))
                   for a in range(0, 360, 60)])
    grip = M.batch_hull([cyl(11.5, k['y0'], k['y1']), lobes]) - union([
        cyl(3.0, k['y0'] - 1.0, k['y1'] + 1.0).translate((k['r_grip'] * math.cos(math.radians(a)), k['r_grip'] * math.sin(math.radians(a)), 0))
        for a in range(30, 360, 60)])                                  # finger scallops between the lobes
    hexr = 8.3 / 2 / math.cos(math.pi / 6)
    cuts = [cyl(2.75, zs - 1.0, k['y1'] + 1.0, hole=True), cyl(hexr, k['head'], k['y1'] + 1.0, n=6)]
    return union([stem, grip]) - union(cuts)


def knob_frames():
    """placing frames of the 2 knobs (knob z -> +-y), at the bracket's post-side hole"""
    zc = TABLE_Z - BRK_HZ
    return [basis((1, 0, 0), tuple(np.cross((0, sg, 0), (1, 0, 0))), (0, sg, 0), (POST_X, 0.0, zc)) for sg in (1, -1)]


def knob_bolts():
    """the 2 M5 x 60 hex bolts + T-nuts (visual)"""
    one = union([cyl(2.5, KNOB['head'] - 60.0, KNOB['head']), cyl(9.2 / 2 / math.cos(math.pi / 6), KNOB['head'], KNOB['head'] + 3.5, n=6),
                 box(-5.0, 5.0, -5.0, 5.0, 6.0, 9.8)])
    return union([xf(one, F) for F in knob_frames()])


# electronics CASE in the yoke (v2, user 2026-12-21: case for the Pico + the regulator for all 14 encoders, "top, in the
# yoke between the shoulders"): in front of the post, between the two shoulder cups, lid in front (4 x M3 x 6 into inserts).
# Front view (y across, z up), everything on the back wall, parts facing the lid:
#   Pico / Pico 2 vertical in the middle (4 x M2 x 6 into standoffs), its micro-USB DOWN through the floor (cable down
#   the post to the PC); left / right TCA9548A (0x70 / 0x71) at the top of each side; AMS1117-3.3 (fed from the Pico's
#   VBUS 5 V) lower left; a 3.3 V / GND power strip (perfboard, 2 x 15 holes) lower right for the 14 encoder cables.
#   Module sizes ASSUMED (TCA9548A 32 x 21, AMS1117 module 25 x 11, Pico 51 x 21): the TCA / AMS / strip sit on raised
#   pads (v3: held by printed clips, below; their holes vary by seller).
#   Cables: each shoulder-pitch board's cable comes straight in through the back wall (beside its cup's cap), each
#   arm's bundle of 6 through the side wall, with 2 zip-tie bars per side as strain relief.
# v3 (2026-12-22, user: "make it 40 mm deep and handle everything, even the screwing of the pico board and the ams"):
#   40 mm deep inside (was 26: too shallow to wire), lid 14 mm further forward. The TCA9548As, the AMS1117 and the
#   power strip are now SCREWED down, not taped: each sits on its pad and is held by 2 printed CLIPS (flat 8 x 7 x 2.5,
#   1.5 mm over the board edge, one M2 x 6 each into a boss beside the board, slotted +-1.5 mm for board-size spread).
#   TCA clips on its short (y) ends (its header rows are on the long edges), AMS / strip clips on their long (z) edges;
#   the AMS clips at its inner end (pins assumed at the outer end, clear of the regulator in the middle). TCAs moved
#   6 mm outward to make room for the inner clip beside the Pico.
CASE_X, CASE_Y, CASE_Z = (77.5, 120.0), 72.0, (112.0, 170.0)
CW = 2.4
LID_T = 2.5
PICO = dict(y=(-10.5, 10.5), z=(116.5, 167.5))           # 21 x 51, USB at the bottom
PICO_HOLES = [(y, z) for y in (-5.7, 5.7) for z in (118.5, 165.5)]
STANDOFF = 4.0                                            # board 4 mm off the back wall
TCA = [dict(y=(20.0, 52.0), z=(145.0, 166.0)), dict(y=(-52.0, -20.0), z=(145.0, 166.0))]
AMS = dict(y=(14.0, 39.0), z=(127.0, 138.0))
STRIP = dict(y=(-56.0, -14.0), z=(127.0, 137.0))
CASE_POSTS = [(y, z) for y in (-CASE_Y + 5.0, CASE_Y - 5.0) for z in (CASE_Z[0] + 5.0, CASE_Z[1] - 5.0)]
PAD_H, PCB_T = 2.5, 1.6                   # module pad height off the back wall (from xi - 0.5), module board thickness
CLIP_T, CLIP_OVER, CLIP_OUT, CLIP_W = 2.5, 1.5, 6.5, 7.0   # clip thickness, over the board, beyond its edge, width
CLIP_SCR = 3.5                            # clip screw: this far outside the board edge
CLIP_SLOT = 1.5                           # screw slot +- along the clip (board size spread)


def clip_spots():
    """[(screw y, z, unit vector (dy, dz) from the screw toward the board)] for every module clip (case frame)"""
    out = []
    for d in TCA:                                             # short (y) ends, mid height
        zc = sum(d['z']) / 2
        out += [(d['y'][0] - CLIP_SCR, zc, (1.0, 0.0)), (d['y'][1] + CLIP_SCR, zc, (-1.0, 0.0))]
    ya = AMS['y'][0] + 4.5                                    # AMS: at the inner end (clear of the regulator)
    out += [(ya, AMS['z'][0] - CLIP_SCR, (0.0, 1.0)), (ya, AMS['z'][1] + CLIP_SCR, (0.0, -1.0))]
    ys = sum(STRIP['y']) / 2
    out += [(ys, STRIP['z'][0] - CLIP_SCR, (0.0, 1.0)), (ys, STRIP['z'][1] + CLIP_SCR, (0.0, -1.0))]
    return out


def case_clip():
    """one clip, flat on the bed (x-y, z up = toward the lid), screw slot at the origin, the board side toward +x"""
    a, b = -(CLIP_OUT - CLIP_SCR), CLIP_SCR + CLIP_OVER
    r = 1.5
    body = M.batch_hull([cyl(r, 0.0, CLIP_T).translate((x, y, 0)) for x in (a + r, b - r) for y in (-CLIP_W / 2 + r, CLIP_W / 2 - r)])
    slot = M.batch_hull([cyl(1.15, -0.1, CLIP_T + 0.1, hole=True).translate((x, 0, 0)) for x in (-CLIP_SLOT, CLIP_SLOT)])
    return body - slot


def clip_frame(y, z, u):
    """clip frame -> case frame: clip x along u (toward the board), clip z = +x (toward the lid), on the module top"""
    xt = CASE_X[0] + CW - 0.5 + PAD_H + PCB_T
    ux = np.array([0.0, u[0], u[1]]); uz = np.array([1.0, 0.0, 0.0]); uy = np.cross(uz, ux)
    return basis(tuple(ux), tuple(uy), tuple(uz), (xt, y, z))


def station(torso_cups):
    return station_sf(torso_cups) if SUPPORT_FREE else station_v3(torso_cups)


# SUPPORT-FREE station (2026-12-23, user: "make the links and yoke support-free"). The yoke is split in two prints:
#  - 'yoke': the FRAME (both shoulder cups, bar, post sleeve, bridge), printed on its back (the sleeve's back face with
#    the clamp-screw counterbores on the bed, +x up). The bar and the cup connectors reach down to the bed; 45 deg keels
#    under the cups; the post hole gets a 45 deg roof (the clamp screws pull the post against its BACK face, so the
#    front face carries nothing).
#  - 'case': the electronics box alone, printed on its back wall (open side up): no support at all. It screws onto the
#    frame's front face with 4 x M3 x 8 from inside into inserts (CASE_SCREWS: between the Pico and the TCA9548As, and
#    under the AMS / strip clips). Bonus: the case can be wired on the bench, off the yoke.
#    Zip-tie bars become bridges (a pillar at the free end), the side cable holes teardrops.
CASE_SCREWS = [(15.0, 164.0), (-15.0, 164.0), (15.0, 117.3), (-15.0, 117.3)]


def station_sf(torso_cups):
    cups = union(torso_cups); cups = union([cups, xf(cups, np.diag([1.0, -1.0, 1.0, 1.0]))])
    x0, x1 = CASE_X; z0, z1 = CASE_Z; xi = x0 + CW; xb = POST_X - 18.25          # xb: the frame's back (bed) face
    bar = box(xb, x0, -78.0, 78.0, 154.0, 168.0)
    sleeve = box(xb, POST_X + 14.2, -14.2, 14.2, YOKE_Z0, 168.0)
    caps = union([box(xb, 74.0, *sorted((sg * 64.0, sg * 81.0)), 150.0, 168.0) for sg in (1, -1)])
    bridge = box(POST_X + 14.0, x0, -14.2, 14.2, YOKE_Z0, 168.0)
    blocks = [box(62.0, x0, *sorted((sg * 10.75, sg * 22.0)), z0, YOKE_Z0 + 2.0) for sg in (1, -1)]   # lower case screws
    frame = union([cups, bar, sleeve, caps, bridge] + blocks)
    ph = box(POST_X - 10.25, POST_X + 10.25, -10.25, 10.25, YOKE_Z0 - 1.0, 169.0)
    roof = M.batch_hull([ph, box(POST_X + 10.25, POST_X + 15.25, -5.0, 5.0, YOKE_Z0 - 1.0, 169.0)])   # 45 deg roof
    clamp = [screw_cut((xb, 0.0, z), (1, 0, 0), 'M5', 8.0, cb=3.0) for z in (YOKE_Z0 + 10.0, YOKE_Z0 + 36.0)]
    fcut = union([roof] + clamp + [insert_cut((x0, y, z), (-1, 0, 0), 'M3', length=5.7) for y, z in CASE_SCREWS])
    frame = frame - fcut
    # 45 deg keels (print up = +x): keep the shoulder links' space, the encoder caps + screwdriver paths, the friction
    # screw keys, the post (also below the sleeve), the case's place
    prot = [box(x0, 400, -400, 400, -400, 400), box(POST_X - 10.25, POST_X + 10.25, -10.25, 10.25, -400, 400)]
    cv = []                                                   # the cups' own voids: bore (45 deg roof), pocket, holes
    up = np.array((1.0, 0, 0))
    for j, par, ch, o, ax, lo, hi, s_ in CHAIN:
        if par != 'torso': continue
        for Mx in (np.eye(4), np.diag([1.0, -1.0, 1.0, 1.0])):
            F = Mx @ axis_frame(ax, s_, o)
            prot.append(xf(cup_keepout(axis_frame(ax, s_, o)), Mx))
            cv += [xf(CUP_VOID, F), xf(bore_tear(_rot_in(F, up)), F)]
    fcut = union([fcut] + cv)
    frame = frame - fcut
    frame = printable(frame, up, union(prot + cv), fcut)
    # the case
    case = box(x0, x1, -CASE_Y, CASE_Y, z0, z1) - box(xi, x1 + 1.0, -CASE_Y + CW, CASE_Y - CW, z0 + CW, z1 - CW)
    inside = [box(xi - 0.5, xi + STANDOFF, y - 2.5, y + 2.5, z - 2.5, z + 2.5) for y, z in PICO_HOLES]
    inside += [box(xi - 0.5, xi - 0.5 + PAD_H, *d['y'], *d['z']) for d in TCA + [AMS, STRIP]]
    xt = xi - 0.5 + PAD_H + PCB_T
    inside += [box(xi - 0.5, xt, y - 3.0, y + 3.0, z - 3.0, z + 3.0) for y, z, u in clip_spots()]
    inside += [box(x1 - 8.0, x1, y - 4.5, y + 4.5, z - 4.5, z + 4.5) for y, z in CASE_POSTS]
    for sg in (1, -1):    # zip-tie bars: a bridge from the floor to a pillar (the tie goes through the 4 x 4 window)
        yy = sorted((sg * (CASE_Y - CW - 10.0), sg * (CASE_Y - CW - 7.0)))
        inside += [box(xi + 4.0, xi + 7.0, *yy, z0 + CW, z0 + CW + 7.0), box(xi - 0.5, xi + 7.0, *yy, z0 + CW + 5.0, z0 + CW + 7.0)]
    case = union([case] + inside)
    cuts = [xf(cyl(0.8, 0.0, STANDOFF + 1.0, hole=True), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (xi - 0.5, y, z))) for y, z in PICO_HOLES]
    cuts += [insert_cut((x1, y, z), (-1, 0, 0), 'M3', length=5.7) for y, z in CASE_POSTS]
    cuts += [xf(cyl(0.8, xt - 5.0, xt + 0.1, hole=True), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (0, y, z))) for y, z, u in clip_spots()]
    usb_x = xi + STANDOFF + 1.0 + 1.5
    cuts += [box(usb_x - 5.5, usb_x + 5.5, -7.0, 7.0, z0 - 1.0, z0 + CW + 1.0)]
    for sg in (1, -1):
        # bundle hole in the side wall: teardrop, tip up (+x)
        c = cyl(4.0, -2.0, CW + 2.0, hole=True)
        c = M.batch_hull([c, cyl(0.05, -2.0, CW + 2.0, n=6).translate((4.0 * math.sqrt(2), 0, 0))])
        cuts += [xf(c, basis((1, 0, 0), tuple(np.cross((0, sg, 0), (1, 0, 0))), (0, sg, 0), (86.0, sg * (CASE_Y - CW - 0.5), 140.0))),
                 xf(cyl(2.4, -1.0, CW + 2.0, hole=True), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (x0 - 1.0, sg * 62.0, 140.0)))]
    cuts += [screw_cut((xi, y, z), (-1, 0, 0), 'M3', 8.0) for y, z in CASE_SCREWS]
    case = case - union(cuts)
    lid = box(x1, x1 + LID_T, -CASE_Y, CASE_Y, z0, z1) - union([screw_cut((x1 + LID_T, y, z), (-1, 0, 0), 'M3', 6.0) for y, z in CASE_POSTS])
    foot = foot_plate()
    out = {'yoke': frame, 'case': case, 'case_lid': lid, 'foot': foot}
    out['knob'], out['knob_2'] = [xf(knob(), F) for F in knob_frames()]     # height lock (2026-12-28)
    for k, (y, z, u) in enumerate(clip_spots()):
        out[f'case_clip_{k}'] = xf(case_clip(), clip_frame(y, z, u))
    return out


def cup_keepout(F):
    """what a cup's parent must leave free (cup frame F): the child's side of the joint, the encoder cap + its
    screwdriver, the friction-screw keys (as in keepouts())"""
    k = [cyl(36.0, -0.3, 45.0),
         box(-BASE / 2 - 0.6, BASE / 2 + 0.6, -BASE / 2 - 0.6, BASE / 2 + 0.6, Z_EB - CAP_T - 0.6, Z_EB + 0.01)]
    k += [cyl(3.0, Z_EB - CAP_T - 30.0, Z_EB - CAP_T + 0.1).translate((x, y, 0)) for x, y in CAP_SCR]
    k += [xf(cyl(3.6, BOSS_OUT, BOSS_OUT + 30.0), Rz(a) @ T(0, 0, SCREW_Z) @ Ry(90)) for a in BOSS_ANG]
    return xf(union(k), F)


def station_v3(torso_cups):
    """yoke (both shoulder-pitch cups + bar + post sleeve + the electronics case), case lid, foot on the desk"""
    cups = union(torso_cups); cups = union([cups, xf(cups, np.diag([1.0, -1.0, 1.0, 1.0]))])   # left + right (mirror)
    bar = box(45.0, 78.0, -78.0, 78.0, 154.0, 168.0)
    sleeve = box(POST_X - 18.25, POST_X + 14.2, -14.2, 14.2, YOKE_Z0, 168.0)             # back wall 8 mm (clamp screws)
    caps = union([box(46.0, 74.0, *sorted((sg * 64.0, sg * 81.0)), 150.0, 168.0) for sg in (1, -1)])   # bar onto each cup
    x0, x1 = CASE_X; z0, z1 = CASE_Z; xi = x0 + CW
    case = box(x0, x1, -CASE_Y, CASE_Y, z0, z1) - box(xi, x1 + 1.0, -CASE_Y + CW, CASE_Y - CW, z0 + CW, z1 - CW)
    bridge = box(POST_X + 14.0, x0 + 0.5, -14.2, 14.2, YOKE_Z0, 168.0)                   # sleeve -> case back wall
    inside = [box(xi - 0.5, xi + STANDOFF, y - 2.5, y + 2.5, z - 2.5, z + 2.5) for y, z in PICO_HOLES]   # Pico standoffs
    inside += [box(xi - 0.5, xi - 0.5 + PAD_H, *d['y'], *d['z']) for d in TCA + [AMS, STRIP]]   # module pads
    xt = xi - 0.5 + PAD_H + PCB_T                                                          # module top = clip boss top
    inside += [box(xi - 0.5, xt, y - 3.0, y + 3.0, z - 3.0, z + 3.0) for y, z, u in clip_spots()]   # clip bosses
    inside += [box(x1 - 8.0, x1, y - 4.5, y + 4.5, z - 4.5, z + 4.5) for y, z in CASE_POSTS]   # lid posts
    for sg in (1, -1):                                                                     # zip-tie bars at the side entries
        inside += [box(xi + 4.0, xi + 7.0, *sorted((sg * (CASE_Y - CW - 10.0), sg * (CASE_Y - CW - 7.0))), z0 + CW, z0 + CW + 6.0)]
    yoke = union([cups, bar, sleeve, caps, case, bridge] + inside)
    post_hole = box(POST_X - 10.25, POST_X + 10.25, -10.25, 10.25, YOKE_Z0 - 1.0, 169.0)
    clamp = [screw_cut((POST_X - 18.25, 0.0, z), (1, 0, 0), 'M5', 8.0, cb=3.0) for z in (YOKE_Z0 + 10.0, YOKE_Z0 + 36.0)]
    cuts = [post_hole] + clamp
    cuts += [xf(cyl(0.8, 0.0, STANDOFF + 1.0, hole=True), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (xi - 0.5, y, z))) for y, z in PICO_HOLES]
    cuts += [insert_cut((x1, y, z), (-1, 0, 0), 'M3', length=5.7) for y, z in CASE_POSTS]
    cuts += [xf(cyl(0.8, xt - 5.0, xt + 0.1, hole=True), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (0, y, z))) for y, z, u in clip_spots()]
    usb_x = xi + STANDOFF + 1.0 + 1.5
    cuts += [box(usb_x - 5.5, usb_x + 5.5, -7.0, 7.0, z0 - 1.0, z0 + CW + 1.0)]          # micro-USB plug out of the floor
    for sg in (1, -1):
        cuts += [xf(cyl(4.0, -2.0, CW + 2.0, hole=True), basis((0, 0, 1), (1, 0, 0), (0, sg, 0), (86.0, sg * (CASE_Y - CW - 0.5), 140.0))),   # bundle in (side)
                 xf(cyl(2.4, -1.0, CW + 2.0, hole=True), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (x0 - 1.0, sg * 62.0, 140.0)))]   # pitch board cable (back)
    yoke = yoke - union(cuts)
    lid = box(x1, x1 + LID_T, -CASE_Y, CASE_Y, z0, z1) - union([screw_cut((x1 + LID_T, y, z), (-1, 0, 0), 'M3', 6.0) for y, z in CASE_POSTS])
    foot = foot_plate()
    out = {'yoke': yoke, 'case_lid': lid, 'foot': foot}
    out['knob'], out['knob_2'] = [xf(knob(), F) for F in knob_frames()]
    for k, (y, z, u) in enumerate(clip_spots()):
        out[f'case_clip_{k}'] = xf(case_clip(), clip_frame(y, z, u))
    return out


# ------------------------------------------------------------------ everything (left arm + station), each part in its LINK frame
def grip_joints():
    """(child, parent, origin at q = 0 in the parent frame, sign of the turn about x): the follower's, with GL"""
    J = []
    for s, k in ((1, 'a'), (-1, 'b')):
        J.append(('crank_' + k, 'hand', T(0, s * GP, ZP) @ Rx(s * PHC), s))
        J.append(('finger_' + k, 'crank_' + k, T(0, 0, -GL) @ Rx(-s * PHC), -s))
        J.append(('rocker_' + k, 'hand', T(0, s * (GP + GS), ZP) @ Rx(s * PHC), s))
    return J


def grip_frames(q=0.0):
    W = {'hand': np.eye(4)}
    for ch, par, O, sg in grip_joints():
        W[ch] = W[par] @ O @ Rx(sg * q)
    return W




def build():
    """{part: (link, solid in the link frame)} for the left arm + station. Parts of one link: 'hand' + 'front_plate'."""
    links, torso_cups, hand_sp = arm_links()
    parts = {k: (k, v) for k, v in links.items()}
    H = hand_parts(union(hand_sp))
    W = grip_frames(0.0)
    for k, v in H.items():
        if k.startswith('_'): continue
        ln = k if k in W else 'hand'
        parts[k] = (ln, xf(v, np.linalg.inv(W[ln])))
    for k, v in station(torso_cups).items():
        parts[k] = ('torso', v)
    for j, par, ch, o, ax, lo, hi, s_ in CHAIN:                     # encoder caps (the torso's = left; the right is its mirror)
        parts['cap_' + j] = (par, xf(CAP, axis_frame(ax, s_, o)))
    parts['cap_grip'] = ('hand', parts.pop('cap_grip')[1]) if 'cap_grip' in parts else parts.get('cap_grip')
    return parts, {k: v for k, v in H.items() if k.startswith('_')}


if __name__ == '__main__':
    P, extra = build()
    for k, (ln, s) in P.items():
        bb = s.bounding_box()
        print(f'{k:14s} link {ln:14s} {s.volume() / 1000:7.1f} cm3  genus {s.genus():2d}  size',
              ' x '.join(f'{bb[i + 3] - bb[i]:.0f}' for i in range(3)))
    print(extra)
