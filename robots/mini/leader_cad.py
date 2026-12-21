"""Mini LEADER arm v1: printable parts (mm). Used by build_leader.py (URDF) and export_leader.py (print files).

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
Run: python leader_cad.py (builds, prints volumes)."""
import os, sys, math
import numpy as np
import manifold3d as m3
HERE = os.path.dirname(os.path.abspath(__file__))
GEN = os.path.join(HERE, '..', '..', 'mobile_manipulator_description', 'generator')
sys.path.insert(0, GEN)
from lib import M, CS, box, cyl, union, xf, T, Rx, Ry, Rz, basis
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
AS_W, AS_D = 23.6, 4.0                # AS5600 board pocket (23 x 23 module + 0.3 / side; chip side against the floor)
BASE = 28.0                           # square base round the board pocket
BOSS_R, BOSS_OUT, SCREW_Z = 4.5, 18.0, -8.0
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


def cup_local():
    """cup with the screw bosses (built cleanly)"""
    body = union([cyl(CUP_R, -BORE_D, 0.0), box(-BASE / 2, BASE / 2, -BASE / 2, BASE / 2, -BORE_D - FLOOR - AS_D, -BORE_D),
                  boss(0.0), boss(180.0)])
    cut = [cyl(BORE_R, -BORE_D, 0.5, hole=True),
           box(-AS_W / 2, AS_W / 2, -AS_W / 2, AS_W / 2, -BORE_D - FLOOR - AS_D - 0.5, -BORE_D - FLOOR),
           box(-6.0, 6.0, AS_W / 2 - 0.5, BASE / 2 + 0.5, -BORE_D - FLOOR - AS_D - 0.5, -BORE_D - FLOOR - 1.0)]
    for a in (0.0, 180.0):
        R_ = Rz(a)
        p = R_[:3, :3] @ np.array((BOSS_OUT, 0.0, SCREW_Z)); d = R_[:3, :3] @ np.array((-1.0, 0, 0))
        cut += [insert_cut(tuple(p), tuple(d), 'M3', length=5.7),
                xf(cyl(1.7, BORE_R - 1.0, BOSS_OUT - 5.0, hole=True), R_ @ T(0, 0, SCREW_Z) @ Ry(90))]
    return body - union(cut)


def spigot_local():
    body = union([cyl(CUP_R, 0.0, FLANGE_T), cyl(SPIG_R, -SPIG_L, 0.0)])
    cut = union([cyl(SPIG_R + 1.0, GROOVE[0], GROOVE[1]) - cyl(GROOVE[2], GROOVE[0] - 0.1, GROOVE[1] + 0.1),
                 cyl(MAG_R, -SPIG_L - 0.1, -SPIG_L + MAG_D, hole=True)])
    return body - cut


CUP, SPIGOT = None, None


def knuckle(axis, o, s):
    """(cup in the parent frame, spigot in the child frame)"""
    global CUP, SPIGOT
    if CUP is None: CUP, SPIGOT = cup_local(), spigot_local()
    return xf(CUP, axis_frame(axis, s, o)), xf(SPIGOT, axis_frame(axis, s, (0, 0, 0)))


# ------------------------------------------------------------------ arm links (left arm, link frames, mm)
def arm_links():
    P = {k: [] for k in ('torso', 'shoulder', 'upper_arm', 'forearm', 'forearm_lower', 'wrist', 'hand')}
    for j, par, ch, o, ax, lo, hi, s in CHAIN:
        cup, sp = knuckle(ax, o, s)
        P[par].append(cup); P[ch].append(sp)
    r = 6.5
    P['shoulder'].append(M.batch_hull([capsule((0, 4.0, 2.0), (0, 4.0, -30.0), r), capsule((-11.0, 27.0, -40.0), (-11.0, 20.0, -40.0), r)]))
    P['upper_arm'].append(capsule((7.0, 0.0, -6.0), (4.0, 10.0, -73.0), 7.0))
    P['forearm'].append(capsule((0.0, -9.0, -6.0), (0.0, -19.0, -70.0), 7.0))
    P['forearm_lower'].append(capsule((0.0, 4.0, -8.0), (0.0, 11.0, -34.0), 7.0))
    P['wrist'].append(capsule((-4.0, -4.0, -10.0), (-11.0, 0.0, -50.0), 7.0))
    return {k: union(v) for k, v in P.items() if k not in ('torso', 'hand')}, P['torso'], P['hand']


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


def hand_parts(hand_spigot):
    """rear plate (= the hand link, with the wrist-pan spigot), front plate, cranks, rockers, fingers (hand frame, q = 0)"""
    out = {}
    pins = [(-GP, ZP), (GP + GS, ZP), (-GP - GS, ZP)]                   # M3 x 20 pins: crank b, rockers a / b
    # rear plate: neck (z +14 .. -22) 4.7 thick on the flange, lower plate x -1.8 .. 4.7
    neck = yz(CS.batch_hull([circ(14.0, 0.0, 0.0), circ(10.0, 0.0, -20.0)]), 0.0, X_RP[1])
    low = yz(plate_outline(), X_RP[0], X_RP[1]) ^ box(-5, 10, -60, 60, -80, -16.5)
    up = yz(plate_outline(), 0.0, X_RP[1])
    posts = union([yz(circ(4.0, y, z), X_RP[1] - 0.01, X_FP[0] + 0.01) for y, z in POSTS])
    ears = []
    for s_ in (1, -1):
        e = CS.batch_boolean([bar2((s_ * 20.0, -44.0), (s_ * EAR_Y, -44.0), 8.0), bar2((s_ * EAR_Y, -44.0), (s_ * EAR_Y, EAR_Z), 8.0)], m3.OpType.Add)
        ears += [yz(e, POST_X0 + 2.0, X_RP[0] + 0.01),
                 xf(cyl(2.5, POST_X0 + 1.5, X_RP[0]), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (0, s_ * EAR_Y, EAR_Z))),
                 xf(cyl(3.5, POST_X0, POST_X0 + 1.5), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (0, s_ * EAR_Y, EAR_Z)))]
    rear = union([hand_spigot, neck, low, up, posts] + ears)
    rc = [insert_cut((X_RP[1], y, z), (-1, 0, 0), 'M3', length=5.7) for y, z in pins]
    rc += [insert_cut((X_FP[0], y, z), (-1, 0, 0), 'M3', length=5.7) for y, z in POSTS]     # posts: insert in their front end
    rc += [xf(cyl(4.2, 0.0, 3.6, hole=True), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (X_RP[1] - 3.2 + 0.01, GP, ZP)))]   # crank_a rear stub bore
    out['hand'] = rear - union(rc)
    # front plate: crank_a front stub bore + floor + AS5600 pocket on its front face; pins / post screws pass through
    fp = yz(plate_outline(), *X_FP)
    fc = [screw_cut((X_FP[1], y, z), (-1, 0, 0), 'M3', 20.0) for y, z in pins]
    fc += [screw_cut((X_FP[1], y, z), (-1, 0, 0), 'M3', 8.0) for y, z in POSTS]
    bore_end = X_FP[0] + 3.1
    fc += [xf(cyl(6.2, -0.5, 3.1, hole=True), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (X_FP[0], GP, ZP))),
           box(X_FP[0] + 3.1 + FLOOR, X_FP[1] + 0.5, GP - AS_W / 2, GP + AS_W / 2, ZP - AS_W / 2, ZP + AS_W / 2),
           box(X_FP[0] + 3.1 + FLOOR + 1.0, X_FP[1] + 0.5, GP - 6.0, GP + 6.0, ZP + AS_W / 2 - 0.5, ZP + 20.0)]   # wire exit (up)
    out['front_plate'] = fp - union(fc)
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
        bc = (s * BAR_Y, BAR_Z)                                                        # bar centre (y, z), closed
        bar = xf(CS.batch_hull([circ(BAR_R, bc[0] + dy, bc[1] + dz) for dy in (-(BAR_W / 2 - BAR_R), BAR_W / 2 - BAR_R)
                                for dz in (-(BAR_H / 2 - BAR_R), BAR_H / 2 - BAR_R)]).extrude(BAR_X[1] - BAR_X[0] - 2 * BAR_R),
                 basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (BAR_X[0] + BAR_R, 0, 0)))
        ends = [xf(M.sphere(BAR_W / 2, 32).scale((BAR_R / (BAR_W / 2), 1.0, BAR_H / BAR_W)), T(x_, bc[0], bc[1])) for x_ in (BAR_X[0] + BAR_R, BAR_X[1] - BAR_R)]
        web = box(xm - 8.0, xm + 8.0, bc[0] - 6.0, bc[0] + 6.0, bc[1], zt - 8.0)
        post = union([xf(cyl(2.5, POST_X0 + 1.5, X_CH[0][0] + 0.5), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (0, s * (abs(y1 if s > 0 else y0) + 2.0), zt - 9.0))),
                      xf(cyl(3.5, POST_X0, POST_X0 + 1.5), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (0, s * (abs(y1 if s > 0 else y0) + 2.0), zt - 9.0)))])
        fork = union([fork, bar] + ends + [web, post])
        out['_bar_' + k] = bc
        fc_ = [screw_cut((X_CH[1][1], y, zt), (-1, 0, 0), 'M3', 16.0) for y in (y0, y1)]
        fc_ += [insert_cut((X_CH[0][1], y, zt), (-1, 0, 0), 'M3', length=5.7) for y in (y0, y1)]
        # the M3 x 16 enters the rear cheek's insert from its inner face: cut the insert from the inner face
        out['finger_' + k] = fork - union(fc_[:2]) - union(fc_[2:])
    return out


# ------------------------------------------------------------------ station (torso frame, mm)
# Operator STANDS at the desk (leader_ergo.py): shoulders 0.16 m behind and 0.16 m above the leader's shoulder joints
# (seated at a 0.75 m desk the leader cannot be this low: its hands reach 0.34 m below the torso frame). The yoke
# clamps anywhere on the post (2 x M5 + T-nuts): +-40 mm for the operator's height; cut the post for bigger changes.
POST_X, YOKE_Z0, POST_L = 60.0, 120.0, 570.0     # post axis x; yoke sleeve bottom z; post length (top 40 mm over the yoke)
TABLE_Z = -370.0                                  # desk top in the torso frame (desk near edge at x DESK_X)
DESK_X = 90.0


def station(torso_cups):
    """yoke (both shoulder cups + bar + post socket), foot (on the desk, clamped), electronics box + lid"""
    cups = union(torso_cups); cups = union([cups, xf(cups, np.diag([1.0, -1.0, 1.0, 1.0]))])   # left + right (mirror)
    bar = box(45.0, 75.0, -78.0, 78.0, 154.0, 168.0)
    sleeve = box(POST_X - 18.25, POST_X + 14.2, -14.2, 14.2, YOKE_Z0, 168.0)             # back wall 8 mm (clamp screws)
    caps = union([box(46.0, 74.0, *sorted((sg * 64.0, sg * 81.0)), 150.0, 168.0) for sg in (1, -1)])   # bar onto each cup
    yoke = union([cups, bar, sleeve, caps])
    post_hole = box(POST_X - 10.25, POST_X + 10.25, -10.25, 10.25, YOKE_Z0 - 1.0, 169.0)
    clamp = [screw_cut((POST_X - 18.25, 0.0, z), (1, 0, 0), 'M5', 8.0, cb=3.0) for z in (YOKE_Z0 + 10.0, YOKE_Z0 + 36.0)]
    yoke = yoke - union([post_hole] + clamp)
    fz0 = TABLE_Z
    foot = union([box(POST_X - 20.0, POST_X + 140.0, -60.0, 60.0, fz0, fz0 + 8.0),   # overhangs the desk edge by 50 mm
                  box(POST_X - 13.2, POST_X + 13.2, -13.2, 13.2, fz0 + 8.0, fz0 + 30.0)])
    foot = foot - union([box(POST_X - 10.2, POST_X + 10.2, -10.2, 10.2, fz0 + 8.0, fz0 + 31.0),
                         screw_cut((POST_X, 0.0, fz0), (0, 0, 1), 'M5', 12.0, cb=4.0)])
    # electronics box LOW on the post's FRONT face (away from the operator's chest): inner 76 x 52 x 22, lid in front,
    # 2 x M5 x 10 + drop-in T-nuts into the post's front slot
    bx0 = POST_X + 10.0; ez0, ez1 = fz0 + 31.0, fz0 + 121.0
    ebox = box(bx0, bx0 + 28.0, -40.0, 40.0, ez0, ez1) - box(bx0 + 2.0, bx0 + 26.0, -38.0, 38.0, ez0 + 2.0, ez1 - 2.0)
    ebox = ebox - union([screw_cut((bx0 + 2.0, 0.0, z), (-1, 0, 0), 'M5', 4.0) for z in (ez0 + 20.0, ez1 - 20.0)]
                        + [box(bx0 + 8.0, bx0 + 26.0, -38.0, 38.0, ez1 - 3.0, ez1 + 1.0)])                   # cable entry (top)
    posts_ = [(y, z) for y in (-34.0, 34.0) for z in (ez0 + 6.0, ez1 - 6.0)]
    ebox = union([ebox] + [box(bx0 + 20.0, bx0 + 28.0, y - 4.0, y + 4.0, z - 4.0, z + 4.0) for y, z in posts_]) - \
        union([insert_cut((bx0 + 28.0, y, z), (-1, 0, 0), 'M3', length=5.7) for y, z in posts_])
    lid = box(bx0 + 28.0, bx0 + 31.0, -40.0, 40.0, ez0, ez1) - union(
        [screw_cut((bx0 + 31.0, y, z), (-1, 0, 0), 'M3', 6.0) for y, z in posts_])
    return {'yoke': yoke, 'foot': foot, 'ebox': ebox, 'ebox_lid': lid}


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
    return parts, {k: v for k, v in H.items() if k.startswith('_')}


if __name__ == '__main__':
    P, extra = build()
    for k, (ln, s) in P.items():
        bb = s.bounding_box()
        print(f'{k:14s} link {ln:14s} {s.volume() / 1000:7.1f} cm3  genus {s.genus():2d}  size',
              ' x '.join(f'{bb[i + 3] - bb[i]:.0f}' for i in range(3)))
    print(extra)
