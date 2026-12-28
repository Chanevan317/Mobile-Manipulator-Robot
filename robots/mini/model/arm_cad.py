"""Mini arm: printable parts (mm), built in the URDF link frames of build_mini.py (x 1000 = metres there).

Real-life rules (from the leader arm, printed and assembled 2026-11-23, and the follower):
- STS3215 faces (joint.py servo frame: Z = shaft, body toward -X): +Z carries the cable sockets and a FREE idler disc
  (face 17.7); -Z is the DRIVEN output (disc face 18.7, nub 20.2). Gears go on the output.
- A servo is held by a CLAMP on its rear end (leader CL: x -37.5..-18, 4 x M2 x 6 case screws, play 0.2 mm, lead-in),
  it slides in rear first. The child link is a FORK: a prong on the output horn (M3 x 6 horn screws) and a prong on the
  idler on an 8 mm BOSS, so the cable plugs fit under it (leader fix 2026-11-12).
- Geared joints (shoulder pitch, elbow; 20 T : 40 T, module 1.5, 12 wide, centre 45): 20 T pinion screwed to the
  output horn; 40 T keyed on a printed hollow hub (dia 39.9) that turns in 2 x 6808 held in two printed plates; the
  hub stack (collar | bearing | gear | bearing | ring) is clamped by 3 x M3 x 6 into heat-set inserts in the hub end.
- Only SO-100 screws at the servos (M2 x 6 self-tap, M3 x 6 horn). Other joints: M3 into kit inserts (5.0 OD).
Builds the LEFT arm (sy = +1); the right arm is its mirror image (every servo is symmetric in its own Y, and no servo
shaft lies along the mirror normal with a face that would swap: see mirror_ok()).
Run: python model/arm_cad.py  (builds, prints part volumes / masses)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, math
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GEN = os.path.join(HERE, '..', '..', 'mobile_manipulator_description', 'generator')
sys.path.insert(0, GEN)
from lib import M, CS, box, cyl, ring, union, xf, T, Rx, Ry, Rz, basis
from hw import screw_cut, insert_cut, SPEC, mgn9_rail
from joint import SERVO, sweep, RIM, HORN_HOLES, case_screw, CTR_D
from arm import involute_gear, rack_cs
import leader as LD
from leader import CL, PR_B, PR_T, BOSS_R, OUT_F, IDL_F, PT
# Servo fit (user 2026-12-17: "work on the servo fit clearance"): the follower's print-tested fit (joint.FIT, 2026-12-04:
# 0.2 was still too tight, 0.32 works) instead of the leader's 0.2: play around the case 0.32 each side, roof 0.5 (the
# leader's ROOF_PLAY, already the same), lead-in 0.8. The leader's clamp code reads these globals, so every mini clamp,
# the shoulder sleeve and the lead-ins follow. Case-screw seats stay at RIM + 2.0: the M2 x 6 still goes 4.0 into the case,
# 1.68 mm of wall under its head.
from joint import FIT
LD.CLAMP_PLAY, LD.ROOF_PLAY, LD.CLAMP_LEAD = FIT['c'], FIT['roof'], FIT['lead']

# ------------------------------------------------------------------ parameters (mm)
GM, GW = 1.5, 12.0                # gears: module, face width
GEAR_C = GM * (20 + 40) / 2       # 45
GEAR_PLAY = 0.20                  # flank thinning, total (follower pinion: zero backlash jammed once screwed tight)
HUB_R, HUB_RI = 19.95, 13.5       # hub in the 6808 inner race (dia 39.9, as the SCARA joints), bore dia 27 (cables)
STACK_PLAY = 0.5                  # room for the gear stack (washer + gear + collar) between its two bearings
COLLAR_R = 22.0                   # collars touch only the 6808 inner race (its OD ~44.5; outer race ID ~47.5)
KEY = dict(n=3, w=4.0, d=1.5, a0=60.0)   # hub key grooves under the 40 T gear (2026-12-23: 3 at 60 / 180 / 300, were 4 at 45 + 90 k:
                                  # the grooves now run out to the hub tip and must stay clear of the 3 end-face inserts)
SEAT_R, LIP_R, BRG_W = 26.075, 23.8, 7.0     # 6808 seat (dia 52.15, follower fit), lip (stops the OUTER race), width
INS_R = 16.7                      # hub-end inserts (M3, hole dia 4.3): wall 13.5..19.95
DENS = 1.27e-3                    # g/mm3 PETG (solid); printed mass ~0.75 x this (4 walls, 15 % infill on thick parts)

# kinematics (mm), same as build_mini.py
SHX, SHY, SHZ = 60.0, 81.0, 140.0
RIBS = ((50.0, 57.0), (72.0, 79.0))         # torso bearing ribs |y|
GY = (58.0, 70.0)                           # shoulder gear plane |y|
ROLL = (0.0, 42.0, -40.0)                   # shoulder roll axis in the shoulder link (v17: y 35 -> 42, so the roll gear sector clears
                                            # the torso side when it swings inward)
# v17 geared roll (user 2026-12-17: only C001 7.4 V servos, 14 of them): 20 T on the roll servo, 40 T SECTOR on the upper arm,
# the upper arm turns on 2 x 6808 in the side plates of a new shoulder frame
XS2 = -5.0                                  # roll servo origin x (its output faces -x)
RPL = ((-47.5, -39.5), (24.0, 32.0))        # roll bearing plates x, each = 7 mm seat + 1 mm lip on the OUTER side
RSEC = (XS2 - 33.0, XS2 - 20.4)             # roll sector teeth x
ROLL_IN = 20.0                              # inward roll the PARTS allow (deg): sector teeth + frame corner trim
ROLL_LIM_IN = 5.0                           # inward roll in the URDF (deg, user 2026-12-17): nothing touches the torso in any pose;
                                            # centre picks: slide the base sideways. Up to ROLL_IN works with the arm forward
NOTCH_Z = -58.0                             # back plate corner cut (outer end) up to here. Beyond -22 deg the upper arm meets the
                                            # back plate's bottom strip: cutting it for -30 dropped the crash SF 3.4 -> 1.8
RSEC_W = 14.0                               # sector teeth beyond the pinion's travel (deg)
ROLL_HOLE = (45.0, 17.0)                    # roll -> elbow cable hole through the outer strut (shoulder y, z)
SECF = (-23.0, -17.0, 29.5)                 # flange on the upper arm core for the separate PETG roll sector: x0, x1, r (past the
                                            # roll pinion, which ends at x -24, so it may be bigger than the pinion's tip circle 28.5)
SEC_SCREWS = (-90.0, -40.0, 10.0)           # sector screw angles b (as sector_cs), at r SEC_SR
SEC_SR = 24.5                               # M3 x 6 from the flange side into inserts in the sector (insert wall 1.35 to the web edge)
SEC_POCKET = (1.25, 1.2, 100.0)             # pocket in the upper arm core under the roll sector: extra radial depth (on top of
                                            # the sector bore's 0.25 = 1.5 gap), axial gap at the core step, half-angle round the
                                            # sector's centre line b = -40 (wide enough to slide the sector on from above)
RSEC_PHASE = 4.5                            # sector teeth phase (deg), set by mesh_phase()
EZ, FA, FR, PP, GZ = 85.0, 130.0, 84.0, 62.0, 62.0   # FR 88 -> 84 (no kinematic effect: roll joint along its own axis)
WRZ = -(FA - FR)                            # wrist pitch below the roll joint (-46)
TCP_Z = -(GZ + 42.0)
EG = (-7.0, 5.0)                            # elbow gear teeth (y, upper-arm frame)
EPL = ((-15.0, -8.0), (7.7, 14.7))          # elbow bearing plates (y): inner, outer
ECH = ((-22.0, -16.0), (15.7, 21.7))        # forearm cheeks (y): inner (with the hub), outer (screwed on)
JAW_STROKE = 28.0


# ------------------------------------------------------------------ small helpers
def hull(*s):
    return M.batch_hull([x for x in s])


def ycyl(r, y0, y1, x=0.0, z=0.0, hole=False):
    return xf(cyl(r, min(y0, y1), max(y0, y1), x, -z, hole=hole), Rx(-90))


def xcyl(r, x0, x1, y=0.0, z=0.0, hole=False):
    return xf(cyl(r, min(x0, x1), max(x0, x1), -z, y, hole=hole), Ry(90))


def bx(x0, x1, y0, y1, z0, z1):
    return box(min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1), min(z0, z1), max(z0, z1))


def rbox(x0, x1, y0, y1, z0, z1, r=2.0):
    """box with rounded edges (hull of spheres)"""
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    r = min(r, (x1 - x0) / 2 - 0.01, (y1 - y0) / 2 - 0.01, (z1 - z0) / 2 - 0.01)
    return M.batch_hull([M.sphere(r, 16).translate((x, y, z)) for x in (x0 + r, x1 - r) for y in (y0 + r, y1 - r)
                         for z in (z0 + r, z1 - r)])


def SF(socket, body, o):
    """Servo frame (joint.py convention) with its socket face (+Z) along `socket` and its body along `body`."""
    Z = np.array(socket, float); X = -np.array(body, float); Y = np.cross(Z, X)
    return basis(X, Y, Z, o)


def sv(F):
    return xf(SERVO, F)


def sf_pt(F, p):
    return tuple((F @ np.r_[p, 1.0])[:3])


# ------------------------------------------------------------------ servo seats (servo frame, then placed)
# print orientation: layer normal (link frame axis) per printed part; the side that goes UP is chosen by print_up() (the face
# with the most area at the bottom goes on the bed). Clamps get the leader's 0.5 mm ROOF play on the side that is up in print.
LAYER = {'shoulder_hub': 'y', 'shoulder_frame': 'x', 'gear40_shoulder': 'y', 'hub_ring_shoulder': 'y', 'pinion_shoulder': 'S1',
         'pinion_roll': 'S2', 'roll_sector': 'x', 'roll_pin_a': 'x', 'roll_pin_b': 'x', 'upper_arm': 'x',
         'pinion_elbow': 'S3', 'forearm': 'y', 'forearm_cheek': 'y', 'elbow_washer': 'y', 'gear40_elbow': 'y', 'gear_washer_shoulder': 'y', 'gear_washer_elbow': 'y', 'wrist_block': 'y', 'wrist_fork': 'x',
         'hand': 'x', 'front_cover': 'x', 'crank_a': 'x', 'crank_b': 'x', 'rocker_a': 'x', 'rocker_b': 'x',
         'finger_a': 'x', 'finger_b': 'x', 'finray_a': 'x', 'finray_b': 'x', 'camera_cradle': 'y'}
UP = {}                                      # part -> up vector (link frame), filled by build()


def roof_side(F, part):
    """servo-frame side ('+y', '-z', ...) that is up when `part` prints, or None (slide axis vertical / unknown)"""
    if part not in UP: return None
    v = np.linalg.inv(F[:3, :3]) @ np.asarray(UP[part], float)
    if abs(v[0]) > 0.7: return None
    i = 1 if abs(v[1]) >= abs(v[2]) else 2
    return ('+' if v[i] > 0 else '-') + 'xyz'[i]


def clamp(F, roof=None, part=None, cb=20.0):
    """Leader clamp on the servo's rear end: (solid, cut) in the link frame. cb = case-screw head hole length."""
    if part is not None: roof = roof_side(F, part)
    s = box(CL['x'][0], CL['x'][1], -CL['y'], CL['y'], -CL['z'], CL['z'])
    c = union([LD.clamp_pocket(roof), clamp_screws(cb), LD.plug_room()])
    return xf(s, F), xf(c, F)


def clamp_screws(cb=20.0):
    """LD.clamp_screws with head holes cb long (leader: 20). The shoulder frame (roll servo) and the upper arm (elbow
    servo) use 26: their wall round the clamp is thicker, and 20 left a 1.5..3.8 mm skin over the head (check_access.py,
    2026-12-18). Only there: 26 everywhere cut into the forearm's loaded wall (crash SF 4.6 -> 2.6)."""
    S = LD.SO100; cut = []
    for (x, y) in S['horn']:
        cut.append(case_screw((x, y, LD.RIM + S['wall']), (0, 0, -1), None, cb=cb))
    for (x, y) in S['idler']:
        cut.append(case_screw((x, y, -LD.RIM - S['cz_idler'] - S['wall']), (0, 0, 1), None, cb=cb))
    return union(cut)


def sleeve_output_cut(lip=2.0):
    """Full-length sleeve the servo slides into along +Z (socket end open), output end closed by a 2 mm lip with the
    disc hole and 2 x M2 case screws (output-face holes). Servo frame."""
    c = LD.CLAMP_PLAY
    sw = sweep(SERVO, +1, -RIM - 0.1, RIM + 30.0, c=c, cz=0.0)
    cut = [sw, cyl(12.0, -40.0, -RIM, hole=True), box(-35.0, -9.3, -7.4, 7.4, -17.4, -RIM)]   # + the raised pad on the output face (to z -17.0)
    for (x, y) in [(-29.0, 10.25), (-29.0, -10.25)]:
        cut.append(case_screw((x, y, -RIM - 0.1 - lip), (0, 0, 1), None, cb=30.0))
    return union(cut)


def prongs(F):
    """Fork prongs on a servo (output prong + idler prong on its boss): (solid, cut) in the link frame."""
    s = union([cyl(13.0, *PR_B), cyl(13.0, *PR_T), cyl(BOSS_R, IDL_F, PR_T[0] + 0.01)])
    c = union([LD.horn_cut(OUT_F, PT, LD.HORN_SCREW), LD.horn_cut(IDL_F, PT + LD.BOSS, LD.IDL_SCREW, side=+1)])
    return xf(s, F), xf(c, F)


# ------------------------------------------------------------------ gears, hubs (built along Z, then placed)
def _offset(cs, d):
    import manifold3d as m3
    return cs.offset(d, m3.JoinType.Round)


def pinion20(z_face, z_end):
    """20 T pinion screwed to an OUTPUT horn (servo frame: face at z_face = -OUT_F, teeth toward -Z to z_end):
    2 mm hub (r 10) on the disc, then the 12 mm teeth; 4 x M3 x 6 from the tooth side in counterbores."""
    g = _offset(involute_gear(20, GM), -GEAR_PLAY / 4)
    s = union([g.extrude(GW).translate((0, 0, z_end)), cyl(10.0, z_end + GW - 0.01, z_face)])
    return s - LD.horn_cut(OUT_F, z_face - z_end, LD.HORN_SCREW)


def keyed_bore(r, play=0.15):
    c = CS.circle(r + play, 120)
    for k in range(KEY['n']):
        rib = CS.square((KEY['d'] - 0.2, KEY['w'] - 0.3)).translate((r + play - (KEY['d'] - 0.2) + 0.01, -(KEY['w'] - 0.3) / 2))
        c = c - rib.rotate(360.0 * k / KEY['n'] + KEY['a0'])
    return c


def gear40(z0, z1, c0, c1, phase=4.5):
    """40 T on the keyed hub: teeth z0..z1, collar (r COLLAR_R) out to c1 (touches an inner race); teeth turned by `phase`
    (mesh timing), key ribs stay on the hub's grooves. The c0 side has NO collar: it is the separate gear_washer (keyed,
    c0..z0), so the gear prints teeth face down with no support (with both collars the toothed ring hung 1 mm over the
    bed: 1262 mm2 of support under the teeth; check_print.py, 2026-12-18)."""
    g = _offset(involute_gear(40, GM), -GEAR_PLAY / 4).rotate(phase)
    # 2026-12-23 (user: the gear would not drop into the slot): washer + teeth + collar filled the gap between the two
    # bearing faces EXACTLY (15.0 in 15.0); the collar is now STACK_PLAY shorter, so the stack drops in with room
    c1 = c1 - STACK_PLAY * (1 if c1 > z1 else -1)
    s = union([g.extrude(z1 - z0).translate((0, 0, z0)), cyl(COLLAR_R, min(z1 - 0.01, c1), max(z1 - 0.01, c1))])
    return s - keyed_bore(HUB_R).extrude(400).translate((0, 0, -200))


def gear_washer(c0, z0):
    """the 40 T gear's collar on its c0 side as a separate keyed washer (c0..z0): spacer between the gear and an inner race"""
    return cyl(COLLAR_R, c0, z0) - keyed_bore(HUB_R).extrude(400).translate((0, 0, -200))


def hub_grooves(k0, k1):
    g = []
    for k in range(KEY['n']):
        g.append(xf(box(HUB_R - KEY['d'], HUB_R + 1, -KEY['w'] / 2, KEY['w'] / 2, k0, k1), Rz(360.0 * k / KEY['n'] + KEY['a0'])))
    return union(g)


def _ipts(n=3, a0=0.0):
    return [(INS_R * math.cos(math.radians(a0 + 360.0 / n * k)), INS_R * math.sin(math.radians(a0 + 360.0 / n * k))) for k in range(n)]


def hub_inserts(z_end, d, n=3, a0=0.0):
    """M3 kit inserts in a hub end face at z_end, going in along d (+1 / -1 in z)."""
    return union([insert_cut((x, y, z_end), (0, 0, d), 'M3', length=5.5) for x, y in _ipts(n, a0)])


def ring_screws(z_seat, d, n=3, a0=0.0):
    """M3 x 6 through a ring / cheek: head seat at z_seat, going along d."""
    return union([screw_cut((x, y, z_seat), (0, 0, d), 'M3', 6.0, cb=30.0) for x, y in _ipts(n, a0)])


def seat(z0, z1, lip):
    """6808 seat z0..z1 + a lip beyond z1 (lip=+1) or z0 (lip=-1): stops the outer race."""
    c = [cyl(SEAT_R, z0, z1, hole=True)]
    c.append(cyl(LIP_R, z1 - 0.01, z1 + 40) if lip > 0 else cyl(LIP_R, z0 - 40, z0 + 0.01))
    return union(c)


def bearing(z0):
    return ring(20.0, 26.0, z0, z0 + BRG_W)


def onY(x=0.0, z=0.0):
    """frame mapping a part built along +Z onto the +Y axis through (x, z)"""
    return T(x, 0, z) @ basis((1, 0, 0), (0, 0, -1), (0, 1, 0))


def onX(y=0.0, z=0.0):
    """frame mapping a part built along +Z onto the +X axis through (y, z)"""
    return T(0, y, z) @ basis((0, 0, -1), (0, 1, 0), (1, 0, 0))


# ================================================================== the arm (left, sy = +1), link frames in mm
EPL = ((-16.0, -8.0), (7.7, 15.7))          # elbow plates incl. their 1 mm lips (outer sides)
ECH = ((-23.0, -17.0), (16.7, 22.7))        # forearm cheeks
PARTS = {}                                   # (link, name) -> dict(solid, kind 'print' | 'part' | 'servo', note, qty)
FASTENERS = []


def clean(s, vmin=1.0):
    """drop zero-volume slivers left by boolean cuts"""
    c = [p for p in s.decompose() if p.volume() > vmin]
    return union(c) if len(c) > 1 else (c[0] if c else s)


KG = {'bearing': 0.030, 'rail': 0.043, 'block': 0.016, 'camera': 0.015}           # bought parts (6808-2RS, MGN9 120 mm, MGN9C)


def add(link, name, solid, kind='print', note='', qty=1):
    kg = next((v for k, v in KG.items() if name.startswith(k)), 0.0) if kind == 'part' else 0.0
    PARTS[(link, name)] = dict(solid=clean(solid) if kind == 'print' else solid, kind=kind, note=note, qty=qty, kg=kg)


def fast(kind, size, length, qty, note):
    FASTENERS.append(dict(kind=kind, size=size, length=length, qty=qty, note=note))


def frames():
    """servo frames (mm) in their link frames"""
    return dict(
        S1=('torso', SF((0, -1, 0), (0, 0, -1), (SHX, GY[0] - 2.0 - OUT_F, SHZ - GEAR_C))),     # output face at |y| 56
        S2=('shoulder', SF((1, 0, 0), (0, 0, 1), (XS2, ROLL[1], ROLL[2] + GEAR_C))),            # 45 mm above the roll axis
        S3=('upper_arm', SF((0, 1, 0), (-1, 0, 0), (0, EG[1] + 2.0 + OUT_F, -EZ + GEAR_C))),
        S4=('forearm', SF((0, 0, 1), (1, 0, 0), (0, 0, -FR + OUT_F))),
        S5=('forearm_lower', SF((0, 1, 0), (0, 0, 1), (0, 0, WRZ))),
        S6=('wrist', SF((1, 0, 0), (0, 1, 0), (0, 0, -PP))),
        S7=('hand', SF((-1, 0, 0), (0, -1, 0), (-33.0, -13.0, -GZ))),     # gripper crank_b: 13 mm off centre, back by XO
    )


def print_up(name, solid, F):
    """up vector (link frame) for printing: along the part's LAYER axis, the sign whose bed face has more area"""
    ax = LAYER.get(name)
    if ax is None: return None
    if ax.startswith('S'):
        a = F[ax][1][:3, 2]                  # along the servo shaft
    else:
        a = np.eye(3)['xyz'.index(ax)]
    best = None
    for sgn in (1.0, -1.0):
        u = sgn * a
        Zc = np.cross(u, [1, 0, 0] if abs(u[0]) < 0.9 else [0, 1, 0]); Zc /= np.linalg.norm(Zc)
        Rm = np.eye(4); Rm[:3, :3] = np.stack([Zc, np.cross(u, Zc), u])     # rows: new x, y, z (= u)
        s = xf(solid, Rm); z0 = s.bounding_box()[2]
        area = s.slice(z0 + 0.15).area()
        if best is None or area > best[0] + 1e-6: best = (area, tuple(u))
    return best[1]


def build(roofs=True):
    """Build the arm. With roofs, a first pass picks each part's print orientation, the second cuts the clamp roofs."""
    if roofs:
        UP.clear(); build(roofs=False)
        F0 = frames()
        for (ln, nm), d in PARTS.items():
            if d['kind'] == 'print':
                u = print_up(nm, d['solid'], F0)
                if u is not None: UP[nm] = u
    PARTS.clear(); FASTENERS.clear()
    F = frames()
    for k, (ln, Fm) in F.items():
        add(ln, k, sv(Fm), 'servo')
    torso_parts(F); shoulder(F); upper_arm(F); forearm(F); forearm_lower(F); wrist(F); hand(F)
    import cables                             # SO-100 style cable clips, printed with the parts (cables.py: routes, lengths)
    for key, sols in cables.clips().items():
        PARTS[key]['solid'] = clean(PARTS[key]['solid'] + union(sols))
    return PARTS


# ------------------------------------------------------------------ torso side of the shoulder pitch
def torso_parts(F):
    S1 = F['S1'][1]
    add('torso', 'pinion_shoulder', xf(xf(pinion20(-OUT_F, -OUT_F - 2.0 - GW), Rz(0.0)), S1), note='20 T m1.5 on the shoulder-pitch output horn, 4 x M3 x 6')
    fast('SHCS', 'M3', 6, 4, 'shoulder pinion to horn (servo kit screws)')
    for r0, r1 in RIBS:
        add('torso', f'bearing_6808_{int(r0)}', xf(bearing(r0), onY(SHX, SHZ)), 'part', '6808-2RS 40 x 52 x 7')
    fast('selftap', 'M2', 6, 2, 'shoulder-pitch servo to the shoulder block (output-face lip)')


def shoulder_seat_cut():
    """cut for the torso shoulder block (torso frame): sleeve open toward the torso centre, output lip with 2 x M2."""
    # v25 (2026-12-22): 1.2 mm lip under the 2 screw heads (was 2): the heads then end at the output face plane, clear
    # of the servo board standing 0.1 mm behind it on the side wall. These are the case's own through-screw holes, so
    # the M2 x 6 going 0.8 mm deeper is fine.
    return xf(sleeve_output_cut(lip=1.2), F_S1())


def F_S1():
    return frames()['S1'][1]


# ------------------------------------------------------------------ shoulder (pitch hub + roll frame)
def sector_cs(phase=None):
    """40 T roll sector outline in the gear build frame (build x = link -z, build y = link y, see onX): teeth only where the
    pinion meshes over the roll range -ROLL_IN..100 (+- RSEC_W). Angle b from link +z toward link -y: the pinion meets b = -roll."""
    ph = RSEC_PHASE if phase is None else phase
    g = _offset(involute_gear(40, GM), -GEAR_PLAY / 4).rotate(ph)
    pts = [(0.0, 0.0)] + [(-40.0 * math.cos(math.radians(b)), -40.0 * math.sin(math.radians(b)))
                          for b in np.linspace(-100.0 - RSEC_W, ROLL_IN + RSEC_W, 30)]
    return g ^ CS([pts])


def fan_cs(r):
    """the sector's fan outline (same angles as its teeth) at radius r, gear build frame"""
    return CS([[(0.0, 0.0)] + [(-r * math.cos(math.radians(b)), -r * math.sin(math.radians(b)))
                               for b in np.linspace(-100.0 - RSEC_W, ROLL_IN + RSEC_W, 30)]])


def _secpt(b):
    """(y, z) of a sector screw at angle b, upper arm frame"""
    return -SEC_SR * math.sin(math.radians(b)), SEC_SR * math.cos(math.radians(b))


def roll_sector():
    """separate 40 T roll sector (PETG, user 2026-12-17: gears PETG, the rest PLA+): teeth x RSEC, a web on to the core flange,
    seated on the core from above (148 deg fan), held by 3 x M3 x 6 (servo-box screws) from the flange side into inserts in
    the sector's web (was 3 x M3 x 16 from the teeth side). Upper arm frame."""
    teeth = xf(sector_cs().extrude(RSEC[1] - RSEC[0]), onX(0, 0) @ T(0, 0, RSEC[0]))
    web = xf(fan_cs(28.0).extrude(SECF[0] - RSEC[0]), onX(0, 0) @ T(0, 0, RSEC[0]))
    c0 = RPL[0][1]
    bore = union([xcyl(COLLAR_R + 0.25, RSEC[0] - 1.0, c0 + 8.0), xcyl(18.25, c0 + 7.9, SECF[0] + 1.0)])
    sc = union([insert_cut((SECF[0], *_secpt(b)), (-1, 0, 0), 'M3', length=5.7) for b in SEC_SCREWS])
    return union([teeth, web]) - bore - sc


def mesh_phase():
    """sector phase with the least overlap against the roll pinion at roll 0 (teeth in each other's gaps)"""
    F = frames(); S2u = T(*[-v for v in ROLL]) @ F['S2'][1]
    pin = xf(pinion20(-OUT_F, -OUT_F - 2.0 - GW), S2u)
    best = None
    for ph in np.arange(0.0, 9.0, 0.25):
        sec = xf(sector_cs(ph).extrude(RSEC[1] - RSEC[0]), onX(0, 0) @ T(0, 0, RSEC[0]))
        v = (sec ^ pin).volume()
        if best is None or v < best[0] - 1e-9: best = (v, ph)
    return best


def shoulder(F):
    S2 = F['S2'][1]
    o = SHY                                   # torso |y| -> shoulder y: y = t - SHY
    r_in, r_out = (RIBS[0][0] - o, RIBS[0][1] - o), (RIBS[1][0] - o, RIBS[1][1] - o)    # (-31, -24), (-9, -2)
    g0, g1 = GY[0] - o, GY[1] - o                                                       # (-23, -11)
    hub_end = r_in[0] + 0.3
    Ay, Az = ROLL[1], ROLL[2]
    # (1) pitch hub: hub + collar + flange (r 26, y 0..6, inside the torso side hole r 28), printed with the hub axis vertical
    hubz = union([cyl(HUB_R, hub_end, r_out[1] + 0.01), cyl(COLLAR_R, r_out[1], 0.01), cyl(26.0, 0.0, 6.0)])
    # grooves open at the hub's tip (2026-12-23, user: no way to assemble): the hub goes in from outside, tip first, through
    # the 40 T gear's and the washer's key ribs; grooves that stopped at the washer left a 6.7 mm round tip the ribs can't pass
    hubz = hubz - hub_grooves(hub_end - 1.0, r_out[0]) - hub_inserts(hub_end, +1, a0=0.0)
    hubz = hubz - union([insert_cut((22.0 * math.cos(math.radians(a)), 22.0 * math.sin(math.radians(a)), 6.0), (0, 0, -1), 'M3', length=5.5)
                         for a in (0, 60, 120, 180, 240, 300)])
    hub = xf(hubz, onY(0, 0)) - ycyl(HUB_RI, -40, 10.0)
    add('shoulder', 'shoulder_hub', hub, note='pitch hub (in the torso 6808s) + flange; the roll frame screws onto its flange (6 x M3 x 6)')
    # (2) roll frame: back plate (y 6..11, 2 mm off the torso side), 2 side plates with the roll 6808 seats, roof with the roll
    # servo clamp; printed with the roll axis vertical (round seats)
    cs, cc = clamp(S2, part='shoulder_frame', cb=26.0)
    zt = cs.bounding_box()[5]                                          # clamp top (servo rear end)
    X0, X1 = RPL[0][0], RPL[1][1]
    # lightened after the first FEA (crash SF 4.3, 0.2 mm): struts 5 mm (8 at the bearing rings), roof 6 mm, roof windows between
    # the back plate and the clamp. A window in the back plate under the flange dropped the crash SF to 2.0 (3.6 mm): kept solid
    back = rbox(X0, X1, 6.0, 11.0, Az - 31.0, zt, 3.0)
    roof = rbox(X0, X1, 6.0, Ay + 14.5, zt - 6.0, zt, 2.0)
    sides = []
    for (x0, x1) in RPL:
        xi = (x1 - 5.0, x1) if x0 < 0 else (x0, x0 + 5.0)          # strut on the inner side of the plate
        sides.append(xcyl(31.0, x0, x1, Ay, Az))
        sides.append(hull(xcyl(31.0, *xi, Ay, Az), bx(*xi, 6.0, 11.0, Az - 31.0, zt), bx(*xi, 6.0, Ay + 14.5, zt - 6.0, zt)))
    sides.append(bx(RPL[1][0], RPL[1][1], Ay - 6.0, Ay + 6.0, Az + 26.0, Az + 40.0))   # tab for the cable clip (outer plate)
    frame = union([back, roof, cs] + sides)
    frame = frame - union([rbox(xa, xb_, 13.0, Ay - 16.5, zt - 8.0, zt + 1.0, 2.0) for xa, xb_ in
                           ((RPL[0][1] + 2.0, XS2 - 20.0), (XS2 + 20.0, RPL[1][0] - 2.0))])     # roof windows
    cuts = [cc, sv(S2), xf(seat(RPL[0][0] + 1.0, RPL[0][1], -1), onX(Ay, Az)), xf(seat(RPL[1][0], RPL[1][1] - 1.0, +1), onX(Ay, Az)),
            bx(RSEC[0] - 1.0, RSEC[1] + 1.0, 5.0, 12.0, Az - 17.0, Az + 17.0),           # the sector passes the back plate here
            ycyl(HUB_RI, 0.0, 12.0),                                                       # cable: hub bore -> outside of the back plate
            bx(RPL[1][0] + 5.0, RPL[1][1] + 1.0, 5.0, 12.0, Az - 32.0, NOTCH_Z)]   # back plate corner outside the strut: the folded
                                                                                     # forearm passes it when the arm turns inward
    cuts.append(xcyl(5.0, RPL[1][0] - 2.0, RPL[1][1] + 1.0, ROLL_HOLE[0], ROLL_HOLE[1]))    # cables: roll servo + camera -> outer side (dia 10: a servo plug passes)
    cuts += [screw_cut((22.0 * math.cos(math.radians(a)), 9.0, -22.0 * math.sin(math.radians(a))), (0, -1, 0), 'M3', 6.0, cb=20.0)
             for a in (0, 60, 120, 180, 240, 300)]
    frame = frame - union(cuts)
    add('shoulder', 'shoulder_frame', frame, note='roll frame: 2 x 6808 for the upper arm + roll servo clamp; 6 x M3 x 6 into the hub flange')
    add('shoulder', 'pinion_roll', xf(pinion20(-OUT_F, -OUT_F - 2.0 - GW), S2), note='20 T m1.5 on the roll output horn, 4 x M3 x 6')
    for k, (x0, x1) in enumerate(RPL):
        b0 = x0 + 1.0 if k == 0 else x0
        add('shoulder', f'bearing_6808_roll{k}', xf(bearing(b0), onX(Ay, Az)), 'part', '6808-2RS')
    gz = xf(gear40(g0, g1, r_in[1], r_out[0]), onY(0, 0))
    add('shoulder', 'gear40_shoulder', gz, note='40 T m1.5, keyed on the hub')
    add('shoulder', 'gear_washer_shoulder', xf(gear_washer(r_in[1], g0), onY(0, 0)),
        note='1 mm keyed washer between the 40 T gear and the inner bearing (the gear\'s collar, split off: the gear prints with no support)')
    rz = cyl(COLLAR_R, r_in[0] - 3.0, r_in[0]) - cyl(HUB_RI, -100, 100, hole=True) - ring_screws(r_in[0] - 3.0, +1)
    add('shoulder', 'hub_ring_shoulder', xf(rz, onY(0, 0)), note='clamps the hub stack, 3 x M3 x 6 into inserts')
    fast('insert', 'M3', 5.7, 3, 'shoulder hub end'); fast('SHCS', 'M3', 6, 3, 'shoulder hub ring')
    fast('insert', 'M3', 5.7, 6, 'shoulder hub flange'); fast('SHCS', 'M3', 6, 6, 'roll frame to the hub flange')
    fast('SHCS', 'M3', 6, 4, 'roll pinion'); fast('selftap', 'M2', 6, 4, 'roll servo clamp')


def roll_pin(k):
    """pin through a roll bearing, screwed into the upper arm's core end (upper arm frame): flange outside the inner race"""
    if k == 0:
        f0, f1, h0, h1, d = RPL[0][0] - 2.0, RPL[0][0] + 1.0, RPL[0][0] + 1.0, RPL[0][1] - 0.3, +1
    else:
        f0, f1, h0, h1, d = RPL[1][1] - 1.0, RPL[1][1] + 2.0, RPL[1][0] + 0.3, RPL[1][1] - 1.0, -1
    z = union([cyl(COLLAR_R, f0, f1), cyl(HUB_R, h0, h1)]) - cyl(HUB_RI, -200, 200, hole=True)
    seat_z = f1 if d > 0 else f0
    z = z - union([screw_cut((x, y, seat_z), (0, 0, d), 'M3', 12.0, cb=30.0) for x, y in _ipts(3, 30.0)])
    return xf(z, onX(0, 0))


# ------------------------------------------------------------------ upper arm (core on the roll bearings, sector, elbow servo, elbow plates)
def upper_arm(F):
    S2u = T(*[-v for v in ROLL]) @ F['S2'][1]                  # roll servo seen from the upper arm (at roll 0)
    S3 = F['S3'][1]
    c0, c1 = RPL[0][1], RPL[1][0]                              # core ends = the inner faces of the bearings
    # core: full r 22 for 8 mm at each end (inserts, collar on the inner race), r 18 between (lighter; FEA v17a crash SF 3.5)
    corez = union([cyl(COLLAR_R, c0, c0 + 8.0), cyl(18.0, c0 + 7.99, c1 - 7.99), cyl(COLLAR_R, c1 - 8.0, c1)])
    corez = corez - cyl(HUB_RI, c0 - 1, c1 + 1, hole=True)
    core = xf(corez, onX(0, 0))
    # sector screws: M3 x 6 from the +x face of the 6 mm flange (head sunk 3 mm, 3 mm of flange under it, 3 mm into the
    # sector's insert); a 2.5 mm hex key reaches them along +x past the core (checked: clear for 80 mm)
    flange = xcyl(SECF[2], SECF[0], SECF[1]) - union([screw_cut((SECF[0] + 3.0, *_secpt(b)), (-1, 0, 0), 'M3', 6.0, cb=10.0)
                                                      for b in SEC_SCREWS])
    cs, cc = clamp(S3, part='upper_arm', cb=26.0)
    xb = (CL['x'][0], -18.7)                                   # spine x: clamp rear .. (as v16)
    spine = bx(*xb, EPL[0][0], 7.8, -54.5, -14.0) + bx(*xb, 7.8, 43.6, -54.5, -25.5)
    inner = bx(CL['x'][0], 12.0, EPL[0][0], EPL[0][1], -56.0, -14.0)       # inner side wall: core -> inner elbow plate
    plates = [hull(ycyl(30.0, y0, y1, 0, -EZ), bx(*xb, y0, y1, -56.0, -54.5)) for (y0, y1) in EPL]
    plates[0] = hull(ycyl(30.0, *EPL[0], 0, -EZ), bx(CL['x'][0], 12.0, *EPL[0], -56.0, -54.5))
    body = union([core, flange, cs, spine, inner] + plates)
    cuts = [cc, sv(S3), xf(seat(EPL[0][0], EPL[0][1], -1), onY(0, -EZ)), xf(seat(EPL[1][0], EPL[1][1], +1), onY(0, -EZ)),
            ycyl(LIP_R, -30, 30, 0, -EZ), xcyl(HUB_RI, c0 - 1, c1 + 1),
            bx(14.0, 20.0, -4.0, 4.0, -30.0, 0.0)]                         # cable: core bore -> down to the elbow servo
    # roll-pin inserts in the core ends: cut AFTER the union (cut in the core alone, the spine refilled one hole at the
    # c0 end with 12.6 mm3 of plastic from 2 mm deep: the insert would not go in; found by the insert check 2026-12-18)
    cuts += [xf(hub_inserts(c0, +1, a0=30.0), onX(0, 0)), xf(hub_inserts(c1, -1, a0=30.0), onX(0, 0))]
    # 2026-12-28 (user: "the 1/3 gear cannot fit properly ... at least 1 mm, maybe 1.5"; "keep the original and just make an
    # extra pocket for that gear only"): the printed sector stays; the core is cut back only on the sector's side, from 0.5 mm
    # past the bearing end (the collar on the inner race stays full) to the flange
    dr, dx, ha = SEC_POCKET
    xs = c0 + 8.0 + 0.1 - dx                                    # pocket step x (sector step at c0 + 7.9, so dx gap)
    keep = union([xcyl(COLLAR_R - dr, c0 + 0.5 - 0.01, xs + 0.01), xcyl(18.0 - dr, xs, SECF[0] + 0.01)])
    bc = -40.0
    wedge = CS([[(0.0, 0.0)] + [(-40.0 * math.cos(math.radians(b)), -40.0 * math.sin(math.radians(b)))
                                for b in np.linspace(bc - ha, bc + ha, 40)]])
    wedge = xf(wedge.extrude(SECF[0] - c0 - 0.5), onX(0, 0) @ T(0, 0, c0 + 0.5)) ^ xcyl(COLLAR_R + 0.5, c0 + 0.5, SECF[0])
    cuts.append(wedge - keep)
    body = body - union(cuts)
    add('upper_arm', 'upper_arm', body, note='core on the 2 roll bearings + sector flange + elbow-servo clamp + 2 elbow bearing plates')
    add('upper_arm', 'roll_sector', roll_sector(), note='40 T roll sector, PETG 100 %; 3 inserts, 3 x M3 x 6 from the core flange')
    fast('insert', 'M3', 5.7, 3, 'roll sector (from the flange side)'); fast('SHCS', 'M3', 6, 3, 'core flange to the roll sector')
    for k in (0, 1):
        add('upper_arm', f'roll_pin_{"ab"[k]}', roll_pin(k), note='pin through a roll 6808, 3 x M3 x 12 into the core end')
    fast('insert', 'M3', 5.7, 6, 'upper arm core ends'); fast('SHCS', 'M3', 12, 6, 'roll pins to the core')
    pin = xf(pinion20(-OUT_F, -OUT_F - 2.0 - GW), S3)
    add('upper_arm', 'pinion_elbow', pin, note='20 T m1.5 on the elbow output horn')
    for (y0, y1) in EPL:
        b0 = y1 - BRG_W if y0 < 0 else y0
        add('upper_arm', f'bearing_6808_{int(y0)}', xf(bearing(b0), onY(0, -EZ)), 'part', '6808-2RS')
    fast('SHCS', 'M3', 6, 4, 'elbow pinion'); fast('selftap', 'M2', 6, 4, 'elbow servo clamp')


def xf_frame(Fm, A):
    return A @ Fm


# ------------------------------------------------------------------ forearm (hub + cheeks, forearm-roll servo)
def forearm(F):
    S4 = F['S4'][1]
    hub_end = EPL[1][0] + BRG_W - 0.3                     # 14.4: 0.3 short of the outer race face
    hubz = union([cyl(HUB_R, ECH[0][1] - 0.01, hub_end), cyl(COLLAR_R, ECH[0][1] - 0.01, EPL[0][1] - BRG_W)])
    hubz = hubz - hub_grooves(EPL[0][1], hub_end + 1.0) - hub_inserts(hub_end, -1, a0=90.0)   # open at the tip (see the shoulder hub)
    hub = xf(hubz, onY(0, 0))
    cs, cc = clamp(S4, part='forearm')
    zc = (-FR + OUT_F - CL['z'], -FR + OUT_F + CL['z'])   # clamp z (-83.2, -47.4)
    xc = (-CL['x'][1], -CL['x'][0])                       # clamp x (18, 37.5)
    cheek = lambda y0, y1: union([hull(ycyl(24.0, y0, y1), bx(-14.0, 26.0, y0, y1, -82.0, -70.0)), bx(xc[0], xc[1], y0, y1, -82.0, zc[1])])
    cheek_in = cheek(*ECH[0])                              # front edge kept behind x 26 up high: full fold (-115) clears the elbow servo
    bottom = bx(xc[0], xc[1], ECH[0][0], ECH[1][0], zc[0], zc[1])
    bridge = bx(-24.0, -14.0, ECH[0][0], ECH[1][0], -46.0, -38.0)          # rear bar between the cheeks (under the gear)
    body = union([hub, cheek_in, bottom, cs, bridge])
    # outer cheek -> forearm: an insert in the rear bridge; in the clamp's +y wall (only 4 mm over the servo pocket) 2 x M3
    # pilot holes 2.5 x 3.5 deep (the M3 x 6 cuts its own thread, as the leader's jaw screws)
    ins = union([insert_cut((-19.0, ECH[1][0], -42.0), (0, -1, 0), 'M3', length=5.5)] +
                [ycyl(1.25, ECH[1][0] - 3.5, ECH[1][0] + 0.01, x, z) for x, z in ((24.0, -78.0), (31.0, -52.0))])
    body = body - union([cc, sv(S4), ycyl(HUB_RI, -40, 40), ins])
    add('forearm', 'forearm', body, note='hub (in the elbow bearings) + inner cheek + forearm-roll servo clamp (one print)')
    # cable work (2026-12-17): the cheek prints OUTER face up (cable clips on it), so its collar on the bearing's inner race is a
    # separate 2 mm washer (the cheek's inner face is then flat on the bed)
    oc = union([cheek(*ECH[1]), bx(-24.0, -14.0, *ECH[1], -46.0, -38.0)])
    scr = [xf(ring_screws(hub_end + 3.0, -1, a0=90.0), onY(0, 0))]
    scr += [screw_cut((x, ECH[1][0] + 3.0, z), (0, -1, 0), 'M3', 6.0, cb=20.0) for x, z in ((24.0, -78.0), (31.0, -52.0), (-19.0, -42.0))]
    oc = oc - union(scr) - ycyl(HUB_RI, -40, 40) - sv(S4)
    add('forearm', 'forearm_cheek', oc, note='outer cheek: screwed to the hub end (3 x M3) and the forearm (3 x M3); 2 cable clips outside')
    wsh = ycyl(COLLAR_R, EPL[1][1] - 1.0, ECH[1][0]) - ycyl(HUB_RI, -40, 40) - union(scr[:1])
    add('forearm', 'elbow_washer', wsh, note='2 mm washer on the outer bearing\'s inner race, under the outer cheek (the hub-end screws pass through)')
    gz = xf(gear40(EG[0], EG[1], EPL[0][1], EPL[1][0]), onY(0, 0))
    add('forearm', 'gear40_elbow', gz, note='40 T m1.5, keyed on the forearm hub')
    add('forearm', 'gear_washer_elbow', xf(gear_washer(EPL[0][1], EG[0]), onY(0, 0)),
        note='1 mm keyed washer between the 40 T gear and the inner elbow bearing (the gear\'s collar, split off)')
    fast('insert', 'M3', 5.7, 4, 'forearm hub end (3) + forearm rear bridge (1)'); fast('SHCS', 'M3', 6, 6, 'outer cheek')
    fast('selftap', 'M2', 6, 4, 'forearm-roll servo clamp')


# ------------------------------------------------------------------ forearm lower (roll output -> wrist-pitch servo)
def forearm_lower(F):
    S4l = T(0, 0, FR) @ F['S4'][1]                        # roll servo in this frame (origin on its output face)
    S5 = F['S5'][1]
    cs, cc = clamp(S5, part='wrist_block')
    plate = rbox(-CL['y'], CL['y'], -CL['z'], CL['z'], WRZ + 18.0, 0.0, 3.0)
    # horn screw head holes 12 deep: at 9 they stopped 1.5 mm short of the empty clamp (check_access.py, 2026-12-18)
    body = union([plate, cs]) - union([cc, xf(LD.horn_cut(OUT_F, 12.0, LD.HORN_SCREW), S4l), sv(S5)])
    add('forearm_lower', 'wrist_block', body, note='on the forearm-roll output horn (4 x M3 x 6, from inside the empty clamp) + wrist-pitch servo clamp')
    fast('SHCS', 'M3', 6, 4, 'wrist block to roll horn'); fast('selftap', 'M2', 6, 4, 'wrist-pitch servo clamp')


# ------------------------------------------------------------------ wrist (fork on the pitch servo, wrist-pan servo)
def wrist(F):
    S5 = SF((0, 1, 0), (0, 0, 1), (0, 0, 0))
    S6 = F['S6'][1]
    ps, pc = prongs(S5)
    WZ_ = (-26.0, -20.0)
    out_arm = hull(ycyl(13.0, *PR_B), bx(-10.0, 10.0, *PR_B, *WZ_))
    cs, cc = clamp(S6, part='wrist_fork')
    idl_arm = hull(ycyl(13.0, *PR_T), bx(-CL['z'], CL['z'], *PR_T, -50.0, -47.5))
    web = bx(-10.0, 10.0, PR_B[0], PR_T[1], *WZ_)
    body = union([ps, out_arm, idl_arm, web, cs]) - union([pc, cc, sv(S5), sv(S6)])
    add('wrist', 'wrist_fork', body, note='fork on the wrist-pitch servo + wrist-pan servo clamp')
    fast('SHCS', 'M3', 6, 8, 'wrist fork to pitch servo horns'); fast('selftap', 'M2', 6, 4, 'wrist-pan servo clamp')


# ------------------------------------------------------------------ hand + PARALLEL TWIN CLAW gripper (2026-12-17)
# User: "twin claw with the parallel links ... the best, strongest and most efficient mechanism" (only one MGN9 rail on hand).
# Each finger is a PARALLELOGRAM (crank + rocker of the same length on pivots GS apart, the finger = coupler): the finger
# translates on an arc and its faces stay parallel (the principle of the Robotiq 2F / OnRobot RG fingers). The two cranks
# carry 26 T m1 gear sectors that mesh, so the fingers move as mirror images: crank_b sits on the gripper servo's output
# horn, crank_a turns on a pin GP*2 = 26 mm away. No bought parts: every pin is an M3 x 25 in a heat-set insert, every pin is
# held on both sides (palm rear plate + front cover; finger fork plates). The servo axis is 13 mm off the hand centre so the
# fingers close on the centre line (TCP unchanged).
GP, GS, GL, ZP = 13.0, 16.0, 36.0, -GZ          # crank pivot |y| (= gear pitch radius), rocker offset, link length, pivot z
# v2 (user: "refer from good twin claw grippers used by state of the art robots" + the camera must see the fingers): like the
# Robotiq 2F-85 the linkage sits straight above the fingers, centred on the wrist (x 0): the gripper servo moved back (XO),
# and the jaws are long slim FIN RAY fingers (UMI-style, TPU) in a bright colour, which bend round the object
XO = -33.0                                      # gripper servo / linkage shift along x (the fingers end up centred at x 0)
XR, XC, XK, XF = (XO + 21.0, XO + 27.0), (XO + 27.5, XO + 34.5), (XO + 35.0, XO + 41.0), (XO + 41.5, XO + 45.5)
# 2026-12-28 (user: "reduce the play/gap on finger a and finger b, the gripper wobbles"; only the fingers reprinted): the
# finger's crank / rocker slots were 0.5 mm wider than the link on each side (1 mm slide); now FSG. Links / palm unchanged.
FSG = 0.2                                       # side gap between a crank / rocker and the finger's fork plates
GT = 26                                         # teeth of the (full) gear the sectors are cut from, module 1
PHC = math.degrees(math.asin((8.25 - GP) / GL))  # closed crank angle (outward +): crank tips 8.25 mm off the centre line
JAW_MAX = math.degrees(math.asin(math.sin(math.radians(PHC)) + JAW_STROKE / GL)) - PHC    # crank turn for the full stroke
PIN = 25.0                                      # every gripper pin / cover screw: M3 x 25, head on the front face
FIN = dict(base=12.0, L=40.0, W0=18.0, W1=3.0, wall=1.6, rib=1.2, pitch=6.5)   # Fin Ray finger (TPU): base block, fin length, widths
TZ_C = ZP - GL * math.cos(math.radians(PHC))    # finger pins' z when closed
ZB = TZ_C - 11.0                                # bottom of the rigid finger = top of the Fin Ray
TCP_Z = ZB - FIN['base'] - FIN['L'] + 15.0      # 15 mm above the fingertips (was GZ + 42 below the servo axis)


def grip_joints():
    """gripper joints (left arm, mm / deg): (child, parent, origin at q = 0 in the parent frame, sign of the turn about x).
    One value q (deg, 0 = closed .. JAW_MAX = open) drives all six: pose = parent @ origin @ Rx(sign * q)."""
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


def yz(cs, x0, x1):
    """2D outline in the hand's (y, z) plane, extruded along x from x0 to x1"""
    return xf(cs.extrude(x1 - x0), basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (x0, 0, 0)))


def circ(r, y, z):
    return CS.circle(r, max(32, int(r * 8))).translate((y, z))


def sector(s):
    """gear sector of crank s (2D, hand y-z plane, at its pivot): teeth only where the other sector meshes over 0..JAW_MAX
    (+- 12 deg). Mesh at angle 180 (crank a) / 0 (crank b); a turns +q (CCW in y-z), b turns -q."""
    g = _offset(involute_gear(GT, 1.0), -0.1)
    if s < 0: g = g.rotate(180.0 / GT)            # b: a gap where a has a tooth
    a0, a1 = (180.0 - JAW_MAX - 12.0, 192.0) if s > 0 else (-12.0, JAW_MAX + 12.0)
    pts = [(0.0, 0.0)] + [(20 * math.cos(math.radians(a)), 20 * math.sin(math.radians(a))) for a in np.linspace(a0, a1, 24)]
    return (g ^ CS([pts])).translate((s * GP, ZP))


def tip(s, q=0.0, rocker=False):
    """(y, z) of a crank / rocker tip, hand frame, at q"""
    ph = math.radians(PHC + q)
    return (s * (GP + (GS if rocker else 0.0) + GL * math.sin(ph)), ZP - GL * math.cos(ph))


def finray(s, screws):
    """Fin Ray finger (hand frame, closed, side s): a wedge (contact face at |y| 1, straight; back wall slanted to a 3 mm tip)
    with thin walls and cross ribs, so it wraps round the object when pressed; solid base with a slot for the tongue"""
    zb, zt = ZB, ZB - FIN['base'] - FIN['L']
    def poly(p):
        a = sum(p[i][0] * p[i - 1][1] - p[i - 1][0] * p[i][1] for i in range(len(p)))
        return CS([p if a < 0 else p[::-1]])
    out = poly([(s * 1.0, zb), (s * (1.0 + FIN['W0']), zb), (s * (1.0 + FIN['W1']), zt), (s * 1.0, zt)])
    zc = zb - FIN['base']
    cav = _offset(out, -FIN['wall']) ^ CS.square((60.0, zc - zt)).translate((-30.0, zt))
    ribs = [CS.square((60.0, FIN['rib'])).translate((-30.0, z)) for z in np.arange(zc - FIN['pitch'], zt + 4.0, -FIN['pitch'])]
    f2 = out - (cav - union2(ribs))
    f = yz(f2, XR[0] + 1.0, XF[1] - 1.0)
    f = f - bx(-3.2, 3.2, *sorted((s * 2.8, s * 17.2)), zb - 10.2, zb + 0.1)
    # M3 x 6 (servo-box screws, user 2026-12-17; was M3 x 12): head sunk to 2.3 mm of TPU in front of the tongue slot, 3.5 mm
    # into the tongue's insert. Snug only: TPU under the head
    f = f - union([screw_cut((5.5, y, z), (-1, 0, 0), 'M3', 6.0, cb=XF[1]) for y, z in screws])
    return f


# ------------------------------------------------------------------ wrist camera (2026-12-17)
# User: the "HD USB Camera" (normal lens ~87 deg H, calibrated in train_pipeline/follower) on its 32 x 32 board, 4 x M2 on
# 28 x 28; above the fingers, looking down along them (like the UMI / DROID wrist cameras). Fixed: it comes in front of the
# gripper's front cover (one printed piece with it), board 39 mm in front of the fingers' plane, tilted CAM_TILT toward
# them, image width across the jaws, the fingertips in the lower part of the picture.
CAM_PIV = (40.0, 0.0, -34.0)      # tilt pivot (axis along y), hand frame: above the cover top (cover screw heads end at -43.25), x 40: the tube clears the hand's idler prong arm (x <= 33.7, z >= -35)
CAM_P = 18.0                      # board front face this far in front of the pivot (along the optical axis)
CAM_TILT = 7.0                    # default tilt (URDF camera frame): 0 = looking straight down, + = toward the fingers
CAM_TILT_RANGE = (0.0, 15.0)      # useful + clear: < 0 the fingertips leave the picture; > 15 the cradle hits the hand's prong arm
# SCARA-arm lock (arm.py camera_parts, printed and used): a tube on the back of the cradle turns between two cheeks on the
# front cover; one M3 x 6 (servo-box screw, user 2026-12-17; was M3 x 10 into a nut) per side through the cheek into an M3 insert
# in the tube end; tightened, the cheeks
# clamp the tube ends (friction holds the tilt)
CHEEK = (20.6, 25.6)              # cheek |y| (tube ends at |y| 20.4: 0.2 mm each side, closed by the bolts)
CAM_SEAT = CHEEK[0] + 2.3         # lock screw head seat |y|: 2.3 mm of cheek under it, then 0.2 gap + 3.5 into the tube's insert
CAM_TUBE_R = 5.2


def cam_frame(tilt=None):
    """camera frame in the hand frame: x = optical axis, y = image width (hand y), z = 'up' on the board (image up)"""
    t = CAM_TILT if tilt is None else tilt
    return T(*CAM_PIV) @ Ry(90.0 + t) @ T(CAM_P, 0, 0)


def camera_board():
    """envelope of the 32 x 32 USB camera module, camera frame: board, M12 lens, parts + plug on the back"""
    return union([box(-1.6, 0.0, -16, 16, -16, 16), xf(cyl(8.0, 0.0, 16.0), basis((0, 0, -1), (0, 1, 0), (1, 0, 0))),
                  box(-7.8, -1.6, -11, 11, -11, 11)])


def camera_cradle():
    """cradle, camera frame: back plate behind the board, 4 standoffs on 28 x 28 (M2 x 8 self-tap from the front), side walls,
    open at the free end (away from the cover) for the plug; the pivot tube behind the plate with an M3 insert in each end
    (was a nut slot)"""
    xp = -CAM_P
    body = union([box(-12.0, -9.0, -18.0, 18.0, -18.0, 18.0)]
                  + [xf(cyl(2.8, -9.01, -1.6), T(0, sy * 14.0, sz * 14.0) @ Ry(90)) for sy in (-1, 1) for sz in (-1, 1)]
                  + [box(-12.0, -1.6, lo, hi, -18.0, 18.0) for lo, hi in ((17.0, 20.4), (-20.4, -17.0))]
                  + [xf(cyl(CAM_TUBE_R, -20.4, 20.4), T(xp, 0, 0) @ Rx(-90)), box(xp, -11.99, -20.4, 20.4, -3.0, 3.0)])
    # 2026-12-24 (user: "there shouldn't be a bridge link on one side cause the plug socket is there for data cable", as on the
    # SCARA cradle 2026-12-14): the plug cut sat in front of the back plate (x -8.5..-1.6), where there was nothing to cut, so the
    # back plate stayed a closed frame. Now the window runs out through the free end (+z, away from the cover): inverted U.
    cut = [box(-13.0, -8.0, -11.0, 11.0, -11.0, 11.0), box(-13.0, -1.6, -11.0, 11.0, 10.9, 19.0),
           xf(cyl(1.7, -21, 21, hole=True), T(xp, 0, 0) @ Rx(-90))]
    cut += [insert_cut((xp, sy * 20.4, 0.0), (0, -sy, 0), 'M3', length=5.7) for sy in (-1, 1)]   # M3 insert in each tube end
    cut += [xf(cyl(0.8, -13.0, -1.0, hole=True), T(0, sy * 14.0, sz * 14.0) @ Ry(90)) for sy in (-1, 1) for sz in (-1, 1)]
    return body - union(cut)


def camera_cheeks():
    """the two cheeks on the front cover's top (hand frame), with the lock screw holes (head sunk to CAM_SEAT)"""
    out = []
    for sy in (-1, 1):
        y0, y1 = sorted((sy * CHEEK[0], sy * CHEEK[1]))
        c = hull(ycyl(7.0, y0, y1, x=CAM_PIV[0], z=CAM_PIV[2]), bx(-4.0, XF[1], y0, y1, ZP + 18.99, ZP + 21.0))
        c = c - ycyl(1.7, y0 - 1, y1 + 1, x=CAM_PIV[0], z=CAM_PIV[2], hole=True)
        c = c - ycyl(3.1, *sorted((sy * CAM_SEAT, sy * (CHEEK[1] + 1.0))), x=CAM_PIV[0], z=CAM_PIV[2], hole=True)   # head sunk 2.7 mm
        out.append(c)
    return union(out)


def union2(cs):
    out = cs[0]
    for c in cs[1:]: out = out + c
    return out


def gripper(F):
    S7 = F['S7'][1]
    Wc = grip_frames(0.0)
    put = lambda ln, nm, sol, note: add(ln, nm, xf(sol, np.linalg.inv(Wc[ln])), note=note)
    xcut = lambda y, z, x0, x1, r=1.7: xcyl(r, x0, x1, y=y, z=z, hole=True)
    for s, k in ((1, 'a'), (-1, 'b')):
        gy, gz = s * GP, ZP
        ty, tz = tip(s)
        # crank: hub + arm to the tip pin + gear sector, in the crank layer
        arm2 = CS.batch_hull([circ(7.0, gy, gz), circ(5.5, ty, tz)]) + sector(s)
        if s < 0: arm2 = arm2 + circ(11.0, gy, gz)    # crank_b: core round the horn screws' counterbores (r 10.1)
        c = yz(arm2, *XC)
        if s < 0:      # crank_b: on the servo's output horn: disc + tube through the palm (r 11.5 in a 12.5 hole)
            c = c + xcyl(11.0, XO + OUT_F, XC[0] + 0.01, y=gy, z=gz)
            c = c - xf(LD.horn_cut(OUT_F, XC[1] - XO - OUT_F, LD.HORN_SCREW), S7)
        else:
            c = c - xcut(gy, gz, XC[0] - 1, XC[1] + 1)
        c = c - xcut(ty, tz, XC[0] - 1, XC[1] + 1)
        put('crank_' + k, 'crank_' + k, c, ('on the gripper servo horn (4 x M3 x 6)' if s < 0 else 'on an M3 x 25 pin') +
            ': crank + 26 T m1 gear sector, 100 % infill')
        # rocker (the parallel link)
        ry, rz = s * (GP + GS), ZP
        qy, qz = tip(s, rocker=True)
        r_ = yz(CS.batch_hull([circ(6.0, ry, rz), circ(6.0, qy, qz)]), *XK)
        r_ = r_ - xcut(ry, rz, XK[0] - 1, XK[1] + 1) - xcut(qy, qz, XK[0] - 1, XK[1] + 1)
        put('rocker_' + k, 'rocker_' + k, r_, 'parallel link, 2 x M3 x 25 pins')
        # finger: rigid fork block round both tip pins (slots for the crank / rocker over the whole stroke) + a tongue below
        # that carries the Fin Ray finger (2 x M3 x 6 along x into inserts in the tongue)
        yi, yo = ty - s * 7.0, qy + s * 7.0
        blk = bx(XR[0], XF[1], *sorted((yi, yo)), ZB, tz + 7.0)
        slots = []
        for q in np.linspace(0.0, JAW_MAX, 13):
            ph = math.radians(PHC + q); d = (-s * math.sin(ph), math.cos(ph))
            for (py, pz), lay, r in (((ty, tz), (XC[0] - FSG, XC[1] + FSG), 6.2), ((qy, qz), (XK[0] - FSG, XK[1] + FSG), 6.7)):
                slots.append(yz(CS.batch_hull([circ(r, py, pz), circ(r, py + 30 * d[0], pz + 30 * d[1])]), *lay))
        tongue = bx(-3.0, 3.0, *sorted((s * 3.0, s * 17.0)), ZB - 10.0, ZB + 0.01)
        fg = union([blk, tongue]) - union(slots)
        fg = fg - union([screw_cut((XF[1], y, tz), (-1, 0, 0), 'M3', PIN) for y in (ty, qy)])
        # 2026-12-24 (user: "there is not insert or anything? should i use nuts", then "the inserts is cleaner, 2 each"): the pin
        # inserts were melted in from INSIDE the slots; the rocker's (front, 7 mm slot) could not be reached with an iron. Now
        # both go in from the finger's BACK face (x -12 .. -6.3, flush): the M3 x 25 from the front ends 0.5 mm past the back,
        # through the whole insert. Checked: nothing comes behind the fingers over the stroke.
        fg = fg - union([insert_cut((XR[0], y, tz), (1, 0, 0), 'M3', length=5.7) for y in (ty, qy)])
        fs = [(s * 6.0, ZB - 5.0), (s * 14.0, ZB - 5.0)]
        fg = fg - union([insert_cut((3.0, y, z), (-1, 0, 0), 'M3', length=5.7) for y, z in fs])
        put('finger_' + k, 'finger_' + k, fg, 'parallel finger (coupler): 2 pins (inserts from the back face) + tongue for the Fin Ray finger (2 inserts)')
        put('finger_' + k, 'finray_' + k, finray(s, fs), 'Fin Ray finger, TPU (95A), bright colour; slides on the tongue, 2 x M3 x 6 (heads sunk)')
    # front cover: front plate over the pivots + top bar back to the palm (2 x M3 x 25) + boss round crank_a's pin
    yl = (-(GP + GS + 6.0), GP + GS + 6.0)
    cov = union([bx(*XF, *yl, ZP - 14.0, ZP + 19.0), bx(XR[1], XF[1], *yl, ZP + 13.0, ZP + 19.0),
                 xcyl(5.0, XK[0], XF[0] + 0.01, y=GP, z=ZP)])
    cov = cov - union([screw_cut((XF[1], y, z), (-1, 0, 0), 'M3', PIN) for y, z in
                       ((GP, ZP), (GP + GS, ZP), (-GP - GS, ZP), (22.0, ZP + 16.0), (-22.0, ZP + 16.0))])
    cov = cov - xcyl(11.0, XF[0] - 1, XF[1] + 1, y=-GP, z=ZP, hole=True)       # window over crank_b (horn screws, weight)
    cov = cov + camera_cheeks()
    add('hand', 'front_cover', cov, note='front plate for the pivot pins + top bar + the 2 cheeks of the wrist camera tilt')
    add('hand', 'camera_cradle', xf(camera_cradle(), cam_frame()), note='holds the 32 x 32 camera board; tilts on 2 x M3 x 6 into inserts in its tube ends')
    add('hand', 'camera_board', xf(camera_board(), cam_frame()), 'part', 'HD USB camera, 32 x 32 board, M12 lens (have)')
    fast('selftap', 'M2', 8, 4, 'wrist camera board onto the cradle standoffs')
    fast('SHCS', 'M3', 6, 2, 'wrist camera tilt lock (through the cheeks into the inserts in the cradle tube)')
    fast('insert', 'M3', 5.7, 2, 'wrist camera tilt lock (cradle tube ends)')
    fast('SHCS', 'M3', 25, 9, 'gripper pins (3 pivots, 4 finger pins) + front cover (2)')
    fast('insert', 'M3', 5.7, 13, 'gripper: palm 5 (3 pivots + 2 cover), fingers 4 (pins, from the back face) + 4 (Fin Ray tongues)')
    fast('SHCS', 'M3', 6, 4, 'Fin Ray fingers onto the finger tongues (heads sunk in the TPU)')
    fast('SHCS', 'M3', 6, 4, 'crank_b to the gripper servo horn')


def hand(F):
    S6 = SF((1, 0, 0), (0, 1, 0), (0, 0, 0))
    S7 = F['S7'][1]
    ps, pc = prongs(S6)
    WY, WZ_ = (-12.0, 0.0), (-35.0, -29.0)              # web clear of the wrist's pan-servo clamp at +55
    out_arm = hull(xcyl(13.0, *PR_B), bx(*PR_B, *WY, *WZ_))
    idl_arm = hull(xcyl(13.0, *PR_T), bx(*PR_T, *WY, *WZ_))
    web = bx(PR_B[0], PR_T[1], *WY, *WZ_)
    cs, cc = clamp(S7, part='hand')
    yc = -GP                                            # gripper servo axis (y): crank_b's pivot
    col = hull(bx(-CL['z'], CL['z'], -30.0, WY[1], *WZ_), bx(XO - CL['z'], XO + CL['z'], yc - 37.5, yc - 18.0, -47.6, -47.5))
    # palm: rear plate in front of the servo's output face (x 21..27; the servo slides in under it along -y), the 3 pivot
    # inserts + 2 cover inserts, a riser up to the web, a bridge back to the clamp
    palm = bx(*XR, yc - 37.5, GP + GS + 6.0, ZP - 14.0, ZP + 19.0)
    riser = bx(*XR, *WY, ZP + 18.0, WZ_[1])
    bridge = bx(XO + CL['z'] - 0.5, XR[0] + 0.01, yc - 37.5, yc - 18.0, ZP - 14.5, ZP + 14.5)
    bosses = union([xcyl(4.0, XR[1] - 0.01, XC[1], y=y, z=ZP) for y in (GP + GS, -GP - GS)])     # rocker pins: thrust bosses
    body = union([ps, out_arm, idl_arm, web, cs, col, palm, riser, bridge, bosses])
    body = body - union([pc, cc, sv(S6), sv(S7), xcyl(12.5, XR[0] - 1, XR[1] + 1, y=yc, z=ZP, hole=True)])
    body = body - union([insert_cut((XR[1], y, z), (-1, 0, 0), 'M3', length=5.7) for y, z in
                         ((GP, ZP), (22.0, ZP + 16.0), (-22.0, ZP + 16.0))])
    body = body - union([insert_cut((XC[1], y, ZP), (-1, 0, 0), 'M3', length=5.7) for y in (GP + GS, -GP - GS)])
    add('hand', 'hand', body, note='fork on the wrist-pan servo + gripper servo clamp + palm (pivot inserts)')
    fast('SHCS', 'M3', 6, 8, 'hand fork to pan servo horns'); fast('selftap', 'M2', 6, 4, 'gripper servo clamp')
    gripper(F)
    d = PARTS[('hand', 'front_cover')]; d['solid'] = clean(d['solid'] - union([col, riser]))   # cover's top bar clear of the hand's column


if __name__ == '__main__':
    import time
    t = time.time(); P = build()
    for (ln, nm), d in P.items():
        s = d['solid']; n = len(s.decompose())
        if d['kind'] != 'servo':
            print(f'{ln:14s} {nm:22s} {d["kind"]:6s} {s.volume() / 1000:7.1f} cm3  bodies {n}  bbox {[round(v) for v in s.bounding_box()]}')
    print(f'{time.time() - t:.1f} s')
