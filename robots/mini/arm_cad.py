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
Run: python arm_cad.py  (builds, prints part volumes / masses)."""
import os, sys, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
GEN = os.path.join(HERE, '..', '..', 'mobile_manipulator_description', 'generator')
sys.path.insert(0, GEN)
from lib import M, CS, box, cyl, ring, union, xf, T, Rx, Ry, Rz, basis
from hw import screw_cut, insert_cut, SPEC, mgn9_rail
from joint import SERVO, sweep, RIM, HORN_HOLES, case_screw, CTR_D
from arm import involute_gear, rack_cs
import leader as LD
from leader import CL, PR_B, PR_T, BOSS_R, OUT_F, IDL_F, PT

# ------------------------------------------------------------------ parameters (mm)
GM, GW = 1.5, 12.0                # gears: module, face width
GEAR_C = GM * (20 + 40) / 2       # 45
GEAR_PLAY = 0.20                  # flank thinning, total (follower pinion: zero backlash jammed once screwed tight)
HUB_R, HUB_RI = 19.95, 13.5       # hub in the 6808 inner race (dia 39.9, as the SCARA joints), bore dia 27 (cables)
COLLAR_R = 22.0                   # collars touch only the 6808 inner race (its OD ~44.5; outer race ID ~47.5)
KEY = dict(n=4, w=4.0, d=1.5)     # hub key grooves under the 40 T gear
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
RSEC_W = 14.0                               # sector teeth beyond the pinion's travel (deg)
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
         'pinion_roll': 'S2', 'roll_pin_a': 'x', 'roll_pin_b': 'x', 'upper_arm': 'x',
         'pinion_elbow': 'S3', 'forearm': 'y', 'forearm_cheek': 'y', 'gear40_elbow': 'y', 'wrist_block': 'y', 'wrist_fork': 'x',
         'hand': 'z', 'pinion_gripper': 'S7', 'carrier_a': 'x', 'carrier_b': 'x'}
UP = {}                                      # part -> up vector (link frame), filled by build()


def roof_side(F, part):
    """servo-frame side ('+y', '-z', ...) that is up when `part` prints, or None (slide axis vertical / unknown)"""
    if part not in UP: return None
    v = np.linalg.inv(F[:3, :3]) @ np.asarray(UP[part], float)
    if abs(v[0]) > 0.7: return None
    i = 1 if abs(v[1]) >= abs(v[2]) else 2
    return ('+' if v[i] > 0 else '-') + 'xyz'[i]


def clamp(F, roof=None, part=None):
    """Leader clamp on the servo's rear end: (solid, cut) in the link frame."""
    if part is not None: roof = roof_side(F, part)
    s = box(CL['x'][0], CL['x'][1], -CL['y'], CL['y'], -CL['z'], CL['z'])
    c = union([LD.clamp_pocket(roof), LD.clamp_screws(), LD.plug_room()])
    return xf(s, F), xf(c, F)


def sleeve_output_cut():
    """Full-length sleeve the servo slides into along +Z (socket end open), output end closed by a 2 mm lip with the
    disc hole and 2 x M2 case screws (output-face holes). Servo frame."""
    c = LD.CLAMP_PLAY
    sw = sweep(SERVO, +1, -RIM - 0.1, RIM + 30.0, c=c, cz=0.0)
    cut = [sw, cyl(12.0, -40.0, -RIM, hole=True), box(-35.0, -9.3, -7.4, 7.4, -17.4, -RIM)]   # + the raised pad on the output face (to z -17.0)
    for (x, y) in [(-29.0, 10.25), (-29.0, -10.25)]:
        cut.append(case_screw((x, y, -RIM - 0.1 - 2.0), (0, 0, 1), None, cb=30.0))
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
        c = c - rib.rotate(360.0 * k / KEY['n'] + 45.0)
    return c


def gear40(z0, z1, c0, c1, phase=4.5):
    """40 T on the keyed hub: teeth z0..z1, collars (r COLLAR_R) out to c0 / c1 (touch the inner races); teeth turned by
    `phase` (mesh timing), key ribs stay on the hub's grooves."""
    g = _offset(involute_gear(40, GM), -GEAR_PLAY / 4).rotate(phase)
    s = union([g.extrude(z1 - z0).translate((0, 0, z0)), cyl(COLLAR_R, c0, z0 + 0.01), cyl(COLLAR_R, z1 - 0.01, c1)])
    return s - keyed_bore(HUB_R).extrude(400).translate((0, 0, -200))


def hub_grooves(k0, k1):
    g = []
    for k in range(KEY['n']):
        g.append(xf(box(HUB_R - KEY['d'], HUB_R + 1, -KEY['w'] / 2, KEY['w'] / 2, k0, k1), Rz(360.0 * k / KEY['n'] + 45.0)))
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


KG = {'bearing': 0.030, 'rail': 0.043, 'block': 0.016}           # bought parts (6808-2RS, MGN9 120 mm, MGN9C)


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
        S7=('hand', SF((-1, 0, 0), (0, -1, 0), (0, 0, -GZ))),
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
    return xf(sleeve_output_cut(), F_S1())


def F_S1():
    return frames()['S1'][1]


# ------------------------------------------------------------------ shoulder (pitch hub + roll frame)
def sector_cs(phase=None):
    """40 T roll sector outline in the gear build frame (build x = link -z, build y = link y, see onX): teeth only where the
    pinion meshes over the roll range 0..100 (+- RSEC_W). Angle b from link +z toward link -y: the pinion meets b = -roll."""
    ph = RSEC_PHASE if phase is None else phase
    g = _offset(involute_gear(40, GM), -GEAR_PLAY / 4).rotate(ph)
    pts = [(0.0, 0.0)] + [(-40.0 * math.cos(math.radians(b)), -40.0 * math.sin(math.radians(b)))
                          for b in np.linspace(-100.0 - RSEC_W, RSEC_W, 24)]
    return g ^ CS([pts])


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
    hubz = hubz - hub_grooves(r_in[1], r_out[0]) - hub_inserts(hub_end, +1, a0=0.0)
    hubz = hubz - union([insert_cut((22.0 * math.cos(math.radians(a)), 22.0 * math.sin(math.radians(a)), 6.0), (0, 0, -1), 'M3', length=5.5)
                         for a in (0, 60, 120, 180, 240, 300)])
    hub = xf(hubz, onY(0, 0)) - ycyl(HUB_RI, -40, 10.0)
    add('shoulder', 'shoulder_hub', hub, note='pitch hub (in the torso 6808s) + flange; the roll frame screws onto its flange (6 x M3 x 6)')
    # (2) roll frame: back plate (y 6..11, 2 mm off the torso side), 2 side plates with the roll 6808 seats, roof with the roll
    # servo clamp; printed with the roll axis vertical (round seats)
    cs, cc = clamp(S2, part='shoulder_frame')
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
    frame = union([back, roof, cs] + sides)
    frame = frame - union([rbox(xa, xb_, 13.0, Ay - 16.5, zt - 8.0, zt + 1.0, 2.0) for xa, xb_ in
                           ((RPL[0][1] + 2.0, XS2 - 20.0), (XS2 + 20.0, RPL[1][0] - 2.0))])     # roof windows
    cuts = [cc, sv(S2), xf(seat(RPL[0][0] + 1.0, RPL[0][1], -1), onX(Ay, Az)), xf(seat(RPL[1][0], RPL[1][1] - 1.0, +1), onX(Ay, Az)),
            bx(RSEC[0] - 1.0, RSEC[1] + 1.0, 5.0, 12.0, Az - 17.0, Az + 17.0),           # the sector passes the back plate here
            ycyl(HUB_RI, 0.0, 12.0)]                                                       # cable: hub bore -> outside of the back plate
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
    corez = corez - cyl(HUB_RI, c0 - 1, c1 + 1, hole=True) - hub_inserts(c0, +1, a0=30.0) - hub_inserts(c1, -1, a0=30.0)
    core = xf(corez, onX(0, 0))
    sector = xf(sector_cs().extrude(RSEC[1] - RSEC[0]), onX(0, 0) @ T(0, 0, RSEC[0]))
    cs, cc = clamp(S3, part='upper_arm')
    xb = (CL['x'][0], -18.7)                                   # spine x: clamp rear .. (as v16)
    spine = bx(*xb, EPL[0][0], 7.8, -54.5, -14.0) + bx(*xb, 7.8, 43.6, -54.5, -25.5)
    inner = bx(CL['x'][0], 12.0, EPL[0][0], EPL[0][1], -56.0, -14.0)       # inner side wall: core -> inner elbow plate
    plates = [hull(ycyl(30.0, y0, y1, 0, -EZ), bx(*xb, y0, y1, -56.0, -54.5)) for (y0, y1) in EPL]
    plates[0] = hull(ycyl(30.0, *EPL[0], 0, -EZ), bx(CL['x'][0], 12.0, *EPL[0], -56.0, -54.5))
    body = union([core, sector, cs, spine, inner] + plates)
    cuts = [cc, sv(S3), xf(seat(EPL[0][0], EPL[0][1], -1), onY(0, -EZ)), xf(seat(EPL[1][0], EPL[1][1], +1), onY(0, -EZ)),
            ycyl(LIP_R, -30, 30, 0, -EZ), xcyl(HUB_RI, c0 - 1, c1 + 1),
            bx(14.0, 20.0, -4.0, 4.0, -30.0, 0.0)]                         # cable: core bore -> down to the elbow servo
    body = body - union(cuts)
    add('upper_arm', 'upper_arm', body, note='core on the 2 roll bearings + 40 T roll sector + elbow-servo clamp + 2 elbow bearing plates')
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
    hubz = hubz - hub_grooves(EPL[0][1], EPL[1][0]) - hub_inserts(hub_end, -1, a0=90.0)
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
    oc = union([cheek(*ECH[1]), bx(-24.0, -14.0, *ECH[1], -46.0, -38.0),
                ycyl(COLLAR_R, EPL[1][1] - 1.0, ECH[1][0] + 0.01)])
    scr = [xf(ring_screws(hub_end + 3.0, -1, a0=90.0), onY(0, 0))]
    scr += [screw_cut((x, ECH[1][0] + 3.0, z), (0, -1, 0), 'M3', 6.0, cb=20.0) for x, z in ((24.0, -78.0), (31.0, -52.0), (-19.0, -42.0))]
    oc = oc - union(scr) - ycyl(HUB_RI, -40, 40) - sv(S4)
    add('forearm', 'forearm_cheek', oc, note='outer cheek: screwed to the hub end (3 x M3) and the forearm (3 x M3)')
    gz = xf(gear40(EG[0], EG[1], EPL[0][1], EPL[1][0]), onY(0, 0))
    add('forearm', 'gear40_elbow', gz, note='40 T m1.5, keyed on the forearm hub')
    fast('insert', 'M3', 5.7, 4, 'forearm hub end (3) + forearm rear bridge (1)'); fast('SHCS', 'M3', 6, 6, 'outer cheek')
    fast('selftap', 'M2', 6, 4, 'forearm-roll servo clamp')


# ------------------------------------------------------------------ forearm lower (roll output -> wrist-pitch servo)
def forearm_lower(F):
    S4l = T(0, 0, FR) @ F['S4'][1]                        # roll servo in this frame (origin on its output face)
    S5 = F['S5'][1]
    cs, cc = clamp(S5, part='wrist_block')
    plate = rbox(-CL['y'], CL['y'], -CL['z'], CL['z'], WRZ + 18.0, 0.0, 3.0)
    body = union([plate, cs]) - union([cc, xf(LD.horn_cut(OUT_F, 9.0, LD.HORN_SCREW), S4l), sv(S5)])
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


# ------------------------------------------------------------------ hand (fork on the pan servo, gripper servo, rack + pinion jaws)
def hand(F):
    S6 = SF((1, 0, 0), (0, 1, 0), (0, 0, 0))
    S7 = F['S7'][1]
    ps, pc = prongs(S6)
    WY, WZ_ = (-12.0, 0.0), (-35.0, -29.0)              # web clear of the wrist's pan-servo clamp at +55
    out_arm = hull(xcyl(13.0, *PR_B), bx(*PR_B, *WY, *WZ_))
    idl_arm = hull(xcyl(13.0, *PR_T), bx(*PR_T, *WY, *WZ_))
    web = bx(PR_B[0], PR_T[1], *WY, *WZ_)
    cs, cc = clamp(S7, part='hand')
    col = hull(bx(-CL['z'], CL['z'], -30.0, WY[1], *WZ_), bx(-CL['z'], CL['z'], -37.5, -18.0, -47.6, -47.5))   # top corner in: -90 clears the wrist fork
    BP = dict(z=(RAIL_TOP, RAIL_TOP + 6.0), y=(-RAIL_L / 2, RAIL_L / 2))
    floor = bx(-CL['z'], CL['z'], *BP['y'], *BP['z'])
    leg = bx(-CL['z'], CL['z'], -37.5, -18.0, BP['z'][0], -76.0)
    body = union([ps, out_arm, idl_arm, web, cs, col, floor, leg]) - union([pc, cc, sv(S6), sv(S7)])
    rail, ys = mgn9_rail(RAIL_L)
    rail = xf(rail, T(0, 0, RAIL_TOP) @ Rx(180))
    body = body - union([insert_cut((0, y, RAIL_TOP), (0, 0, 1), 'M3', length=5.5) for y in ys])
    add('hand', 'hand', body, note='fork on the wrist-pan servo + gripper servo clamp + rail plate')
    add('hand', 'rail_mgn9_120', rail, 'part', 'MGN9 rail 120 mm (BOUGHT PART: to agree)')
    pin = pinion24(F['S7'][1])
    add('hand', 'pinion_gripper', pin, note='24 T m1 (follower design) on the gripper output horn')
    fast('SHCS', 'M3', 6, 8, 'hand fork to pan servo horns'); fast('selftap', 'M2', 6, 4, 'gripper servo clamp')
    fast('insert', 'M3', 5.7, len(ys), 'rail plate'); fast('SHCS', 'M3', 8, len(ys), 'MGN9 rail to the hand (head in the rail counterbore)')
    gripper(S7)


RAIL_L, RAIL_TOP = 120.0, -86.0                 # MGN9 rail under the hand's floor plate (base face up at z -86)
BLK = dict(L=28.9, W=20.0, H=10.0, hx=7.5, hy=5.0)  # MGN9C carriage (THK / HIWIN size table): 4 x M3 on 15 x 10
PIN_R = 12.0                                    # gripper pinion pitch radius (24 T m1)
UPR = (29.0, 33.0)                              # carrier uprights (x), in front of the pinion / racks (x 20.7..28.7)
RK = (20.7, 28.7)                               # rack face width = pinion width


def mgn9c_block():
    """MGN9C on an MGN9 rail whose base is z=0 (built upright; carriage top = mounting face at z 10)."""
    b = box(-10, 10, -BLK['L'] / 2, BLK['L'] / 2, 2.0, 10.0) - box(-4.9, 4.9, -20, 20, 1.9, 6.9)
    for x in (-BLK['hx'], BLK['hx']):
        for y in (-BLK['hy'], BLK['hy']):
            b = b - cyl(1.25, 6.9, 10.1, x, y)
    return b


def carrier(side):
    """Jaw carrier (hand frame, jaws closed): plate under its MGN9C, upright in front of the pinion, rack, finger.
    side +1: +y jaw on the TOP rack; -1: -y jaw on the BOTTOM rack. Returns (solid, block model)."""
    zf = RAIL_TOP - BLK['H']                    # block mounting face (-96)
    y0, y1 = sorted((side * 1.0, side * (1.0 + BLK['L'])))
    yc = (y0 + y1) / 2
    plate = rbox(-10.0, UPR[1], y0, y1, zf - 4.0, zf, 1.5)
    pit = -GZ + PIN_R if side > 0 else -GZ - PIN_R      # rack pitch line z (-50 / -74)
    rlen = 44.0                                         # rack reaches the far side of the pinion at full opening
    ry = (side * 1.0 - side * rlen, side * 1.0 + side * 8.0)
    rk = rack_cs(min(ry), max(ry)).extrude(RK[1] - RK[0])
    if side > 0:
        rk = xf(rk, basis((0, 1, 0), (0, 0, 1), (1, 0, 0), (RK[0], 0, pit)))
    else:
        rk = xf(rk, basis((0, 1, 0), (0, 0, -1), (-1, 0, 0), (RK[1], 0, pit)))
    top = pit + 8.25 if side > 0 else pit - 8.25         # rack body's far face
    up = rbox(UPR[0], UPR[1], y0, y1, zf - 4.0, top if side > 0 else pit - 1.0, 1.5)
    back = bx(RK[0], UPR[0] + 0.5, *sorted((side * 1.0, side * 9.0)), *sorted((pit + side * 1.25, top)))  # rack root -> upright
    finger = rbox(-8.0, 8.0, *sorted((side * 1.0, side * 9.0)), -122.0, zf - 3.0, 1.5)
    pad = bx(-6.0, 6.0, *sorted((side * 0.99, side * 2.6)), -120.0, -104.0)          # 1.5 mm rubber pad pocket
    s = union([plate, rk, up, back, finger]) - pad
    # M3 x 6: head seat 3 mm under the carriage face = 3 mm of thread in the MGN9C (its M3 holes are ~3 mm deep)
    s = s - union([screw_cut((x, yc + y, zf - 3.0), (0, 0, 1), 'M3', 6.0, cb=20.0) for x in (-BLK['hx'], BLK['hx'])
                   for y in (-BLK['hy'], BLK['hy'])])
    blk = xf(mgn9c_block(), T(0, yc, RAIL_TOP) @ Rx(180))
    return s, blk


def gripper(S7):
    for side, ln in ((1, 'finger_a'), (-1, 'finger_b')):
        s, blk = carrier(side)
        add(ln, 'carrier_' + ln[-1], s, note='jaw: plate on its MGN9C + upright + printed rack (m1) + finger with a pad pocket')
        add(ln, 'block_mgn9c', blk, 'part', 'MGN9C carriage (BOUGHT PART: to agree)')
    fast('SHCS', 'M3', 6, 8, 'carriers to MGN9C (4 each)')


def pinion24(S7):
    from arm import PIN_CLEAR
    g = involute_gear(24, 1.0).offset(-PIN_CLEAR).extrude(8.0).translate((0, 0, -OUT_F - 2.0 - 8.0))
    s = union([g, cyl(10.0, -OUT_F - 2.0 - 0.01, -OUT_F)]) - LD.horn_cut(OUT_F, 10.0, LD.HORN_SCREW)
    return xf(s, S7)


if __name__ == '__main__':
    import time
    t = time.time(); P = build()
    for (ln, nm), d in P.items():
        s = d['solid']; n = len(s.decompose())
        if d['kind'] != 'servo':
            print(f'{ln:14s} {nm:22s} {d["kind"]:6s} {s.volume() / 1000:7.1f} cm3  bodies {n}  bbox {[round(v) for v in s.bounding_box()]}')
    print(f'{time.time() - t:.1f} s')
