"""Cable routing for the mini arm (left arm, torso frame mm at the zero pose; the right arm is the mirror).

The servos are daisy-chained (one bus) with the stock 20 cm cables; the wrist camera's USB cable (~3 mm) runs beside them
from the hand to the torso. Every cable is a list of points, each pinned to one link (moves with it). Between two links the
cable crosses the joint:
  - ON the axis (shoulder pitch: through the hollow hub; elbow: over the centre of the outer cheek): no length change,
  - in a short LOOP beside the joint (roll, forearm roll, wrist pitch, wrist pan): length = axial + arc at the mean radius,
    taken at the worst angle of the joint range.
Clips = the SO-100 cable holder: a U on the part with two lips at the top (narrow opening, the cable is pressed in), then a
strip of tape over the top. Two cables fit (servo cable 5 x 2.6 flat + camera cable 3 round)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import math, numpy as np
import arm_cad as A

_UA = (A.SHX + A.ROLL[0], A.SHY + A.ROLL[1], A.SHZ + A.ROLL[2])
ORIGIN = {'torso': (0, 0, 0), 'shoulder': (A.SHX, A.SHY, A.SHZ), 'upper_arm': _UA, 'forearm': (_UA[0], _UA[1], _UA[2] - A.EZ),
          'forearm_lower': (_UA[0], _UA[1], _UA[2] - A.EZ - A.FR), 'wrist': (_UA[0], _UA[1], _UA[2] - A.EZ - A.FR + A.WRZ),
          'hand': (_UA[0], _UA[1], _UA[2] - A.EZ - A.FR + A.WRZ - A.PP)}

AXIS = {'shoulder': 1, 'upper_arm': 0, 'forearm': 1, 'forearm_lower': 2, 'wrist': 1, 'hand': 0}    # joint axis (x / y / z) of each child
PARENT = {'shoulder': 'torso', 'upper_arm': 'shoulder', 'forearm': 'upper_arm', 'forearm_lower': 'forearm', 'wrist': 'forearm_lower', 'hand': 'wrist'}
JOINT = {'shoulder': 'shoulder_pitch', 'upper_arm': 'shoulder_roll', 'forearm': 'elbow', 'forearm_lower': 'forearm_roll',
         'wrist': 'wrist_pitch', 'hand': 'wrist_pan'}
RANGE = {'shoulder_pitch': (-145, 25), 'shoulder_roll': (-5, 100), 'elbow': (-110, 0), 'forearm_roll': (-120, 120),
         'wrist_pitch': (-100, 100), 'wrist_pan': (-90, 55)}
CHORD = {'wrist_pitch', 'elbow'}   # the cable crosses over the prong face near the axis (straight span), not round it
CABLE_MM = 200.0          # stock servo cable, plug face to plug face
BEND = 1.08               # bends, tape, plugs seated at an angle: the run must be this much shorter than the cable


def socket(servo, k):
    """plug k (0 / 1, the two sockets side by side) of a servo: (point on the socket face, point 3.5 mm out = plug end),
    torso frame at the zero pose"""
    ln, Fm = A.frames()[servo]
    o = np.array(ORIGIN[ln], float)
    yk = (-4.8, 4.8)[k]
    return tuple(o + (Fm @ np.array([-14.25, yk, 17.7, 1]))[:3]), tuple(o + (Fm @ np.array([-14.25, yk, 21.2, 1]))[:3])


def START(servo, k):
    """route start at a servo socket: socket face, plug end"""
    ln = A.frames()[servo][0]
    return [(ln, p, None) for p in socket(servo, k)]


def END(servo, k):
    return START(servo, k)[::-1]


def P(link, *pts):
    return [(link, tuple(float(v) for v in p), None) for p in pts]


# clips: name -> (link, part it is printed on, surface point, outward normal, cable direction); the cable runs 3 mm over the surface
CLIPS = {
    'roll_side': ('shoulder', 'shoulder_frame', (92.0, 123.0, 133.0), (1, 0, 0), (0, 0, -1)),   # tab on the outer roll plate, above the pin
    'elbow_axis': ('forearm', 'forearm_cheek', (60.0, 145.7, -8.0), (0, 1, 0), (0.45, 0, -0.9)),   # just under the open hub bore
    'forearm_cheek_low': ('forearm', 'forearm_cheek', (62.0, 145.7, -58.0), (0, 1, 0), (0.71, 0, 0.71)),
    'wrist_block': ('forearm_lower', 'wrist_block', (60.0, 140.9, -80.0), (0, 1, 0), (0, 0, -1)),
    'wrist_prong': ('wrist', 'wrist_fork', (60.0, 156.7, -129.0), (0, 1, 0), (1, 0, 0)),    # 14 mm under the axis: clear of the horn screws
    'hand_palm': ('hand', 'hand', (66.0, 105, -206.0), (0, 0, 1), (-1, 0, 0)),
}


def CL(name):
    ln, part, s, n, d = CLIPS[name]
    return [(ln, tuple(np.add(s, np.multiply(n, 3.0))), name)]


ROUTES = {
    # shoulder servo (torso) -> roll servo: up inside the torso, through the hollow shoulder hub (on the axis), out of the
    # back plate's hole into the roll frame and up to the roll servo's sockets (on top of the frame)
    'S1-S2': START('S1', 0) + P('torso', (64.8, 12, 81), (62, 12, 106), (60, 40, 140), (60, 50, 140))
             + P('shoulder', (60, 50, 140), (60, 84, 139), (60, 96, 140), (66, 104, 150), (77, 108, 155), (79, 118, 160))
             + END('S2', 0),
    # roll servo -> elbow servo: out of the socket gap through a hole in the frame's outer strut, down the outer side plate to a
    # clip, past the roll pin's end (on the roll axis: no loop needed), down the outside of the upper arm round to the elbow servo
    'S2-S3': START('S2', 1) + P('shoulder', (88, 124.5, 157), (98, 124, 144)) + CL('roll_side')
             + P('shoulder', (99, 123, 102)) + P('upper_arm', (99, 123, 98), (99, 152, 68), (72, 172, 64), (50, 172, 65))
             + END('S3', 0),
    # elbow servo -> forearm-roll servo: down over the elbow axis (the outer cheek's open hub end) to a clip just under it,
    # down the cheek, round its front edge into the gap over the roll servo
    'S3-S4': START('S3', 1) + P('upper_arm', (45.8, 174, 54), (52, 167, 35)) + CL('elbow_axis')
             + P('forearm', (70, 148.7, -26), (90, 148.7, -26), (92, 132, -25), (80, 127.8, -27)) + END('S4', 0),
    # forearm-roll servo -> wrist-pitch servo: out of the gap, round the cheek, clip low on the cheek, loop round the roll
    # servo to a clip on the wrist block, into the pitch servo's socket gap from above
    'S4-S5': START('S4', 1) + P('forearm', (80, 118.2, -27), (92, 118.2, -24), (92, 148.7, -30)) + CL('forearm_cheek_low')
             + CL('wrist_block') + P('forearm_lower', (55.2, 146, -92)) + END('S5', 1),
    # wrist-pitch servo -> wrist-pan servo: out of the TOP of the gap (the fork never sweeps there), over the prong's outer
    # face to a clip just under the axis, down the prong into the pan servo's socket gap from above
    'S5-S6': START('S5', 0) + P('forearm_lower', (66, 146, -96), (66, 146, -91)) + P('wrist', (52, 159.7, -129)) + CL('wrist_prong')
             + P('wrist', (68, 159.7, -131), (76, 159.7, -150), (81, 159, -153), (82, 147, -160), (83, 137.2, -168)) + END('S6', 0),
    # wrist-pan servo -> gripper servo: down the socket gap and under the servo (inside the hand's fork), loop to a clip on
    # the palm, over the palm to the gripper servo's socket at the back of the hand
    'S6-S7': START('S6', 1) + P('wrist', (83, 135, -187), (82, 119, -193)) + CL('hand_palm')
             + P('hand', (41, 99, -202.5), (35, 99, -206.5), (29, 99, -209.5), (17, 97, -216.5), (2, 95.8, -226), (2, 95.8, -234.2)) + END('S7', 0),
    # wrist camera USB cable (~3 mm): out of the cradle's free end, up over the pivot tube beside the hand's prong, under the
    # wrist-pan servo, then with the servo cables to the torso (through the socket gaps beside the plugs, the shoulder hub) and
    # down inside the torso, between the 2 servo boards' back edges and the back wall, onto the USB hub's top (2026-12-18)
    'camera': P('hand', (112.5, 123, -224), (119.5, 123, -223), (121, 115, -212), (118, 107, -199), (96, 107, -199), (88, 109, -197))
              + P('wrist', (83, 113, -191), (83, 135, -187), (83, 145, -178), (83, 147, -162), (81, 159, -153), (76, 159.7, -150), (68, 159.7, -131))
              + CL('wrist_prong') + P('wrist', (52, 159.7, -129)) + P('forearm_lower', (61, 146.5, -92)) + CL('wrist_block')
              + CL('forearm_cheek_low') + P('forearm', (92, 148.7, -30), (90, 148.7, -27), (70, 148.7, -27)) + CL('elbow_axis')
              + P('upper_arm', (52, 167, 35), (45.8, 177, 54), (45.8, 177, 64), (73, 175, 63), (101, 154, 66), (101, 125, 98))
              + P('shoulder', (101, 125, 102)) + CL('roll_side') + P('shoulder', (99, 127, 144), (88, 127.5, 157), (80, 128, 159),
                  (80, 118, 162), (77, 106, 155), (66, 102, 150), (60, 96, 140), (60, 84, 139), (60, 50, 140))
              + P('torso', (60, 50, 140), (60, 40, 140), (62, 12, 106), (17, 0, 47), (17, 0, 33)),
}


# SO-100 style cable holder (clip frame: u along the cable, n out of the part, v across): a U on the part, two lips at the
# top leave a narrow opening (press the cable in), then tape over the flat top
CLIP = dict(w=6.0, h=5.8, wall=1.6, lip=1.2, open=3.4, length=6.0, base=2.0)


def clip_frame(name):
    ln, part, s, n, d = CLIPS[name]
    n = np.asarray(n, float) / np.linalg.norm(n)
    u = np.asarray(d, float); u = u - (u @ n) * n; u /= np.linalg.norm(u)
    v = np.cross(n, u)
    M_ = np.eye(4); M_[:3, 0], M_[:3, 1], M_[:3, 2] = u, v, n
    M_[:3, 3] = np.subtract(s, ORIGIN[ln])
    return ln, part, M_


def clip_solid():
    """one clip in its own frame (x along the cable, y across, z up from the surface; the base sinks into the part)"""
    from lib import box, union
    c = CLIP; hw, L, t = c['w'] / 2, c['length'] / 2, c['wall']
    body = box(-L, L, -hw - t, hw + t, -c['base'], c['h'] + c['lip'])
    return body - union([box(-L - 1, L + 1, -hw, hw, 0.0, c['h']), box(-L - 1, L + 1, -c['open'] / 2, c['open'] / 2, c['h'] - 0.1, c['h'] + c['lip'] + 1)])


def clips():
    """{(link, part): [clip solids in the link frame]}"""
    from lib import xf
    out = {}
    for name in CLIPS:
        ln, part, M_ = clip_frame(name)
        out.setdefault((ln, part), []).append(xf(clip_solid(), M_))
    return out


def tubes():
    """cable runs as tubes for the URDF visuals: {link: solid in the link frame (mm)}; segments that cross a joint are left out"""
    from lib import M, union
    out = {}
    for k, r in ROUTES.items():
        rad = 1.5 if k == 'camera' else 1.6
        for (la, a, _), (lb, b, _) in zip(r, r[1:]):
            if la != lb: continue
            t = M.batch_hull([M.sphere(rad, 12).translate(tuple(to_link(la, p))) for p in (a, b)])
            out.setdefault(la, []).append(t)
    return {ln: union(ts) for ln, ts in out.items()}


def to_link(ln, p):
    return np.subtract(p, ORIGIN[ln])


def crossing(a, b, ln_a, ln_b, q):
    """length of the free cable between point a (link ln_a) and b (ln_b, adjacent) at joint angle q (deg) of the child"""
    child = ln_b if PARENT.get(ln_b) == ln_a else ln_a
    ax = AXIS[child]; o = np.array(ORIGIN[child], float)
    pa, pb = np.subtract(a, o), np.subtract(b, o)
    if child == ln_a:                       # rotate the child's point
        pa = rot(pa, ax, q)
    else:
        pb = rot(pb, ax, q)
    da = pb[ax] - pa[ax]
    ra = np.delete(pa, ax); rb = np.delete(pb, ax)
    r1, r2 = np.linalg.norm(ra), np.linalg.norm(rb)
    if min(r1, r2) < 3.0 or JOINT[child] in CHORD:   # one end on the axis, or the cable crosses over the axis: straight
        return float(np.linalg.norm(pb - pa))
    dth = abs(math.atan2(ra[0] * rb[1] - ra[1] * rb[0], ra @ rb))
    return float(math.sqrt(da ** 2 + (0.5 * (r1 + r2) * dth) ** 2 + (r1 - r2) ** 2))


def rot(p, ax, q):
    c, s = math.cos(math.radians(q)), math.sin(math.radians(q))
    x, y, z = p
    if ax == 0: return np.array([x, c * y - s * z, s * y + c * z])
    if ax == 1: return np.array([c * x + s * z, y, -s * x + c * z])
    return np.array([c * x - s * y, s * x + c * y, z])


def length(route, samples=25):
    """(fixed length, worst total, best total, per crossing: (joint, worst, best))"""
    fixed = 0.0; cross = []
    for (la, a, _), (lb, b, _) in zip(route, route[1:]):
        if la == lb:
            fixed += float(np.linalg.norm(np.subtract(b, a)))
        else:
            child = lb if PARENT.get(lb) == la else la
            lo, hi = RANGE[JOINT[child]]
            Ls = [crossing(a, b, la, lb, q) for q in np.linspace(lo, hi, samples)]
            cross.append((JOINT[child], max(Ls), min(Ls)))
    return fixed, fixed + sum(c[1] for c in cross), fixed + sum(c[2] for c in cross), cross


def check():
    """cable runs (tubes r 1.6 between the clips) against the parts: own link at the zero pose, the other links at each
    joint's range ends and some combinations (the plug ends and the loops across the joints are not checked)"""
    import check_arm as C
    from lib import M
    P = A.build(); P.update(C.torso_meshes()); F = A.frames()
    poses = [{}] + [{j: v} for j, (lo, hi) in RANGE.items() for v in (lo, hi)]
    poses += [{'elbow': -110, 'wrist_pitch': 100}, {'elbow': -110, 'shoulder_roll': 100}, {'elbow': -60, 'wrist_pitch': 100, 'wrist_pan': -90},
              {'elbow': -60, 'wrist_pitch': -100, 'wrist_pan': 55}, {'forearm_roll': 120, 'wrist_pitch': 100},
              {'forearm_roll': -120, 'wrist_pitch': -100}, {'shoulder_pitch': -145, 'elbow': -110}]
    bad = {}
    for q in poses:
        W = C.link_frames(q); world = C.world(P, q, F)
        for k, r in ROUTES.items():
            for i, ((la, a, _), (lb, b, _)) in enumerate(zip(r, r[1:])):
                if la != lb or i == 0 or i == len(r) - 2: continue
                pa, pb = [(W[la] @ np.r_[to_link(la, p), 1])[:3] for p in (a, b)]
                t = M.batch_hull([M.sphere(1.6, 12).translate(tuple(pa)), M.sphere(1.6, 12).translate(tuple(pb))])
                for (ln, nm), sol in world.items():
                    if (ln == la and q) or (la == 'hand' and ln in C.GRIP and q): continue
                    v = (t ^ sol).volume()
                    if v > 0.05: bad.setdefault((k, i, nm), []).append(q)
    for (k, i, nm), qs in bad.items():
        print(f'  {k} segment {i} hits {nm} at {qs[:3]}')
    print(f'cable runs vs parts, {len(poses)} poses:', 'clear' if not bad else f'{len(bad)} contacts')


if __name__ == '__main__':
    import sys
    for k, r in ROUTES.items():
        f, w, b, cr = length(r)
        need = w * BEND
        lim = 1000.0 if k == 'camera' else CABLE_MM
        print(f'{k:6s} fixed {f:5.0f}  worst {w:5.0f}  x{BEND} = {need:4.0f} mm  ' +
              (f'OK ({lim / 10:.0f} cm)' if need <= lim else f'TOO LONG for {lim / 10:.0f} cm') + '   ' +
              ', '.join(f'{j} {hi:.0f}..{lo:.0f}' for j, hi, lo in cr))
    if '--check' in sys.argv:
        check()
