"""Universal leader-arm kit: one standard JOINT MODULE + links generated from any robot's URDF (mm).

Idea (2026-12-22, user: "go with the best universal design"; AirExo: standard joints, only the links change; GELLO:
a scaled 1:1 joint copy per robot). Every joint of every robot uses the same printed module:
  - CUP part: the mini leader's encoder knuckle cup (AS5600 board pocket + screw-on cap, 2 friction screws), plus a
    SOCKET BLOCK on its side (local +x): a 14 mm square socket, one M3 x 20 across it (local y) into an insert.
  - SPIGOT part: the knuckle's spigot (magnet in its tip, groove for the friction screws) + a HUB on the child side with
    the same square socket opening along the axis, its M3 x 20 across (local x).
Links are straight hollow box beams (cable channel inside) with a square PLUG at each end: one plug into the upstream
joint's hub, one into the downstream joint's cup block. Plug + socket fix all 6 directions (no wobble); the cross
screw only holds it in.
A module may sit ANYWHERE along its joint's axis line (that does not change the arm's motion): the layout slides each
module along its axis and turns it about the axis to keep it clear of its neighbours.
Local module frame: origin on the axis, z = axis toward the CHILD side, x = the cup's socket direction."""
import os, sys, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'mini'))
import leader_cad as L
L.BOSS_ANG = (140.0, 220.0)        # friction screws opposite the socket block (+x) and clear of the cable side (+y)
# SMALLER MODULE (2026-12-22, user: "go on with the smaller module"): same 23 x 23 AS5600 board (no smaller one sold in
# India): base 26 square (board pocket + 1.2 walls) with 2 small EARS at the diagonal corners for the cap's 2 x M2 x 6
# (the board's own holes sit over the chip recess: nothing to screw into there); bore 12 deep (was 16), friction groove /
# screws moved up. Module ~34 mm along the axis (was 41), 26 across (was 33).
L.BORE_D = 12.0
L.SPIG_L = 11.5
L.GROOVE = (-7.5, -4.5, 8.0)
L.SCREW_Z = -6.0
L.Z_EB = -L.BORE_D - L.FLOOR - L.EB_D
L.BASE = L.EB_POCK + 2.4
EAR_R = 3.5
from lib import M, CS, box, cyl, union, xf, basis, T, Rx, Ry, Rz
from hw import screw_cut, insert_cut

SOCK, PLAY, SOCK_D = 14.0, 0.2, 8.0          # plug size, play per side, socket depth
HUB_R, HUB_H = 14.0, 10.0                     # hub on the spigot (above the flange)
Z_HUB = L.FLANGE_T + HUB_H                    # hub top (local z)
BLK_X0, BLK_X1, BLK_Y = 12.0, 26.0, 13.5      # cup socket block: x range, half width (y)
BLK_Z = (L.Z_EB, -0.6)                        # block z (stays below the child's sweep, z > -0.3)
BLK_ZC = (BLK_Z[0] + BLK_Z[1]) / 2
SWEEP_R = 36.0                                # child side of a joint: everything of the parent stays out of r < this, z > 0
BEAM_W, BEAM_H, BEAM_R = 22.0, 18.0, 3.0      # box beam (outer), corner radius
EXIT = 0.0
RHO = 781.0                                   # kg/m3, printed (as the mini estimates)


def ch_r(n): return L.ch_r(max(1, min(n, 6)))


# ------------------------------------------------------------------ the standard module (local frame)
def socket_cut(F, screw_dir_local):
    """square socket opening along -F's z at F's origin (F: socket frame, z INTO the socket), cross screw M3 x 20"""
    s = SOCK / 2 + PLAY
    c = [box(-s, s, -s, s, -0.1, SOCK_D)]
    return xf(union(c), F)


def _ears(z0, z1):
    return union([cyl(EAR_R, z0, z1).translate((x, y, 0)) for x, y in L.CAP_SCR])


def cap_part():
    cap = union([L.cap_local(), _ears(L.Z_EB - L.CAP_T, L.Z_EB)])
    cut = []
    for x, y in L.CAP_SCR:
        cut += [cyl(1.15, L.Z_EB - L.CAP_T - 0.5, L.Z_EB + 0.5, hole=True).translate((x, y, 0)),
                cyl(2.1, L.Z_EB - L.CAP_T - 0.5, L.Z_EB - 2.0, hole=True).translate((x, y, 0))]
    return cap - union(cut)


def cup_part():
    """cup + base + friction bosses (leader_cad) + the socket block (+x). Returns (solid, socket frame)"""
    cup = union([L.cup_local(), _ears(L.Z_EB, -L.BORE_D)]) - L.cup_cuts()
    blk = box(BLK_X0, BLK_X1, -BLK_Y, BLK_Y, *BLK_Z)
    Fs = basis((0, 0, 1), (0, 1, 0), (-1, 0, 0), (BLK_X1, 0, BLK_ZC))      # z into the socket (-x), y = local y
    xs = BLK_X1 - SOCK_D / 2
    cuts = [socket_cut(Fs, None),
            screw_cut((xs, -BLK_Y, BLK_ZC), (0, 1, 0), 'M3', 2 * BLK_Y - 6.0, cb=0.0),
            insert_cut((xs, BLK_Y, BLK_ZC), (0, -1, 0), 'M3', length=5.7),
            L.cup_cuts()]
    return union([cup, blk]) - union(cuts), Fs


def spigot_part():
    """spigot + flange (leader_cad) + hub with the socket opening up (+z). Returns (solid, socket frame)"""
    sp = L.spigot_local()
    hub = cyl(HUB_R, L.FLANGE_T - 0.01, Z_HUB)
    Fs = basis((1, 0, 0), (0, -1, 0), (0, 0, -1), (0, 0, Z_HUB))          # z into the socket (-z)
    zs = Z_HUB - SOCK_D / 2
    cuts = [socket_cut(Fs, None),
            screw_cut((-HUB_R, 0, zs), (1, 0, 0), 'M3', 2 * HUB_R - 6.0),
            insert_cut((HUB_R, 0, zs), (-1, 0, 0), 'M3', length=5.7)]
    return union([sp, hub]) - union(cuts), Fs


CUP = SPIG = CAP = None
CUP_SOCK = SPIG_SOCK = None


def parts():
    global CUP, SPIG, CAP, CUP_SOCK, SPIG_SOCK
    if CUP is None:
        CUP, CUP_SOCK = cup_part(); SPIG, SPIG_SOCK = spigot_part(); CAP = cap_part()
    return CUP, SPIG, CAP


# ------------------------------------------------------------------ links
def _unit(v): v = np.asarray(v, float); return v / np.linalg.norm(v)


def _perp(d, hint):
    x = np.asarray(hint, float) - d * (np.asarray(hint, float) @ d)
    if np.linalg.norm(x) < 1e-6:
        x = np.cross(d, (1, 0, 0)) if abs(d[0]) < 0.9 else np.cross(d, (0, 1, 0))
    return _unit(x)


def _slab(p, d, up, w=BEAM_W, h=BEAM_H, r=BEAM_R):
    """thin rounded-rectangle slab at p, normal d, its h side along up"""
    x = _perp(d, up); y = np.cross(d, x)
    F = basis(tuple(y), tuple(x), tuple(d), tuple(p))
    return xf(M.batch_hull([cyl(r, -0.05, 0.05).translate((a, b, 0)) for a in (-w / 2 + r, w / 2 - r) for b in (-h / 2 + r, h / 2 - r)]), F)


def beam(pts, up):
    """box beam along a polyline (straight segments, hull at each corner)"""
    pts = [np.asarray(p, float) for p in pts]
    segs = []
    for a, b in zip(pts, pts[1:]):
        if np.linalg.norm(b - a) < 0.5: continue
        d = _unit(b - a); segs.append((a, b, d))
    out = [M.batch_hull([_slab(a, d, up), _slab(b, d, up)]) for a, b, d in segs]
    for (a0, b0, d0), (a1, b1, d1) in zip(segs, segs[1:]):
        out.append(M.batch_hull([_slab(b0, d0, up), _slab(a1, d1, up)]))
    return union(out)


def tube(pts, r):
    pts = [np.asarray(p, float) for p in pts]
    return union([M.batch_hull([M.sphere(r, 16).translate(tuple(a)), M.sphere(r, 16).translate(tuple(b))]) for a, b in zip(pts, pts[1:])])


def plug(Fs, cross):
    """square plug filling the socket of frame Fs (z into the socket); cross = local axis of the socket's screw"""
    s = SOCK / 2
    p = box(-s, s, -s, s, 0.3, SOCK_D)
    hole = {'x': basis((0, 1, 0), (0, 0, 1), (1, 0, 0)), 'y': basis((0, 0, 1), (1, 0, 0), (0, 1, 0))}[cross]
    p = p - xf(xf(cyl(1.7, -s - 1, s + 1, hole=True), hole), T(0, 0, SOCK_D / 2))
    return xf(p, Fs)


def link_solid(A_sock, B_sock, n_cab, up, avoid=(), via=()):
    """link from socket A (upstream hub; frame, z into it) to socket B (downstream cup block). Path: out of A along -zA,
    straight, into B along +zB. avoid: [(centre, axis, radius)] cylinders (sweeps) to route round (by raising the
    middle). Returns (solid, path points)."""
    a0 = A_sock[:3, 3]; da = -A_sock[:3, 2]
    b0 = B_sock[:3, 3]; db = -B_sock[:3, 2]
    la = BEAM_W / 2 + 3.0; lb = BEAM_W / 2 + 3.0
    pts = [a0, a0 + da * la] + [np.asarray(v, float) for v in via] + [b0 + db * lb, b0]
    sol = beam(pts, up)
    sol = union([sol, plug(A_sock, 'x'), plug(B_sock, 'y')])
    rc = ch_r(n_cab)
    side_a = _perp(da, up) * (BEAM_W / 2 + 1.0); side_b = _perp(db, up) * (BEAM_W / 2 + 1.0)
    mid = pts[1:-1]
    chan = tube([mid[0] + side_a] + mid + [mid[-1] + side_b], rc) if sum(np.linalg.norm(b - a) for a, b in zip(mid, mid[1:])) > 1 else None
    if chan is not None: sol = sol - chan
    return sol, pts


# ------------------------------------------------------------------ layout
def frame_on_axis(point, axis, xhint, t):
    z = _unit(axis); x = _perp(z, xhint); y = np.cross(z, x)
    return basis(tuple(x), tuple(y), tuple(z), tuple(np.asarray(point) + z * t))


def module_solids(F):
    cup, sp, cap = parts()
    return xf(cup, F), xf(sp, F), xf(cap, F)


def layout(J, hand_F, hand_sock, anchor, ts=np.arange(-90.0, 91.0, 6.0)):
    """choose, per joint, the side (child side of the axis), the slide t along the axis and the socket direction.
    J: chain (chain.chain), hand_F: hand frame (leader), hand_sock: hand socket frame (in the hand frame),
    anchor: station attachment point. Greedy: each module as close to the URDF point as it fits."""
    n = len(J); frames = []
    hand_s = hand_F @ hand_sock
    placed = []                                           # solids already placed (static, zero pose)
    for i, j in enumerate(J):
        p, a = j['point'], j['axis']
        nxt = J[i + 1]['point'] if i + 1 < n else hand_s[:3, 3]
        prv = frames[-1][:3, 3] if frames else np.asarray(anchor, float)
        # child side: toward the next module (else away from the previous one)
        dn = (nxt - p) @ a; dp = (prv - p) @ a
        z = a if (dn - dp) >= 0 else -a
        xh = prv - p; xh = xh - z * (xh @ z)
        if np.linalg.norm(xh) < 1e-3: xh = np.cross(z, (0, 0, 1.0)) if abs(z[2]) < 0.9 else np.cross(z, (1.0, 0, 0))
        best = None
        for t in sorted(ts, key=abs):
            F = frame_on_axis(p, z, xh, t)
            c, s_, cap = module_solids(F)
            body = union([c, s_, cap])
            hit = sum((body ^ q).volume() for q in placed) if placed else 0.0
            score = hit * 10 + abs(t)
            if best is None or score < best[0]: best = (score, t, F, body, hit)
            if hit < 1.0: break
        frames.append(best[2]); placed.append(best[3])
    return frames
