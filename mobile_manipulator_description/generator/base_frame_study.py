"""Base frame study (2026-12-07, user: "aluminium extrusion frame + plywood would work well? our lift is not really at the
center so weight is not distributed evenly. make a study and test").

    conda run -n env_isaaclab python base_frame_study.py [--out ../../CAD/base_frame]

What it does (no simulator):
  1. Weights + centre of mass of the whole mono robot (prototype_mono_arm URDF for the lift / arm / tote; the base is
     rebuilt from its parts, because the URDF's 19 kg base is one guessed box) in several arm / lift poses.
  2. A 3D beam model (finite elements, 6 DOF per node) of the deck: plywood as a grid of strips (plate analogy),
     aluminium extrusions as beams, the C-Beam column as a beam standing on a foot plate, 4 wheels as springs.
  3. For each base option: wheel loads per pose, how hard the base can brake / strafe before a wheel goes light,
     how far the carriage at the top leans under a 10 N push, a 3 mm floor bump under one wheel, stresses in a
     rough case (arm out + braking + 50 N bump on the carriage).
  4. Self-tests of the model (cantilever vs formula, forces balance, stiff deck vs the hand formula for wheel loads).
Writes results.json + preview_base_frame_study.png into --out (--rocker_only: redo the rocker part + picture).
"""
import argparse, json, math, os, sys
import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
G = 9.81

# ---------------------------------------------------------------- materials / sections (SI)
AL = dict(E=69e9, G=26e9, rho=2700)                  # 6063-T5 extrusions / plate
PLY = dict(E=8e9, G=0.6e9, rho=680, f_allow=20e6)    # birch plywood: E ~8 GPa averaged over both grain directions;
                                                     # bending strength ~40-50 MPa, 20 allowed (screws, holes, creep)
AL_ALLOW = 60e6                                       # 6063-T5 yield ~110 MPa: half for bolt holes / fatigue
# 2040: Ix 4.6 / Iy 1.2 cm4, torsion 0.68 cm4 (Bosch Rexroth 20x40), 0.8 kg/m; 2020: 0.7 / 0.7 / 0.15 cm4, 0.45 kg/m
S2040 = dict(A=2.85e-4, Iv=4.6e-8, Ih=1.2e-8, J=0.68e-8, kgm=0.80, h=0.040)   # standing on its 20 mm side (40 tall)
S2020 = dict(A=1.55e-4, Iv=0.7e-8, Ih=0.7e-8, J=0.15e-8, kgm=0.45, h=0.020)
# C-Beam 40 x 80: area / I from the kit mesh (cbeam/beam.stl, sliced at mid-length): A 800 mm2, 56.6 cm4 about the
# 80 mm side (bending toward robot front / back), 11.8 cm4 bending sideways; open section: torsion ~0.3 cm4 (estimate)
CBEAM = dict(A=8.0e-4, I_x=56.6e-8, I_y=11.8e-8, J=0.3e-8)

# ---------------------------------------------------------------- robot layout (base_link frame, m)
B = 0.45                                  # base 0.45 x 0.45
WHEELS = [(0.145, 0.197), (0.145, -0.197), (-0.145, 0.197), (-0.145, -0.197)]   # fl fr rl rr (urdf)
WNAME = ['front-left', 'front-right', 'rear-left', 'rear-right']
COL = (0.155, -0.122)                     # lift column axis (urdf joint 'lift')
Z_DECK = 0.22                             # deck mid-plane (urdf base box z 0.20..0.24)
Z_COL_TOP = 1.313
K_WHEEL = 200e3                           # N/m: mecanum roller rubber + motor bracket (estimate)
K_GRIP = 50e3                             # N/m: sideways give of a tyre on the floor (rubber shear + bracket, estimate)
HOLE = (0.060, 0.060)                     # NEMA 23 under the column, through the deck
FOOT = (0.12, 0.12)                       # column foot (end mount + angle brackets) clamps the deck over this square


def base_parts(battery='centre', tote_load=0.0):
    """The base's own parts (mass kg, x, y, z). Rough catalogue numbers; the structure is added per option."""
    bx, by = dict(centre=(0.0, 0.0), rear_left=(-0.12, 0.12), front_left=(0.10, 0.12))[battery]
    p = [(1.0, x, y, 0.06) for x, y in WHEELS]                                  # mecanum wheel + gear motor + bracket
    p += [(4.5, bx, by, 0.12),                                                  # 24 V 20 Ah LiFePO4 (~4.5 kg)
          (2.0, 0.0, -0.05, 0.14),                                              # computer, motor drivers, DC-DC, wiring
          (0.17, 0.04, 0.0, 0.165)]                                             # lidar (urdf)
    if tote_load:
        p.append((tote_load, -0.10, 0.0, 0.30))                                 # products in the tote
    return p


# ---------------------------------------------------------------- robot masses from the URDF (pose dependent)
def pose(shoulder, elbow=0.0, wrist=0.0, pitch=0.0, lift=0.0):
    return dict(left_shoulder_pan=shoulder, left_elbow_pan=elbow, left_wrist_pan=wrist, left_wrist_pitch=pitch,
                left_wrist_roll=0.0, lift=lift, left_finger_right=0.02, left_finger_left=0.02)


class FK:
    def __init__(self):
        import urdf_fk
        # the 0.45-base URDF this study was made with was deleted 2026-12-16: restore it from git to rerun, e.g.
        # git show c4dca35:mobile_manipulator_description/urdf/mobile_manipulator_prototype_mono_arm.urdf
        self.R = urdf_fk.Robot(os.path.join(HERE, '..'), 'prototype_mono_arm')
        self.inert = {}
        for name, l in self.R.links.items():
            i = l.find('inertial')
            if i is None or name in ('base_body', 'lidar_link') or name.startswith('wheel') or 'roller' in name:
                continue
            m = float(i.find('mass').get('value'))
            if m < 1e-3:
                continue
            o = i.find('origin')
            self.inert[name] = (m, np.array([float(v) for v in (o.get('xyz') if o is not None else '0 0 0').split()]))

    def masses(self, q, product=0.0):
        W = self.R.fk(q)
        out = []
        for name, (m, c) in self.inert.items():
            grp = 'column' if name in ('column', 'top_beam') else ('base' if name == 'tote' else 'moving')
            out.append((m, (W[name] @ np.r_[c, 1.0])[:3], grp))
        tcp = W['left_tcp'][:3, 3]
        if product:
            out.append((product, tcp.copy(), 'moving'))
        return out, tcp

    def pointing(self, direction, lift, product=0.0):
        best = None
        for s in np.radians(np.arange(-115, 115.1, 1.0)):
            _, tcp = self.masses(pose(s, lift=lift))
            sh = self.R.fk(pose(s, lift=lift))['left_upper_arm'][:3, 3]
            a = math.degrees(math.atan2(tcp[1] - sh[1], tcp[0] - sh[0]))
            err = abs((a - direction + 180) % 360 - 180)
            if best is None or err < best[0]:
                best = (err, s)
        return pose(best[1], lift=lift), best[0]


# ---------------------------------------------------------------- 3D frame finite elements
def frame_k(p1, p2, E, Gm, A, Iy, Iz, J, up=(0, 0, 1)):
    """12 x 12 global stiffness of a 3D beam (Euler-Bernoulli). Local y = up x axis... Iy about local y, Iz about local z."""
    d = np.asarray(p2, float) - np.asarray(p1, float); L = np.linalg.norm(d); ex = d / L
    up = np.asarray(up, float)
    if abs(ex @ up) > 0.99:
        up = np.array([1.0, 0, 0]) if abs(ex[0]) < 0.9 else np.array([0, 1.0, 0])
    ey = np.cross(up, ex); ey /= np.linalg.norm(ey); ez = np.cross(ex, ey)
    R3 = np.vstack([ex, ey, ez])
    k = np.zeros((12, 12))
    a = E * A / L; t = Gm * J / L
    k[0, 0] = k[6, 6] = a; k[0, 6] = k[6, 0] = -a
    k[3, 3] = k[9, 9] = t; k[3, 9] = k[9, 3] = -t
    # bending in local x-y plane (about z: Iz): dofs v1 (1), rz1 (5), v2 (7), rz2 (11)
    b = E * Iz / L ** 3
    idx = [1, 5, 7, 11]
    kb = b * np.array([[12, 6 * L, -12, 6 * L], [6 * L, 4 * L * L, -6 * L, 2 * L * L],
                       [-12, -6 * L, 12, -6 * L], [6 * L, 2 * L * L, -6 * L, 4 * L * L]])
    for i in range(4):
        for j in range(4):
            k[idx[i], idx[j]] += kb[i, j]
    # bending in local x-z plane (about y: Iy): dofs w1 (2), ry1 (4), w2 (8), ry2 (10); signs flip for ry
    b = E * Iy / L ** 3
    idx = [2, 4, 8, 10]
    kb = b * np.array([[12, -6 * L, -12, -6 * L], [-6 * L, 4 * L * L, 6 * L, 2 * L * L],
                       [-12, 6 * L, 12, 6 * L], [-6 * L, 2 * L * L, 6 * L, 4 * L * L]])
    for i in range(4):
        for j in range(4):
            k[idx[i], idx[j]] += kb[i, j]
    T = np.zeros((12, 12))
    for i in range(4):
        T[3 * i:3 * i + 3, 3 * i:3 * i + 3] = R3
    return T.T @ k @ T, (R3, L)


class Model:
    def __init__(self):
        self.nodes = []; self.key = {}; self.el = []; self.springs = []

    def node(self, p):
        k = tuple(np.round(p, 5))
        if k not in self.key:
            self.key[k] = len(self.nodes); self.nodes.append(np.array(k, float))
        return self.key[k]

    def beam(self, a, b, E, Gm, A, Iy, Iz, J, tag, up=(0, 0, 1), c=None):
        """Iy = bending out of the deck plane for horizontal members (local y horizontal, z up). c = fibre distance."""
        self.el.append(dict(a=a, b=b, E=E, G=Gm, A=A, Iy=Iy, Iz=Iz, J=J, tag=tag, up=up, c=c))

    def spring(self, n, dof, k):
        self.springs.append((n, dof, k))

    def solve(self, F):
        N = len(self.nodes); n = 6 * N
        rows, cols, vals = [], [], []
        for e in self.el:
            k, _ = frame_k(self.nodes[e['a']], self.nodes[e['b']], e['E'], e['G'], e['A'], e['Iy'], e['Iz'], e['J'], e['up'])
            dofs = list(range(6 * e['a'], 6 * e['a'] + 6)) + list(range(6 * e['b'], 6 * e['b'] + 6))
            rows += [d for d in dofs for _ in dofs]; cols += dofs * 12; vals += list(k.ravel())
        for nd, dof, kk in self.springs:
            rows.append(6 * nd + dof); cols.append(6 * nd + dof); vals.append(kk)
        K = sp.csr_matrix((vals, (rows, cols)), shape=(n, n))
        K = K + sp.identity(n) * 1e-3        # tiny: nodes that only have in-plane strips get no singular rotations
        self.K = K
        return spla.spsolve(K.tocsc(), F)

    def forces(self, U):
        """Per element: max bending stress (Pa) at its fibre distance c."""
        out = []
        for e in self.el:
            k_loc_g, (R3, L) = frame_k(self.nodes[e['a']], self.nodes[e['b']], e['E'], e['G'], e['A'], e['Iy'], e['Iz'], e['J'], e['up'])
            dofs = list(range(6 * e['a'], 6 * e['a'] + 6)) + list(range(6 * e['b'], 6 * e['b'] + 6))
            f = k_loc_g @ U[dofs]                     # global end forces
            T = np.zeros((12, 12))
            for i in range(4):
                T[3 * i:3 * i + 3, 3 * i:3 * i + 3] = R3
            fl = T @ f
            My = max(abs(fl[4]), abs(fl[10])); Mz = max(abs(fl[5]), abs(fl[11]))
            s = 0.0
            if e['c'] is not None:
                cy, cz = e['c']
                s = My * cy / e['Iy'] + Mz * cz / e['Iz'] + abs(fl[0]) / e['A']
            out.append(s)
        return np.array(out)


# ---------------------------------------------------------------- base options
OPTIONS = {
    'A_ply18': 'plywood 18 mm only (no frame), 5 mm aluminium foot plate under the column',
    'B_frame_ply12': '2040 perimeter frame + plywood 12 mm, foot plate',
    'C_frame_cross': 'B + 3 cross rails (2040) boxing in the column / motor hole',
    'D_cross_brace': 'C + one 2020 brace from the column side (z 0.55) to the right edge of the deck',
}


def grid_lines(extra):
    g = set(np.round(np.linspace(-B / 2, B / 2, 19), 4))          # 25 mm
    g |= set(np.round(extra, 4))
    return np.array(sorted(g))


def build(opt):
    """-> Model, dict(wheel nodes, column nodes by z, deck node lookup, structure mass, parts list)."""
    M = Model()
    frame = opt != 'A_ply18'
    t = 0.018 if opt == 'A_ply18' else 0.012
    hx, hy = HOLE[0] / 2, HOLE[1] / 2
    rail = B / 2 - 0.010                                           # perimeter 2040: 20 wide, flush with the edge
    cross_y = [COL[1] - hy - 0.010, COL[1] + hy + 0.010]           # x-rails beside the motor hole
    cross_x = COL[0] - hx - 0.010                                  # y-rail behind it
    wheel_y = 0.197
    ex = [rail, -rail, COL[0] - hx, COL[0] + hx, COL[0] - FOOT[0] / 2, COL[0] + FOOT[0] / 2, cross_x, 0.145, -0.145, COL[0]]
    ey = [rail, -rail, COL[1] - hy, COL[1] + hy, COL[1] - FOOT[1] / 2, COL[1] + FOOT[1] / 2, *cross_y, wheel_y, -wheel_y, COL[1]]
    xs, ys = grid_lines(ex), grid_lines(ey)
    xs = xs[(xs >= -B / 2) & (xs <= B / 2)]; ys = ys[(ys >= -B / 2) & (ys <= B / 2)]
    in_hole = lambda x, y: abs(x - COL[0]) < hx - 1e-6 and abs(y - COL[1]) < hy - 1e-6
    in_foot = lambda x, y: abs(x - COL[0]) <= FOOT[0] / 2 + 1e-6 and abs(y - COL[1]) <= FOOT[1] / 2 + 1e-6
    nid = {}
    for x in xs:
        for y in ys:
            nid[(round(x, 4), round(y, 4))] = M.node((x, y, Z_DECK))
    mass = 0.0

    def strip(x0, y0, x1, y1, width, thick, mat, tag, c=None):
        A = width * thick
        Iv = width * thick ** 3 / 12; Ih = thick * width ** 3 / 12
        J = width * thick ** 3 / 6                              # plate analogy: twisting stiffness per strip
        M.beam(nid[(round(x0, 4), round(y0, 4))], nid[(round(x1, 4), round(y1, 4))], mat['E'], mat['G'], A, Iv, Ih, J, tag,
               c=c if c else (thick / 2, width / 2))

    # plywood (+ the 5 mm foot plate on top of it inside FOOT, minus the hole)
    for axis in (0, 1):
        a_l, b_l = (xs, ys) if axis == 0 else (ys, xs)
        for j, b in enumerate(b_l):
            w = ((b_l[min(j + 1, len(b_l) - 1)] - b_l[max(j - 1, 0)]) / 2)
            for i in range(len(a_l) - 1):
                a0, a1 = a_l[i], a_l[i + 1]
                p0 = (a0, b) if axis == 0 else (b, a0); p1 = (a1, b) if axis == 0 else (b, a1)
                mid = ((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2)
                if in_hole(*mid):
                    continue
                strip(*p0, *p1, w, t, PLY, 'ply')
                mass += 0  # mass of plywood added below by area
                if in_foot(*mid):
                    strip(*p0, *p1, w, 0.005, AL, 'foot')
    area = B * B - HOLE[0] * HOLE[1]
    parts = [('plywood %d mm' % round(t * 1000), PLY['rho'] * area * t)]
    fa = FOOT[0] * FOOT[1] - HOLE[0] * HOLE[1]
    parts.append(('aluminium foot plate 5 mm', AL['rho'] * fa * 0.005))

    def ext(p0, p1, S, tag):
        # standing extrusion under the deck; modelled in the deck plane (deck-frame composite action ignored: safe side)
        xs_l = xs if abs(p0[1] - p1[1]) < 1e-9 else ys
        coord = 0 if abs(p0[1] - p1[1]) < 1e-9 else 1
        lo, hi = sorted((p0[coord], p1[coord]))
        pts = [v for v in xs_l if lo - 1e-9 <= v <= hi + 1e-9]
        for a0, a1 in zip(pts[:-1], pts[1:]):
            q0 = (a0, p0[1]) if coord == 0 else (p0[0], a0)
            q1 = (a1, p0[1]) if coord == 0 else (p0[0], a1)
            M.beam(nid[(round(q0[0], 4), round(q0[1], 4))], nid[(round(q1[0], 4), round(q1[1], 4))], AL['E'], AL['G'],
                   S['A'], S['Iv'], S['Ih'], S['J'], tag, c=(S['h'] / 2, 0.010))
        return S['kgm'] * (hi - lo)

    if frame:
        m = 0
        for s in (rail, -rail):
            m += ext((xs[0], s), (xs[-1], s), S2040, 'ext')
            m += ext((s, ys[0]), (s, ys[-1]), S2040, 'ext')
        parts.append(('2040 perimeter (4 x 0.45 m) + 4 corner brackets', m + 0.2))
    if opt in ('C_frame_cross', 'D_cross_brace'):
        m = 0
        for cy in cross_y:
            m += ext((-rail, cy), (rail, cy), S2040, 'ext')
        m += ext((cross_x, -rail), (cross_x, rail), S2040, 'ext')
        parts.append(('2040 cross rails (3 x 0.43 m) + brackets', m + 0.15))

    # column: beam from the deck up; its foot is stiff and clamps every deck node inside FOOT (minus the hole)
    zs = np.round(np.r_[Z_DECK, np.arange(0.30, Z_COL_TOP, 0.05), Z_COL_TOP], 4)
    zs = np.array(sorted(set(zs) | set(np.round(np.arange(0.42, 0.42 + 0.871 + 1e-9, 0.871 / 4), 4)) | {0.55}))
    zs = zs[zs <= Z_COL_TOP + 1e-9]
    cn = [M.node((COL[0], COL[1], z)) for z in zs]
    # column local: bending toward robot x uses I 56.6 (80 mm side along x); sideways (y) 11.8
    for a, b in zip(cn[:-1], cn[1:]):
        # local x = up; with up-ref (1,0,0): local y = (1,0,0) x (0,0,1) = (0,-1,0), local z = x . so Iy about local y
        # (= robot y axis) -> bending in the x-z plane = toward robot x: strong
        M.beam(a, b, AL['E'], AL['G'], CBEAM['A'], CBEAM['I_x'], CBEAM['I_y'], CBEAM['J'], 'column', up=(1, 0, 0),
               c=(0.040, 0.020))
    rigid = dict(E=AL['E'] * 1e3, G=AL['G'] * 1e3, A=1e-3, I=1e-7)
    base = cn[0]
    for (x, y), n in nid.items():
        if in_foot(x, y) and not in_hole(x, y) and n != base:
            M.beam(base, n, rigid['E'], rigid['G'], rigid['A'], rigid['I'], rigid['I'], rigid['I'], 'rigid')
    if opt == 'D_cross_brace':
        top = M.node((COL[0], COL[1], 0.55))
        foot = nid[(round(COL[0], 4), round(-rail, 4))]
        M.beam(top, foot, AL['E'], AL['G'], S2020['A'], S2020['Iv'], S2020['Ih'], S2020['J'], 'brace', c=(0.01, 0.01))
        parts.append(('2020 brace (0.37 m) + 2 brackets', S2020['kgm'] * 0.37 + 0.1))

    # wheels: vertical springs + horizontal grip at the wheel mounts
    wy = rail if frame else wheel_y
    wn = []
    for x, y in WHEELS:      # rigid leg from the deck down to the floor contact: grip forces act at the floor, not the deck
        top_n = nid[(round(x, 4), round(math.copysign(wy, y), 4))]
        n = M.node((x, math.copysign(wy, y), 0.0))
        M.beam(top_n, n, rigid['E'], rigid['G'], rigid['A'], rigid['I'], rigid['I'], rigid['I'], 'rigid')
        M.spring(n, 2, K_WHEEL); M.spring(n, 0, K_GRIP); M.spring(n, 1, K_GRIP)
        wn.append(n)
    deck = dict(xs=xs, ys=ys, nid=nid)
    return M, dict(wheels=wn, col=dict(zip(np.round(zs, 4), cn)), deck=deck, parts=parts, hole=in_hole)


def load_vector(M, info, masses, acc=(0, 0, 0), extra=()):
    """masses: [(m, xyz, where)]; where 'column' / 'moving' -> nearest column node, else nearest deck node.
    acc = base acceleration (m/s2): inertial force -m acc. extra: [(node, F3, M3)]."""
    F = np.zeros(6 * len(M.nodes))
    xs, ys, nid = info['deck']['xs'], info['deck']['ys'], info['deck']['nid']
    czs = np.array(list(info['col'].keys())); cns = list(info['col'].values())
    for m, p, where in masses:
        f = m * (np.array([0, 0, -G]) - np.asarray(acc))
        if where in ('column', 'moving'):
            n = cns[int(np.argmin(abs(czs - p[2])))]
        else:
            x = xs[np.argmin(abs(xs - p[0]))]; y = ys[np.argmin(abs(ys - p[1]))]
            if info['hole'](x, y):
                x = xs[np.argmin(abs(xs - p[0]) + 1e3 * (abs(xs - p[0]) < 1e-9))]
            n = nid[(round(x, 4), round(y, 4))]
        r = np.asarray(p) - M.nodes[n]
        F[6 * n:6 * n + 3] += f; F[6 * n + 3:6 * n + 6] += np.cross(r, f)
    for n, f, mm in extra:
        F[6 * n:6 * n + 3] += f; F[6 * n + 3:6 * n + 6] += mm
    return F


def wheel_loads(M, info, U):
    return np.array([-K_WHEEL * U[6 * n + 2] for n in info['wheels']])


def struct_masses(M, info):
    """the structure's own weight, spread over the deck nodes (area share)."""
    tot = sum(m for _, m in info['parts'])
    nid = info['deck']['nid']
    nodes = [n for (x, y), n in nid.items() if not info['hole'](x, y)]
    return [(tot / len(nodes), M.nodes[n], 'deck') for n in nodes], tot


# ---------------------------------------------------------------- tests of the model itself
def self_tests():
    res = {}
    # 1. cantilever: 1 m C-Beam, 10 N at the tip, strong + weak axis
    M = Model(); a = M.node((0, 0, 0)); ns = [a]
    for z in np.linspace(0.1, 1.0, 10):
        ns.append(M.node((0, 0, z)))
    for p, q in zip(ns[:-1], ns[1:]):
        M.beam(p, q, AL['E'], AL['G'], CBEAM['A'], CBEAM['I_x'], CBEAM['I_y'], CBEAM['J'], 'c', up=(1, 0, 0))
    for d in range(6):
        M.spring(a, d, 1e15)
    F = np.zeros(6 * len(M.nodes)); F[6 * ns[-1] + 0] = 10; F[6 * ns[-1] + 1] = 10
    U = M.solve(F)
    res['cantilever_x_mm'] = [U[6 * ns[-1]] * 1e3, 10 / (3 * AL['E'] * CBEAM['I_x']) * 1e3]
    res['cantilever_y_mm'] = [U[6 * ns[-1] + 1] * 1e3, 10 / (3 * AL['E'] * CBEAM['I_y']) * 1e3]
    return res


# ---------------------------------------------------------------- rocker (pivoting axle) vs rigid 4 wheels
def rocker_study(fk, structure_kg=4.6, wy=B / 2 - 0.010, wx=0.145):
    """Rigid-body statics (frame C weight spread evenly). rigid = 4 equal springs on a stiff deck (what the FE gives,
    about); rocker_rear / rocker_front = that axle on a centre pivot (statically determinate, a floor bump changes
    nothing). Tipping: acceleration that tips the robot over its support edge (rocker: the triangle front wheels +
    rear pivot); wheel-light = when a wheel of the rigid base reaches 0."""
    out = {}
    cases = {}
    for lift in (0.0, 0.871):
        tag = 'low' if lift == 0 else 'top'
        cases[f'folded_{tag}'] = (pose(math.radians(-30), math.radians(125), math.radians(-120), lift=lift), 0.0)
        for name, d in (('front', 0), ('right', -90), ('left', 90), ('back', 180)):
            cases[f'reach_{name}_{tag}'] = (fk.pointing(d, lift)[0], 0.5)
    for bat in ('centre', 'rear_left'):
        for tote in (0.0, 3.0):
            for k, (q, prod) in cases.items():
                ms, _ = fk.masses(q, prod)
                allm = [(m, np.asarray(p)) for m, p, _ in ms] + [(m, np.array([x, y, z])) for m, x, y, z in base_parts(bat, tote)]
                allm.append((structure_kg, np.array([0.0, 0.0, Z_DECK])))
                mt = sum(m for m, _ in allm); c = sum(m * p for m, p in allm) / mt; W = mt * G
                xc, yc, zc = c
                rigid = [W / 4 * (1 + xc * np.sign(x) / wx + yc * np.sign(y) / wy) for x, y in WHEELS]
                R_ = W * (wx - xc) / (2 * wx); F_ = W - R_                        # rear / front axle totals
                rear = [F_ / 2 + W * yc / (2 * wy), F_ / 2 - W * yc / (2 * wy), R_ / 2, R_ / 2]
                F2 = W * (wx + xc) / (2 * wx); R2 = W - F2
                front = [F2 / 2, F2 / 2, R2 / 2 + W * yc / (2 * wy), R2 / 2 - W * yc / (2 * wy)]
                # tipping edges (distance from the COM's floor point to each edge, inside > 0) -> a = g d / h
                def tip(poly):
                    best = 1e9
                    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
                        ex, ey = x2 - x1, y2 - y1; L = math.hypot(ex, ey)
                        best = min(best, (ex * (yc - y1) - ey * (xc - x1)) / L)   # > 0 inside (CCW polygon)
                    return best
                rect = [(wx, wy), (-wx, wy), (-wx, -wy), (wx, -wy)]                 # counter-clockwise
                tri_r = [(wx, wy), (-wx, 0.0), (wx, -wy)]
                tri_f = [(wx, 0.0), (-wx, wy), (-wx, -wy)]
                out[f'{bat}|tote{tote:.0f}|{k}'] = dict(
                    com=[round(v, 3) for v in c], kg=round(mt, 2),
                    rigid_N=[round(v, 1) for v in rigid], rocker_rear_N=[round(v, 1) for v in rear],
                    rocker_front_N=[round(v, 1) for v in front],
                    tip_accel=dict(rigid=round(G * tip(rect) / zc, 2), rocker_rear=round(G * tip(tri_r) / zc, 2),
                                   rocker_front=round(G * tip(tri_f) / zc, 2)))
    return out


def figure(out):
    """preview_base_frame_study.png from results.json."""
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    R=json.load(open(os.path.join(out, 'results.json'))); O=R['options']; r=R['rocker']
    names={'A_ply18':'A ply 18','B_frame_ply12':'B frame+ply','C_frame_cross':'C + cross rails','D_cross_brace':'D + brace'}
    fig,ax=plt.subplots(1,3,figsize=(15,4.6))
    # 1 wheel loads, worst pose (arm out right, top), C rigid vs rear rocker, battery centre / rear-left
    k='reach_right_top'; W=['front-left','front-right','rear-left','rear-right']
    cases=[('rigid, battery centre',r[f'centre|tote0|{k}']['rigid_N']),('rigid, battery rear-left',r[f'rear_left|tote0|{k}']['rigid_N']),
           ('rear rocker, battery centre',r[f'centre|tote0|{k}']['rocker_rear_N']),('rear rocker, battery rear-left',r[f'rear_left|tote0|{k}']['rocker_rear_N'])]
    x=np.arange(4); w=0.2
    for i,(lab,v) in enumerate(cases): ax[0].bar(x+(i-1.5)*w,v,w,label=lab)
    ax[0].axhline(235/4,color='k',ls=':',lw=1); ax[0].set_xticks(x,W); ax[0].set_ylabel('wheel load (N)')
    ax[0].set_title('Wheel loads, arm out to the right at the top\n(dotted = even share)'); ax[0].legend(fontsize=7)
    # 2 push
    opts=list(O); x=np.arange(len(opts))
    for i,d in enumerate(('x','y')):
        tot=[O[o]['push_10N_top'][d]['top_mm'] for o in opts]; col=[O[o]['push_10N_top'][d]['column_bending_mm'] for o in opts]
        ax[1].bar(x+(i-0.5)*0.38,col,0.38,color=['#555','#999'][i]); ax[1].bar(x+(i-0.5)*0.38,np.array(tot)-col,0.38,bottom=col,color=['#3a7','#7c9'][i],label=f'push toward {"front" if d=="x" else "side"}: deck + tyres')
    ax[1].set_xticks(x,[names[o] for o in opts]); ax[1].set_ylabel('carriage moves (mm)'); ax[1].set_title('10 N push on the carriage at the top\n(grey = the C-Beam itself bending)'); ax[1].legend(fontsize=7)
    # 3 bump
    for i,o in enumerate(opts):
        b=O[o]['bump_3mm']; v=min(min(b[n]) for n in W)
        ax[2].bar(i,v,color='#c44' if v<0 else '#3a7')
    ax[2].bar(len(opts),min(r['centre|tote0|folded_low']['rocker_rear_N']),color='#3a7')
    ax[2].axhline(0,color='k'); ax[2].set_xticks(range(len(opts)+1),[names[o] for o in opts]+['C + rear rocker'],fontsize=8)
    ax[2].set_ylabel('lightest wheel (N), < 0 = off the floor'); ax[2].set_title('3 mm bump under one wheel (arm folded)')
    plt.tight_layout(); plt.savefig(os.path.join(out, 'preview_base_frame_study.png'), dpi=110)


# ---------------------------------------------------------------- the study
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default=os.path.join(HERE, '..', '..', 'CAD', 'base_frame'))
    ap.add_argument('--rocker_only', action='store_true', help='only the rocker part (adds it to an existing results.json)')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    if args.rocker_only:
        p = os.path.join(args.out, 'results.json')
        R = json.load(open(p)); R['rocker'] = rocker_study(FK())
        json.dump(R, open(p, 'w'), indent=1); figure(args.out); return
    R = {'self_tests': self_tests()}
    fk = FK()

    # poses: arm folded / stretched in 4 directions, lift low / high, 0.5 kg product in the hand
    poses = {}
    for lift in (0.0, 0.871):
        tag = 'low' if lift == 0 else 'top'
        poses[f'folded_{tag}'] = (pose(math.radians(-30), math.radians(125), math.radians(-120), lift=lift), 0.0)
        for name, d in (('front', 0), ('left', 90), ('right', -90), ('back', 180)):
            q, err = fk.pointing(d, lift)
            poses[f'reach_{name}_{tag}'] = (q, 0.5)
    pose_info = {}
    for k, (q, prod) in poses.items():
        ms, tcp = fk.masses(q, prod)
        pose_info[k] = dict(tcp=[round(v, 3) for v in tcp])
    R['poses'] = pose_info

    # whole-robot weight + COM (option C, battery centre, empty tote, folded low)
    R['options'] = {}
    for opt in OPTIONS:
        M, info = build(opt)
        sm, s_tot = struct_masses(M, info)
        o = dict(what=OPTIONS[opt], structure=[(n, round(m, 2)) for n, m in info['parts']], structure_kg=round(s_tot, 2),
                 nodes=len(M.nodes), elements=len(M.el))
        # --- per pose / battery / tote: static wheel loads
        rows = {}
        for bat in ('centre', 'rear_left'):
            for tote in (0.0, 3.0):
                for k, (q, prod) in poses.items():
                    ms, _ = fk.masses(q, prod)
                    allm = ms + [(m, np.array([x, y, z]), 'deck') for m, x, y, z in base_parts(bat, tote)] + sm
                    U = M.solve(load_vector(M, info, allm))
                    wl = wheel_loads(M, info, U)
                    W_ = sum(m for m, _, _ in allm) * G
                    rows[f'{bat}|tote{tote:.0f}|{k}'] = dict(wheels_N=[round(v, 1) for v in wl], total_N=round(W_, 1),
                                                           min_share=round(min(wl) / W_, 3), max_share=round(max(wl) / W_, 3))
        o['static'] = rows
        # --- whole robot COM for the default case
        ms, _ = fk.masses(*poses['folded_low'])
        allm = ms + [(m, np.array([x, y, z]), 'deck') for m, x, y, z in base_parts('centre', 0)] + sm
        mt = sum(m for m, _, _ in allm); com = sum(m * np.asarray(p) for m, p, _ in allm) / mt
        o['robot_kg'] = round(mt, 2); o['com_folded_low'] = [round(v, 3) for v in com]
        # --- braking / strafing: accel at which the lightest wheel reaches 0 (traction gone), worst pose
        acc_lim = {}
        for bat in ('centre', 'rear_left'):
            for dname, dvec in (('forward_accel', (1, 0, 0)), ('braking', (-1, 0, 0)), ('strafe_left', (0, 1, 0)),
                                ('strafe_right', (0, -1, 0))):
                worst = (1e9, None)
                for k in ('reach_front_top', 'reach_right_top', 'reach_left_top', 'reach_back_top', 'folded_top', 'folded_low'):
                    ms, _ = fk.masses(*poses[k])
                    allm = ms + [(m, np.array([x, y, z]), 'deck') for m, x, y, z in base_parts(bat, 0)] + sm
                    U0 = M.solve(load_vector(M, info, allm))
                    U1 = M.solve(load_vector(M, info, allm, acc=dvec))      # 1 m/s2
                    w0, w1 = wheel_loads(M, info, U0), wheel_loads(M, info, U1) - wheel_loads(M, info, U0)
                    lim = min((w0[i] / -w1[i]) for i in range(4) if w1[i] < 0)
                    if lim < worst[0]:
                        worst = (lim, k)
                acc_lim[f'{bat}|{dname}'] = dict(a_ms2=round(worst[0], 2), pose=worst[1])
        o['wheel_lift_accel'] = acc_lim
        # --- push test: 10 N at the carriage, lift at the top, toward x and toward y
        ztop = max(info['col'])
        top = info['col'][ztop]
        push = {}
        for dname, f in (('x', (10, 0, 0)), ('y', (0, 10, 0))):
            U = M.solve(load_vector(M, info, [], extra=[(top, np.array(f, float), np.zeros(3))]))
            d = U[6 * top + (0 if dname == 'x' else 1)]
            # column alone (rigid foot): PL^3/3EI
            Lc = ztop - Z_DECK
            col_only = 10 * Lc ** 3 / (3 * AL['E'] * (CBEAM['I_x'] if dname == 'x' else CBEAM['I_y']))
            base_n = info['col'][min(info['col'])]
            rot = U[6 * base_n + (4 if dname == 'x' else 3)]
            push[dname] = dict(top_mm=round(d * 1e3, 2), column_bending_mm=round(col_only * 1e3, 2),
                               foot_and_deck_mm=round((d - col_only) * 1e3, 2), foot_tilt_deg=round(math.degrees(abs(rot)), 3),
                               stiffness_N_per_mm=round(10 / (d * 1e3), 2))
        o['push_10N_top'] = push
        # --- arm reach: how much the deck lets the column lean (carriage top) when the arm goes from folded to front
        lean = {}
        for k in ('reach_front_top', 'reach_right_top', 'reach_left_top'):
            ms0, _ = fk.masses(*poses['folded_top']); ms1, _ = fk.masses(*poses[k])
            U0 = M.solve(load_vector(M, info, ms0)); U1 = M.solve(load_vector(M, info, ms1))
            dd = (U1 - U0)[6 * top:6 * top + 3] * 1e3
            lean[k] = [round(v, 2) for v in dd]
        o['carriage_shift_mm_vs_folded'] = lean
        # --- 3 mm floor bump under the lightest wheel (rear-left): load change
        ms, _ = fk.masses(*poses['folded_low'])
        allm = ms + [(m, np.array([x, y, z]), 'deck') for m, x, y, z in base_parts('centre', 0)] + sm
        F0 = load_vector(M, info, allm); U0 = M.solve(F0); w0 = wheel_loads(M, info, U0)
        bump = {}
        for wi in range(4):
            F = F0.copy(); F[6 * info['wheels'][wi] + 2] += K_WHEEL * 0.003       # spring base pushed up 3 mm
            U = M.solve(F); w = wheel_loads(M, info, U)
            w[wi] += K_WHEEL * 0.003                                               # spring force = k (base - node)
            bump[WNAME[wi]] = [round(v, 1) for v in w]
        o['bump_3mm'] = dict(level=[round(v, 1) for v in w0], **bump)
        # --- stresses: arm out front at the top + 0.5 kg + braking 1.5 m/s2 + 50 N bump on the carriage
        ms, _ = fk.masses(*poses['reach_front_top'])
        allm = ms + [(m, np.array([x, y, z]), 'deck') for m, x, y, z in base_parts('centre', 3.0)] + sm
        worst = {}
        for dname, a, f in (('x', (-1.5, 0, 0), (50, 0, 0)), ('y', (0, -1.5, 0), (0, 50, 0))):
            U = M.solve(load_vector(M, info, allm, acc=a, extra=[(top, np.array(f, float), np.zeros(3))]))
            s = M.forces(U)
            for tag, allow in (('ply', PLY['f_allow']), ('ext', AL_ALLOW), ('foot', AL_ALLOW), ('column', AL_ALLOW),
                               ('brace', AL_ALLOW)):
                sel = [i for i, e in enumerate(M.el) if e['tag'] == tag]
                if sel:
                    mx = max(s[i] for i in sel)
                    worst.setdefault(tag, 0); worst[tag] = max(worst[tag], mx)
            worst[f'wheels_{dname}'] = [round(v, 1) for v in wheel_loads(M, info, U)]
        o['rough_case'] = {k: (round(v / 1e6, 1) if not isinstance(v, list) else v) for k, v in worst.items()}
        o['rough_case_SF'] = {k: round((PLY['f_allow'] if k == 'ply' else AL_ALLOW) / (v * 1e6) * (2 if k == 'ply' else 1.8), 1)
                              for k, v in o['rough_case'].items() if not isinstance(v, list) and v > 0}
        R['options'][opt] = o
        print(opt, 'done', flush=True)

    # self-test 2: stiff deck -> wheel loads = rigid-body formula (equal springs, rectangle)
    M, info = build('C_frame_cross')
    for e in M.el:
        e['E'] *= 1e4; e['G'] *= 1e4
    ms, _ = fk.masses(*poses['reach_front_top'])
    U = M.solve(load_vector(M, info, ms)); wl = wheel_loads(M, info, U)
    W_ = sum(m for m, _, _ in ms) * G
    com = sum(m * np.asarray(p) for m, p, _ in ms) / sum(m for m, _, _ in ms)
    wx = 0.145; wy = B / 2 - 0.010
    hand = [W_ / 4 + W_ * com[0] * np.sign(x) / (4 * wx) + W_ * com[1] * np.sign(y) / (4 * wy) for x, y in WHEELS]
    R['self_tests']['stiff_deck_vs_formula_N'] = dict(fe=[round(v, 1) for v in wl], formula=[round(v, 1) for v in hand],
                                                     sum_fe=round(sum(wl), 1), weight=round(W_, 1))
    R['rocker'] = rocker_study(fk)
    with open(os.path.join(args.out, 'results.json'), 'w') as f:
        json.dump(R, f, indent=1)
    figure(args.out)
    print(json.dumps(R['self_tests'], indent=1))


if __name__ == '__main__':
    main()
