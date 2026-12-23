"""Voxel FEA of the leader's foot plate (leader_cad.foot_plate), PLA+, printed flat (layers normal to z).
Material as fea_head.py: E 3200 MPa, strength 38 MPa in the layers, 19 MPa across them; creep: keep sustained stress
under 25 % of that.

Conservative model: the 4 metal L brackets are NOT in the mesh. Each load case turns the post's bending moment into a
bolt pull T on one nut-channel roof (the bracket on the side that lifts) and an equal push on the opposite bracket's
foot area, T = M / lever (lever: bolt at 22 mm to the push centroid at -20 mm from the post axis, 42 mm). The shear
goes into the post recess walls. The plate is held only where the C-clamps press (both faces of the 2 pad spots);
pushing BACK, the plate also rests on the desk edge (a 6 mm band under x 90..96).
Loads: a person leaning on the leader, 20 N sideways at the shoulder axes (496 mm over the plate) in 3 directions,
a 50 N hard shove forward, and the station's own weight (1.4 kg, centre 30 mm in front of the post) as sustained.
Also prints the tilt of the plate under the post -> movement at the shoulders (+ the 2020 post's own bending).
Run (from robots/mini): python checks/fea_foot.py [voxel mm, default 1.0]"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, time
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'mobile_manipulator_description', 'generator'))
import voxel_fea as VF
import leader_cad as L

E_PLA, S_IN, S_ACROSS, CREEP = 3200.0, 38.0, 19.0, 0.25
E_ALU, I_2020 = 69000.0, 6900.0                  # 2020 profile, mm4 (typical datasheet ~0.69 cm4)
h = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
H_SH = 140.0 - (L.TABLE_Z + L.FOOT_T)            # shoulder axes over the plate top, mm
LEVER = 22.0 + 20.0


def main():
    t0 = time.time()
    s = L.foot_plate(); o = tuple(np.array(s.bounding_box()[:3]) - 2 * h)
    v = VF.voxelize(s, h, o); m = VF.Model(v, h, o, E=E_PLA); X = m.xyz; nodes = np.unique(m.conn)
    z0, z1 = L.TABLE_Z, L.TABLE_Z + L.FOOT_T
    near = lambda a, b: np.abs(a - b) < 0.6 * h
    pads = nodes[(np.hypot(X[nodes, 0] - L.CLAMP_PAD[0], np.abs(X[nodes, 1]) - L.CLAMP_PAD[1]) <= L.CLAMP_PAD[2])
                 & (near(X[nodes, 2], z0) | (X[nodes, 2] >= z1 - 1.0 - 0.6 * h) & (X[nodes, 2] <= z1 + 0.6 * h))]
    edge = nodes[near(X[nodes, 2], z0) & (X[nodes, 0] >= L.DESK_X) & (X[nodes, 0] <= L.DESK_X + 6.0)]
    print(f'foot plate: h {h} mm, {len(v)} voxels ({len(v) * h ** 3 / 1000:.0f} cm3, CAD {s.volume() / 1000:.0f}), '
          f'clamp nodes {len(pads)}, desk-edge nodes {len(edge)} ({time.time() - t0:.0f} s)')
    px, py = L.POST_X, 0.0

    def roof(dx, dy):        # nut channel roof (where the nut pulls up) of the bracket on side (dx, dy)
        c = np.array([px + dx * 22.0, py + dy * 22.0])
        d = np.hypot(X[nodes, 0] - c[0], X[nodes, 1] - c[1])
        return nodes[near(X[nodes, 2], z0 + 5.0) & (d <= 5.5)]

    def foot(dx, dy):        # top-face area under the bracket's horizontal leg (r 10..30, 20 wide)
        a = (X[nodes, 0] - px) * dx + (X[nodes, 1] - py) * dy
        b = np.abs((X[nodes, 0] - px) * dy - (X[nodes, 1] - py) * dx)
        return nodes[near(X[nodes, 2], z1) & (a >= 10.0) & (a <= 30.0) & (b <= 10.0)]

    def recess(dx, dy):      # recess wall the post pushes on (direction of the shove)
        a = (X[nodes, 0] - px) * dx + (X[nodes, 1] - py) * dy
        b = np.abs((X[nodes, 0] - px) * dy - (X[nodes, 1] - py) * dx)
        return nodes[(np.abs(a - 10.3) < 0.8 * h) & (b <= 10.0) & (X[nodes, 2] >= z1 - L.POST_REC - 0.6 * h)]

    # (label, push N, push direction (x, y), sustained?)  push at the shoulders; 'down' = weight
    cases = [('lean forward 20 N', 20.0, (1, 0), False), ('lean back 20 N', 20.0, (-1, 0), False),
             ('lean sideways 20 N', 20.0, (0, 1), False), ('hard shove forward 50 N', 50.0, (1, 0), False),
             ('own weight 1.4 kg (sustained)', None, (1, 0), True)]
    for lab, F, (dx, dy), sus in cases:
        if F is None:
            W = 1.4 * 9.81; Mo = W * 30.0; Fh = 0.0
        else:
            W = 0.0; Mo = F * H_SH; Fh = F
        T = Mo / LEVER
        up, dn, rw = roof(-dx, -dy), foot(dx, dy), recess(dx, dy)      # pushing +d: the -d bracket lifts, +d presses
        Fn = np.zeros((len(X), 3))
        Fn[up, 2] += T / len(up); Fn[dn, 2] -= (T + W) / len(dn)
        if Fh: Fn[rw, 0] += Fh * dx / len(rw); Fn[rw, 1] += Fh * dy / len(rw)
        fix = np.unique(np.r_[pads, edge]) if (dx, dy) == (-1, 0) else pads
        m.factor(fix, method='direct'); u = m.solve(Fn); S = m.stress(u)
        vm = VF.von_mises(S)
        il = np.sqrt(np.maximum(S[:, 2], 0) ** 2 + 3 * (S[:, 3] ** 2 + S[:, 4] ** 2))   # across the layers (z)
        p = lambda a: np.percentile(a, 99)
        sfm = min(S_IN / vm.max(), S_ACROSS / max(il.max(), 1e-9)); sf99 = min(S_IN / p(vm), S_ACROSS / max(p(il), 1e-9))
        # tilt under the post: z difference between the lifting and pressing bracket areas
        tilt = (u[up, 2].mean() - u[dn, 2].mean()) / (2 * 22.0)
        post = (Fh * H_SH ** 3 / (3 * E_ALU * I_2020)) if Fh else 0.0
        line = (f'  {lab:30s} bolt pull {T:5.0f} N | vM 99% {p(vm):5.2f} max {vm.max():5.2f} | across 99% {p(il):5.2f} '
                f'max {il.max():5.2f} MPa | SF 99% {sf99:5.1f} worst {sfm:5.1f}')
        if sus: line += f' | creep SF {sfm * CREEP:4.1f}'
        print(line + f' | plate tilt {np.degrees(abs(tilt)):.2f} deg -> shoulders move {abs(tilt) * H_SH:.1f} mm'
              f' (+ post bends {post:.1f} mm)', flush=True)


if __name__ == '__main__':
    main()
