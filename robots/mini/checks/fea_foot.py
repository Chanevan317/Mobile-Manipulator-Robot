"""Voxel FEA of the leader's foot plate (leader_cad.foot_plate), PLA+, printed flat (layers normal to z).
Material as fea_head.py: E 3200 MPa, strength 38 MPa in the layers, 19 MPa across them; creep: keep sustained stress
under 25 % of that.

Model (2026-12-28, sliding post): the post goes THROUGH the plate's square hole and is held by 4 metal L brackets UNDER
the plate (not in the mesh). The post's bending moment M becomes a couple between the hole wall (push P + the shear, on
the side the post leans to) and the bracket on the other side, 21 mm lower (P = M / 21). That bracket's vertical leg is
pushed outward 14 mm under the plate: it pries, its M5 is pulled (T = 14 P / 10)
and its inner corner presses UP on the plate's underside next to the hole. The screw goes DOWN from the top, so its
pull is a push on the top face under a 20 mm fender washer. The plate is held only where the C-clamps
press (both faces of the 2 pad spots); pushing BACK, the plate also rests on the desk edge (a 6 mm band under x 90..96).
Loads: a person leaning on the leader, 20 N sideways at the shoulder axes (496 mm over the plate) in 3 directions,
a 50 N hard shove forward, and the station's own weight (1.4 kg, centre 30 mm in front of the post) as sustained.
Also prints the tilt of the plate under the post -> movement at the shoulders (+ the 2020 post's own bending).
Run (from robots/mini): python checks/fea_foot.py [voxel mm, default 1.0; 2.0 runs in ~2 min]. FEA_WHERE=1 prints
where the peak stresses are."""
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
LEVER = 21.0                                     # hole wall centre (z0 + 7) to the bracket push (z0 - 14)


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

    def floor(dx, dy):       # top face under the 20 mm fender washer (the screw head is pulled down onto it), side (dx, dy)
        c = np.array([px + dx * 22.0, py + dy * 22.0])
        d = np.hypot(X[nodes, 0] - c[0], X[nodes, 1] - c[1])
        return nodes[near(X[nodes, 2], z1) & (d <= 10.0)]

    def corner(dx, dy):      # underside strip where the bracket's inner corner presses up (r 10..14, 20 wide)
        a = (X[nodes, 0] - px) * dx + (X[nodes, 1] - py) * dy
        b = np.abs((X[nodes, 0] - px) * dy - (X[nodes, 1] - py) * dx)
        return nodes[near(X[nodes, 2], z0) & (a >= L.POST_HOLE - 0.5) & (a <= 14.0) & (b <= 10.0)]

    def wall(dx, dy):        # hole wall the post pushes on (direction of the shove)
        a = (X[nodes, 0] - px) * dx + (X[nodes, 1] - py) * dy
        b = np.abs((X[nodes, 0] - px) * dy - (X[nodes, 1] - py) * dx)
        return nodes[(np.abs(a - L.POST_HOLE) < 0.8 * h) & (b <= 10.0)]

    # (label, push N, push direction (x, y), sustained?)  push at the shoulders; 'down' = weight
    cases = [('lean forward 20 N', 20.0, (1, 0), False), ('lean back 20 N', 20.0, (-1, 0), False),
             ('lean sideways 20 N', 20.0, (0, 1), False), ('hard shove forward 50 N', 50.0, (1, 0), False),
             ('own weight 1.4 kg (sustained)', None, (1, 0), True)]
    for lab, F, (dx, dy), sus in cases:
        if F is None:
            W = 1.4 * 9.81; Mo = W * 30.0; Fh = 0.0
        else:
            W = 0.0; Mo = F * H_SH; Fh = F
        P = Mo / LEVER; T = P * 14.0 / 10.0
        up, dn, rw = floor(-dx, -dy), corner(-dx, -dy), wall(dx, dy)     # pushing +d: the post presses the -d bracket below
        Fn = np.zeros((len(X), 3))
        Fn[up, 2] -= T / len(up); Fn[dn, 2] += T / len(dn)
        if W: Fn[wall(dx, dy), 2] -= W / len(rw)                         # weight: via the brackets / hole, roughly here
        Fn[rw, 0] += (P + Fh) * dx / len(rw); Fn[rw, 1] += (P + Fh) * dy / len(rw)
        cb = corner(-dx, -dy); Fn[cb, 0] -= P * dx / len(cb); Fn[cb, 1] -= P * dy / len(cb)   # bracket's push back (friction)
        fix = np.unique(np.r_[pads, edge]) if (dx, dy) == (-1, 0) else pads
        m.factor(fix, method='direct'); u = m.solve(Fn); S = m.stress(u)
        vm = VF.von_mises(S)
        il = np.sqrt(np.maximum(S[:, 2], 0) ** 2 + 3 * (S[:, 3] ** 2 + S[:, 4] ** 2))   # across the layers (z)
        p = lambda a: np.percentile(a, 99)
        sfm = min(S_IN / vm.max(), S_ACROSS / max(il.max(), 1e-9)); sf99 = min(S_IN / p(vm), S_ACROSS / max(p(il), 1e-9))
        # tilt under the post: z difference between the lifting and pressing bracket areas
        tilt = (u[floor(dx, dy), 2].mean() - u[up, 2].mean()) / (2 * 22.0)
        post = (Fh * H_SH ** 3 / (3 * E_ALU * I_2020)) if Fh else 0.0
        line = (f'  {lab:30s} hole push {P:5.0f} N, bolt pull {T:5.0f} N | vM 99% {p(vm):5.2f} max {vm.max():5.2f} | across 99% {p(il):5.2f} '
                f'max {il.max():5.2f} MPa | SF 99% {sf99:5.1f} worst {sfm:5.1f}')
        if sus: line += f' | creep SF {sfm * CREEP:4.1f}'
        if os.environ.get('FEA_WHERE'):
            for nm_, arr in (('vM', vm), ('across', il)):
                i = int(np.argmax(arr)); c = X[m.conn[i]].mean(0); print(f'    max {nm_} at x {c[0]:.0f} y {c[1]:.0f} z {c[2]:.0f} (post x {px:.0f}, plate z {z0:.0f}..{z1:.0f})')
        print(line + f' | plate tilt {np.degrees(abs(tilt)):.2f} deg -> shoulders move {abs(tilt) * H_SH:.1f} mm'
              f' (+ post bends {post:.1f} mm)', flush=True)


if __name__ == '__main__':
    main()
