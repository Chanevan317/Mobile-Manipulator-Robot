"""Export the mini LEADER v1 print files (leader_cad.py) to CAD/mini_leader/:
  print_ready_stl/left_arm/<links|gears>/<NN>_<part>_left.stl, right_arm/... (mirror images), station/<NN>_<part>.stl
  print_list.csv, fasteners.csv, preview_mini_leader.png
Every part is turned so the face with the least overhang (> 45 deg) is down, and placed on the bed (z 0).
Run: python export_leader.py"""
import os, sys, csv, math, glob
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import leader_cad as L
from lib import xf, print_mesh, mesh_arrays, T, Rx, Ry, Rz
from stlio import write_stl

OUT = os.path.join(HERE, '..', '..', 'CAD', 'mini_leader')
MIR = np.diag([1.0, -1.0, 1.0, 1.0])
ARM = ['shoulder', 'upper_arm', 'forearm', 'forearm_lower', 'wrist', 'hand', 'front_plate', 'crank_a', 'crank_b',
       'rocker_a', 'rocker_b', 'finger_a', 'finger_b']
STATION = ['yoke', 'foot', 'ebox', 'ebox_lid']
GEARS = {'crank_a', 'crank_b'}                       # 26 T sectors: PETG; everything else PLA+
NOTE = {
    'shoulder': 'shoulder-pitch spigot (magnet) + shoulder-roll cup (AS5600, 2 inserts)',
    'upper_arm': 'roll spigot + elbow cup', 'forearm': 'elbow spigot + forearm-roll cup',
    'forearm_lower': 'forearm-roll spigot + wrist-pitch cup', 'wrist': 'wrist-pitch spigot + wrist-pan cup',
    'hand': 'wrist-pan spigot + rear gripper plate (5 inserts, crank_a rear bore) + 2 ears with the return-band posts',
    'front_plate': 'front gripper plate: crank_a front bore + AS5600 pocket in its front face',
    'crank_a': '26 T sector, printed stubs both sides, magnet in the front stub', 'crank_b': '26 T sector, turns on an M3 x 20 pin',
    'rocker_a': 'parallelogram rocker, M3 x 20 pin', 'rocker_b': 'parallelogram rocker, M3 x 20 pin',
    'finger_a': 'fork (2 inserts) + squeeze bar (126 mm, on the front-plate side: the grip) + return-band post',
    'finger_b': 'fork (2 inserts) + squeeze bar (126 mm, on the front-plate side: the grip) + return-band post',
    'yoke': 'both shoulder-pitch cups + sleeve round the 2020 post, clamped at any height: 2 x M5 x 10 + drop-in T-nuts',
    'foot': 'on the desk (overhangs its near edge 50 mm), 2 C-clamps; socket for the post (1 x M5 x 12 from below)',
    'ebox': 'Pico + 2 x TCA9548A, low on the post front: 2 x M5 x 10 + drop-in T-nuts; 4 inserts', 'ebox_lid': '4 x M3 x 6'}
OVER = math.cos(math.radians(45.0))


def overhang(s):
    V, F = mesh_arrays(s)
    tri = V[F]; n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); a = np.linalg.norm(n, axis=1) / 2
    nz = n[:, 2] / (2 * a + 1e-12); cz = tri[:, :, 2].mean(1)
    return float(a[(nz < -OVER) & (cz > 0.3)].sum())


def on_bed(s):
    """best of the 6 axis-aligned orientations (least overhang area), centred, bottom on z 0"""
    best = None
    for R_ in (np.eye(4), Rx(180), Rx(90), Rx(-90), Ry(90), Ry(-90)):
        r = xf(s, R_); bb = r.bounding_box(); r = r.translate((-(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2, -bb[2]))
        o = overhang(r)
        if best is None or o < best[0] - 1.0: best = (o, r)
    return best


def main():
    P, _ = L.build()
    for f in glob.glob(os.path.join(OUT, 'print_ready_stl', '**', '*.stl'), recursive=True): os.remove(f)
    rows = []
    for nm in ARM + STATION:
        ln, s = P[nm]
        sides = (('left', np.eye(4)), ('right', MIR)) if nm in ARM else (('station', np.eye(4)),)
        for side, Mx in sides:
            o, pb = on_bed(xf(s, Mx))
            V, F = print_mesh(pb)
            if nm in ARM:
                code = ARM.index(nm) + 1; sub = 'gears' if nm in GEARS else 'links'
                path = os.path.join(OUT, 'print_ready_stl', f'{side}_arm', sub, f'{code:02d}_{nm}_{side}.stl')
            else:
                code = STATION.index(nm) + 1; path = os.path.join(OUT, 'print_ready_stl', 'station', f'{code:02d}_{nm}.stl')
            os.makedirs(os.path.dirname(path), exist_ok=True); write_stl(path, V, F)
        bb = pb.bounding_box(); size = [bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]]
        rows.append(dict(file=os.path.relpath(path, OUT).replace('_right.stl', '_<side>.stl').replace('right_arm', '<side>_arm'),
                         part=nm, qty=2 if nm in ARM else 1, size_mm=' x '.join(f'{v:.0f}' for v in size),
                         fits_A1='yes' if max(size) <= 256 else 'NO', support_mm2=round(o), volume_cm3=round(s.volume() / 1000, 1),
                         material='PETG' if nm in GEARS else 'PLA+', watertight=pb.status().name == 'NoError', note=NOTE[nm]))
    with open(os.path.join(OUT, 'print_list.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    fast = [  # kind, size, length, per arm, station, where
        ('heat-set insert', 'M3', 5.7, 12 + 3 + 2 + 4, 4, 'knuckle bosses (2 per joint x 6), gripper pins 3, plate posts 2, finger forks 4; ebox 4'),
        ('socket head', 'M3', 10, 12, 0, 'knuckle friction / retaining screws (tips ride in the spigot groove)'),
        ('socket head', 'M3', 20, 3, 0, 'gripper pins: crank_b, rocker_a, rocker_b (front plate -> rear plate inserts)'),
        ('socket head', 'M3', 8, 2, 0, 'front plate onto the 2 posts'),
        ('rubber band / O-ring', '~ID 12-15', '-', 2, 0, 'return spring: finger post -> hand ear post, one per side; pick one that opens the jaws gently (~1 N)'),
        ('socket head', 'M3', 16, 4, 0, 'finger pins (crank / rocker tips), into the rear cheek inserts'),
        ('socket head', 'M3', 6, 0, 4, 'ebox lid'),
        ('socket head', 'M5', 12, 0, 1, 'foot onto the post bottom (tap the post end M5)'),
        ('socket head + drop-in T-nut', 'M5', 10, 0, 4, 'yoke clamp (2, any height) + ebox (2) on the post'),
        ('diametric magnet 6 x 2.5', '-', '-', 7, 0, 'one per knuckle spigot tip + crank_a front stub'),
        ('AS5600 module (23 x 23 mm)', '-', '-', 7, 0, 'one per joint + the pinch; check its size before printing (AS_W)'),
        ('TCA9548A I2C mux', '-', '-', 1, 0, 'one per arm (addresses 0x70 / 0x71), in the ebox'),
        ('Raspberry Pi Pico', '-', '-', 0, 1, 'reads both muxes, USB to the PC, in the ebox'),
        ('2020 extrusion', '-', L.POST_L, 0, 1, 'the post'),
        ('C-clamp', '-', '-', 0, 2, 'foot to the desk'),
        ('4-core cable ~28 AWG', '-', '1 m', 7, 0, 'one per AS5600 to the ebox')]
    with open(os.path.join(OUT, 'fasteners.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['item', 'size', 'length_mm', 'per_arm', 'station', 'total_two_arms', 'where'])
        for k, s_, l_, a, st, wh in fast: w.writerow([k, s_, l_, a, st, 2 * a + st, wh])
    for r in rows: print(f"  {r['part']:14s} {r['size_mm']:>15s} mm  support {r['support_mm2']:5d} mm2  {r['volume_cm3']:6.1f} cm3  {r['material']:5s} ok={r['watertight']}")
    render(P)


def render(P):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    def frames(q, jaw):
        W = {'torso': np.eye(4)}
        for j, par, ch, o, ax, lo, hi, s in L.CHAIN: W[ch] = W[par] @ T(*o) @ {'x': Rx, 'y': Ry, 'z': Rz}[ax](q.get(j, 0.0))
        for k, v in L.grip_frames(jaw).items(): W[k] = W['hand'] @ v
        return W
    HAND = ('hand', 'front_plate', 'crank_a', 'crank_b', 'rocker_a', 'rocker_b', 'finger_a', 'finger_b')
    views = [({}, 0.0, (15, -60), None, 'station + left arm (zero pose)'),
             (dict(shoulder_pitch=-50, shoulder_roll=10, elbow_pitch=-60, wrist_pitch=-20, wrist_pan=15), 25.0, (20, -35), None, 'reaching, handle half open'),
             ({}, 0.0, (10, -25), HAND, 'handle squeezed (closed)'), ({}, L.JAW_MAX, (10, -25), HAND, 'handle open')]
    fig = plt.figure(figsize=(16, 6.5))
    for i, (q, jaw, view, sel, ttl) in enumerate(views):
        W = frames(q, jaw); ax = fig.add_subplot(1, 4, i + 1, projection='3d'); tris, cols = [], []
        for nm, (ln, s) in P.items():
            if sel and nm not in sel: continue
            V, F = mesh_arrays(xf(s, W[ln])); t = V[F]; tris.append(t)
            c = (0.25, 0.25, 0.27) if nm in GEARS else (0.55, 0.68, 0.85) if nm in STATION else (0.88, 0.88, 0.86)
            cols += [c] * len(t)
        t = np.concatenate(tris); c = np.array(cols)
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        ax.add_collection3d(Poly3DCollection(t, facecolors=c * (0.4 + 0.6 * np.abs(n @ np.array([0.45, -0.55, 0.7])))[:, None], edgecolor='none'))
        V = t.reshape(-1, 3); lo, hi = V.min(0), V.max(0)
        ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2]); ax.set_box_aspect(tuple(hi - lo))
        ax.view_init(*view); ax.set_axis_off(); ax.set_title(ttl)
    fig.suptitle('mini leader v1 (left arm; the right one is its mirror image): white PLA+, black PETG (gear sectors), blue station')
    out = os.path.join(OUT, 'preview_mini_leader.png'); plt.subplots_adjust(0, 0, 1, 0.92, 0, 0); plt.savefig(out, dpi=80); print('picture', out)


if __name__ == '__main__':
    main()
