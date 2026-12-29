"""Export the mini LEADER (v2) print files (leader_cad.py) to CAD/mini/leader/:
  print_ready_stl/left_arm/<links|gears>/<NN>_<part>_left.stl, right_arm/... (mirror images), station/<NN>_<part>.stl
  print_list.csv, fasteners.csv, preview_mini_leader.png
Every part is turned so the face with the least overhang (> 45 deg) is down, and placed on the bed (z 0).
Run: python export/export_leader.py"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, csv, math, glob
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import leader_cad as L
import printable as PR
from lib import xf, print_mesh, mesh_arrays, T, Rx, Ry, Rz
from stlio import write_stl

OUT = os.path.join(HERE, '..', '..', 'CAD', 'mini', 'leader')
MIR = np.diag([1.0, -1.0, 1.0, 1.0])
ARM = ['shoulder', 'upper_arm', 'forearm', 'forearm_lower', 'wrist', 'hand', 'front_plate', 'crank_a', 'crank_b',
       'rocker_a', 'rocker_b', 'finger_a', 'finger_b', 'spacer']
STATION = ['yoke', 'case', 'case_lid', 'foot', 'cap', 'case_clip', 'knob']   # 'case_clip': 8, holding the case modules        # 'cap': the encoder cap, same part everywhere: 7 per arm
GEARS = {'crank_a', 'crank_b'}                       # 26 T sectors: PETG; everything else PLA+
NOTE = {
    'shoulder': 'shoulder-pitch spigot (magnet) + shoulder-roll cup (encoder pocket, 2 inserts) + cable channel (6 cables)',
    'upper_arm': 'roll spigot + elbow cup + cable channel (5)', 'forearm': 'elbow spigot + forearm-roll cup + cable channel (4)',
    'forearm_lower': 'forearm-roll spigot + wrist-pitch cup + cable channel (3)', 'wrist': 'wrist-pitch spigot + wrist-pan cup + cable channel (2)',
    'hand': 'wrist-pan spigot + rear gripper plate (5 inserts, crank_a rear bore) + 2 ears with the return-band posts',
    'front_plate': 'front gripper plate: crank_a front bore + encoder pocket in its front face + cable bridge to the wrist-pan knuckle',
    'crank_a': '26 T sector, printed stubs both sides, magnet in the front stub', 'crank_b': '26 T sector, turns on an M3 x 20 pin',
    'rocker_a': 'parallelogram rocker, M3 x 20 pin', 'rocker_b': 'parallelogram rocker, M3 x 20 pin',
    'finger_a': 'fork (2 inserts) + handle bar (finger_b: thumb ring (inner bar); finger_a: 4-finger loop), front-plate side + return-band post',
    'finger_b': 'fork (2 inserts) + handle bar (finger_b: thumb ring (inner bar); finger_a: 4-finger loop), front-plate side + return-band post',
    'yoke': 'frame: both shoulder-pitch cups + bar + sleeve at the 2020 post top (2 x M5 x 10 + drop-in T-nuts) + 4 inserts for the case; prints on its back',
    'case': 'electronics case (Pico standoffs, module pads + clip bosses, 4 lid inserts, zip-tie bars), 4 x M3 x 8 into the yoke; prints on its back wall',
    'spacer': 'spacer between the gripper plates (2 per arm), on an M3 x 20',
    'case_lid': 'case lid, 4 x M3 x 6',
    'case_clip': 'module clip (8): holds the TCA9548As (2 each), the AMS1117 (2) and the power strip (2) on their pads, 1 x M2 x 6 each',
    'foot': 'foot plate (14 mm): the post slides through its square hole; 4 metal L brackets under it (M5 x 25 down from the top, fender washers); tongue over the desk edge with 2 ribs; 2 C-clamps on the ears',
    'knob': 'height-lock knob (2): M5 x 60 hex bolt head in the hex pocket, long stem onto the side bracket; prints pocket end down',
    'cap': 'encoder cap (14: 7 per arm): presses the AS5600 board into its pocket, 2 x M2 x 6; the cable leaves through a rim notch'}
OVER = math.cos(math.radians(45.0))


def overhang(s):
    V, F = mesh_arrays(s)
    tri = V[F]; n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); a = np.linalg.norm(n, axis=1) / 2
    nz = n[:, 2] / (2 * a + 1e-12); cz = tri[:, :, 2].mean(1)
    return float(a[(nz < -OVER) & (cz > 0.3)].sum())


def on_bed(s, up=None):
    """the part's print direction (leader_cad.print_up: the support-free parts were shaped for it), else the best of
    the 6 axis-aligned orientations; centred, bottom on z 0. Returns (support mm2 by the layer check, part)"""
    best = None
    rots = [L.print_rot(up)] if up is not None else [np.eye(4), Rx(180), Rx(90), Rx(-90), Ry(90), Ry(-90)]
    for R_ in rots:
        r = xf(s, R_); bb = r.bounding_box(); r = r.translate((-(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2, -bb[2]))
        o = PR.check(r)['support']
        key = (round(o / 25.0), r.bounding_box()[5])           # least support (25 mm2 steps: slivers), then the lowest
        if best is None or key < best[0]: best = (key, o, r)
    return best[1:]


def main():
    P, _ = L.build()
    for f in glob.glob(os.path.join(OUT, 'print_ready_stl', '**', '*.stl'), recursive=True): os.remove(f)
    rows = []
    for nm in ARM + STATION:
        ln, s = P['cap_shoulder_roll'] if nm == 'cap' else ('torso', L.case_clip()) if nm == 'case_clip' else P[nm]
        sides = (('left', np.eye(4)), ('right', MIR)) if nm in ARM else (('station', np.eye(4)),)
        up = L.print_up(nm, ln); sup = {}
        for side, Mx in sides:
            o, pb = on_bed(xf(s, Mx), None if up is None else Mx[:3, :3] @ np.asarray(up, float))
            sup[side] = o
            V, F = print_mesh(pb)
            if nm in ARM:
                code = ARM.index(nm) + 1; sub = 'gears' if nm in GEARS else 'links'
                path = os.path.join(OUT, 'print_ready_stl', f'{side}_arm', sub, f'{code:02d}_{nm}_{side}.stl')
            else:
                code = STATION.index(nm) + 1; path = os.path.join(OUT, 'print_ready_stl', 'station', f'{code:02d}_{nm}.stl')
            os.makedirs(os.path.dirname(path), exist_ok=True); write_stl(path, V, F)
        bb = pb.bounding_box(); size = [bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]]
        rows.append(dict(file=os.path.relpath(path, OUT).replace('_right.stl', '_<side>.stl').replace('right_arm', '<side>_arm'),
                         part=nm, qty=4 if nm == 'spacer' else 2 if nm in ARM or nm == 'knob' else 14 if nm == 'cap' else len(L.clip_spots()) if nm == 'case_clip' else 1, size_mm=' x '.join(f'{v:.0f}' for v in size),
                         fits_A1='yes' if max(size) <= 256 else 'NO', support_mm2=round(max(sup.values())), volume_cm3=round(s.volume() / 1000, 1),
                         material='PETG' if nm in GEARS else 'PLA+', watertight=pb.status().name == 'NoError', note=NOTE[nm]))
    with open(os.path.join(OUT, 'print_list.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    fast = [  # kind, size, length, per arm, station, where
        ('heat-set insert', 'M3', 5.7, 10 + 3 + 2 + 4, 4 + 4 + 4, 'per arm: knuckle bosses (2 per cup x 5 links), gripper pins 3 + spacer screws 2 (rear plate), finger forks 4; station: the 2 shoulder cups 4, yoke front (case) 4, case lid 4'),
        ('socket head', 'M3', 10, 12, 0, 'knuckle friction / retaining screws (tips ride in the spigot groove)'),
        ('socket head', 'M3', 20, 5, 0, 'gripper pins: crank_b, rocker_a, rocker_b + the 2 spacers (front plate -> rear plate inserts)'),
        ('socket head', 'M3', 8, 0, 4, 'case onto the yoke (from inside the case)'),
        ('socket head', 'M3', 16, 4, 0, 'finger pins (crank / rocker tips), into the rear cheek inserts'),
        ('socket head', 'M3', 6, 0, 4, 'case lid'),
        ('self-tapping (SO-100 servo case screw)', 'M2', 6, 14, 4 + 8, 'encoder caps (2 each, 7 per arm); Pico onto its 4 standoffs; 8 module clips'),
        ('socket head + drop-in T-nut', 'M5', 10, 0, 2, 'yoke clamp at the post top (2, set once)'),
        ('hex-head bolt (DIN 933) + drop-in T-nut', 'M5', 60, 0, 2, 'height lock: through the 2 knobs and the side brackets into the post (knob turns the bolt)'),
        ('socket head', 'M5', 25, 0, 4, 'foot brackets: down through the plate slots and the bracket leg under it'),
        ('fender washer', 'M5', '-', 0, 4, 'under the 4 bracket screw heads on top of the plate (20 mm outside)'),
        ('hex nut', 'M5', '-', 0, 4, 'under each bracket leg (+ a plain washer if you have one)'),
        ('L bracket, 20-series cast aluminium (20 x 20 x 20, one 5.5 mm hole per leg)', '-', '-', 0, 4, 'under the foot plate, one per post face; side 2 hold the post (knobs), front / back 2 are stops'),
        ('rubber band / O-ring', '~ID 12-15', '-', 2, 0, 'return spring: finger post -> hand ear post, one per side; pick one that opens the jaws gently (~1 N)'),
        ('AS5600 encoder board (common 23 x 23 module)', '23 x 23 (measured 2026-12-29)', '-', 7, 0, 'one per joint + the pinch; DIR wired to GND; holes ~16 mm apart, not used (the printed cap holds the board)'),
        ('diametric magnet 6 x 2.5', '-', '-', 7, 0, 'spigot tips + crank_a stub; bought separately (press fit in a 6.2 x 2.6 hole)'),
        ('TCA9548A I2C mux module', '32 x 21 ASSUMED', '-', 0, 2, 'one per arm (0x70 / 0x71), in the case, 2 clips each'),
        ('Raspberry Pi Pico / Pico 2 (no Wi-Fi)', '51 x 21', '-', 0, 1, 'in the case, 4 x M2 x 6; micro-USB down through the floor'),
        ('AMS1117-3.3 module', '25 x 11 ASSUMED', '-', 0, 1, '3.3 V for the 14 encoders + muxes, from the Pico VBUS (5 V); 2 clips'),
        ('perfboard strip', '2 x 15 holes (42 x 10)', '-', 0, 1, '3.3 V / GND bus for the 14 encoder cables; 2 clips'),
        ('micro-USB cable', '-', '1.5 m', 0, 1, 'Pico to the PC, down the post'),
        ('4-core cable, 26-28 AWG, outer dia <= 3.0 mm', '-', '~0.6 m avg', 7, 0, 'one per encoder, inside the link channels to the case (~4.5 m per arm)'),
        ('2020 extrusion, stock length (no cutting)', '-', L.POST_L, 0, 1, 'the post'),
        ('C-clamp, 2-3 inch, throat >= 50 mm', '-', '-', 0, 2, 'foot ears to the desk'),
        # controls (leader_controls.py, 2026-12-24): all bought ready-made
        ('USB foot pedal, HID keyboard type (plug and play), must report press AND release', 'one 3-pedal unit + 1 single, or 4 singles', '-', 0, 4, 'HOLD, EPISODE, LIFT DOWN, LIFT UP; into the PC (USB)'),
        ('22 mm mushroom e-stop in its own box, latching (twist to release), 2 NC contacts (or 1 NC + an extra NC block)', '-', '-', 0, 1, 'on the desk: cuts the 7.5 V lines of both follower supplies'),
        ('2-core cable, 1.0 mm2 (18 AWG)', '-', '2 x 1.5 m', 0, 2, 'each supply\'s 7.5 V + line through the e-stop and back')]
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
