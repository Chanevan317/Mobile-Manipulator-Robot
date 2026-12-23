"""Export the mini arm's print files (arm_cad.py) to CAD/mini/arm/:
  print_ready_stl/<left_arm|right_arm>/<links|gears|camera>/<NN>_<part>_<left|right>.stl   one file per printed part and side, placed for
                                                  printing (bed = z 0); gears/ = every PETG part (one material per folder)
  assembly/mini_arm_left.3mf, assembly_stl/       the left arm assembled at its zero pose (torso frame), bought parts included
  print_list.csv, fasteners.csv                   what to print / buy, sizes, volumes, orientation
  preview_mini_arm.png                            picture of the left arm (from the CAD)
The right arm is the mirror image of the left (mirror in y): its files are mirrored, not just copies.
Run: python export/export_arm.py"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, csv, math
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import arm_cad as A
from lib import xf, print_mesh, T
from stlio import write_stl
from export import write_3mf

OUT = os.path.join(HERE, '..', '..', 'CAD', 'mini', 'arm')
MIR = np.diag([1.0, -1.0, 1.0, 1.0])
COL = {'print': (0.90, 0.90, 0.89), 'gear': (0.10, 0.10, 0.11), 'part': (0.72, 0.74, 0.78), 'servo': (0.10, 0.10, 0.11)}
ORDER = ['pinion_shoulder', 'shoulder_hub', 'gear40_shoulder', 'hub_ring_shoulder', 'shoulder_frame', 'pinion_roll', 'roll_pin_a',
         'roll_pin_b', 'upper_arm', 'pinion_elbow', 'forearm', 'forearm_cheek', 'gear40_elbow', 'wrist_block', 'wrist_fork', 'hand',
         'front_cover', 'crank_a', 'crank_b', 'rocker_a', 'rocker_b', 'finger_a', 'finger_b', 'finray_a', 'finray_b', 'camera_cradle',
         'elbow_washer', 'roll_sector', 'gear_washer_shoulder', 'gear_washer_elbow']
# file names (user 2026-12-18): <NN>_<part>: one running number 01..30 in build order, from the shoulder out, so the parts
# can be printed in that order while the arm is built (BUILD groups = the build guide's steps, only for the README)
BUILD = [(1, ['pinion_shoulder', 'gear40_shoulder', 'gear_washer_shoulder', 'shoulder_hub', 'hub_ring_shoulder']),   # shoulder (in the torso block)
         (2, ['shoulder_frame', 'pinion_roll']),                                                                       # roll frame
         (3, ['pinion_elbow', 'roll_sector', 'upper_arm', 'roll_pin_a', 'roll_pin_b']),                                # upper arm
         (4, ['gear40_elbow', 'gear_washer_elbow', 'forearm', 'elbow_washer', 'forearm_cheek']),                       # elbow + forearm
         (5, ['wrist_block']),                                                                                         # wrist block
         (6, ['wrist_fork']),                                                                                          # wrist fork
         (7, ['hand', 'finger_a', 'finger_b', 'crank_b', 'crank_a', 'rocker_a', 'rocker_b', 'front_cover', 'finray_a', 'finray_b']),   # hand + gripper
         (8, ['camera_cradle'])]                                                                                       # wrist camera
CHAIN = {'torso': np.eye(4)}
GEARS = {'pinion_shoulder', 'gear40_shoulder', 'pinion_roll', 'pinion_elbow', 'gear40_elbow', 'roll_sector', 'crank_a', 'crank_b',
         'gear_washer_shoulder', 'gear_washer_elbow'}           # PETG 100 %
CAMERA = {'camera_cradle'}


def folder(nm):
    return 'gears' if nm in GEARS else 'camera' if nm in CAMERA else 'links'


def code(nm):
    return f'{[k for _, ps in BUILD for k in ps].index(nm) + 1:02d}'


def chain():
    W = {'torso': np.eye(4)}
    W['shoulder'] = T(A.SHX, A.SHY, A.SHZ); W['upper_arm'] = W['shoulder'] @ T(*A.ROLL)
    W['forearm'] = W['upper_arm'] @ T(0, 0, -A.EZ); W['forearm_lower'] = W['forearm'] @ T(0, 0, -A.FR)
    W['wrist'] = W['forearm_lower'] @ T(0, 0, A.WRZ); W['hand'] = W['wrist'] @ T(0, 0, -A.PP)
    for ln, Mg in A.grip_frames(0.0).items():
        W[ln] = W['hand'] @ Mg
    return W


def on_bed(solid, up):
    """turn `solid` so `up` (link frame) points +z, centre it on x / y, bottom on z = 0"""
    u = np.asarray(up, float); Zc = np.cross(u, [1, 0, 0] if abs(u[0]) < 0.9 else [0, 1, 0]); Zc /= np.linalg.norm(Zc)
    Rm = np.eye(4); Rm[:3, :3] = np.stack([Zc, np.cross(u, Zc), u])
    s = xf(solid, Rm); bb = s.bounding_box()
    return s.translate((-(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2, -bb[2]))


def main():
    P = A.build(); F = A.frames(); W = chain()
    import glob
    for f in glob.glob(os.path.join(OUT, 'print_ready_stl', '**', '*.stl'), recursive=True):
        os.remove(f)                                          # no stale files from renamed / moved parts
    for d in [f'print_ready_stl/{a}_arm/{k}' for a in ('left', 'right') for k in ('links', 'gears', 'camera')] + ['assembly_stl', 'assembly']:
        os.makedirs(os.path.join(OUT, d), exist_ok=True)
    rows = []; asm = []
    names = [k for _, ps in BUILD for k in ps if any(nm == k for (_, nm) in P)]
    assert sorted(names) == sorted(k for k in ORDER if any(nm == k for (_, nm) in P)), 'BUILD must list every printed part once'
    for nm in names:
        (ln, _), d = next(((k, v) for k, v in P.items() if k[1] == nm))
        for side, Mx in (('left', np.eye(4)), ('right', MIR)):
            s = xf(d['solid'], Mx)
            up = np.asarray(A.UP.get(nm, (0, 0, 1)), float); up = Mx[:3, :3] @ up
            pb = on_bed(s, up)
            V, Fc = print_mesh(pb)
            fn = f'{code(nm)}_{nm}_{side}.stl'
            write_stl(os.path.join(OUT, 'print_ready_stl', f'{side}_arm', folder(nm), fn), V, Fc)   # user 2026-12-18: one folder per arm
        bb = pb.bounding_box()
        ax = A.LAYER.get(nm, '?'); axs = {'S1': 'gear axis', 'S2': 'gear axis', 'S3': 'gear axis'}.get(ax, f'layers normal to link {ax}')
        rows.append(dict(file=f'left_arm|right_arm/{folder(nm)}/{code(nm)}_{nm}_left.stl|_right.stl', part=nm, link=ln, qty_per_arm=1, qty_two_arms=2,
                         size_mm=f'{bb[3]-bb[0]:.0f} x {bb[4]-bb[1]:.0f} x {bb[5]-bb[2]:.0f}', volume_cm3=round(d['solid'].volume() / 1000, 1),
                         grams_petg_solid=round(d['solid'].volume() * A.DENS, 0), orientation=axs, note=d['note']))
    for (ln, nm), d in P.items():
        s = xf(d['solid'], W[ln]); V, Fc = print_mesh(s) if d['kind'] == 'print' else __import__('lib').mesh_arrays(s)
        tag = 'gear' if nm.startswith(('gear', 'pinion')) else d['kind']
        write_stl(os.path.join(OUT, 'assembly_stl', f'{ln}__{nm}.stl'), V, Fc)
        asm.append(dict(name=f'{ln}__{nm}', V=V, F=Fc, color=COL[tag]))
    write_3mf(os.path.join(OUT, 'assembly', 'mini_arm_left.3mf'), asm)
    with open(os.path.join(OUT, 'print_list.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    agg = {}
    for x in A.FASTENERS:
        k = (x['kind'], x['size'], x['length']); agg.setdefault(k, [0, []]); agg[k][0] += x['qty']; agg[k][1].append(x['note'])
    with open(os.path.join(OUT, 'fasteners.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['kind', 'size', 'length_mm', 'qty_per_arm', 'qty_two_arms', 'where'])
        for (k, s_, L), (q, notes) in sorted(agg.items()):
            w.writerow([k, s_, L, q, 2 * q, '; '.join(notes)])
    print(f'{len(rows)} printed parts x 2 sides -> {OUT}')
    for r in rows: print(f"  {r['part']:18s} {r['size_mm']:>14s} mm  {r['volume_cm3']:6.1f} cm3  {r['orientation']}")
    render(P, W)


def render(P, W):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    from lib import mesh_arrays
    fig = plt.figure(figsize=(12, 9))
    for k, (el, az, ttl) in enumerate(((15, -35, 'front, from the left'), (15, 145, 'back, from the torso side'), (5, -90, 'side (outer face)'))):
        ax = fig.add_subplot(1, 3, k + 1, projection='3d'); allv = []
        for (ln, nm), d in P.items():
            if ln == 'torso' and d['kind'] != 'print': continue
            V, Fc = mesh_arrays(xf(d['solid'], W[ln])); allv.append(V)
            tag = 'gear' if nm.startswith(('gear', 'pinion')) else d['kind']
            c = {'print': '#e6e6e2', 'gear': '#2a2a2e', 'part': '#b7bcc6', 'servo': '#1c1c1f'}[tag]
            pc = Poly3DCollection(V[Fc], facecolor=c, edgecolor='none', alpha=1.0); pc.set_sort_zpos(None)
            ls = np.cross(V[Fc][:, 1] - V[Fc][:, 0], V[Fc][:, 2] - V[Fc][:, 0]); n = ls / (np.linalg.norm(ls, axis=1)[:, None] + 1e-9)
            sh = 0.55 + 0.45 * np.clip(n @ np.array([0.4, -0.5, 0.75]), 0, 1)
            base = np.array(matplotlib.colors.to_rgb(c)); pc.set_facecolor(np.clip(base[None] * sh[:, None], 0, 1)); ax.add_collection3d(pc)
        V = np.vstack(allv); lo, hi = V.min(0), V.max(0)
        ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2])
        ax.view_init(el, az); ax.set_box_aspect(tuple(hi - lo), zoom=1.0); ax.set_axis_off(); ax.set_title(ttl)
    fig.suptitle('mini arm (left), print CAD at the zero pose: white = printed, black = servos / gears, grey = bearings / rail')
    out = os.path.join(OUT, 'preview_mini_arm.png'); plt.subplots_adjust(0, 0, 1, 0.93, 0, 0); plt.savefig(out, dpi=90); print('picture', out)


if __name__ == '__main__':
    if '--render' in sys.argv:
        render(A.build(), chain())
    else:
        main()
