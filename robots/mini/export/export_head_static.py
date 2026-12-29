"""Export the mini STATIC head's print files (head_static_cad.py) to CAD/mini/head_static/:
  print_ready_stl/<NN>_<part>.stl   placed for printing (bed = z 0), PLA+
  print_list.csv, fasteners.csv, preview_head_static.png
Orientation per part: the flat orientation with the least support (check_print's support check, no trapped support),
unless fixed in PARTS. Run: python export/export_head_static.py"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401
import os, sys, csv
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import head_static_cad as HS
import check_print as CP
import export_arm as E
import export_head as EH
from lib import print_mesh, mesh_arrays
from stlio import write_stl

OUT = os.path.join(HERE, '..', '..', 'CAD', 'mini', 'head_static')
PARTS = [('anchor', 'anchor', None, 'dummy pan servo: goes in the torso sleeve instead of the pan servo'),
         ('neck_static', 'neck_static', None, 'foot + riser + tilt-axis cylinder with 8 M3 inserts: the camera fork bolts on at 50 deg')]


def main():
    P = HS.build()
    os.makedirs(os.path.join(OUT, 'print_ready_stl'), exist_ok=True)
    for f in os.listdir(os.path.join(OUT, 'print_ready_stl')): os.remove(os.path.join(OUT, 'print_ready_stl', f))
    rows = []
    for i, (key, fn, fix, note) in enumerate(PARTS, 1):
        s = P[key]['solid']; score = {}
        for k, u in EH.UPS.items():
            bb = E.on_bed(s, u).bounding_box(); size = (bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2])
            if max(size) > EH.A1: continue
            score[k] = (CP.check(fn, s, np.array(u, float)), size)
        print(f'{fn}: ' + '  '.join(f'{k} {v[0]["total"]:.0f} mm2{" (TRAPPED %.0f)" % v[0]["trapped"] if v[0]["trapped"] > 20 else ""}' for k, v in score.items()), flush=True)
        k = fix or min(score, key=lambda k: (score[k][0]['trapped'] > 20, score[k][0]['total']))
        r, size = score[k]
        V, F = print_mesh(E.on_bed(s, EH.UPS[k])); out = f'{i:02d}_{fn}.stl'
        write_stl(os.path.join(OUT, 'print_ready_stl', out), V, F)
        rows.append(dict(file=out, part=fn, qty=1, size_mm=' x '.join(f'{v:.0f}' for v in size), up=k, support_mm2=round(r['total']),
                         trapped_mm2=round(r['trapped']), volume_cm3=round(s.volume() / 1000, 1), grams=round(s.volume() / 1000 * EH.DENS),
                         material='PLA+', note=note))
    with open(os.path.join(OUT, 'print_list.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    with open(os.path.join(OUT, 'fasteners.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['kind', 'size', 'length_mm', 'qty', 'where'])
        w.writerows([['screw (servo case type)', 'M2', 6, 2, 'anchor from below into its 2 floor holes (the pan servo\'s 2 lower screws, same holes)'],
                     ['SHCS / pan head', 'M2', 16, 2, 'static neck foot down through the torso\'s 2 top holes into the anchor (buy: not in the servo kits)'],
                     ['heat-set insert', 'M3', '', 8, 'static neck: 4 in each end of the tilt-axis cylinder (the fork screws go in here)'],
                     ['SHCS', 'M3', 6, 8, 'camera fork onto the static neck (the same 8 that hold it on the tilt servo)'],
                     ['(head)', '', '', 1, 'the pan / tilt head\'s 02_camera_fork with the Gemini 2 on it: reused as it is']])
    for r in rows: print(f"  {r['file']:22s} {r['size_mm']:>12s} mm  up {r['up']}  support {r['support_mm2']} mm2  trapped {r['trapped_mm2']}  {r['grams']} g")
    render(P)


def render(P):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    col = {'anchor': '#d8c79f', 'neck_static': '#e6e6e2', 'camera_fork': '#9fb8d8', 'gemini2': '#3a3a3e', 'usb_plug': '#202022'}
    fig = plt.figure(figsize=(14, 6))
    for k, (el, az, ttl) in enumerate(((15, -40, 'front left'), (5, -90, 'from the side'), (20, 150, 'from behind'))):
        ax = fig.add_subplot(1, 3, k + 1, projection='3d'); allv = []
        for key, c in col.items():
            V, Fc = mesh_arrays(P[key]['solid']); allv.append(V)
            n = np.cross(V[Fc][:, 1] - V[Fc][:, 0], V[Fc][:, 2] - V[Fc][:, 0]); n /= (np.linalg.norm(n, axis=1)[:, None] + 1e-9)
            sh = 0.55 + 0.45 * np.clip(n @ np.array([0.4, -0.5, 0.75]), 0, 1)
            pc = Poly3DCollection(V[Fc], edgecolor='none'); pc.set_facecolor(np.clip(np.array(matplotlib.colors.to_rgb(c))[None] * sh[:, None], 0, 1)); ax.add_collection3d(pc)
        V = np.vstack(allv); lo, hi = V.min(0), V.max(0)
        ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2]); ax.view_init(el, az); ax.set_box_aspect(tuple(hi - lo)); ax.set_axis_off(); ax.set_title(ttl)
    fig.suptitle('mini static head: white = static neck (foot on the torso top), tan = anchor (under the top wall, in the pan servo\'s place),\nblue = the pan / tilt head\'s camera fork (reused), black = Gemini 2 (50 deg down)')
    out = os.path.join(OUT, 'preview_head_static.png'); plt.subplots_adjust(0, 0, 1, 0.92, 0, 0); plt.savefig(out, dpi=90); print('picture', out)


if __name__ == '__main__':
    main()
