"""Export the mini head's print files (head_cad.py, v5) to CAD/mini/head/:
  print_ready_stl/<NN>_<part>.stl   placed for printing (bed = z 0), PLA+
  print_list.csv, fasteners.csv, preview_head.png
Every part fits the Bambu A1 (256 mm cube). Orientation per part: given in PARTS (strength, from fea_head.py) or, if None,
the flat orientation with the least support (check_print's support check, no trapped support allowed).
Run: python export/export_head.py"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, csv
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import head_cad as HC
import check_print as CP
import export_arm as E
from lib import print_mesh, mesh_arrays
from stlio import write_stl

OUT = os.path.join(HERE, '..', '..', 'CAD', 'mini', 'head')
A1, DENS = 256.0, 1.24 * 0.80
UPS = {'+x': (1, 0, 0), '-x': (-1, 0, 0), '+y': (0, 1, 0), '-y': (0, -1, 0), '+z': (0, 0, 1), '-z': (0, 0, -1)}
PARTS = [(('neck', 'neck'), 'neck', None, 'disc on the pan horn + riser + tilt-servo clamp'),
         (('head', 'camera_fork'), 'camera_fork', None, 'fork on both tilt-servo horns + L seat for the Gemini 2')]


def main(fixed=None):
    fixed = fixed or {}
    P = HC.build()
    os.makedirs(os.path.join(OUT, 'print_ready_stl'), exist_ok=True)
    for f in os.listdir(os.path.join(OUT, 'print_ready_stl')): os.remove(os.path.join(OUT, 'print_ready_stl', f))
    rows = []
    for i, (key, fn, fix, note) in enumerate(PARTS, 1):
        s = P[key]['solid']; score = {}
        for k, u in UPS.items():
            bb = E.on_bed(s, u).bounding_box(); size = (bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2])
            if max(size) > A1: continue
            score[k] = (CP.check(fn, s, np.array(u, float)), size)
        print(f'{fn}: ' + '  '.join(f'{k} {v[0]["total"]:.0f} mm2{" (TRAPPED %.0f)" % v[0]["trapped"] if v[0]["trapped"] > 20 else ""}' for k, v in score.items()), flush=True)
        k = fixed.get(fn, fix) or min(score, key=lambda k: (score[k][0]['trapped'] > 20, score[k][0]['total']))
        r, size = score[k]
        V, F = print_mesh(E.on_bed(s, UPS[k])); out = f'{i:02d}_{fn}.stl'
        write_stl(os.path.join(OUT, 'print_ready_stl', out), V, F)
        rows.append(dict(file=out, part=fn, qty=1, size_mm=' x '.join(f'{v:.0f}' for v in size), up=k, support_mm2=round(r['total']),
                         trapped_mm2=round(r['trapped']), volume_cm3=round(s.volume() / 1000, 1), grams=round(s.volume() / 1000 * DENS),
                         material='PLA+', note=note))
    with open(os.path.join(OUT, 'print_list.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    with open(os.path.join(OUT, 'fasteners.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['kind', 'size', 'length_mm', 'qty', 'where'])
        w.writerows([['SHCS', 'M3', 6, 4, 'neck onto the pan servo horn (through the channels, before the tilt servo goes in)'],
                     ['SHCS', 'M3', 6, 8, 'camera fork onto both tilt-servo horns (4 + 4)'],
                     ['SHCS', 'M3', 10, 2, 'Gemini 2 onto the fork back plate (8 mm; its 2 back threads, max 3 mm deep: heads sit 1 mm sunk)'],
                     ['servo case screws', 'M2 x 6 (servo kit)', '', 4, 'tilt servo in the neck clamp'],
                     ['tripod screw', '1/4-20 UNC', '5/16" (8 mm)', 1, 'camera bottom through the 4 mm seat plate: 4 mm into the camera (max 5), no longer'],
                     ['cable', '90 deg USB-C', '', 1, 'Gemini 2 (the plug points down at the camera end)']])
    for r in rows: print(f"  {r['file']:22s} {r['size_mm']:>12s} mm  up {r['up']}  support {r['support_mm2']} mm2  trapped {r['trapped_mm2']}  {r['grams']} g")
    render(P)


def render(P):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    col = {('neck', 'neck'): '#e6e6e2', ('neck', 'tilt_servo'): '#1c1c1f', ('head', 'camera_fork'): '#9fb8d8', ('head', 'gemini2'): '#3a3a3e', ('head', 'usb_plug'): '#202022'}
    fig = plt.figure(figsize=(14, 6))
    for k, (el, az, tilt, ttl) in enumerate(((15, -40, 0, 'tilt 0'), (15, -40, 45, 'tilt 45 deg down'), (10, 150, 0, 'from behind'))):
        ax = fig.add_subplot(1, 3, k + 1, projection='3d'); allv = []
        for key, c in col.items():
            s = P[key]['solid']
            if key[0] == 'head': s = HC.xf(s, HC.T(0, 0, HC.TZ) @ HC.AC.Ry(tilt))
            V, Fc = mesh_arrays(s); allv.append(V)
            n = np.cross(V[Fc][:, 1] - V[Fc][:, 0], V[Fc][:, 2] - V[Fc][:, 0]); n /= (np.linalg.norm(n, axis=1)[:, None] + 1e-9)
            sh = 0.55 + 0.45 * np.clip(n @ np.array([0.4, -0.5, 0.75]), 0, 1)
            pc = Poly3DCollection(V[Fc], edgecolor='none'); pc.set_facecolor(np.clip(np.array(matplotlib.colors.to_rgb(c))[None] * sh[:, None], 0, 1)); ax.add_collection3d(pc)
        V = np.vstack(allv); lo, hi = V.min(0), V.max(0)
        ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2]); ax.view_init(el, az); ax.set_box_aspect(tuple(hi - lo)); ax.set_axis_off(); ax.set_title(ttl)
    fig.suptitle('mini head v5: white = neck (on the pan horn), blue = camera fork, black = tilt servo / Gemini 2')
    out = os.path.join(OUT, 'preview_head.png'); plt.subplots_adjust(0, 0, 1, 0.92, 0, 0); plt.savefig(out, dpi=90); print('picture', out)


if __name__ == '__main__':
    main()
