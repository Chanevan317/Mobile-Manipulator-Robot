"""Export the mini torso's print files (build_mini.py) to CAD/mini/torso/:
  print_ready_stl/<NN>_<part>.stl   one file per printed part, placed for printing (bed = z 0) in the orientation chosen below
  print_list.csv, fasteners.csv     what to print / buy
  preview_torso.png                 the torso parts assembled + each part on the bed
Every part must fit the Bambu A1 (256 x 256 x 256 mm). For each part the 6 flat orientations are scored with check_print's
support check (support area, trapped support); the shoulder blocks are kept ON THEIR SIDE (layers normal to y: the FEA's
stronger direction, fea_shoulder_block.py), the others take the orientation with the least support.
The shoulder pinions (20 T) are printed with the arm (CAD/mini/arm, gears/01_pinion_shoulder); the three SO-101 Waveshare
plates are copied from CAD/SCARA_arm/SO100.
Run: python export/export_torso.py"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, sys, io, csv, shutil, contextlib
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
with contextlib.redirect_stdout(io.StringIO()):
    import build_mini as B
import check_print as CP
import export_arm as E
from lib import print_mesh, mesh_arrays
from stlio import write_stl

OUT = os.path.join(HERE, '..', '..', 'CAD', 'mini', 'torso')
A1 = 256.0                                   # Bambu A1 build volume, mm (each axis)
DENS = 1.24 * 0.80                           # g / cm3: PLA+ (user 2026-12-18: torso in PLA+), ~80 % effective fill (4 walls, 15 % infill)
PLATE = os.path.join(HERE, '..', '..', 'CAD', 'SCARA_arm', 'SO100', 'WaveShare_Mounting_Plate_SO101.stl')
UPS = {'+x': (1, 0, 0), '-x': (-1, 0, 0), '+y': (0, 1, 0), '-y': (0, -1, 0), '+z': (0, 0, 1), '-z': (0, 0, -1)}

# name in build_mini, file name, qty, fixed orientation (None = least support), note
PARTS = [('shell', 'torso_shell', 1, None, 'shell + window frame + pan-servo holder in one; on its back is the natural choice'),
         ('shoulder_block_0', 'shoulder_block_left', 1, '-y', 'ON ITS SIDE (outer face on the bed): layers normal to y, the stronger way'),
         ('shoulder_block_1', 'shoulder_block_right', 1, '+y', 'mirror of the left one, on its side'),
         ('chain_bracket', 'chain_bracket', 1, None, 'drag-chain moving end, 2 x M3 x 10 into the left shoulder block')]


def solid_mm(nm):
    return B.NAMED[('torso', nm)].scale((1000.0, 1000.0, 1000.0))


def main():
    os.makedirs(os.path.join(OUT, 'print_ready_stl'), exist_ok=True)
    for f in os.listdir(os.path.join(OUT, 'print_ready_stl')):
        os.remove(os.path.join(OUT, 'print_ready_stl', f))
    rows, bad = [], 0
    for i, (nm, fn, qty, fix, note) in enumerate(PARTS, 1):
        s = solid_mm(nm)
        score = {}
        for k, u in UPS.items():
            bb = E.on_bed(s, u).bounding_box(); size = (bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2])
            if max(size) > A1: continue
            r = CP.check(nm, s, np.array(u, float)); score[k] = (r, size)
        print(f'{fn}: ' + '  '.join(f'{k} {v[0]["total"]:.0f} mm2{" (TRAPPED %.0f)" % v[0]["trapped"] if v[0]["trapped"] > 20 else ""}' for k, v in score.items()), flush=True)
        k = fix if fix else min(score, key=lambda k: (score[k][0]['trapped'] > 20, score[k][0]['total']))
        r, size = score[k]
        bad += r['trapped'] > 20 or max(size) > A1
        pb = E.on_bed(s, UPS[k]); V, F = print_mesh(pb)
        out = f'{i:02d}_{fn}.stl'; write_stl(os.path.join(OUT, 'print_ready_stl', out), V, F)
        rows.append(dict(file=out, part=fn, qty=qty, size_mm=' x '.join(f'{v:.0f}' for v in size), fits_A1='yes' if max(size) <= A1 else 'NO',
                         up=k, support_mm2=round(r['total']), trapped_mm2=round(r['trapped']), volume_cm3=round(s.volume() / 1000, 1),
                         grams=round(s.volume() / 1000 * DENS), material='PLA+', note=note))
    n = len(PARTS) + 1
    shutil.copy(PLATE, os.path.join(OUT, 'print_ready_stl', f'{n:02d}_waveshare_plate_SO101_x3.stl'))
    rows.append(dict(file=f'{n:02d}_waveshare_plate_SO101_x3.stl', part='waveshare_plate', qty=3, size_mm='51 x 42 x 8', fits_A1='yes', up='plate face down',
                     support_mm2=0, trapped_mm2=0, volume_cm3='', grams='', material='PLA+',
                     note='the SO-101 Waveshare mounting plate (as on the follower), one per servo board: 2 arms + the head'))
    with open(os.path.join(OUT, 'print_list.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    with open(os.path.join(OUT, 'fasteners.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['kind', 'size', 'length_mm', 'qty', 'where'])
        w.writerows([['SHCS', 'M5', 16, 4, 'shoulder blocks to the carriage plate, FROM BEHIND (the outer plate holes, z +-30), through the slots in the shell back wall'],
                     ['washer', 'M5', '', 4, 'under those heads'],
                     ['heat-set insert', 'M5 (7 mm OD, ~8 long; hole 6.4 x 10.5)', '', 4, 'shoulder blocks, 2 each (BUY: not in the M3 kit)'],
                     ['SHCS', 'M3', 10, 2, 'chain bracket through the shell into the left shoulder block'],
                     ['heat-set insert', 'M3 (your kit, 5.0 mm OD)', '', 2, 'left shoulder block back plate (chain bracket)'],
                     ['heat-set insert', 'M3 (your kit, 5.0 mm OD)', '', 8, 'spare bosses on the torso floor (optional, only when used)'],
                     ['servo case screws', 'M2 (servo kit)', '', '', 'pan servo: 4 x M2 x 6 (2 from above through the top wall, 2 from below through the holder floor); shoulder servos in the blocks'],
                     ['cable', '90 deg USB-C', '', 2, 'servo board -> USB hub (plug in the channel behind the board)'],
                     ['adapter', '90 deg 5.5 x 2.1 mm DC, male -> female', '', 2, 'Mean Well GST60A07 plug -> servo board'],
                     ['tape', 'double-sided foam', '', '', 'USB hub on the torso floor']])
    for r in rows: print(f"  {r['file']:40s} {r['size_mm']:>14s} mm  up {r['up']:>15s}  support {r['support_mm2']:>5} mm2  {r['grams']} g")
    print(f'{bad} part(s) not printable as placed (trapped support or too big) -> {OUT}')
    render()


def render():
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    col = {'shell': '#e6e6e2', 'shoulder_block_0': '#9fb8d8', 'shoulder_block_1': '#9fb8d8', 'chain_bracket': '#e0a060',
           'shoulder_servo_0': '#1c1c1f', 'shoulder_servo_1': '#1c1c1f', 'pan_servo': '#1c1c1f', 'board_plate_left': '#3a3a3e',
           'board_plate_right': '#3a3a3e', 'servo_board_left': '#2f8a4a', 'servo_board_right': '#2f8a4a', 'usb_hub': '#202022'}
    fig = plt.figure(figsize=(15, 8))
    for k, (el, az, ttl) in enumerate(((20, -30, 'front, from the left'), (20, 150, 'back (carriage side)'))):
        ax = fig.add_subplot(1, 2, k + 1, projection='3d'); allv = []
        for nm, c in col.items():
            if ('torso', nm) not in B.NAMED: continue
            V, Fc = mesh_arrays(solid_mm(nm)); allv.append(V)
            n = np.cross(V[Fc][:, 1] - V[Fc][:, 0], V[Fc][:, 2] - V[Fc][:, 0]); n /= (np.linalg.norm(n, axis=1)[:, None] + 1e-9)
            sh = 0.55 + 0.45 * np.clip(n @ np.array([0.4, -0.5, 0.75]), 0, 1)
            pc = Poly3DCollection(V[Fc], edgecolor='none'); pc.set_facecolor(np.clip(np.array(matplotlib.colors.to_rgb(c))[None] * sh[:, None], 0, 1))
            ax.add_collection3d(pc)
        V = np.vstack(allv); lo, hi = V.min(0), V.max(0)
        ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2])
        ax.view_init(el, az); ax.set_box_aspect(tuple(hi - lo)); ax.set_axis_off(); ax.set_title(ttl)
    fig.suptitle('mini torso, print CAD: white = shell, blue = shoulder blocks, orange = chain bracket, green = servo boards')
    out = os.path.join(OUT, 'preview_torso.png'); plt.subplots_adjust(0, 0, 1, 0.93, 0, 0); plt.savefig(out, dpi=90); print('picture', out)


if __name__ == '__main__':
    main()
