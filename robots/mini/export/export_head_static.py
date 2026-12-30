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
         ('neck_static', 'neck_static', None, 'foot + riser + tilt-axis cylinder with curved slots + ring slots (camera 30..70 deg down) + angle dial'),
         ('tilt_ring', 'tilt_ring_half', None, 'insert ring half: 2 per end, 2 M3 inserts each (the fork screws go into them)'),
         ('plug', 'neck_plug', None, 'plug in the torso top hole, screwed onto the anchor; holds the neck (M2 screws 4..8 mm)'),
         ('sleeve', 'insert_sleeve', None, 'insert sleeve: hex tube up through the plug, M2 insert at its top, flange under the plug')]
QTY = {'tilt_ring': 4, 'sleeve': 2}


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
        rows.append(dict(file=out, part=fn, qty=QTY.get(key, 1), size_mm=' x '.join(f'{v:.0f}' for v in size), up=k, support_mm2=round(r['total']),
                         trapped_mm2=round(r['trapped']), volume_cm3=round(s.volume() / 1000, 1), grams=round(s.volume() / 1000 * EH.DENS),
                         material='PLA+', note=note))
    with open(os.path.join(OUT, 'print_list.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    with open(os.path.join(OUT, 'fasteners.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['kind', 'size', 'length_mm', 'qty', 'where'])
        w.writerows([['screw (servo case type)', 'M2', 6, 2, 'anchor from below into its 2 floor holes (the pan servo\'s 2 lower screws, same holes)'],
                     ['screw', 'M2', '4-20', 2, 'neck plug down into the anchor\'s 2 inserts (heads sit inside the plug; any M2 from 4 mm)'],
                     ['screw', 'M2', '4-8', 2, 'static neck foot down its 2 channels (~20 mm deep: thin screwdriver) into the 2 insert sleeves'],
                     ['heat-set insert', 'M2', '', 4, '2 in the anchor top + 1 in each insert sleeve (holes 3.2 mm; inserts up to 4 mm long)'],
                     ['heat-set insert', 'M3', '', 8, 'the 4 ring halves, 2 each, from the flat side with the wide hole mouths'],
                     ['SHCS', 'M3', 12, 8, 'camera fork onto the static neck through the curved slots into the ring inserts (M3 x 6 is too short here)'],
                     ['(head)', '', '', 1, 'the pan / tilt head\'s 02_camera_fork with the Gemini 2 on it: reused as it is']])
    for r in rows: print(f"  {r['file']:22s} {r['size_mm']:>12s} mm  up {r['up']}  support {r['support_mm2']} mm2  trapped {r['trapped_mm2']}  {r['grams']} g")
    render(P)
    guide_images()


def render(P):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    col = {'anchor': '#d8c79f', 'neck_static': '#e6e6e2', 'tilt_ring': '#c0504d', 'tilt_rings_rest': '#c0504d', 'camera_fork': '#9fb8d8', 'gemini2': '#3a3a3e', 'usb_plug': '#202022'}
    fig = plt.figure(figsize=(19, 6))
    for k, (el, az, ttl) in enumerate(((15, -40, 'front left'), (5, -90, 'from the side'), (20, 150, 'from behind'))):
        ax = fig.add_subplot(1, 4, k + 1, projection='3d'); allv = []
        for key, c in col.items():
            V, Fc = mesh_arrays(P[key]['solid']); allv.append(V)
            n = np.cross(V[Fc][:, 1] - V[Fc][:, 0], V[Fc][:, 2] - V[Fc][:, 0]); n /= (np.linalg.norm(n, axis=1)[:, None] + 1e-9)
            sh = 0.55 + 0.45 * np.clip(n @ np.array([0.4, -0.5, 0.75]), 0, 1)
            pc = Poly3DCollection(V[Fc], edgecolor='none'); pc.set_facecolor(np.clip(np.array(matplotlib.colors.to_rgb(c))[None] * sh[:, None], 0, 1)); ax.add_collection3d(pc)
        V = np.vstack(allv); lo, hi = V.min(0), V.max(0)
        ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2]); ax.view_init(el, az); ax.set_box_aspect(tuple(hi - lo)); ax.set_axis_off(); ax.set_title(ttl)
    dial_view(fig.add_subplot(1, 4, 4))
    fig.suptitle('mini static head: white = static neck (foot on the torso top, angle dial on its side), red = insert rings, tan = anchor (pan servo\'s place),\nblue = the pan / tilt head\'s camera fork (reused), black = Gemini 2 (adjustable 30..70 deg down, shown at 50)')
    out = os.path.join(OUT, 'preview_head_static.png'); plt.subplots_adjust(0, 0, 1, 0.92, 0, 0); plt.savefig(out, dpi=90); print('picture', out)


def dial_view(ax):
    """2D close-up of the angle dial as seen from the -y side: the neck's outline + engraved marks, the fork pointer at 50"""
    import math
    import manifold3d as m3
    D = HS.DIAL
    neck = HS.build()['neck_static']['solid']
    to2 = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0]], float)    # N (x, y, z) -> (x, z, y): slice at y = const
    face = neck.transform(to2).slice(D['y0'] + 0.3)                         # inside the engraving depth: marks show as holes
    for poly in face.to_polygons():
        P = np.vstack([poly, poly[:1]]); ax.fill(P[:, 0], P[:, 1], color='#e6e6e2', ec='#888', lw=0.5)
    from matplotlib.path import Path
    from matplotlib.patches import PathPatch
    mk = (neck.transform(to2).slice(D['y0'] + D['deep'] + 0.3) - face)
    verts, codes = [], []
    for poly in mk.to_polygons():                                          # one path, even-odd: the inside of a '0' stays open
        P = np.vstack([poly, poly[:1]]); verts += P.tolist(); codes += [Path.MOVETO] + [Path.LINETO] * (len(P) - 2) + [Path.CLOSEPOLY]
    if verts: ax.add_patch(PathPatch(Path(verts, codes), color='#333', lw=0))
    fk = HS.xf(HS.HC.fork(), HS.cam_frame(HS.TILT)).transform(to2).slice(-(HS.AC.LD.OUT_F + 4.0))
    for poly in fk.to_polygons():
        P = np.vstack([poly, poly[:1]]); ax.plot(P[:, 0], P[:, 1], color='#4a6fa5', lw=1.0)
    d = HS.tick_dir(HS.TILT); c = np.array([0.0, HS.HC.TZ])
    ax.plot(*np.c_[c + 9.5 * d, c + 13.0 * d], color='#c03030', lw=2.0)
    ax.set_aspect('equal'); ax.set_xlim(-38, 8); ax.set_ylim(14, 64); ax.axis('off')
    ax.set_title('angle dial (from the side): blue = fork outline,\nred = its pointer line, here at 50')


def guide_images():
    """step pictures for docs/mini_build/04b_head_static.md (guide_render style: orange = this step's parts), the static parts
    added to the mini.urdf scene on the neck link (N frame, head_pan 0), the pan / tilt head and pan servo left out"""
    import fnmatch
    from guide_render import Scene
    import make_build_guides as G
    S = Scene('mini.urdf')
    P = HS.build()
    R180 = HS.T(0, 0, HS.HC.TZ) @ HS.AC.Ry(180.0) @ HS.T(0, 0, -HS.HC.TZ)
    c_, p_ = HS.HC.camera_solid(); F = HS.cam_frame()
    extra = {'anchor': P['anchor']['solid'], 'plug': P['plug']['solid'], 'sleeves': P['sleeves']['solid'], 'neck_static': P['neck_static']['solid'], 'camera_fork_static': HS.xf(HS.HC.fork(), F),
             'gemini2_static': HS.xf(c_, F), 'usb_plug_static': HS.xf(p_, F)}
    for i, face in enumerate((-1, +1)):
        h = HS.ring_half(face); extra[f'ring_{i}a'] = h; extra[f'ring_{i}b'] = HS.xf(h, R180)
    for name, sol in extra.items():
        V, Fc = mesh_arrays(sol)
        k = ('neck', name)
        S.vis[k] = (np.eye(4), name, np.ones(3)); S.cache[k] = (np.asarray(V) / 1000.0, np.asarray(Fc))
    torso = [x for x in G.TORSO]                                          # torso without the pan servo
    RINGS = ['neck:ring_*']; NECK = ['neck:neck_static']; ANCH = ['neck:anchor']; PLUG = ['neck:plug', 'neck:sleeves']
    CAMF = ['neck:camera_fork_static', 'neck:gemini2_static', 'neck:usb_plug_static']
    out = os.path.join(G.OUT)
    shots = {
        'hs1_rings': dict(done=NECK, new=RINGS, view=(-60, 25), fit='all', margin=0.25, explode={'neck:ring_*': (0, 0, 0.025)},
                          labels={'neck:ring_0a': '2 ring halves per end\n(2 inserts each, mouths outward)', 'neck:neck_static': 'drop in from above,\nslide round the hub'}),
        'hs2_anchor': dict(done=torso, new=ANCH, view=(15, -20), fit='all', margin=0.08),
        'hs2b_plug': dict(done=torso + ANCH, new=PLUG, view=(35, 30), fit='new', margin=1.0, explode={'neck:plug': (0, 0, 0.03), 'neck:sleeves': (0, 0, 0.015)},
                          labels={'neck:plug': 'plug: drops into the torso top hole,\n2 x M2 down into the anchor',
                                  'neck:sleeves': '2 insert sleeves: up through\nthe plug from below'}),
        'hs3_neck': dict(done=torso + ANCH + PLUG, new=NECK + RINGS, view=(35, 20), fit='new', margin=1.2),
        'hs4_camera': dict(done=['neck:camera_fork_static'], new=['neck:gemini2_static', 'neck:usb_plug_static'], view=(150, 35), fit='all', margin=0.2,
                           explode={'neck:gemini2_static': tuple(F[:3, 2] * 0.035), 'neck:usb_plug_static': tuple(F[:3, 2] * 0.035)},
                           labels={'neck:gemini2_static': 'Gemini 2: 2 x M3 x 10 through the back plate,\n1/4-20 x 5/16 in. from below',
                                   'neck:camera_fork_static': 'camera fork (from the\npan / tilt head)'}),
        'hs5_fork': dict(done=torso + ANCH + PLUG + NECK + RINGS, new=CAMF, view=(-55, 15), fit='new', margin=0.9),
    }
    for n, kw in shots.items():
        print(S.shot(os.path.join(out, n + '.png'), size=(1000, 750), ghost=[], **kw))
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6, 6)); dial_view(ax)
    ax.set_title('angle dial, seen from the side (fork outline blue,\nits pointer line red: here 50 deg down)')
    plt.savefig(os.path.join(out, 'hs6_dial.png'), dpi=110, bbox_inches='tight'); print(os.path.join(out, 'hs6_dial.png'))


if __name__ == '__main__':
    if sys.argv[1:] == ['--guide']:
        guide_images(); sys.exit()
    main()
