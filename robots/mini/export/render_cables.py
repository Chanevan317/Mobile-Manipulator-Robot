"""Picture of the cable routes (zero pose): CAD/mini/arm/preview_cables.png. Servo cables in colour per hop, the camera
cable dashed, clips marked; the loops across the joints are drawn as straight dotted spans."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import os, numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
import arm_cad as A, check_arm as C, cables as CB

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(HERE, '..', '..', 'CAD', 'mini', 'arm', 'preview_cables.png')
SKIP = ('T_shell', 'T_window_frame', 'T_servo_board_left', 'T_servo_board_right', 'T_board_plate_left', 'T_board_plate_right', 'T_usb_hub', 'T_pan_holder', 'T_pan_servo', 'T_chain_bracket', 'T_cable_in')
COLR = {'S1-S2': '#d62728', 'S2-S3': '#ff7f0e', 'S3-S4': '#2ca02c', 'S4-S5': '#1f77b4', 'S5-S6': '#9467bd', 'S6-S7': '#8c564b', 'camera': '#e377c2'}


def main():
    P = A.build(); P.update(C.torso_meshes()); F = A.frames()
    world = C.world(P, {}, F)
    tri, col = [], []
    for k, s in world.items():
        if k[1] in SKIP: continue
        m = s.to_mesh(); V = np.array(m.vert_properties)[:, :3]; T = V[np.array(m.tri_verts)]
        kd = P[k].get('kind', 'print')
        c = (0.2, 0.2, 0.2) if kd == 'servo' else (0.62, 0.62, 0.66) if kd == 'part' else (0.84, 0.80, 0.72) if kd == 'torso' else (0.95, 0.95, 0.92)
        tri.append(T); col += [c] * len(T)
    tri = np.concatenate(tri); col = np.array(col)
    views = [('yz', 'front (seen from +x)'), ('xz', 'outer side (seen from +y)')]
    fig, axs = plt.subplots(1, 2, figsize=(15, 11))
    for ax, (v, ttl) in zip(axs, views):
        a, b = 'xyz'.index(v[0]), 'xyz'.index(v[1]); d = 3 - a - b
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); shade = 0.5 + 0.5 * np.abs(n[:, d]) / (np.linalg.norm(n, axis=1) + 1e-9)
        o = np.argsort(tri[:, :, d].mean(1))
        ax.add_collection(PolyCollection(tri[o][:, :, [a, b]], facecolors=col[o] * shade[o, None], edgecolors='none', alpha=0.55))
        for k, r in CB.ROUTES.items():
            for (la, pa, _), (lb, pb, _) in zip(r, r[1:]):
                p = np.array([pa, pb])
                ax.plot(p[:, a], p[:, b], ('--' if k == 'camera' else '-') if la == lb else ':', color=COLR[k], lw=2.2 if k != 'camera' else 1.6,
                        label=k if (la, pa) == (r[0][0], r[0][1]) else None, zorder=5)
        for name, (ln, part, s, nn, dd) in CB.CLIPS.items():
            ax.plot(s[a], s[b], 's', ms=7, mfc='none', mec='k', mew=1.5, zorder=6)
            ax.annotate(name, (s[a], s[b]), xytext=(5, -10), textcoords='offset points', fontsize=7, zorder=6)
        ax.set_aspect('equal'); ax.set_xlim(*((-30, 200) if v == 'yz' else (-30, 160))); ax.set_ylim(-260, 175)
        ax.set_xlabel(v[0] + ' (mm)'); ax.set_title(ttl); ax.grid(alpha=0.25)
    axs[0].legend(loc='upper left', fontsize=8)
    fig.suptitle('mini arm (left) cable routes: servo bus with the stock 20 cm cables + the wrist camera USB cable\n'
                 'solid = held on a part, dotted = free loop across a joint, squares = clips (press in, tape over)')
    fig.tight_layout(); fig.savefig(OUT, dpi=80); plt.close(fig)
    print('picture', OUT)


if __name__ == '__main__':
    main()
