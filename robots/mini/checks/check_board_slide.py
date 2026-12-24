"""Slide each Waveshare plate (plate + dovetail peg + board) out of its torso socket to the front, 1 mm at a time, and
report anything in the shell it hits (2026-12-24: the front-corner chamfers and the front lip had filled the sockets'
front ends). Run: python checks/check_board_slide.py   (reads mini.urdf + meshes; exit 1 if a plate is blocked)"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import sys
import numpy as np, manifold3d as m3
from guide_render import Scene

PEG = [(-1.0, -8.15), (1.0, -8.15), (2.6, -9.25), (4.0, -9.25), (4.0, 9.25), (2.6, 9.25), (1.0, 8.15), (-1.0, 8.15)]   # (depth, half-width) mm, the follower's profile
TRAVEL, TOL = 0.080, 0.5   # slide 80 mm (past the torso front); overlaps under 0.5 mm3 are mesh noise

S = Scene('mini.urdf'); W = S.frames({})
def man(k):
    V, F = S.mesh(k); M = W[k[0]] @ S.vis[k][0]
    return m3.Manifold(m3.Mesh(vert_properties=np.asarray(V @ M[:3, :3].T + M[:3, 3], np.float32), tri_verts=np.asarray(F, np.uint32)))
def peg(T):                       # T maps (width, depth, length) -> world
    poly = [(w / 1000, d / 1000) for d, w in PEG]; cs = m3.CrossSection([poly])
    if cs.area() == 0: cs = m3.CrossSection([poly[::-1]])
    return m3.Manifold.extrude(cs, 0.018).translate((0, 0, -0.009)).transform(np.array(T, float))

shell = man(S.match(['torso:shell'])[0]); bad = 0
for side in ('left', 'right', 'head'):
    plate = man(S.match([f'torso:board_plate_{side}'])[0]); b = plate.bounding_box(); xc = (b[0] + b[3]) / 2
    if side == 'head': g = peg([[0, 0, 1, xc], [1, 0, 0, 0], [0, -1, 0, b[2]]])                      # peg down into the floor rail
    else:
        sy = 1 if side == 'left' else -1
        g = peg([[0, 0, 1, xc], [0, sy, 0, b[4] if sy > 0 else b[1]], [1, 0, 0, (b[2] + b[5]) / 2]])   # peg out into the side wall
    hits = []
    for dx in np.arange(0, TRAVEL, 0.001):
        for part, lab in ((g, 'peg'), (plate, 'plate'), (man(S.match([f'torso:servo_board_{side}'])[0]), 'board')):
            v = (part.translate((dx, 0, 0)) ^ shell).volume() * 1e9
            if v > TOL: hits.append((dx * 1000, lab, v))
    if hits:
        bad += 1; worst = max(hits, key=lambda h: h[2])
        print(f'{side:5s} BLOCKED: first hit {hits[0][1]} at {hits[0][0]:.0f} mm, worst {worst[2]:.0f} mm3 ({worst[1]} at {worst[0]:.0f} mm)')
    else:
        print(f'{side:5s} OK: slides {TRAVEL * 1000:.0f} mm out to the front without touching the shell')
sys.exit(1 if bad else 0)
