"""Every printed part of mini v0 (one arm + torso + head): size (sorted), mass estimate, fits the Bambu A1 (256 x 256 x 256)?"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import io, contextlib, numpy as np
with contextlib.redirect_stdout(io.StringIO()):
    import build_mini as B
n = 0
for ln in ['torso', 'neck', 'head', 'left_shoulder', 'left_upper_arm', 'left_forearm', 'left_forearm_lower', 'left_wrist', 'left_hand', 'left_finger_a', 'left_finger_b']:
    names = [v.get('name') for v in B.LINKS[ln].findall('visual')]
    for (m, k), nm in zip(B.GEOM[ln], names):
        if k != 'print' or nm == 'window_frame': continue
        b = np.array(m.bounding_box()); d = sorted((b[3:] - b[:3]) * 1000, reverse=True)
        n += 1; print(f'  {ln:18s} {nm:18s} {d[0]:5.0f} x {d[1]:4.0f} x {d[2]:4.0f} mm  {m.volume() * B.RHO * 1000:5.0f} g  {"OK" if d[0] <= 256 else "TOO BIG"}')
print(n, 'printed part types (arm parts x 2 for both arms)')
