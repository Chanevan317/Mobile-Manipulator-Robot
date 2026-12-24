"""Checks for the leader controls (model/leader_controls.py): support-free printing of every new / changed part, the
bought parts in the case vs the case's modules and each other, the pedals in their pockets, the e-stop in its box.
Run: python checks/check_leader_controls.py"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
import numpy as np
import leader_cad as L
import leader_controls as LC
import printable as PR
from lib import box, union, xf, basis

ok = True


def flag(cond, msg):
    global ok
    ok = ok and cond
    print(('  OK    ' if cond else '  FAIL  ') + msg)


def ov(a, b):
    return (a ^ b).volume()


print('=== 1. support-free printing (slicer-style layer check, 45 deg rule)')
P = LC.parts()
_B, _ = L.build(); S = {k: v[1] for k, v in _B.items() if v[0] == 'torso'}
FLIP = basis((1, 0, 0), (0, -1, 0), (0, 0, -1), (0, 0, 0))               # upside down
CASE_UP = basis((0, 0, 1), (0, 1, 0), (-1, 0, 0), (0, 0, 0))             # case +x -> up (on its back wall)
prints = {'case (with the controls)': xf(S['case'], CASE_UP), 'pedal_tray_left': P['pedal_tray_left'],
          'pedal_tray_right': P['pedal_tray_right'], 'pedal_bridge': P['pedal_bridge'], 'pedal_box_lid': P['pedal_box_lid'],
          'estop_box (upside down)': xf(P['estop_box'], FLIP), 'estop_lid': P['estop_lid']}
for nm, s in prints.items():
    b = s.bounding_box(); s = s.translate((0, 0, -b[2]))
    r = PR.check(s)
    size = np.array(b[3:]) - np.array(b[:3])
    flag(r['support'] < 5.0 and max(size[:2]) <= 256 and size[2] <= 256,
         f'{nm:26s} support {r["support"]:6.1f} mm2 (bridged {r["bridge"]:6.1f})  size {size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f} mm (A1 bed 256)')

print('=== 2. case: the new bought parts vs the case, its modules and each other')
case = S['case']
mods = {'pico': box(L.CASE_X[0] + L.CW, L.CASE_X[0] + L.CW + L.STANDOFF + 1.0 + 3.5, *L.PICO['y'], *L.PICO['z'])}
hdr = 95.0                                                               # module tops + header pins / wires reach x ~95 (ESTIMATE)
for k, d in enumerate(L.TCA): mods[f'tca_{k}'] = box(L.CASE_X[0] + L.CW, hdr, *d['y'], *d['z'])
mods['ams'] = box(L.CASE_X[0] + L.CW, hdr, *L.AMS['y'], *L.AMS['z'])
mods['strip'] = box(L.CASE_X[0] + L.CW, hdr, *L.STRIP['y'], *L.STRIP['z'])
mods['usb_plug'] = box(81.0, 92.0, -7.0, 7.0, L.CASE_Z[0] - 30.0, L.CASE_Z[0] + 10.0)
mods['lid'] = box(L.CASE_X[1], L.CASE_X[1] + L.LID_T, -L.CASE_Y, L.CASE_Y, *L.CASE_Z)
for k, (y, z, u) in enumerate(L.clip_spots()): mods[f'clip_{k}'] = xf(L.case_clip(), L.clip_frame(y, z, u))
parts = {n: s for n, s, c in LC.case_parts()}
inside = box(L.CASE_X[0] + L.CW, L.CASE_X[1], -L.CASE_Y + L.CW, L.CASE_Y - L.CW, L.CASE_Z[0] + L.CW, L.CASE_Z[1] - L.CW)
for n, s in parts.items():
    hits = {m: round(ov(s, v), 1) for m, v in mods.items() if ov(s, v) > 0.5}
    hits.update({m: round(ov(s, v), 1) for m, v in parts.items() if m != n and ov(s, v) > 0.5})
    inc = ov(s, case)
    flag(not hits and inc < 1.0, f'{n:14s} hits {hits or "nothing"}; in the case walls {inc:.1f} mm3')
for k, (x, y, u) in enumerate(LC.input_clip_spots()):
    c = xf(L.case_clip(), LC.input_clip_frame(x, y, u))
    flag(ov(c, case) < 0.5 and all(ov(c, v) < 0.5 for v in parts.values() if v is not parts['input_board']),
         f'input clip {k}: clear of the case and the other parts')
# a hand / driver reaches every nut from the open front (+x): nothing in front of the nuts
for n, (x, y) in LC.BTNS.items():
    path = box(x - 10.0, L.CASE_X[1] + 1.0, y - 10.0, y + 10.0, L.CASE_Z[1] - L.CW - 4.0, L.CASE_Z[1] - L.CW)
    flag(all(ov(path, v) < 0.5 for m, v in mods.items() if m != 'lid'), f'button {n}: nut reachable from the open front')
path = box(LC.GX_AT[0] - 8.0, L.CASE_X[1] + 1.0, LC.GX_AT[1] - 8.0, LC.GX_AT[1] + 8.0, L.CASE_Z[0] + L.CW, L.CASE_Z[0] + L.CW + 4.0)
flag(all(ov(path, v) < 0.5 for m, v in mods.items() if m != 'lid'), 'GX12: nut reachable from the open front')
plug = box(LC.GX_AT[0] - 9.0, LC.GX_AT[0] + 9.0, LC.GX_AT[1] - 9.0, LC.GX_AT[1] + 9.0, L.CASE_Z[0] - 45.0, L.CASE_Z[0])
yoke = S['yoke']
flag(ov(plug, yoke) < 0.5 and ov(plug, mods['usb_plug']) < 0.5, 'GX12 plug + cable bend under the case: clear of the yoke and the USB plug')
wires = {n: box(x - 9.0, x + 9.0, y - 9.0, y + 9.0, L.CASE_Z[1] - LC.BTN['depth'] - 10.0, L.CASE_Z[1] - LC.BTN['depth']) for n, (x, y) in LC.BTNS.items()}
for n, w in wires.items():
    flag(all(ov(w, v) < 0.5 for v in list(parts.values()) + list(mods.values())) and ov(w, case) < 0.5, f'button {n}: 10 mm free under its solder tabs for the wires')

print('=== 3. pedal tray')
tray = union([P['pedal_tray_left'], P['pedal_tray_right'], P['pedal_bridge'], P['pedal_box_lid']])
for n in LC.PEDALS:
    d = LC.pedal_dummy(n)
    flag(ov(d, tray) < 0.5, f'{n:9s} pedal ({LC.FS1["L"]:.0f} x {LC.FS1["W"]:.0f} x {LC.FS1["H"]:.0f}) sits in its pocket at y {LC.pocket_y(n):+.0f}, {LC.PLAY:.0f} mm play')
for a, b in (('pedal_tray_left', 'pedal_bridge'), ('pedal_tray_right', 'pedal_bridge'), ('pedal_bridge', 'pedal_box_lid')):
    flag(ov(P[a], P[b]) < 0.5, f'{a} / {b}: no overlap')
print(f'  tray {LC.XF1 - LC.XF0:.0f} deep x {2 * (LC.PAIR_Y + LC.MOD_HW):.0f} wide; pocket centres y {", ".join(f"{LC.pocket_y(n):+.0f}" for n in LC.PEDALS)}')

print('=== 4. e-stop box')
e = LC.estop_dummy()
inner = ov(e, LC.estop_box()) + ov(e, LC.estop_lid())
flag(inner < 1.0, f'e-stop body ({LC.ESTOP["depth"]:.0f} mm behind the panel) fits: overlap {inner:.1f} mm3; box {LC.EB_O:.0f} x {LC.EB_O:.0f} x {LC.EB_H:.0f}')
flag(ov(LC.estop_box(), LC.estop_lid()) < 0.5, 'box / lid: no overlap')

print('ALL OK' if ok else 'SOME CHECKS FAILED')
