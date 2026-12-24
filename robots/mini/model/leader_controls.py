"""Mini leader CONTROLS, all BOUGHT ready-made (2026-12-24, user: "switch to USB pedals and boxed e-stop"; the printed
pedal tray, printed e-stop box and the case buttons / light / buzzer of 2026-12-23 were dropped: too many parts to buy).
  - 4 USB foot pedals (HID keyboard type, plug and play) on the floor: left foot HOLD (outer) + EPISODE (inner), right
    foot LIFT DOWN (inner) + LIFT UP (outer). They plug into the PC, not the Pico; the teleop program reads them directly
    (Linux evdev, device grabbed so the presses do not type into other windows). Each must report press AND release
    (hold-to-use for HOLD and the lift).
  - REST / head presets / status: on the PC keyboard and screen between recordings.
  - E-stop: a ready 22 mm mushroom e-stop in its own plastic box on the desk, 2 NC contacts, cutting the 7.5 V lines of
    both follower supplies (hardware: works even when a program hangs).
This file only draws them for the pictures / Isaac (no prints). Sizes are typical, not a chosen model. Torso frame, mm."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))); import mini_paths  # noqa: E401  (robots/mini on the path)
from lib import M, box, cyl, union, xf, T
import leader_cad as L

PEDAL = dict(L=100.0, W=66.0, H=30.0)      # one USB pedal (typical single pedal)
GAP = 12.0                                 # between the pedals of one foot
PAIR_Y = 150.0                             # each foot pair's centre |y|
PEDALS = {'hold': (1, 1), 'episode': (1, -1), 'lift_down': (-1, -1), 'lift_up': (-1, 1)}   # (foot side, outer +1 / inner -1)
TRAY_AT = (-60.0, 0.0)                     # pedal heels' x and centre y in the torso frame (in front of the standing operator's feet)
ESTOP_AT = (200.0, -230.0)                 # e-stop box on the desk, right of the leader
EBOX = dict(w=70.0, h=80.0)                # typical boxed e-stop: 70 x 70 x 80 (yellow box, red mushroom)


def pedal(name):
    s, o = PEDALS[name]
    y = s * PAIR_Y + s * o * (PEDAL['W'] + GAP) / 2
    Lp, W, H = PEDAL['L'], PEDAL['W'], PEDAL['H']
    body = box(0.0, Lp, y - W / 2, y + W / 2, 0.0, 12.0)
    top = M.batch_hull([box(0.0, 10.0, y - W / 2 + 2, y + W / 2 - 2, 12.0, H), box(Lp - 6.0, Lp, y - W / 2 + 2, y + W / 2 - 2, 12.0, 16.0)])
    return union([body, top])


def scene_parts(floor_z):
    """[(name, solid in the torso frame, rgba)]: pedals on the floor, e-stop box on the desk (named desk_*:
    view_leader.py --leader_only hides it with the desk)"""
    DARK, RED, YEL = '0.15 0.15 0.16 1', '0.85 0.10 0.10 1', '0.95 0.80 0.10 1'
    Tt = T(TRAY_AT[0], TRAY_AT[1], floor_z); Te = T(ESTOP_AT[0], ESTOP_AT[1], L.TABLE_Z)
    w, h = EBOX['w'] / 2, EBOX['h']
    out = [(f'pedal_{n}', xf(pedal(n), Tt), DARK) for n in PEDALS]
    out += [('desk_estop_box', xf(box(-w, w, -w, w, 0.0, h), Te), YEL),
            ('desk_estop', xf(union([cyl(20.0, h + 8.0, h + 20.0), cyl(14.0, h, h + 8.0)]), Te), RED)]
    return out
