# Mini head: print files

Made by `robots/mini/export/export_head.py` from `robots/mini/model/head_cad.py` (head v5, 2026-12-18). Do not edit the STL files by
hand: change the code and run `python export/export_head.py` again (from `robots/mini`).

![head](preview_head.png)

## Why the head changed (v4 -> v5)

The old head had the tilt servo beside the camera's end, 89 mm from the pan axis. A clearance check found that **from
about 15° of pan it hit the C-Beam column behind the torso**, and at 90° it was deep inside it. The camera also hung on a
one-sided 4 mm plate, which would bend about 15 mm if pushed front-back at its far end.

Now:
- The **tilt servo sits under the camera**, centred, held at its rear end by a clamp on the neck (like the arm's servos).
- The **camera sits on a fork** hung on both of the tilt servo's horns (like the arm's wrist), with an L-shaped seat:
  2 x M3 into the camera's back threads, plus a 1/4-20 tripod screw from below that pulls it down into the seat.
- The **pan axis moved forward** to x 56 mm (was 40; the torso is 92 deep) and the pan servo now points its body to the
  back. With a 90° USB-C plug on the camera, the head turns ±90° (checked to ±100°) at any tilt and any lift height
  without touching the column.
- The **neck has a flange 0.8 mm above the torso top**: a hard push on the camera lands on the shell, not on the pan
  servo's shaft.
- The camera centre is now 69 mm above the torso top (was 45), so it sees down over the torso's front edge more easily.

## What to print (PLA+, Bambu A1)

See `print_list.csv` (sizes, orientation, support). Both parts print with the face shown as `up` in the list on top.

| File | Part |
|---|---|
| `01_neck.stl` | disc on the pan servo's horn + flange + riser + the tilt servo's clamp |
| `02_camera_fork.stl` | fork on both tilt servo horns + the camera seat (the short groove on the back of one round end is the static head's angle pointer, 2026-12-30; nothing else changed) |

## What to buy (see `fasteners.csv`)

- 12 x M3 x 6 (the servo kits have them): 4 neck to pan horn, 8 fork to tilt horns.
- 2 x M3 x 10: camera to fork (the back plate is 8 mm since 2026-12-30, so they go 3 mm into the camera: no longer).
- 1 x 90° USB-C cable for the Gemini 2 (the plug points down at the camera's end). **Needed**: a straight plug hits the
  column when the head turns.
- 1 x 1/4-20 UNC x 5/16" (8 mm) screw for the camera's bottom thread (a common camera screw). The seat plate is 4 mm, so it goes
  4 mm into the camera (its limit is 5 mm): **do not use a longer one**.

## Build order

1. Pan servo pushed up from below ~1 cm in front of its place (output up through the top hole, sockets down), then slid
   back onto the holder's floor. 4 x M2 x 6: 2 from above (small holes behind the top hole), 2 from below through the floor.
2. Neck on the pan horn: 4 x M3 x 6 down the 4 channels in the neck (long hex key). Do this **before** the tilt servo
   goes in: the servo covers the channels.
3. Tilt servo into the neck's clamp, rear end first (4 x M2 x 6 case screws), cable sockets toward +y (the robot's left).
4. Camera onto the fork: 2 x M3 x 10 through the back plate into the camera's back then the 1/4-20 from below. Tighten the 1/4-20 last, gently: it pulls the camera into the seat.
5. Fork onto the tilt servo's horns: 4 x M3 x 6 on each side. Set the tilt servo to the middle of its range first.
6. 90° USB-C into the camera's end, cable down beside the neck into the torso (leave slack for ±90° pan).

## Checks (2026-12-18, no simulator)

- `head_cad.py`: fork + camera + plug against the neck + tilt servo: clear from -25° to +75° tilt (URDF -20..60).
- `check_head.py`: head against the column, its end mounts, the carriage and the drag chain over the whole pan / tilt
  range at lift 0 / 0.4 / 0.871 m: no contact. Arms against the head over random poses: a hand can reach the camera in
  about 1 % of random poses (it reaches over the head); the motion planner must keep the arms away from the head.
- `fea_head.py` (PLA+: E 3200 MPa, strength 38 / 19 MPa in / across the layers; both parts printed with +x up):

  | Load | Camera fork: SF worst spot | Neck: SF worst spot | Camera moves |
  |---|---|---|---|
  | weight only (all day) | > 300 (creep) | > 100 (creep) | 0.001 mm |
  | braking (1.3 g + 3 m/s2) | > 600 | > 130 | 0.002 mm |
  | 20 N bump front-back on the camera top | 9.9 | 4.9 | 0.07 mm |
  | 20 N bump sideways on the camera end | 25 | 6.1 | 0.05 mm |
  | 50 N lean down on the camera | 27 | 15 | 0.03 mm |

  Both parts are strong and stiff enough; the weak link is the torso shell under the head (see the torso README:
  first yield at ~54 N pushed down / ~68 N back on the camera), and the tilt servo's own gears long before that.
