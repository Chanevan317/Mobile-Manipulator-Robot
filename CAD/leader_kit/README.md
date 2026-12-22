# Universal leader kit (PARKED, 2026-12-22)

An experiment: one standard joint module for every robot, and leader links generated from any robot's URDF
(like AirExo: standard joints, only the links change). **Not ready to print.** The mini's leader to print is still
the hand-made one in `CAD/mini_leader/`.

- Code: `robots/leader_kit/` (`make_leader.py robots/<name>.json`). Settings per robot in `robots/leader_kit/robots/`.
- Joint module: the mini leader's AS5600 knuckle, made smaller (34 mm along the axis, 26 mm across), with a 14 mm
  square socket on each side. Links plug in, held by one M3 x 20 into an insert.
- Each folder here (`mini/`, `final_openarm/`) has the print files, `preview.png`, `report.json` (all the checks) and
  `leader_settings.json` (joint order and limits for the software).

What was checked (200 random poses within the joint limits):

| | mini | final (OpenArm arms, 0.85 scale) |
|---|---|---|
| Joint motion equals the robot's | exact | exact |
| Weight per arm | about 375 g | about 450 g |
| Poses the robot can reach but the leader clashes in | 19 of 200 | 73 of 200 |

Why it is parked: the automatic layout still clashes too often, mostly the handle (much bigger than either robot's
gripper) and the wrist folding back. Next steps when it is picked up again (for the final arm): a generator that
searches the whole arm at once and only counts realistic poses, and a custom small AS5600 board (about 12 x 12 mm)
for compact wrists.
