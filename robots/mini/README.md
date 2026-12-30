# Mini: the small robot to build now

A small two-arm robot we can build now, mostly 3D printed with a few metal parts.
It moved here from `~/Documents/experiments/mini_v0_2026-12-16`, where the older builder versions are still kept.

- **Base:** the bought EasyMech mecanum chassis. The electronics box on it holds the Jetson AGX Orin, the drivers and the
  battery.
- **Lift:** our real C-Beam XLarge, on the plywood stand (deck on the EasyMech, post behind the beam, steel L brackets, printed motor case; `CAD/mini/stand/`).
- **Torso:** a printed shell on the carriage, open at the front. Since 2026-12-18 it sits 82 mm lower on the carriage
  plate: the whole 125 x 125 plate is behind the torso, and each shoulder block is held by 2 x M5 x 16 put in FROM BEHIND
  the carriage plate (plate holes y +-50 mm, z +-30 mm) into M5 heat-set inserts in the block. Only those outer holes work: behind
  the plate the C-Beam is 1.6 mm away, so nuts or heads on the other holes would hit it. Use an L hex key from the side. Print files:
  `CAD/mini/torso/`. The DC-DC is gone and the bottom is
  46 mm higher. At a given lift everything is 82 mm lower than before (the handover demo's lift 0.72 -> 0.80); arms hanging
  straight down touch the base top below lift ~0.23 (was ~0.15). Inside: the 2 shoulder
  blocks, one Waveshare servo board per arm (each its own bus and 7.5 V 6 A supply, a Mean Well GST60A07-P1J each), a USB
  hub lying flat on the floor at the back, and 8 spare M3-insert bosses on the floor (4 per side, 20 x 16 mm) for parts
  added later. Each board stands on the inside of its side wall, beside the shoulder block and under the belt pinion, on
  the SO-101 Waveshare mounting plate: the plate's peg slides from the front into a dovetail socket on the wall (the
  follower's profile, closed at the back, held by the dovetail alone like on the follower). The torso's front corners
  are open over the board height so the boards slide out forward; behind each board the side window stays open
  (24 x 63 mm) for the power and data cables. Board = Waveshare Bus Servo Adapter (A), 42 x 33 x ~18.5 mm (its docs:
  rated 9-12.6 V, "actually 5 ~ 8.4 V can also be input": 7.5 V is fine). Its long edges carry the plugs (one: DC jack +
  USB-C, the other: the 2 servo headers). Fit it with the DC + USB-C edge to the BACK: 90° plugs pointing down sit in a
  free 13 x 30 mm channel between the shoulder block's webs, and the cables drop through a slot in the floor and leave
  under the torso's back (bench: to the Mean Well adapter and the PC; later, on batteries: into the drag chain). In a
  random sample of 3000 arm poses the arm entered that zone once (an odd pose: swung back and twisted inward), against
  6 for plugs out the front corner and 88 for cables out of the side window. The slot runs forward under the board into
  the open front corner, so a board slides out with its cables still plugged in. Needs a 90° USB-C cable and a 90°
  5.5 x 2.1 mm DC adapter (the GST60A07 has a straight plug). The servo headers face the front corner: the short cable
  to the shoulder servo bends inward and stays inside the outline. The short edges have no plugs: the top one is 4 mm
  under the belt pinion. The camera USB cable runs down the middle to the hub. One
  USB (and the board power, if it comes from the base) come up the lift in a drag chain.
- **Arms (2 x 6 joints + gripper, every joint an STS3215 C001, 7.4 V; up to 100 g in the hand):**

  | Joint | Drive |
  |---|---|
  | shoulder pitch | 2:1 printed gears, 2 x 6808 bearings, in the torso |
  | shoulder roll | servo direct (0..60° in the URDF: the weakest joint) |
  | elbow pitch | 2:1 printed gears, 2 x 6808 bearings |
  | forearm roll | servo direct, in the middle of the forearm |
  | wrist pitch | servo direct |
  | wrist pan | servo direct |
  | gripper | parallel twin claw (Robotiq 2F-85 layout, UMI-style Fin Ray TPU fingertips): 2 parallelogram fingers, geared cranks (`CAD/mini/arm/preview_gripper.png`) |

  Reach from the shoulder axis to the gripper point: 0.464 m (Fin Ray fingertips).
  The arms are built from the **print CAD** (`model/arm_cad.py`, print files in [`CAD/mini/arm`](../../CAD/mini/arm/README.md)):
  that page also says which STS3215 to use on each joint, the bought parts, the assembly order and the checks.
- **Head (v5, 2026-12-18):** an Orbbec Gemini 2 on pan (on the torso top) + tilt, on the low-gear STS3215 C046 / C044.
  The tilt servo sits under the camera and the camera rides on a fork on both its horns; the pan axis is 56 mm in front of
  the torso's back. The old head (tilt servo beside the camera) hit the C-Beam from 15° of pan; this one turns ±90° at any
  tilt and lift height. Print files and details: [`CAD/mini/head`](../../CAD/mini/head/README.md).

Masses are estimates: PLA at 0.781 g/cm3 effective, servos 55 g.

**Head servo board (2026-12-21):** a third Waveshare board, for the head's two servos, on its own 5 V adapter. Its
SO-101 plate slides from the front onto a raised dovetail rail on the torso floor, in front of the USB hub, under the
shoulder servos (printed with the shell); one floor slot for its DC cable. Placement study in CAD/mini/torso/README.md.

**Build guides:** [`docs/mini_build/`](../../docs/mini_build/README.md) (servos, torso, arms, head, wiring, leader; step
pictures from the CAD).

## Files

| Folder | What's in it |
|---|---|
| (this folder) | the robot model: `mini.urdf`, `leader.urdf`, `meshes/` (written by `model/`); `mini_paths.py` lets the scripts import each other |
| `model/` | builds the robot and the leader: URDFs + meshes, and the printable parts (arm, head, leader CAD, cable routes) |
| `export/` | print files, lists, pictures, the build-guide pictures, the lift stand and the whole BOM -> `CAD/mini/`, `docs/mini_build/` |
| `checks/` | checks without a simulator: collisions, reach, torques, print support, FEA, stand and base tests |
| `sim/` | Isaac Sim: viewers, the handover demo, joint tests, IK / planning, drive gains |
| `tools/` | bench tools for the real build: servo setup, the leader's Pico program |
| `reports/` | saved results: Isaac test reports, FEA picture, the arm design review |

Run every script from this folder, with its folder in the path: `python checks/check_stand.py`.


| File | What it does |
|---|---|
| `model/build_mini.py` | builds the robot: writes `mini.urdf` and `meshes/` (about 1 min) |
| `tools/servo_setup.py` | bench tool for the build: servo IDs, build positions for meshing gears, live position check |
| `tools/arm_calibrate.py --arm left\|right` | guided calibration (torque off, Enter at each step): zero pose, joint directions by hand moves, wrist pan from its stops -> offsets into the servos + `calibration/<arm>_arm.json` (left arm 2026-12-29 was saved by the same steps, from a live log) |
| `tools/arm_poses.py` | pose series for one arm or `--arm both` (mirror images, together; each board found by its USB serial, `arm_common.PORTS`): 20 whole-arm poses, 2 s each, starts 3 s after running; reached angle, load, temperature per joint (reports/arm_poses_*.csv). Needs `calibration/<arm>_arm.json` |
| `tools/arm_joint_test.py` | joint test: each joint alone to both ends of its test range and back, 2 s each, starts 3 s after running (reports/arm_joints_*.csv); `--arm left / right / both` |
| `tools/arm_random.py` | pick test: the hand goes to points picked at random from a grid in front of the robot (`--random`: any point in front), opens and closes the gripper at each. Every pose and move is checked first on the CAD model (no hits on the arm, torso or head, 10 mm clearance for the forearm / wrist / hand, never lower than hanging). `--list` plans without the arm; `--save plan.json` + `python sim/view_mini.py --zero --play plan.json` shows it in Isaac (points as spheres) |
| `tools/arm_common.py` | shared code of those two (calibration, smooth moves, readings, report) |
| `export/roll_pin_section.py` | cut-away picture of the shoulder-roll bearings and roll pins for the arm guide (step 5) |
| `export/guide_render.py`, `export/make_build_guides.py` | step pictures of the build guides (from `mini.urdf` / `leader.urdf`, about 15 s) |
| `sim/view_mini.py [--demo] [--stand]` | opens it in Isaac Sim (fixed base, a set pose; `--demo`: both arms move in a loop, gripper opening / closing; `--stand`: on the bench stand without the EasyMech) |
| `sim/handover_demo.py [--headless] [--cycles N]` | Isaac Sim loop: a chocolate bar (SimReady, 90 g) stands on the real table; one arm picks it, hands it to the other in the air, which stands it upright on its own side; next cycle the other way. Both arms move at the same time. Prints `RESULT cycle N ... OK` (~9.5 s per cycle, ~19 s for a full loop; `MINI_SPEED` = fraction of the servo speed limit, default 0.8; IK planning in worker processes, `sim/mini_plan.py`) |
| `sim/mini_ik.py` | forward / inverse kinematics straight from `mini.urdf` (exact Jacobian; used by `sim/handover_demo.py`) |
| `sim/mini_plan.py` | IK planning jobs for `sim/handover_demo.py`, run in worker processes so the sim window never freezes |
| `sim/isaac_test_mini.py [--hold]` | Isaac Sim tests, base fixed: every joint swept to its limits (-> `reports/isaac_sweep_report.csv`), or 4 poses held 30 s under gravity (-> `reports/isaac_hold_report.csv`). Ask before running: a few minutes each |
| `sim/mini_drives.py` | drive gains for Isaac (THE place): C001 direct 20 N m/rad / 1.9 N m, the 2:1 geared joints x 4 / 3.8 N m |
| `checks/check_mini.py` | full check, slow (~17 min): masses, print sizes, torques, joint sweeps, cable runs |
| `checks/check_chain.py` | drag chain and cables against the robot at 4 lift heights |
| `checks/torque_scan.py mini.urdf [payload_kg] [n]` | gravity torque of every arm joint over random poses |
| `checks/print_list.py` | every printed part's size and mass against the Bambu A1 bed |
| `checks/fea_shoulder_block.py` | voxel FEA of the shoulder block (PLA+) + its load capacity -> `reports/fea_shoulder_block.png` |
| `checks/fea_shell.py [h_mm]` | voxel FEA of the torso shell carrying the head (PLA+) + the camera-push capacity |
| `export/export_torso.py` | torso print files, lists, picture -> `CAD/mini/torso/` |
| `model/head_cad.py` | the head's printable parts (neck, camera fork); run alone: tilt sweep |
| `export/export_head.py` | head print files, lists, picture -> `CAD/mini/head/` |
| `model/head_static_cad.py` | STATIC head (no servos): anchor in the pan servo's place + static neck; reuses the head's camera fork, tilt adjustable 30..70 deg (curved slots + nuts, angle dial); run alone: slot / nut / clearance checks |
| `export/export_head_static.py` | static head print files, lists, picture -> `CAD/mini/head_static/` |
| `checks/check_head_static.py [n]` | static head vs the torso (foot contact, screw holes), column / carriage / chain, arms (at tilt 30..70), camera pose |
| `checks/check_head.py [n]` | head against the column / carriage / drag chain (pan x tilt x lift), and arms against the head |
| `checks/check_board_slide.py` | each Waveshare plate (2 side walls + head board on the floor) slides out of its torso socket to the front without hitting the shell |
| `checks/fea_head.py [h_mm]` | voxel FEA of the camera fork and the neck (PLA+) |
| `model/arm_cad.py` | the arm's printable parts (mm, in the URDF's link frames); `model/build_mini.py` uses them |
| `export/export_arm.py` | print files, assembly, lists and picture -> `CAD/mini/arm/` |
| `checks/check_arm.py` | arm collisions: zero pose, every joint's range (gears turning), joint combinations |
| `model/cables.py` | cable routes + clips; prints every cable's longest run over its joint's range against the 20 cm cable |
| `export/render_cables.py` | picture of the cable routes -> `CAD/mini/arm/preview_cables.png` |
| `checks/fea_arm.py [h_mm] [part ...]` | voxel FEA of the arm's load-carrying parts |
| `checks/check_inserts.py` | every heat-set insert hole: wall round it (1.2 mm) and that no later union filled it |
| `checks/check_print.py [part ...]` | support each printed part needs in its print orientation; flags support trapped where pliers can't reach |
| `checks/check_access.py` | every screw (97 per arm) in the build guide's order: can a hex key / driver reach its head |
| `checks/check_head_view.py` | how much of the arms' work area, the tote and the floor ahead the head camera sees (fixed / tilt / pan + tilt) |
| `export/render_gripper.py`, `export/render_wrist_view.py` | pictures: the gripper closed / open, and what the wrist camera sees -> `CAD/mini/arm/` |
| `export/insert_guide.py` | heat-set insert pictures for `docs/mini_build/00_inserts.md` (arm, torso, leader parts) |
| `checks/printable.py` | slicer-like layer check used by `checks/check_print.py` and the leader export: support area, islands (layers starting on air), 45 deg keels |
| **Leader** | |
| `model/leader_cad.py` | the leader arms' printable parts (v2: AS5600 knuckles, box-beam links, support-free), the station (2020 post, printed foot plate, yoke, case) |
| `model/leader_controls.py` | leader controls, look only (4 USB pedals on the floor, boxed e-stop on the desk) for the pictures and Isaac |
| `model/build_leader.py` | writes `leader.urdf` + `meshes/leader/` from `model/leader_cad.py` |
| `export/export_leader.py` | leader print files, lists, picture -> `CAD/mini/leader/` |
| `sim/view_leader.py` | opens the leader in Isaac Sim |
| `checks/check_leader.py` | clash check of both leader arms over random poses (from `leader.urdf`) |
| `checks/leader_ergo.py [--sweep]` | ergonomics with a seated adult: reach, comfort per test grasp |
| `checks/fea_foot.py [h_mm]` | voxel FEA of the leader's printed foot plate holding the 2020 post |
| **Lift bench stand and BOM** | |
| `export/lift_stand.py` | the C-Beam bench stand (plywood sheet + off-centre pillar, steel L brackets, printed motor cradle) -> `CAD/mini/stand/`; also its version on a deck on the EasyMech |
| `checks/check_stand.py [n] [--base]` | stand tests: fit, arm poses, tipping, forces, cradle FEA, pillar (`--base`: on the EasyMech) |
| `checks/check_base.py` | the robot on the EasyMech with the 4040 post: tipping, column mount strength |
| `export/make_bom.py` | the whole buy list -> `docs/mini_build/bom.md` / `bom.csv` (reads every `CAD/mini_*` fastener and print list) |

Run everything from this folder with the `env_isaaclab` conda env, for example:

```bash
conda run -n env_isaaclab python model/build_mini.py
OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python sim/view_mini.py
```

In `checks/check_mini.py` sweeps, the gear teeth always show small overlaps. That's expected: the sweep turns the big gear but not the
small one. `checks/check_arm.py` turns the pinions with the joints (and the gripper linkage with its opening), so it shows real contacts only.
