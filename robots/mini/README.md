# Mini: the small robot to build now

A small two-arm robot we can build now, mostly 3D printed with a few metal parts.
It moved here from `~/Documents/experiments/mini_v0_2026-12-16`, where the older builder versions are still kept.

- **Base:** the bought EasyMech mecanum chassis. The electronics box on it holds the Jetson AGX Orin, the drivers and the
  battery.
- **Lift:** our real C-Beam XLarge, on a 4040 post.
- **Torso:** a printed shell on the carriage, open at the front. Since 2026-12-18 it sits 82 mm lower on the carriage
  plate: the whole 125 x 125 plate is behind the torso, and each shoulder block is held by 2 x M5 x 16 put in FROM BEHIND
  the carriage plate (plate holes y +-50 mm, z +-30 mm) into M5 heat-set inserts in the block. Only those outer holes work: behind
  the plate the C-Beam is 1.6 mm away, so nuts or heads on the other holes would hit it. Use an L hex key from the side. Print files:
  `CAD/mini_torso/`. The DC-DC is gone and the bottom is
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
  | gripper | parallel twin claw (Robotiq 2F-85 layout, UMI-style Fin Ray TPU fingertips): 2 parallelogram fingers, geared cranks (`CAD/mini_arm/preview_gripper.png`) |

  Reach from the shoulder axis to the gripper point: 0.464 m (Fin Ray fingertips).
  The arms are built from the **print CAD** (`arm_cad.py`, print files in [`CAD/mini_arm`](../../CAD/mini_arm/README.md)):
  that page also says which STS3215 to use on each joint, the bought parts, the assembly order and the checks.
- **Head (v5, 2026-12-18):** an Orbbec Gemini 2 on pan (on the torso top) + tilt, on the low-gear STS3215 C046 / C044.
  The tilt servo sits under the camera and the camera rides on a fork on both its horns; the pan axis is 56 mm in front of
  the torso's back. The old head (tilt servo beside the camera) hit the C-Beam from 15° of pan; this one turns ±90° at any
  tilt and lift height. Print files and details: [`CAD/mini_head`](../../CAD/mini_head/README.md).

Masses are estimates: PLA at 0.781 g/cm3 effective, servos 55 g.

**Head servo board (2026-12-21):** a third Waveshare board, for the head's two servos, on its own 5 V adapter. Its
SO-101 plate slides from the front onto a raised dovetail rail on the torso floor, in front of the USB hub, under the
shoulder servos (printed with the shell); one floor slot for its DC cable. Placement study in CAD/mini_torso/README.md.

**Build guides:** [`docs/mini_build/`](../../docs/mini_build/README.md) (servos, torso, arms, head, wiring, leader; step
pictures from the CAD).

## Files

| File | What it does |
|---|---|
| `build_mini.py` | builds the robot: writes `mini.urdf` and `meshes/` (about 1 min) |
| `servo_setup.py` | bench tool for the build: servo IDs, build positions for meshing gears, live position check |
| `guide_render.py`, `make_build_guides.py` | step pictures of the build guides (from `mini.urdf` / `leader.urdf`, about 15 s) |
| `view_mini.py [--demo]` | opens it in Isaac Sim (fixed base, a set pose; `--demo`: both arms move in a loop, gripper opening / closing) |
| `handover_demo.py [--headless] [--cycles N]` | Isaac Sim loop: a chocolate bar (SimReady, 90 g) stands on the real table; one arm picks it, hands it to the other in the air, which stands it upright on its own side; next cycle the other way. Both arms move at the same time. Prints `RESULT cycle N ... OK` (~9.5 s per cycle, ~19 s for a full loop; `MINI_SPEED` = fraction of the servo speed limit, default 0.8; IK planning in worker processes, `mini_plan.py`) |
| `mini_ik.py` | forward / inverse kinematics straight from `mini.urdf` (exact Jacobian; used by `handover_demo.py`) |
| `mini_plan.py` | IK planning jobs for `handover_demo.py`, run in worker processes so the sim window never freezes |
| `isaac_test_mini.py [--hold]` | Isaac Sim tests, base fixed: every joint swept to its limits (-> `isaac_sweep_report.csv`), or 4 poses held 30 s under gravity (-> `isaac_hold_report.csv`). Ask before running: a few minutes each |
| `mini_drives.py` | drive gains for Isaac (THE place): C001 direct 20 N m/rad / 1.9 N m, the 2:1 geared joints x 4 / 3.8 N m |
| `check_mini.py` | full check, slow (~17 min): masses, print sizes, torques, joint sweeps, cable runs |
| `check_quick.py` | quicker: masses, joint sweeps, torso inside, arm against torso |
| `check_chain.py` | drag chain and cables against the robot at 4 lift heights |
| `torque_check.py mini.urdf` | gravity torques with the arm stretched forward |
| `torque_scan.py mini.urdf [payload_kg] [n]` | gravity torque of every arm joint over random poses |
| `print_list.py` | every printed part's size and mass against the Bambu A1 bed |
| `fea_shoulder_block.py` | voxel FEA of the shoulder block (PLA+) + its load capacity -> `fea_shoulder_block.png` |
| `fea_shell.py [h_mm]` | voxel FEA of the torso shell carrying the head (PLA+) + the camera-push capacity |
| `export_torso.py` | torso print files, lists, picture -> `CAD/mini_torso/` |
| `head_cad.py` | the head's printable parts (neck, camera fork); run alone: tilt sweep |
| `export_head.py` | head print files, lists, picture -> `CAD/mini_head/` |
| `check_head.py [n]` | head against the column / carriage / drag chain (pan x tilt x lift), and arms against the head |
| `fea_head.py [h_mm]` | voxel FEA of the camera fork and the neck (PLA+) |
| `arm_cad.py` | the arm's printable parts (mm, in the URDF's link frames); `build_mini.py` uses them |
| `export_arm.py` | print files, assembly, lists and picture -> `CAD/mini_arm/` |
| `check_arm.py` | arm collisions: zero pose, every joint's range (gears turning), joint combinations |
| `cables.py` | cable routes + clips; prints every cable's longest run over its joint's range against the 20 cm cable |
| `render_cables.py` | picture of the cable routes -> `CAD/mini_arm/preview_cables.png` |
| `fea_arm.py [h_mm] [part ...]` | voxel FEA of the arm's load-carrying parts |
| `check_inserts.py` | every heat-set insert hole: wall round it (1.2 mm) and that no later union filled it |
| `check_print.py [part ...]` | support each printed part needs in its print orientation; flags support trapped where pliers can't reach |
| `check_access.py` | every screw (97 per arm) in the build guide's order: can a hex key / driver reach its head |

Run everything from this folder with the `env_isaaclab` conda env, for example:

```bash
conda run -n env_isaaclab python build_mini.py
OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python view_mini.py
```

In `check_quick.py` / `check_mini.py` sweeps, the gear teeth always show small overlaps. That's expected: the sweep turns the big gear but not the
small one. `check_arm.py` turns the pinions with the joints (and the gripper linkage with its opening), so it shows real contacts only.
