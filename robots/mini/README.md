# Mini: the small robot to build now

A small two-arm robot we can build now, mostly 3D printed with a few metal parts.
It moved here from `~/Documents/experiments/mini_v0_2026-12-16`, where the older builder versions are still kept.

- **Base:** the bought EasyMech mecanum chassis. The electronics box on it holds the Jetson AGX Orin, the drivers and the
  battery.
- **Lift:** our real C-Beam XLarge, on a 4040 post.
- **Torso:** a printed shell on the carriage, open at the front. Inside: the 2 shoulder blocks, the Waveshare servo boards
  (one per arm, each its own bus and 7.5 V 6 A supply; on the bench a Mean Well GST60A07-P1J each), a USB hub and a
  24 V → 7.4 V DC-DC (needs ~6 A per arm). Power (24 V) and one USB come up the lift in a drag chain.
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
- **Head:** an Orbbec Gemini 2 on pan (on the torso top) + tilt, on the low-gear STS3215 C046 / C044.

Masses are estimates: PLA at 0.781 g/cm3 effective, servos 55 g.

## Files

| File | What it does |
|---|---|
| `build_mini.py` | builds the robot: writes `mini.urdf` and `meshes/` (about 1 min) |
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
| `fea_shoulder_block.py` | voxel FEA of the shoulder block -> `fea_shoulder_block.png` |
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
