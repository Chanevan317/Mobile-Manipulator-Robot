# Mobile-Manipulator-Robot

A wheeled mobile manipulator for restocking retail shelves. Everything stands on the same bought EasyMech mecanum
chassis with an OpenBuilds C-Beam lift, and every joint uses Feetech STS3215 servos.

There are three robots in this repo:

| Robot | Status | Where |
|---|---|---|
| **Mini** | **being built now**: two 7-joint printed arms on a printed torso, an Orbbec Gemini 2 head on pan + tilt, a hand-held leader for teleoperation | `robots/mini/` (code), `CAD/mini/` (print files), `docs/mini_build/` (build guides, buy list) |
| **v1 SCARA prototype** | finished design, frozen: one or two SCARA arms on the lift. Its follower arm and leader arm were printed | `mobile_manipulator_description/`, `scripts/`, `scenes/`, `train_pipeline/`, the other `CAD/` folders |
| **Final** | a look only: the commercial design v1 (product shell, MABEL / OpenArm placeholders) | `robots/final/` |

## The mini (start here)

| Folder | What |
|---|---|
| `robots/mini/` | the code: builds the robot model (`mini.urdf`), the print CAD, checks and FEA, the Isaac Sim viewer and demos. Every script is listed in its [README](robots/mini/README.md) |
| `CAD/mini/arm/` | arm print files, assembly, which servo on each joint |
| `CAD/mini/torso/` | torso print files |
| `CAD/mini/head/` | head print files (neck, camera fork) |
| `CAD/mini/leader/` | leader arms and station print files |
| `CAD/mini/stand/` | bench stand for the C-Beam lift (plywood, steel brackets, printed motor cradle) |
| `docs/mini_build/` | step-by-step build guides with pictures, and the whole buy list (`bom.md`) |

## The v1 SCARA prototype (frozen)

The mini still uses parts of it: the CAD helper code in `mobile_manipulator_description/generator/`, the EasyMech
chassis model, and the scene assets.

| Folder | What |
|---|---|
| `mobile_manipulator_description/` | ROS 2 package: the one-arm (`prototype_mono`) and two-arm (`prototype_dual`) URDFs, meshes, and the CAD generator (`generator/`, shared with the mini) |
| `CAD/SCARA_arm/` | the follower arm: print files, STEP, assembly, fastener lists |
| `CAD/leader_arm/` | its leader arm |
| `CAD/mono_holder/`, `CAD/dual_holder/` | printed holders for one or two arm bases on the C-Beam carriage |
| `CAD/scene_cam/` | scene camera mast on the carriage |
| `CAD/easymech_build/` | parts to fit the lift, lidars and electronics onto the EasyMech chassis |
| `scripts/` | Isaac Sim scripts by topic: robot tests, viewers, tasks, planning, ROS, scenes ([README](scripts/README.md)) |
| `scenes/` | `scene_v0/` one shelf (arm test bench), `scene_v1/` store scene; downloaded assets in `assets/` (not in git) |
| `train_pipeline/` | learning from demonstrations with LeRobot: record, convert, train ACT, evaluate ([README](train_pipeline/README.md)) |

![one-arm v1 robot](mobile_manipulator_description/preview_prototype_mono.png)

Large files (STL, STEP, PNG, ...) are stored with Git LFS: run `git lfs install` before cloning.
