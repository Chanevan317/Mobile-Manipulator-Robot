# Mobile-Manipulator-Robot

A wheeled mobile manipulator for restocking retail shelves: a mecanum base, a C-Beam lift and 3D-printed SCARA
arms (STS3215 servos), with a small leader arm for teleoperation. Work in progress: the arms are being printed, and
the robot is tested in simulation (Isaac Sim, ROS 2).

**One-arm robot** (`prototype_mono`, the default: the mono holder robot on the bought EasyMech chassis, lift column
shifted to the right, the carriage facing the centre with one arm on it, the tote on the base behind the arm, two corner lidars):

![one-arm robot](mobile_manipulator_description/preview_prototype_mono.png)

**Two-arm robot** (`prototype_dual`: both arms beside the column, same chassis):

![two-arm robot](mobile_manipulator_description/preview_prototype_dual.png)

**Mini** (`robots/mini/`: the small robot to build now: the C-Beam lift on the EasyMech chassis, a printed torso, two
6-DOF arms of STS3215 servos with printed 2:1 gears at the shoulder and elbow, an Orbbec Gemini 2 head on pan + tilt).

**Final** (`robots/final/`: the commercial design v1, a look only: product shell on the EasyMech chassis, MABEL / OpenArm
torso and arms as placeholders).

All four stand on the same bought EasyMech mecanum chassis.

## Folders

| Folder | What |
|---|---|
| `CAD/SCARA_arm/` | the follower arm: print files, STEP, assembly, fastener lists |
| `CAD/mono_holder/` | one-arm robot: printed holder for the arm base and the scene camera mast on the C-Beam carriage |
| `CAD/dual_holder/` | two-arm robot: printed holder for both arm bases on the C-Beam carriage (and the scene camera mast) |
| `CAD/scene_cam/` | scene camera: Orbbec Gemini 2 on a pitch servo, on a swappable printed mast on the carriage |
| `CAD/leader_arm/` | the leader arm for teleoperation |
| `CAD/mini_arm/` | the mini robot's arms: print files, build guide, which servo on each joint |
| `CAD/easymech_build/` | parts to fit the lift, lidars and electronics onto the EasyMech chassis |
| `mobile_manipulator_description/` | the one-arm and two-arm robot models (URDF, meshes) and the CAD generator |
| `robots/mini/`, `robots/final/` | the mini robot (builder, checks, viewer) and the final product design (URDF, meshes, viewer) |
| `scenes/` | simulation scenes: `scene_v0/` one shelf with the robot standing still (arm test bench), `scene_v1/` store scene for the one-arm prototype (saved USD, robot stations), downloaded assets in `assets/` (not in git) |
| `scripts/` | every simulation script, by topic: robot tests, viewers, tasks, planning, ROS, scenes (`scripts/README.md`) |
| `train_pipeline/` | learning from demonstrations with LeRobot: record episodes in the store scene, check, convert to a LeRobotDataset, train ACT (`train_pipeline/README.md`) |

Large files (STL, STEP, PNG, ...) are stored with Git LFS: run `git lfs install` before cloning.
