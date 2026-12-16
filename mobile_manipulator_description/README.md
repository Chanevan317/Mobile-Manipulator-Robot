# mobile_manipulator_description: full robot for simulation

This package is the full robot: a mecanum mobile base, the lift, the carriage, and two SCARA arms. Every joint moves.

The arm links use the real CAD parts from `../CAD/SCARA_arm/`, with their real masses. The lift is the real OpenBuilds C-Beam XLarge kit (1000 mm), its parts taken from the kit's STEP file (see [Lift](#lift-real-c-beam-xlarge-kit)). The base, the tote and the arm brackets are simple shapes with estimated masses.

## Files

The scripts are in the repository's `scripts/` folder (see `../scripts/README.md`), so this package holds only the
robot itself. Run them from the repository root, for example `python scripts/robot_tests/isaac_joint_test.py`.

| Path | Use it for |
|---|---|
| `urdf/mobile_manipulator_prototype_mono.urdf` (+ `_ros`) | **The one-arm robot (default):** the mono holder robot on the bought EasyMech chassis, no cover (everything visible), the raised full-width tote (~36 L, the shell's) on 4 posts behind the arm, two corner lidars. Isaac Sim, PyBullet, MuJoCo, Gazebo use the plain file (relative mesh paths); ROS 2 / RViz the `_ros` one (`package://` paths). See [One-arm robot](#one-arm-robot-prototype_mono). |
| `urdf/mobile_manipulator_prototype_dual.urdf` (+ `_ros`) | **The two-arm robot:** dual holder, arms at ±0.15 m facing ±90°, on the same EasyMech chassis, tote and lidars. See [Two-arm robot](#two-arm-robot-prototype_dual). |
| `urdf/mobile_manipulator_prototype_mono_shell.urdf`, `..._dual_shell.urdf` (+ `_ros`) | **The same two robots inside a product shell (DRAFT):** covered body, lidars at the rounded corners, raised full-width tote. See [Robots with a product shell](#robots-with-a-product-shell-draft). |
| `meshes/visual/` | STL files in metres. Shared by both arms. |
| `meshes/collision/` | Convex pieces of every part, about 350 per arm. Each one is ready for PhysX. |
| `../scripts/common/drives.py` | The motor gains, in one place. Both Isaac scripts use it. |
| `../scripts/viewers/isaac_view.py` | Opens Isaac Sim with both robots side by side (two-arm and one-arm, `--layout` for one of them) and nothing else: no motion, every joint holds its zero pose (`--paused`, `--fix_base`, `--self_collision`). |
| `../scripts/viewers/isaac_arm_view.py` | One arm alone on a fixed stand (no base or lift), opening and closing its gripper slowly (`--period S`, default 20 s per cycle). |
| `../scenes/scene_v0/` | One grey shelf with the one-arm robot standing still in front of it: a small test bench for the arm (no driving). |
| `../scenes/scene_v1/` | The store scene (outside this robot package, in the repository's `scenes/` folder) for the one-arm (mono) prototype, from free NVIDIA SimReady assets: a room with three walls and store lighting, a table, two racks, two shelves, 15 task products the arm can reach and random filler products. Its own README: download the assets, look at it, check it, save it as `scene_v1.usda`. |
| `../scripts/robot_tests/isaac_import_and_test.py` | Imports the robot into Isaac Sim, sets the motor drives, adds a floor, and plays a looping motion demo (`--duration S` stops it, `--save` writes a USD). |
| `../scripts/robot_tests/isaac_joint_test.py` | Tests every joint one at a time, or holds poses under gravity (`--hold`). |
| `../scripts/robot_tests/isaac_base_test.py` | Drives the mecanum base forward, sideways and turning, and measures how well it moves. |
| `../scripts/robot_tests/isaac_grasp_test.py` | Each arm picks a cube from a table, lifts it, swings it and puts it back. |
| `../scripts/planning/reach_test.py` | No simulator: maps which spots on tables and shelf boards each arm can reach (IK + collision checks), writes a CSV and a PNG. |
| `../scripts/tasks/mono/lib/mono_poses.py` | The one-arm poses: travel fold, tote spot and tote size (`use(layout)`: `prototype_mono` or `prototype_mono_shell`). |
| `../scripts/common/smooth_path.py` | Blends planned moves into smooth, time-optimal motions (TOPP-RA; `pip install toppra`); used by the scene_v1 pick / place. |
| `../scripts/robot_tests/isaac_dual_load_test.py` | Two-arm robot: the forces and torques both arm bases put on the dual-arm holder (for `generator/dual_holder_strength.py`). |
| `generator/mono_holder_strength.py`, `generator/mono_holder_fea.py` | One-arm robot: strength of the printed mono holder without a simulator. The first applies beam formulas on its cross-sections for 1210 arm poses; the second is a 3D FEA (`generator/voxel_fea.py`, numpy / scipy; `pip install pyamg` for the fast solver). Results in `../CAD/mono_holder/README.md` |
| `../scripts/common/proto_task.py`, `../scripts/tasks/dual/lib/proto_poses.py` | Prototype task helpers (time-synchronised moves, IK lines, reporting) and the planned poses and routes. |
| `../scripts/common/scara_ik.py` | Inverse kinematics for one arm plus the lift (gripper position, heading and tilt to joint angles). |
| `../scripts/common/self_collision.py` | Turns on self-collision (`--self_collision` in the other scripts). |
| `launch/display.launch.py`, `rviz/display.rviz`, `package.xml`, `CMakeLists.txt` | ROS 2 package: `ros2 launch mobile_manipulator_description display.launch.py` opens RViz with the robot and a slider for every joint |
| `../scripts/ros/ros_joint_check.py` | ROS 2: checks joint limits, the zero pose and the direction of every joint, through TF |
| `arm_link_masses.json` | Mass and centre of mass of each arm link |
| `preview_prototype_mono.png`, `preview_prototype_dual.png`, `preview_prototype_mono_shell.png`, `preview_prototype_dual_shell.png` | Pictures of the four robots (reaching forward / hand in the tote). `generator/render_robot.py` draws any layout from its URDF |
| `preview_piper_mono.png`, `preview_piper_dual.png` | Pictures only: our body with AgileX PiPER arms instead of the SCARA arms. Mono: one PiPER on a plate on our shoulder ring, so it turns around the column (facing the front / turned 150° toward the tote). Dual: one on each side bracket, each base on a 30° wedge so the arm leans out to its side, away from the lift, each in a different pose (≥ 49 mm from the column and carriage, 136 mm between the arms). PiPER model from agilexrobotics/piper_ros (MIT); not part of this package |

## Layouts (since 2026-12-16)

Four layouts, all on the EasyMech chassis: `prototype_mono` (default), `prototype_dual` and their `_shell` versions.
The old-base layouts (`prototype` = two arms on the 0.45 base, `prototype_mono_arm` = the mono holder on the 0.45
base, `prototype_mono_ring` / `_ring_side` = the parked shoulder ring) were deleted on 2026-12-16 with their URDFs, meshes
and old table / shelf task scripts; git history has them (e.g. commit c4dca35). The EasyMech ones were renamed
(`prototype_mono_easymech` → `prototype_mono`, `prototype_dual_easymech` → `prototype_dual`, `..._easymech_shell` →
`..._shell`); their URDFs did not change. The sections below about the old layouts are history.

## History: the old two-arm layout (`prototype`, deleted 2026-12-16)

| | `prototype` |
|---|---|---|
| Base | **0.45 × 0.45 m** mecanum since 2026-11-25 (was 0.50, as the one-arm robot); everything moved back with the front edge, so the reach past the front edge is unchanged |
| Lift column | 0.155 m in front of the base centre (0.18 on the 0.50 base), on the **working face** (the robot's front, +x) |
| Arms | right beside the column at y = ±0.15; zero pose straight out to each side (±90°; ±135° until 2026-11-25) |
| Lift | OpenBuilds C-Beam XLarge kit, 1000 mm beam (80 mm open face to the rear), NEMA 23 at the bottom, **0–0.871 m** |
| Carriage | the kit's XLarge gantry plate (125 × 125 × 6 mm, 1.5 mm behind the beam) with its 4 V-wheels + the printed **dual-arm holder** (`../CAD/dual_holder/`, PETG, two halves around the beam) carrying both arm bases and the scene camera mast |
| Tote | behind the column, flat floor, inside 0.29 × 0.44 m (was 0.34 × 0.47 on the 0.50 base; `dual_holder.dual_tote()`). Products are dropped in its middle, x −0.07 m. A funnel floor like the one-arm robot's was tried and dropped: the dropped boxes lie about 20 cm long, their ends reached the slope and one rolled onto its side |
| Scene camera | Luxonis OAK-D Pro on an STS3215 pitch servo, on a printed mast on the carriage in front of the column (`../CAD/scene_cam/`), moves with the lift: lens 0.33 m over the carriage origin, 80 mm in front of the column; joint `scene_camera_pitch` −10° … +80° (+ = down) |
| Lift moment, arms parked / both reaching with 0.25 kg | **0.1 / 14.2 N·m** |
| Tote floor reached, either arm / both | 0.094 / 0.049 m² |
| Arms colliding when each works its own half of the tote | **8 %** of target pairs |
| Reach past the front bumper, hand level / hand down | 0.41 m / 0.22 m |
| Stow pose | left (30°, 105°, −120°, hand level), right mirrored; clear at any lift; 5 mm past each side of the 0.45 m base (at 0.57 m up, above the bumper) |

The moment, tote and collision numbers come from the layout study of 2026-11-06 (180 / 150 links); the reach and stow rows are for the 130 / 130 links.

## Isaac Sim

```
cd mobile_manipulator_description
<isaac-sim>/python.sh ../scripts/robot_tests/isaac_import_and_test.py
#   --save mobile_manipulator.usd   converts to USD and exits
#   --headless                 no window
```

`<isaac-sim>/python.sh` is for a standalone Isaac Sim install. If Isaac Sim is installed with pip in a conda
environment (as in `env_isaaclab`), use `python` from that environment instead:
`conda activate env_isaaclab && python ../scripts/robot_tests/isaac_import_and_test.py`.

**Use the script (or a USD it saved), not the GUI import.** The URDF importer makes *acceleration* drives with
its own stiffness (625 per degree) and ignores our gains. The script replaces them with the force drives from
`../scripts/common/drives.py`. If you do import by hand (File → Import → `urdf/mobile_manipulator_prototype.urdf`), use:
fix base off, merge fixed joints off, self-collision off, collider type convex hull (the collision meshes are
already convex pieces), joint drive position. Then set every drive to type *force* with the gains in the table
below, and set the 36 `*_roller_*` joints to stiffness 0 and damping 0.

### Motor gains (`../scripts/common/drives.py`)

These are force drives: torque = kp × position error + kd × speed error, capped at the max force.
The max force and the speed limit come from the URDF `<limit>` values.

| Joints | kp | kd | Max force | Speed limit |
|---|---|---|---|---|
| STS3215: shoulder (swings the whole arm) | 40 N·m/rad | 1.5 N·m·s/rad | 1.9 N·m | 4.7 rad/s |
| STS3215: elbow, wrist pan, wrist pitch, wrist roll | 20 N·m/rad | 0.8 N·m·s/rad | 1.9 N·m | 4.7 rad/s |
| Fingers (each jaw) | 2000 N/m | 100 N·s/m | 80 N | 0.056 m/s |
| Lift | 100000 N/m | 2000 N·s/m | 300 N | 0.10 m/s (full travel takes 7 s; was 0.05 until 2026-11-06) |
| Wheels (speed control) | 0 | 2 N·m·s/rad | 6 N·m | 25 rad/s |
| Mecanum rollers | 0 | 0 | 0 | passive |

USD stores angular gains per degree; `drives.py` converts. Change gains only in `drives.py`.

**Ramp your commands.** Don't jump a joint target further than its speed limit allows in one step: use
`rate_limit()` from `drives.py` on every command (teleop, policies, demos). Real servos and the lead-screw
lift ramp too. It also avoids a PhysX problem: if the lift is asked to move faster than its speed limit
while the base is free, it crawls at about 5 mm/s instead (found with the demo; the arm joints are not affected).

## Testing each joint

```
<isaac-sim>/python.sh ../scripts/robot_tests/isaac_joint_test.py                          # every joint, base fixed
<isaac-sim>/python.sh ../scripts/robot_tests/isaac_joint_test.py --joint left_wrist --slow  # just one arm's wrist, slowly
<isaac-sim>/python.sh ../scripts/robot_tests/isaac_joint_test.py --wheels                  # also spin the wheels (base free)
<isaac-sim>/python.sh ../scripts/robot_tests/isaac_joint_test.py --hold                    # hold 3 poses for 30 s each
<isaac-sim>/python.sh ../scripts/robot_tests/isaac_joint_test.py --usd mobile_manipulator.usd   # the same tests on a saved USD
<isaac-sim>/python.sh ../scripts/robot_tests/isaac_base_test.py                            # drive the mecanum base
<isaac-sim>/python.sh ../scripts/robot_tests/isaac_grasp_test.py                           # pick, lift, swing and place a cube
<isaac-sim>/python.sh ../scripts/tasks/dual/isaac_shelf_task.py                           # shelf A -> tote -> shelf B (about 2 min)
<isaac-sim>/python.sh ../scripts/tasks/dual/isaac_table_task.py                           # prototype: table A -> tote -> table B, both arms
python ../scripts/planning/reach_test.py                                                # no Isaac: reach maps for tables and shelves
```

### Lift (real C-Beam XLarge kit)

The column, the carriage plate and the top end mount are the **parts of the user's kit** (OpenBuilds C-Beam XLarge
linear actuator, 1000 mm, from 3DPrintronics), taken from the kit's STEP file by `generator/cbeam_import.py` (run once
with FreeCAD; its meshes and part list are in `generator/cbeam/`). The STEP is the 500 mm version: the beam and the
8 mm lead screw are stretched to 1000 mm, everything else is as in the kit (end mounts, 625 bearings, collars,
coupler, 40 mm spacers, NEMA 23, gantry plate, 4 V-wheels on eccentric / 6 mm spacers, the lead-screw nut block, all
the bolts). Masses: aluminium / steel / POM from the part volumes, motor 0.7 kg (catalogue).

| | |
|---|---|
| Beam | 40 × 80 × 1000 mm, open 80 mm face to the rear; bottom end at base z 0.313, top end mount up to 1.325 |
| Motor | NEMA 23 at the **bottom**, under the bottom end mount on 40 mm spacers: its bottom is at base z 0.205, so it goes through a ~60 × 60 mm hole in the deck |
| Gantry plate | 125 × 125 × 6 mm, 1.5 mm behind the beam's open face (x −0.0275 … −0.0215 from the beam axis), top at carriage z 0.02 |
| Travel | 1000 − 125 = 875 mm between the end mounts; the URDF keeps 2 mm from each: **0–0.871 m** (was 0.885 with the estimated lift) |
| Column foot | **estimate (ours):** a 6 mm aluminium angle on the beam's closed front face, its foot bolted to the deck |
| Masses | column 3.66 kg (beam 2.16, motor 0.70, hardware + lead screw 0.60, foot 0.20), top end mount 0.15 kg, carriage 0.90 kg (kit 0.34 + brackets) |

Collisions use boxes (beam, bottom stack, foot, top end mount, plate, wheels); the visuals are the kit meshes.
The scene camera's post now stands on the real plate's back face (x −0.0435 … −0.0275), outboard of the top end mount;
the camera itself didn't move.

### Prototype tasks (2026-11-09, arm links 130 / 130, C-Beam XLarge lift)

Both run on the prototype layout. The left arm does the shelf work; in the table task each arm works its own half.
The arm that waits parks straight out to its side with the hand level. Both arms travel stowed.

| Task | Result (Isaac, headless, self-collision on) |
|---|---|
| `isaac_shelf_task.py` (shelf A 0.70 m -> tote -> shelf B 0.50 m) | **6/6 OK in 66 s** (was 90 s): item flat in the tote, placed on shelf B, upright |
| `isaac_table_task.py` (table A -> tote -> table B, 0.75 m, both arms at once) | **10/10 OK in 76 s** (was 93 s; 0.12 m vertical approach with the 0.885 m lift) |
| both again on the ±90° mounts and 0.45 m base (2026-11-26) | shelf **6/6 OK in 67 s** (item 2 mm from its target), table **10/10 OK in 76 s** (both products 1 mm). Changed for it: the shelf task stops 25 mm closer (`SHELF_REACH` 0.635), and its tote drop points the hand back and to the right (yaw 255°), because with the ±90° mounts its elbow bend can't reach the tote middle pointing straight back |
| same with `--sequential` (one arm at a time) | 10/10 OK in 174 s (before the speed-up; not rerun) |

Since 2026-11-11 both use the faster moves the mono tasks use: full allowed speed after a 0.3 s ramp (instead of a
cosine profile), and a move ends once the joints stop (holding a product the wrist pitch sags a little and never got
within the old 2° tolerance). Same paths and speed limits as before.

Re-planned for the shorter links: the stow pose is now hand level (30°, 105°, −120°), inside the footprint and
clear at any lift; the shelf item sits at (0.66, 0.22) m in the robot frame; the shelf task uses a tote spot with
the shelf's elbow bend (an elbow flip while carrying slid the lying item 52 mm down the jaws).

Speed (2026-11-06): lift 0.10 m/s (was 0.05), straight hand moves timed by distance (0.20 m/s, never faster
than the lift allows), jaw waits 0.6–0.8 s, 0.1 s settle. The shelf task went from 123 s to 91 s, the single-table
task from 236 s to 136 s.
Both arms at once (default in the table task): the two products must be at the same height (one shared lift).
The arms unfold from stow one at a time (left, then right; folding the other way round) and use the tote spots
`TOTE2` (0.26 m apart); 48 two-arm moves were checked offline with arm-against-arm collisions.
The robot stops with the table edge 0.36 m from its centre (0.10 m past the bumper); the products sit 6 cm in from
the edge because the hand-down reach ends about 0.17 m past it.

How the moves were made safe:
- Every joint-space move is **time-synchronised** (all joints start and stop together), so the arm sweeps the
  straight joint-space line that was checked offline with the collision meshes, the other arm, and the held product.
- **Stow:** the fold sits next to the carriage; the only clear way in or out is the elbow alone (stow <-> "elbow open").
- **Tables:** raise the lift before swinging over the table and lower it only after swinging away. A move that
  lowers while it swings drags the product into the table (this happened in the first Isaac run).
- **Lift travel:** with 0.885 m of travel a hand-down pick works on tables up to about 1.0 m (0.12 m approach on
  0.75 m), and a level grasp reaches shelf boards from about 0.38 to 1.27 m.

### Reach test (`reach_test.py`, prototype, 2026-11-25: mounts ±90°, links 130 / 130)

Table edge 0.30 m and shelf edge 0.55 m in front of the base centre; 3 cm grid; the other arm parked. In brackets: the
old ±135° mounts. On the 0.45 m base (2026-11-25) the robot stops 25 mm closer (edges 0.275 / 0.525) and the table and
shelf numbers are the same; the smaller tote: 39 % of its floor (0.053 m²), both arms 0.010 m².

| Surface | Reachable (either arm) | Both arms | Deepest past the edge | Width at 0.10 m past the edge |
|---|---|---|---|---|
| Table 0.45 / 0.60 / 0.75 / 0.90 m, hand down | 0.120 m² (0.095) | 0.015 m² (0) | 0.18 m | 0.69 m (0.54) |
| Shelf boards 0.70 and 1.10 m, hand level | 0.087 m² (0.058) | 0.003 m² (0) | 0.15 m (0.12) | 0.54 m (0.36) |
| Tote, hand down | 44 % of the floor (47 %) | 0.013 m² (0.022) | | |
| Shelf boards 0.30 m and 1.40 m | none (lift travel) | | |

With the old 180 / 150 links: tables 0.159 m², 0.24 m deep; shelf 0.099 m², 0.18 m deep (and no 0.90 m table or
1.10 m shelf, with the 0.70 m lift).

**Mounts turned from ±135° to ±90° (2026-11-25).** At ±135° each arm's blind sector (outside the shoulder's ±115°)
pointed forward and inward: each arm reached only its own half in front, and a strip about 10 cm wide in the middle
was reachable by neither. At ±90° the blind sector points at the column, where nothing is reachable anyway: the two
halves now meet, and on tables they overlap in the middle. A layout study (mount angle 45 to 135°, arm spacing 0.12 to
0.18 m, one arm 10 or 18 cm higher, the column set back) found ±90° at ±0.15 m the best overall; closer arms would put
the arm base's pillar into the column, a height offset costs reach (the higher hand must pitch down), angles below 90°
lose the tote. Still mostly a two-picks-at-once robot: two-hand work on one item has a small shared area.

Add `--self_collision` to any of them (and to `isaac_import_and_test.py`) to make the robot's own parts collide.
The grasp test has it on by default (`--no_self_collision` turns it off).

### Self-collision

Off by default in the import, as before. `--self_collision` turns it on with the same rules as
`generator/urdf_selfcol.py`: parts joined by fixed joints count as one body, a body never collides with
itself or with the body it is jointed to, and mecanum rollers ignore each other (822 ignored pairs).
Everything else collides: arm against arm, arm against column, carriage or tote, and one jaw against the other.
Use it for teleop and data collection, so a policy can't learn to move one arm through the other.

With self-collision on, the joint sweep (all other joints at 0) stops some pan joints early. That is the two
arms hitting each other, not an error. With both arms pointing forward, 230 mm apart, the first contact comes
early: about -9° (shoulder), -21° (elbow) and -39° (wrist pan), where the moving arm's jaw touches the other
hand (CAD check). In the Isaac sweep the moving arm then pushes the other arm aside (its servos only hold
1.9 N·m) and stops at about -65° / -42° / -79°. When the other arm is out of the way, the full range is
available.

The script moves one joint at a time, from 0 to its lower limit, then to its upper limit, then back to 0. Every other joint holds at 0 while it does. For each joint it prints:
- the range the joint actually reached
- the worst tracking error
- whether the joint returned to 0
- a status: `OK`, `SHORT OF LIMIT`, `DOES NOT RETURN`, `LAGS (tune gains)`, `LEFT FINGER DOES NOT FOLLOW` (the left jaw isn't tracking its command) or `BLEW UP`

The results are also saved to `joint_test_report.csv`. Moves are slowed down if needed so they stay under each
joint's speed limit (the lift needs about 20 s to go from 0 to 0.885 m and back).

`--hold` holds three poses (arms forward; lift at the top with the jaws open; arms folded) for 30 s each, under
gravity. It reports each joint's error from its target and its drift (how far it moved after the first second).
It passes when the drift is under 1° (1 mm for the lift).

`isaac_base_test.py` drives the base forward, backward, left, right and turning on the spot. It reports the
speed reached compared with the command, any unwanted motion in other directions, the bounce in height and the
tilt. Wheel speeds come from standard mecanum mixing (positive wheel speed rolls forward; `R` = 0.05 m,
`LX` = 0.17 m, `LY` = 0.222 m):

```
fl = (vx - vy - (LX+LY)·wz) / R      fr = (vx + vy + (LX+LY)·wz) / R
rl = (vx + vy - (LX+LY)·wz) / R      rr = (vx - vy + (LX+LY)·wz) / R
```

## History: one-arm robot on the 0.45 base (`prototype_mono_arm`, deleted 2026-12-16)

The official prototype since 2026-11-23: **one arm on the lift carriage, the lift column shifted to the side.** Moved
forward and the camera put over the arm on 2026-11-24; base 0.45 × 0.45 m and the tote over the whole deck the same day.

| | |
|---|---|
| Base | **0.45 × 0.45 m** mecanum (was 0.50; the other layouts keep 0.50), wheels at (±0.145, ±0.197) |
| Lift column | **0.155 m in front** of the base centre (7 cm behind the deck's front edge) and **0.122 m to the right** of the centreline, turned so the gantry plate (the carriage) **faces the centre**; the carriage's front ends at the bumper |
| Carriage | the kit's gantry plate + the printed **mono holder** (`../CAD/mono_holder/`): the arm base (01 + 02) on a pad (with a rib and a web down to the legs), a post behind the beam and a bar over the arm for the scene camera. Strength-checked with an FEA: safety factor ≥ 3.5 with 0.5 kg in the gripper |
| Arm | the prototype's own arm (shoulder ±115°, elbow ±125°, wrist pan ±122°, 130 + 130 mm links), its shoulder on the robot's centreline at x 0.155; zero pose points **left**, so the blind sector faces the column |
| Tote | on the **base**, as in the original design (the lift lowers the hand into it); **L-shaped over the whole deck**: behind the arm (x −0.218 … 0.065, full width) plus the free left side up to the front edge (x 0.065 … 0.218, y 0.06 … 0.218), walls 0.12 m. The floor is **flat where the hand reaches** (plus 50 mm of room for the hand) and **rises at 30°** from there to the walls, so a product that slides into a corner or the back strip comes back down to where the arm gets it. Shape: `../CAD/mono_holder/tote/` |
| Lift travel | 0–0.871 m (nothing stands over the beam) |
| Scene camera | Orbbec Gemini 2 (colour 86° × 55°, depth 91° × 66°) on a pitch servo, on a 103 mm mast on the holder's bar, its tilt axis **60 mm behind and 15 mm left of the shoulder** (further back sees more of the work), lens 0.33 m over the carriage, looking forward; mounted upright, its USB cable turned back through the cradle and tied to it |

![one-arm robot](preview_prototype_mono.png)

Joint names are the normal arm's (`left_shoulder_pan`, `left_elbow_pan`, `left_wrist_pan`, ...). The LeRobot names in
`../train_pipeline/` are `shoulder.pos`, `elbow.pos`, `wrist_pan.pos` (datasets from the ring robot don't mix with these).
Gains: the normal arm's (`drives.py`). Travel fold `mono_poses.STOW` (shoulder 10°, elbow 110°, wrist pan 60°, hand
level): inside the footprint, clear from lift 0 to 0.871 m.

**Reach** (`reach_test.py --layout prototype_mono_arm --edge 0.255 --shelf_edge 0.255 --shelf_angle 30`: furniture as
close as the robot can stand, 0.255 m from the base centre on the 0.45 base):

| | Tables (hand down) | Shelf boards 0.70 / 1.10 m (hand level) | Tote floor |
|---|---|---|---|
| Area | 0.074 m², up to 0.21 m past the edge, 0.42 m wide at 0.10 m | straight in: 0.025 m², a 0.15 m strip left of the centre; **round products entering up to ±30°: 0.072 m²** | 0.050 m², all on the flat floor (the old L tote on the 0.50 base: 0.047) |
| Shoulder at x 0.12 (2026-11-23) | 0.048 m² | 0.025 m² | — |
| Ring robot (furniture at 0.36 m: its camera stuck out) | 0.060 m² | 0.045 m² | — |

Shelves are limited by the arm itself, not by where it sits: with the hand pointing straight in, the middle and the right
need the forearm to point backward, past the wrist pan's ±122° (shoulder forward, mount turned ±20–30°: all 0.020–0.026
m²). The ring robot's extra joint got round that. The robot drives sideways to each shelf product instead
(`stations_mono.py`). **Angled entry** (`grasp_plan_mono.ENTRY`): round products (bottles, cans, cups) may be taken
up to ±30° off straight in. Not boxes: a product gripped at an angle sits turned in the hand, the drop into the tote
turns that into a roll the wrist can't undo, and a box then goes back on the shelf turned by the entry angle.

**Isaac Sim results (headless):**

| Test | Result |
|---|---|
| Joint sweep (2026-11-23) | 8/8 OK; shoulder / elbow / wrist pan reach their limits, lift 0–870.7 of 871 mm |
| Hold, 3 poses × 30 s (2026-11-23) | 21/21 OK, no drift |
| Store scene, Gemini 2 head + reinforced holder, camera tilt 55° (2026-11-25) | **14 / 14** pickable stations picked, dropped in the tote, picked out and put back **1–6 mm** from where each stood (turned ≤ 3°, tilted ≤ 0.4°), nothing else moved over 10 mm. Scene check: reach 15 / 15, scene 23 / 23 |
| Store scene on the 0.45 base with the funnel tote (2026-11-24) | **14 / 14** pickable stations picked, dropped in the tote, picked out and put back **1–6 mm** from where each stood |
| Angled entry, round products (forced test stations, ±30°) | **4 / 4**, back 1–6 mm from their spots (a bottle may end turned about its own axis) |
| Store scene on the 0.50 base, old L tote | **14 / 14** pickable stations: picked, dropped in the tote, picked out and put back 1–14 mm from where each stood, nothing else knocked. `shelf_b2_milk_c01` is picked but not put back (the round bottle leans in the tote). Not pickable: `rack_b0_boxedFood_d01` (only a far stop at 0.64 m is free; the jaws missed it), and as on the ring robot `shelf_b1_yogurt_a01`, `shelf_b2_yogurt_c01`, `rack2_b0_cannedFood_h01` (packed run) |

## One-arm robot (`prototype_mono`)

**Tote since 2026-12-16:** the raised full-width tote of the shell robots (inner x −0.289…0.125, y ±0.289, floor top
z 0.242, rim 0.425, slanted back board from x −0.07, ~36 L) on four 20 × 20 mm posts from the top plate (z 0.168…0.235),
with no cover, so the chassis, electronics box and lidars stay visible. It replaces the 19 L box described below. The
rear-right lidar sits under the tote's corner (8 mm between its guard roof and the tote) and its scan plane stays open.
Reachable tote floor 0.049 m² (box: 0.025). Stations are unchanged. The travel fold touches the rim only at lift 0
(travel is at 0.20). The build package (`../CAD/easymech_build/`) still draws the old box tote.

The one-arm robot (same arm, mono holder, lift and scene camera as `prototype_mono_arm`) on the **bought EasyMech
independent-suspension mecanum chassis** (Robu SKU 1363935). The build package (what to order, print and drill) is in
`../CAD/easymech_build/`.

| | |
|---|---|
| Chassis | 2020 frame 550 × 380 mm, top plate 168 mm over the floor, 4 × 152 mm mecanum wheels at (±0.215, ±0.2675); robot 0.58 m wide. Suspension modelled **rigid**; the 2 front shocks are replaced by printed struts on the real robot |
| Lift column | C-Beam on a 4040 post (252 mm) on an 8 mm aluminium foot plate, front-right; shoulder at x 0.205, **20 mm lower** than on `prototype_mono_arm` (carriage 0.40 m at lift 0) so the hand reaches the tote floor |
| Tote | simple box behind the arm, inside 383 × 316 × 183 mm, a slanted back board (28°) at the rear; ~19 L usable. Right wall 50 mm in from the frame edge, for the rear lidar |
| Lidars | two (RPLIDAR A2 size, model not chosen) **centred on the diagonal frame corners** (front-left, rear-right), on printed plates on the top plate, scan plane **206 mm** over the floor. Each sees ~271°, together 100 % of the circle; nothing next to the robot is blind. Each sticks out 40 mm |
| Lidar guards | a printed roof 5 mm over each lidar on one post, on the side the robot already blocks (no view lost) |
| Forbidden zones | a box 3 cm round each lidar + guard, floor to 3 cm over the roof (`../scripts/common/keepout.py`). Any arm command that goes deeper into one is not sent (planner, teleop, policies, replay); the planner plans round them with 2 cm more |
| Electronics box | printed, front-left beside the column (Jetson AGX Orin size), notched round the front-left lidar |
| Mass | ~26 kg in the URDF (estimates); heaviest wheel ~8.6 kg (front) |

![EasyMech robot](preview_prototype_mono.png)

Run any mono script on it with `MM_LAYOUT=prototype_mono` (the lidar viewer and the zone demo use it by default).

**Results:**

| Test | Result |
|---|---|
| `urdf_check.py`, self-collision (home, hand in the tote, fold) | clean |
| Build package checks (`../CAD/easymech_build/checks.txt`) | 35 OK |
| Store scene pick + place back (2026-12-08, before the lidars, 5 mm furniture margin) | picked **14 / 14**, put back **11 / 14**: chocolate tipped 18° in the tote (no re-grasp from above), boxed cereal fell over when put back, coffee cup 21 mm off its spot |
| Forbidden-zone demo in Isaac (`keepout_demo_mono.py`, 2026-12-08) | 2 / 2: the arm, commanded into the front-left zone from above and from the side, stopped at the zone's edge and could move away |
| Lidar view in the store scene (`lidar_view_mono.py`) | both lidars see the whole circle while driving |

Not done yet: the store pick test with the lidars and zones, joint / hold / base tests, teleop and recorded demos.

## Two-arm robot (`prototype_dual`)

The two-arm robot on the same bought EasyMech chassis. Everything below the carriage is the one-arm EasyMech robot's
(chassis, column 70 mm behind the frame's front, tote with the slanted back board, two corner lidars with their guards),
except the electronics: they sit **under the top plate** (battery at the rear, computer and drivers in front), so there
is no electronics box on top. On the carriage: the dual holder, both arms 0.15 m each side of the column, facing outward
(±90°), the scene camera on the holder's front bridge.

![Dual EasyMech draft](preview_prototype_dual.png)

What was checked without Isaac (2026-12-09):

| Check | Result |
|---|---|
| `urdf_check.py` | 100 links, 99 joints, no errors |
| Self-collision (home, lift top, mixed, stow / open / ready at 4 lift heights) | clean |
| Arm maths (`scara_ik`) vs the URDF | 0.002 mm |
| Reach (`reach_test.py`) | tables 0.099 m², shelves 0.067 m² (same as the 0.45 dual); tote 53 % of the flat floor (was 39 %) |
| Weight, worst wheel | about 29 kg; 11.1 kg on one front wheel with both arms reaching forward at the top (0.5 kg each); tips only above about 2.7 m/s² |
| Fold, open, park, ready poses vs the lidar no-go zones | clear at every lift |
| Tote drops / re-grasps (`scripts/tasks/dual/lib/tote_em.py`, collision meshes) | 4 pairs × 3 grip heights: clear |

PARK hits the tote walls with the lift at the very bottom (clear from 5 cm up). The scene scripts run it with
`--layout prototype_dual` (see `../scenes/scene_v1/README.md`, section 5b).

**Isaac (2026-12-10): 4 / 4 pairs** picked, put in the tote one after the other, taken out again and put back on the
shelf, every product 1-6 mm from where it stood (`pick_to_tote_dual.py --layout prototype_dual --all --place`).
To get there:
- **The tote's front wall moved 10 mm forward** (inside x 0.115 -> 0.125, for both EasyMech robots). Before, the second
  of two round bottles had to be let go 11 cm over the floor (the gripper is wider than the room by the wall), and it
  fell too low to be picked up again. Now every product is let go 2 cm over the floor. The foot plate under the column
  and the electronics box start 10 mm further forward to make room (foot plate 140 x 140, box 137 long; build package
  redone, 36 checks OK).
- When taking a product out of the tote: the first product sits at the very edge of the arm's reach, so a 2-3 mm slide
  made it unreachable; the hand may now grip up to 10 mm closer to where it was dropped. A hand next to the front wall
  never goes lower than where it let go (going lower put the gripper on the wall).

## Robots with a product shell (DRAFT)

Layouts `prototype_mono_shell` and `prototype_dual_shell` (2026-12-16). Column, carriage and arms are
the same as on the two EasyMech robots above; only the body around the chassis changes. The other layouts are unchanged.

Seen from the floor up:

| Part | Height (z, m) | What it is |
|---|---|---|
| Skirt | 0.045 to 0.158 | 4 mm side panels all round, 624 x 624 mm with rounded corners (radius 46 mm). Each wheel shows through an arch-shaped window. The wheels and rollers stay at least 11.6 mm away from the panels. |
| Accent strip | 0.158 to 0.168 | A teal band on top of the skirt. |
| Deck ring | 0.165 to 0.168 | A plate that fills the space round the EasyMech top plates, over the wheels. |
| Lidar slot | 0.168 to 0.235 | An open band all round. Each lidar sits in a rounded corner (front-left and rear-right), so it sees past the body. Inside the band there is only a dark core panel, set 10 cm back from the outline. |
| Tote | floor 0.235, rim 0.425 | Full width, on top of the slot, with the same slanted back board as before. Inside: x -0.289 to 0.125, y ±0.289, 183 mm deep, about 36 L. The draft's tote is 19 L. |
| Front cover | 0.235 to 0.290 | A white cover in front of the tote, with a hole for the column. At lift 0 the carriage is 5 mm above it. |

The electronics go under the top plate on both robots, as on the dual draft, so there is no electronics box on top.
The masses of the shell parts are estimates. The real panels and their brackets are not designed yet.

![Shell, one arm](preview_prototype_mono_shell.png)
![Shell, two arms](preview_prototype_dual_shell.png)

Checks done without Isaac (2026-12-16):

| Check | Result |
|---|---|
| `urdf_check.py` | mono 89 links / 88 joints, dual 100 / 99, no errors |
| Self-collision (home, lift 0.3, a mixed pose) | clean on both |
| Other URDFs | byte-identical to before |
| Tote reach, hand down (`reach_test.py`) | mono **0.046 m²** (draft 0.025), dual **0.065 m²** (draft 0.032). This is about 41 % / 58 % of the flat floor, because the tote is now wider than the arm reaches at its sides. |
| Mono fold pose (STOW) | clear from lift 0.05 up. At lift 0 the hanging hand touches the higher tote rim; the draft was clear there. STOW uses lift 0.20. |

Trade-off: the tote floor is 57 mm higher, so every tote visit needs about 57 mm more lift travel, which is about 0.6 s
each way at 0.10 m/s. Not done yet: stations, plan caches, the build package and Isaac runs for these layouts.

## History: shoulder ring (`prototype_mono_ring`, parked 2026-11-23, deleted 2026-12-16)

**Parked on 2026-11-23** (replaced by the one-arm prototype above; its files stay, and the three mono task scripts
below still run on it). It was **one arm, whose shoulder is a ring bearing around the lift
column**, so the arm can swing all the way round the robot (front, both sides, the tote behind). The rest of the arm
(elbow to gripper) is the same CAD as the prototype's. The prototype URDFs are not changed by it.

| | Prototype | Ring robot |
|---|---|---|
| Arms | 2, beside the column, zero pose 45° toward the tote | 1, shoulder ring around the column, zero pose forward |
| Shoulder | STS3215 in the arm base, ±115° | a **ring** around the column on 2 × 6820-2RS bearings, driven by an STS3215 through a 72 / 18 PETG gear (4:1), ±180° (cables in a reversing loop, no slip ring; needs the servo's multi-turn mode), torque limited to 60 % (4.6 N·m) for the gear teeth; **then the prototype's own arm base on a shelf on the ring, 161 mm out, with its shoulder servo (±115°)** |
| Links | 130 + 130 mm | **one** 130 mm link, then the wrist (the forearm part is not used) |
| Arm plane | carriage z 0.0655 | carriage z 0.084 |
| Lift travel | 0–0.871 m | 0–0.81 m (the ring's clamp meets the lift's top end mount above 0.815 m) |
| Scene camera | OAK-D Pro on a pitch servo, mast on the holder's front bridge | the same camera and head, shorter mast on a pedestal on the ring clamp |

(Its picture was `preview_prototype_mono.png` before 2026-11-23; see git history.)

**Joint names** stay those of the 3-pan arm, so every script and the IK work unchanged:

| Joint | Mono arm (since 2026-11-13) |
|---|---|
| `left_shoulder_pan` | the **ring** (±180°) |
| `left_elbow_pan` | the arm base's **shoulder** servo, 0.161 m from the column axis (±115°) |
| `left_wrist_pan` | the wrist, 0.13 m further (±122°) |
| `left_wrist_pitch`, `left_wrist_roll`, fingers | as on the prototype |

Links: `left_base` = the fixed ring parts (on the carriage), `left_upper_arm` = the rotor + cable tray, `left_arm_base` =
the prototype arm base (fixed to the rotor), `left_forearm` = the 130 mm link with the wrist-pan servo.

**The ring** is the printable design in `../CAD/mono_ring/` (README there: parts, assembly, strength). The URDF uses
those parts directly; the L bracket bolts through four of the real gantry plate's holes.

**Reach** (`reach_test.py --layout prototype_mono_ring`, hand down on tables / level into shelves):

| | Prototype, both arms together | Mono, one arm |
|---|---|---|
| Tables 0.45–0.90 m | 0.095 m², two separate patches (y ±0.42) with a dead strip in the middle | 0.070 m², one patch (y ±0.25) **including the middle** |
| Shelf boards 0.70 / 1.10 m | 0.058 m² | 0.045 m² |
| Tote floor (hand down) | 45 % | 36 % |
| Shelf board 0.30 m | no | no |

**Run it** (from this folder, with `conda activate env_isaaclab`):

```bash
python ../scripts/tasks/mono/isaac_mono_task.py               # stationary: table in front -> tote behind -> table
python ../scripts/tasks/mono/isaac_mono_table_task.py         # the table-to-table task, 2 products, one arm
python ../scripts/tasks/mono/isaac_mono_shelf_task.py         # the shelf task, 1 product, one arm
python ../scripts/robot_tests/isaac_joint_test.py --layout prototype_mono_ring [--hold]
python ../scripts/robot_tests/isaac_import_and_test.py --layout prototype_mono_ring
python ../scripts/planning/reach_test.py --layout prototype_mono_ring
```
Add `--headless` for no window. In RViz: `ros2 launch mobile_manipulator_description display.launch.py layout:=prototype_mono_ring` (`layout:=prototype_mono_arm` for the one-arm prototype).

**Isaac Sim results (2026-11-13, ring layout B, headless):**

| Test | Result |
|---|---|
| Joint sweep | 7/7 OK; ring ±180° (lags 1.6° at most), lift 0–809.7 of 810 mm |
| Hold, 3 poses × 30 s | 18/18 OK, no drift |
| Load test (`isaac_mono_load_test.py`, 0 / 0.25 / 0.5 kg) | all moves done; worst: ring tipping 9.5 N·m, ring drive 3.5 N·m, arm-base shoulder 5.1 N·m; the strength check of the printed ring parts is in `../CAD/mono_ring/README.md` |
| Stationary table → tote → table | 7/7 OK, **51 s** (product 0.2 mm from target) |
| Table-to-table, 2 products | 6/6 OK, **125 s** (products 1 / 2 mm from target), step-by-step moves: the blended (TOPP-RA) swing tipped product 1 at the tote with this arm and saved only 2 s, so it is off in this task (`--smooth` turns it on) |
| Shelf, 1 product | 6/6 OK, **79 s** (1 mm from target); the grasp spot moved from 0.64 to 0.69 m out (`mono_poses.SHELF`): with the shoulder 161 mm out, the hand can't start its straight-in move closer than ~0.60 m |

The mono tasks use a faster move profile (full allowed speed after a 0.3 s ramp) and move the lift during the swings;
the two-arm tasks use the same profile since 2026-11-11. A move also counts as finished once the joints have stopped:
holding a product, the wrist pitch sags 2–3° and never gets within the normal 2° tolerance, so before this fix every
move with a product waited out an 8 s timeout (33 s of the shelf task). About a third of the time is the lift (0.10 m/s, set to
match the real lift) going 0.6 m down into the tote and back for every product.

**Things learned:**
- Isaac Sim starts the robot in its zero pose: with this arm pointing forward and low, its hand is inside a table
  placed in front of it, and the overlap throws the robot. The tasks place the table only after the arm is up.
- Move into shelves slowly (2.5 s for 80 mm): at normal speed the elbow and wrist servos lag about 8 mm sideways and an
  open fingertip knocks the product into the shelf. Open the jaws 35–40 mm for a 45 mm product.
- Coming back from a table, swing away first and lower afterwards; going to the tote, lowering during the swing is fine.

## ROS 2 (Jazzy, Ubuntu 24.04)

Use a terminal **without conda** (`conda deactivate`): ROS 2 uses the system Python 3.12. Build once:

```
mkdir -p ~/ros2_ws/src && ln -s <path>/mobile_manipulator_description ~/ros2_ws/src/
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
```

Then, in each new terminal:

```
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
ros2 launch mobile_manipulator_description display.launch.py     # RViz + a slider for every joint
python3 ../scripts/ros/ros_joint_check.py                          # automated check (don't run it with the launch file open)
```

`ros_joint_check.py` checks that the joint limits match the table below, that both TCPs sit where `scara_ik.py`
puts them at the zero pose, and that every joint moves the right way (in each arm's own mount frame).
Rebuild the workspace (`colcon build --symlink-install`) whenever URDF files are added or renamed. It prints `0 failures` when everything is right.

The warning `KDL does not support a root link with an inertia` is harmless: `base_link` has a tiny 1 g mass so
that Isaac Sim doesn't give it 1 kg.

## Joints (71: 55 that move and 16 fixed frames)

| Joint | Type | Range | Drive |
|---|---|---|---|
| `wheel_fl/fr/rl/rr_joint` | continuous | – | velocity |
| `wheel_*_roller_0..8_joint` (36) | continuous | – | **passive** (no drive). These make the mecanum wheels slide sideways. |
| `lift` | prismatic, Z | 0 – 0.885 m | position, 300 N (real C-Beam XL: 115 N max; load ~55 N) |
| `left_/right_shoulder_pan` | revolute, Z | ±115° | STS3215, 1.9 N·m |
| `left_/right_elbow_pan` | revolute, Z | ±125° | STS3215, 1.9 N·m |
| `left_/right_wrist_pan` | revolute, Z | ±122° | STS3215, 1.9 N·m |
| `left_/right_wrist_pitch` | revolute, Y | -15° (up) … +115° (down) | STS3215, 1.9 N·m (see the payload note below) |
| `left_/right_wrist_roll` | revolute, X | ±120° (cable loop; was ±170°) | STS3215, 1.9 N·m |
| `left_/right_finger_right` | prismatic, +Y | 0 – 45 mm per finger (0 – 90 mm opening) | 80 N |
| `left_/right_finger_left` | prismatic, -Y | 0 – 45 mm | 80 N. Always command it to the same value as `finger_right`. |

The arm limits are the collision-free ranges measured on the CAD, minus a 5° margin.

**Payload (wrist pitch).** Every joint uses the STS3215, the same servo as the SO-100, so servos can move between the two
arms. Only the wrist pitch lifts against gravity. With the wrist level it needs 0.64 N·m for the hand alone, 1.16 N·m
with 0.25 kg in the gripper and 1.69 N·m with 0.5 kg, against 1.9 N·m available. Plan for items up to about
0.25–0.3 kg; a 1 kg item (2.75 N·m) is more than the servo can hold with the wrist level.

At zero, each arm points along its zero heading (±90°, straight out to its side), the gripper is level, and the fingers are closed.

**Fixed frames you can use:**
- `left_/right_tcp`: between the fingertips, 12 mm in from the tip.
- `left_/right_wrist_camera` and `*_wrist_camera_optical`: the 32 × 32 mm OV camera on each wrist (frame at the default 35° tilt; the real tilt is set by hand, 0–60°).
- `scene_camera` (origin on the tilt axis, after joint `scene_camera_pitch`) and `scene_camera_optical` (the colour lens): the OAK-D Pro on its mast on the carriage. The optical frames follow ROS conventions: z forward, x right, y down.

## Masses (per arm: 2.09 kg in the URDF, a conservative estimate)

| Link | Two-arm prototype (each arm), also the one-arm prototype | Parked ring robot |
|---|---|---|
| `<side>_base` | 382 g | 512 g (ring base, drive servo, board) |
| `<side>_upper_arm` | 389 g | 482 g (with the ring rotor and the collar round it) |
| `<side>_forearm` | 389 g | 389 g |
| `<side>_wrist` | 369 g | 369 g |
| `<side>_tilt` | 251 g | 251 g |
| `<side>_hand` | 201 g | 201 g |
| `<side>_finger_right` | 58 g | 58 g |
| `<side>_finger_left` | 58 g | 58 g |
| **Total** | **2,094 g** | **2,318 g** |

About 1.27 kg of each prototype arm is printed PLA (1,627 cm³), 330 g is the six servos, and the rest is bearings,
rail, camera and fasteners. The same numbers per link are in `arm_link_masses.json`.

How the masses were worked out:
- **Printed parts:** PLA at 0.781 g/cm³ effective, scaling the former 0.80 PETG estimate by the filament density ratio 1.24 / 1.27. This preserves the old effective-fill assumption (about 60 %).
- **Purchased parts:**
  - STS3215 55 g (all six servos per arm)
  - 6808 bearing 25 g
  - MGN9 rail 65 g, MGN9H block 26 g
  - camera 18 g
- **Fasteners:** every screw and insert, in steel or brass.
- **Inertias:** worked out from the actual shapes.
- **Print-plan comparison:** the 0.781 g/cm³ effective density assumes about 60 % fill. The parts are printed with 4 walls and 15 % cubic infill, so the real printed parts will be lighter (probably 10–25 %). Weigh them and set `RHO_PRINT` in `generator/urdf_build.py`; domain randomization covers the gap until then.
- **Base:** the mobile base (19 kg), column, carriage and tote are estimates. Replace them once you weigh the real parts.

## Servo sockets (same as the SO-100)

Every servo is an STS3215 held exactly the way the SO-ARM100 holds it, so a servo moves between the SO-100 and this arm
with its own screws. Measured from the SO-100 leader print files (`../CAD/SCARA_arm/SO100/`):

- The pocket is line-to-line with the servo case: the horn face sits flush, the idler side has 0.1 mm play.
- Case screws are **M2×6 self-tapping** (the SO-100 ones) through a 2.0 mm wall into the servo's case holes:
  Ø2.0 hole, Ø4.0 head counterbore.
- Horn: 4 × M3 on the 9.9 mm square, as on the SO-100.

| Servo | Case holes used (servo frame) | Fit them |
|---|---|---|
| Shoulder, elbow, wrist pan, pitch | horn face (−32.8, ±10.25) + idler face (−29.0, ±10.25), as on the SO-100 arm joints | before the next link goes on: its fork covers them |
| Wrist roll | idler face (−29.0, ±10.25) and (−8.3, ±10.25), through the tilt-fork base | before the tilt fork goes onto the pitch servo |
| Gripper | idler face (−29.0, ±10.25), from behind through the yoke's back wall | any time: turn the roll 90° or 180° so the screwdriver clears the roll servo |

The generator code is `SO100` / `case_screw()` in `generator/joint.py`.

## Printing (Bambu Lab A1, PLA Pro+)

The files in `../CAD/SCARA_arm/print_ready_stl/` are already in the print orientation. Print 2 of each part for the two arms.

- **Start with a fit test:** print `01_base_top` and `02_base_bottom` first. They are small and have the same servo socket
  as the other joints. Check that a servo goes in and the M2 screws line up before you print the long links.
- **Plate:** every part fits the 256 × 256 mm bed. The upper-arm halves are 254 mm long: rotate them 45° on the plate.
- **Settings:** 0.4 mm nozzle, 0.20 mm layers (0.12 mm for `17_pinion_24T_m1`), 4 walls, 5 top / 5 bottom layers,
  15 % cubic infill (like the SO-100). Use the temperatures on your PLA Pro+ spool. Full notes: `../CAD/SCARA_arm/README.md`.
- **Supports:** tree (auto), threshold 30°, *not* "build plate only". A few small ceilings (cable slots) need support
  that starts on the part. Clean the servo-pocket ceilings well: the servo face sits on them.
- **Keep the fit exact:** elephant-foot compensation 0.15 mm (the Bambu default), because the pocket openings are on
  the bed face. Leave X-Y hole and contour compensation at 0, so the holes stay Ø2.0 / Ø4.0 as on the SO-100.
- **Heat-set inserts (M3, M5):** press them in with the iron at about 200 °C for PLA.

## Checks done

- **Structure:** the URDF parses, it forms a single tree from `base_link`, every mesh file exists, and every inertia is positive-definite and physically valid.
- **Independent check:** I rebuilt the robot from the URDF alone, using a separate parser and forward kinematics. The rendered poses match the CAD.
- **Collisions at rest:** at the home pose and in a test pose, no collision bodies overlap except joints that are directly connected. Those are ignored by default.
- **ROS 2 Jazzy** (`ros_joint_check.py`, 2026-11-03): 32/32 checks OK. All 15 limits match, both TCPs are at (0.700, ±0.20, 0.411) m at zero, and every joint moves the right way.

### Isaac Sim 5.1 results, prototype layout (2026-11-06, headless)

- **Joint sweep:** 13/13 OK (shoulder max tracking error 9.1°, every joint ends within 1.8°; lift reaches 699.5 mm).
- **Hold** (30 s per pose): 33/33 OK, drift 0. Wrist pitch sags 1.8° with the gripper level.
- **Grasp** (self-collision on): 150 g and 250 g cubes OK on both arms (slip ≤ 0.1 mm, placed within 1.1 mm).
- **Mecanum base:** 6/6 motions OK (91–96 % of the commanded speed, bounce ≤ 0.4 mm, tilt ≤ 0.07°).
- **ROS 2:** `ros_joint_check.py` 0 failures; `check_urdf` parses the URDF.
- Not run on the prototype yet: USD save / reload (`--save`, `--usd`).

### Isaac Sim 5.1 results with STS3215 on every joint (2026-11-06, headless, on the old v0 layout, deleted 2026-11-09)

- **Joint sweep:** 13/13 OK. Shoulder max tracking error 9.0° (with kp 20 it was 14°: LAGS), end error 0.2°.
- **Hold** (30 s per pose): 33/33 OK, drift 0. Wrist pitch sags 1.8° with the gripper level (was 0.9° on the STS3250).
- **Grasp:** 150 g and 250 g cubes OK (slip 0.1 mm). **1 kg FAILS:** the wrist pitch can't hold it (the cube rose
  54 mm for 200 mm of lift and slipped). This matches the payload note above.
- Base, USD and self-collision runs below are from 2026-11-03 and were not repeated; the servo change does not touch them.

### Isaac Sim 5.1 results (2026-11-03, headless, RTX 5060 Ti, STS3250 on shoulder and pitch)

- **Joint sweep** (`isaac_joint_test.py`): 13/13 OK with the base fixed, with the base free (`--wheels`), and on a
  saved USD (`--usd`). Every arm joint reaches its limits within 0.8°. Worst tracking error during the moves
  is 7.4° (elbow), and every joint returns to 0 within 0.9°. Lift reaches 699.3 of 700 mm. Both jaws reach 45 mm,
  and the left jaw follows the right exactly.
- **Hold** (`--hold`, 30 s per pose): 33/33 OK, on the URDF and on the saved USD. Drift is under 0.01° everywhere.
  The largest steady error is wrist pitch at 0.9° with the gripper level (gravity against kp 40).
- **Mecanum base** (`isaac_base_test.py`, 0.3 m/s and 0.6 rad/s): 6/6 OK. The base reaches 89–97 % of the
  commanded speed, with under 0.02 m/s of unwanted motion, under 0.5 mm of bounce and under 0.1° of tilt.
- **USD** saved with `--save`: one self-contained file (about 47 MB, 821 collision shapes, drives included).
- **Self-collision on** (`--self_collision`): nothing jitters or blows up. Hold 33/33 OK, mecanum 6/6 OK, and the
  closed jaws track while touching (within 0.1 mm). The joint sweep stops the pan joints where the arms meet
  (see above); wrist pitch, wrist roll, jaws and lift are unaffected. A USD saved with it on keeps it.
- **Grasp** (`isaac_grasp_test.py`, default friction 0.5): both arms OK with a 60 mm, 150 g cube, a 40 mm cube and
  a 1 kg cube. Slip in the gripper is 0.2 mm or less, and every cube is put back within 1 mm. The grip force is
  about 58 N per jaw on the 60 mm cube: the jaw drive (2000 N/m) times how far the closed target is beyond the
  cube. The real gripper (STS3215 with a 12 mm pinion driving two racks) gives up to about 79 N per jaw at stall,
  which matches the 80 N cap. With 1 kg the cube rises 189 mm for 200 mm of lift: the arm, mostly the wrist pitch,
  sags under the load; the grip doesn't slip.

## Known simplifications

- **Gripper pinion:** the pinion is shown fixed to the hand. The fingers move on their own prismatic joints, which is how the real rack and pinion behaves.
- **No mimic joint.** Both jaws are separate driven joints, and you send them the same target. A `<mimic>` joint on top of a position drive makes the jaws fight, and in Isaac Sim one of them can fly off. Franka's gripper in Isaac Sim is set up this way for the same reason.
- **Mecanum wheels:** they use 9 passive rollers per wheel, each a chain of 3 spheres. In the test above they drive smoothly. If you ever need to skip wheel physics (for example, navigation-only training), a holonomic base controller acting on `base_link` is fine, as long as the commands and observations use the same `vx, vy, wz` convention as the wheel mixing above.
- **Servo gains:** the values in `../scripts/common/drives.py` pass every test, but they are not measured from the servos.
- **Joint friction:** the URDF `friction` values are meant as N·m (or N), but Isaac Sim reads them as a unitless PhysX friction coefficient. Setting them all to 0 changed the test results very little, so they are left as they are.
- **Frame links** (`*_tcp`, `*_wrist_camera`, `*_wrist_camera_optical`, `scene_camera_optical`, `base_link`) have a tiny 1 g mass. Without an explicit mass, Isaac Sim gives each one 1 kg, which put 3 kg of phantom mass on each hand.
