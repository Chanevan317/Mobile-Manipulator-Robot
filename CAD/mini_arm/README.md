# Mini arm: print files

The arms of the mini robot (`robots/mini`), ready to print. Two arms: the right arm is the mirror image of the left, so
every part has a `_left` and a `_right` file.

![the left arm](preview_mini_arm.png)

Made by `robots/mini/export_arm.py` from `robots/mini/arm_cad.py`. The sim model (`robots/mini/mini.urdf`) is built from the
same CAD, so the sim and the real arm match. Don't edit the STL files: change `arm_cad.py` and export again.

## Which servo on each joint

All 14 arm joints use the **STS3215 C001 (7.4 V, ~1.9 N m)**: 7 per arm, the 14 you have. The two head servos use the
low-gear **C044 / C046** (the camera is light). Every servo is 7.4 V, so they all share one bus and one 7.4 V supply.

| Joint | Servo | Drive | Highest load (200 g in the hand, gravity, 20,000 poses) | Torque limit to set |
|---|---|---|---|---|
| shoulder pitch | C001 | 2:1 gears (3.8 N m) | 63 % of 3.8 N m | 65 % (protects the printed teeth) |
| shoulder roll | C001 | **2:1 gears (3.8 N m)**, new in v17 | 53 % of 3.8 N m | 65 % |
| elbow | C001 | 2:1 gears (3.8 N m) | 36 % of 3.8 N m | 65 % |
| forearm roll | C001 | direct | 34 % of 1.9 N m | none needed |
| wrist pitch | C001 | direct | 34 % of 1.9 N m | none needed |
| wrist pan | C001 | direct | 19 % of 1.9 N m | none needed |
| gripper | C001 | rack + pinion | grip force | 40 % (~30 N per jaw) |
| head pan | C046 | direct | small | none needed |
| head tilt | C044 | direct | small (tilt axis through the camera) | none needed |

The shoulder roll was the problem: driven directly, it needed up to 107 % of a C001's stall torque with the arm lifted
out sideways. With the 2:1 gear it needs at most 53 % of 3.8 N m. The C044 / C046 are weaker (~1.0 / ~0.8 N m, estimated from
their gear ratios), so they stay off the arm. **Spare:** if a C001 breaks, the wrist pan (19 %) or the gripper can run on a
C044 for a while.

The torque limits protect the printed teeth: at the C001's full torque a 20-tooth pinion sees about 22 MPa at the tooth
root. The joints never need that much, so the limit costs nothing. Set it once per servo (register `Torque_Limit`, or
`max_torque` in LeRobot's Feetech setup).

## How the joints are built (what changed from the sim model v15)

The sim model had real-life problems. They are fixed in this CAD:

1. **Gears on the wrong face.** On the STS3215 the face with the cable sockets is a free-spinning idler; the other face
   is the driven output. v15 had the gear pinions on the socket face, so nothing would have turned. Now the shoulder
   and elbow servos are turned over: the pinion sits on the output.
2. **No room for the plugs.** The forks sat 3.8 mm over the socket face; the plug needs 3.5 mm plus 5 mm for the wire to
   bend. Now every fork uses the leader arm's joint (printed and assembled in November): one prong on the output
   horn, one on the idler disc raised on an 8 mm boss, so the plugs fit underneath.
3. **Servo holders.** Every servo slides rear-first into a clamp (the leader's clamp: 0.2 mm play, 0.5 mm more on the side
   that prints as a bridge, a lead-in chamfer) and is held by 4 x M2 x 6 screws into its case.
4. **Gears and hubs held in place.** Each 40-tooth gear sits on keys on a hollow printed hub (39.9 mm, the SCARA arm's
   fit) that turns in two 6808 bearings. The stack (collar, bearing, gear, bearing, ring or cheek) is clamped by
   3 x M3 x 6 into heat-set inserts in the hub end. Each bearing seat has a 1 mm lip, so the bearings can't walk out.
5. **Stiffer upper arm.** The first FEA showed the upper arm bending 1.5 mm under normal loads (it hung on one 8 mm
   prong). Now the output prong is 19 mm thick and a second web ties both prongs into a box: 0.7 mm.
6. The forearm roll joint moved 4 mm up (no change to the arm's motion: it turns about its own axis), to make room for
   the wrist block's horn screws.
7. **Geared shoulder roll (v17, for the C001 servos).** The roll servo sits 45 mm above the roll axis in a new shoulder
   frame; its 20 T pinion drives a 40 T gear sector printed on the upper arm. The upper arm turns on 2 x 6808 in the
   frame's side plates, on two printed pins. Because of it:
   - the shoulder is two printed parts: the pitch hub (in the torso bearings) and the roll frame, joined by 6 x M3;
   - the roll axis is 7 mm further out (so the gear sector stays 4 mm clear of the torso side when it swings in), so the
     arms are 14 mm further apart;
   - the elbow folds to -110° (was -115°): further, the forearm would touch the frame's bearing plate;
   - the arm is about 120 g heavier (2 bearings, the frame). The shoulder pitch load didn't go up (it's near the axis).
   This replaced the v16 fork on the roll servo's horns (upper arm hung on the servo's own bearing).

## Bought parts (to agree before ordering)

Per arm (x 2 for the robot):

| Part | Qty / arm | Where | Status |
|---|---|---|---|
| STS3215 C001 servo | 7 | every joint (the shoulder pitch one sits in the torso) | you have 14 |
| 6808-2RS bearing 40 x 52 x 7 | 6 | 2 shoulder pitch (torso block), 2 shoulder roll, 2 elbow | you have 16 (12 used) |
| MGN9 rail, 120 mm | 1 | gripper | **to agree** (MGN7 or MGN5 would make the hand narrower: 104 / 90 mm instead of 120) |
| MGN9C carriage (short block, 28.9 mm) | 2 | gripper jaws | **to agree** |
| M3 heat-set inserts (your kit, 5.0 mm OD) | 26 | hub ends, hub flange, upper-arm core, forearm, rail plate | have |
| M3 x 6 socket head | 55 | horns, pinions, hub rings, roll frame, cheek, carriages | buy |
| M3 x 8 socket head | 7 | MGN9 rail | buy |
| M3 x 12 socket head | 6 | roll pins into the upper arm | buy |
| M2 x 6 self-tapping (SO-100 case screws) | 26 | servo clamps | buy |
| 3-pin servo cable, 30 cm | 2 | the two hops through the hollow hubs (shoulder, elbow) need ~21 cm | buy |
| rubber pad, 12 x 16 x 1.5 mm | 2 | finger pads | buy |

`fasteners.csv` has the full list with the place of every screw.

## Print

Material: not chosen yet. The FEA assumed PETG (30 MPa along the layers, 15 MPa across). Print gears and pinions at
100 % infill. Everything else: 4 walls, 15 % infill (like the other prints), unless you choose otherwise.

The files in `print_ready_stl/` are already turned for printing (the layer direction chosen for strength, the flattest
face on the bed). Most parts need supports under the servo clamps and bearing seats. Every part fits the A1 (largest:
the upper arm, 146 x 66 x 70 mm).

| # | Part | Size (mm) | cm3 | Notes |
|---|---|---|---|---|
| 01 | pinion_shoulder | 33 x 33 x 14 | 6.8 | 20 T m1.5, 100 % infill |
| 02 | shoulder_hub | 52 x 52 x 37 | 29.4 | pitch hub + flange (6 inserts) |
| 03 | gear40_shoulder | 63 x 63 x 15 | 19.2 | 40 T m1.5, 100 % infill |
| 04 | hub_ring_shoulder | 44 x 44 x 3 | 2.8 | |
| 05 | shoulder_frame | 114 x 67 x 80 | 100.8 | roll bearings + roll servo clamp |
| 06 | pinion_roll | 33 x 33 x 14 | 6.8 | 20 T m1.5, 100 % infill |
| 07 | roll_pin_a | 44 x 44 x 10 | 6.9 | 100 % infill |
| 08 | roll_pin_b | 44 x 44 x 10 | 6.9 | 100 % infill |
| 09 | upper_arm | 146 x 66 x 70 | 90.3 | roll core + 40 T sector, elbow servo clamp, 2 elbow bearing plates; sector teeth 100 % (modifier) |
| 10 | pinion_elbow | 33 x 33 x 14 | 6.8 | 100 % infill |
| 11 | forearm | 107 x 62 x 40 | 59.0 | hub + inner cheek + roll servo clamp |
| 12 | forearm_cheek | 106 x 62 x 8 | 27.4 | outer cheek |
| 13 | gear40_elbow | 63 x 63 x 16 | 19.4 | 100 % infill |
| 14 | wrist_block | 28 x 29 x 36 | 12.8 | on the roll horn, holds the wrist pitch servo |
| 15 | wrist_fork | 90 x 64 x 36 | 30.8 | holds the wrist pan servo |
| 16 | hand | 120 x 60 x 99 | 66.3 | holds the gripper servo and the rail |
| 17 | pinion_gripper | 26 x 26 x 10 | 2.6 | 24 T m1 (the follower's), 100 % infill |
| 18 | carrier_a | 80 x 73 x 43 | 16.5 | jaw + rack (top) |
| 19 | carrier_b | 49 x 73 x 43 | 12.7 | jaw + rack (bottom) |

About 530 cm3 per arm. `print_list.csv` has the same list.

**Before the real prints:** print a servo clamp and one 6808 seat as a test (the clamp and seat fits are
the leader's and the follower's, but on a new printer profile they can still be tight).

## Assembly (each arm)

Order matters: some screws can't be reached later.

1. **Shoulder pitch (in the torso block, before the block goes into the torso):**
   1. Press the two 6808 bearings into the block's ribs from the gap between them (each seat has its lip on the
      outside).
   2. Slide the shoulder-pitch servo into its sleeve from the inside (sockets toward the robot's middle), 2 x M2 x 6
      through the lip into the output face. Screw the 20 T pinion onto the output horn (4 x M3 x 6).
   3. Drop the 40 T gear into the gap, keys lined up. Push the shoulder hub in from outside through the outer bearing,
      the gear and the inner bearing. Mesh: the teeth line up when the arm hangs straight down.
   4. Screw the hub ring onto the hub end from inside (3 x M3 x 6 into the inserts).
2. **Roll frame:**
   1. Press the two roll 6808 bearings into the frame's side plates from the inside (lips outside).
   2. Screw the 20 T pinion onto the roll servo's output horn (4 x M3 x 6), then slide the servo up into the frame's
      clamp from below (rear end first, output toward the gear side), 4 x M2 x 6. Its cable goes down and out at the
      +x side, then into the roll pin's bore (step 3).
   3. Screw the frame onto the hub flange (6 x M3 x 6 from outside). Run the pitch servo's cable out of the hub bore
      through the hole in the frame's back plate first.
3. **Upper arm:**
   1. Press the 2 elbow bearings into the plates from the gap (lips outside). Put the elbow servo into its clamp (rear
      end first), 4 x M2 x 6, then the 20 T pinion on its output horn (4 x M3 x 6).
   2. With the roll servo at its zero position (table below), lift the upper arm up between the frame's side plates
      from below: the gear sector meshes with the pinion, the core lines up with the bearings.
   3. Push the two roll pins in from outside through the bearings and screw them into the core (3 x M3 x 12 each).
      Before the +x pin: thread the roll servo's cable through it; it comes out of the slot under the core toward the
      elbow servo.
4. **Elbow:** put the 40 T gear into the gap between the plates (keys lined up, forearm hanging straight). Push the
   forearm's hub in from the inner side. Put the outer cheek on and screw it to the hub end (3 x M3 x 6) and to the
   forearm (3 x M3 x 6). Run the elbow cable through the hollow hub first.
5. **Forearm roll:** forearm-roll servo into the forearm's clamp (output down), 4 x M2 x 6.
6. **Wrist block:** screw it onto the forearm-roll output horn first (4 x M3 x 6, from inside the empty clamp), then
   slide the wrist-pitch servo into its clamp from below.
7. **Wrist fork:** wrist-pan servo into the fork's clamp, then hang the fork on the wrist-pitch servo's horns (8 x M3 x 6).
8. **Hand:** rail under the hand (7 x M3 x 8 into inserts), gripper servo into its clamp, 24 T pinion on its output horn,
   carriages on the rail, carriers on the carriages (4 x M3 x 6 each) with the jaws closed and the racks meshed. Then
   hang the hand on the wrist-pan servo (8 x M3 x 6).

**Where each servo sits when you mesh the gears or screw on the fork.** The STS3215 measures one turn (0..4095 =
360°). Before fitting a gear or a fork, turn the servo (with the bus tool) so that the arm's zero pose (hanging straight
down, jaws closed) lands at these servo positions:

| Joint | Joint range | Servo turns | Servo position at the zero pose |
|---|---|---|---|
| shoulder pitch (2:1) | -145° .. 25° | 340° | 60° (position 683) from the servo's end on the side 'arm back' turns it: arm back then uses 50°, arm up 290°, 10° spare at each end |
| shoulder roll (2:1) | 0° .. 100° | 200° | 80° (position 910) from the servo's end on the side 'arm in' would turn it (80° spare at each end) |
| elbow (2:1) | -110° .. 0° | 220° | 70° (position 796) from the servo's end on the side 'forearm back' would turn it (70° spare at each end) |
| every direct joint | as in the URDF | = joint | the middle (2048) |

The geared joints turn the servo 2 x the joint angle, in the opposite direction: the control code has to use
joint = -(servo - zero) / 2 for them (LeRobot's SO-101 code assumes 1:1).

The shoulder range was 180° (-150..30) in the sim model; with the 2:1 gear that needed the whole servo turn with no
margin, so it is now 170°. A wider range would need the servo's multi-turn mode (not tested; the mono ring's bench test
was for that).

## Cables

The servos are chained (one bus). Lengths needed, measured on the CAD with room for the joints to move:

| Hop | Needs | Cable |
|---|---|---|
| shoulder pitch → shoulder roll (through the shoulder hub, up the back plate) | ~21 cm | 30 cm |
| shoulder roll → elbow (through the +x roll pin and the core) | ~18 cm | stock 20 cm (tight: 30 cm if short) |
| elbow → forearm roll (through the elbow hub) | ~20 cm | 30 cm |
| forearm roll → wrist pitch (loop round the roll horn) | ~15 cm | stock 20 cm |
| wrist pitch → wrist pan | ~14 cm | stock 20 cm |
| wrist pan → gripper | ~14 cm | stock 20 cm |

## Checks (all without the simulator)

Run from `robots/mini` with the `env_isaaclab` conda env.

| Script | What | Result (2026-12-17) |
|---|---|---|
| `check_arm.py` | every part against every other part at the zero pose; every joint over its whole range (gears turning with it, jaws opening); 96 shoulder / roll / elbow and 400 wrist joint combinations | no contacts at the zero pose or in any single-joint sweep (roll gear included); shoulder / roll / elbow combinations 0 / 96. Wrist combinations 7 / 400, all with the elbow fully bent (-110°) and the wrist pitched -100°: the hand curls back into the torso. The planner has to avoid that, it is not a design fault |
| `fea_arm.py` | voxel FEA of the 6 load-carrying parts: 1.3 g + 3 m/s2 braking with 300 g in the hand, a 50 N crash on the stretched hand, the elbow stalling | lowest safety factor in the print orientation: normal loads 7.8 or more; 50 N crash: shoulder (hub + roll frame) 3.2, upper arm 3.4, forearm 4.6, wrist block 5.4, wrist fork 3.7, hand 2.9 |
| `fea_shoulder_block.py` | the torso's shoulder block (now with the turned-over servo) | crash SF 2.4 (on its side), normal loads SF > 20 |
| `torque_scan.py mini.urdf 0.2` | gravity torque of every joint over 20,000 random poses, 200 g in the hand | see the servo table |
| `check_quick.py` | the whole robot (old sweep without turning gears: the gear-tooth overlaps it lists are expected) | arm against torso clear |

## Open questions (for the user)

1. **Gripper rail:** MGN9 rail 120 mm + 2 x MGN9C (as drawn), or a smaller rail (MGN7: hand 104 mm wide, MGN5: 90 mm)?
2. **Material** (you said later): the FEA numbers are for PETG.
