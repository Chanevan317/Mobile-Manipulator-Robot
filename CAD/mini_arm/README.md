# Mini arm: print files

The arms of the mini robot (`robots/mini`), ready to print. Two arms: the right arm is the mirror image of the left, so
every part has a `_left` and a `_right` file.

![the left arm](preview_mini_arm.png)

Made by `robots/mini/export_arm.py` from `robots/mini/arm_cad.py`. The sim model (`robots/mini/mini.urdf`) is built from the
same CAD, so the sim and the real arm match. Don't edit the STL files: change `arm_cad.py` and export again.

## Which servo on each joint

All 14 arm joints use the **STS3215 C001 (7.4 V, ~1.9 N m)**: 7 per arm, the 14 you have. The two head servos use the
low-gear **C046 (pan) / C044 (tilt)**; the camera is light. All are 7.4 V, so they share one bus and one 7.4 V supply.

**Payload: up to 100 g in the hand** (for validating the next steps with real actuators).

| Joint | Servo | Drive | Highest load (100 g in the hand, gravity, 20,000 poses) | Torque limit to set |
|---|---|---|---|---|
| shoulder pitch | C001 | 2:1 gears (3.8 N m) | 48 % | 65 % (protects the printed teeth) |
| shoulder roll | C001 | direct | 70 % (95 % of poses: under 43 %) | none |
| elbow | C001 | 2:1 gears (3.8 N m) | 26 % | 65 % |
| forearm roll | C001 | direct | 23 % | none |
| wrist pitch | C001 | direct | 23 % | none |
| wrist pan | C001 | direct | 13 % | none |
| gripper | C001 | parallel twin claw (geared cranks) | grip force | 50 % (~13-17 N per jaw; protects the printed gear sectors) |
| head pan / tilt | C046 / C044 | direct | small | none |

**Shoulder roll range: 0..60° in the URDF** (the printed parts allow 0..100°). The roll is the weakest joint: with the arm
lifted straight out sideways and 100 g in the hand it would need 86 % of the C001's stall; within 60° it needs at most
70 %. If a task needs more, widen the limit in `build_mini.py`, but don't hold the arm out sideways for long (the servo
gets hot and its overload protection cuts the torque). For more payload later, the roll would need a 2:1 gear like the
pitch and elbow (designed and checked on 2026-12-17 as v17, then dropped as too bulky for now; it is in the git history,
commit 80a7882).

The C044 / C046 are weaker (~1.0 / ~0.8 N m, estimated from their gear ratios), so they stay off the arm. **Spare:** if a
C001 breaks, the wrist pan (13 %) can run on a C044 for a while.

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
7. **Gripper: parallel twin claw** (2026-12-17; was a rack-and-pinion gripper on an MGN9 rail, and you have one rail for
   two arms). See the picture `preview_gripper.png` and the next section.

## The gripper: parallel twin claw

![gripper](preview_gripper.png)

Both jaws move, and their faces stay parallel, the same principle as the Robotiq 2F and OnRobot RG grippers used on
company robots. Its look follows the grippers on state-of-the-art research robots: the linkage sits straight above the
fingers and is centred on the wrist (like the Robotiq 2F-85 on the DROID / Franka robots), and the fingertips are long,
slim **Fin Ray** fingers in a bright colour (like the UMI gripper used for diffusion-policy / ACT work). The wrist camera
sees them clearly, and they bend round the object, so a grasp a few millimetres off still holds.

- **Each finger is a parallelogram:** a crank (black) and a parallel link (grey) of the same length (36 mm), pivoted 16 mm
  apart on the palm, both pinned to the finger (yellow). The finger moves on an arc but never tilts, so the jaw faces
  stay parallel at every opening.
- **The two cranks are geared together:** each has a 26-tooth (module 1) gear sector, meshing in the middle. The servo
  turns one crank (crank_b, screwed to its horn); the other turns the same amount the other way, so the jaws always meet
  on the centre line (the servo sits 13 mm off centre for that).
- **Fin Ray fingers:** printed in TPU (95A), in a colour that stands out from the products (blue in the picture). A wedge
  with thin walls and cross ribs: when the contact face is pressed, the ribs make it curl round the object. Each slides
  onto a tongue under its rigid finger and is held by 2 x M3 x 12 into inserts in the tongue (swap them if they wear).
- **Why this one:** no bought parts (no rail, no carriages); one gear mesh and pins only (little friction, little play);
  every pin is held on both sides (palm + front cover, and both plates of each finger), so the gripper takes knocks; the
  servo drives the crank directly (no extra gear stage).
- **Numbers:** opening 2 .. 58 mm (28 mm per jaw, as before), the servo turns 48° for the whole stroke. Grip force at
  the C001's full torque: 27 N per jaw closed, 35 N open; at the 50 % torque limit about 13-17 N (100 g needs about
  2 N). The fingertips rise 8 mm while opening (the arc). Hand 70 mm wide closed (the old one was 120), 119 mm fully open.
  The fingertips are 40 mm further from the wrist than the old jaws (tool point 146 mm below the wrist-pan axis).
- **Pins:** every pivot is an M3 x 25 socket head with its head on the front, through the parts into a heat-set insert.
  The parts turn on the screw (bore 3.4 mm); a drop of grease on each pin. DIN 912 M3 x 25 screws have a plain shank
  near the head, where the parallel links sit.

## Wrist camera

![wrist camera view](preview_wrist_view.png)

The "HD USB Camera" (32 x 32 mm board, normal lens ~87° wide, the one calibrated with `train_pipeline/follower/calib_camera.py`)
sits above the fingers, looking straight down along them, like the UMI and DROID wrist cameras:

- **Where:** on a tilting cradle in front of the gripper's front cover, board 40 mm in front of the fingers' plane,
  image width across the jaws.
- **Tilt lock (the SCARA arm's system):** the cradle has a tube on its back that turns between two cheeks on the front
  cover. An M3 nut is pushed into a slot in each tube end (from behind, flats toward the plate); one M3 x 10 per side goes
  through the cheek into the nut (head sunk 1 mm). Loosen both bolts, set the angle, tighten: the cheeks clamp the tube
  ends and friction holds it.
- **Angle:** **+7° toward the fingers (default, the sim's camera frame)**, adjustable 0 .. +15°. At 0° (straight down)
  the fingertips sit at the bottom edge; at +15° the finger blocks fill the bottom half, and past +15° the cradle hits the
  hand's prong arm. Tilting away from the fingers loses the fingertips (the picture below shows 0 / 7 / 15°). After
  changing the angle on the real robot, set `CAM_TILT` in `robots/mini/arm_cad.py` to match and rebuild, so the sim's
  camera sees the same.
- **Fixing the board:** 4 x M2 x 8 self-tapping screws through the board's corner holes (28 x 28) into the cradle's
  standoffs, turned so the plug is at the cradle's free end (away from the cover), where the cradle is open. The cable
  goes up over the pivot tube beside the hand's prong (see Cables), with a little slack for the tilt.
- **Sim:** URDF frames `<side>_wrist_camera` (x = optical axis) and `<side>_wrist_camera_optical` (ROS: z forward).

## Bought parts (to agree before ordering)

Per arm (x 2 for the robot):

| Part | Qty / arm | Where | Status |
|---|---|---|---|
| STS3215 C001 servo | 7 | every joint (the shoulder pitch one sits in the torso) | you have 14 |
| 6808-2RS bearing 40 x 52 x 7 | 4 | 2 shoulder (in the torso block), 2 elbow | you have 16 |
| M3 heat-set inserts (your kit, 5.0 mm OD) | 22 | hub ends, forearm, gripper palm (5) and fingers (8) | have |
| M3 x 6 socket head | 49 | horns, pinions, gripper crank, hub rings, cheek | buy |
| M3 x 25 socket head (DIN 912) | 9 | gripper pins (7) + front cover (2) | buy |
| M3 x 12 socket head | 4 | Fin Ray fingers onto their tongues | buy |
| M2 x 8 self-tapping | 4 | wrist camera board | buy (or the camera's own screws) |
| M3 x 10 socket head + M3 nut | 2 + 2 | wrist camera tilt lock | buy |
| HD USB Camera, 32 x 32 board | 1 | wrist | have |
| TPU 95A filament | ~20 g | 2 Fin Ray fingers | buy if you have none |
| M2 x 6 self-tapping (SO-100 case screws) | 26 | servo clamps | buy |
| 3-pin servo cable, 30 cm | 2 | the two hops through the hollow hubs (shoulder, elbow) need ~21 cm | buy |
| rubber pad, 12 x 16 x 1.5 mm | 2 | finger pads | buy |

`fasteners.csv` has the full list with the place of every screw.

## Print

Material: not chosen yet. The FEA assumed PETG (30 MPa along the layers, 15 MPa across). Print gears and pinions at
100 % infill. Everything else: 4 walls, 15 % infill (like the other prints), unless you choose otherwise.

The files in `print_ready_stl/` are already turned for printing (the layer direction chosen for strength, the flattest
face on the bed). Most parts need supports under the servo clamps and bearing seats. Every part fits the A1 (largest:
the upper arm, 128 x 60 x 78 mm).

| # | Part | Size (mm) | cm3 | Notes |
|---|---|---|---|---|
| 01 | pinion_shoulder | 33 x 33 x 14 | 6.8 | 20 T m1.5, 100 % infill |
| 02 | shoulder_bracket | 48 x 48 x 80 | 60.5 | hub + flange + roll servo clamp |
| 03 | gear40_shoulder | 63 x 63 x 15 | 19.2 | 40 T m1.5, 100 % infill |
| 04 | hub_ring_shoulder | 44 x 44 x 3 | 2.8 | |
| 05 | upper_arm | 128 x 60 x 78 | 64.5 | fork, elbow servo clamp, 2 bearing plates, cable clip |
| 06 | pinion_elbow | 33 x 33 x 14 | 6.8 | 100 % infill |
| 07 | forearm | 107 x 62 x 40 | 59.0 | hub + inner cheek + roll servo clamp |
| 08 | forearm_cheek | 106 x 62 x 13 | 25.9 | outer cheek, outer face up (2 cable clips) |
| 23 | elbow_washer | 44 x 44 x 2 | 1.8 | 2 mm washer under the outer cheek (was the cheek's collar) |
| 09 | gear40_elbow | 63 x 63 x 16 | 19.4 | 100 % infill |
| 10 | wrist_block | 28 x 29 x 43 | 12.9 | on the roll horn, holds the wrist pitch servo, cable clip |
| 11 | wrist_fork | 90 x 67 x 36 | 31.0 | holds the wrist pan servo, cable clip |
| 12 | hand | 90 x 86 x 85 | 58.6 | fork on the wrist-pan servo + gripper servo clamp + palm with 5 inserts, cable clip |
| 13 | front_cover | 49 x 70 x 53 | 18.0 | holds the 3 pivot pins at the front + the 2 cheeks of the camera tilt |
| 22 | camera_cradle | 24 x 37 x 41 | 8.4 | holds the camera board; pivot tube with 2 nut slots |
| 14 | crank_a | 52 x 21 x 7 | 4.4 | gear sector + crank, 100 % infill |
| 15 | crank_b | 52 x 25 x 16 | 6.4 | gear sector + crank on the servo horn, 100 % infill |
| 16 | rocker_a | 48 x 12 x 6 | 3.2 | parallel link (same shape as rocker_b) |
| 17 | rocker_b | 48 x 12 x 6 | 3.2 | parallel link |
| 18 | finger_a | 28 x 30 x 24 | 10.8 | rigid finger: 2 pin inserts + tongue with 2 inserts |
| 19 | finger_b | 28 x 30 x 24 | 10.8 | rigid finger |
| 20 | finray_a | 52 x 18 x 22 | 7.0 | **TPU 95A**, bright colour, no supports (profile flat on the bed) |
| 21 | finray_b | 52 x 18 x 22 | 7.0 | **TPU 95A** |

About 420 cm3 per arm. `print_list.csv` has the same list.

**Before the real prints:** print the shoulder bracket's clamp and one 6808 seat as a test (the clamp and seat fits are
the leader's and the follower's, but on a new printer profile they can still be tight).

## Assembly (each arm)

Order matters: some screws can't be reached later.

1. **Shoulder (in the torso block, before the block goes into the torso):**
   1. Press the two 6808 bearings into the block's ribs from the gap between them (each seat has its lip on the
      outside).
   2. Slide the shoulder-pitch servo into its sleeve from the inside (sockets toward the robot's middle), 2 x M2 x 6
      through the lip into the output face. Screw the 20 T pinion onto the output horn (4 x M3 x 6).
   3. Drop the 40 T gear into the gap, keys lined up. Push the shoulder bracket's hub in from outside through the outer
      bearing, the gear and the inner bearing. Mesh: the teeth line up when the arm hangs straight down.
   4. Screw the hub ring onto the hub end from inside (3 x M3 x 6 into the inserts).
2. **Shoulder roll:** slide the roll servo into the bracket's clamp from below (rear end first), 4 x M2 x 6. Run its
   cable through the hub (from the torso) before.
3. **Upper arm:**
   1. Press the 2 elbow bearings into the plates from the gap (lips outside). Put the elbow servo into its clamp (rear
      end first), 4 x M2 x 6, then the 20 T pinion on its output horn (4 x M3 x 6).
   2. Hang the upper arm on the roll servo: the thick prong on the output horn, the other on the idler disc (4 + 4 x
      M3 x 6 from outside).
4. **Elbow:** put the 40 T gear into the gap between the plates (keys lined up, forearm hanging straight). Push the
   forearm's hub in from the inner side. Put the 2 mm washer and the outer cheek on (clips outside) and screw them to the
   hub end (3 x M3 x 6) and the cheek to the forearm (3 x M3 x 6).
5. **Forearm roll:** forearm-roll servo into the forearm's clamp (output down), 4 x M2 x 6.
6. **Wrist block:** screw it onto the forearm-roll output horn first (4 x M3 x 6, from inside the empty clamp), then
   slide the wrist-pitch servo into its clamp from below.
7. **Wrist fork:** wrist-pan servo into the fork's clamp, then hang the fork on the wrist-pitch servo's horns (8 x M3 x 6).
8. **Hand + gripper** (jaws closed = servo at the gripper's zero position, see below):
   1. Melt the 5 inserts into the palm (3 pivots, 2 cover; from the front) and 2 into each finger (from inside the
      slots). Slide the gripper servo into its clamp (rear end first, along the palm), 4 x M2 x 6.
   2. crank_b through the palm's round hole onto the servo's output horn (4 x M3 x 6), pointing down and slightly in.
   3. crank_a on its pivot with its teeth in crank_b's (both cranks tilted in by the same angle, 7.6°); the two parallel
      links on their pivots; each finger over its crank's and link's tips.
   4. Front cover on (2 x M3 x 25 into the palm), then the 3 pivot pins through the cover and the 4 finger pins through
      the fingers (all M3 x 25, snug, then a quarter turn back if a joint binds).
   5. Slide each Fin Ray finger up onto its finger's tongue, 2 x M3 x 12 from the side.
   6. Push the 2 M3 nuts into the cradle's tube slots, camera onto the cradle (lens down, 4 x M2 x 8, plug at the
      free end, away from the cover), cradle between the cover's cheeks, 2 x M3 x 10 through the cheeks; set +7° and tighten.
   7. Hang the hand on the wrist-pan servo (8 x M3 x 6).

**Where each servo sits when you mesh the gears or screw on the fork.** The STS3215 measures one turn (0..4095 =
360°). Before fitting a gear or a fork, turn the servo (with the bus tool) so that the arm's zero pose (hanging straight
down, jaws closed) lands at these servo positions:

| Joint | Joint range | Servo turns | Servo position at the zero pose |
|---|---|---|---|
| shoulder pitch (2:1) | -145° .. 25° | 340° | 60° (position 683) from the servo's end on the side 'arm back' turns it: arm back then uses 50°, arm up 290°, 10° spare at each end |
| elbow (2:1) | -115° .. 0° | 230° | 65° (position 740) from the servo's end on the side 'forearm back' would turn it (65° spare at each end) |
| gripper | 0 (closed) .. 48° (open) | 48° | closed jaws 24° (273 steps) to one side of the middle (2048), so the stroke is centred |
| every direct joint | as in the URDF | = joint | the middle (2048) |

The geared joints turn the servo 2 x the joint angle, in the opposite direction: the control code has to use
joint = -(servo - zero) / 2 for them (LeRobot's SO-101 code assumes 1:1).

The shoulder range was 180° (-150..30) in the sim model; with the 2:1 gear that needed the whole servo turn with no
margin, so it is now 170°. A wider range would need the servo's multi-turn mode (not tested; the mono ring's bench test
was for that).

## Cables

All six servos are on one bus, chained with the **stock 20 cm cables** (one per hop, the user's own). The wrist camera's
USB cable (~3 mm) runs beside them from the hand to the USB hub in the torso. The routes are in
`robots/mini/cables.py`; it measures every cable over the full range of the joint it crosses.

![cable routes](preview_cables.png)

**How a cable crosses a joint** (the trick that keeps every hop inside 20 cm):

- **Shoulder pitch:** through the hollow shoulder hub, on the axis (the cable only twists).
- **Elbow:** over the open end of the elbow hub on the outer cheek, on the axis, to a clip just under it.
- **Roll joints and the wrist (shoulder roll, wrist pitch, wrist pan):** the plugs sit in the 8 mm gap between the
  servo's socket face and the fork prong. The cable leaves the gap on the side the fork never sweeps, and a short loop
  goes to a clip near the axis.
- **Forearm roll (±120°):** a loop round the roll servo, from a clip low on the outer cheek to a clip on the wrist block.
  This is the longest loop.

| Hop | Crosses | Route | Longest run (+8 % for bends) | Cable |
|---|---|---|---|---|
| shoulder pitch → shoulder roll | shoulder pitch | up inside the torso, through the shoulder hub, out of the bracket's channel, down into the roll servo's gap | 191 mm | 20 cm (tightest) |
| shoulder roll → elbow | shoulder roll | out of the gap on the +y side, loop to the clip on the upper arm's prong, down the prong to the elbow servo | 138 mm | 20 cm |
| elbow → forearm roll | elbow | down over the elbow axis to the clip under it, down the outer cheek, round its front edge into the gap over the roll servo | 170 mm | 20 cm |
| forearm roll → wrist pitch | forearm roll | out of the gap, round the cheek, clip low on the cheek, loop round the roll servo to the wrist block's clip, into the pitch servo's gap from above | 189 mm | 20 cm (tight) |
| wrist pitch → wrist pan | wrist pitch | out of the top of the gap, over the prong's face to the clip just under the axis, down the prong into the pan servo's gap | 145 mm | 20 cm |
| wrist pan → gripper | wrist pan | down the gap and under the pan servo, loop to the palm clip, over the palm to the gripper servo at the back of the hand | 178 mm | 20 cm |
| wrist camera → torso USB hub | all six | out of the cradle's free end, over the pivot tube beside the hand's prong, under the pan servo, then with the servo cables (through each socket gap beside the plugs, the shoulder hub) | 911 mm | **at least 1 m** |

**Clips** (6 per arm, printed with the parts, the SO-100 cable holder): a U 6 mm wide and 5.8 mm deep, with two lips at the top
that leave a 3.4 mm opening. Press the servo cable in (flat, on the bottom), then the camera cable on top, and put a strip
of tape over the flat top. Each clip faces up on the print bed (or holds the cable along the print's up direction), so no
supports are needed:

| Clip | On | Holds |
|---|---|---|
| upper_arm_prong | upper arm, outer face of the idler prong | roll → elbow, camera |
| elbow_axis | outer cheek, just under the elbow axis | elbow → forearm roll, camera |
| forearm_cheek_low | outer cheek, low | forearm roll → wrist pitch, camera |
| wrist_block | wrist block, outer face | forearm roll → wrist pitch, camera |
| wrist_prong | wrist fork, outer face of the prong, under the axis | wrist pitch → wrist pan, camera |
| hand_palm | hand, top of the palm | wrist pan → gripper |

**Changes for the cables:**
- The outer cheek now prints with its outer face up, so its 2 clips are on top. Its old collar on the bearing is now a
  separate 2 mm washer (`elbow_washer`), and the hub-end screws pass through it.
- The camera board sits in the cradle turned so its plug points away from the hand. The cradle is now open at that end.

**Leave slack in every loop:** with the joint at mid-range, push the cable so the loop is loose (about 1.5 times the
straight span), then tape it. Move each joint through its full range by hand before switching on, and watch that no loop
gets pulled tight or caught in a gear. Not checked: the cables against each other inside the socket gaps (two plugs +
the camera cable), the curled-up poses where the arm already touches itself (elbow -115° with the wrist at -100°), and
the camera cable's route inside the torso.

## Checks (all without the simulator)

Run from `robots/mini` with the `env_isaaclab` conda env.

| Script | What | Result (2026-12-17) |
|---|---|---|
| `check_arm.py` | every part against every other part at the zero pose; every joint over its whole range (gears turning with it, the gripper over its stroke with its gear sectors meshing); 96 shoulder / roll / elbow and 400 wrist joint combinations | no contacts at the zero pose or in any single-joint sweep; shoulder / roll / elbow combinations 0 / 96. Wrist combinations 16 / 400, all with the elbow fully bent (-115°) and the wrist pitched -100°: the hand curls back into the torso. The planner has to avoid that, it is not a design fault |
| `fea_arm.py` | voxel FEA of the 6 load-carrying parts: 1.3 g + 3 m/s2 braking with 300 g in the hand, a 50 N crash on the stretched hand, the elbow stalling | lowest safety factor in the print orientation: normal loads 6.9 (upper arm) to 37; 50 N crash: shoulder bracket 3.8, upper arm 2.2, forearm 4.6, wrist block 5.4, wrist fork 3.7, hand 2.6 (the twin-claw palm; long Fin Ray fingers = longer lever) |
| `fea_shoulder_block.py` | the torso's shoulder block (now with the turned-over servo) | crash SF 2.4 (on its side), normal loads SF > 20 |
| `torque_scan.py mini.urdf 0.1` | gravity torque of every joint over 20,000 random poses, 100 g in the hand | see the servo table |
| `check_quick.py` | the whole robot (old sweep without turning gears: the gear-tooth overlaps it lists are expected) | arm against torso clear |

## Open questions (for the user)

1. **Material** (you said later): the FEA numbers are for PETG.
