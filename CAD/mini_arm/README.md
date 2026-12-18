# Mini arm: print files

The arms of the mini robot (`robots/mini`), ready to print. Two arms: the right arm is the mirror image of the left, so
every part has a `_left` and a `_right` file.

![the left arm](preview_mini_arm.png)

Made by `robots/mini/export_arm.py` from `robots/mini/arm_cad.py`. The sim model (`robots/mini/mini.urdf`) is built from the
same CAD, so the sim and the real arm match. Don't edit the STL files: change `arm_cad.py` and export again.

## Which servo on each joint

All 14 arm joints use the **STS3215 C001 (7.4 V, ~1.9 N m)**: 7 per arm, the 14 you have. The two head servos use the
low-gear **C046 (pan) / C044 (tilt)**; the camera is light. All are 7.4 V.

**Power and bus (user, 2026-12-18):** one Waveshare bus servo board **per arm**, each with its own **Mean Well
GST60A07-P1J** (7.5 V, 6 A, 5.5 x 2.1 mm plug). 7.5 V is the C001's rated voltage, so the servos give the full torque the
numbers here assume. One arm needs up to ~6 A in its worst gravity pose (gripping, every joint at its worst; ~2-3 A
typical), which is why the two arms don't share one 6 A adapter. Each arm is its own bus (its own USB port, IDs 1-7 on
both). The board has 2 headers on the same bus: either works for the arm's chain.
In the torso each board stands on the inside of its side wall, on the SO-101 mounting plate in a dovetail socket (see
`robots/mini/README.md`).

**Payload: up to 100 g in the hand** (for validating the next steps with real actuators).

| Joint | Servo | Drive | Highest load (100 g in the hand, gravity, 3,000-6,000 random poses) | Torque limit to set |
|---|---|---|---|---|
| shoulder pitch | C001 | 2:1 gears (3.8 N m) | 49 % | 65 % (protects the printed teeth) |
| shoulder roll | C001 | **2:1 gears (3.8 N m)** | 41 % (95 % of poses: under 29 %) | 65 % |
| elbow | C001 | 2:1 gears (3.8 N m) | 28 % | 65 % |
| forearm roll | C001 | direct | 24 % | none |
| wrist pitch | C001 | direct | 24 % | none |
| wrist pan | C001 | direct | 13 % | none |
| gripper | C001 | parallel twin claw (geared cranks) | grip force | 50 % (~13-17 N per jaw; protects the printed gear sectors) |
| head pan / tilt | C046 / C044 | direct | small | none |

**Shoulder roll: geared 2:1, range -5..100°** (2026-12-17). Driven directly it needed up to 86 % of the C001's stall with
the arm out sideways and 100 g in the hand, so it was limited to 0..60°. With the gear it needs at most 41 % of 3.8 N m.

**Inward roll:** the parts allow -20° (the gear sector has teeth to -20°, the roll frame's back plate has its outer bottom
corner trimmed for the folded forearm), but the URDF limit is **-5°**: at -5° nothing touches the torso in any pose. To
pick something in the robot's middle, slide the base sideways (6-9 cm) and grab with the fingers straight down.
Why not more: past -5° the forearm meets the torso unless the arm reaches forward (-10° needs the shoulder pitched -15°,
-20° needs -30°), and -20° reaches only a small zone of the centre line (200-250 mm in front of the shoulder, 200-300 mm
below it) with the fingers down. If a task ever needs it, widen `ROLL_LIM_IN` in `arm_cad.py` up to 20 (no reprint) and
keep the arm forward before it turns in. -30° would need the back plate's bottom strip cut (crash safety factor 3.4 -> 1.8).

**How much the arm can carry** (gravity only, worst pose over the whole range, % of 3.8 N m):

| In the hand | Shoulder pitch | Shoulder roll |
|---|---|---|
| 0 g | 38 % | 31 % |
| 100 g | 49 % | 41 % |
| 200 g | 61 % | 51 % |
| 300 g | 72 % | 61 % |
| 400 g | 84 % | 71 % |
| 500 g | 95 % | 82 % |

The shoulder pitch is now the limit: at the 65 % torque limit (printed teeth) it holds about **230 g** in every pose.
**Recommended: 100-150 g**, which leaves margin for fast moves. The other joints stay under 41 % up to 400 g.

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
3. **Servo holders.** Every servo slides rear-first into a clamp and is held by 4 x M2 x 6 screws into its case. Fit
   (2026-12-17): the play the SCARA follower arm was print-tested with: **0.32 mm round the case** on each side (the
   leader's 0.2 was too tight on the follower), 0.5 mm on the side that prints as a bridge, and a 0.8 mm lead-in chamfer
   at the mouth. The screws still go 4 mm into the case, with 1.7 mm of plastic under their heads.
4. **Gears and hubs held in place.** Each 40-tooth gear sits on keys on a hollow printed hub (39.9 mm, the SCARA arm's
   fit) that turns in two 6808 bearings. The stack (collar, bearing, gear, bearing, ring or cheek) is clamped by
   3 x M3 x 6 into heat-set inserts in the hub end. Each bearing seat has a 1 mm lip, so the bearings can't walk out.
5. **Stiffer upper arm** (v16 fork; the geared roll in item 7 replaced the fork with a core on 2 bearings). The first FEA showed the upper arm bending 1.5 mm under normal loads (it hung on one 8 mm
   prong). Now the output prong is 19 mm thick and a second web ties both prongs into a box: 0.7 mm.
6. The forearm roll joint moved 4 mm up (no change to the arm's motion: it turns about its own axis), to make room for
   the wrist block's horn screws.
7. **Geared shoulder roll** (2026-12-17, the v17 design brought back). The roll servo sits 45 mm above the roll axis in
   a shoulder frame; its 20 T pinion drives a 40 T gear sector printed on the upper arm. The upper arm turns on 2 x 6808
   in the frame's side plates, on two printed pins. Because of it:
   - the shoulder is two printed parts: the pitch hub (in the torso bearings) and the roll frame, joined by 6 x M3;
   - the roll axis is 7 mm further out (the gear sector stays clear of the torso side when it swings in), so the arms
     are 14 mm further apart;
   - the elbow folds to -110° (was -115°): further, the forearm would touch the frame's bearing plate;
   - the moving arm is about 150 g heavier (~900 g from the shoulder hub on: 2 bearings, the frame, the pins).
8. **Gripper: parallel twin claw** (2026-12-17; was a rack-and-pinion gripper on an MGN9 rail, and you have one rail for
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
  onto a tongue under its rigid finger and is held by 2 x M3 x 6 into inserts in the tongue, heads sunk in the TPU
  (swap the fingers if they wear). Tighten them only snug: there is TPU under the heads.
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
  cover. Each tube end has an M3 heat-set insert; one M3 x 6 per side goes through the cheek into it (head sunk 2.7 mm).
  Loosen both screws, set the angle, tighten: the cheeks clamp the tube ends and friction holds it.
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
| 6808-2RS bearing 40 x 52 x 7 | 6 | 2 shoulder pitch (in the torso block), 2 shoulder roll, 2 elbow | you have 16 (12 used) |
| M3 heat-set inserts (your kit, 5.0 mm OD) | 37 | hub ends, hub flange (6), upper arm core (6), roll sector (3), forearm, gripper palm (5) and fingers (8), camera tube ends (2) | have |
| M3 x 6 (the screws in the servo boxes) | 60 | horns, pinions, gripper crank, hub rings, roll frame, cheek, roll sector (3), Fin Ray fingers (4), camera tilt lock (2) | have (servo boxes): count them, 120 for both arms |
| M3 x 25 socket head (DIN 912) | 9 | gripper pins (7) + front cover (2): they are the pivot axles, so they must be long | buy |
| M3 x 12 socket head | 6 | roll pins into the upper arm: the screw passes the 7 mm bearing, so 6 mm can't reach | buy |
| M2 x 8 self-tapping | 4 | wrist camera board | buy (or the camera's own screws) |
| HD USB Camera, 32 x 32 board | 1 | wrist | have |
| TPU 95A filament | ~20 g | 2 Fin Ray fingers | buy if you have none |
| M2 x 6 self-tapping (SO-100 case screws) | 26 | servo clamps | buy |
| 3-pin servo cable, 30 cm | 2 | the two hops through the hollow hubs (shoulder, elbow) need ~21 cm | buy |
| rubber pad, 12 x 16 x 1.5 mm | 2 | finger pads | buy |

`fasteners.csv` has the full list with the place of every screw.

## Print

**Material (2026-12-17): gears in PETG, everything else in PLA+, Fin Ray tips in TPU 95A.**

- **PETG, 100 % infill:** every gear and pinion, all in `gears/` (~78 cm3, **~100 g per arm**, ~200 g for
  both). PETG teeth bend where PLA teeth snap (crash, stall), and it stays firm next to a warm servo (PLA softens from
  ~55 °C, PETG ~70 °C).
- **PLA+, 4 walls, 15 % infill:** all other parts (~480 cm3 solid, **~500 g per arm** with supports). PLA+ is stronger and
  stiffer than PETG, and the clamp, bearing-seat and hub fits come from your PLA+ follower and leader prints. Keep the
  robot out of hot places (car, sun): PLA creeps under load when warm.
- **TPU 95A:** 24, 25 (~14 g per arm).

The FEA used PETG values (30 MPa along the layers, 15 MPa across), so the PLA+ parts have more margin than it shows.

Files are numbered 01..30 in build order, from the shoulder out (`<NN>_<part>_<left|right>.stl`): print them in that
order and build the arm as the parts come off the printer. The numbers run across the folders (01-05 shoulder, 06-07 roll
frame, 08-12 upper arm, 13-17 elbow + forearm, 18 wrist block, 19 wrist fork, 20-29 hand + gripper, 30 camera cradle).
`print_ready_stl/` has one folder per arm, `left_arm/` and `right_arm/` (the right arm's parts are mirrored, not copies).
In each, the files are sorted by kind: `links/` (the arm's links, gripper parts, Fin Ray fingers in TPU), `gears/`
(every PETG part: gears, pinions, roll sector, gripper cranks, gear washers; print them in one PETG batch) and `camera/`
(the camera cradle). They are already turned for printing (the layer direction chosen for strength, the flattest
face on the bed). `robots/mini/check_print.py` lists the support each part needs: the gears, pinions, cranks, cheek and
small parts need none (the 40 T gears' collar on one side is a separate washer, 03 and 14, so the teeth lie on the bed);
the shoulder frame, upper arm and hand need the most, under the servo clamps and bearing seats. No support is trapped
where pliers can't reach it. Every part fits the A1 (largest:
the upper arm, 144 x 73 x 70 mm).

| # | Folder | Part | Size (mm) | cm3 | Notes |
|---|---|---|---|---|---|
| 01 | gears | pinion_shoulder | 33 x 33 x 14 | 6.8 | shoulder: **PETG**, 20 T m1.5, 100 % infill |
| 02 | gears | gear40_shoulder | 63 x 63 x 15 | 19.2 | shoulder: **PETG**, 40 T m1.5, 100 % infill |
| 03 | gears | gear_washer_shoulder | 44 x 44 x 1 | ~1 | shoulder: **PETG**, keyed 1 mm washer between the shoulder 40 T gear and the inner bearing |
| 04 | links | shoulder_hub | 52 x 52 x 37 | 29.4 | shoulder: pitch hub + flange (6 inserts) |
| 05 | links | hub_ring_shoulder | 44 x 44 x 3 | 2.8 | shoulder:  |
| 06 | links | shoulder_frame | 114 x 67 x 86 | 100.9 | roll frame: roll bearings + roll servo clamp, cable hole + clip |
| 07 | gears | pinion_roll | 33 x 33 x 14 | 6.8 | roll frame: **PETG**, 20 T m1.5, 100 % infill |
| 08 | gears | pinion_elbow | 33 x 33 x 14 | 6.8 | upper arm: **PETG**, 100 % infill |
| 09 | gears | roll_sector | 44 x 48 x 15 | 8.4 | upper arm: **PETG**, 100 % infill: 40 T roll sector, 3 inserts; 3 x M3 x 6 from the upper arm's flange |
| 10 | links | upper_arm | 144 x 73 x 70 | 92.1 | upper arm: roll core + sector flange (3 sunk screw holes), elbow servo clamp, 2 elbow bearing plates |
| 11 | links | roll_pin_a | 44 x 44 x 10 | 6.9 | upper arm: 100 % infill |
| 12 | links | roll_pin_b | 44 x 44 x 10 | 6.9 | upper arm: 100 % infill |
| 13 | gears | gear40_elbow | 63 x 63 x 16 | 19.4 | elbow + forearm: **PETG**, 100 % infill |
| 14 | gears | gear_washer_elbow | 44 x 44 x 1 | ~1 | elbow + forearm: **PETG**, keyed 1 mm washer between the elbow 40 T gear and the inner bearing |
| 15 | links | forearm | 107 x 62 x 40 | 59.0 | elbow + forearm: hub + inner cheek + roll servo clamp |
| 16 | links | elbow_washer | 44 x 44 x 2 | 1.8 | elbow + forearm: 2 mm washer under the outer cheek |
| 17 | links | forearm_cheek | 106 x 62 x 13 | 25.9 | elbow + forearm: outer cheek, outer face up (2 cable clips) |
| 18 | links | wrist_block | 28 x 29 x 43 | 12.9 | wrist block: on the roll horn, holds the wrist pitch servo, cable clip |
| 19 | links | wrist_fork | 90 x 67 x 36 | 31.0 | wrist fork: holds the wrist pan servo, cable clip |
| 20 | links | hand | 90 x 86 x 85 | 58.6 | hand + gripper: fork on the wrist-pan servo + gripper servo clamp + palm with 5 inserts, cable clip |
| 21 | links | finger_a | 28 x 30 x 24 | 10.8 | hand + gripper: rigid finger: 2 pin inserts + tongue with 2 inserts |
| 22 | links | finger_b | 28 x 30 x 24 | 10.8 | hand + gripper: rigid finger |
| 23 | gears | crank_b | 52 x 25 x 16 | 6.4 | hand + gripper: **PETG**, gear sector + crank on the servo horn, 100 % infill |
| 24 | gears | crank_a | 52 x 21 x 7 | 4.4 | hand + gripper: **PETG**, gear sector + crank, 100 % infill |
| 25 | links | rocker_a | 48 x 12 x 6 | 3.2 | hand + gripper: parallel link (same shape as rocker_b) |
| 26 | links | rocker_b | 48 x 12 x 6 | 3.2 | hand + gripper: parallel link |
| 27 | links | front_cover | 49 x 70 x 53 | 18.0 | hand + gripper: holds the 3 pivot pins at the front + the 2 cheeks of the camera tilt |
| 28 | links | finray_a | 52 x 18 x 22 | 7.0 | hand + gripper: **TPU 95A**, bright colour, no supports (profile flat on the bed) |
| 29 | links | finray_b | 52 x 18 x 22 | 7.0 | hand + gripper: **TPU 95A** |
| 30 | camera | camera_cradle | 24 x 37 x 41 | 8.4 | wrist camera: holds the camera board; pivot tube with an insert in each end |

About 575 cm3 per arm (solid): ~100 g PETG + ~500 g PLA+ + ~14 g TPU at these settings, with supports. `print_list.csv` has the same list.

**Before the real prints:** print the roll frame (06) as a fit test: servo clamp, 2 x 6808 seats, cable hole and clip (the clamp and seat fits are
the leader's and the follower's, but on a new printer profile they can still be tight).

## Assembly (each arm)

Order matters: some screws can't be reached later.

1. **Shoulder, parts 01-05 (in the torso block, before the block goes into the torso):**
   1. Press the two 6808 bearings into the block's ribs from the gap between them (each seat has its lip on the
      outside).
   2. Slide the shoulder-pitch servo into its sleeve from the inside (sockets toward the robot's middle), 2 x M2 x 6
      through the lip into the output face. Screw the 20 T pinion onto the output horn (4 x M3 x 6).
   3. Drop the 40 T gear into the gap, keys lined up, with its 1 mm washer (03) on the inner-bearing side. Push the shoulder hub in from outside through the outer bearing,
      the gear and the inner bearing. Mesh: the teeth line up when the arm hangs straight down.
   4. Screw the hub ring onto the hub end from inside (3 x M3 x 6 into the inserts).
2. **Roll frame, parts 06-07:**
   1. Press the two roll 6808 bearings into the frame's side plates from the inside (lips outside).
   2. Run the pitch servo's cable out of the hub bore through the hole in the frame's back plate, then screw the frame
      onto the hub flange (6 x M3 x 6 from outside). Do this BEFORE the roll servo goes in: one of the 6 screws is
      behind it.
   3. Screw the 20 T pinion onto the roll servo's output horn (4 x M3 x 6), then slide the servo up into the frame's
      clamp from below (rear end first, output toward the gear side), 4 x M2 x 6. Plug the pitch cable into it.
   4. Plug the roll → elbow cable into the roll servo and push its other end out through the 10 mm hole in the outer
      side strut (+x side).
3. **Upper arm, parts 08-12:**
   1. Press the 2 elbow bearings into the plates from the gap (lips outside). Screw the 20 T pinion onto the elbow
      servo's output horn FIRST (4 x M3 x 6: in the clamp the upper arm covers those screws), then slide the servo into
      its clamp (rear end first), 4 x M2 x 6.
   2. Melt the 3 inserts into the roll sector's flat face (the face without teeth). Set the PETG sector on the core from
      above (it covers less than half the core, so it drops on), inserts against the core flange, and screw it on from
      the other side of the flange: 3 x M3 x 6, heads sunk in the flange (2.5 mm hex key along the core).
   3. With the roll servo at its zero position (table below), lift the upper arm up between the frame's side plates
      from below: the gear sector meshes with the pinion, the core lines up with the bearings.
   4. Push the two roll pins in from outside through the bearings and screw them into the core (3 x M3 x 12 each).
   5. Cable: down the outer side plate into the clip on its tab, past the end of the +x roll pin (on the roll axis), down
      the outside of the upper arm and round to the elbow servo.
4. **Elbow, parts 13-17:** put the 40 T gear into the gap between the plates (keys lined up, forearm hanging straight), its 1 mm
   washer (14) on the inner side. Push the
   forearm's hub in from the inner side. Put the 2 mm washer and the outer cheek on (clips outside) and screw them to the
   hub end (3 x M3 x 6) and the cheek to the forearm (3 x M3 x 6).
5. **Forearm roll** (no printed parts): forearm-roll servo into the forearm's clamp (output down), 4 x M2 x 6.
6. **Wrist block, part 18:** screw it onto the forearm-roll output horn first (4 x M3 x 6, from inside the empty clamp), then
   slide the wrist-pitch servo into its clamp from below.
7. **Wrist fork, part 19:** wrist-pan servo into the fork's clamp, then hang the fork on the wrist-pitch servo's horns (8 x M3 x 6).
8. **Hand + gripper, parts 20-29 (camera cradle: 30)** (jaws closed = servo at the gripper's zero position, see below):
   1. Melt the 5 inserts into the palm (3 pivots, 2 cover; from the front) and 2 into each finger (from inside the
      slots). Slide the gripper servo into its clamp (rear end first, along the palm), 4 x M2 x 6.
   2. crank_b through the palm's round hole onto the servo's output horn (4 x M3 x 6), pointing down and slightly in.
   3. crank_a on its pivot with its teeth in crank_b's (both cranks tilted in by the same angle, 7.6°); the two parallel
      links on their pivots; each finger over its crank's and link's tips.
   4. Front cover on (2 x M3 x 25 into the palm), then the 3 pivot pins through the cover and the 4 finger pins through
      the fingers (all M3 x 25, snug, then a quarter turn back if a joint binds).
   5. Slide each Fin Ray finger up onto its finger's tongue, 2 x M3 x 6 from the side (snug).
   6. Melt an insert into each end of the cradle's tube, camera onto the cradle (lens down, 4 x M2 x 8, plug at the
      free end, away from the cover), cradle between the cover's cheeks, 2 x M3 x 6 through the cheeks; set +7° and tighten.
   7. Hang the hand on the wrist-pan servo (8 x M3 x 6).

**Where each servo sits when you mesh the gears or screw on the fork.** The STS3215 measures one turn (0..4095 =
360°). Before fitting a gear or a fork, turn the servo (with the bus tool) so that the arm's zero pose (hanging straight
down, jaws closed) lands at these servo positions:

| Joint | Joint range | Servo turns | Servo position at the zero pose |
|---|---|---|---|
| shoulder pitch (2:1) | -145° .. 25° | 340° | 60° (position 683) from the servo's end on the side 'arm back' turns it: arm back then uses 50°, arm up 290°, 10° spare at each end |
| shoulder roll (2:1) | -20° .. 100° | 240° | 100° (position 1138) from the servo's end on the side 'arm in' would turn it (60° spare at each end) |
| elbow (2:1) | -110° .. 0° | 220° | 70° (position 796) from the servo's end on the side 'forearm back' would turn it (70° spare at each end) |
| gripper | 0 (closed) .. 48° (open) | 48° | closed jaws 24° (273 steps) to one side of the middle (2048), so the stroke is centred |
| every direct joint | as in the URDF | = joint | the middle (2048) |

The geared joints turn the servo 2 x the joint angle, in the opposite direction: the control code has to use
joint = -(servo - zero) / 2 for them (LeRobot's SO-101 code assumes 1:1).

The shoulder range was 180° (-150..30) in the sim model; with the 2:1 gear that needed the whole servo turn with no
margin, so it is now 170°. A wider range would need the servo's multi-turn mode (not tested; the mono ring's bench test
was for that).

## Cables

Each arm's servos are on that arm's own bus, chained with the **stock 20 cm cables** (one per hop, the user's own). The wrist camera's
USB cable (~3 mm) runs beside them from the hand to the USB hub in the torso. The routes are in
`robots/mini/cables.py`; it measures every cable over the full range of the joint it crosses.

![cable routes](preview_cables.png)

**How a cable crosses a joint** (the trick that keeps every hop inside 20 cm):

- **Shoulder pitch:** through the hollow shoulder hub, on the axis (the cable only twists).
- **Elbow:** over the open end of the elbow hub on the outer cheek, on the axis, to a clip just under it.
- **Shoulder roll:** out of the roll servo's gap through a hole in the frame's outer strut, down the side plate to a
  clip, then past the end of the roll pin, on the roll axis (no loop needed), and down the outside of the upper arm.
- **Wrist joints (wrist pitch, wrist pan):** the plugs sit in the 8 mm gap between the
  servo's socket face and the fork prong. The cable leaves the gap on the side the fork never sweeps, and a short loop
  goes to a clip near the axis.
- **Forearm roll (±120°):** a loop round the roll servo, from a clip low on the outer cheek to a clip on the wrist block.
  This is the longest loop.

| Hop | Crosses | Route | Longest run (+8 % for bends) | Cable |
|---|---|---|---|---|
| shoulder pitch → shoulder roll | shoulder pitch | up inside the torso, through the shoulder hub, out of the frame's back plate, up to the roll servo's sockets | 192 mm | 20 cm (tight) |
| shoulder roll → elbow | shoulder roll | through the hole in the frame's outer strut, down the side plate to its clip, past the roll pin's end (on the axis), down the outside of the upper arm round to the elbow servo | 200 mm | 20 cm (**tightest, no spare**: keep a 25-30 cm cable at hand) |
| elbow → forearm roll | elbow | down over the elbow axis to the clip under it, down the outer cheek, round its front edge into the gap over the roll servo | 170 mm | 20 cm |
| forearm roll → wrist pitch | forearm roll | out of the gap, round the cheek, clip low on the cheek, loop round the roll servo to the wrist block's clip, into the pitch servo's gap from above | 189 mm | 20 cm (tight) |
| wrist pitch → wrist pan | wrist pitch | out of the top of the gap, over the prong's face to the clip just under the axis, down the prong into the pan servo's gap | 145 mm | 20 cm |
| wrist pan → gripper | wrist pan | down the gap and under the pan servo, loop to the palm clip, over the palm to the gripper servo at the back of the hand | 178 mm | 20 cm |
| wrist camera → torso USB hub | all six | out of the cradle's free end, over the pivot tube beside the hand's prong, under the pan servo, then with the servo cables (through each socket gap beside the plugs, the strut hole, the shoulder hub) | 976 mm | **at least 1 m** |

**Clips** (6 per arm, printed with the parts, the SO-100 cable holder): a U 6 mm wide and 5.8 mm deep, with two lips at the top
that leave a 3.4 mm opening. Press the servo cable in (flat, on the bottom), then the camera cable on top, and put a strip
of tape over the flat top. Each clip faces up on the print bed (or holds the cable along the print's up direction), so no
supports are needed:

| Clip | On | Holds |
|---|---|---|
| roll_side | roll frame, tab on the outer side plate, above the roll pin | roll → elbow, camera |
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
the camera cable), the curled-up poses where the arm already touches itself (elbow -110° with the wrist at -100°), and
the camera cable's route inside the torso.

## Checks (all without the simulator)

Run from `robots/mini` with the `env_isaaclab` conda env.

| Script | What | Result (2026-12-17) |
|---|---|---|
| `check_arm.py` | every part against every other part at the zero pose; every joint over its whole range (gears turning with it, the gripper over its stroke with its gear sectors meshing); 96 shoulder / roll / elbow and 400 wrist joint combinations | no contacts at the zero pose or in any single-joint sweep; shoulder / roll / elbow combinations 0 / 120. Wrist combinations 12 / 400, all with the elbow fully bent (-110°) and the wrist pitched -100°: the hand curls back into the torso. The planner has to avoid that, it is not a design fault |
| `fea_arm.py` | voxel FEA of the 6 load-carrying parts: 1.3 g + 3 m/s2 braking with 300 g in the hand, a 50 N crash on the stretched hand, the elbow stalling | lowest safety factor in the print orientation: normal loads 6.9 or more; 50 N crash: shoulder (hub + roll frame) 3.4, upper arm 3.4, forearm 2.6 (rechecked 2026-12-18: the 4.6 was from an older forearm), wrist block 5.4, wrist fork 3.2 (rechecked 2026-12-18), hand 2.6 (the twin-claw palm; long Fin Ray fingers = longer lever) |
| `isaac_test_mini.py` (Isaac Sim, base fixed) | every joint swept alone to both limits and back; 4 poses held 30 s under gravity (arms hanging, stretched forward at the lift top, out to the side at roll 90°, folded) | 2026-12-17: sweep 17 / 17 OK (reached within 0.9° of every limit, tracking error up to 7°, back within 0.06°); hold 60 / 60 OK, worst error 1.2° (shoulder pitch, arm stretched forward), no drift. Without payload |
| `fea_shoulder_block.py` | the torso's shoulder block (with the turned-over servo), loaded by the ~900 g geared arm | crash: SF 2.5 (99 % of the part, weakest layer direction) in the webs, single-voxel peaks 1.6 (2026-12-18: torso 82 mm lower on the carriage, 2 x M5 per block from behind into inserts, held only round the bolts; was 2.9 / 1.6); normal loads and the shoulder stall SF 17 or more |
| `torque_scan.py mini.urdf 0.1` | gravity torque of every joint over 20,000 random poses, 100 g in the hand | see the servo table |
| `check_inserts.py` | every heat-set insert hole (37 per arm): plastic round it (1.2 mm wall) along its whole length, and no later union filling it | 2026-12-18: 0 problems (one roll-pin insert hole in the upper arm was partly filled by the spine: fixed); 5 walls between 0.8 and 1.2 mm, fine |
| `check_print.py` | support each part needs in its print orientation (overhangs over 45°, small spots and short bridges left out), whether it stands on the bed or on the part, and whether pliers can reach it | 2026-12-18: no trapped support in any part. The 40 T gears printed with support under the whole toothed ring (their collar on both faces): one collar is now a separate washer (29 / 30), so they print with none |
| `check_access.py` | every screw (97 per arm) at its step of the build guide: a straight 2.5 mm key / driver from its head, else a ball-end key up to 25° | 2026-12-18: 95 OK, 2 (forearm-roll clamp) need a short L key, 0 blocked. Found and fixed: 7 head holes stopped 1.5..3.8 mm short of the outside (2 roll-servo + 2 elbow-servo clamp screws, 4 wrist-block horn screws -> drill-free now), and 5 screws only reachable in a new order (roll frame onto the hub before the roll servo; elbow pinion on the servo before it goes in: steps 2 and 3) |
| `check_quick.py` | the whole robot (old sweep without turning gears: the gear-tooth overlaps it lists are expected) | arm against torso clear |

## Open questions (for the user)

1. **Material** (you said later): the FEA numbers are for PETG.
