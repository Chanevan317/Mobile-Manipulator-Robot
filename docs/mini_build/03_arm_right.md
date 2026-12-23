<!-- written by robots/mini/export/make_build_guides.py from 03_arm_left.md: edit that page, not this one -->
# 3b. Right arm

This page is for the **right** arm (the robot's own right: stand behind the robot, facing where it faces). Use the parts
in `CAD/mini/arm/print_ready_stl/right_arm/`: they are mirror images of the left ones. Building the left arm? Go to
[3a. Left arm](03_arm_left.md).

From the shoulder hub (already in the torso, [page 2](02_torso.md)) out to the gripper. Part numbers are the file
numbers in the arm's print folder.

**Order matters:** some screws cannot be reached later. Follow the steps as written.

Have ready per arm: 6 servos with IDs 2–7 (page 1), 4 × 6808 bearings, the M3 inserts, about 60 × M3 × 6 (from the
servo boxes), 9 × M3 × 25, 6 × M3 × 12, 26 × M2 × 6, 4 × M2 × 8, two 30 cm servo cables, the wrist camera.

## Step 1: melt in the inserts

Before anything else, melt the M3 inserts into the parts that have them (37 per arm): shoulder hub flange (6), upper
arm core (6), roll sector (3, its flat face without teeth), forearm, hand palm (5, from the front), each rigid finger
(2 + 2), camera cradle tube ends (2). `CAD/mini/arm/fasteners.csv` lists them all.

## Step 2: roll frame (06)

![](img/a1_roll_frame_right.png)

1. Press the two roll 6808 bearings into the frame's side plates from the inside (lips outside).
2. Run the shoulder pitch servo's cable out of the hub's hollow centre and through the hole in the frame's back plate.
3. Screw the frame onto the hub's flange: 6 × M3 × 6 from outside. Do this **before** the roll servo goes in: one of the
   6 screws is behind it.

## Step 3: roll servo and pinion (07)

![](img/a2_roll_servo_right.png)

1. Screw the 20-tooth roll pinion (`07`) onto the roll servo's (ID **2**) output horn: 4 × M3 × 6.
2. Slide the servo up into the frame's clamp from below, rear end first, output toward the gear side: 4 × M2 × 6.
3. Plug the shoulder pitch cable into it.
4. Plug a cable into the roll servo and push its other end out through the 10 mm hole in the frame's outer strut. This
   hop (roll → elbow) is the tightest of the arm: 200 mm on a 20 cm cable. If it ends up pulled tight, use a 30 cm one.

## Step 4: upper arm (08–10)

![](img/a3_upper_arm_right.png)

1. Press the 2 elbow bearings into the upper arm's plates from the gap (lips outside).
2. Screw the elbow pinion (`08`) onto the elbow servo's (ID **3**) horn **first** (4 × M3 × 6: in the clamp the upper
   arm covers those screws). Then slide the servo into its clamp, rear end first: 4 × M2 × 6.
3. Set the roll sector (`09`, PETG) on the core from above, inserts against the core's flange, and screw it on from the
   other side of the flange: 3 × M3 × 6, heads sunk (2.5 mm hex key along the core).
4. Hold the roll servo at its build position: `servo_setup.py ... build shoulder_roll`. Lift the upper arm up between
   the frame's side plates from below, **arm hanging straight down**: the sector meshes with the pinion and the core lines
   up with the bearings.

## Step 5: roll pins (11, 12)

![](img/a4_roll_pins_right.png)

Push the two roll pins in from outside through the bearings and screw them into the core: 3 × M3 × 12 each. Check with
`watch shoulder_roll`: swinging the arm **in** toward the body must make the number go down.

Cable: from the strut hole down the outer side plate into the clip on its tab, past the end of the outer roll pin, down
the outside of the upper arm and round to the elbow servo. Plug it in.

## Step 6: elbow and forearm (13–17)

![](img/a5_elbow_right.png)

1. Hold the elbow servo at its build position: `build elbow`.
2. Put the 40-tooth elbow gear (`13`) into the gap between the plates, keys lined up, **forearm hanging straight**, its
   1 mm washer (`14`) on the inner side.
3. Push the forearm's hub (`15`) in from the inner side, tip first: the 3 ribs inside the gear and its washer slide
   along the hub's 3 grooves (turn the gear until they line up).
4. Put the 2 mm washer (`16`) and the outer cheek (`17`, clips outside) on: 3 × M3 × 6 into the hub's end and
   3 × M3 × 6 from the cheek into the forearm.
5. Check with `watch elbow`: swinging the forearm **back** must make the number go down.

## Step 7: forearm roll servo

![](img/a6_forearm_roll_right.png)

The forearm roll servo (ID **4**) goes into the forearm's clamp, output down: 4 × M2 × 6 (2 of them need a short L key).
Hold it in the middle (`build forearm_roll`) for the next step.

## Step 8: wrist block (18) and wrist pitch servo

![](img/a7_wrist_block_right.png)

1. Screw the wrist block onto the forearm roll servo's horn first, as in the picture (servo held in the middle = zero
   pose): 4 × M3 × 6 from inside the empty clamp.
2. Slide the wrist pitch servo (ID **5**) into the block's clamp from below.

## Step 9: wrist fork (19) and wrist pan servo

![](img/a8_wrist_fork_right.png)

1. Wrist pan servo (ID **6**) into the fork's clamp.
2. Hold the wrist pitch servo in the middle (`build wrist_pitch`) and hang the fork on its horns, the fork pointing
   straight down: 8 × M3 × 6.

## Step 10: hand (20) and gripper servo

![](img/a9_hand_right.png)

Slide the gripper servo (ID **7**) into the hand's clamp, rear end first, along the palm: 4 × M2 × 6. Don't hang the hand
on the wrist yet: the gripper is easier to build on the bench.

## Step 11: gripper linkage (21–26)

![](img/a10_linkage_right.png)

1. Hold the gripper servo at its build position (`build gripper`).
2. crank_b (`23`) through the palm's round hole onto the servo's horn: 4 × M3 × 6, pointing down and slightly inward.
3. crank_a (`24`) on its pivot, its teeth in crank_b's: both cranks tilted inward by the same small angle (7.6°).
4. The two parallel links (`25`, `26`) on their pivots, then each rigid finger (`21`, `22`) over its crank's and link's
   tips. **Jaws closed.**

## Step 12: front cover and Fin Ray fingertips (27–29)

![](img/a11_cover_right.png)

1. Front cover (`27`): 2 × M3 × 25 into the palm. Then the 3 pivot pins through the cover and the 4 finger pins through
   the fingers: all M3 × 25, snug, then a quarter turn back if a joint binds.
2. Slide each TPU Fin Ray fingertip (`28`, `29`) up onto its finger's tongue: 2 × M3 × 6 from the side, snug.
3. Check with `watch gripper`: closing the jaws must make the number go down. Open and close by hand: no binding.

## Step 13: wrist camera (30)

![](img/a12_camera_right.png)

1. Camera board onto the cradle: lens down, 4 × M2 × 8, the plug at the cradle's open end (away from the cover).
2. Cradle between the cover's two cheeks: 2 × M3 × 6 through the cheeks into the tube's inserts. Tilt it about 7°
   forward and tighten.
3. Hang the hand on the wrist pan servo (held in the middle: `build wrist_pan`): 8 × M3 × 6.

## Step 14: cables

![](img/a13_cables_right.png)

Each servo is chained to the next with a 20 cm cable, and the camera's USB
cable (at least 1 m) runs beside them to the hub in the torso. The routes, hop by hop, are in
[`CAD/mini/arm/README.md`, Cables](../../CAD/mini/arm/README.md#cables). In short:

- Press each cable into its clip (servo cable flat on the bottom, camera cable on top) and put a strip of tape over the clip.
- At every joint leave a loose loop (about 1.5 × the straight span, joint at mid-range).
- Move every joint by hand through its whole range and watch that no loop gets tight or caught in a gear.

The tight hops are shoulder pitch → roll (through the shoulder hub, 192 mm), roll → elbow (200 mm) and forearm roll →
wrist pitch (189 mm). Keep the two 30 cm cables of the buy list for any of them that end up pulled tight.
