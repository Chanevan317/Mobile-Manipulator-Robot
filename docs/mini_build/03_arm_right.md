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
(2 in its back face for the pins + 2 in the tongue), camera cradle tube ends (2). `CAD/mini/arm/fasteners.csv` lists them all.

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

The two roll pins hold the upper arm in the roll frame's two bearings: the arm swings out to the side on them. Each pin
is a ring: a **flange** (44 mm across, 3 mm thick) with a **sleeve** (39.9 mm across, about 7 mm long) and a 27 mm hole in
the middle. **11 goes in at the back** of the arm, **12 at the front**. The 3 screws of each pin pull the pin and the
upper arm's core together, with the bearing's inner ring clamped between them:

![](img/a4_roll_pin_section_right.png)

- The flange presses only on the bearing's **inner ring** (the ring that turns with the arm). It must not touch the
  outer ring: that would brake the joint.
- The core's end presses on the same inner ring from inside. The sleeve stops 0.3 mm short of the core, so the screws
  clamp the ring instead of bottoming out.
- The lip on the outer side of each frame plate stops that bearing's outer ring: the back lip stops the arm moving
  back, the front lip stops it moving forward. So the arm has no play along the axis once both pins are tight.

**You need:** the 2 pins, 6 × M3 × 12, a 2.5 mm hex key. Before you start:
- The 2 roll bearings are pressed into the frame's side plates, lips outside (step 1), and the upper arm hangs between
  the plates with the sector in mesh (step 4).
- The core has 3 inserts in each end. Each insert must sit **flush or just below** the end face, with no ring of melted
  plastic standing up round it. A bump there holds the pin off the bearing and the arm wobbles: shave it flat with a
  knife.

1. **Back pin (11).** From behind, push the sleeve into the back bearing's inner ring. Turn the pin until its 3 holes
   line up with the 3 inserts in the core's end (look through a hole: you see the insert's thread). Push until the
   flange sits flat on the inner ring.

   ![](img/a4_pin_back_right.png)

   - If the sleeve won't go in, the core is not centred in the bearing: lift or swing the arm a little while you
     push. If it still sticks, sand the sleeve lightly all round (it is designed 0.1 mm smaller than the bearing).
2. Put in the 3 M3 × 12 and turn them in by hand with the hex key until the heads just touch. Don't tighten yet.
3. **Front pin (12):** the same at the front.

   ![](img/a4_pin_front_right.png)

4. **Tighten all 6 a little at a time,** going round: back 1, 2, 3, front 1, 2, 3, then again. The heads end up sunk in
   the flange. Stop when a screw gets firm. The threads are brass inserts in plastic: too much force pulls an insert
   out.
5. **Check the joint** (servo unplugged or off):
   - Swing the arm out to the side and back by hand. It turns the roll servo through the gears, so it is stiff but
     smooth. A gritty or catching feel = a bearing is pinched: loosen the 3 screws on that side and look for a bump on
     the core's end or a sleeve that is not fully in.
   - Push and pull the arm along the axis (front / back). No knock, no movement. If it moves, a flange is not flat on
     its inner ring: check that the sleeve went all the way in, then tighten again.
6. **Direction check:** `watch shoulder_roll`: swinging the arm **in** toward the body must make the number go down.

**Cable:** from the 10 mm strut hole down the front side plate into the clip on its tab, past the end of the front roll
pin (12), down the outside of the upper arm and round to the elbow servo. Plug it in.

## Step 6: elbow and forearm (13–17)

![](img/a5_elbow_right.png)

The same parts pulled apart, in the order they sit on the hub. Two washers here, both hidden once built:
the **1 mm washer (`14`)** between the gear and the inner bearing, and the **2 mm washer (`16`)** between the outer
bearing and the cheek. Don't leave either out.

![](img/a5_stack_right.png)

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

## Step 11: gripper linkage, cover and fingers (21–27)

![](img/a10_linkage_right.png)

How it works: each finger hangs on **two sticks**, a crank and a rocker (parallel link) of the same length. Only one
stick is driven: crank `23` sits on the gripper servo's horn. Crank `24` turns on a pin, driven by `23` through their
teeth, so both jaws move together. The two rockers are **not** on the servo: each turns freely on its own pin, and only
keeps its finger upright. Every pin is an M3 × 25 from the front, held at the front by the cover (`27`) and screwed into
an insert in the palm behind.

![](img/a10_pivots_right.png)

**Before you start:** the palm's 5 M3 inserts are in (Step 1): 1 for crank `24`'s pin, 2 at the top for the cover, and
1 in the tip of each of the 2 round posts that stick forward at the palm's outer ends (the rockers turn on these posts).

1. Hold the gripper servo at its build position (`build gripper`).
2. Crank `23` through the palm's round hole onto the servo's horn: 4 × M3 × 6, pointing down and slightly inward.
3. Crank `24` in front of its insert (the other side of the palm), its teeth in `23`'s: both cranks tilted inward by
   the same small angle (7.6°). Hold it there.
4. Rockers `25`, `26`: put each one's top hole over the end of its round post, so the hole sits in front of the post's
   insert. They hang straight down, in front of the cranks.
5. Front cover `27` over all of them: its 3 lower holes must line up with crank `24`'s hole and the two rockers' top
   holes. 2 × M3 × 25 through the cover's top into the palm. Then **3 × M3 × 25** through those 3 lower holes: through
   crank `24` into its insert, and through each rocker into its post's insert. **Snug, then a quarter turn back**:
   the cranks and rockers must swing freely.
6. **Fingers onto the crank and rocker tips.** Each rigid finger (`21`, `22`) joins one crank and one rocker: it is a
   block with **2 slots open at the top**, the rear slot for the crank's tip and the front slot for the rocker's tip.

   ![](img/a10_fingers_right.png)

   - **Inserts first** (Step 1): each finger has 2 M3 inserts for its pins, melted into its **back face** (the side
     toward the palm), flush.
   - Close the jaws by hand. Push the finger **up** from below the cover, so the crank's tip drops into the rear slot
     and the rocker's tip into the front slot. The crank and rocker hang parallel, their round tips level.
   - Look through the 2 holes in the finger's **front face**: you should see the holes in the two tips behind them.
     Wiggle until they line up.
   - **2 × M3 × 25 per finger, from the front face**: the inner hole goes through the crank's tip, the outer hole
     through the rocker's tip, and each screws into its insert at the back (the tip comes out 0.5 mm: normal). Use a
     2.5 mm hex key.
   - **Tighten firmly:** the finger is one solid block, so tightening does not squeeze the tips. They must still turn
     freely. Open and close the jaws by hand: both fingers stay upright (parallel) and move smoothly.
   - **Fingers printed before 2026-12-24:** the rear (crank) insert can go in from the back face as above, but the
     front (rocker) insert's hole is inside the slot, where the iron can't reach. Reprint the two fingers (14 g each),
     or for that pin use an **M3 × 30** with a washer and nut on the finger's back face (there is room behind the
     fingers over the whole stroke).

## Step 12: Fin Ray fingertips (28–29)

![](img/a11_cover_right.png)

1. Fin Ray fingertips (`28`, `29`, TPU): each rigid finger has a flat "stick" hanging below it, the **tongue**, with 2
   M3 inserts melted into its **front face** (the side facing away from the palm, toward the camera; Step 1).

   ![](img/a11_finray_right.png)

   - Push the fingertip **up** over the tongue: the tongue goes into the slot in the tip's thick top end, all the way
     until the tip's top touches the finger. TPU is grippy: wiggle it on, don't hammer.
   - The tip's 2 holes on its front face now sit in front of the tongue's 2 inserts. If they don't line up, the tip is
     not fully up, or it is on back to front (the straight gripping face must face the other finger).
   - Put an **M3 × 6** into each hole and screw it into the insert with a 2.5 mm hex key. The head sinks into the TPU.
   - **Snug only:** stop as soon as the head touches. Tighter just squashes the soft TPU and pulls the insert out.
2. Check with `watch gripper`: closing the jaws must make the number go down. Open and close by hand: no binding.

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
