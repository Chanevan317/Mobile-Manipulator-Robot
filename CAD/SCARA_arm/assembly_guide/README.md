# How to assemble the follower SCARA arm

This guide goes step by step: first the heat-set inserts, then the arm from the base to the gripper. The pictures
come from the real CAD (`assembly_stl/` and `fasteners_by_location.csv`), so every insert and screw is drawn where it
really goes.

Make the pictures again after any CAD change (takes about 40 s):

```bash
cd mobile_manipulator_description/generator
python3 arm_assembly_guide.py ../../CAD/SCARA_arm
```

![the parts](overview.png)

## 1. What you need (one arm)

**Printed parts:** 01 to 20 from `../print_ready_stl/` (03 and 05 are the same file printed twice, and so are 04 and 06).
Print `22_insert_test_block.stl` first (see 2.1).

**Bought parts:**
- 6 × STS3215 servos (7.4 V, C001)
- 8 × 6808-2RS bearings
- 1 × MGN9 rail, 170 mm, with 2 × MGN9H blocks
- 1 × 32 × 32 mm OV camera board

**Heat-set inserts** from your 350-piece kit:

| Insert (thread × length, outside Ø) | Colour in the pictures | Per arm | In the kit | Left after one arm | Left after two arms |
|---|---|---|---|---|---|
| M3 × 8 (5 mm) | red | 14 | 30 | 16 | 2 |
| M3 × 6 (5 mm) | orange | 14 | 30 | 16 | 2 |
| M3 × 4 (5 mm) | green | 12 | 40 | 28 | 16 |
| M5 × 8 (7 mm) | blue | 4 | 20 | 16 | 12 |

Don't swap the M3 sizes. The 8 mm ones need the deep holes, and the 4 mm ones go where the wall is thin (only 1 mm of
plastic around them). A longer insert there can crack the wall.

**Screws and nuts:**

| Screw | Per arm | Where |
|---|---|---|
| M3 × 8 socket head | 12 | finger carriers on the rail blocks (8), pitch housing under the wrist bracket (4) |
| M3 × 6 | 24 | servo output horns (4 per joint), roll horn, pinion: the horn screws that come with the servos |
| M3 × 10 | 10 | gripper front plate, fingers, camera tilt (one each side) |
| M3 × 12 | 6 | MGN9 rail onto the front plate (with M3 nuts) |
| M3 × 20 | 4 | roll clamp |
| M3 × 30 | 10 | clamshells of the links and the pitch housing |
| M3 × 35 | 14 | base clamshell (from the top), fork bases |
| M5 × 16 | 4 | arm base onto the holder plate (from below) |
| M3 nut | 8 | 6 for the rail, 2 in the camera cradle's tube |
| M2 × 6 self-tapping | 22 | servo cases (the same screws as the SO-100) |
| M2 × 8 self-tapping | 4 | camera board |

The full list with the exact position of every screw is in `../fasteners_by_location.csv`.

**Tools:**
- Soldering iron with an M3 / M5 heat-set tip
- Hex keys 2.5 mm (M3) and 4 mm (M5)
- Small Phillips screwdriver (M2)
- A flat piece of metal to press the inserts flush
- The servo setup tool (to centre each servo at 2048, see 3.0)

## 2. Heat-set inserts

### 2.1 Check the hole size first

The insert holes are Ø4.3 mm (M3) and Ø6.4 mm (M5). That is an estimate. Before pressing inserts into the real parts:
1. Press a few inserts into `22_insert_test_block.stl`. Its holes go from Ø4.1 to Ø4.5 (M3) and Ø6.2 to Ø6.6 (M5),
   smallest at the notch.
2. Pick the hole where the insert goes in with light pressure and doesn't turn when you tighten a screw.

If the best hole isn't Ø4.3, tell me the size: the CAD gets changed and exported again.

### 2.2 How to fit one

1. Set the iron to about **200–220 °C** (PLA).
2. Put the insert on the hole, small end down. Push it in straight with the hot tip, slowly and with light force.
3. Stop when it is flush with the surface (or 0.2 mm below).
4. Pull the tip out straight. While the plastic is still soft, press the insert flush with the flat metal piece.
5. Let it cool for 10 s before you load it.

Fit **all** inserts before you start the assembly. In the pictures below, each ring is one insert. The number next to
it is only there to count them.

### 2.3 Where they go

Parts with **no** inserts: 01, 04, 06, 08, 12, 13, 15, 16, 17, 18.

| Part | Inserts | Picture |
|---|---|---|
| 02 base bottom | 6 × M3×8 on the split face, 4 × M5×8 underneath | 2 pictures below |
| 03 and 05 upper arm / forearm top | 4 × M3×8 (clamshell) + 2 × M3×6 (fork base), each part | below |
| 07 wrist top | 2 × M3×6 (fork base) | below |
| 09 pitch housing horn | 2 × M3×6 on the split face, 2 × M3×4 on top | 2 pictures below |
| 10 pitch housing idler | 2 × M3×4 on top | below |
| 11 tilt fork horn | 2 × M3×6 (fork base) + 4 × M3×4 (roll clamp) | below |
| 14 roll yoke gripper housing | 4 × M3×4 on the front | below |
| 19 and 20 fingers | 2 × M3×6 each, on the back | below |

Total: 14 × M3×8, 14 × M3×6, 12 × M3×4, 4 × M5×8.

![02 top](insert_02_base_bottom_1.png)
![02 underneath](insert_02_base_bottom_2.png)
![03 and 05](insert_03_05_upper_arm_top.png)
![07](insert_07_wrist_top.png)
![09 split face](insert_09_pitch_housing_horn_1.png)
![09 top](insert_09_pitch_housing_horn_2.png)
![10](insert_10_pitch_housing_idler.png)
![11](insert_11_tilt_fork_horn.png)
![14](insert_14_roll_yoke_gripper_housing.png)
![19 and 20](insert_19_20_finger_right.png)

## 3. Assembly

### 3.0 Before you start

- **Centre every servo** at position 2048 (the middle) **before** you screw a part to its horn. Then the arm's zero
  pose is the servo's middle, and every joint has its full range both ways.
- Give each servo its bus ID first, before it disappears inside a clamshell, and write the joint name on it.
- **Which servo face is which:** the face with the two **cable sockets** has the free-turning **idler**. The opposite
  face is the driven **output horn**. Only the output horn is screwed to the next part (4 × M3×6, the servo's own horn screws). The top half of
  the next part sits in a bearing above the idler and is **not** screwed to it. The two bearings hold the joint; the
  servo only turns it.
- Leave each horn's own centre screw in.
- Plug the servo cables in as you go. The cable runs from each servo's sockets up through the middle of the next
  joint (cable lengths: see `../README.md`).
- Don't over-tighten screws going into plastic or inserts: snug is enough.

### Step 1: shoulder servo in the base

![step 1](step_1_shoulder_servo.png)

1. Press a 6808 bearing into 02 (from below) and one into 01 (from above).
2. Put the shoulder servo into 02 with the **cable sockets up**. Fix it with 2 × M2×6 from below.
3. Put 01 on top and fix the servo with 2 × M2×6 from above.
4. Close the base with 6 × M3×35 from the top into the M3×8 inserts in 02. The heads sink 6 mm into the
   counterbores.

### Step 2: upper arm (03 + 04) and the elbow servo

![step 2](step_2_upper_arm.png)

1. Hold 04 under the base. Push its round hub up through the bottom bearing onto the shoulder's output horn. Fix it
   with 4 × M3×6 from below.
2. Put the elbow servo into 04's far end, **cable sockets up**, and fix it with 2 × M2×6. Press a bearing into the
   bottom of 04's far end.
3. Put 03 on top: its hub drops into the base's top bearing (**no screws** there). Press the other bearing into 03's
   far end.
4. Fix the elbow servo through 03 with 2 × M2×6.
5. Close the link from below: 2 × M3×35 through the fork base and 4 × M3×30 through the elbow clamshell, all into
   the inserts in 03.

### Step 3: forearm (05 + 06) and the wrist-pan servo

![step 3](step_3_forearm.png)

Exactly like step 2, one joint further out: 06 onto the elbow output horn (4 × M3×6), the wrist-pan servo and
2 bearings, 05 on top, then 2 × M3×35 + 4 × M3×30 from below.

### Step 4: wrist bracket (07 + 08) and the pitch housing (09 + 10)

![step 4](step_4_wrist_bracket_pitch_housing.png)

1. **Pitch housing first** (on the bench):
   - Press a bearing into the outside of 09 and one into 10.
   - Put the pitch servo between 09 and 10 and fix it with 2 × M2×6 on each side.
   - Close it with 2 × M3×30 through 10 into the M3×6 inserts in 09.
2. **Hang the housing under 08:** 4 × M3×8 down through 08 into the M3×4 inserts on top of 09 and 10.
3. 08 onto the wrist-pan output horn: 4 × M3×6 from below.
4. 07 on top (its hub in the forearm's top bearing, no screws), then 2 × M3×35 from below through the fork base.

### Step 5: tilt fork (11 + 12) with the roll servo, and the camera

![step 5](step_5_tilt_fork_roll_camera.png)

1. Put the roll servo into the clamp between 11 and 12, with its **output facing forward** (sockets toward the fork
   base). Fix it first with 4 × M2×6 through the fork base. They can't be reached once the fork sits on the pitch servo.
2. 12 onto the pitch servo's output horn: 4 × M3×6.
3. 11's hub goes into the pitch housing's other bearing.
4. Close it with 2 × M3×35 (fork base) and 4 × M3×20 (roll clamp, into the M3×4 inserts in 11).
5. **Camera:**
   - Screw the board onto the cradle 13 with 4 × M2×8, lens forward.
   - Push an M3 nut into each of the 2 slots at the ends of the cradle's tube (from behind; they sit snug).
   - Put the cradle between the two cheeks. From each side, one M3×10 through the cheek into its nut (the head sits in
     the small recess on the cheek).
   - Set the tilt to about 35° down (then the point between the fingertips is in the middle of the picture). Tighten
     both bolts a little at a time, just enough to hold that angle.

### Step 6: gripper (14 to 20)

![step 6](step_6_gripper.png)

1. Put the gripper servo into 14 with its **output facing forward**. Fix it with 2 × M2×6 from behind, through the
   yoke's back wall. If you can't reach them later, turn the roll 90° or 180°.
2. 14 onto the roll servo's output horn: 4 × M3×6.
3. **Centre the gripper servo**, then fix the pinion 16 on its horn: 4 × M3×6.
4. Fix the MGN9 rail on the front plate 15: 6 × M3×12 with M3 nuts in the nut traps.
5. 15 onto 14: 4 × M3×10 into the M3×4 inserts on 14's front.
6. Slide the two blocks onto the rail. **Keep the balls in:** don't let a block run off the rail end without its
   plastic holder.
7. Finger carriers 17 / 18 onto the blocks: 4 × M3×8 each. The racks must mesh with the pinion **symmetrically**:
   with the gripper servo centred, the two carriers must sit the same distance from the middle.
8. Fingers 19 / 20 onto the carriers: 2 × M3×10 each, into the M3×6 inserts in the fingers.

### Step 7: onto the robot

- **Arm to the holder:** 4 × M5×16 come up through the holder plate into the M5 inserts under the base (part 02).
- **Bench tests:** the same 4 holes fit the calibration plate (`21_calibration_plate.stl`, with M5×12). See
  `../README.md`.
- **Control board:** the Waveshare board on its SO-101 plate slides into the dovetail on the back of the base. See
  `../README.md`.

## 4. Check when done

- Turn each joint gently by hand (servo powered off). It should turn smoothly, with no play in the bearings.
- Open and close the gripper by hand: both fingers move together and the same distance.
- Then calibrate and test the arm with the leader software (`train_pipeline/leader/`).

**If something is wrong:**
- **Servo loose in its pocket:** the pockets have 0.32 mm of play per side, and the case screws hold the servo.
- **Top hub loose in its bearing:** the hub is Ø39.9 in a 40 mm bore. Tell me if it rattles: the hub can be made
  0.1–0.2 mm bigger.
