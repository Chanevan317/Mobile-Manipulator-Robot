# 6. Leader arms and station

The two teleop arms: 1 : 1 copies of the follower arms with no servos. Each joint is a printed knuckle (a peg turning in
a cup) read by an MT6701 magnetic sensor (XJX-134 board). One cable per sensor runs inside the links to the
electronics case in the yoke. You stand at the desk and squeeze the handle under each gripper. Design notes,
comfort results and the print list: [`CAD/mini_leader`](../../CAD/mini_leader/README.md).

**Bought:** 14 × XJX-134 (MT6701) boards + 14 diametric magnets 6 × 2.5 mm, 1 Raspberry Pi Pico / Pico 2, 2 × TCA9548A,
1 × AMS1117-3.3 module, a small perfboard, foam tape, a 1.5 m micro-USB cable, 4-core cable ≤ 3.0 mm thick (about 4.5 m
per arm), 46 M3 inserts, M3 screws (24 × 10, 6 × 20, 4 × 8, 8 × 16, 4 × 6), 32 × M2 × 6 (SO-100 case screws), 4 rubber
bands or O-rings (12–15 mm inside), a 570 mm 2020 extrusion, 1 × M5 × 12, 2 × M5 × 10 + drop-in T-nuts, 2 C-clamps.
**Measure an XJX-134 board before printing**: the pockets are 23.6 mm square for a 23 mm board.

## Step 1: station

![](img/l1_station.png)

1. Tap the bottom end of the 2020 post M5 and screw the foot on (M5 × 12).
2. Slide the yoke over the top and clamp it with 2 × M5 × 10 into T-nuts in the post's back slot. Height: the leader's
   shoulders about 16 cm below your own shoulders when you stand at the desk (±4 cm of adjustment; outside that, cut the
   post to 570 mm + (your standing shoulder height in mm − 1420)).
3. The electronics case is part of the yoke (in front of the post): melt 4 M3 inserts into its lid posts now.
4. Clamp the foot to the desk's near edge (it hangs over the edge by 5 cm).

## Step 2: encoders

![](img/l2_encoder.png)

1. Solder a 4-core cable to each board's JP1 row: VDD, GND, SCL, SDA (leave MODE alone). Label both ends (L1 … L7 for
   the left arm from the shoulder pitch out, R1 … R7).
2. Lay the board chip-down in the pocket under the cup, JP1 toward the side where the cable leaves, and screw the cap
   on (2 × M2 × 6) with the cable in its notch.

## Step 3: knuckles (shoulder to wrist)

![](img/l3_knuckles.png)

1. Melt in the inserts: 2 in each cup's bosses.
2. Press a magnet into each peg's tip. Thread each link's cables through its channel as you build outward (tape the
   ends together and pull them through with a string). Leave about 6 cm of slack along each knuckle: the bundle runs
   beside the knuckle from one link to the next.
3. Join the links from the shoulder out: peg into cup, then the 2 M3 × 10 screws through the cup wall until their tips
   touch the groove round the peg; back them off a little until the joint turns with light friction. Set it so the arm
   stays where you let go.

## Step 4: gripper

![](img/l4_gripper.png)

1. Inserts: 5 in the hand's rear plate. Press a magnet into crank_a's front stub. The gripper's encoder goes in the
   front plate's pocket with its cap, like the others; its cable runs through the bridge on the front plate.
2. crank_a's back stub into the rear plate; crank_b and the two rockers on M3 × 20 pins. Mesh the gear teeth with the
   gripper closed (both cranks leaning slightly inward).
3. Front plate on: 2 × M3 × 8 into the 2 posts.

## Step 5: handle fingers and return bands

![](img/l5_handle.png)

1. 2 inserts in each finger's rear cheek. Fingers on the crank and rocker tips: M3 × 16 pins.
2. Hook a rubber band over each finger's back post and the post on the hand's ear above it. Squeeze the bars and let go a
   few times: the gripper must open by itself, gently, without snapping. Try bands until it feels right (about 1 N).
3. The grip bars stick out on the front-plate side only: that end points up when the jaws point forward, so you never
   hold the leader from below its wrist. finger_a's bar has the thumb ring, finger_b's bar the loop with 4 finger bays
   (little finger at the claw end). Sand the hole edges smooth.

## Step 6: electronics case

![](img/l6_case.png)

1. Pico on its 4 standoffs (4 × M2 × 6), USB end down: the micro-USB cable goes out through the floor and down the post.
2. The two TCA9548A (top left = left arm, top right = right arm), the AMS1117-3.3 (lower left) and the perfboard strip
   (lower right) on their pads with double-sided foam tape.
3. Power: Pico VBUS (5 V from the USB) → AMS1117 IN; all GNDs together. AMS1117 3.3 V out → the strip's 3.3 V row; the
   strip feeds every encoder's VDD / GND and both switches' VIN / GND. (The Pico's own 3.3 V stays unloaded.)
4. I2C: Pico GP4 (SDA) and GP5 (SCL) → both switches' SDA / SCL. Left switch A0, A1, A2 to GND (0x70), right switch A0
   to 3.3 V (0x71).
5. Each encoder's SDA / SCL → one channel of its arm's switch, channels 0–6 in order shoulder pitch → gripper.
6. Each arm's bundle comes in through the side wall: zip-tie it to the bar inside. The shoulder-pitch encoder's cable
   comes in through the back wall beside its cap. Lid on: 4 × M3 × 6.

![](img/l7_done.png)

- First power-up: an I2C scan on each switch channel must show one MT6701 (address 0x06 in its datasheet: confirm it).
  Turn each joint by hand and check the reading changes smoothly.

The Pico program that reads the 14 sensors and sends the angles to the PC is **not written yet**.

## How to use it

Stand at the desk, close to the post. Hold each handle from the bars' free end, like scissors: thumb through the ring,
4 fingers through the 4 bays of the loop (little finger nearest the claw). Squeeze to close the robot's gripper, spread
your hand to open it. Work in sessions of about 20 minutes with short breaks.
