# 6. Leader arms and station

The two teleop arms: 1 : 1 copies of the follower arms with no servos. Each joint is a printed knuckle (a peg turning in
a cup) read by an AS5600 magnetic sensor. You stand at the desk and squeeze the handle under each gripper. Design notes,
comfort results and the print list: [`CAD/mini_leader`](../../CAD/mini_leader/README.md).

**Bought:** 14 × AS5600 boards + 14 diametric magnets 6 × 2.5 mm, 1 Raspberry Pi Pico, 2 × TCA9548A, thin 4-core cable
(about 1 m per sensor), 46 M3 inserts, M3 screws (24 × 10, 6 × 20, 4 × 8, 8 × 16, 4 × 6), 4 rubber bands or O-rings
(12–15 mm inside), a 570 mm 2020 extrusion, 1 × M5 × 12, 4 × M5 × 10 + drop-in T-nuts, 2 C-clamps.
**Measure your AS5600 board before printing**: the pockets are 23.6 mm square.

## Step 1: station

![](img/l1_station.png)

1. Tap the bottom end of the 2020 post M5 and screw the foot on (M5 × 12).
2. Slide the yoke over the top and clamp it with 2 × M5 × 10 into T-nuts in the post's back slot. Height: the leader's
   shoulders about 16 cm below your own shoulders when you stand at the desk (±4 cm of adjustment; outside that, cut the
   post to 570 mm + (your standing shoulder height in mm − 1420)).
3. Electronics box low on the post's front: 2 × M5 × 10 + T-nuts. 4 M3 inserts for its lid.
4. Clamp the foot to the desk's near edge (it hangs over the edge by 5 cm).

## Step 2: knuckles (shoulder to wrist)

![](img/l2_knuckles.png)

1. Melt in the inserts: 2 in each cup's bosses.
2. Press a magnet into each peg's tip. Glue each AS5600 board into its pocket behind the cup's floor, chip toward the
   floor, wires out through the slot.
3. Join the links from the shoulder out: peg into cup, then the 2 M3 × 10 screws through the cup wall until their tips
   touch the groove round the peg; back them off a little until the joint turns with light friction. Set it so the arm
   stays where you let go.

## Step 3: gripper

![](img/l3_gripper.png)

1. Inserts: 5 in the hand's rear plate. Press a magnet into crank_a's front stub, glue the gripper's AS5600 into the
   front plate's pocket.
2. crank_a's back stub into the rear plate; crank_b and the two rockers on M3 × 20 pins. Mesh the gear teeth with the
   gripper closed (both cranks leaning slightly inward).
3. Front plate on: 2 × M3 × 8 into the 2 posts.

## Step 4: handle fingers and return bands

![](img/l4_handle.png)

1. 2 inserts in each finger's rear cheek. Fingers on the crank and rocker tips: M3 × 16 pins.
2. Hook a rubber band over each finger's back post and the post on the hand's ear above it. Squeeze the bars and let go a
   few times: the gripper must open by itself, gently, without snapping. Try bands until it feels right (about 1 N).
3. The bars stick out on the front-plate side only: that end points up when the jaws point forward, so you never hold
   the leader from below its wrist.

## Step 5: wiring

![](img/l5_done.png)

- Each AS5600: 4 wires (3.3 V, GND, SDA, SCL) to one channel of its arm's TCA9548A (7 sensors per arm, channels 0–6 in
  order shoulder pitch → gripper). Tie each board's DIR pin to GND.
- Left TCA9548A at address 0x70 (A0, A1, A2 low), right at 0x71 (A0 high). Both on the Pico's I2C (3.3 V, GND, SDA, SCL).
- Pico by USB to the PC. Run the sensor cables along the links with a little slack at every knuckle.

The Pico program that reads the 14 sensors and sends the angles to the PC is **not written yet**.

## How to use it

Stand at the desk, close to the post. Hold each handle with 4 fingers round one bar and your thumb and palm on the other;
squeeze to close the robot's gripper. Work in sessions of about 20 minutes with short breaks.
