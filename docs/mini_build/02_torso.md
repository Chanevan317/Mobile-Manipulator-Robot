# 2. Torso and shoulders

The torso is a printed shell on the C-Beam lift's carriage. Inside it, each arm's shoulder pitch servo drives the arm
through a 20 : 40 gear pair, on two 6808 bearings, in a printed **shoulder block**. Build both shoulder blocks first,
then put them in the shell, then mount it all on the carriage.

**Parts:** torso `01_torso_shell`, `02 / 03_shoulder_block_left / right`, `04_chain_bracket`,
`05_waveshare_plate_SO101_x3` (print it 3 times); from each arm folder: `01_pinion_shoulder`, `02_gear40_shoulder`,
`03_gear_washer_shoulder`, `04_shoulder_hub`, `05_hub_ring_shoulder`.
**Bought:** 4 × 6808-2RS, 4 × M5 heat-set inserts, 4 × M5 × 16 + washers, the servos with IDs 1 (page 1), M3 inserts,
M3 × 6 and M2 × 6 screws, 2 × M3 × 10.

## Shoulder block (do the left one, then the right one the same way)

Each step shows both blocks: left on the left, right on the right. "Left" is the robot's own left (stand behind the
robot, facing where it faces). The right block takes the right arm's hub, gears and washer (`right_arm/` folder).

### Step 1: inserts

| Left block | Right block |
|---|---|
| ![](img/t1_block.png) | ![](img/t1_block_right.png) |

Melt 2 × **M5** inserts into the block's back plate (hole 6.4 mm, 10 mm deep: they are what hold the block on the
lift). On the **left** block only, also 2 × M3 inserts for the chain bracket.

### Step 2: bearings

| Left block | Right block |
|---|---|
| ![](img/t2_bearings.png) | ![](img/t2_bearings_right.png) |

Press the two 6808 bearings into the block's two ribs, from the gap between the ribs (each seat has its lip on the
outside, so the bearing stops against it). Press on the outer ring only.

### Step 3: shoulder servo and pinion

| Left block | Right block |
|---|---|
| ![](img/t3_servo.png) | ![](img/t3_servo_right.png) |

1. Slide the shoulder pitch servo (ID **1**) into its sleeve from the inside, cable sockets toward the robot's middle.
   It slides straight in, no force needed: the sleeve has a small chamfer at its mouth.
2. Screw the servo in with 2 × M2 × 6 through the lip on the outer side, into the servo case. Do this now, while the block
   is on the bench: the heads face the side wall and can't be reached once the block is in the torso.
3. Screw the 20-tooth pinion (`01`, PETG) onto the servo's output horn: 4 × M3 × 6.

### Step 4: 40-tooth gear and hub

| Left block | Right block |
|---|---|
| ![](img/t4_hub.png) | ![](img/t4_hub_right.png) |

The same parts pulled apart, in the order they sit on the hub. The **1 mm washer (`03`)** is easy to miss: it is hidden
inside the block once built, between the gear and the inner bearing. Don't leave it out: without it the gear sits 1 mm
off the small gear and rubs on the bearing's outer ring.

| Left block | Right block |
|---|---|
| ![](img/t4_stack.png) | ![](img/t4_stack_right.png) |

1. Power the servo and hold it at its build position (page 1):
   `python tools/servo_setup.py --port /dev/ttyACM0 build shoulder_pitch`.
2. Drop the 40-tooth gear (`02`) into the gap between the ribs, keys lined up, with the 1 mm washer (`03`) on the
   inner-bearing side.
3. Push the shoulder hub (`04`) in from outside, tip first, through the outer bearing, the gear, the washer and the inner
   bearing. The gear and the washer each have 3 small ribs inside their hole: turn them so the ribs line up with the
   hub's 3 grooves, which run all the way to its tip. Mesh the teeth so that the hub's flange sits as it would with the
   **arm hanging straight down** (the hub's 6 flange holes as in the picture).

### Step 5: hub ring

| Left block | Right block |
|---|---|
| ![](img/t5_ring.png) | ![](img/t5_ring_right.png) |

Screw the hub ring (`05`) onto the hub's end from inside: 3 × M3 × 6 into the inserts. Then check the direction with
`servo_setup.py ... watch shoulder_pitch` (page 1): turning the hub the way the arm swings **back** must make the number
go down. If not, take the hub ring and hub out and redo step 4 with `--other`.

## Into the torso

### Step 6: shoulder blocks into the shell

![](img/t6_shell.png)

Slide each block in through the front window: low first, then up and out to its side wall. Its back plate lies on the
shell's back wall, with the hub sticking out through the side wall's hole.

### Step 7: onto the lift carriage

![](img/t7_carriage.png)

Hold the torso on the C-Beam carriage plate. From **behind** the plate, put 2 × M5 × 16 (with washers) per block through
the plate's outer holes (z ±30 mm, beside the wheels) into the block's M5 inserts. Use an L hex key from the side: the
beam is only 1.6 mm behind the plate, so only these outer holes can take a bolt head.

The holes are forgiving: the shell's holes are slots (±2 mm) and the blocks can shift a little, so they fit plate holes
anywhere from about 96.5 to 104.5 mm apart. Start all 4 bolts loosely, then tighten.

### Step 8: chain bracket, servo boards, USB hub

![](img/t8_boards.png)

1. Chain bracket (`04`): 2 × M3 × 10 from behind through the shell into the left block.
2. Each Waveshare board onto an SO-101 plate (`05`), then slide the plate down into the dovetail on the inside of its
   side wall, the **DC + USB-C edge toward the back**. Plug the 90° USB-C cable and the 90° DC adapter in now and run
   both cables down through the slot in the floor.
3. The USB hub lies flat on the floor at the back.
![](img/t9_head_board.png)

4. Head servo board: on the third SO-101 plate, slid from the front onto the raised dovetail rail **on the torso
   floor**, in front of the USB hub (peg down, board on top). Plug its USB-C into the hub right behind it, and run its
   5 V DC cable down through the small floor slot on its right side. The head servo cable comes down the middle of the
   torso later ([page 4](04_head.md)). Power: its own 5 V adapter.

The pan servo for the head goes under the top wall later ([page 4](04_head.md)).
