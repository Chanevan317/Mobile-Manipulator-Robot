# 6. Leader arms and station

The two teleop arms: 1 : 1 copies of the follower arms with no servos. Each joint is a printed knuckle (a peg turning in
a cup) read by an AS5600 magnetic sensor board. One cable per sensor runs inside the links to the
electronics case in the yoke. You stand at the desk and squeeze the handle under each gripper. Design notes,
comfort results and the print list: [`CAD/mini/leader`](../../CAD/mini/leader/README.md).

**Bought:** 14 × AS5600 boards (the common 23 × 23 mm module, magnet included; 16 with spares) + magnets 6 × 2.5 mm
**diametric** if the boards come without, 1 Raspberry Pi Pico / Pico 2, 2 × TCA9548A,
1 × AMS1117-3.3 module, a small perfboard, a 1.5 m micro-USB cable, 4-core cable ≤ 3.0 mm thick (about 4.5 m
per arm), 50 M3 inserts (+ 12 for step 7), M3 screws (24 × 10, 10 × 20, 4 × 8, 8 × 16, 4 × 6), 42 × M2 × 6 (SO-100 case screws), 4 rubber
bands or O-rings (12–15 mm inside), a **750 mm 2020 extrusion** (stock length, no cutting), 4 cast-aluminium
20-series L brackets (20 × 20 × 20), 6 × M5 × 10 + 6 drop-in T-nuts, 4 × M5 × 16 + 4 M5 nuts, 2 C-clamps (2–3 inch,
opening deep enough for the desk + 14 mm, throat ≥ 50 mm). Maybe 28 × 4.7 kΩ resistors (only if step 2's check says so).
**Measure a board before printing**: the pockets are 23.6 mm square for a 23 mm board (sizes in the CAD are estimates).

## Step 1: station

![](img/l1_station.png)

1. **Foot plate:** press an M5 nut into each of the 4 hex channels under the plate (flat side up; a light tap is fine).
   Stand the post in the square recess on top. Put one L bracket against each face of the post, its lower leg on the
   plate: M5 × 10 through the upright leg into a drop-in T-nut in the post's slot, M5 × 16 down through the lower leg
   into the nut below. Slide each nut along its channel until the screw goes in straight. Tighten all 8 screws with
   the post held upright. No tapping or drilling is needed.
2. Slide the yoke over the top and clamp it with 2 × M5 × 10 into T-nuts in the post's back slot. Height: the leader's
   shoulders about 16 cm below your own shoulders when you stand at the desk. On a normal 75 cm desk that puts them
   37 cm over the desk. If you are taller, slide the yoke up (the 750 mm post leaves about 20 cm). Don't go more than
   3 cm lower: the hanging hands would touch the desk.
3. Inserts: 4 in the yoke's two shoulder cups (2 bosses each), 4 in the yoke's front face (they hold the electronics
   case) and 4 in the case's lid posts. The case is its own print: you wire it on the table and screw it on in step 6.
4. Push the plate onto the desk until the two side ears lie fully on it (the tongue under the post then hangs about
   7 cm over the near edge, toward you). One C-clamp on each ear, on the round pad marks, right next to the desk edge.

## Step 2: encoders

![](img/l2_encoder.png)

1. **Test one board first**, alone on the Pico at 3.3 V (step 6's wiring, without the switches): an I2C scan must show
   address **0x36**, and the angle (registers 0x0C / 0x0D, 0 … 4095) must change smoothly as you turn the magnet over
   the chip. If it jumps or reads nothing, the board's 3.3 V pin and 5 V pin of the chip are not joined: ask before
   soldering anything.
2. Solder a 4-core cable to each board on the side **without** the chip: VCC, GND, SCL, SDA. Also solder a short wire
   from **DIR to GND** on every board (left open, the reading can drift or turn the wrong way). Leave OUT and GPO free.
   Label both ends (L1 … L7 for the left arm from the shoulder pitch out, R1 … R7).
3. **Pull-up resistors (check once).** I2C needs a resistor from SDA to 3.3 V and from SCL to 3.3 V on every sensor
   cable. With nothing connected, measure on one board with a multimeter: SDA to VCC, then SCL to VCC.
   - About 2–10 kΩ: the board has them. Nothing to add.
   - Open (no reading, or more than 50 kΩ): solder a **4.7 kΩ** resistor from SDA to VCC and one from SCL to VCC on
     **every** board, on its pin pads, before the cable. Without them the long cables to the wrist fail.
4. Lay the board chip-down in the pocket under the cup and screw the cap on (2 × M2 × 6) with the cable in its notch.

## Step 3: knuckles (shoulder to wrist)

![](img/l3_knuckles.png)

1. Melt in the inserts: 2 in each cup's bosses.
2. Press a magnet into each peg's tip. Thread each link's cables through its channel as you build outward (tape the
   ends together and pull them through with a string). Leave about 6 cm of slack along each knuckle: the bundle runs
   beside the knuckle from one link to the next.
3. Join the links from the shoulder out: peg into cup, then the 2 M3 × 10 screws through the cup wall until their tips
   touch the groove round the peg; back them off a little until the joint turns smoothly with light friction and no
   wobble. Keep it light: the arm does not have to hold itself up. Its rest position is **hanging straight down**,
   where gravity holds it.

## Step 4: gripper

![](img/l4_gripper.png)

1. Inserts: 5 in the hand's rear plate. Press a magnet into crank_a's front stub. The gripper's encoder goes in the
   front plate's pocket with its cap, like the others; its cable runs through the bridge on the front plate.
2. crank_a's back stub into the rear plate; crank_b and the two rockers on M3 × 20 pins. Mesh the gear teeth with the
   gripper closed (both cranks leaning slightly inward).
3. Front plate on: put the 2 printed spacers between the plates at the two outer holes, then 2 × M3 × 20 through the
   front plate and the spacers into the rear plate.

## Step 5: handle fingers and return bands

![](img/l5_handle.png)

1. 2 inserts in each finger's rear cheek. Fingers on the crank and rocker tips: M3 × 16 pins.
2. Hook a rubber band over each finger's back post and the post on the hand's ear above it. Squeeze the bars and let go a
   few times: the gripper must open by itself, gently, without snapping. Try bands until it feels right (about 1 N).
3. The grip bars stick out on the front-plate side only: that end points up when the jaws point forward, so you never
   hold the leader from below its wrist. finger_b's bar (the inner one, toward your body's middle) has the thumb ring, finger_a's bar the loop with 4 finger bays
   (little finger at the claw end). Sand the hole edges smooth.

## Step 6: electronics case

![](img/l6_case.png)

The case is 40 mm deep inside. Do the wiring that stays inside the case on the table, with the case off the yoke.
Screw it onto the yoke's front face when you connect the arms: 4 × M3 × 8 from inside the case (2 at the top beside
the Pico, 2 at the bottom beside its USB end). A screwdriver reaches all 4 with the boards in place.

1. On the table: solder the Pico, the AMS1117, the strip and the two switches together (steps 4 and 5 below), with
   about 10 cm of wire between boards so you can fold it in.
2. Pico on its 4 standoffs (4 × M2 × 6), USB end down. The micro-USB plug goes in from **below**, through the hole in
   the case floor; the cable runs down the post to the PC.
3. The two TCA9548A (top left = left arm, top right = right arm), the AMS1117-3.3 (lower left) and the perfboard strip
   (lower right) on their pads. Hold each with its **2 printed clips**: the clip's short end lies on the board's edge,
   1 × M2 × 6 through its slot into the post beside the board. Slide the clip toward the board before tightening.
   To solder an encoder wire later, undo one clip and lift the board out on its wires.
4. Power: Pico VBUS (5 V from the USB) → AMS1117 IN; all GNDs together. AMS1117 3.3 V out → the strip's 3.3 V row; the
   strip feeds every encoder's VDD / GND and both switches' VIN / GND. (The Pico's own 3.3 V stays unloaded.)
5. I2C: Pico GP4 (SDA) and GP5 (SCL) → both switches' SDA / SCL. Left switch A0, A1, A2 to GND (0x70), right switch A0
   to 3.3 V (0x71).
6. Each encoder's SDA / SCL → one channel of its arm's switch, channels 0–6 in order shoulder pitch → gripper.
7. Each arm's bundle comes in through the side wall: zip-tie it to the bar inside. The shoulder-pitch encoder's cable
   comes in through the back wall beside its cap. Lid on: 4 × M3 × 6.

![](img/l7_done.png)

**Cable rules** (I2C does not like long wires):
- Run each sensor's 4-core cable in one piece from the board to the switch: no joins on the way.
- Keep the bundle away from the USB cable and any power cables outside the leader.
- Keep each channel's wires short inside the case (the 10 cm of slack is the most).

**Test the sensors before you close the case.** The program is `robots/mini/tools/leader_pico/main.py`.

1. Put MicroPython on the Pico (hold BOOTSEL, plug in the USB, copy the MicroPython `.uf2` file for Pico or Pico 2
   onto the drive that appears).
2. Copy the program as `main.py` onto the Pico: in Thonny (File → Save as → Raspberry Pi Pico), or from a terminal:
   `mpremote cp robots/mini/tools/leader_pico/main.py :main.py`. It starts on its own at every power-up.
3. Open the Pico's terminal (Thonny's shell, or `mpremote`). Type **P** and Enter: every line (left 0–6, right 0–6)
   must show `['0x36']`. A missing one = that sensor's cable, or the channel wire in the case.
4. **One arm first:** connect only the left arm's 7 cables and type **T**. Keep the arm still. It reads 1000 frames
   and prints one line per sensor:
   - `failed` must be **0**.
   - `noise` should be **below 3** counts (one count = 0.09°).
   - `magnet` must say **ok**. "too WEAK" = the magnet is too far from the chip (peg not pushed fully in); "too
     STRONG" = too close; "NONE" = no magnet.
   - At the end: **PASS**. (The right arm's lines say NO ANSWER while it is not connected: ignore them.)
5. If any sensor fails: type **F 50000** (slower I2C) and **T** again. If that passes, the cables are too slow for
   100 kHz: add the 4.7 kΩ resistors of step 2 on the failing boards and try 100 kHz again (or just keep 50 kHz: it
   still reads about 50 frames a second, enough for recording at 30).
6. Then connect the right arm and run **T** with all 14.
7. Turn each joint by hand while streaming (**S**, stop with **X**): its number must change smoothly, with no jumps.

What the program does for reliability: the two switches share one bus and all 14 sensors have the same address, so
it always turns the other arm's switch off before reading. Each failed read is tried again twice, and if the bus
stays stuck it frees it (9 clock pulses). A sensor that still fails sends −1 for that frame instead of an old number,
and the error count is in every line.

## Step 7: pedals, buttons and e-stop

Design: `robots/mini/model/leader_controls.py` (checks: `python checks/check_leader_controls.py`). The sizes of the
bought parts are **guesses** (sellers differ): when each part arrives, measure it, change the number at the top of
`leader_controls.py` (`FS1`, `GX12`, `BTN`, `LED`, `BUZ`, `ESTOP`) and export again (`python export/export_leader.py`)
**before** printing its part. The FS-1 pocket has 1 mm of room on each side.

**Bought:** 4 FS-1 foot switches (momentary, normally open), a GX12 5-pin socket + plug, 2 m of 6-core cable (a cut
Ethernet cable works), 2 × 16 mm metal push buttons (momentary), 1 WS2812B LED on a small round board, 1 **passive**
12 mm buzzer, a 22 × 30 mm piece of perfboard, 6 × 4.7 kΩ, 6 × 1 kΩ, 1 × 330 Ω, 6 × 100 nF, a 22 mm red mushroom e-stop
(latching, twist to release) with 2 NC contact blocks, 2 × 1.5 m of 2-core 1.0 mm² cable, a WAGO 221-415, 12 stick-on
rubber feet. Prints (`CAD/mini/leader/print_ready_stl/controls/`): 2 pedal modules, the bridge with its wiring box + lid,
the e-stop box + its bottom. 12 more M3 inserts, 4 × M3 × 16, 8 × M3 × 6.

**What each control does**

| Control | Where | Does |
|---|---|---|
| HOLD pedal | left foot, outer | the follower stops copying while you hold it (move your arms freely, let go of the leader) |
| EPISODE pedal | left foot, inner | tap: start a recording, tap again: save it. Hold 1 s: throw it away |
| LIFT DOWN / LIFT UP | right foot, inner / outer | lift moves at a fixed speed while you hold the pedal |
| REST button | case top, left | follower goes slowly to its rest pose |
| HEAD button | case top, right | next head preset (looking at the table, at the hands, ahead) |
| Status light | case top, middle | yellow = no program linked, green = linked, red = recording, blue = on hold, white = going to rest |
| E-stop | desk, right | cuts the power to the follower's servos. Twist to release |

The program on the PC decides taps and long presses; the Pico only sends which inputs are pressed. If the stream
stops for more than 0.2 s, the follower holds still. After HOLD, the follower only moves again once the leader is back
near where it stopped (no jump).

### Pedal tray

![](img/l9_pedals.png)

1. Inserts: 2 in each module's inner rib (the side toward the middle), 4 in the wiring box's corner posts.
2. Bridge between the two modules: 2 × M3 × 16 through each flange into the inserts. Rubber feet in the 12 round
   recesses underneath.
3. Each FS-1 in its pocket, toes forward, its cable out of the heel end, over the back lip and along the channel
   behind the pockets (zip-tie it to the 2 anchors) into the wiring box through the side holes.
4. In the wiring box: every pedal's 2 wires: one to the WAGO (all 4 joined = **GND**), the other to its own core of the
   6-core cable (solder + heat-shrink). The 6-core cable leaves at the front hole; zip-tie it to the anchor inside
   so a pull does not reach the joints. Lid on: 4 × M3 × 6.
5. Other end: the GX12 **plug**. Pins 1 HOLD, 2 EPISODE, 3 LIFT DOWN, 4 LIFT UP, 5 GND (the 6th core is a spare: cut it
   short). Write the pin list on a label inside the wiring box.

Put the tray on the floor in front of the desk where your feet are when you stand at the leader; move it until both
feet find their pedals without looking (the ribs between the pockets tell your shoe where it is).

### In the electronics case (do this together with step 6)

![](img/l8_controls.png)

1. **Top face:** the 2 buttons through their holes, nut inside (REST on the left side when you stand behind the case,
   HEAD on the right). The LED board glued into the round pocket behind the small window, LED toward the window (white
   PLA lets the light through). The buzzer glued into its pocket under the 3 sound holes.
2. **Floor:** the GX12 socket through its hole (from below), nut inside, beside the USB hole.
3. **Input board** on its pad on the floor, 2 more printed clips (as in step 6). For each of the 6 inputs:
   - the switch wire (GX12 pin, or a button leg) → one end of a **1 kΩ** → the Pico pin;
   - a **4.7 kΩ** from the switch wire to 3.3 V (the strip);
   - a **100 nF** from the Pico pin to GND.
   - Pico pins: **GP10** HOLD, **GP11** EPISODE, **GP12** LIFT DOWN, **GP13** LIFT UP, **GP14** REST, **GP15** HEAD.
   - The other side of each button and GX12 pin 5 → GND.
4. LED: 5 V (Pico VBUS) and GND, data from **GP16** through the **330 Ω**. Buzzer: one leg to **GP17**, the other to GND.
5. Copy the new `main.py` onto the Pico. Type **I** and press each pedal and button: its name turns `[CAPITAL]` while
   pressed. At power-up the Pico warns if any input already reads pressed (wiring mistake or a pedal stuck down).
   **L 0 255 0** turns the light green, **B 200** beeps.

### E-stop box (wire it with the power OFF and the supplies unplugged)

![](img/l10_estop.png)

1. 4 inserts in the box's corner posts. The e-stop through the top hole (the notch stops it turning), its 2 **NC**
   blocks clipped on behind.
2. Each follower supply's **+7.5 V** line goes through one NC block: cut the + wire between the supply and that arm's
   servo board, bring both ends into the box through the 2 back holes, one end on each screw of the block. The GND
   wires are not cut. Use 1.0 mm² wire (each arm can draw 6 A).
3. Zip-tie both cables to the anchors on the bottom plate, then the bottom on: 4 × M3 × 6. Screw (or clamp) the ears
   to the desk on your right, where your hand finds it without looking.
4. Test: power on, press the mushroom: both servo boards must go dark. Twist to release: they come back. Test it at
   the start of every session.

The e-stop does not go through the Pico or the PC on purpose: it works even when a program hangs.

## How to use it

**Rest:** when you stop, lower the arms until they hang straight down and let go. To let go in the middle of a task,
hold the **HOLD** pedal first, so the follower stops copying while the arm sinks.

Stand at the desk, close to the post. Hold each handle from the bars' free end, like scissors: thumb through the ring,
4 fingers through the 4 bays of the loop (little finger nearest the claw). Squeeze to close the robot's gripper, spread
your hand to open it. Work in sessions of about 20 minutes with short breaks.
