# Mini robot: bill of materials

Everything to build the mini robot (two arms, torso, head) and its leader station. Made by `robots/mini/export/make_bom.py`
from the `fasteners.csv` / `print_list.csv` files in `CAD/mini_*`: run it again after a CAD change.
Status: **have** = you said you have it, **buy** = order it, **check** = not confirmed, count what you have.
A spreadsheet version is in `bom.csv`.

## 1. Bought parts

| Item | Qty | For | Status | Note |
|---|---|---|---|---|
| Feetech STS3215 C001 servo (7.4 V, 1.9 N m) | 14 | robot arms (x 2) | have | 7 per arm (shoulder pitch in the torso block) |
| 6808-2RS bearing 40 x 52 x 7 | 12 | robot arms (x 2) | have (16) | 2 shoulder pitch, 2 shoulder roll, 2 elbow per arm; 4 spare |
| 3-pin servo cable, 30 cm | 4 | robot arms (x 2) | buy | the 2 hops through the hollow hubs per arm; every other hop = the stock 20 cm cable |
| HD USB Camera, 32 x 32 mm board (~87 deg lens) | 2 | robot arms (x 2) | check (need 2) | wrist cameras; the calibrated one + one more of the same model |
| USB cable for the wrist camera, >= 1 m, thin (~3 mm) | 2 | robot arms (x 2) | check | runs with the servo cables to the torso hub |
| rubber pad 12 x 16 x 1.5 mm | 4 | robot arms (x 2) | buy | finger pads (cut from a sheet) |
| Feetech STS3215 C046 (pan) + C044 (tilt) | 2 | head | have | low-gear versions; IDs 8 / 9 on the head board |
| Orbbec Gemini 2 depth camera | 1 | head | have |  |
| 90 deg USB-C cable (plug pointing down at the camera) | 1 | head | buy | a straight plug hits the column when the head turns |
| Waveshare Bus Servo Adapter (A) | 3 | torso | check | one per arm + one for the head (separate buses) |
| Mean Well GST60A07-P1J, 7.5 V 6 A, 5.5 x 2.1 mm plug | 2 | torso | buy | one per arm board (one arm can draw ~6 A) |
| 5 V DC adapter, >= 2 A, 5.5 x 2.1 mm plug | 1 | torso | buy | head servo board |
| 90 deg USB-C cable (board end) | 2 | torso | buy | arm servo boards (plug points down into the channel) |
| short USB-C cable (~30 cm) | 1 | torso | buy | head servo board -> USB hub |
| 90 deg 5.5 x 2.1 mm DC adapter, male -> female | 2 | torso | buy | arm boards |
| USB 3 hub, 4 ports, with its own power input, <= 80 x 25 x 12 mm | 1 | torso | buy | 2 wrist cameras + Gemini 2 + head board; powered, the Gemini 2 may drop out on a passive hub |
| double-sided foam tape | 1 | torso | check | USB hub on the torso floor |
| C-Beam XLarge 1000 mm linear actuator (lift) | 1 | torso | have | carriage plate holds the torso; measure its M5 hole spacing (see CAD/mini/torso) |

## 2. Leader station electronics and parts

| Item | Qty | Status | Where |
|---|---|---|---|
| L bracket, 20-series cast aluminium (20 x 20 x 20, one 5.5 mm hole per leg) | 4 | buy | under the foot plate, one per post face; side 2 hold the post (knobs), front / back 2 are stops |
| rubber band / O-ring (~ID 12-15) | 4 | buy | return spring: finger post -> hand ear post, one per side; pick one that opens the jaws gently (~1 N) |
| AS5600 encoder board (common 23 x 23 module) (23 x 23 (measured 2026-12-29)) | 14 | buy | one per joint + the pinch; DIR wired to GND; holes ~16 mm apart |
| diametric magnet 6 x 2.5 | 14 | buy separately (6 mm dia x 2.5 mm, DIAMETRIC: N-S across the disc, not axial) | spigot tips + crank_a stub; bought separately (press fit in a 6.2 x 2.6 hole) |
| TCA9548A I2C mux module (32 x 21 ASSUMED) | 2 | buy | one per arm (0x70 / 0x71), in the case, 2 clips each |
| Raspberry Pi Pico / Pico 2 (no Wi-Fi) (51 x 21) | 1 | buy | in the case, 4 x M2 x 6; micro-USB down through the floor |
| AMS1117-3.3 module (25 x 11 ASSUMED) | 1 | buy | 3.3 V for the 14 encoders + muxes, from the Pico VBUS (5 V); 2 clips |
| perfboard strip (2 x 15 holes (42 x 10)) | 1 | buy | 3.3 V / GND bus for the 14 encoder cables; 2 clips |
| micro-USB cable | 1 | buy | Pico to the PC, down the post |
| 4-core cable, 26-28 AWG, outer dia <= 3.0 mm | 14 | buy | one per encoder, inside the link channels to the case (~4.5 m per arm) |
| 2020 extrusion, stock length (no cutting) | 1 | buy | the post |
| C-clamp, 2-3 inch, throat >= 50 mm | 2 | buy | foot ears to the desk |
| USB foot pedal, HID keyboard type (plug and play), must report press AND release (one 3-pedal unit + 1 single, or 4 singles) | 4 | buy | HOLD, EPISODE, LIFT DOWN, LIFT UP; into the PC (USB) |
| 22 mm mushroom e-stop in its own box, latching (twist to release), 2 NC contacts (or 1 NC + an extra NC block) | 1 | buy | on the desk: cuts the 7.5 V lines of both follower supplies |
| 2-core cable, 1.0 mm2 (18 AWG) | 2 | buy | each supply's 7.5 V + line through the e-stop and back |

## 2b. Lift bench stand (`CAD/mini/stand`)

| Item | Qty | Status | Where |
|---|---|---|---|
| steel L bracket, heavy duty with gusset (100 x 100 x 30, 3 mm) | 4 | buy (confirmed) | 2 behind the pillar, 2 in front right of the cradle |
| plywood 18 mm, cut by the shop (600 x 700 + 147 x 260) | 1 | buy locally, cut by the shop | the sheet + the pillar (ask the shop to drill the pillar's 4 holes) |
| rubber mat / anti-slip sheet (~600 x 700) | 1 | buy | under the sheet |

## 3. Screws, inserts, nuts

| Fastener | Arms | Torso | Head | Leader | Stand | **Total** | Status |
|---|---|---|---|---|---|---|---|
| M3 heat-set insert (your kit, 5.0 mm OD, 5.7 mm long) | 74 | 2 |  | 50 |  | **126** | have (kit): count, buy a 100 pack if < 200 |
| M5 heat-set insert (7 mm OD, about 8 mm long) |  | 4 |  |  |  | **4** | buy |
| M5 fender washer (20 mm outside) |  |  |  | 4 | 4 | **8** | buy |
| M5 x 60 hex-head bolt (DIN 933) + M5 drop-in T-nut (20-series slot) |  |  |  | 2 |  | **2** | buy |
| M5 hex nut |  |  |  | 4 |  | **4** | buy |
| M3 x 6 socket head (DIN 912) | 120 |  | 12 | 4 |  | **136** | have (servo boxes): count them |
| M3 x 8 socket head (DIN 912) |  |  |  | 4 |  | **4** | buy |
| M3 x 10 socket head (DIN 912) |  | 2 | 2 | 24 |  | **28** | buy |
| M3 x 12 socket head (DIN 912) | 12 |  |  |  |  | **12** | buy |
| M3 x 16 socket head (DIN 912) |  |  |  | 8 |  | **8** | buy |
| M3 x 20 socket head (DIN 912) |  |  |  | 10 |  | **10** | buy |
| M3 x 25 socket head (DIN 912) | 18 |  |  |  |  | **18** | buy |
| M5 x 16 socket head (DIN 912) |  | 4 |  |  |  | **4** | buy |
| M5 x 25 socket head (DIN 912) |  |  |  | 4 | 4 | **8** | buy |
| M2 x 6 self-tapping (Phillips, like the SO-100 servo case screws) | 52 | 4 | 4 | 40 |  | **100** | check (servo boxes have some), else buy |
| M2 x 8 self-tapping (Phillips, like the SO-100 servo case screws) | 8 |  |  |  |  | **8** | buy |
| M5 drop-in T-nut (20-series slot) |  |  |  |  | 4 | **4** | buy |
| M5 x 10 socket head + M5 drop-in T-nut (20-series slot) |  |  |  | 2 |  | **2** | buy |
| 1/4-20 UNC x 5/16" (8 mm) camera screw |  |  | 1 |  |  | **1** | buy |
| M5 washer |  | 4 |  |  |  | **4** | buy |
| wood screw 4.5 x 16 mm, pan head |  |  |  |  | 20 | **20** | buy |

Buy about 10 % extra of every screw and insert (they get lost or strip). Where each one goes: the `where` column of
each `fasteners.csv`.

## 3b. Optional: static head (`CAD/mini/head_static`, instead of the pan / tilt head)

Only if you build the static head (page 4b). It reuses the head's camera fork and camera; the pan / tilt servos stay unused.

| Item | Qty | Status | Where |
|---|---|---|---|
| M2 x 6 screw (servo case type) | 2 | have (servo kit screws) | anchor from below into its 2 floor holes (the pan servo's 2 lower screws, same holes) |
| M2 x 4-20 screw | 2 | have | neck plug down into the anchor's 2 inserts (heads sit inside the plug; any M2 from 4 mm) |
| M2 x 4-8 screw | 2 | have | static neck foot down its 2 channels (~20 mm deep: thin screwdriver) into the 2 insert sleeves |
| M2 heat-set insert | 4 | have | 2 in the anchor top + 1 in each insert sleeve (holes 3.2 mm; inserts up to 4 mm long) |
| M3 heat-set insert | 8 | have | the 4 ring halves, 2 each, from the flat side with the wide hole mouths |
| M3 x 12 SHCS | 8 | have | camera fork onto the static neck through the curved slots into the ring inserts (M3 x 6 is too short here) |
| print 01_anchor.stl | 1 | print | dummy pan servo: goes in the torso sleeve instead of the pan servo (~32 g PLA+) |
| print 02_neck_static.stl | 1 | print | foot + riser + tilt-axis cylinder with curved slots + ring slots (camera 30..70 deg down) + angle dial (~39 g PLA+) |
| print 03_tilt_ring_half.stl | 4 | print | insert ring half: 2 per end, 2 M3 inserts each (the fork screws go into them) (~1 g PLA+) |
| print 04_neck_plug.stl | 1 | print | plug in the torso top hole, screwed onto the anchor; holds the neck (M2 screws 4..8 mm) (~7 g PLA+) |
| print 05_insert_sleeve.stl | 2 | print | insert sleeve: hex tube up through the plug, M2 insert at its top, flange under the plug (~0 g PLA+) |

## 4. Filament (rough)

| Material | Grams | Used for |
|---|---|---|
| PLA+ | ~2335 | everything that is not a gear or a fingertip (robot, torso, head, leader) |
| PETG | ~213 | every gear, pinion and gear sector (100 % infill) |
| TPU 95A | ~33 | the 4 Fin Ray fingertips |

PLA+ at 4 walls / 15 % cubic, so the real weight can be off by ±30 %: weigh one printed part to correct.

## 5. Later (robot on its lift / base, not needed on the bench)

- drag chain 15 x 30 mm, ~0.7 m: lift cable (24 V + one USB) beside the column; bracket is printed (torso part 04).
- lift stepper driver + 24 V supply / battery: the C-Beam NEMA 23 (not designed for the mini yet).
- foot / base for the lift column: fixed foot or the EasyMech chassis: someone else's scope.
- Jetson (or the PC): runs the policy; the bench build uses the PC.
