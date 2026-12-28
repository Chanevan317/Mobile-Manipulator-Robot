# Mini leader arms v2: print files

Two leader arms for teleoperating the mini robot: you move a leader by hand and the follower arm copies it, joint by joint.
Made by `robots/mini/export/export_leader.py` from `robots/mini/model/leader_cad.py`. Do not edit the STL files by hand: change the code
and run `python export/export_leader.py` again (from `robots/mini`). `build_leader.py` makes the sim model (`leader.urdf`) from the same
parts, `view_leader.py` shows it in Isaac Sim next to the robot, and `leader_ergo.py` checks how comfortable it is for a person.

![preview](preview_mini_leader.png)

## How it works

- **A 1:1 copy of the follower arm.** The joints sit in the same places, turn about the same axes and have the same limits
  and names. So each leader angle is sent to the follower as it is, with no conversion (like GELLO and the OpenBot leader).
- **No servos.** Each joint is a printed *knuckle*: a peg (spigot) turns in a cup. A small magnet sits in the peg's tip,
  and an **AS5600 board** (the common 23 × 23 mm module, e.g. xcluma on Amazon) sits behind the cup's 1 mm floor, under
  the magnet. It reads the angle over I2C, 12 bit: the same as the follower's servos. (v2 first used the MT6701 XJX-134
  board from Robu; changed 2026-12-22, user. Same pocket.)
- **v2: real parts** (2026-12-21). Each encoder board lies chip-down in a pocket and a printed **cap** (2 × M2 × 6)
  presses its edges; the cap's hollow takes the solder joints and its rim notch lets the cable out. Every link is a
  designed part with a **cable channel inside**: one 4-core cable per encoder runs from its cap, up through the links, to
  the electronics case in the yoke. Channels are sized for the cables they carry (6 in the shoulder down to 1 at the
  gripper). Between two links the bundle runs along the side of the knuckle with a slack loop (leave about 6 cm per
  knuckle). The friction-screw bosses moved to the free side of each knuckle (in v1 a link body covered one of them).
  **The board size is an estimate: 23 × 23 × 1.6 mm, holes on a 17 mm square, chip in the middle** (shop listings; no
  drawing found): measure one and change `EB_W` in `leader_cad.py` before printing if it differs.
- **Box-beam links** (2026-12-22, user: the thin tubes looked weak). Each link is a rounded box beam (22 × 18 mm at
  the shoulder down to 19 × 15 at the wrist, sized for its cables) along the same hand-routed path as the v2 tubes,
  with the cable channel inside. 3.5–3.9 × the bending strength of the 13–15 mm tubes; each arm 39 g heavier
  (281 → 320 g). No new clashes (same 10 of 400 random poses as the tubes, all handle-to-yoke with the hand curled back).
- **Friction you can set.** Two M3 × 10 screws go through the cup wall. Their tips ride in a groove round the peg: they
  hold the peg in, and turning them in a little makes the joint stiffer. Keep it light (no wobble): the arm's rest
  position is hanging straight down, so it does not need to hold itself up. (A shoulder balance band on a mast over
  the yoke was designed on 2026-12-22 and dropped the same day: not worth the extra parts.)
- **Pico program** `robots/mini/tools/leader_pico/main.py` (MicroPython): reads the 14 sensors and streams them over USB; turns
  the other arm's switch off before every read (all sensors share address 0x36), retries failed reads and frees a stuck
  bus; `T` runs a bus test (errors, noise, magnet strength per sensor). See the build guide, step 6.
- **The gripper is a squeeze handle.** It is the follower's own twin claw: the same two parallelograms and the same
  pair of gear sectors, so the leader's gripper angle equals the follower's. Its encoder (in the front plate) reads crank_a; a cable bridge on the front plate carries its cable to the wrist knuckle. Each claw finger
  carries a **handle bar** running crosswise under the gripper: thumb in one, 4 fingers in the other (below).
  The **thumb ring is on the inner bar** (finger_b, toward your body's middle) and the finger loop on the outer one, as
  a palm-down hand holds it (fixed 2026-12-22: it was the other way round).
  Sized for an adult hand: one bay per finger (20 / 22 / 23 / 23 mm, little finger at the claw end, index at the far
  end), an oval thumb hole (25 x 28 mm), loops 14 mm tall, every edge your skin touches rounded (no sharp rims).
  - The bars stick out on **one side only**, the front-plate side. That is the end that points **up** when the jaws
    point forward, so you never hold the leader from below its wrist. For grasps from above the bars lie flat.
  - Closed, the bars are 46 mm across (outside); fully open, about 90 mm. The two finger parts touch at exactly
    closed (that is the closed stop).
  - **Return spring:** one rubber band or small O-ring per side, from the post on the back of each finger to the post on
    the hand's ear above it. It opens the gripper when you relax. Pick a band that opens it gently (about 1 N at the
    bar); to hold an object, keep a light squeeze.
- **Station:** a yoke holds both shoulders and sits fixed at the top of a 2020 post (stock 750 mm, no cutting).
  Since 2026-12-28 the **post slides through a square hole** in a 14 mm printed foot plate, so you can change the height
  any time with 2 printed knobs and no tools. The spare post hangs below the desk top, in front of the desk edge. Under
  the plate are 4 bought metal L brackets (one per post face), each held by an M5 × 25 that goes down from the top
  (20 mm fender washer on the plate, nut under the bracket). The 2 side
  brackets hold the post: a knob on an M5 × 60 hex bolt into a T-nut in the post. The front and back brackets only touch
  the post. The plate's tongue under the post hangs about 7 cm over the desk's near edge and is stiffened by two ribs;
  the two C-clamps go on side ears that lie fully on the desk.
- **Electronics case** in front of the post, between the shoulders (lid in front, 4 × M3 × 6). Since 2026-12-23 it is
  its own print, screwed onto the yoke's front face (4 × M3 × 8 from inside into inserts), so you can wire it on the
  bench. Inside
  139 × 53 mm and **40 mm deep** (back wall to lid), room to fold the wires in:
  - Raspberry Pi Pico / Pico 2 standing in the middle on 4 standoffs (M2 × 6); its micro-USB comes out of the case floor
    and the cable runs down the post to the PC.
  - 2 × TCA9548A I2C switches (left arm 0x70, right arm 0x71), at the top of each side.
  - **AMS1117-3.3 regulator** (lower left), fed from the Pico's USB 5 V (VBUS): it powers all 14 encoders and both
    switches (about 150–250 mA), so the Pico's own 3.3 V is not loaded.
  - A perfboard strip (lower right) as the 3.3 V / GND bus for the 14 encoder cables.
  - The switches, the regulator and the strip sit on raised pads, each **held by 2 printed clips** (1 × M2 × 6 each,
    8 clips in all): a clip lies on the board's edge and is screwed into a post beside it. Clips work whatever holes
    the board has, and their screw slot takes ±1.5 mm of size spread (sizes assumed 32 × 21, 25 × 11, 42 × 10 mm).
    Undo one clip and a board lifts out on its wires, so you can solder it outside the case. Each arm's bundle comes in through a side wall (zip-tie it to
    the bar inside); each shoulder-pitch encoder's cable comes in through the back wall beside its cap.

## How to stand (checked with `leader_ergo.py`)

**Stand** at the desk, close to the post (your chest about 3 cm from the yoke). Set the yoke so the leader's shoulders are
about **16 cm below your shoulders**; they are then about 16 cm in front of yours. Your arms hang mostly down with the
elbows low, and your wrists stay fairly straight.

- Sitting at a normal 0.75 m desk does not work well. The leader then has to sit higher than your shoulders (its hands
  reach 34 cm below its shoulders, so it needs that much room above the desk), and your wrists bend 40–70°.
- Loosen the 2 knobs under the foot plate and slide the post: it goes up to about 19 cm higher for taller people, and
  at most 3 cm lower (the hanging hands would touch the desk).
- Work in sessions of about 20 minutes with short breaks, as with any leader arm.

What the check found for an average adult (wrist bend: below 15° good, above 45° tiring; upper arm raised: below 20°
good, above 45° tiring), 60 test grasps, never holding the bars from below the wrist (the end held points at most 15°
down):

| Grasp | Wrist bend (median) | Upper arm raised (median) | No comfortable hold |
|---|---|---|---|
| From above (jaws down) | 40° (31 % of grasps over 45°) | 39° | 18 % |
| From the side (jaws forward) | 31° (26 % over 45°) | 32° | 10 % |

Grasps from the side are much better than with the old finger rings (wrist 47°, upper arm 48°, 29 % needed a lean).
Grasps from above lost a little: with the rings the wrist was at 24°, but the forearm was turned 61° palm-down.

## What to print (Bambu A1: every part fits)

Material: **PLA+**, except the two cranks with the gear sectors: **PETG** (only gears are PETG). Same profile as the arm
(0.2 mm, 4 walls, 15 % infill). **Print with supports OFF**: every part was shaped to print without support in the
position of its file (2026-12-23), so keep the files as they are (don't turn them in the slicer):
- The links lie with their peg standing **up**, so the peg comes out truly round. Under the overhangs (the cup on its
  side, the bosses, bends in the beam) a 45° wedge was added automatically; the bores and the cable channels have a
  pointed (45°) roof.
- The hand lies flat on its front face. Small wedges sit under the band ears.
- The fingers stand on their bars, with a wedge under the fork.
- The yoke lies on its back. The post hole has a pointed roof (the clamp screws pull the post against the back face, so
  the front face carries nothing). The case lies on its back wall, open side up.
- The 2 knobs stand on their grip end (the bolt's hex pocket open on the bed), stem up.

If the slicer still shows a few spots, they are tiny (0–25 mm² per part: 0.5 mm wide strips, or short bridges). It may
also show 1 to 3 dots (under 1.5 mm²) a few mm over the bed where a wedge ends: they print fine without support.

| Folder | Parts | Notes |
|---|---|---|
| `print_ready_stl/left_arm/links/` | 01 shoulder, 02 upper_arm, 03 forearm, 04 forearm_lower, 05 wrist, 06 hand, 07 front_plate, 10–11 rockers, 12 finger_a, 13 finger_b (each with its bar), 14 spacer | the right arm's files are its mirror image; **print the spacer twice per arm** |
| `print_ready_stl/left_arm/gears/` | 08 crank_a, 09 crank_b | PETG |
| `print_ready_stl/right_arm/...` | the same, mirrored | |
| `print_ready_stl/station/` | 01 yoke, 02 case, 03 case_lid, 04 foot, 05 cap, 06 case_clip | once; **print the cap 14 times and the clip 8 times** |

Sizes, support left (by the layer check below) and volume per part: `print_list.csv`. About 335 cm³ per arm and
415 cm³ for the station (the wedges added about 25 cm³ per arm): roughly 0.8 kg of PLA+, one 1 kg spool.

## What to buy (`fasteners.csv` has the full list)

- 14 × AS5600 board, the common 23 × 23 mm module (16 with spares; e.g. xcluma on Amazon ₹293 with a magnet, or about
  ₹140 at Quartz Components). Magnets: 6 × 2.5 mm **diametric** (the pegs take this size; most boards include one).
  **Measure a board before printing**: the pocket is 23.6 mm square for a 23 mm board (`EB_W` in `leader_cad.py`).
- 1 × Raspberry Pi Pico or Pico 2 (no Wi-Fi), 2 × TCA9548A module, 1 × AMS1117-3.3 module, a small perfboard,
  a 1.5 m micro-USB cable.
- 4-core cable, 26–28 AWG, **outer diameter 3.0 mm or less** (the channels are sized for it), about 4.5 m per arm.
- 50 × M3 heat-set inserts and M3 screws: 24 × M3 × 10, 10 × M3 × 20, 4 × M3 × 8, 8 × M3 × 16, 4 × M3 × 6.
- 40 × M2 × 6 self-tapping screws (the SO-100 servo case screws): 28 for the caps, 4 for the Pico, 8 for the module clips.
- 4 rubber bands or O-rings (about 12–15 mm inside diameter; buy a mixed pack and try).
- 1 × 2020 extrusion, 750 mm (stock length). 4 × cast-aluminium 20-series L brackets (20 × 20 × 20, hole in the middle
  of each leg). 2 × M5 × 10 (yoke) + 2 × M5 × 60 hex-head bolts (knobs) + 4 drop-in T-nuts; 4 × M5 × 25 + 4 fender washers
  (20 mm outside) + 4 M5 nuts (brackets under the plate).
- Maybe 28 × 4.7 kΩ resistors: only if the AS5600 boards have no I2C pull-ups (build guide, step 2).
- 2 × C-clamps, 2–3 inch, throat ≥ 50 mm (they press the plate ears onto the desk next to its edge).

## Build order (one arm)

1. Melt in the inserts: 2 in each cup's bosses, 5 in the hand's rear plate, 2 in each finger's rear cheek.
2. Press a magnet into each peg tip (and the front stub of crank_a). Test one board alone first (I2C address 0x36,
   smooth angle at 3.3 V). Solder a 4-core cable to each board's back (VCC, GND, SCL, SDA) and a short wire DIR -> GND,
   lay the board chip-down in its pocket, and screw the cap on (2 × M2 × 6) with the cable in the cap's notch. Label each cable (L1 … L7, R1 … R7).
   Thread the cables up through the link channels as you go (tape the ends together and pull with a string).
3. Join the links from the shoulder out: peg into cup, then the 2 M3 × 10 screws until they touch the groove; back them
   off a little until the joint turns with light friction.
4. Gripper: crank_a's back stub into the rear plate, crank_b and the rockers on M3 × 20 pins. Mesh the gear teeth in
   the closed position (both cranks leaning slightly inward). Then the front plate: the 2 printed spacers between the plates at the outer holes, 2 × M3 × 20 through them; then the
   fingers on M3 × 16 pins.
5. Return bands: hook one band over each finger's back post and the post on the hand's ear above it. Squeeze and let go
   a few times: the gripper should open by itself, without snapping.
6. Station: the 4 L brackets under the plate (M5 × 25 + fender washer down from the top, nut under the bracket). Yoke on the post's top end (flush), 2 × M5 × 10 into T-nuts in the post's back slot. Post down
   through the plate's hole; the 2 knobs (M5 × 60 hex bolt in each) through the side brackets into T-nuts in the post's
   side slots; front and back brackets pushed against the post. C-clamps on the plate's two ears, next to the desk edge.
7. Case (on the bench, off the yoke): Pico on its standoffs (USB down, 4 × M2 × 6), switches / regulator / strip on their pads, 2 clips each
   (8 × M2 × 6). Solder the case's own wiring (Pico, regulator, strip, switches) on the bench first. Wiring:
   Pico VBUS → AMS1117 IN, GND common; AMS1117 3.3 V → strip → every encoder's VDD and both switches' VIN; Pico I2C0
   (GP4 SDA, GP5 SCL) → both switches; left switch A0-A2 low (0x70), right A0 high (0x71); encoders on channels 0–6 in
   order shoulder pitch → gripper. Case onto the yoke's front face: 4 × M3 × 8 from inside. Bundles zip-tied to the bars
   inside the side walls. Lid on (4 × M3 × 6).

## Checks done (2026-12-21, box beams 2026-12-22)

- Support-free shapes (2026-12-23): the wedges added no contact (65 of 1,500 random poses touched something, the same
  poses as before). All of those have the hand curled back (elbow beyond about -90°, wrist pitch beyond about -80°),
  with a handle bar against the case, the post or the other hand. The zero pose is clear.
- Sliding post (2026-12-28): post, plate, brackets, knobs, yoke and desk touch nothing (knob grips 2 mm from the plate
  edge, knob stems 2 mm inside the brackets' side webs). The post no longer sticks up above the yoke, so the old
  overhead post contacts are gone; the remaining contacts all have a hand curled back onto the post or the torso.
- Foot plate (2026-12-28, `robots/mini/checks/fea_foot.py`, voxel FEA in PLA+, 2 mm voxels): the post presses on the
  plate's hole wall and, 21 mm lower, on the bracket on the other side, which pries on its screw. The metal brackets
  are left out and the plate is held only where the C-clamps press, so the real plate is stronger. Leaning 20 N on the
  shoulders in any direction: safety factor 2.5 or more at the single worst point (where a bracket's corner presses up
  under the plate; the model puts that load on a thin strip) and 17 or more over 99 % of the plate; the shoulders move
  0.3–0.9 mm (plus 1.7 mm from the post bending). A hard 50 N shove: 1.2 at the worst point, 6.7 over 99 %. Its own
  weight: far below the creep limit. The first version, with nuts pressed into pockets, crushed the pocket floor at a
  50 N shove (0.7), so the bracket screws now go down from the top with fender washers.
- Kinematics: the leader's hand frame equals the follower's in 1,000 random poses; all 24 joints (arms + grippers) have
  the follower's axes, tilts and limits.
- Gripper: no part touches another over the whole stroke (gear sectors, bars, ears and band posts). The band shortens
  from 37 mm to 15 mm (post to post) as the gripper opens, so it pulls it open over the whole stroke.
- v2 parts: no clash in 1500 random pose pairs (both arms and both grippers at random within the joint limits): every
  link against every other link of its arm (adjacent ones too), against the yoke, the case and the caps, and the two
  arms against each other.
- Case v3 (2026-12-22, 40 mm deep + clips): no clip touches another part; a screwdriver reaches every Pico screw
  (3 mm shaft) and every clip screw (6 mm shaft) straight through the open front; nothing is in front of the lid with
  the arms hanging or swung out. In 1,500 random poses the arms touch the case in 26 (11 with the old 26 mm case and
  the new handles), all with the hand curled back to the chest; in 19 of them the follower would hit its own body
  anyway, so the deeper case blocks only 7 (0.5 %).
- Print (2026-12-23): every part watertight. Support checked layer by layer, like a slicer (`robots/mini/checks/printable.py`):
  each 0.2 mm layer must stand on the one below grown by 0.2 mm (45°); bridges up to 20 mm and ledges up to 1 mm count
  as printable. Left over: 0–25 mm² per part (strips thinner than a nozzle line). Before: 100–1,000 mm² per link and
  8,200 mm² on the yoke.
- Comfort, **v1 grip only** (the numbers below and the table above are for the old palm-on-a-bar grip; the thumb ring
  + finger loop is not in the comfort model yet): a model of an adult arm and hand holds the bars (palm on one, 4 fingers
  round the other, the hand may sit up to 30° diagonal on them). For each test grasp it tries every way the leader
  can reach it (including the gripper turned 180°) and picks the most comfortable arm position that does not run into
  the leader, the station or the desk. Results are in the table above.
  With the shaped grips (palm on either bar): top grasps wrist 40°, 18 % with no comfortable hold; side grasps wrist
  31°, 10 %; the same as the plain bars. Palm always on one bar: top wrist 62° (palm on a) or side upper arm 77° (on b).
- Isaac Sim (`view_leader.py`): the follower follows the leader within 3.2°. A standing operator holding the bars reaches
  every frame of the demo.
- Not checked yet: the real fit of the peg in the cup (0.2 mm play), the friction screws, the band force, how the grips
  feel in the hand (print one finger pair first), the AS5600 board's real size and its readings at 3.3 V, and
  threading 6 cables through the shoulder's channel. Print one knuckle and the gripper of one arm first and try them before
  printing the rest.
