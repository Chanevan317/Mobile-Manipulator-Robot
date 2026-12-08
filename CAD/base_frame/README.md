# Base frame study (2026-12-07)

**Question:** will an aluminium extrusion frame with a plywood deck work, given that the lift column stands at the
front-right corner and not in the middle?

**Short answer:** yes. Use a 2040 frame with cross rails boxing in the column, 12 mm plywood, an aluminium foot
plate and a 4040 post holding the column (see the Build plan). Strength and stiffness are fine. The real problem is the uneven wheel loads, and they have two cheap fixes:
- **Pivot the rear axle** (a "rocker"), so all four wheels always stay on the floor.
- **Put the battery at the rear-left**, opposite the column.

These numbers come from a computer model, not a real build. Check them on the real base (see "Test on the real base").

![study](preview_base_frame_study.png)

## What was checked

`mobile_manipulator_description/generator/base_frame_study.py` (no simulator; about 9 minutes; writes `results.json` and the picture):

- **Weights:** the lift, arm, camera and tote come from the robot model (URDF). The base is rebuilt from rough part
  weights: 4 wheels with motors 4 kg, battery 4.5 kg, computer and drivers 2 kg, lidar, and the frame itself.
  The whole robot comes to about **23.5 kg**, plus up to 3 kg of products in the tote.
- **Poses:** the arm folded, and the arm stretched out (worst lever) to the front, left, right and back, with the
  lift at the bottom and at the top, and 0.5 kg in the hand.
- **Beam model of the deck:**
  - The plywood is a grid of strips.
  - The extrusions, the C-Beam column and an optional brace are beams.
  - The column foot clamps a 120 × 120 mm patch of the deck, with a 60 × 60 mm hole for the lift motor.
  - Each wheel is a spring.
- **The model checks itself:**
  - The column bending matches the textbook formula (to 0.0001 %).
  - The wheel forces add up to the weight.
  - With a stiff deck, the wheel loads match the hand calculation.

## Options

| | Build | Structure weight |
|---|---|---|
| A | 18 mm plywood only, 5 mm aluminium foot plate | 2.6 kg |
| B | 2040 frame around the edge + 12 mm plywood + foot plate | 3.4 kg |
| **C** | **B + 3 cross rails (2040) boxing in the column and its motor hole** | **4.6 kg** |
| D | C + a 2020 brace from the column's side down to the right edge | 4.9 kg |

## Results

| | A | B | **C** | D |
|---|---|---|---|---|
| 10 N push at the top of the carriage: moves (front / side) | 2.0 / 1.7 mm | 1.8 / 1.5 mm | **1.4 / 1.2 mm** | 1.4 / 1.0 mm |
| ... of which the C-Beam itself bends | 0.1 / 0.5 mm | same | same | same |
| Carriage shift when the arm stretches out (at the top) | 1.3 mm | 1.1 mm | **0.9 mm** | 0.9 mm |
| Safety factor in a rough case (see below), plywood / aluminium | 4.5 / – | 5.7 / 5.8 | **16 / 7.5** | 16 / 7.5 |
| Lightest wheel, arm stretched out, battery in the middle | 9 % | 8 % | **8 %** | 9 % |
| Braking that lifts a rear wheel, arm out front at the top | 1.3 m/s² | 1.4 | **1.3** | 1.3 |
| 3 mm floor bump under one wheel | a wheel lifts | lifts | **lifts** | lifts |

The rough case is: arm out front at the top, 0.5 kg in the hand, 3 kg in the tote, braking at 1.5 m/s², and someone bumping the carriage with 50 N.

What this means:

- **Strength is no problem.** Even plywood alone is strong enough. The frame mainly makes the base stiffer and gives you
  slots to bolt things to (motor brackets, column foot, battery, tote).
- **Stiffness is fine.** About 1–2 mm at the carriage for a firm 10 N push. Most of that is the deck flexing and the robot
  rocking on its tyres, not the C-Beam. The cross rails (C) help most. The brace (D) only helps sideways, sits next to
  the tote and the arm's path, and isn't worth it. Not modelled here: play in the carriage's V-wheels (keep the eccentric
  nuts tight) and the bolts at the column foot.
- **The off-centre column loads the front-right wheel heavily.** When the arm reaches out, the front-right wheel carries up
  to 44 % of the robot and the rear-left only 8 % (19 N). Mecanum wheels need grip on all four wheels to drive straight.
- **A rigid base on 4 wheels can't follow an uneven floor.** A 3 mm bump under one wheel lifts the opposite wheel off
  the floor in every option. A stiffer frame makes this worse, not better.

## Fixes for the uneven wheel loads

From `results.json` → `rocker`; robot about 24 kg, arm stretched out at the top.

| | Lightest wheel | Tips over when braking at |
|---|---|---|
| Rigid, battery in the middle | 19 N (8 %) | 1.7 m/s² |
| Rigid, battery rear-left | 35 N (15 %) | 2.2 m/s² |
| **Rear rocker, battery rear-left** | **38 N (16 %), never lifts on a bump** | **2.2 m/s²** |
| Front rocker (don't) | 9 N | 0.3 m/s² sideways |

- **Rear rocker:** mount the two rear wheels on one beam that pivots on a bolt in the middle of the rear frame rail, so
  it can swing a few degrees. The base then always stands on 3 "points" (the two front wheels and the pivot), so every
  wheel keeps its load on an uneven floor. It doesn't make tipping worse, because the front wheels carry the tipping
  load. A front rocker would be much worse: the heavy column sits at the front.
- **Battery at the rear-left,** opposite the column. It is the heaviest single part (about 4.5 kg), and placing it there
  halves the imbalance.
- **Drive rules:**
  - Fold the arm and lower the lift before driving.
  - Keep starts and stops at 1 m/s² or less.
  - With the arm folded and the lift down, the robot only tips at about 3.6 m/s².

## Build plan (option C, chosen 2026-12-07)

**You don't need any cutting or drilling tools.** Every part arrives cut and drilled. Assembly needs only hex keys, a
screwdriver and a ruler.

Everything is in [`build/`](build/). It is made by `mobile_manipulator_description/generator/base_frame_parts.py`,
which also runs 49 checks on the parts (`build/checks.txt`): every hole sits over a slot, the motor is clear of the
rails, and so on.

![parts](build/drawing_frame_deck_plate.png)

### Changes from the study (found when placing the real parts)

- **The lift motor isn't centred under the column.** It sits under the lead screw, 12.5 mm to the robot's left. The deck
  hole (64 × 64 mm) and the two rails beside it are centred on the motor, which leaves 3.8 mm of clearance all round.
- **The C-Beam's bottom end is 73 mm above the deck.** The motor and end mount below it can't carry the column, so the
  column is held by a **4040 post** (200 mm tall) pressed against the C-Beam's outer face. It is fixed with 4 small
  L brackets in the beam's own T-slots. Nothing on the carriage ever reaches that face.
- **8 mm foot plate (was 5 mm), 4040 post (a 2040 was tried first).** The 2040 post let the carriage lean 2.8 mm sideways
  under a 10 N push, and the 5 mm plate was overloaded in the rough case. Now the carriage moves 1.7 mm toward the front
  and 1.4 mm sideways, and the safety factor is at least 3.2 in the rough case and at least 19 in normal use.
- **The second rear rail sits on the centre line** (R9), ready for the rear rocker's pivot.

### Phase 1: order (nothing here depends on the wheels)

| What | Where to get it | File |
|---|---|---|
| 9 × V-slot 2040 + 1 × 4040, **cut to length by the seller** (±0.5 mm, square ends) | an aluminium profile shop or OpenBuilds-style seller; most cut to length for a small fee | `build/cut_list.csv` |
| Plywood deck, 12 mm birch, 450 × 450 with every hole | a CNC router service (send the DXF; ask for 12 mm birch plywood) | `build/deck_plywood_12mm.dxf`, hole table `build/holes_deck.csv` |
| Foot plate, 8 mm aluminium (5052 or 6061), 160 × 140 with every hole | a laser or waterjet cutting service | `build/foot_plate_aluminium_8mm.dxf`, `build/holes_plate.csv` |
| Brackets, T-nuts, screws | any 3D-printer / CNC parts shop | `build/shopping_list.csv` |

- **Use V-slot extrusions** (the same system as the C-Beam). Then one kind of M5 drop-in T-nut fits everything.
- **The brackets:**
  - "40-series L bracket" means 40 mm wide, with 2 holes side by side on each leg. Used at every rail joint and on the post foot.
  - "20-series L bracket" is the small one. 4 of them hold the post to the C-Beam.
- **The DXF files:**
  - Millimetres, seen from above, origin at the rear-left corner.
  - The deck's motor hole has 3 mm corner radii, so a router can cut it.
  - The bracket holes are slots, so brackets from any maker fit.
- **Check before cutting** that the frame bottom ends up **188 mm above the floor** (deck top at 240 mm, as in the sim).
  That height comes from the wheels and motor brackets. If it differs, tell me: the sim's lift heights would move too.

### Phase 2: after the wheels and motors are chosen

These are designed later:
- The **rear rocker**: a 2040 beam, an 8 mm pivot shaft under rail R9, 2 bearings and a laser-cut pivot plate.
- The **front motor brackets**, on rails R3 and R4.
- The **battery holder**, at the rear-left under the deck.

### Assembly (hex keys only)

1. **Lay out the frame** upside down on a flat table, following `cut_list.csv` and the drawing:
   - R1 and R2 run the full 450 mm across the front and back. Everything else fits between them.
   - Before closing each joint, **drop the T-nuts into the slots**: 4 per 40-series bracket, plus the deck and plate T-nuts in
     the top slots. Put a few extra T-nuts in every slot; you can't add them once the deck is on.
   - Join every rail end with a 40-series L bracket on each side.
2. **Square it:** the two diagonals must be equal (within 1 mm). Then tighten.
3. **Deck:** turn the frame over and lay the plywood on top (the motor hole is at the front-right). Slide the T-nuts
   under the holes and screw the deck down with M5 × 20 screws and washers.
4. **Foot plate:** place it over the motor hole and screw it through the deck into the rails (M5 × 30).
5. **Post:** fix 3 × 40-series L brackets to the post's front, back and outer faces, 10 mm above its bottom end. Stand
   the post on the plate and bolt the brackets down: M5 × 30 into rail R6, and M5 × 35 with nyloc nuts under the deck at
   the other holes.
6. **Lift:**
   - Lower the C-Beam (motor first) through the hole until its **bottom end is 68 mm above the plate**. Cut a scrap of
     wood or print a 68 mm block to rest it on while you work.
   - Push the beam's outer face flat against the post.
   - Fix it with the 4 small L brackets, 2 on each side: one row just above the beam's bottom end and one row at the
     top of the post.
7. **Check with a ruler and level:** the C-Beam is upright both ways, and its bottom end sits 73 mm above the deck.

## Test on the real base

1. Put each wheel on a kitchen scale (or one wheel at a time, with the others on blocks the same height). Check the
   loads with the arm folded and with the arm stretched out. All four should be at least 30 N.
2. Lift the carriage to the top. Push it with 10 N (1 kg on a string over a pulley) toward the front, then toward the
   side. It should move 2 mm or less.
3. Put a 3 mm shim under each wheel in turn and check that no wheel spins freely.

## Limits of the model

- The weights of the wheels, motors, battery and computer are guesses. The tyre stiffness (200 N/mm down, 50 N/mm
  sideways) is also a guess.
- The plywood and the frame are modelled as separate layers, not glued together. The real base is a bit stiffer.
- The bolts at the column foot and the 73 mm of spacers under the C-Beam are treated as rigid.
- This is a static model. Fast starts and stops on a real floor will add some bouncing.
- Not tested in Isaac. The URDF base is still one 19 kg box with four rigid wheels.
