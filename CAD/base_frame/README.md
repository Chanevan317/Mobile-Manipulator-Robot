# Base frame study (2026-12-07)

**Question:** will an aluminium extrusion frame with a plywood deck work, given that the lift column stands at the
front-right corner and not in the middle?

**Short answer:** yes. Use a 2040 frame with cross rails boxing in the column, 12 mm plywood and an aluminium foot
plate. Strength and stiffness are fine. The real problem is the uneven wheel loads, and they have two cheap fixes:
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

## Recommended build

1. **Frame:**
   - 2040 around the 450 × 450 edge, standing on its 20 mm side (40 mm tall).
   - 3 cross rails: two along x at y = −0.172 and −0.072 m, and one along y at x = 0.095 m, around the column's motor hole.
   - Corner brackets at every joint.
2. **Deck:**
   - 12 mm birch plywood, screwed into the extrusion slots about every 100 mm.
   - Cut a 60 × 60 mm hole for the NEMA 23 under the column.
3. **Column foot:**
   - A 5 mm aluminium plate (about 120 × 120 mm) on the deck.
   - Bolt the C-Beam end mount and angle brackets through the plate, the plywood and the cross rails.
4. **Rear rocker:** the rear wheels' motor brackets on one 2040 beam that pivots on an M8 bolt in the middle of the rear rail.
5. **Battery** at the rear-left, under the deck.

Shopping list: [`bom_option_C.csv`](bom_option_C.csv) (option C was chosen by the user on 2026-12-07).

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
