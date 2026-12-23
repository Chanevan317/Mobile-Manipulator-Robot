# Mini robot: bench stand for the C-Beam lift

Until the robot has its wheeled base, this stand holds the C-Beam lift upright on the floor. Your design (2026-12-23):
a plywood sheet, a short plywood pillar behind the C-Beam held by steel L brackets, and a printed cradle that the NEMA 23
stands in. The column is held at two heights (the cradle at the motor, the pillar bolts higher up), so leaning on the
robot pushes on two points instead of bending a joint at the floor. Made by `robots/mini/lift_stand.py`; tests by
`robots/mini/check_stand.py`.

![the mini on its stand](preview_stand.png)

**The robot stands 17 cm lower than on its future base** (beam bottom 13 cm above the floor instead of 30 cm, because
the motor hangs under the beam). On the bench, lift L equals the sim's lift L − 0.17 m.

## Parts

| Part | Qty | Note |
|---|---|---|
| Plywood 18 mm: 600 × 700 (sheet) + 147 × 260 (pillar) | 1 each | have the shop cut them and drill the pillar's 4 holes, 5.5 mm ([drawing](pillar_drawing.png)) |
| Steel L bracket, heavy duty with a gusset, about 100 × 100 × 30 mm, 3 mm | 4 | 2 behind the pillar, 2 in front on the right of the cradle |
| Wood screw 4.5 × 16 mm, pan head | 20 | 8 brackets to the sheet, 8 brackets to the pillar, 4 cradle to the sheet |
| M5 × 25 socket head + fender washer (20 mm outside) + drop-in T-nut | 4 each | through the pillar into the C-Beam's back slots |
| Rubber mat or anti-slip sheet, about 600 × 700 | 1 | under the sheet |
| `print_ready_stl/01_motor_cradle.stl` | 1 | PLA+, as in the file (floor down), no support |

All are in the whole-robot buy list (`docs/mini_build/bom.md`).

**The pillar is off-centre on purpose.** It sticks out 125 mm to the robot's right of the beam's centre and only 22 mm
to the left. On the robot's base the drag chain and its cables come down behind the left half of the beam, so the
pillar keeps out of that lane. The same pillar is used on the bench. Its 4 holes are 40 mm apart, in the beam's slots at
30 mm right and 10 mm left of the centre ([drawing](pillar_drawing.png)).

**Check your motor first.** The cradle is sized for the plain NEMA 23 in the C-Beam kit's CAD: 108 mm from the beam's
bottom to the motor's bottom end, body 56.4 mm square. A closed-loop motor (encoder on its back) is longer: measure it
and change `MOTOR_DROP` in `lift_stand.py`, then run it again.

## Build

![pillar, brackets and cradle](preview_stand_front.png)

1. Lay the sheet on the rubber mat. Mark the pillar's place and the cradle ([drawing](sheet_drawing.png)).
2. Screw the 4 L brackets to the pillar (bottom edges flush): 2 on its back face, 2 on its front face at the wide (right)
   end, then stand it on the sheet and screw the brackets down. Start each wood screw with a nail or an awl.
3. Put 4 drop-in T-nuts in the C-Beam's back slots: 2 in the slot 30 mm right of the centre, 2 in the slot 10 mm left of
   the centre (seen from behind: the right one is on your right), about where the pillar's holes will be.
4. Set the cradle against the pillar's front face (don't screw it yet). Lower the C-Beam so the motor goes into the
   cradle and stands on its floor, the beam's back against the pillar. Slide the T-nuts to the holes and screw the
   4 × M5 × 25 in from behind, with the fender washers (tighten firmly, but stop before the washers sink into the wood).
5. Now screw the cradle down (4 wood screws). The motor's cable comes out on the robot's right side, through the
   cradle's open slot (24 mm wide, open at the top, so the motor goes in with the cable already on).
6. If the motor moves in the cradle at all, wrap one layer of tape round it. The cradle walls are 50 mm tall: they stop
   below the motor's 4 corner screws, which hang down under its flange.

## Later: the same stand on the robot's base

When the EasyMech base comes, the same pillar, brackets and cradle go on an **18 mm plywood deck, 255 × 260 mm**, bolted
onto the EasyMech's top plate with M5 bolts into T-nuts in its frame rails. This replaces the 4040 post and aluminium
foot plate in `mini.urdf`. With the deck, the beam's bottom sits at 298 mm, 2 mm from the sim's 300 mm, so the robot's
heights match the sim. See it with `python view_mini.py --stand_base`; test it with `python check_stand.py --base`.

![from behind](preview_stand_back.png)

## Tests (2026-12-23, `check_stand.py`)

- **Fit:** the motor body sits in the pocket with 0.3 mm play on every side (cable slot on the right) and stands on the floor rim. Nothing else
  touches: pillar, brackets, cradle against the beam, end mount and coupler. Carriage, torso and head pass the stand
  over the whole lift travel.
- **Robot against the stand** (2,000 random arm and head poses, mostly at low lifts):
  - In 134 poses a hand reaches the sheet. That's the floor, the same reach limit as any floor.
  - In 14 poses (0.7 %) an arm touches the pillar, a bracket or the cradle. All are at bench lifts under 0.1 m (below
    anything the robot can do on its real base), with an arm hanging down beside the column.
  - At bench lifts 0.17–0.45 (sim lift 0–0.28): 4 of 800 poses touch, none reach the sheet.
  - The torso's drag-chain bracket would hit the pillar at the lowest lifts. On the bench there is no drag chain, so
    leave that bracket off.
- **Tipping** (robot 7.7 kg from the URDF, stand about 6.5 kg): the weight stays at least 26 cm inside the sheet's edge
  in every pose. A push at the top of the robot (1.24 m, lift at the top) tips it over at 31 N forward, 36 N back,
  39 N sideways. Don't lean on the top of the lift.
- **Forces** (a 20 N push at the top plus both arms straight forward):
  - the pillar bolts carry 52 N each (an M5 in a T-nut holds over 1,500 N);
  - the cradle walls carry 175 N;
  - the worst wood screw in the sheet carries 140 N, in either direction (about 500 N would pull one out; a 50 N shove
    brings it to 310 N).
- **Cradle FEA** (PLA+, cable slot in the right wall, 50 mm walls): safety factor 9 or more in its weakest spot (the
  slotted wall) with 175 N plus 1.5 × the weight; the wall moves 0.05 mm.
- **Pillar:** bending stress 1.9 MPa in the plywood (safety factor about 13).
- **Movement:** the top of the robot moves about 1 mm under the 20 N push, plus a little give in the screws and
  brackets.

### On the base (`check_stand.py --base`, 2026-12-23)

- Fit: nothing touches the drag chain, its cables, the tote or its posts, at any lift.
- Arms: in 8 of 800 random poses an arm touches the stand, all with an arm hanging low beside the column.
- Tipping (rigid base, about 30.6 kg in all): a push at the top (1.41 m, lift at the top) tips it at 35 N forward, 57 N
  back, 57 N sideways. Braking would need 4.4 m/s² to tip it in the worst pose (the plan is at most 1 m/s²). The
  suspension springs are not modelled.
- Forces: the same as on the bench. The 2 deck bolts on one edge pull 80 N each.
