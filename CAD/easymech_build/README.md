# EasyMech robot: build package

This folder has everything we add to the bought **EasyMech Independent Suspension Shock Absorber Chassis**
(Robu SKU 1363935) to make the one-arm robot from the sim (`prototype_mono_easymech`). Every size comes from the same
numbers as the sim model, so the real robot matches the sim.

Make the files again after any change (about 1 minute):

```bash
cd mobile_manipulator_description/generator
python3 easymech_build.py ../../CAD/easymech_build
```

![where everything goes](layout_1_overview.png)

## 1. Where things go

| Part | Where | How it is made |
|---|---|---|
| Foot plate + 4040 post | front-right corner of the top plate; the C-Beam stands on the post | plate: laser / waterjet cut; post: cut to length by the seller |
| Electronics box (P2 + lid P3) | front-left of the top plate, next to the column; its front-left corner is cut out for the lidar | 3D print, PETG |
| 2 lidars on plates (P1) with a guard roof (P5), print 2 each | centred on the front-left and rear-right **corners of the top plate**, above the wheels | plate: 3D print, PETG |
| Tote with a slanted back board | rear two thirds of the top plate, 50 mm in from the right edge (room for the rear lidar and its guard) | 6 mm plywood, CNC cut |
| Battery | under the top plate, at the rear | bought (not chosen yet) |
| Motor drivers, fuses, power converters | under the top plate, in front of the battery | bought with the base |
| 2 rigid struts (P4) | in place of the 2 **front** shocks | 3D print, PETG |

![under the top plate](layout_2_under_top_plate.png)
![top view](layout_3_top.png)
![front view](layout_4_front.png)

**Lidar view:** like most warehouse robots, the robot has two lidars at **diagonal corners**. Each sits on its own frame
corner, on the top plate, **above the wheels** (scan plane 206 mm over the floor), so the wheels never block them. Each
lidar sees about **270°**, along both faces of its corner; together they see **the whole circle** (100 % at 0.5, 1 and
2 m) and nothing next to the robot is blind. Navigation software merges the two scans into one. Things lower than about
20 cm (a box on the floor) are under the scan plane: a front camera or bumper covers that later.

**Robot size:** 0.58 m wide (wheels). Each lidar plate sticks out 40 mm past its frame corner (the lidar 38 mm).
Shelf docking is almost the same as without lidars: one stop is 3 cm farther away. The tote is 330 mm wide outside (was
380), about 19 L usable (was 22).

**Lidar guard and forbidden zone:** a printed roof (P5) sits 5 mm over each lidar, on one post on the side that faces the
robot (that direction is already blocked by the box or the tote, so the post costs no view). The arm is not allowed near
the lidars: the software keeps it out of a box 3 cm round each lidar and its guard, from the floor to 3 cm over the roof.
The planner plans round these boxes, and any command that would move the arm into one (planner, teleop or a trained
policy) is not sent: the arm stops (`scripts/common/keepout.py`).

## 2. Check before you order

1. **Chassis rails.** The foot plate bolts into three 2020 rails of the top frame: the **front rail**, the **cross
   rail 100 mm behind it**, and the **right side rail**. Check on the chassis (or the Robu assembly guide) that the
   cross rail really is 100 mm behind the front rail. If not, tell me the distance and I'll move the holes.
2. **Shock size.** Measure a front shock: eye-to-eye length (the struts are 98 mm), bolt size (the struts take M4) and eye
   width (the struts are 8 mm thick). Tell me if any of these differs.
3. **Post brackets.** Buy the two 40-series L brackets first. The foot plate has slots for bolts **20 mm** from the post
   (±6 mm of play). If the bracket's holes are elsewhere, tell me and I'll move the slots.
4. **C-Beam bottom height.** The beam's bottom end must be **293 mm** above the floor. That is the post height (252 mm)
   standing on the plate. Measure your C-Beam's motor and end mount: the motor must clear the foot plate (the sim
   has 9 mm).
5. **Lidar plate spot.** Each plate lies on a top-plate corner (front-left and rear-right) and bolts into the **side
   rail's top slot**, 205 and 228 mm from the chassis middle (front-left: in front of the middle; rear-right: behind
   it). Check that no top-plate screw sits there (the plate would rock on its head).

## 3. What to order

The full list with quantities is in `shopping_list.csv`.

- **Laser / waterjet service:** `foot_plate_aluminium_8mm.dxf`, 8 mm aluminium (5052 or 6061), 1 piece.
  Hole positions: `holes_foot_plate.csv` and `drawing_foot_plate.png`.
- **CNC service:** `tote_plywood_6mm.dxf`, 6 mm birch plywood: 2 side walls, front and back wall, floor, back board,
  2 ribs (`tote_panels.csv`, `drawing_tote_panels.png`).
- **Extrusion seller:** one V-slot 4040 piece, 252 mm, square ends.
- **Hardware:** L brackets, M5 T-nuts and screws (see the list).
- **Print yourself** (`print/`, PETG, 0.2 mm, 4 walls):

| File | What | Size (mm) | Notes |
|---|---|---|---|
| `P1_lidar_plate.stl` | corner lidar plate, **print 2** | 120 × 80 × 8 | flat, 30 % infill |
| `P5_lidar_guard.stl` | lidar guard roof + post, **print 2** | 96 × 92 × 51 | roof down as exported, 30 % infill |
| `P2_electronics_box.stl` | electronics box | 137 × 230 × 82 | open side up, 15 % infill |
| `P3_electronics_box_lid.stl` | lid | 137 × 230 × 6 | top face down |
| `P4_front_strut.stl` | front strut, print 2 | 112 × 14 × 8 | flat, **100 % infill** |

![foot plate](drawing_foot_plate.png)
![tote panels](drawing_tote_panels.png)

## 4. Tools

- Hex keys 2.5 / 3 / 4 mm, a small spanner (8 mm for M5 nuts)
- **A hand drill with a 5.5 mm bit.** The foot plate and the box bolt **through the EasyMech top plate** (3 mm
  aluminium), so the top plate needs holes. Drill them through the foot plate's own holes, using it as a template.
  This is the only drilling in the build. Without a drill, the box can be held with 3M Dual Lock tape instead.
  The foot plate's 9 holes still have to go through the top plate (or a service can cut a new front top plate with them).
- Soldering iron for 4 M3 heat-set inserts (box corners)
- Wood glue and masking tape for the tote

## 5. Assembly

1. **Chassis.** Build it as in the Robu guide, but fit the **2 printed struts (P4)** in place of the 2 front shocks,
   with the same bolts. The heavy column sits at the front-right; springs there would let the robot sway.
2. **T-nuts.** Before the top plates go on, drop M5 T-nuts into the rails' top slots where the foot plate holes 1–5
   and the rear-bracket slots 6 and 8 will be (front rail ×2, cross rail ×4, right side rail ×1). Add 4 more in the
   front and cross rails' top slots for the box. For the lidar plates, put 2 T-nuts in the top slot
   of the left side rail, 205 and 228 mm in front of the middle, and 2 in the right side rail, 205 and 228 mm behind it.
3. **Top plates.** Fit them as in the guide. Take out any top-plate screw that would sit under the foot plate or the
   box: the plate would rock on its head, and our bolts hold the top plate there instead.
4. **Foot plate.** Put it in the front-right corner, flush with the frame's front and right edges. Drill the top plate
   through holes 1–9 (5.5 mm). Bolt holes 1–5 with M5 × 20 + washer into the T-nuts.
5. **Post.** Stand the 4040 post on the plate (`drawing_foot_plate.png`, red square), touching nothing yet. Bolt the
   rear L bracket (slots 6 and 8, M5 × 20 into the cross-rail T-nuts). Bolt the front L bracket (slots 7 and 9,
   M5 × 25 with a washer and nyloc nut under the top plate; reach in from the open front bay). Fix both brackets to
   the post with M5 × 10 into T-nuts.
6. **C-Beam.** Lower it next to the post, motor down, with its **closed face** (no carriage) against the post.
   Its bottom end must be **293 mm** above the floor. Fix it with 4 small (20-series) L brackets, 2 near the bottom
   and 2 near the post's top, one on each side of the post. Check with a level that it is straight both ways.
7. **Lidars.** Screw each lidar onto its plate's disc **from below first** (the 4 slots fit most small lidars; the
   screws can't be reached once the plate is on). Lay one plate on the **front-left** corner of the top plate and the
   other, turned round, on the **rear-right** corner, the lidar centred on the corner. Drill the top plate through the
   plate's 2 holes (5.5 mm) and bolt with 2 × M5 × 16 each into the side-rail T-nuts. Check the lidar is level, and point
   its cable exit toward the chassis. Then put the guard (P5) on: press an M3 heat-set insert into the plate's small
   hole beside the lidar (an M3 × 6, flush with the plate top), stand the guard's post on it and screw it down with an M3 × 55 through the roof. The roof must
   not touch the lidar (5 mm gap).
8. **Under the top plate.** Battery at the rear, drivers / fuses / converters in front of it (`layout_2`).
9. **Electronics box.** Press 5 M3 heat-set inserts into the corner posts. Put the box front-left, next to the column,
   and bolt its floor (4 × M5 × 12 into the rail T-nuts, or Dual Lock). The cable openings face the column and the
   front. Lid: 5 × M3 × 12. Its cut-out corner goes round the front-left lidar.
10. **Tote.** Glue the panels (finger joints, tape while it dries), then glue the 2 ribs against the side walls at the
    back and the back board on top of them. Stick 4 rubber feet (10 mm) underneath, and put it on the top plate
    behind the column, flush with the left edge (its right wall then sits 50 mm in from the right edge, beside the
    rear lidar), with Dual Lock.
11. **Cables to the carriage.** Run power, USB and the servo bus in a drag chain (10 × 20 mm) from the box up the
    column to the carriage. Its brackets are made once the carriage is assembled.
12. **Arm:** on the mono holder, as in `../mono_holder/`.

## 6. Check when done

- The C-Beam is straight, and the carriage runs the whole travel without touching the post or its brackets.
- The lift motor doesn't touch the foot plate.
- The robot stands level on all 4 wheels with the arm folded, and doesn't rock when you push the column top.
- Both lidars spin freely and stand level, with nothing on the robot at their height except the electronics box and the tote.
- Then measure the real heights and weigh the robot, and I'll update the sim to match.

## 7. Still guessed

- Battery and computer size: the box is sized for a Jetson AGX Orin dev kit, a stepper driver and a USB hub;
  the battery space for 230 × 140 × 80 mm.
- The lidar model (any small lidar up to Ø80 mm fits the plate's disc).
- The EasyMech's inner rail positions and the shock size (section 2).
- In the sim the chassis is rigid (no springs) and its masses are estimates.

`checks.txt` lists the geometry checks of this package: hole clearances, part gaps, lidar view, print size.
