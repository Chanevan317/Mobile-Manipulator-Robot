# Mini torso: print files

Made by `robots/mini/export/export_torso.py` from `robots/mini/model/build_mini.py`. Do not edit the STL files by hand: change the
code and run `python export/export_torso.py` again (from `robots/mini`).

## What to print (Bambu A1, 256 x 256 x 256 mm: every part fits)

| File | Qty | Size (mm) | Lay it on the bed | Support |
|---|---|---|---|---|
| `01_torso_shell.stl` | 1 | 162 x 170 x 92 | as in the file: **flat back face down** | no (the slicer may want a few mm2 at two 4 mm screw holes) |
| `02_shoulder_block_left.stl` | 1 | 132 x 87 x 60 | as in the file: **on its side** (outer face down). Stronger this way. | yes, inside the gear slot (support is OK here: one piece keeps the two bearing seats in line) |
| `03_shoulder_block_right.stl` | 1 | 132 x 87 x 60 | as in the file, on its side | yes, as the left one |
| `04_chain_bracket.stl` | 1 | 30 x 30 x 56 | as in the file | no |
| `05_waveshare_plate_SO101_x3.stl` | 3 | 51 x 42 x 8 | flat | no |

Material **PLA+** (only gears are PETG), same profile as the arm (0.2 mm, 4 walls, 15 % infill). About 550 g for all of it.
PLA+ shrinks less than PETG and warps less, which helps the big shell.
The shell includes the window frame and the pan-servo holder (one part).

**Changes 2026-12-22 (everything prints without support):**
- Shell: flat back face; front window wider (to ±79.5 mm, 4 mm corners) and a 39° chamfer under the whole top rim;
  a ramp behind the lower front lip; teardrop shapes for the shoulder holes, the neck hole and the spare bosses; side
  windows with a pointed front edge.
- Pan servo holder rebuilt: the old one held the servo upside down in a closed box (no way in). Now the servo goes in
  from below ~1 cm in front of its place and slides back onto a floor under its back end (a small gap in the top wall
  in front of the neck hole lets the horn pass); 4 x M2 x 6: 2 from above, 2 from below.
- Front edges (front-top, front-sides) are now square, with a 50 deg chamfer inside the front-side corners: the inner
  rounds there curved toward flat under the print's roof and needed support. The edges running front to back stay round.
- The strip over each shoulder opening stays: it is the top wall's edge flange. Cut away, a 20 N front-back bump on the
  head went from SF 3.6 to 1.2.
- Shoulder block stays ONE piece (a 2-part version without support was tried; user: keep it together, support is fine:
  one part keeps the two bearing seats coaxial). Its servo screw lip is back (a board notch had cut it away), and the
  sleeve has a lead-in at its mouth.
- Shell strength now (`fea_shell.py`): braking SF 16 or more, 20 N bumps on the camera SF 4.5 sideways / 3.6 front-back,
  50 N leaning on it SF 1.0 (the neck flange touches the top at about that force); capacity 66 / 90 / 50 N back /
  sideways / down (before today: 68 / 88 / 54). The two shoulder pinions (20 T, PETG like every gear) are in
`CAD/mini/arm/print_ready_stl/gears/`.

## What to buy (see `fasteners.csv`)

- 4 x M5 x 16 socket head + 4 washers, and **4 x M5 heat-set inserts** (not in the M3 kit; hole 6.4 mm, 10 mm deep).
- 2 x M3 x 10 + 2 M3 inserts (chain bracket).
- 2 x 90 deg USB-C cable and 2 x 90 deg 5.5 x 2.1 mm DC adapter (male to female), one each per ARM servo board.
- Head servo board: a third Waveshare Bus Servo Adapter (A), a 5 V DC adapter (5.5 x 2.1 mm) and a short USB-C cable.

## Build order

1. Melt in the inserts: 2 x M5 in each shoulder block's back plate, 2 x M3 in the left block (chain bracket).
2. Put each shoulder servo, its bearings and gears into its block (build guide page 2).
3. Slide each block in through the front window: low first, then up and out to its side wall. Its back plate lies on the
   shell's back wall.
4. Hold the torso on the carriage plate. From behind the plate, screw 2 x M5 x 16 (with washers) per block through the
   plate holes at z +-30 mm in the outer column of holes, beside the wheels, into the inserts. Use an L hex key
   from the side: the C-Beam is only 1.6 mm behind the plate, so the middle holes can't take a bolt head.
   **The hole spacing is forgiving (since 2026-12-18):** the inserts are 101.5 mm apart (the CAD plate says 100, the
   printed mono holder showed the real holes are 1-2 mm wider). The shell's back-wall holes are slots (±2 mm) and
   each block has 1.5 mm of room toward its side wall and more toward the middle, so the bolts pull each block to
   wherever its plate holes really are (anything from about 96.5 to 104.5 mm apart fits). Start all 4 bolts loosely,
   then tighten.
5. Chain bracket: 2 x M3 x 10 from behind through the shell into the left block.
6. Each Waveshare board on its SO-101 plate, then slide the plate down into the dovetail on the inside of the side wall.
   The DC and USB-C side faces the back. Plug in the 90 deg plugs and run the cables down through the floor slot.
7. Head servo board: on its SO-101 plate, slide the plate (peg down, board on top) from the front onto the raised
   dovetail rail **on the torso floor**, in front of the USB hub, under the shoulder servos. USB-C to the hub right
   behind it; the 5 V DC cable down through the floor slot on its right (-y) side. Power: its own 5 V adapter. The head
   servo cable comes straight down the middle of the torso later (step 8).
8. Pan servo pushed up from below ~1 cm in front of its place (output up, sockets down, body to the back), then slid
   back onto the holder's floor; 4 x M2 x 6: 2 from above (small holes behind the top hole), 2 from below through the floor. Then the head: see
   [`CAD/mini/head`](../head/README.md).

## Checks done (2026-12-18)

- Every part fits the A1. No trapped support (checked for all 6 ways to lay each part).
- The M5 heads behind the plate are clear of the C-Beam, its wheels and the drag chain, and the hex key reaches each one.
- Strength, all with **PLA+** values (E 3200 MPa; 38 MPa along the layers, 19 MPa across them; a constant load
  should stay under 25 % of that or PLA slowly creeps). SF = how many times the load could grow before that spot yields.
  - **Shoulder block** (`fea_shoulder_block.py`, held only round its 2 bolts): normal moves SF 13 or more at the worst
    spot; crash (50 N down on the stretched hand) SF 2.1 at the worst spot, 5 for 99 % of the part; the bolts then pull
    ~460 N per block. **Capacity:** the block could carry 2.6 kg in the hand for hours (creep limit) and ~3.9 kg while
    braking at SF 2; it yields first at ~110 N on the hand (one spot; 99 % of it at ~470 N). The shoulder servo gives up
    far earlier (0.5 kg at stall, ~0.2 kg at the 65 % torque limit): **the servo, not the print, limits the payload**, so no
    extra supports are needed.
  - **Shell + head** (`fea_shell.py`, head 252 g with its pan servo): braking SF 18 or more; the head's weight alone SF 29
    (creep SF 7); 20 N bump on the camera SF 3.6 (front-back) / 4.0 (sideways), the camera mount then moves ~0.5 mm.
    **Capacity at the camera's top edge:** ~68 N back, ~88 N sideways, ~54 N down before the worst spot yields. The worst
    spot is a sharp inside corner where the pan-servo holder meets the new collar under the top wall (voxel FEA
    overstates such corners); 99 % of the shell stays at SF 13 or more even at 50 N down. At about 50 N down the
    neck's flange touches the torso top (0.8 mm gap), so harder pushes go straight into the top wall.
  - **Head** (`fea_head.py`): camera fork SF 9.9, neck SF 4.9 at the worst spot under a 20 N bump; the camera moves
    under 0.07 mm. See [`CAD/mini/head`](../head/README.md).
- Changes made after these checks (2026-12-18): a 6 mm collar under the top wall round the pan hole (spreads the head's
  load); the block mounting accepts a plate hole spacing of ~96.5 to 104.5 mm (slots + 1.5 mm side room, see Build order);
  the M5 heads and the L key stay clear of the C-Beam at every block position.
- Arm clash check unchanged (0 / 120 shoulder poses, 12 / 400 extreme wrist folds). The drag chain is clear at every lift height.
- Head servo board position (2026-12-21): checked the back wall, the floor and the top next to the head with slices of
  the free space (shoulder gears / hubs and the head swept over their ranges) and 1500 random arm poses.
  - Back wall: no. The 42 mm plate does not fit the ~37 mm gap between the shoulder blocks' back plates (the shoulder
    cables run there); under the blocks only 23 mm of height.
  - Top, next to the head: no. The turning head and the shoulders' sweep reach it; arm links hit it in 4-6 / 1500 poses;
    its cables would run outside.
  - Floor, inside: yes. In front of the USB hub nothing comes below 56.8 mm over the floor, so the plate sits on a 10 mm
    rail with its bottom above the front lip and slides out to the front with the cables plugged in. Board top 5.8 mm
    under the shoulder blocks; nothing touches it; 0 arm hits. 4 of the 8 spare bosses are now under the rail; the 4 at
    |y| 20 stay (under the board). The shell still prints without trapped support.
