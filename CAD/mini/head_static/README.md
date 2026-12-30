# Mini static head: print files

A head with **no servos**: the Orbbec Gemini 2 looks straight ahead, **30° to 70° down, set by hand** (50° normal), read
on an angle dial. It goes on the **same torso** as the
pan / tilt head (nothing on the torso changes), and you can swap between the two at any time.

Made by `robots/mini/export/export_head_static.py` from `robots/mini/model/head_static_cad.py`. Do not edit the STL files
by hand: change the code and run `python export/export_head_static.py` again (from `robots/mini`).

![static head](preview_head_static.png)

## How it works

- **Anchor (`01`)**: a plain printed block with the same outside shape as the pan servo. It goes into the torso exactly
  where the pan servo goes, the same way, and takes the same screws. Because it is a block, it cannot turn.
- **Static neck (`02`)**: sits flat on the torso's top. Two long M2 screws go down through it and the torso's top wall into
  the anchor. On top, a short round bar takes the **camera fork from the pan / tilt head** (`CAD/mini/head`,
  `02_camera_fork`), with the camera still on it. The fork bolts on with 8 × M3 × 10 through **curved slots** in the bar's
  ends into 8 nuts that sit in a hidden ring channel behind each end (too narrow for them to turn). Loosen, turn, tighten.
- **Angle dial** on the bar's side (the fork's output-horn side): marks every 5°, numbers at 30 / 40 / 50 / 60 / 70,
  engraved 0.6 mm. Read it against the **pointer line** on the back of the fork's round end (a 0.6 mm groove, added to
  `CAD/mini/head`'s fork on 2026-12-30; it changes nothing else, the fork still fits the tilt servo).
- At 50° the camera is exactly where the pan / tilt head puts it at pan 0°, tilt 50°.
- Why M3 × 10 and nuts (not the SO-100 screws): the fork sinks its screw heads 3.5 mm into its prongs because it was made
  for M3 × 6 into a servo horn, so a × 6 only sticks out 2.5 mm, too little to reach a nut behind a slotted wall. Changing
  the fork would break the swap, so the screws change instead.

## What to print (PLA+, Bambu A1, no supports)

See `print_list.csv`. Both print without supports in the orientation of the STL file.

| File | Part | Print |
|---|---|---|
| `01_anchor.stl` | block in the pan servo's place | on its back end, ~32 g |
| `02_neck_static.stl` | foot + riser + bar for the fork, angle dial | foot on the bed, ~44 g |

You also need the pan / tilt head's `02_camera_fork` (the one you already have, with the camera on it). The newer fork file
has the pointer line; an older fork works too: draw the line with a marker (see page 4b).

The support check flags ~325 mm² on `02_neck_static`: these are the curved tops of the slots (3 mm span) and of the nut
channels (4.2 mm span). They print as short bridges, no supports needed.

## What to buy (see `fasteners.csv`)

- 2 × **M2 × 16** (not in the servo kits): static neck into the anchor.
- 2 × M2 × 6 (servo kit screws): anchor from below.
- 8 × **M3 nuts**: 4 in the ring channel at each end of the static neck's bar.
- 8 × **M3 × 10** (not in the servo kits): the fork onto the static neck. Keep the fork's M3 × 6 for the pan / tilt head.

## Fit it (from the pan / tilt head)

1. Take the camera fork off the tilt servo (8 × M3 × 6). Leave the camera on the fork.
2. Take the tilt servo out of the neck (4 × M2 × 6), then the neck off the pan servo (4 × M3 × 6, down the 4 channels).
3. Take the pan servo out: 2 screws from above (the 2 small holes just behind the round hole), 2 from below through the
   holder's floor. Slide it forward about 1 cm and lower it out.
4. Drop 4 M3 nuts into the round hole at each end of the static neck's bar, and push each one along the channel with a
   small screwdriver until it sits under a slot.
5. Put the anchor in the same way the servo went in: push it **up from below** about 1 cm in front of its place, then slide
   it **back** onto the holder's floor. 2 × M2 × 6 from below through the floor.
6. Static neck on the torso top, its tab toward the back: 2 × M2 × 16 down through the tab's two holes into the anchor.
7. Fork onto the bar: 4 × M3 × 10 on each side into the nuts. Line the pointer up with the angle you want (50 = normal)
   and tighten all 8, a little at a time on both sides. To change the angle later: loosen all 8 half a turn, turn, tighten.
8. USB-C into the camera, cable down beside the neck into the torso. A straight plug is fine now (nothing turns).

To go back, do it in reverse, then follow [`docs/mini_build/04_head.md`](../../../docs/mini_build/04_head.md).

## Checks (2026-12-29, tilt range added 2026-12-30, no simulator)

- **Adjustable tilt:** at every 1° from 30° to 70°, all 8 screws pass through their slots and all 8 nuts fit their channel
  (328 / 328 clear); screw tip 6.5 mm past the fork = 3 mm wall + 2.4 mm nut + 1.1 mm, inside the 7.2 mm channel.
- Fork, camera and USB plug clear the neck at every 2.5° from 30° to 70°; torso, column / carriage / drag chain
  (lift 0..0.871) and 150 random arm poses clear at 30 / 40 / 50 / 60 / 70°.
- The pointer line sits on each dial mark at that mark's angle (made from the same angles).


`head_static_cad.py` and `robots/mini/checks/check_head_static.py`:
- **Anchor fits wherever the servo fits:** it lies inside the servo's own shape. The only extra material is inside the
  servo's own screw holes, which the anchor's pilot holes replace.
- **Torso:** no overlaps with any torso part. The foot rests flat on the torso top, with no gap where it touches.
- **Screws:** the M2 × 16 passes the torso's 2 mm pad and goes 6.7 mm into the anchor.
- **Fork:**
  - all 8 of its screw holes line up with the inserts;
  - it does not touch the static neck.
- **Lift:** nothing touches the column, carriage or drag chain anywhere from 0 to 0.871 m.
- **Arms:** in 1 of 300 random arm poses the right hand reaches over and touches the camera. The pan / tilt head has the
  same ~1 %, so the planner must keep the hands away from the head.
- **Camera:** in exactly the same place as the pan / tilt head's at pan 0°, tilt 50° (0.00 mm, 0.00°). In the sim and
  the model, a static head = `head_pan` 0 and `head_tilt` 50° held fixed.
- **View** (sampled shelf-pick spots, whole object in the picture): left arm's area 80 %, right arm's area 66 %. The
  right side sits at the picture's edge. The wrist cameras cover the rest.
