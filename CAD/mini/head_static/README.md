# Mini static head: print files

A head with **no moving parts**: the Orbbec Gemini 2 looks straight ahead, 50° down. It goes on the **same torso** as the
pan / tilt head (nothing on the torso changes), and you can swap between the two at any time.

Made by `robots/mini/export/export_head_static.py` from `robots/mini/model/head_static_cad.py`. Do not edit the STL files
by hand: change the code and run `python export/export_head_static.py` again (from `robots/mini`).

![static head](preview_head_static.png)

## How it works

- **Anchor (`01`)**: a plain printed block with the same outside shape as the pan servo. It goes into the torso exactly
  where the pan servo goes, the same way, and takes the same screws. Because it is a block, it cannot turn.
- **Static neck (`02`)**: sits flat on the torso's top. Two long M2 screws go down through it and the torso's top wall into
  the anchor. On top, a short round bar takes the **camera fork from the pan / tilt head** (`CAD/mini/head`,
  `02_camera_fork`), with the camera still on it. The fork bolts on with its usual 8 screws, into 8 inserts.
- The inserts are placed so the fork only fits at **50° down**: the camera ends up exactly where the pan / tilt head puts
  it at pan 0°, tilt 50°.

## What to print (PLA+, Bambu A1, no supports)

See `print_list.csv`. Both print without supports in the orientation of the STL file.

| File | Part | Print |
|---|---|---|
| `01_anchor.stl` | block in the pan servo's place | on its back end, ~32 g |
| `02_neck_static.stl` | foot + riser + bar for the fork | foot on the bed, ~43 g |

You also need the pan / tilt head's `02_camera_fork` (the one you already have, with the camera on it).

## What to buy (see `fasteners.csv`)

- 2 × **M2 × 16** (not in the servo kits): static neck into the anchor.
- 2 × M2 × 6 (servo kit screws): anchor from below.
- 8 × **M3 heat-set inserts**: 4 in each end of the static neck's bar.
- 8 × M3 × 6: the fork onto the static neck (the same 8 screws that hold it on the tilt servo).

## Fit it (from the pan / tilt head)

1. Take the camera fork off the tilt servo (8 × M3 × 6). Leave the camera on the fork.
2. Take the tilt servo out of the neck (4 × M2 × 6), then the neck off the pan servo (4 × M3 × 6, down the 4 channels).
3. Take the pan servo out: 2 screws from above (the 2 small holes just behind the round hole), 2 from below through the
   holder's floor. Slide it forward about 1 cm and lower it out.
4. Melt the 8 inserts into the static neck's bar (4 per end).
5. Put the anchor in the same way the servo went in: push it **up from below** about 1 cm in front of its place, then slide
   it **back** onto the holder's floor. 2 × M2 × 6 from below through the floor.
6. Static neck on the torso top, its tab toward the back: 2 × M2 × 16 down through the tab's two holes into the anchor.
7. Fork onto the bar: it only lines up one way (camera 50° down). 4 × M3 × 6 on each side.
8. USB-C into the camera, cable down beside the neck into the torso. A straight plug is fine now (nothing turns).

To go back, do it in reverse, then follow [`docs/mini_build/04_head.md`](../../../docs/mini_build/04_head.md).

## Checks (2026-12-29, no simulator)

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
