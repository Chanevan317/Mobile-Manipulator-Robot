# Scene v0: one shelf

A small test scene for the arm. The one-arm robot stands still in front of one grey shelf and picks products into
its tote, then puts them back. The robot never drives. Use it to test the arm's whole chain (seeing the product,
planning, the learned grasp) before the bigger store scene (`../scene_v1/`).

![](../scene_v1/preview_scene_v1.png)
(The shelf is the grey dairy shelf of scene v1.)

## What is in it

- The grey shelf from scene v1, at the same spot.
- The robot, 0.40 m from the shelf front, facing it.
- 4 products, 2 per board:

| Board (top height) | Products (left to right as the robot sees them) |
|---|---|
| 0.667 m | milk carton, ketchup bottle (i01) |
| 1.070 m | ketchup bottle (c01), ketchup bottle (a02) |

Why only 4: from one spot, the hand pushed straight into the shelf reaches only a strip about 13 cm wide on each
board (on the robot's left). Two products with a 5 cm gap between them fill it.

## Run it

You need the downloaded assets first (`scripts/scenes/scene_v1/fetch_assets.py`, see `../scene_v1/README.md`).
Run from the repository root.

```bash
# in a window: a "Shelf v0" panel to pick a product, put it back, or loop random picks
OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python scripts/scenes/scene_v0/pick_shelf.py

# no window: pick every product and put it back, then print PASS / FAIL
OMNI_KIT_ACCEPT_EULA=YES conda run --no-capture-output -n env_isaaclab python scripts/scenes/scene_v0/pick_shelf.py --headless --place
```

Other options: `--stations shelf_b1_milk_b01,...` (only these), `--out DIR` (save the camera pictures at each step),
`--loop N` (window: N random picks first), `--tilt 40` (scene camera angle).

**Where the arm aims** (`--find`):

- `truth` (default): the simulator tells the robot where the product is. This is a cheat: a real robot can't know.
- `camera` (or `--perception`): the scene camera finds the product. A detector (OWLv2, no training) draws a box around
  it in the colour picture, and the depth picture says how far away it is. Set `PERCEPTION_SHOW=DIR` to save a picture
  of what the detector saw at each look.
- `map`: the robot aims at the spot the shelf map gives, without looking (to compare with).

`--shift dx,dy` moves every product this far (metres) before its pick **without telling the robot**. This tests
whether the camera really finds the product: with `--find map` the jaws close on air, with `--find camera` they
should not. `capture_frames.py --out DIR` saves camera pictures with the true product positions, to test the
detector without Isaac running.

## Results (2026-12-03)

All 4 products picked and put back, 2-6 mm from where they stood, nothing else moved. Pick 18-29 s, put back
20-31 s (the top board is slower: the lift has further to go).
