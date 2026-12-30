# 4b. Static head (instead of page 4)

A head with no servos: the Gemini 2 looks straight ahead, and you set how far down it looks by hand, anywhere from
**30° to 70°** (50° is the normal setting). It uses the **same torso** and the
**same camera fork** as the pan / tilt head (page 4), so you can swap between them at any time. Details and checks:
[`CAD/mini/head_static`](../../CAD/mini/head_static/README.md).

**Parts:** head_static `01_anchor`, `02_neck_static`, 4 × `03_tilt_ring_half`, and the head's `02_camera_fork` with the
camera on it.
**Bought:** 2 × M2 × 16, 2 × M2 × 6, 8 × M3 heat-set inserts, 8 × **M3 × 12**, a USB-C cable for the camera.
(The fork's usual M3 × 6 are too short here: they must pass a 3 mm wall before they reach the inserts.)

## Steps

1. **Insert rings:** melt 2 M3 inserts into each of the 4 ring halves, from the flat side where the holes have a wider
   mouth (page 0). Behind each end wall of the static neck's round bar is a slot, open on top. Drop one half in from above
   (arc up), slide it round the small hub to the bottom, then drop the second half in on top. Do both ends. The insert
   mouths must face the end wall (outward).
2. **Anchor:** it takes the pan servo's place. Push it **up from below**, about 1 cm in front of its place, then slide it
   **back** onto the holder's floor. 2 × M2 × 6 from below, up through the floor.
3. **Static neck:** on the torso top, tab toward the back. 2 × M2 × 16 down through the tab's holes, through the torso's
   top, into the anchor.
4. **Camera fork** (camera already on it): onto the bar. 4 × M3 × 12 on each side, through the fork and the curved slots
   into the ring inserts. If a screw does not catch, turn the ring a little with a small screwdriver through a slot.
   Set the angle (below), then tighten all 8.
5. **Cable:** USB-C into the camera, down beside the neck into the torso to the USB hub. The head board and the pan / tilt
   servo cables are not used.

## Set the camera angle

The angle dial is on the static neck's side, just behind the fork, with marks every 5° and numbers at 30, 40, 50, 60 and
70. The **pointer** is the short line on the back of the fork's round end (the same side as the dial).

1. Loosen all 8 fork screws about half a turn each. Don't take them out: the rings turn with the fork.
2. Turn the camera until the pointer lines up with the mark you want (50 = normal). Bigger number = camera looks further down.
3. Tighten the 8 screws a little at a time, one side then the other, so the fork stays square on the bar.

If your fork has no pointer line (printed before 2026-12-30), make one with a fine marker: with the camera looking straight
ahead (fork arms straight up), draw a short line on the round end's rim straight **behind** the bar, on the dial side.

**Swapping from the pan / tilt head:** fork off (8 screws, camera stays on it), tilt servo out (4), neck off (4), pan servo
out (2 from above, 2 from below), then steps 1–5. Back: the same in reverse (the fork goes back on the tilt servo with
its M3 × 6), then page 4. The rings can stay in the neck.
