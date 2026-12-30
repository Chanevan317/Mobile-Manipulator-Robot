# 4b. Static head (instead of page 4)

A head with no servos: the Gemini 2 looks straight ahead, and you set how far down it looks by hand, anywhere from
**30° to 70°** (50° is the normal setting). It uses the **same torso** and the
**same camera fork** as the pan / tilt head (page 4), so you can swap between them at any time. Details and checks:
[`CAD/mini/head_static`](../../CAD/mini/head_static/README.md).

In the pictures, **orange** = the parts of that step.

**Parts:**

| Part | Print? |
|---|---|
| head_static `02_neck_static` | yes |
| head_static `03_tilt_ring_half` | yes, **4** |
| head_static `01_anchor` | only if you don't put a spare servo in the pan servo's place (step 2) |
| head `02_camera_fork` (`CAD/mini/head`) | only if you don't have it yet: the pan / tilt head's fork, reused |

**Bought:** 2 × M2 × 16, 2 × M2 × 6, 8 × M3 heat-set inserts, 8 × **M3 × 12**, 2 × M3 × 10 and 1 × 1/4-20 UNC × 5/16"
(8 mm) for the camera, a USB-C cable for the camera.
(The fork's usual M3 × 6 are too short to hold it on the neck: they must pass a 3 mm wall before they reach the inserts.)

## Step 1: insert rings

![](img/hs1_rings.png)

1. Melt 2 M3 inserts into each of the 4 ring halves, from the flat side where the holes have a wider mouth (page 0).
2. Behind each end wall of the static neck's round bar is a slot, open on top. Drop one half in from above (arc up),
   slide it round the small hub to the bottom, then drop the second half in on top. Do both ends.
3. The insert mouths must face the end wall (outward), where the screws come in.

## Step 2: anchor (or a spare servo)

![](img/hs2_anchor.png)

The anchor takes the pan servo's place, so the neck's screws have something to grip (the torso's top has no inserts).

1. Push it **up from below**, about 1 cm in front of its place, then slide it **back** onto the holder's floor.
2. 2 × M2 × 6 from below, up through the floor.

**Or use a real servo** (any STS3215, unplugged) instead of the anchor: fit it exactly like the pan servo, but **take its
horn off** (the horn would press on the neck's foot). In step 3 the M2 × 16 then go about 6.7 mm into the servo's top
case holes: stop as soon as a screw gets tight, and if it bottoms out before the neck is snug, put 1–2 M2 washers under
its head. Don't force it.

## Step 3: static neck

![](img/hs3_neck.png)

1. Put the neck on the torso top, tab toward the back.
2. 2 × M2 × 16 down through the tab's holes, through the torso's top, into the anchor (or the servo).

## Step 4: camera onto the fork

![](img/hs4_camera.png)

Skip this if the camera is already on the fork from the pan / tilt head.

1. Set the Gemini 2 on the fork's seat, glass facing forward, its back against the back plate.
2. 2 × M3 × 10 through the back plate into the camera's back (no longer: they may only go ~3 mm into the camera).
3. The 1/4-20 × 5/16" from below, through the seat into the camera's tripod thread (no longer: ~5 mm max). Tighten it
   last and gently: it pulls the camera into its seat.

## Step 5: fork onto the neck

![](img/hs5_fork.png)

1. Slide the fork's two round ends over the ends of the neck's bar, one each side, the camera looking forward.
2. 4 × M3 × 12 on each side, through the fork and the curved slots into the ring inserts. If a screw does not catch,
   turn the ring a little with a small screwdriver through a slot.
3. Set the angle (below), then tighten all 8.
4. USB-C into the camera, cable down beside the neck into the torso to the USB hub. The head board and the pan / tilt
   servo cables are not used.

## Set the camera angle

![](img/hs6_dial.png)

The angle dial is on the static neck's side, just behind the fork, with marks every 5° and numbers at 30, 40, 50, 60 and
70. The **pointer** is the short line on the back of the fork's round end (the same side as the dial).

1. Loosen all 8 fork screws about half a turn each. Don't take them out: the rings turn with the fork.
2. Turn the camera until the pointer lines up with the mark you want (50 = normal). Bigger number = camera looks further down.
3. Tighten the 8 screws a little at a time, one side then the other, so the fork stays square on the bar.

If your fork has no pointer line (printed before 2026-12-30), make one with a fine marker: with the camera looking straight
ahead (fork arms straight up), draw a short line on the round end's rim straight **behind** the bar, on the dial side.

**Swapping from the pan / tilt head:** fork off (8 screws, camera stays on it), tilt servo out (4), neck off (4), pan servo
out (2 from above, 2 from below; or leave it in and use it as in step 2, horn off), then steps 1–3 and 5. Back: the same
in reverse (the fork goes back on the tilt servo with its M3 × 6), then page 4. The rings can stay in the neck.
