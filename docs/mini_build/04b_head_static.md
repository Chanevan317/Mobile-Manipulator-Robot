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
| head_static `01_anchor` | yes |
| head_static `04_neck_plug` | yes |
| head_static `05_insert_sleeve` | yes, **2** |
| head `02_camera_fork` (`CAD/mini/head`) | only if you don't have it yet: the pan / tilt head's fork, reused |

**Bought:** 6 × M2 screws (any length from 4 to 8 mm; the plug's 2 also take longer ones), 4 × M2 heat-set inserts (up to 4 mm long), 8 × M3 heat-set inserts, 8 × **M3 × 12**, 2 × M3 × 10 and 1 × 1/4-20 UNC × 5/16"
(8 mm) for the camera, a USB-C cable for the camera.
(The fork's usual M3 × 6 are too short to hold it on the neck: they must pass a 3 mm wall before they reach the inserts.)

## Step 1: insert rings

![](img/hs1_rings.png)

1. Melt 2 M3 inserts into each of the 4 ring halves, from the flat side where the holes have a wider mouth (page 0).
2. Behind each end wall of the static neck's round bar is a slot, open on top. Drop one half in from above (arc up),
   slide it round the small hub to the bottom, then drop the second half in on top. Do both ends.
3. The insert mouths must face the end wall (outward), where the screws come in.

## Step 2: anchor

![](img/hs2_anchor.png)

The anchor takes the pan servo's place, so the head has something solid to screw into (the torso's top has no inserts).

1. Melt 2 M2 inserts into the anchor's top face (the 2 holes near its round end).
2. Push it **up from below**, about 1 cm in front of its place, then slide it **back** onto the holder's floor.
3. 2 × M2 from below, up through the floor (the servo case screws, M2 × 6).

## Step 3: neck plug

![](img/hs2b_plug.png)

The plug fills the round hole in the torso top and gives the neck's short screws something to bite into.

1. Melt 1 M2 insert into the top of each of the 2 small hex **insert sleeves** (the end without the flange).
2. Push the 2 sleeves up through the plug's 2 hex holes **from below** (flat face of the plug up), until their flanges sit
   in the recesses underneath. Their tops now stand 2.7 mm above the plug.
3. Drop the plug into the torso top's round hole, flat face up, until it sits on the anchor. Turn it until its 2 round
   holes line up with the anchor's 2 inserts.
4. 2 × M2 down through the round holes into the anchor (the heads sit inside the plug).

## Step 4: static neck

![](img/hs3_neck.png)

1. Put the neck on the torso top, tab toward the back. The 2 sleeve tops fit into 2 small pockets under its foot (one in
   front of the round bar, one behind it): turn the neck until it drops flat.
2. Drop an M2 (4–8 mm) down each of the 2 channels above the pockets and screw it into the sleeve's insert. The channels
   are about 20 mm deep: use a thin screwdriver (3 mm shaft, at least 40 mm long).

## Step 5: camera onto the fork

![](img/hs4_camera.png)

Skip this if the camera is already on the fork from the pan / tilt head.

1. Set the Gemini 2 on the fork's seat, glass facing forward, its back against the back plate.
2. 2 × M3 × 10 through the back plate into the camera's back (no longer: they may only go ~3 mm into the camera).
3. The 1/4-20 × 5/16" from below, through the seat into the camera's tripod thread (no longer: ~5 mm max). Tighten it
   last and gently: it pulls the camera into its seat.

## Step 6: fork onto the neck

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
out (2 from above, 2 from below), then steps 1–4 and 6. Back: the same
in reverse (the fork goes back on the tilt servo with its M3 × 6), then page 4. The rings can stay in the neck.
