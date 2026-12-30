# 4. Head

An Orbbec Gemini 2 on a pan (on the torso's top) and tilt joint. Details and strength checks:
[`CAD/mini/head`](../../CAD/mini/head/README.md). A head with no servos fits the same torso, its camera angle set by hand (30–70° down, with a dial): [page 4b](04b_head_static.md).

**Parts:** head `01_neck`, `02_camera_fork`. **Bought:** the C046 (pan, ID 8) and C044 (tilt, ID 9) servos from page 1,
12 × M3 × 6, 2 × M3 × 10 (camera), 4 + 4 × M2 × 6 (servo case screws: 4 for the pan servo, 4 for the tilt servo), 1 × 1/4-20 UNC × 5/16" (8 mm) camera screw (**not longer**: it may go
only 5 mm into the camera), a **90° USB-C** cable for the camera.

## Step 1: pan servo

![](img/h1_pan.png)

Pan servo (C046, ID **8**): output **up**, cable sockets down, body toward the back. Reach in through the front
opening, push it **up from below** about 1 cm in front of its place (the output comes up through the top hole, the
small gap in front of it lets the horn pass), then **slide it back** until its back end sits on the holder's floor.
Screw it in with 4 × M2 × 6:
- 2 from above, through the two small holes just behind the top hole;
- 2 from below, up through the holder's floor into the servo's back end (a short screwdriver from the front opening:
  the space under the floor is clear). Hold it in the middle: `servo_setup.py ... build head_pan`.

## Step 2: neck

![](img/h2_neck.png)

1. Neck (`01`) on the pan horn, facing straight forward: 4 × M3 × 6 down the 4 channels in the neck (long hex key). Do
   this **before** the tilt servo goes in: the servo covers the channels.
2. Tilt servo (C044, ID **9**) into the neck's clamp, rear end first: 4 × M2 × 6. Cable sockets toward the robot's left.

## Step 3: camera

![](img/h3_camera.png)

1. Camera onto the fork (`02`): 2 × M3 × 10 through the back plate into the camera's back (no longer: they may only go ~3 mm into the camera), then the 1/4-20 screw from
   below. Tighten the 1/4-20 last and gently: it pulls the camera into its seat.
2. Hold the tilt servo in the middle (`build head_tilt`) and hang the fork on its horns, camera looking straight ahead:
   4 × M3 × 6 on each side.
3. Plug the 90° USB-C into the camera's end (a straight plug hits the lift column when the head turns) and run the cable
   down beside the neck into the torso, to the USB hub. Leave slack for ±90° of pan.
4. Chain the tilt servo to the pan servo, and run the pan servo's cable straight down the middle of the torso to the
   head board on the floor.
