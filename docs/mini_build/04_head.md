# 4. Head

An Orbbec Gemini 2 on a pan (on the torso's top) and tilt joint. Details and strength checks:
[`CAD/mini_head`](../../CAD/mini_head/README.md).

**Parts:** head `01_neck`, `02_camera_fork`. **Bought:** the C046 (pan, ID 8) and C044 (tilt, ID 9) servos from page 1,
14 × M3 × 6, 4 + 4 × M2 × 6 (servo case screws), 1 × 1/4-20 UNC × 5/16" (8 mm) camera screw (**not longer**: it may go
only 5 mm into the camera), a **90° USB-C** cable for the camera.

## Step 1: pan servo

![](img/h1_pan.png)

Pan servo (C046, ID **8**) into its holder under the torso's top wall (servo case screws), body toward the back, output
up through the top hole. Hold it in the middle: `servo_setup.py ... build head_pan`.

## Step 2: neck

![](img/h2_neck.png)

1. Neck (`01`) on the pan horn, facing straight forward: 4 × M3 × 6 down the 4 channels in the neck (long hex key). Do
   this **before** the tilt servo goes in: the servo covers the channels.
2. Tilt servo (C044, ID **9**) into the neck's clamp, rear end first: 4 × M2 × 6. Cable sockets toward the robot's left.

## Step 3: camera

![](img/h3_camera.png)

1. Camera onto the fork (`02`): 2 × M3 × 6 through the back plate into the camera's back, then the 1/4-20 screw from
   below. Tighten the 1/4-20 last and gently: it pulls the camera into its seat.
2. Hold the tilt servo in the middle (`build head_tilt`) and hang the fork on its horns, camera looking straight ahead:
   4 × M3 × 6 on each side.
3. Plug the 90° USB-C into the camera's end (a straight plug hits the lift column when the head turns) and run the cable
   down beside the neck into the torso, to the USB hub. Leave slack for ±90° of pan.
4. Chain the tilt servo to the pan servo, and the pan servo's cable down the middle of the torso and through the
   floor slot on the left side to the head board under the floor.
