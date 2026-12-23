# 5. Wiring and first power-on

## What goes where

```
PC (or the Jetson later)
 ├── USB ── left Waveshare board ── servo bus: IDs 1..7 (left arm chain)
 │            └── DC ── Mean Well GST60A07-P1J (7.5 V, 6 A)
 ├── USB ── right Waveshare board ── servo bus: IDs 1..7 (right arm chain)
 │            └── DC ── Mean Well GST60A07-P1J (7.5 V, 6 A)
 └── USB ── USB hub (torso floor) ── left wrist camera, right wrist camera, Gemini 2 (head),
                                    head Waveshare board (on the torso floor) ── IDs 8, 9 (pan, tilt)
                                         └── DC ── 5 V adapter
```

- **One supply per arm.** One arm can draw up to about 6 A in its worst pose (gripping, every joint loaded), 2–3 A
  usually, so the two arms do not share a supply.
- **Head board on 5 V.** The C046 / C044 are 7.4 V servos; at 5 V they run a bit slower and weaker, which is plenty for
  the light camera. The Waveshare board accepts 5 V input.
- Each board has 2 servo headers on the same bus: either works for the chain.
- **90° plugs** on the boards: the DC and USB-C plugs point down into the channel beside the shoulder block, and the
  cables leave through the floor slot under the torso's back. You need a 90° USB-C cable and a 90° 5.5 × 2.1 mm DC
  adapter per board.
- The Gemini 2 may need more current than a passive hub gives on one port: if it drops out, give the hub its own power
  supply or plug the camera straight into the PC.
- On the bench the cables go straight to the PC and the wall. On the robot, power and one USB come up the lift in the drag
  chain (not built yet).

## First power-on, one arm at a time

1. **By hand first:** move every joint through its whole range with the power off. No cable may get tight or caught,
   no gear may skip.
2. Plug in the board's USB, then its supply. Run `python tools/servo_setup.py --port /dev/ttyACM0 scan`: IDs 1–7 on an arm
   board, 8 and 9 on the head board.
3. For each joint, run `watch <joint>` and move it by hand end to end: the numbers must change smoothly and never jump
   between ~0 and ~4095. The geared joints (shoulder pitch, shoulder roll, elbow, gripper) must go down in the
   direction given on [page 1](01_servos.md#build-positions-used-later).
4. Move each joint once under power, alone and slowly: `build <joint>` holds it at its zero pose; check the arm really
   hangs straight down, forearm straight, jaws closed. If a geared joint is off by a tooth (9° of joint on the 40-tooth gears), remesh it.
5. `off` when you are done.

Not part of this guide: calibration, torque limits and teleop software for the mini (the arm's README lists the torque
limits to set: 65 % on the geared joints, 25–40 % on the gripper).
