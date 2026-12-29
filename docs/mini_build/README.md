# Building the mini robot

Step-by-step guides for putting the mini robot together: torso, two arms, head, wiring and the leader arms for teleop.
Do the pages in this order:

| Page | What you build | Time (about) |
|---|---|---|
| [0. Heat-set inserts](00_inserts.md) | how to melt in the brass inserts, how many to buy, the test block | 30 min |
| [1. Servos](01_servos.md) | give every servo its ID, check it, before anything is screwed on | 1 h |
| [2. Torso](02_torso.md) | the two shoulder blocks (shoulder servo, gears, bearings), the torso shell, onto the lift | 2 h |
| [3a. Left arm](03_arm_left.md) / [3b. Right arm](03_arm_right.md) | one arm from the roll frame to the gripper and camera: same steps, each page with its own side's pictures | 3 h per arm |
| [4. Head](04_head.md) | pan servo, neck, tilt servo, Gemini 2 camera | 45 min |
| [4b. Static head](04b_head_static.md) (instead of 4) | the camera fixed, no head servos; swaps with page 4's head anytime | 20 min |
| [5. Wiring and first power-on](05_wiring.md) | cables, power supplies, USB, first move | 1 h |
| [6. Leader arms](06_leader.md) | the two teleop arms and their station | 3 h |

![the finished robot](img/robot_done.png)

## How to read the pictures

- **Orange** = the parts you add in that step. Grey / dark = parts already fitted.
- Dark blue-grey = printed PETG gears, black = servos, light grey = bearings, blue = TPU fingertips, green = boards.
- The pictures show the **left arm** (the robot's left). The right arm is its mirror image: same steps, mirrored parts
  (`print_ready_stl/right_arm/`).
- The pictures are made from the CAD by `robots/mini/export/make_build_guides.py`. After a CAD change, run it again (from
  `robots/mini`, about 15 s).

## Before you start

- **Print everything first.** What to print and how: [`CAD/mini/arm`](../../CAD/mini/arm/README.md#print),
  [`CAD/mini/torso`](../../CAD/mini/torso/README.md), [`CAD/mini/head`](../../CAD/mini/head/README.md) (or [`CAD/mini/head_static`](../../CAD/mini/head_static/README.md)),
  [`CAD/mini/leader`](../../CAD/mini/leader/README.md). The arm files are numbered in build order (01–30).
- **Print one fit test first:** the roll frame (arm part 06). Try a servo in its clamp and two 6808 bearings in their
  seats. If they are too tight, fix the printer settings before printing the rest.
- **Bench stand for the lift:** until the robot has its base, the C-Beam stands on a plywood sheet, bolted to a short plywood pillar, its motor in a printed cradle: [`CAD/mini/stand`](../../CAD/mini/stand/README.md) (build it before step 2).
- **Buy list:** [`bom.md`](bom.md): everything to buy for the robot and the leader, with counts and what you already have (made by `robots/mini/export/make_bom.py`). Where each screw goes: `fasteners.csv` in each `CAD/mini_*` folder.

## Tools

- Soldering iron with a heat-set insert tip (M3 inserts, plus 4 × M5 for the torso).
- Hex keys 2 mm and 2.5 mm (a ball-end 2.5 mm one helps), a short L key for the forearm-roll clamp, a 4 mm L key (M5).
- Small Phillips screwdriver (M2 servo case screws).
- Flush cutters and pliers (support removal), a deburring knife.
- Tape (cable clips), a few zip ties.
- A PC with Python and the `env_isaaclab` or `lerobot_env` conda environment (for `robots/mini/tools/servo_setup.py`).

## Rules that save parts

- **Inserts:** melt them in straight and flush. Let them cool before screwing in. How: [page 0](00_inserts.md).
- **Screws into plastic:** snug, not tight. A stripped insert means reprinting the part.
- **Servo positions matter for the geared joints.** Never mesh a gear without the servo held at its build position
  (page 1 and the steps that say so). A gear meshed one tooth off still works; meshed at the wrong END of the servo
  turn, the joint cannot reach its range.
- **Turn every joint by hand** through its range before you power it, and watch the cables.
